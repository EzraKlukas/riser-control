"""Target-side ownership for the existing inhibited EtherCAT launch.

Invoked over the configured SSH alias. This process is outside the cyclic
controller and keeps the launch identity and log on the execution target.
"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time


WORKSPACE = Path.home() / "riser-control"
STATE = Path.home() / ".local/state/riser_operator/robot"
ETHERCAT = "/opt/etherlab/bin/ethercat"


def command(argv, timeout=15):
    result = subprocess.run(
        argv, cwd=WORKSPACE, encoding="utf-8", errors="replace", stdout=subprocess.PIPE,
        stderr=subprocess.PIPE, timeout=timeout,
    )
    if result.stderr:
        print(result.stderr, file=sys.stderr, end="")
    if result.returncode:
        raise RuntimeError(f"{argv!r}: exit {result.returncode}: {result.stdout}")
    return result.stdout


def identity(pid):
    try:
        # Field 22, measured in kernel clock ticks since boot, prevents PID reuse.
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(") ", 1)[1].split()
        return None if fields[0] == "Z" else fields[19]
    except (OSError, IndexError):
        return None


def boot_id():
    return Path("/proc/sys/kernel/random/boot_id").read_text().strip()


def alive(record):
    return bool(record and record.get("start_time") and
                record.get("boot_id") == boot_id() and
                identity(record["pid"]) == record["start_time"])


def bus_idle():
    master = command([ETHERCAT, "master"])
    slaves = command([ETHERCAT, "slaves"])
    print(master, slaves, file=sys.stderr)
    rows = [row.split() for row in slaves.splitlines() if row.strip()]
    return "Active: no" in master and bool(rows) and all(
        len(row) > 2 and row[2] == "PREOP" for row in rows
    )


def graph_empty():
    nodes = command(["ros2", "node", "list", "--no-daemon"])
    print(nodes, file=sys.stderr)
    return not {"/controller_manager", "/robot_state_publisher"}.intersection(nodes.splitlines())


def read_record():
    path = STATE / "session.json"
    return json.loads(path.read_text()) if path.exists() else None


def write_record(record):
    temporary = STATE / "session.tmp"
    with temporary.open("w") as stream:
        json.dump(record, stream)
        stream.flush()
        os.fsync(stream.fileno())
    temporary.replace(STATE / "session.json")
    directory = os.open(STATE, os.O_DIRECTORY)
    try:
        os.fsync(directory)
    finally:
        os.close(directory)


def status(record, token, offset=0):
    if record is None or record["token"] != token:
        return {"state": "absent"}
    with Path(record["log"]).open("rb") as stream:
        stream.seek(offset)
        chunk = stream.read(65536)
        offset = stream.tell()
    running = alive(record)
    idle_confirmed = not running and bus_idle() and graph_empty()
    return {
        "state": "running" if running else "exited",
        "token": token, "pid": record["pid"], "commit": record["commit"],
        "log": record["log"], "offset": offset,
        "output": chunk.decode(errors="replace"),
        "ordered_stop": record.get("ordered_stop", False),
        "idle_confirmed": idle_confirmed,
    }


def start(record, token, commit):
    if alive(record):
        raise RuntimeError("An existing operator session owns the target.")
    actual = command(["git", "rev-parse", "HEAD"]).strip()
    if actual != commit or command(["git", "status", "--porcelain"]).strip():
        raise RuntimeError(f"Remote checkout must be clean and match {commit}; HEAD is {actual}")
    if not graph_empty() or not bus_idle():
        raise RuntimeError("Require an idle PREOP bus and no observed ROS manager.")
    # Stage 1 real hardware supports only the bottom-containing single AP mode.
    argv = [
        "ros2", "launch", "riser_bringup", "ethercat.launch.py",
        "drive_backend:=real", "commissioning_disabled:=1",
        "enabled_axes:=bottom", "pendulum_mode:=footplate",
        "force_plates:=true", "load_motion_inactive:=true",
        "operator_session:=" + token,
    ]
    log = STATE / (token + ".log")
    with log.open("xb") as stream:
        stream.write((json.dumps(argv) + "\n").encode())
        stream.flush()
        # Hold the child before exec until its PID identity is durably recorded.
        # A failed metadata write closes the gate without launching EtherCAT.
        read_fd, write_fd = os.pipe()
        try:
            gate = (
                "import os, sys; "
                "permit = os.read(int(sys.argv[1]), 1); "
                "os.close(int(sys.argv[1])); "
                "permit == b'1' and os.execvp(sys.argv[2], sys.argv[2:])"
            )
            process = subprocess.Popen(
                [sys.executable, "-c", gate, str(read_fd), *argv],
                cwd=WORKSPACE, stdin=subprocess.DEVNULL, stdout=stream,
                stderr=subprocess.STDOUT, start_new_session=True, pass_fds=(read_fd,),
            )
            start_time = identity(process.pid)
            if not start_time:
                raise RuntimeError("Could not verify launch PID identity.")
            record = {
                "token": token, "pid": process.pid, "start_time": start_time,
                "commit": commit, "log": str(log), "argv": argv,
                "domain": int(os.environ.get("ROS_DOMAIN_ID", "0")),
                "boot_id": boot_id(),
            }
            write_record(record)
            os.write(write_fd, b"1")
        finally:
            os.close(read_fd)
            os.close(write_fd)
    return status(record, token)


def stop(record, token):
    if (not record or record["token"] != token or not alive(record)
            or record.get("domain", 0) != int(os.environ.get("ROS_DOMAIN_ID", "0"))):
        raise RuntimeError("Cannot verify a live owned launch.")
    # Existing procedure releases motion resources, confirms disabled feedback,
    # sets G5 drives PREOP and releases the master before stopping the launch.
    print(command(["bash", str(WORKSPACE / "src/riser_hardware/scripts/shutdown_g5_drives.sh"),
                   "--stop-controllers"], timeout=120), file=sys.stderr)
    if not alive(record):
        raise RuntimeError("Launch exited during ordered shutdown.")
    os.kill(record["pid"], signal.SIGINT)
    deadline = time.monotonic() + 30
    while alive(record) and time.monotonic() < deadline:
        time.sleep(0.2)
    if alive(record):
        raise RuntimeError("Owned launch did not exit after SIGINT.")
    if not bus_idle():
        raise RuntimeError("Final bus state is not idle PREOP.")
    record["ordered_stop"] = True
    write_record(record)
    return status(record, token)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=["start", "status", "stop"])
    parser.add_argument("token")
    parser.add_argument("--commit")
    parser.add_argument("--offset", type=int, default=0)
    args = parser.parse_args()
    if not re.fullmatch(r"[0-9a-f]{32}", args.token) or args.offset < 0:
        parser.error("Invalid session token or log offset")
    if args.action == "start" and not re.fullmatch(r"[0-9a-f]{40}", args.commit or ""):
        parser.error("Start requires an exact Git commit")
    try:
        os.umask(0o077)
        STATE.mkdir(parents=True, exist_ok=True)
        with (STATE / "lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            record = read_record()
            if args.action == "start":
                result = start(record, args.token, args.commit)
            elif args.action == "stop":
                result = stop(record, args.token)
            else:
                result = status(record, args.token, args.offset)
            print(json.dumps(result))
    except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
