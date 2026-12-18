"""Exercise actual asynchronous subprocess results without ROS or SSH."""
import os
import sys
import time

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")
from PySide6.QtWidgets import QApplication

from riser_operator.processes import Command


@pytest.mark.parametrize("args,timeout,expected", [
    (["-c", "import sys; print('out'); print('err', file=sys.stderr); sys.exit(7)"], 5, 7),
    (["-c", "import time; time.sleep(10)"], 0.1, None),
])
def test_command_result(args, timeout, expected):
    app = QApplication.instance() or QApplication([])
    logs, results = [], []
    command = Command([sys.executable, *args], logs.append, results.append, timeout=timeout)
    deadline = time.monotonic() + 5
    while not results and time.monotonic() < deadline:
        app.processEvents()
        time.sleep(.01)
    assert command.done
    assert len(results) == 1
    assert any(line.startswith("Exit ") for line in logs)
    if expected is None:
        assert "Command timed out" in logs
    else:
        assert results == [expected]
        assert "stdout: out" in logs
        assert "stderr: err" in logs


def test_ssh_stand_in(tmp_path, monkeypatch):
    from riser_operator.session import Target

    ssh = tmp_path / "ssh"
    ssh.write_text(
        "#!/usr/bin/env python3\n"
        "import subprocess, sys\n"
        "raise SystemExit(subprocess.call(sys.argv[-1], shell=True))\n"
    )
    ssh.chmod(0o755)
    monkeypatch.setenv("PATH", str(tmp_path) + os.pathsep + os.environ["PATH"])
    # Preserve the literal shell characters through the same quoting boundary.
    argv = Target("riserms").argv(["printf", "%s", "a b; $(false) 'quoted'"], 7)
    # The stand-in substitutes the remote sourcing prelude with a local shell.
    import shlex
    shell, flag, script = shlex.split(argv[-1])
    argv[-1] = shlex.join([shell, flag, script.split(" && exec ", 1)[1]])
    app = QApplication.instance() or QApplication([])
    logs, results = [], []
    command = Command(argv, logs.append, results.append, timeout=5)
    deadline = time.monotonic() + 5
    while not results and time.monotonic() < deadline:
        app.processEvents()
        time.sleep(.01)
    assert command.done
    assert results == [0]
    assert "stdout: a b; $(false) 'quoted'" in logs


def test_remote_launch_stand_in(tmp_path, monkeypatch):
    from riser_operator.remote_launch import RemoteLaunch
    from riser_operator.session import Target

    git = tmp_path / "git"
    git.write_text("#!/bin/sh\ncase \"$*\" in *rev-parse*) printf '%040d\\n' 1;; esac\n")
    git.chmod(0o755)
    ssh = tmp_path / "ssh"
    ssh.write_text("""#!/usr/bin/env python3
import json, shlex, sys
script = shlex.split(sys.argv[-1])[2]
command = shlex.split(script.split(" && exec ", 1)[1])
if command[1] == "-c":
    sys.exit(0)
action, token = command[3:5]
print(json.dumps({"state": "exited" if action == "stop" else "running",
                  "ordered_stop": action == "stop", "token": token,
                  "commit": "0" * 39 + "1", "offset": 0, "output": "fake target launch"}))
""")
    ssh.chmod(0o755)
    monkeypatch.setenv("PATH", str(tmp_path) + os.pathsep + os.environ["PATH"])
    app = QApplication.instance() or QApplication([])
    logs, stopped, faults = [], [], []
    launch = RemoteLaunch(Target("riserms"), 0, "a" * 32, logs.append,
                          stopped.append, lambda *args: faults.append(args))

    def until(predicate):
        deadline = time.monotonic() + 5
        while not predicate() and time.monotonic() < deadline:
            app.processEvents()
            time.sleep(.01)
        assert predicate()

    until(launch.fresh)
    assert not stopped
    launch.shutdown()
    until(lambda: stopped == [0])
    assert not faults
