import json
import sys
from types import SimpleNamespace

import pytest

from riser_operator import remote_session as remote


TOKEN = "a" * 32
COMMIT = "b" * 40


def test_start_uses_only_inhibited_recipe(tmp_path, monkeypatch):
    args = []
    monkeypatch.setattr(remote, "STATE", tmp_path)
    monkeypatch.setattr(remote, "WORKSPACE", tmp_path)
    monkeypatch.setattr(remote, "command", lambda argv, timeout=15:
                        COMMIT + "\n" if "rev-parse" in argv else "")
    monkeypatch.setattr(remote, "graph_empty", lambda: True)
    monkeypatch.setattr(remote, "bus_idle", lambda: True)
    monkeypatch.setattr(remote, "identity", lambda pid: "100")

    def popen(argv, **kwargs):
        args.extend(argv)
        assert kwargs["start_new_session"]
        return SimpleNamespace(pid=123)

    monkeypatch.setattr(remote.subprocess, "Popen", popen)
    result = remote.start(None, TOKEN, COMMIT)
    assert result["state"] == "running"
    assert result["commit"] == COMMIT
    assert "commissioning_disabled:=1" in args
    assert "load_motion_inactive:=true" in args
    assert "operator_session:=" + TOKEN in args
    assert json.loads((tmp_path / "session.json").read_text())["pid"] == 123
    with pytest.raises(RuntimeError, match="existing"):
        remote.start(remote.read_record(), TOKEN, COMMIT)


def test_stop_releases_before_signalling(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "0")
    events = []
    log = tmp_path / "log"
    log.write_text("launch output")
    record = {"token": TOKEN, "commit": COMMIT, "pid": 123,
              "start_time": "100", "log": str(log), "boot_id": remote.boot_id()}
    monkeypatch.setattr(remote, "STATE", tmp_path)
    monkeypatch.setattr(remote, "WORKSPACE", tmp_path)
    monkeypatch.setattr(remote, "identity", lambda pid: None if "signal" in events else "100")
    monkeypatch.setattr(remote, "command", lambda argv, timeout=15: events.append("ordered") or "")
    monkeypatch.setattr(remote.os, "kill", lambda pid, sig: events.append("signal"))
    monkeypatch.setattr(remote, "bus_idle", lambda: events.append("bus") or True)
    monkeypatch.setattr(remote, "graph_empty", lambda: True)
    with pytest.raises(RuntimeError, match="verify"):
        remote.stop(record, "wrong")
    assert not events
    result = remote.stop(record, TOKEN)
    assert events[:3] == ["ordered", "signal", "bus"]
    assert result["ordered_stop"]
    assert result["state"] == "exited"
    assert result["output"] == "launch output"


def test_mismatched_revision_refused(monkeypatch):
    monkeypatch.setattr(remote, "command", lambda argv: "c" * 40)
    with pytest.raises(RuntimeError, match="match"):
        remote.start(None, TOKEN, COMMIT)


def test_bus_diagnostics_decode_non_utf8_descriptions(tmp_path, monkeypatch):
    monkeypatch.setattr(remote, "WORKSPACE", tmp_path)
    command = [sys.executable, "-c", "import sys; sys.stdout.buffer.write(b'0  0:0  PREOP  +  Sensor \\xb1')"]
    output = remote.command(command)
    assert output.split()[2] == "PREOP"
    assert output.endswith("\ufffd")
