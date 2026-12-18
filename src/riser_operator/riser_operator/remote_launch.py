"""Asynchronous SSH adapter for the target-side launch owner."""
import json
from pathlib import Path
import time

from PySide6 import QtCore

from .processes import Command


class RemoteLaunch(QtCore.QObject):
    def __init__(self, target, domain, token, log, stopped, fault, parent=None):
        super().__init__(parent)
        self.target = target
        self.domain = domain
        self.token = token
        self.log = log
        self.stopped = stopped
        self.fault = fault
        self.job = None
        self.offset = 0
        self.live = False
        self.last_seen = 0
        self.timer = QtCore.QTimer(self, interval=3000)
        self.timer.timeout.connect(self.poll)
        self.workspace = Path.home() / "riser-control"
        self.invoke(["git", "-C", str(self.workspace), "rev-parse", "HEAD"],
                    self.local_commit, 5)

    def invoke(self, argv, callback, timeout):
        def completed(code):
            job = self.job
            self.job = None
            output = job.stdout
            job.deleteLater()
            callback(code, output)
        self.job = Command(argv, self.log, completed, self, timeout, capture=True)

    def remote(self, action, callback, timeout=15, extra=()):
        argv = ["python3", "-m", "riser_operator.remote_session", action,
                self.token, *extra]
        self.invoke(self.target.argv(argv, self.domain), callback, timeout)

    def local_commit(self, code, output):
        if code:
            self.fault("Could not identify local Git revision")
            self.stopped(code)
            return
        self.commit = output.strip()
        self.invoke(["git", "-C", str(self.workspace), "status", "--porcelain"],
                    self.local_clean, 5)

    def local_clean(self, code, output):
        if code or output.strip():
            self.fault("Local checkout must be clean before an inhibited robot launch")
            self.stopped(1)
            return
        self.invoke(self.target.argv(["python3", "-c", "import riser_operator.remote_session"],
                                     self.domain), self.available, 15)

    def available(self, code, output):
        if code:
            self.fault("Remote operator package is unavailable; deploy the matching checkpoint first")
            self.stopped(code)
            return
        self.remote("start", self.started, 50, ["--commit", self.commit])

    def started(self, code, output):
        self.timer.start()
        self.accept(code, output)

    def poll(self):
        if self.job is None:
            self.remote("status", lambda code, output: self.accept(code, output, reconnect=True),
                        extra=["--offset", str(self.offset)])

    def accept(self, code, output, reconnect=False):
        if code:
            self.live = False
            self.fault("Remote session observation failed; retry status or shutdown", reconnect)
            return
        try:
            status = json.loads(output)
            if not isinstance(status, dict) or status.get("state") not in ("absent", "running", "exited"):
                raise ValueError("Invalid session state")
            if status["state"] != "absent" and (
                status.get("token") != self.token or status.get("commit") != self.commit
                or not isinstance(status.get("offset"), int) or status["offset"] < 0
            ):
                raise ValueError("Session identity mismatch")
        except ValueError:
            self.live = False
            self.fault("Invalid remote session response", reconnect)
            return
        state = status.get("state")
        self.live = state == "running" and status.get("token") == self.token
        self.last_seen = time.monotonic()
        self.offset = status.get("offset", 0)
        if status.get("output"):
            self.log("Remote launch output:\n" + status["output"])
        if state == "absent":
            self.timer.stop()
            self.stopped(1)
        elif state == "exited":
            if status.get("ordered_stop") or status.get("idle_confirmed"):
                self.timer.stop()
                self.stopped(0)
            else:
                self.fault("Remote process exited without verified ordered shutdown")

    def fresh(self):
        return self.live and time.monotonic() - self.last_seen < 10

    def shutdown(self):
        if self.job is not None:
            self.fault("Remote command pending; retry shutdown after its result")
            return
        self.remote("stop", self.accept, 160)
