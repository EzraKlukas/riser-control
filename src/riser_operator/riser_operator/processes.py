"""Asynchronous command output and a durable operator command log."""
from datetime import datetime
from pathlib import Path
import os
import queue
import shlex
import signal
import threading

from PySide6 import QtCore


class LogWriter(QtCore.QObject):
    failure = QtCore.Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.path = Path.home() / ".local/state/riser_operator" / (
            datetime.now().strftime("%Y%m%dT%H%M%S%f") + ".log"
        )
        self.lines = queue.Queue()
        self.worker = threading.Thread(target=self.write, daemon=True)
        self.worker.start()

    def write(self):
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with self.path.open("a", encoding="utf-8") as stream:
                while (line := self.lines.get()) is not None:
                    stream.write(line + "\n")
                    stream.flush()
        except OSError as exc:
            self.failure.emit(str(exc))

    def close(self):
        self.lines.put(None)


class Command(QtCore.QObject):
    def __init__(self, argv, log, completed, parent=None, timeout=None, isolated=False, capture=False):
        super().__init__(parent)
        self.process = QtCore.QProcess(self)
        self.log = log
        self.completed = completed
        self.done = False
        self.group = None
        self.stdout = "" if capture else None
        if isolated:
            self.process.setUnixProcessParameters(QtCore.QProcess.UnixProcessFlag.CreateNewSession)
            self.process.started.connect(self.record_group)
        self.timer = QtCore.QTimer(self, singleShot=True)
        self.timer.timeout.connect(self.expired)
        self.process.readyReadStandardOutput.connect(
            lambda: self.read("stdout", self.process.readAllStandardOutput)
        )
        self.process.readyReadStandardError.connect(
            lambda: self.read("stderr", self.process.readAllStandardError)
        )
        self.process.finished.connect(self.finished)
        self.process.errorOccurred.connect(self.error)
        log("$ " + shlex.join(argv))
        self.process.start(argv[0], argv[1:])
        if timeout:
            self.timer.start(int(timeout * 1000))

    def record_group(self):
        pid = self.process.processId()
        try:
            if pid and os.getpgid(pid) == pid:
                self.group = pid
        except ProcessLookupError:
            pass

    def read(self, channel, reader):
        data = bytes(reader()).decode(errors="replace")
        if data:
            if channel == "stdout" and self.stdout is not None:
                self.stdout += data
            self.log(f"{channel}: {data.rstrip()}")

    def expired(self):
        self.log("Command timed out")
        self.process.kill()

    def error(self, error):
        self.log(self.process.errorString())
        if error == QtCore.QProcess.ProcessError.FailedToStart:
            self.finished(-1, None)

    def finished(self, code, status):
        if self.done:
            return
        self.done = True
        self.timer.stop()
        self.read("stdout", self.process.readAllStandardOutput)
        self.read("stderr", self.process.readAllStandardError)
        self.log(f"Exit {code} ({status})")
        if self.group:
            # Gazebo can leave its server behind after the ruby launcher exits.
            # Only an isolated, verified local launch group is eligible.
            try:
                os.killpg(self.group, signal.SIGINT)
                self.log(f"SIGINT sent to remaining owned launch group {self.group}")
            except ProcessLookupError:
                pass
            except OSError as exc:
                self.log(f"Owned launch group cleanup failed: {exc}")
        self.completed(code)
