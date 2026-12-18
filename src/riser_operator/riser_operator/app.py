"""Native operator shell and Stage 1 Gazebo lifecycle."""
import argparse
from datetime import datetime
import os
import signal
import sys
import time
import uuid

from PySide6 import QtCore, QtWidgets as W

from .processes import Command, LogWriter
from .remote_launch import RemoteLaunch
from .session import MODES, Selection, Target


PAGES = ("Home", "Model", "Wrench & Frames", "Perturbations", "Data", "System / Motion")


STYLE = """
        QWidget { font-size: 12px; color: #243f51; background: #f4f7f9; }
        QGroupBox { background: white; border: 1px solid #cbd9e1;
                    border-radius: 6px; margin-top: 12px; padding: 7px; }
        QGroupBox::title { subcontrol-origin: margin; left: 10px; font-weight: bold; }
        QLineEdit, QComboBox { background: white; border: 1px solid #c4d2da; padding: 3px; }
        QPushButton { background: #edf5fa; border: 1px solid #9bb4c4; border-radius: 4px; padding: 5px; }
        QPushButton:checked { color: #155d77; background: #ffffff; border-color: #247a8b; }
        QPushButton#primary:enabled { color: white; background: #226b91; }
        QPushButton#danger:enabled { color: #962e25; border-color: #ad5149; }
        QPushButton:disabled { color: #8797a1; background: #edf0f2; }
        #header { background: #153647; color: white; padding: 12px; font-weight: bold; }
        #terminal { background: #172f3e; color: #d4e4ec; font-family: monospace; }
"""


def button(text, callback=None):
    widget = W.QPushButton(text.replace("&", "&&"))
    if callback is None:
        widget.setEnabled(False)
    else:
        widget.clicked.connect(callback)
    return widget


def scroll(widget):
    area = W.QScrollArea()
    area.setWidgetResizable(True)
    area.setWidget(widget)
    return area


class Window(W.QWidget):
    def __init__(self, host=None, headless=False):
        super().__init__()
        self.setWindowTitle("RISER operator")
        self.setStyleSheet(STYLE)
        self.resize(1280, 800)
        self.host = host or "riserms"
        self.headless = headless
        self.target = Target(host)
        self.domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
        self.launch = None
        self.token = ""
        self.applied = None
        self.phase = ""
        self.deadline = 0
        self.restart = False
        self.calibrating = False
        self.cal_started = 0
        self.calibration_message = ""
        self.jobs = []
        self.graph = None
        self.ros = None
        self.log_writer = LogWriter(self)
        W.QApplication.instance().aboutToQuit.connect(self.log_writer.close)
        self.log_writer.failure.connect(lambda message: self.output.appendPlainText(
            "Log file unavailable: " + message
        ))

        layout = W.QVBoxLayout(self)
        self.header = W.QLabel()
        self.header.setObjectName("header")
        layout.addWidget(self.header)
        navigation = W.QHBoxLayout()
        layout.addLayout(navigation)
        body = W.QHBoxLayout()
        layout.addLayout(body, 1)
        sidebar = scroll(self.sidebar())
        sidebar.setFixedWidth(310)
        body.addWidget(sidebar)
        main = W.QWidget()
        body.addWidget(main, 1)
        main_layout = W.QVBoxLayout(main)
        main_layout.setContentsMargins(0, 0, 0, 0)
        self.pages = W.QStackedWidget()
        main_layout.addWidget(self.pages, 1)
        self.navigation_buttons = W.QButtonGroup(self)
        for index, name in enumerate(PAGES):
            tab = button(name, lambda checked=False, i=index: self.pages.setCurrentIndex(i))
            tab.setCheckable(True)
            self.navigation_buttons.addButton(tab, index)
            navigation.addWidget(tab)
            page = self.home() if index == 0 else self.placeholder(name)
            self.pages.addWidget(scroll(page))
        self.navigation_buttons.button(0).setChecked(True)
        self.pages.currentChanged.connect(lambda index: self.navigation_buttons.button(index).setChecked(True))
        navigation.addStretch()
        terminal = W.QHBoxLayout()
        main_layout.addLayout(terminal)
        self.collapse = button("▾ Command log", self.toggle_log)
        terminal.addWidget(self.collapse)
        terminal.addStretch()
        self.follow = W.QCheckBox("Follow latest")
        self.follow.setChecked(True)
        terminal.addWidget(self.follow)
        terminal.addWidget(button("Copy log", lambda: W.QApplication.clipboard().setText(
            self.output.toPlainText()
        )))
        terminal.addWidget(button("Pop out", self.pop_log))
        self.output = W.QPlainTextEdit(readOnly=True)
        self.output.setMaximumBlockCount(1500)
        self.output.setFixedHeight(145)
        self.output.setObjectName("terminal")
        main_layout.addWidget(self.output)
        self.popout = None
        self.log(f"Domain {self.domain}. Full command log: {self.log_writer.path}")
        try:
            import rclpy
            from .ros_graph import Graph
            rclpy.init()
            self.ros = rclpy
            self.graph = Graph(self.log)
        except (ImportError, RuntimeError) as exc:
            self.log(f"ROS unavailable: {exc}")
        self.timer = QtCore.QTimer(self, interval=100)
        self.timer.timeout.connect(self.tick)
        self.timer.start()
        self.tick()
        if self.target.host:
            self.probe()

    def sidebar(self):
        page = W.QWidget()
        layout = W.QVBoxLayout(page)
        reference = W.QGroupBox("Participant reference")
        form = W.QFormLayout(reference)
        form.setVerticalSpacing(2)
        for label in (
            "Mass (kg)", "Sex", "Height (m)", "Gravity (m/s²)",
            "Reference inertia (kg·m²)", "Stance width (m)", "Pelvis width (m)",
            "Ankle height (m)", "Absolute b (Nm·s/rad)", "AP soft limits (°)",
            "ML soft limits (°)",
        ):
            if label == "Sex":
                row = W.QHBoxLayout()
                row.addWidget(button("Measure mass"))
                row.addWidget(button("Empty tare"))
                form.addRow(row)
            value = W.QLineEdit("Unavailable", readOnly=True)
            form.addRow(label, value)
        form.addRow(button("Apply reference & limits"))
        layout.addWidget(reference)
        experiment = W.QGroupBox("Experiment control")
        form = W.QFormLayout(experiment)
        form.addRow(button("Start model"))
        form.addRow("Experiment name", W.QLineEdit())
        identifiers = W.QHBoxLayout()
        for label in ("Participant (p)", "Trial (T)"):
            column = W.QVBoxLayout()
            column.addWidget(W.QLabel(label))
            column.addWidget(W.QLineEdit())
            identifiers.addLayout(column)
        form.addRow(identifiers)
        form.addRow(W.QLabel("Recording directory\nUnavailable"))
        form.addRow(button("Start recording"))
        layout.addStretch()
        layout.addWidget(experiment)
        return page

    def home(self):
        page = W.QWidget()
        layout = W.QVBoxLayout(page)
        layout.addWidget(W.QLabel("<h2>Home</h2>Select experiment axes and prepare the system."))
        cards = W.QHBoxLayout()
        layout.addLayout(cards)
        setup = W.QGroupBox("System setup")
        form = W.QFormLayout(setup)
        self.target_box = W.QComboBox()
        self.target_box.addItems(["Local Gazebo", f"Robot · {self.host}"])
        self.target_box.setCurrentIndex(int(bool(self.target.host)))
        self.target_box.currentIndexChanged.connect(self.change_target)
        form.addRow("Execution target", self.target_box)
        self.target_hint = W.QLabel()
        self.target_hint.setWordWrap(True)
        form.addRow(self.target_hint)
        self.start_button = button("Start system", self.start)
        self.start_button.setObjectName("primary")
        self.stop_button = button("Shutdown system", self.shutdown)
        self.stop_button.setObjectName("danger")
        self.restart_button = button("Restart", self.request_restart)
        row = W.QHBoxLayout()
        for action in (self.start_button, self.restart_button, self.stop_button):
            row.addWidget(action)
        form.addRow(row)
        self.probe_button = button("Read-only SSH discovery", self.probe)
        form.addRow(self.probe_button)
        self.plot_button = button("Live PlotJuggler", self.plot)
        form.addRow(self.plot_button)
        cards.addWidget(setup)
        readiness = W.QGroupBox("Experiment readiness")
        form = W.QFormLayout(readiness)
        self.readiness = {}
        for name in ("ROS graph", "Selected axes", "Calibration", "Wrench acquisition",
                     "Participant mass", "Model state"):
            self.readiness[name] = W.QLabel("Unavailable")
            form.addRow(name, self.readiness[name])
        self.calibrate_button = button("Calibrate", self.calibrate)
        self.calibrate_button.setObjectName("primary")
        form.addRow(self.calibrate_button)
        form.addRow(button("Wrench & Frames →", lambda: self.pages.setCurrentIndex(2)))
        cards.addWidget(readiness)
        group = W.QGroupBox("Selected pendulum angles")
        form = W.QFormLayout(group)
        self.modes = {}
        self.gains = {}
        for mode, label, values in (
            ("footplate", "Footplate · AP (bottom)", [-2, -1, 0, 1, 2]),
            ("ml", "Hip + torso · ML", [-1, 0, 1]),
            ("backboard", "Backboard · AP (top)", [-1, 0, 1]),
        ):
            check = W.QCheckBox(label)
            check.setChecked(mode == "footplate")
            gain = W.QComboBox()
            gain.addItems([str(value) for value in values])
            gain.setCurrentText("1")
            self.modes[mode] = check
            self.gains[mode] = gain
            row = W.QHBoxLayout()
            row.addWidget(check, 1)
            row.addWidget(W.QLabel("Reserved axis gain"))
            row.addWidget(gain)
            form.addRow(row)
        self.selection_hint = W.QLabel()
        self.selection_hint.setWordWrap(True)
        form.addRow(self.selection_hint)
        note = W.QLabel("Provisional AP signs: sway referencing −1 / +1; perpendicular ankle +2 / −1 (footplate / backboard).")
        note.setWordWrap(True)
        form.addRow(note)
        layout.addWidget(group)
        layout.addStretch()
        return page

    def placeholder(self, name):
        page = W.QWidget()
        layout = W.QVBoxLayout(page)
        layout.addWidget(W.QLabel(f"<h2>{name}</h2>"))
        descriptions = {
            "Model": "Reference and model configuration become available in Stage 3.",
            "Wrench & Frames": "Transform configuration and simulated input become available in Stage 4.",
            "Perturbations": "Waveform generation and trial execution become available in Stage 5.",
            "Data": "Recording and replay become available in Stage 6.",
            "System / Motion": "Advanced motion and bus diagnostics become available in Stage 2.",
        }
        layout.addWidget(W.QLabel(descriptions[name]))
        if name == "System / Motion":
            self.graph_text = W.QPlainTextEdit(readOnly=True)
            layout.addWidget(self.graph_text)
        layout.addStretch()
        return page

    def selection(self):
        modes = tuple(mode for mode in MODES if self.modes[mode].isChecked())
        return Selection(modes, tuple(int(self.gains[mode].currentText()) for mode in modes))

    def log(self, message):
        line = f"{datetime.now().isoformat(timespec='seconds')} [{self.target.label}] {message}"
        scrollbar = self.output.verticalScrollBar()
        position = scrollbar.value()
        self.output.appendPlainText(line)
        scrollbar.setValue(scrollbar.maximum() if self.follow.isChecked() else position)
        if self.popout:
            self.popout.view.appendPlainText(line)
        self.log_writer.lines.put(line)

    def toggle_log(self):
        visible = self.output.isHidden()
        self.output.setVisible(visible)
        self.collapse.setText("▾ Command log" if visible else "▸ Command log")

    def pop_log(self):
        if self.popout:
            self.popout.show()
            return
        self.popout = W.QDialog(self)
        self.popout.setWindowTitle("RISER command log")
        self.popout.resize(850, 400)
        layout = W.QVBoxLayout(self.popout)
        self.popout.view = W.QPlainTextEdit(self.output.toPlainText(), readOnly=True)
        self.popout.view.setMaximumBlockCount(1500)
        layout.addWidget(self.popout.view)
        self.popout.show()

    def change_target(self, index):
        if self.launch or self.phase or self.jobs:
            with QtCore.QSignalBlocker(self.target_box):
                self.target_box.setCurrentIndex(int(bool(self.target.host)))
            return
        self.target = Target(self.host if index else None)
        self.log("Execution target selected")
        if self.target.host:
            self.probe()

    def run(self, argv, timeout=None):
        def complete(code):
            self.jobs.remove(job)
            job.deleteLater()
        job = Command(self.target.argv(argv, self.domain), self.log, complete, self, timeout)
        self.jobs.append(job)

    def probe(self):
        if self.target.host:
            self.run(["ros2", "node", "list", "--no-daemon"], 15)

    def plot(self):
        if self.matched():
            # PlotJuggler subscribes on the operator workstation for either target.
            self.run_local_plot()

    def run_local_plot(self):
        def complete(code):
            self.jobs.remove(job)
            job.deleteLater()
        job = Command(["ros2", "run", "plotjuggler", "plotjuggler"], self.log, complete, self)
        self.jobs.append(job)

    def vacant(self):
        return self.graph and (
            time.monotonic() - self.graph.started_at > 3
            and "/controller_manager" not in self.graph.nodes
            and "/robot_state_publisher" not in self.graph.nodes
            and self.graph.node.count_publishers("/robot_description") == 0
            and self.graph.node.count_publishers("/g5_plot/dynamic_joint_states") == 0
        )

    def matched(self):
        return (self.graph and self.graph.observation.matched(self.target, self.token)
                and (not self.target.host or not self.launch or self.launch.fresh()))

    def start(self):
        selection = self.selection()
        if self.launch or self.phase or not self.vacant() or selection.error(self.target):
            return
        self.token = uuid.uuid4().hex
        self.applied = selection
        self.calibration_message = ""
        self.phase = "STARTING"
        self.deadline = time.monotonic() + 150
        if self.target.host:
            self.launch = RemoteLaunch(self.target, self.domain, self.token, self.log,
                                       self.launch_finished, self.remote_fault, self)
        else:
            argv = selection.launch(self.target, self.token)
            if self.headless:
                argv.append("headless:=true")
            self.launch = Command(argv, self.log, self.launch_finished, self, isolated=True)
        self.log(f"Requested launch session {self.token}")

    def remote_fault(self, message, reconnect=False):
        self.log(message)
        if reconnect and self.phase == "STOP REQUESTED":
            return
        self.phase = "ATTACHING" if reconnect else "FAULT"
        self.deadline = time.monotonic() + 30
        self.restart = False

    def launch_finished(self, code):
        self.launch.deleteLater()
        self.launch = None
        self.calibrating = False
        if self.target.host and code:
            self.phase = ""
            self.token = ""
            self.applied = None
            self.restart = False
            self.log("No matching remote launch was found")
            return
        self.phase = "VERIFYING TEARDOWN"
        self.deadline = time.monotonic() + 20
        self.log("Launch exited; checking graph teardown")

    def request_restart(self):
        if self.launch and not self.phase and self.matched():
            self.restart = True
            self.shutdown()

    def shutdown(self):
        if not self.launch or self.phase in ("STOP REQUESTED", "STOPPING", "RELEASING", "VERIFYING TEARDOWN"):
            return
        self.phase = "STOP REQUESTED"
        self.deadline = time.monotonic() + (60 if self.target.host else 20)

    def release_controllers(self):
        owners = [name for name, claims in self.graph.observation.claims.items() if claims]
        if not owners:
            self.interrupt()
            return

        def complete(success):
            if success:
                self.phase = "RELEASING"
            else:
                self.phase = "FAULT"
                self.restart = False
                self.log("Controller release failed. Retry shutdown.")

        if not self.graph.switch([], owners, complete):
            complete(False)

    def interrupt(self):
        if self.launch and self.launch.process.processId():
            self.phase = "STOPPING"
            self.deadline = time.monotonic() + 30
            try:
                os.kill(self.launch.process.processId(), signal.SIGINT)
                self.log("SIGINT sent to owned Gazebo launch")
            except OSError as exc:
                self.log(str(exc))

    def can_calibrate(self):
        if not self.launch or self.phase or not self.matched() or self.calibrating:
            return False
        obs = self.graph.observation
        return (
            set(self.applied.axes) == obs.axes and obs.healthy(self.applied.axes)
            and (not self.target.host or obs.inhibited)
            and obs.controllers.get("calibration_controller") == "inactive"
            and not any(claim for claims in obs.claims.values() for claim in claims
                        if not claim.startswith("ankle_wrench_capture/"))
        )

    def calibrate(self):
        if not self.can_calibrate():
            return
        self.calibrating = True
        self.calibration_message = "Awaiting activation"
        self.cal_started = time.monotonic()
        self.graph.observation.calibration.clear()

        def complete(success):
            if not success:
                self.calibrating = False
                self.calibration_message = "Activation rejected"
                self.log("Calibration activation rejected")

        if not self.graph.switch(["calibration_controller"], [], complete):
            complete(False)

    def check_calibration(self, now):
        if not self.calibrating or self.phase or not self.matched():
            return
        obs = self.graph.observation
        elapsed = now - self.cal_started
        state = obs.controllers.get("calibration_controller")
        if elapsed < 2:
            return
        if state != "active":
            self.calibrating = False
            self.calibration_message = "Controller no longer active"
            self.log("Calibration controller no longer active")
            return
        self.calibration_message = "Running"
        if obs.calibrated(self.applied.axes) or elapsed > 360 or not obs.healthy(self.applied.axes):
            if "switch" in self.graph.pending:
                return
            valid = obs.calibrated(self.applied.axes) and obs.healthy(self.applied.axes)
            self.log("Calibration results valid; releasing controller" if valid else "Calibration fault or timeout; releasing controller")
            self.calibrating = False
            self.calibration_message = "Releasing controller" if valid else "Fault / timeout"

            def released(ok):
                if not ok:
                    self.calibration_message = "Release rejected; shutdown required"
                self.log(f"Calibration deactivation accepted: {ok}")

            if not self.graph.switch([], ["calibration_controller"], released):
                released(False)

    def tick(self):
        now = time.monotonic()
        if self.graph:
            self.graph.tick()
        obs = self.graph.observation if self.graph else None
        matched = self.matched()
        if self.phase in ("STARTING", "ATTACHING") and self.target.host and matched and obs.inhibited and obs.controllers.get("calibration_controller") == "inactive":
            self.phase = ""
            self.log("Owned inhibited robot graph and feedback observed")
        elif self.phase == "STARTING" and not self.target.host and matched and obs.controllers.get("calibration_controller") == "inactive":
            self.phase = ""
            self.log("Owned Gazebo graph and feedback observed")
        elif self.phase == "STOP REQUESTED" and "switch" not in self.graph.pending:
            if self.target.host:
                if self.launch.job is None:
                    self.phase = "STOPPING"
                    self.deadline = now + 165
                    self.launch.shutdown()
            elif matched:
                self.phase = "STOPPING"
                self.release_controllers()
            else:
                # Only the owned local simulation process can be interrupted.
                self.interrupt()
        elif self.phase == "RELEASING" and matched and not any(obs.claims.values()):
            self.interrupt()
        elif self.phase in ("VERIFYING TEARDOWN", "FAULT") and not self.launch and self.vacant():
            self.phase = ""
            self.token = ""
            self.applied = None
            self.log("Controller manager and feedback publishers absent")
            if self.restart:
                self.restart = False
                self.start()
        elif self.phase and self.phase != "FAULT" and now > self.deadline:
            self.log(f"{self.phase} timed out; inspect command log")
            self.phase = "FAULT"
            self.restart = False
        self.check_calibration(now)
        selection = self.selection()
        error = selection.error(self.target)
        state = self.phase or (
            "SERVO DISABLED" if matched and obs.inhibited else
            "READY" if matched and obs.healthy(obs.axes) else
            "UNKNOWN / feedback invalid" if matched else
            "DISCOVERING" if self.graph and now - self.graph.started_at < 3 else
            "UNKNOWN / stale" if self.launch or (self.graph and not self.vacant()) else "OFFLINE"
        )
        ip = obs.controllers.get("inverted_pendulum", "Unavailable") if matched else "Unavailable"
        ownership = (
            "Ownership pending / unknown" if self.launch and self.target.host and not self.launch.fresh() else
            "Owned" if self.launch else "External / read-only" if matched else "No owned launch"
        )
        if matched and self.target.host:
            ownership += " · host unverified" if not self.launch else ""
        self.header.setText(f"RISER   operator     |     {self.target.label} · domain {self.domain}     |     {state}     |     {ownership}     |     IP lifecycle: {ip}     |     Recording unavailable")
        self.target_hint.setText("Robot · commissioning_disabled:=1 · matching clean deployment required" if self.target.host else "Local Gazebo · motion controllers initially inactive")
        self.selection_hint.setText(error or "Motion mask: " + ", ".join(selection.axes))
        self.readiness["ROS graph"].setText("Live matching feedback" if matched else state)
        self.readiness["Selected axes"].setText(", ".join(selection.axes) or "None")
        calibration = "Unavailable / invalid"
        if matched:
            if obs.calibrated(selection.axes) and obs.controllers.get("calibration_controller") == "inactive":
                calibration = "Valid results"
            elif self.calibration_message:
                calibration = self.calibration_message
        elif self.calibrating:
            calibration = "Feedback stale"
        self.readiness["Calibration"].setText(calibration)
        self.readiness["Wrench acquisition"].setText(
            "Valid" if matched and now - obs.wrench_at < 1 and obs.wrench_valid else "Unavailable / invalid"
        )
        self.readiness["Model state"].setText("Lifecycle: " + ip)
        locked = bool(self.launch or self.phase)
        self.target_box.setEnabled(not locked and not self.jobs)
        for widget in (*self.modes.values(), *self.gains.values()):
            widget.setEnabled(not locked)
        self.start_button.setEnabled(bool(not locked and not error and self.vacant()))
        self.stop_button.setEnabled(bool(self.launch and self.phase not in ("STOP REQUESTED", "STOPPING", "RELEASING", "VERIFYING TEARDOWN")))
        self.restart_button.setEnabled(bool(self.launch and not self.phase and matched))
        self.calibrate_button.setEnabled(self.can_calibrate())
        self.probe_button.setEnabled(bool(self.target.host and not self.jobs))
        self.plot_button.setEnabled(bool(matched))
        if obs:
            details = (
                f"Backend: {obs.backend or 'Unknown'}\nSource stamp: {obs.source_stamp}\n"
                + "\n".join(f"{name}: {state}" for name, state in obs.controllers.items())
                + "\n\n" + "\n".join(self.graph.nodes)
            )
            if details != self.graph_text.toPlainText():
                bar = self.graph_text.verticalScrollBar()
                position = bar.value()
                self.graph_text.setPlainText(details)
                bar.setValue(position)

    def closeEvent(self, event):
        if self.launch or self.phase:
            W.QMessageBox.information(self, "Owned session", "Complete shutdown before closing the operator.")
            event.ignore()
            return
        if self.jobs:
            W.QMessageBox.information(self, "Commands running", "Close PlotJuggler or wait for commands to finish.")
            event.ignore()
            return
        self.timer.stop()
        if self.graph:
            self.graph.close()
        if self.ros:
            self.ros.try_shutdown()
        self.log_writer.close()
        event.accept()


def main():
    parser = argparse.ArgumentParser()
    targets = parser.add_mutually_exclusive_group()
    targets.add_argument("--local-gazebo", action="store_true")
    targets.add_argument("--ssh-host")
    parser.add_argument("--headless", action="store_true", help="Run Gazebo server only")
    args = parser.parse_args()
    app = W.QApplication(sys.argv[:1])
    window = Window(args.ssh_host, args.headless)
    window.show()
    result = app.exec()
    window.log_writer.worker.join(timeout=2)
    return result


if __name__ == "__main__":
    main()
