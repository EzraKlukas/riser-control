"""Opt-in offscreen lifecycle integration with the existing Gazebo backend.

Run in a sourced Jazzy workspace using an unused local-only ROS domain.
"""
import time

from PySide6.QtWidgets import QApplication, QScrollArea
from riser_operator.app import Window


def main():
    app = QApplication([])
    window = Window(headless=True)
    window.show()

    def until(condition, seconds, label):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            app.processEvents()
            if condition():
                print(label, flush=True)
                return
            time.sleep(.03)
        raise AssertionError(f"{label}: {window.header.text()}\n{window.output.toPlainText()[-4000:]}")

    try:
        until(lambda: window.start_button.isEnabled(), 12, "Offline start available")
        for width, height in ((1280, 800), (1440, 900)):
            window.resize(width, height)
            app.processEvents()
            sidebar = window.findChildren(QScrollArea)[0]
            assert sidebar.verticalScrollBar().maximum() == 0
            print(f"Sidebar fits {width}×{height}", flush=True)
        window.start()
        until(window.can_calibrate, 150, "Gazebo feedback and inactive calibration")
        assert window.graph.observation.axes == {"bottom"}
        window.calibrate()
        until(lambda: window.graph.observation.controllers.get("calibration_controller") == "active",
              15, "Calibration active")
        until(lambda: window.graph.observation.calibrated(("bottom",))
              and window.graph.observation.controllers.get("calibration_controller") == "inactive",
              365, "Calibration valid and inactive")
        token = window.token
        window.request_restart()
        until(lambda: window.token != token and window.can_calibrate(),
              170, "New owned Gazebo session observed")
    finally:
        window.restart = False
        if window.launch:
            window.shutdown()
        until(lambda: window.launch is None and not window.phase, 60, "Owned shutdown verified")
        window.close()


if __name__ == "__main__":
    main()
