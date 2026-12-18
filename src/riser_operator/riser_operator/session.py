"""Stage 1 configuration and observed-session contracts."""
from dataclasses import dataclass, field
import shlex
import time
import xml.etree.ElementTree as ET


MODES = {
    "footplate": ("bottom",),
    "ml": ("hip", "torso"),
    "backboard": ("top",),
}


@dataclass(frozen=True)
class Target:
    host: str | None = None

    @property
    def label(self):
        return self.host or "Gazebo · local"

    def argv(self, command, domain):
        if not self.host:
            return list(command)
        script = (
            'cd "$HOME/riser-control" && source /opt/ros/jazzy/setup.bash'
            ' && source install/setup.bash && export ROS_DOMAIN_ID='
            + str(int(domain)) + " && exec " + shlex.join(command)
        )
        return [
            "ssh", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
            "-o", "ConnectTimeout=5", "--", self.host,
            shlex.join(["bash", "-c", script]),
        ]


@dataclass(frozen=True)
class Selection:
    modes: tuple[str, ...]
    gains: tuple[int, ...]

    @property
    def axes(self):
        return tuple(axis for mode in self.modes for axis in MODES[mode])

    def error(self, target):
        if not self.modes:
            return "Select a pendulum angle."
        if target.host and target.host != "riserms":
            return "Robot execution requires the approved riserms alias."
        if target.host and "bottom" not in self.axes:
            return "The current real bus requires the bottom motor."
        if len(self.modes) != 1:
            return "Combined model modes are reserved."
        if any(gain != 1 for gain in self.gains):
            return "Motor angle gains other than +1 are reserved."
        return ""

    def launch(self, target, token):
        error = self.error(target)
        if error:
            raise ValueError(error)
        if target.host:
            raise ValueError("Robot launch ownership is unavailable in this checkpoint.")
        return [
            "ros2", "launch", "riser_bringup", "control.launch.py",
            "backend:=gazebo", "motion:=true", "plot:=false",
            "plot_telemetry:=true", "wrench_input:=false",
            "enabled_axes:=" + ",".join(self.axes),
            "pendulum_mode:=" + self.modes[0], "operator_session:=" + token,
        ]


@dataclass
class Observation:
    backend: str = ""
    token: str = ""
    inhibited: bool = False
    axes: set = field(default_factory=set)
    controllers: dict = field(default_factory=dict)
    claims: dict = field(default_factory=dict)
    motors: dict = field(default_factory=dict)
    calibration: dict = field(default_factory=dict)
    feedback_at: float = 0
    graph_at: float = 0
    wrench_at: float = 0
    wrench_valid: bool = False
    source_stamp: str = ""
    graph_unique: bool = False

    def description(self, xml):
        root = ET.fromstring(xml)
        control = root.find("ros2_control")
        if control is None:
            raise ValueError("Missing ros2_control description")
        plugin = control.findtext("hardware/plugin")
        self.backend = {
            "riser_gazebo/AngularSystem": "gazebo",
            "riser_hardware/RiserSystem": "real",
            "mock_components/GenericSystem": "mock",
        }.get(plugin, "")
        self.inhibited = (
            self.backend == "real"
            and control.findtext("hardware/param[@name='commissioning_disabled']") == "1"
        )
        self.axes = {
            joint.attrib["name"].removesuffix("_motor")
            for joint in control
            if joint.tag in ("joint", "gpio")
            and joint.attrib["name"].endswith("_motor")
            and joint.findall("command_interface")
        }
        self.token = root.get("operator_session", "")

    def fresh(self, now=None):
        now = time.monotonic() if now is None else now
        return (
            self.graph_unique and now - self.graph_at < 3
            and now - self.feedback_at < 1
        )

    def matched(self, target, token="", now=None):
        return (
            self.fresh(now)
            and self.backend == ("real" if target.host else "gazebo")
            and (not token or self.token == token)
        )

    def healthy(self, axes):
        return bool(axes) and all(
            self.motors.get(axis + "_motor", {}).get("feedback_valid") == 1
            and self.motors.get(axis + "_motor", {}).get("ready") in (1, 2)
            for axis in axes
        )

    def calibrated(self, axes):
        return bool(axes) and all(self.calibration.get(axis) is True for axis in axes)
