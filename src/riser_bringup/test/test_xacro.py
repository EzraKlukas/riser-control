"""ROS-installed Xacro acceptance checks for the angular interface boundary."""

from pathlib import Path
import json
import xml.etree.ElementTree as E
from ament_index_python.packages import get_package_share_directory
import xacro
import pytest
import yaml


def test_angular_interfaces_and_shared_geometry():
    share = Path(get_package_share_directory("riser_bringup"))
    axes = yaml.safe_load((share / "config/axes.yaml").read_text())["axes"]
    signatures = []
    plugins = {
        "none": None,
        "mock": "mock_components/GenericSystem",
        "gazebo": "riser_gazebo/AngularSystem",
    }
    for backend, plugin in plugins.items():
        for mode in ["position", "velocity"]:
            root = E.fromstring(
                xacro.process_file(
                    str(share / "urdf/riser.urdf.xacro"),
                    mappings={"backend": backend, "command_mode": mode},
                ).toxml()
            )
            control = root.find("ros2_control")
            if plugin is None:
                assert control is None
            else:
                assert control.find("hardware/plugin").text == plugin
                expected = ["backboard_pitch", "foot_plate_pitch", "ml_angle"]
                assert [j.get("name") for j in control.findall("joint")] == expected
                expected_gpios = ["top_motor", "torso_motor", "hip_motor", "bottom_motor"] if backend == "gazebo" else []
                assert [g.get("name") for g in control.findall("gpio")] == expected_gpios
                expected_sensors = ["left_force_plate", "right_force_plate", "digital_inputs"] if backend == "gazebo" else []
                assert [s.get("name") for s in control.findall("sensor")] == expected_sensors
                for name in expected_gpios:
                    assert root.find(f"joint[@name='{name}']") is None
                if backend == "gazebo":
                    motor_order = ("top", "torso", "hip", "bottom")
                    spans = control.findtext("hardware/param[@name='motor_switch_spans_m']")
                    assert list(map(float, spans.split())) == [
                        axes[axis]["calibration_switch_span_m"] for axis in motor_order
                    ]
                    for axis in motor_order:
                        gpio = control.find(f"gpio[@name='{axis}_motor']")
                        for key in ("calibration_switch_span_m", "calibration_speed_m_s",
                                    "calibration_max_travel_m"):
                            assert float(gpio.findtext(f"param[@name='{key}']")) == axes[axis][key]
                        assert float(gpio.findtext("param[@name='velocity_limit']")) == axes[axis]["max_velocity_m_s"]
                for j in control.findall("joint") + control.findall("gpio"):
                    commands = ["position", "velocity"] if backend == "gazebo" else [mode]
                    if j.tag == "gpio":
                        commands += ["calibration_midpoint", "calibration_half_travel"]
                    assert [x.get("name") for x in j.findall("command_interface")] == commands
                    for parameter in ("lower", "upper", "velocity_limit"):
                        assert j.find(f"param[@name='{parameter}']") is not None
                    states = ["position", "velocity", "effort"]
                    if j.tag == "gpio":
                        states += ["ready", "feedback_valid"]
                    if backend == "gazebo":
                        states += ["reverse_limit", "forward_limit"]
                        if j.tag == "joint":
                            states += ["valid"]
                        if j.get("name") == "ml_angle":
                            states += ["separation_limit"]
                    assert [x.get("name") for x in j.findall("state_interface")] == states
            for limit in root.findall("joint/limit"):
                limit.attrib.pop("velocity", None)
            # Gazebo uses symmetric foot travel. Other geometry matches.
            root.find("joint[@name='foot_plate_pitch']/limit").attrib.pop("lower")
            signatures.append([E.tostring(j) for j in root.findall("joint")])
    assert all(s == signatures[0] for s in signatures)


@pytest.mark.parametrize(
    ("axes", "motors", "angles"),
    [
        ("bottom", ["bottom_motor"], ["foot_plate_pitch"]),
        ("torso", ["torso_motor"], []),
        ("torso,hip", ["torso_motor", "hip_motor"], ["ml_angle"]),
    ],
)
def test_gazebo_enabled_axes(axes, motors, angles):
    share = Path(get_package_share_directory("riser_bringup"))
    root = E.fromstring(xacro.process_file(
        str(share / "urdf/riser.urdf.xacro"),
        mappings={"backend": "gazebo", "enabled_axes": axes},
    ).toxml())
    control = root.find("ros2_control")
    assert [gpio.get("name") for gpio in control.findall("gpio")] == motors
    assert [joint.get("name") for joint in control.findall("joint")
            if joint.find("command_interface") is not None] == angles
    limits = control.find("hardware/param[@name='motor_limits']").text.split()
    assert len(limits) == 12
    # The full physical model and wrench inputs remain present.
    assert root.find("joint[@name='backboard_pitch']") is not None
    assert control.find("joint[@name='foot_plate_pitch']/state_interface[@name='position']") is not None
    assert len(control.findall("sensor")) == 3
    digital = control.find("sensor[@name='digital_inputs']")
    assert [state.get("name") for state in digital.findall("state_interface")] == [
        f"button_{i}" for i in range(1, 5)
    ]
    assert digital.find("command_interface") is None


def test_independent_sensing_paths_and_contact_geometry():
    share = Path(get_package_share_directory("riser_bringup"))
    root = E.fromstring(
        xacro.process_file(
            str(share / "urdf/riser.urdf.xacro"), mappings={"backend": "gazebo"}
        ).toxml()
    )
    plugin = root.find("gazebo/plugin")
    assert plugin.get("filename") == "libriser_gazebo_system.so"
    assert plugin.get("name") == "riser_gazebo::PhysicsClockControlPlugin"
    assert len(root.findall(".//visual")) == 11
    assert len(root.findall(".//collision")) == 4
    assert root.find("link[@name='foot_platform']/collision") is None
    for side in ["left", "right"]:
        name = side + "_force_plate"
        j = root.find("joint[@name='%s_sensor_joint']" % name)
        assert j.get("type") == "fixed"
        assert j.find("parent").get("link") == "foot_platform"
        assert j.find("child").get("link") == name
        gz = root.find("gazebo[@reference='%s_sensor_joint']" % name)
        assert gz.find("preserveFixedJoint").text == "true"
        assert gz.find("sensor/pose").text == "0 0 0 0 0 0"
        assert gz.find("sensor/force_torque/frame").text == "sensor"
        assert float(gz.find("sensor/update_rate").text) == 1000.
        assert root.find("link[@name='%s']/collision" % name) is not None
        sensor = root.find(f"ros2_control/sensor[@name='{name}']")
        assert sensor.find("command_interface") is None
        assert [s.get("name") for s in sensor.findall("state_interface")] == [
            "force.x", "force.y", "force.z", "torque.x", "torque.y", "torque.z",
            "valid",
        ]
        assert sensor.find("param[@name='gz_topic']").text == gz.find("sensor/topic").text
        assert float(sensor.find("param[@name='sample_timeout']").text) > 0


def test_direct_pitch_model():
    share = Path(get_package_share_directory("riser_bringup"))
    for mode in ["position", "velocity"]:
        direct = E.fromstring(
            xacro.process_file(
                str(share / "urdf/riser.urdf.xacro"),
                mappings={"backend": "gazebo", "command_mode": mode},
            ).toxml()
        )
        assert len(direct.findall("link")) == 11
        assert direct.find("joint[@name='top_rod_hinge']") is None
        assert direct.find("joint[@name='bottom_rod_hinge']") is None
        assert direct.find(".//hardware/param[@name='pitch_drive']") is None


@pytest.mark.parametrize(
    "backend, mode",
    [
        ("gazebo", "actuator_position"),
        ("gazebo", "actuator_velocity"),
        ("gazebo", "position"),
        ("mock", "position"),
    ],
)
def test_backend_velocity_limits(backend, mode):
    share = Path(get_package_share_directory("riser_bringup"))
    model = str(share / "urdf/riser.urdf.xacro")
    mappings = {"backend": backend, "command_mode": mode}
    root = E.fromstring(xacro.process_file(model, mappings=mappings).toxml())
    model_config = json.loads((share / "urdf/model/kinematics.yaml").read_text())
    k = model_config["joints"]
    if backend == "gazebo":
        foot = model_config["gazebo_foot_travel"]
        k["foot_pitch"].update(lower=foot["lower_pitch_rad"], upper=foot["upper_pitch_rad"])
    for name, axis in (
        ("backboard_pitch", "frame_pitch"),
        ("torso_lateral", "torso_lateral"),
        ("hip_lateral", "hip_lateral"),
        ("foot_plate_pitch", "foot_pitch"),
    ):
        physical = root.find(f"joint[@name='{name}']/limit")
        config = k[axis]
        expected = config["velocity"]
        if backend == "gazebo":
            expected = config["upper"] - config["lower"]
        assert float(physical.get("velocity")) == expected
        assert float(physical.get("lower")) == config["lower"]
        assert float(physical.get("upper")) == config["upper"]
        if name in ("backboard_pitch", "foot_plate_pitch"):
            control = root.find(f"ros2_control/joint[@name='{name}']")
            command_rate = 0.15 if backend == "gazebo" and name == "foot_plate_pitch" else expected
            assert float(control.find("param[@name='velocity_limit']").text) == command_rate
            if backend == "gazebo" and name == "foot_plate_pitch":
                assert float(control.find("param[@name='lower']").text) == -config["upper"]
                assert float(control.find("param[@name='upper']").text) == -config["lower"]


def test_neutral_frames_and_geometric_limits():
    share = Path(get_package_share_directory("riser_bringup"))
    k = json.loads((share / 'urdf/model/kinematics.yaml').read_text())
    c = json.loads((share / 'config/control_coordinates.json').read_text())
    root = E.fromstring(xacro.process_file(str(share / 'urdf/riser.urdf.xacro'),
        mappings={'backend': 'gazebo'}).toxml())
    hardware = root.find('ros2_control/hardware')
    axes = ['frame_pitch', 'torso_lateral', 'hip_lateral', 'foot_pitch']
    assert list(map(float, hardware.find("param[@name='neutral_cad']").text.split())) == [
        k['neutral_cad'][axis] for axis in axes]
    backboard = root.find("joint[@name='backboard_pitch']")
    assert list(map(float, backboard.find('origin').get('rpy').split())) == [0, 0, 0]
    assert float(backboard.find('limit').get('upper')) == k['joints']['frame_pitch']['upper']
    assert float(root.find(
        "ros2_control/joint[@name='backboard_pitch']/param[@name='upper']").text) == k['joints']['frame_pitch']['upper']
    for name in ('torso', 'hip'):
        joint = root.find(f"joint[@name='{name}_lateral']")
        y = float(joint.find('origin').get('xyz').split()[1])
        contact = root.find(f"link[@name='{name}_carriage']/collision/origin")
        assert abs(y + float(contact.get('xyz').split()[1])) < 1e-12
        assert float(joint.find('limit').get('upper')) == .335
    ml = root.find("joint[@name='ml_angle']/limit")
    assert float(ml.get('upper')) == c['ml']['limit_rad']
    a = c["ml"]["anthropometry"]
    leg = a["leg_length_per_height"]
    gain = a["participant_height_m"] * leg * a["com_height_per_height"] / (
        2 * a["single_leg_mass_fraction"] * a["leg_com_from_ankle_per_height"]
        + (a["pelvis_mass_fraction"] + a["torso_mass_fraction"]) * leg
    )
    slide_rates = [
        float(root.find(f"joint[@name='{axis}_lateral']/limit").get("velocity"))
        for axis in ("hip", "torso")
    ]
    assert float(ml.get("velocity")) == min(c["ml"]["velocity_rad_s"], min(slide_rates) / gain)
    ml_control = root.find("ros2_control/joint[@name='ml_angle']")
    assert float(ml_control.find("param[@name='velocity_limit']").text) == float(ml.get('velocity'))


@pytest.mark.parametrize("backend", ["mock", "gazebo"])
@pytest.mark.parametrize("mode", ["effort", "acceleration"])
def test_unsupported_command_is_rejected(backend, mode):
    share = Path(get_package_share_directory("riser_bringup"))
    with pytest.raises(xacro.XacroException, match=mode):
        xacro.process_file(
            str(share / "urdf/riser.urdf.xacro"),
            mappings={"backend": backend, "command_mode": mode},
        )


@pytest.mark.parametrize("mode", ["angular_position", "angular_velocity", "actuator_position", "actuator_velocity"])
def test_gazebo_startup_modes(mode):
    share = Path(get_package_share_directory("riser_bringup"))
    root = E.fromstring(xacro.process_file(str(share / "urdf/riser.urdf.xacro"),
        mappings={"backend": "gazebo", "command_mode": mode}).toxml())
    assert root.find("ros2_control/hardware/param[@name='command_mode']").text == mode
    assert len(root.findall("ros2_control/joint")) == 3
    assert len(root.findall("ros2_control/gpio")) == 4
    resources = root.findall("ros2_control/joint") + root.findall("ros2_control/gpio")
    assert sum(len(r.findall("command_interface")) for r in resources) == 22
    model_config = json.loads((share / "urdf/model/kinematics.yaml").read_text())
    k = model_config["joints"]
    stroke = model_config["gazebo_foot_travel"]["stroke_limit_m"]
    k["bottom_actuator"].update(lower=-stroke, upper=stroke)
    drive_speeds = {"top_motor": 0.40, "torso_motor": 0.30,
                    "hip_motor": 0.30, "bottom_motor": 0.15}
    for gpio in root.findall("ros2_control/gpio"):
        limits = k[gpio.get("name").replace("_motor", "_actuator")]
        for key in ("lower", "upper"):
            assert float(gpio.find(f"param[@name='{key}']").text) == limits[key]
        assert float(gpio.find("param[@name='velocity_limit']").text) == drive_speeds[gpio.get("name")]
    motor_limits = root.findtext("ros2_control/hardware/param[@name='motor_limits']")
    assert list(map(float, motor_limits.split()))[2::3] == list(drive_speeds.values())
