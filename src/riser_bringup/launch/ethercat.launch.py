"""Named rotary G5 axes sharing one master and the commissioned CSV scaling."""

import json
import os
from copy import deepcopy
from math import isfinite
from pathlib import Path
from tempfile import NamedTemporaryFile
from xml.sax.saxutils import escape

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    Shutdown,
    RegisterEventHandler,
)
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# R88M-K40030L-BS2: 20-bit incremental encoder (Omron G5 lineup/specification).
# reports/G5_parameter_reference.html: Pn001=0, Pn748=1, Pn749=1.
# Motor feedback + 1:1 electronic gear => one command unit per encoder count.
MOTOR_ENCODER_COUNTS_PER_REV = 1 << 20


STATES = "position velocity ready reverse_limit forward_limit digital_inputs feedback_valid statusword controlword operating_mode fault_code torque_raw torque_nm brake_release_request brake_output_feedback physical_brake discovered host_fault"


def setup(context):
    keys = [
        "master_index",
        "alias",
        "position",
        "product_code",
        "sync0_shift_ns",
        "elm_sync0_shift_ns",
        "commissioning_disabled",
        "profile_dir",
        "capture_on_start",
    ]
    values = {key: LaunchConfiguration(key).perform(context) for key in keys}
    config_directory = Path(get_package_share_directory("riser_bringup")) / "config"
    profile = yaml.safe_load((config_directory / "axes.yaml").read_text())
    axes = profile["axes"]
    bottom = axes["bottom"]
    scale = MOTOR_ENCODER_COUNTS_PER_REV / float(bottom["metres_per_revolution"])
    values.update(
        position_units_per_m=str(scale),
        velocity_units_per_m_s=str(scale),
        max_velocity_m_s=str(bottom["max_velocity_m_s"]),
        max_travel_m=str(bottom["max_travel_m"]),
    )
    backend = LaunchConfiguration("drive_backend").perform(context)
    if backend == "mock" and values["profile_dir"]:
        raise ValueError("profile_dir requires the real EtherCAT backend")
    selection = LaunchConfiguration("enabled_axes").perform(context)
    if not set(axes) <= {"bottom", "top", "torso", "hip"}:
        raise ValueError("Unknown configured axis")
    enabled = (
        [name.strip() for name in selection.split(",")]
        if selection
        else profile["enabled"]
    )
    if (
        not enabled
        or len(enabled) != len(set(enabled))
        or not set(enabled) <= set(axes)
    ):
        raise ValueError("Select unique enabled_axes from " + ", ".join(axes))
    values["configured_axes"] = ",".join(axes)
    values["enabled_axes"] = ",".join(enabled)
    config = yaml.safe_load(
        Path(LaunchConfiguration("controllers_file").perform(context)).read_text()
    )
    manager_params = config["controller_manager"]["ros__parameters"]
    feedback = LaunchConfiguration("feedback").perform(context) == "true"
    if backend == "real":
        manager_params.pop("g5_plot", None)
        config.pop("g5_plot", None)
        for key, value in {
            "cpu_affinity": 3,
            "thread_priority": 80,
            "lock_memory": True,
        }.items():
            manager_params.setdefault(key, value)
        for key in ("servo_plot_decimation", "wrench_plot_decimation"):
            decimation = int(LaunchConfiguration(key).perform(context))
            if not 0 <= decimation <= 0xffffffff:
                raise ValueError(f"{key} must be a nonnegative integer")
            values[key] = str(decimation)
        if not feedback:
            values["servo_plot_decimation"] = "0"
        allowed_cpus = os.sched_getaffinity(0)
        plot_cpu = LaunchConfiguration("plot_cpu").perform(context)
        if plot_cpu == "auto":
            manager_cpus = manager_params["cpu_affinity"]
            if isinstance(manager_cpus, int):
                manager_cpus = [manager_cpus]
            spare = allowed_cpus - set(manager_cpus)
            if spare:
                values["plot_cpu"] = str(max(spare))
        elif plot_cpu != "none":
            cpu = int(plot_cpu)
            if cpu not in allowed_cpus:
                raise ValueError("plot_cpu must be an allowed CPU")
            values["plot_cpu"] = str(cpu)
    template = config.pop("motor_profile")
    controller_type = manager_params.pop("motor_profile")
    manager_params["calibration_controller"] = {
        "type": "riser_calibration/CalibrationController"
    }
    links, joints, resources, controllers = [], [], [], ["calibration_controller"]
    if backend == "real":
        inputs = "".join(f'<state_interface name="button_{i}"/>' for i in range(1, 5))
        resources.append(f'<sensor name="digital_inputs">{inputs}</sensor>')
    states = STATES.split()
    for name in enabled:
        axis = dict(axes[name])
        axis_speed = float(axis.pop("max_velocity_m_s"))
        axis_acceleration = float(axis.pop("max_acceleration_m_s2"))
        travel_cap = float(axis.pop("max_travel_m"))
        metres_per_revolution = float(axis.pop("metres_per_revolution"))
        calibration_speed = float(axis.pop("calibration_speed_m_s"))
        calibration_travel = float(axis.pop("calibration_max_travel_m"))
        switch_span = float(axis.pop("calibration_switch_span_m"))
        limits = (axis_speed, axis_acceleration, travel_cap, metres_per_revolution,
                  calibration_speed, calibration_travel, switch_span)
        if (not all(isfinite(value) and value > 0 for value in limits)
                or calibration_speed > axis_speed or switch_span > calibration_travel):
            raise ValueError(f"Invalid motion or calibration limits for {name}")
        axis.pop("max_angular_velocity_rad_s", None)
        for key in ["position", "alias"]:
            if name == "bottom" and values[key]:
                axis[key] = int(values[key], 0)
        joint = name + "_motor"
        values[joint + "_max_velocity_m_s"] = str(axis_speed)
        values[joint + "_calibration_switch_span_m"] = str(switch_span)
        values[joint + "_units_per_m"] = str(MOTOR_ENCODER_COUNTS_PER_REV / metres_per_revolution)
        for key in ("torque_angle_fwd_coef", "torque_angle_rev_coef"):
            coefficients = axis.pop(key, [0.0] * 4)
            if not isinstance(coefficients, list) or len(coefficients) != 4:
                raise ValueError(f"{name}.{key} must contain four cubic coefficients")
            coefficients = [float(coefficient) for coefficient in coefficients]
            if not all(isfinite(coefficient) for coefficient in coefficients):
                raise ValueError(f"{name}.{key} must contain finite coefficients")
            values[f"{joint}_{key}"] = " ".join(map(str, coefficients))
        for key, value in axis.items():
            if backend == "real" and value is None:
                raise ValueError(f"Missing commissioned {name} {key}")
            values[joint + "_" + key] = str(value)
        links.append(f'<link name="{name}_carriage"/>')
        # Absolute encoder range for URDF. The commissioning budget is relative.
        joints.append(
            f'<joint name="{joint}" type="prismatic"><parent link="base"/><child link="{name}_carriage"/>'
            f'<axis xyz="0 0 1"/><limit lower="{-(2**31) / scale}" upper="{(2**31 - 1) / scale}" '
            f'velocity="{axis_speed}" effort="0"/></joint>'
        )
        initial = {
            "ready": 2,
            "feedback_valid": 1,
            "discovered": 1,
            "physical_brake": -1,
            "brake_output_feedback": -1,
        }
        interfaces = "".join(
            f'<state_interface name="{key}"><param name="initial_value">{initial.get(key, 0)}</param></state_interface>'
            if backend == "mock"
            else f'<state_interface name="{key}"/>'
            for key in states
        )
        resources.append(
            f'<joint name="{joint}"><param name="velocity_limit">{axis_speed}</param>'
            f'<param name="calibration_max_travel_m">{calibration_travel}</param>'
            f'<param name="calibration_switch_span_m">{switch_span}</param>'
            f'<param name="calibration_speed_m_s">{calibration_speed}</param>'
            '<command_interface name="velocity"/>'
            '<command_interface name="calibration_midpoint"/>'
            f'<command_interface name="calibration_half_travel"/>{interfaces}</joint>'
        )
        controller = "motor_profile" if name == "bottom" else name + "_profile"
        controllers.append(controller)
        manager_params[controller] = deepcopy(controller_type)
        config[controller] = deepcopy(template)
        config[controller]["ros__parameters"].setdefault("jog_mode", True)
        config[controller]["ros__parameters"].update(
            joint=joint,
            command_mode="velocity",
            max_velocity_m_s=axis_speed,
            max_travel_m=travel_cap,
            max_acceleration_m_s2=axis_acceleration,
        )
    for name, axis in axes.items():
        if name not in enabled:
            resources.append(
                f'<sensor name="{name}_excluded"><state_interface name="discovered"><param name="initial_value">0</param></state_interface></sensor>'
            )
        if name not in enabled and axis.get("serial"):
            for key in ("position", "serial", "alias"):
                values[name + "_motor_" + key] = str(axis[key])
    if backend == "real" and "bottom" in enabled:
        angular_speed_cap = float(bottom["max_angular_velocity_rad_s"])
        if not isfinite(angular_speed_cap) or angular_speed_cap <= 0:
            raise ValueError("Invalid footplate angular speed cap")
        model = (
            Path(get_package_share_directory("riser_bringup"))
            / "urdf/model/kinematics.yaml"
        )
        pitch = json.loads(model.read_text())["joints"]["foot_pitch"]
        # This URDF joint represents the reported mechanism angle. The driver
        # still evaluates the transmission in the raw CAD pitch coordinates.
        axis = " ".join(str(-value) for value in pitch["axis"])
        lower, upper = -pitch["upper"], -pitch["lower"]
        links.append('<link name="foot_platform"/>')
        joints.append(
            '<joint name="foot_plate_pitch" type="revolute">'
            f'<parent link="base"/><child link="foot_platform"/><axis xyz="{axis}"/>'
            f'<limit lower="{lower}" upper="{upper}" '
            f'velocity="{angular_speed_cap}" effort="{pitch["effort"]}"/></joint>'
        )
        gain = float(LaunchConfiguration("footplate_position_gain_s_inv").perform(context))
        if not isfinite(gain) or gain < 0:
            raise ValueError("Footplate position gain must be finite and nonnegative")
        values.update(
            footplate_lower_rad=str(pitch["lower"]),
            footplate_upper_rad=str(pitch["upper"]),
            footplate_rate_rad_s=str(angular_speed_cap),
            footplate_position_gain_s_inv=str(gain),
        )
        position_command = '<command_interface name="position"/>' if gain > 0 else ""
        resources.append(
            f'<joint name="foot_plate_pitch">{position_command}'
            '<command_interface name="velocity"/>'
            f'<param name="lower">{lower}</param><param name="upper">{upper}</param>'
            f'<param name="velocity_limit">{angular_speed_cap}</param>'
            '<state_interface name="position"/>'
            '<state_interface name="velocity"/><state_interface name="valid"/>'
            '<state_interface name="reverse_limit"/><state_interface name="forward_limit"/></joint>'
        )
        for name, mode in [("angle_profile", "velocity"), ("angle_position_profile", "position")]:
            if mode == "position" and gain == 0:
                continue
            controllers.append(name)
            manager_params[name] = deepcopy(controller_type)
            config[name] = deepcopy(template)
            config[name]["ros__parameters"].update(
                joint="foot_plate_pitch",
                jog_mode=True,
                command_mode=mode,
            )
    pendulum_mode = LaunchConfiguration("pendulum_mode").perform(context)
    ml_separation = profile.get("ml_max_separation_m")
    ml_enabled = backend == "real" and {"torso", "hip"} <= set(enabled) and ml_separation is not None
    if ml_enabled:
        ml = json.loads(Path(LaunchConfiguration("coordinates_file").perform(context)).read_text())["ml"]
        anthropometry = ml["anthropometry"]
        angle, rate, separation = map(float, (ml["limit_rad"], ml["velocity_rad_s"], ml_separation))
        if not all(isfinite(value) and value > 0 for value in (angle, rate, separation)):
            raise ValueError("Invalid ML angle, rate, or separation limit")
        fields = ("participant_height_m", "com_height_per_height", "leg_length_per_height",
                  "leg_com_from_ankle_per_height", "single_leg_mass_fraction",
                  "pelvis_mass_fraction", "torso_mass_fraction")
        values.update(
            ml_anthropometry=" ".join(str(anthropometry[field]) for field in fields),
            ml_lower_rad=str(-angle), ml_upper_rad=str(angle),
            ml_rate_rad_s=str(rate), ml_max_separation_m=str(separation),
        )
        links.append('<link name="ml_coordinate"/>')
        joints.append(
            '<joint name="ml_angle" type="revolute"><parent link="base"/>'
            '<child link="ml_coordinate"/><axis xyz="-1 0 0"/>'
            f'<limit lower="{-angle}" upper="{angle}" velocity="{rate}" effort="0"/></joint>'
        )
        resources.append(
            f'<joint name="ml_angle"><param name="velocity_limit">{rate}</param>'
            '<command_interface name="velocity"/><state_interface name="position"/>'
            '<state_interface name="velocity"/><state_interface name="valid"/>'
            '<state_interface name="separation_limit"/>'
            '<state_interface name="reverse_limit"/><state_interface name="forward_limit"/></joint>'
        )
        controllers.append("ml_profile")
        manager_params["ml_profile"] = deepcopy(controller_type)
        config["ml_profile"] = deepcopy(template)
        config["ml_profile"]["ros__parameters"].update(
            joint="ml_angle",
            command_mode="velocity",
            jog_mode=True,
            max_velocity_rad_s=rate,
            max_travel_m=min(angle, 0.0872664626),  # 5 degrees
            max_acceleration_m_s2=0.5,
        )
    wrench_enabled = LaunchConfiguration("force_plates").perform(context) == "true"
    if pendulum_mode == "ml" and not (ml_enabled and wrench_enabled):
        raise ValueError("ML pendulum requires commissioned hip and torso ML and force_plates:=true")
    if backend == "real" and not wrench_enabled:
        values["wrench_plot_decimation"] = "0"
    if wrench_enabled:
        if backend != "real":
            raise ValueError("ELM3604 force plates require the real backend")
        bringup_config = yaml.safe_load((config_directory / "controllers.yaml").read_text())
        for name in ("ankle_wrench", "inverted_pendulum"):
            manager_params[name] = bringup_config["controller_manager"]["ros__parameters"][name]
            config[name] = bringup_config[name]
        config["ankle_wrench"]["ros__parameters"].update(
            read_time_interface="RiserSystem/read_time", right_plate_enabled=False,
            fixed_flat_footplate=True,
        )
        if values["profile_dir"] or values["wrench_plot_decimation"] != "0":
            prefix = "ankle_wrench_capture"
            config["ankle_wrench"]["ros__parameters"]["cycle_capture_prefix"] = prefix
            fields = (
                "force.x force.y force.z torque.x torque.y torque.z sample_time valid "
                "subject_mass_kg torque.x_before_perturbation multisine_enabled "
                "csv_playing tare_or_mass_active configuration_revision updated"
            )
            interfaces = "".join(
                f'<command_interface name="{field}"/>' for field in fields.split()
            )
            resources.append(
                f'<gpio name="{prefix}">{interfaces}<state_interface name="active"/></gpio>'
            )
        balance = config["inverted_pendulum"]["ros__parameters"]
        footplate_enabled = "bottom" in enabled
        available_modes = [mode for mode, available in
                           (("footplate", footplate_enabled), ("ml", ml_enabled))
                           if available]
        mode = pendulum_mode or balance.get("mode", "footplate")
        if not pendulum_mode and mode not in available_modes and available_modes:
            mode = available_modes[0]
        if pendulum_mode and mode not in available_modes:
            raise ValueError(f"No {mode} pendulum command interface in this launch")
        if mode in available_modes:
            balance.update(mode=mode, read_time_interface="RiserSystem/read_time_monotonic")
            if mode == "ml":
                balance["height"] = float(anthropometry["participant_height_m"])
            controllers.append("inverted_pendulum")
        calibration_file = config_directory / "force_plate_wrench_calibration.yaml"
        calibration = yaml.safe_load(calibration_file.read_text())
        serial = str(calibration["plates"]["left"]["serial_number"])
        bridge = calibration["bridge_calibration"]
        matrix = bridge["inverse_sensitivity_si_by_serial"][serial]
        if len(matrix) != 6 or any(len(row) != 6 for row in matrix):
            raise ValueError("Left force-plate calibration requires a 6 × 6 matrix")
        values["elm_left_matrix"] = " ".join(str(value) for row in matrix for value in row)
        gains, excitation = bridge["msa6_gain"], bridge["msa6_excitation_v"]
        if len(gains) != 3 or len(excitation) != 3 or any(
            not isfinite(value) or value <= 0 for value in [*gains, *excitation]
        ):
            raise ValueError("MSA-6 gain and excitation need three positive values each")
        values["elm_gain_excitation"] = " ".join(
            str(gain * volts) for gain, volts in zip(gains, excitation)
        )
        fields = "force.x force.y force.z torque.x torque.y torque.z live_mask valid"
        interfaces = "".join(
            f'<state_interface name="{field}"/>' for field in fields.split()
        )
        resources.append(f'<sensor name="left_force_plate">{interfaces}</sensor>')
    manager_env = {"MALLOC_ARENA_MAX": "2"} if backend == "real" else {}
    igh_library_dir = LaunchConfiguration("igh_library_dir").perform(context)
    if backend == "real" and igh_library_dir:
        library_dir = Path(igh_library_dir).expanduser().resolve()
        if not (library_dir / "libethercat.so.1").is_file():
            raise ValueError("igh_library_dir must contain libethercat.so.1")
        manager_env["LD_LIBRARY_PATH"] = os.pathsep.join(
            filter(None, (str(library_dir), os.environ.get("LD_LIBRARY_PATH")))
        )
    if values["profile_dir"]:
        values["profile_controllers"] = " ".join(
            sorted(name for name, spec in manager_params.items()
                   if isinstance(spec, dict) and "type" in spec)
        )
        timing = Path(get_package_prefix("riser_hardware")) / "lib/libriser_controller_timing.so"
        manager_env["LD_PRELOAD"] = " ".join(
            filter(None, (str(timing), os.environ.get("LD_PRELOAD")))
        )
    parameters = "".join(
        f'<param name="{key}">{escape(value)}</param>'
        for key, value in values.items()
        if value
    )
    driver = (
        "riser_hardware/RiserSystem"
        if backend == "real"
        else "mock_components/GenericSystem"
    )
    description = f"""<robot name="g5_bench"><link name="base"/>{"".join(links + joints)}
      <ros2_control name="RiserSystem" type="system"><hardware><plugin>{driver}</plugin>{parameters}
      <param name="calculate_dynamics">true</param><param name="cycle_ns">1000000</param></hardware>
      {"".join(resources)}</ros2_control></robot>"""
    with NamedTemporaryFile(mode="w", suffix=".yaml", delete=False) as file:
        yaml.safe_dump(config, file)
        config = file.name
    publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": ParameterValue(description, value_type=str)}],
        remappings=[("joint_states", "/g5_plot/joint_states")],
        output="screen",
    )

    def manager_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            raise RuntimeError(
                f"G5 controller manager exited with status {event.returncode}"
            )
        return [Shutdown(reason="G5 controller manager exited")]

    manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[config],
        additional_env=manager_env,
        remappings=[("robot_description", "/robot_description")],
        output="screen",
        on_exit=manager_exit,
    )
    nodes = [
        RegisterEventHandler(
            OnShutdown(
                on_shutdown=[
                    OpaqueFunction(
                        function=lambda context: Path(config).unlink(missing_ok=True)
                    )
                ]
            )
        ),
        publisher,
        manager,
    ]
    active = ["g5_plot"] if backend == "mock" and feedback else []
    if wrench_enabled:
        active.append("ankle_wrench")
    if active:
        nodes.append(
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[*active, "--param-file", config],
                output="screen",
            )
        )
    if (
        values["commissioning_disabled"] == "0"
        or LaunchConfiguration("load_motion_inactive").perform(context) == "true"
    ):
        nodes.append(
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[*controllers, "--inactive", "--param-file", config],
                output="screen",
            )
        )
    return nodes


def generate_launch_description():
    args = [DeclareLaunchArgument(key, default_value="0") for key in ["master_index"]]
    args += [
        DeclareLaunchArgument(
            "load_motion_inactive", default_value="false", choices=["true", "false"]
        ),
        DeclareLaunchArgument(
            "feedback", default_value="true", choices=["true", "false"]
        ),
        DeclareLaunchArgument(
            "drive_backend", default_value="real", choices=["real", "mock"]
        ),
        DeclareLaunchArgument(
            "profile_dir", default_value="",
            description="Write per-cycle EtherCAT MCAP bags under this directory.",
        ),
        DeclareLaunchArgument(
            "capture_on_start", default_value="true", choices=["true", "false"],
            description="Start capture with hardware or wait for the console's Start button.",
        ),
        DeclareLaunchArgument("enabled_axes", default_value=""),
        DeclareLaunchArgument("servo_plot_decimation", default_value="40"),
        DeclareLaunchArgument("wrench_plot_decimation", default_value="40"),
        DeclareLaunchArgument("plot_cpu", default_value="auto"),
        DeclareLaunchArgument("igh_library_dir", default_value=""),
        DeclareLaunchArgument("position", default_value=""),
        DeclareLaunchArgument("alias", default_value=""),
        DeclareLaunchArgument("sync0_shift_ns", default_value="650000"),
        DeclareLaunchArgument("elm_sync0_shift_ns", default_value="0"),
    ]
    args += [
        DeclareLaunchArgument(
            "commissioning_disabled", default_value="1", choices=["0", "1"]
        )
    ]
    args += [DeclareLaunchArgument("product_code", default_value="0x00000004")]
    args += [
        DeclareLaunchArgument(
            "controllers_file",
            default_value=str(
                Path(get_package_share_directory("riser_motion"))
                / "config/controllers.yaml"
            ),
        )
    ]
    args.append(
        DeclareLaunchArgument("force_plates", default_value="false", choices=["true", "false"])
    )
    args.append(DeclareLaunchArgument("pendulum_mode", default_value="",
                                      choices=["", "footplate", "backboard", "ml"]))
    args.append(DeclareLaunchArgument(
        "coordinates_file",
        default_value=str(Path(get_package_share_directory("riser_bringup")) /
                          "config/control_coordinates.json"),
    ))
    args.append(DeclareLaunchArgument("footplate_position_gain_s_inv", default_value="0"))
    return LaunchDescription(args + [OpaqueFunction(function=setup)])
