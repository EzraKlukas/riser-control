"""Named rotary G5 axes sharing one master and the commissioned CSV scaling."""

import json
import os
from copy import deepcopy
from math import isfinite
from pathlib import Path
from tempfile import NamedTemporaryFile
from xml.sax.saxutils import escape, quoteattr

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# R88M-K40030L-BS2: 20-bit incremental encoder (Omron G5 lineup/specification).
# reports/G5_parameter_reference.html: Pn001=0, Pn748=1, Pn749=1.
# Motor feedback + 1:1 electronic gear => one command unit per encoder count.
MOTOR_ENCODER_COUNTS_PER_REV = 1 << 20


STATES = (
    "position velocity ready reverse_limit forward_limit digital_inputs feedback_valid "
    "statusword controlword operating_mode fault_code torque_raw torque_nm "
    "brake_release_request brake_output_feedback physical_brake discovered host_fault "
    "position_counts velocity_counts_s target_velocity_counts_s commanded_mode torque_offset_raw"
)
COMMANDS = (
    "velocity calibration_midpoint calibration_half_travel "
    "controlword_request mode_request torque_offset_nm"
)


def terminal_positions(context, profile, name):
    key = name + "_positions"
    override = LaunchConfiguration(key).perform(context)
    if override == "none":
        return []
    positions = (
        [int(position.strip()) for position in override.split(",")]
        if override
        else profile.get(key, [])
    )
    if (not isinstance(positions, list)
            or any(type(position) is not int or not 0 <= position <= 65535
                   for position in positions)
            or len(set(positions)) != len(positions)):
        raise ValueError(f"Select unique absolute {name.upper()} ring positions, or none")
    return positions


def field_terminal_resources(context, profile):
    resources = []
    for name, count in (("ed4072", 2), ("el2124", 4)):
        states = ["pdo_valid", "output_fault"]
        commands = []
        for i in range(1, count + 1):
            if name == "ed4072":
                states.extend((f"output_{i}_sent_v", f"output_{i}_status"))
                commands.append(f"output_{i}_v")
            else:
                states.append(f"output_{i}_sent")
                commands.append(f"output_{i}")
        interfaces = "".join(f'<state_interface name="{key}"/>' for key in states)
        interfaces += "".join(f'<command_interface name="{key}"/>' for key in commands)
        for position in terminal_positions(context, profile, name):
            resources.append(f'<gpio name="{name}_{position}">{interfaces}</gpio>')
    return resources


def force_plate_calibration(calibration, side):
    plate = calibration["plates"][side]
    serial = str(plate["serial_number"])
    matrix = calibration["bridge_calibration"]["inverse_sensitivity_si_by_serial"][serial]
    if len(matrix) != 6 or any(len(row) != 6 for row in matrix):
        raise ValueError(f"{side} force-plate calibration requires a 6 × 6 matrix")
    coefficients = [value for row in matrix for value in row]
    gains = plate["amplifier_gain_v_per_v"]
    excitation = plate["excitation_v"]
    if len(gains) != 6 or any(not isfinite(value) or value <= 0
                              for value in [*gains, excitation]):
        raise ValueError(f"{side} force plate requires six positive gains and excitation")
    offset = plate["surface_center_to_transducer_origin_m"]
    if len(offset) != 3 or any(not isfinite(value) for value in offset):
        raise ValueError(f"{side} force-plate origin offset requires three finite values")
    gain_times_excitation = [gain * excitation for gain in gains]
    return " ".join(str(value) for value in [*coefficients, *gain_times_excitation, *offset])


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
    profile = yaml.safe_load(
        Path(LaunchConfiguration("axes_file").perform(context)).expanduser().read_text()
    )
    axes = profile["axes"]
    backend = LaunchConfiguration("drive_backend").perform(context)
    if backend == "mock" and values["profile_dir"]:
        raise ValueError("profile_dir requires the real EtherCAT backend")
    selection = LaunchConfiguration("enabled_axes").perform(context)
    if not set(axes) <= {"bottom", "top", "torso", "hip"}:
        raise ValueError("Unknown configured axis")
    enabled = (
        list(axes) if selection == "all"
        else [name.strip() for name in selection.split(",")]
        if selection
        else profile["enabled"]
    )
    if (
        not enabled
        or len(enabled) != len(set(enabled))
        or not set(enabled) <= set(axes)
    ):
        raise ValueError("Select unique enabled_axes from " + ", ".join(axes))
    default_axis = axes.get("bottom", axes[enabled[0]])
    scale = float(default_axis.get(
        "command_units_per_revolution", MOTOR_ENCODER_COUNTS_PER_REV
    )) / float(default_axis["metres_per_revolution"])
    values.update(
        position_units_per_m=str(scale),
        velocity_units_per_m_s=str(scale),
        max_velocity_m_s=str(default_axis["max_velocity_m_s"]),
        max_travel_m=str(default_axis["max_travel_m"]),
    )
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
    elm_positions = []
    if backend == "real":
        elm_positions = terminal_positions(context, profile, "elm3604")
        if len(elm_positions) > 1:
            raise ValueError("Select at most one ELM3604 ring position")
        for position in elm_positions:
            inputs = "".join(
                f'<state_interface name="input_{i}_v"/>' for i in range(1, 5)
            )
            resources.append(f'<sensor name="elm3604_{position}">{inputs}</sensor>')
        positions = terminal_positions(context, profile, "el1124")
        inputs = "".join(f'<state_interface name="input_{i}"/>' for i in range(1, 5))
        for position in positions:
            resources.append(
                f'<sensor name="el1124_{position}">{inputs}'
                '<state_interface name="pdo_valid"/></sensor>'
            )
        button_position = profile.get("button_el1124_position")
        if button_position is not None and type(button_position) is not int:
            raise ValueError("button_el1124_position must be an absolute ring position")
        if button_position in positions:
            values["button_el1124_position"] = str(button_position)
            buttons = "".join(f'<state_interface name="button_{i}"/>' for i in range(1, 5))
            resources.append(f'<sensor name="digital_inputs">{buttons}</sensor>')
        resources.extend(field_terminal_resources(context, profile))
    states = STATES.split()
    commands = "".join(f'<command_interface name="{key}"/>' for key in COMMANDS.split())
    for name in enabled:
        axis = dict(axes[name])
        axis_speed = float(axis.pop("max_velocity_m_s"))
        axis_acceleration = float(axis.pop("max_acceleration_m_s2"))
        travel_cap = float(axis.pop("max_travel_m"))
        metres_per_revolution = float(axis.pop("metres_per_revolution"))
        counts_per_revolution = float(
            axis.pop("command_units_per_revolution", MOTOR_ENCODER_COUNTS_PER_REV)
        )
        calibration_speed = float(axis.pop("calibration_speed_m_s"))
        calibration_travel = float(axis.pop("calibration_max_travel_m"))
        switch_span = float(axis.pop("calibration_switch_span_m"))
        limits = (axis_speed, axis_acceleration, travel_cap, metres_per_revolution,
                  counts_per_revolution,
                  calibration_speed, calibration_travel, switch_span)
        if (not all(isfinite(value) and value > 0 for value in limits)
                or calibration_speed > axis_speed or switch_span > calibration_travel):
            raise ValueError(f"Invalid motion or calibration limits for {name}")
        axis.pop("max_angular_velocity_rad_s", None)
        axis.pop("encoder_to_cad_sign", None)
        for key in ["position", "alias"]:
            if name == "bottom" and values[key]:
                axis[key] = int(values[key], 0)
        joint = name + "_motor"
        values[joint + "_max_velocity_m_s"] = str(axis_speed)
        values[joint + "_calibration_switch_span_m"] = str(switch_span)
        axis_scale = counts_per_revolution / metres_per_revolution
        values[joint + "_units_per_m"] = str(axis_scale)
        for key in ("torque_angle_fwd_coef", "torque_angle_rev_coef"):
            coefficients = axis.pop(key, [0.0] * 4)
            if not isinstance(coefficients, list) or len(coefficients) != 4:
                raise ValueError(f"{name}.{key} must contain four cubic coefficients")
            coefficients = [float(coefficient) for coefficient in coefficients]
            if not all(isfinite(coefficient) for coefficient in coefficients):
                raise ValueError(f"{name}.{key} must contain finite coefficients")
            values[f"{joint}_{key}"] = " ".join(map(str, coefficients))
        for key, value in axis.items():
            if (backend == "real" and value is None
                    and (key != "rated_torque_nm" or values["commissioning_disabled"] == "0")):
                raise ValueError(f"Missing commissioned {name} {key}")
            if value is not None:
                values[joint + "_" + key] = str(value)
        links.append(f'<link name="{name}_carriage"/>')
        # Absolute encoder range for URDF. The commissioning budget is relative.
        joints.append(
            f'<joint name="{joint}" type="prismatic"><parent link="base"/><child link="{name}_carriage"/>'
            f'<axis xyz="0 0 1"/><limit lower="{-(2**31) / axis_scale}" upper="{(2**31 - 1) / axis_scale}" '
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
            f'{commands}{interfaces}</joint>'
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
            if "product_code" in axis:
                values[name + "_motor_product_code"] = str(axis["product_code"])
    if backend == "real" and {"bottom", "top"} & set(enabled):
        model = json.loads(
            (config_directory.parent / "urdf/model/kinematics.yaml").read_text()
        )
        pitch_joints = (
            ("bottom", "footplate", "foot_pitch", "foot_plate_pitch",
             "foot_platform", "angle", -1),
            ("top", "backboard", "frame_pitch", "backboard_pitch",
             "tilt_frame", "backboard", 1),
        )
        for motor, prefix, model_key, joint, link, controller, sign in pitch_joints:
            if motor not in enabled:
                continue
            pitch = model["joints"][model_key]
            rate = float(axes[motor].get("max_angular_velocity_rad_s", pitch["velocity"]))
            gain = float(LaunchConfiguration(prefix + "_position_gain_s_inv").perform(context))
            if not isfinite(rate) or rate <= 0 or not isfinite(gain) or gain < 0:
                raise ValueError(f"Invalid angular speed cap or position gain for {joint}")
            lower, upper = sorted((sign * pitch["lower"], sign * pitch["upper"]))
            axis = " ".join(str(sign * value) for value in pitch["axis"])
            links.append(f'<link name="{link}"/>')
            joints.append(
                f'<joint name="{joint}" type="revolute">'
                f'<parent link="base"/><child link="{link}"/><axis xyz="{axis}"/>'
                f'<limit lower="{lower}" upper="{upper}" velocity="{rate}" '
                f'effort="{pitch["effort"]}"/></joint>'
            )
            values.update({
                prefix + "_lower_rad": str(pitch["lower"]),
                prefix + "_upper_rad": str(pitch["upper"]),
                prefix + "_rate_rad_s": str(rate),
                prefix + "_position_gain_s_inv": str(gain),
            })
            if motor == "top":
                encoder_sign = float(axes[motor].get("encoder_to_cad_sign", 1))
                if encoder_sign not in (-1, 1):
                    raise ValueError("top.encoder_to_cad_sign must be +1 or -1")
                values["backboard_encoder_sign"] = str(encoder_sign)
                values["backboard_neutral_cad_rad"] = str(model["neutral_cad"][model_key])
            position_command = '<command_interface name="position"/>' if gain > 0 else ""
            resources.append(
                f'<joint name="{joint}">{position_command}'
                '<command_interface name="velocity"/>'
                f'<param name="lower">{lower}</param><param name="upper">{upper}</param>'
                f'<param name="velocity_limit">{rate}</param>'
                '<state_interface name="position"/>'
                '<state_interface name="velocity"/><state_interface name="valid"/>'
                '<state_interface name="reverse_limit"/><state_interface name="forward_limit"/></joint>'
            )
            for suffix, mode in (("_profile", "velocity"), ("_position_profile", "position")):
                if mode == "position" and gain == 0:
                    continue
                name = controller + suffix
                controllers.append(name)
                manager_params[name] = deepcopy(controller_type)
                config[name] = deepcopy(template)
                params = config[name]["ros__parameters"]
                params.setdefault("max_travel_m", 0.0872664626)  # 5 degrees per jog
                params.setdefault("max_acceleration_m_s2", 0.55)  # rad/s²
                params.update(joint=joint, jog_mode=True, command_mode=mode)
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
    force_plates = LaunchConfiguration("force_plates").perform(context)
    configured_force_plates = profile.get("force_plates", False)
    if type(configured_force_plates) is not bool:
        raise ValueError("force_plates in axes_file must be true or false")
    wrench_enabled = force_plates == "true" or (
        not force_plates and backend == "real" and configured_force_plates
    )
    if pendulum_mode and not wrench_enabled:
        raise ValueError(f"pendulum_mode:={pendulum_mode} requires force_plates:=true")
    if backend == "real" and not wrench_enabled:
        values["wrench_plot_decimation"] = "0"
    if wrench_enabled:
        if backend != "real":
            raise ValueError("Force plates require the real EtherCAT backend")
        ed_positions = terminal_positions(context, profile, "ed3078")
        has_plate_inputs = len(ed_positions) == 2 or (
            len(ed_positions) == 1 and elm_positions
        )
        if not has_plate_inputs:
            raise ValueError("Force plates require an ED3078 and ELM3604, or two ED3078 terminals")
        values["force_plate_ed3078_position"] = str(ed_positions[0])
        if len(ed_positions) == 2:
            values["right_force_plate_ed3078_position"] = str(ed_positions[1])
        bringup_config = yaml.safe_load((config_directory / "controllers.yaml").read_text())
        for name in ("ankle_wrench", "inverted_pendulum"):
            manager_params[name] = bringup_config["controller_manager"]["ros__parameters"][name]
            config[name] = bringup_config[name]
        config["ankle_wrench"]["ros__parameters"].update(
            read_time_interface="RiserSystem/read_time", right_plate_enabled=True,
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
                           (("footplate", footplate_enabled), ("ml", ml_enabled),
                            ("backboard", "top" in enabled))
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
        fields = "force.x force.y force.z torque.x torque.y torque.z live_mask valid"
        interfaces = "".join(
            f'<state_interface name="{field}"/>' for field in fields.split()
        )
        for side in ("left", "right"):
            values[f"{side}_force_plate_calibration"] = force_plate_calibration(calibration, side)
            resources.append(f'<sensor name="{side}_force_plate">{interfaces}</sensor>')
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
    session = LaunchConfiguration("operator_session").perform(context)
    session_attribute = f" operator_session={quoteattr(session)}" if session else ""
    description = f"""<robot name="g5_bench"{session_attribute}><link name="base"/>{"".join(links + joints)}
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
        inactive = controllers
    else:
        inactive = ["inverted_pendulum"] if pendulum_mode else []
    if inactive:
        nodes.append(
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[*inactive, "--inactive", "--param-file", config],
                output="screen",
            )
        )
    return nodes


def generate_launch_description():
    args = [DeclareLaunchArgument(key, default_value="0") for key in ["master_index"]]
    args += [
        DeclareLaunchArgument("operator_session", default_value=""),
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
        DeclareLaunchArgument(
            "axes_file", default_value=str(
                Path(get_package_share_directory("riser_bringup")) / "config/axes.yaml"
            ),
        ),
        DeclareLaunchArgument(
            "enabled_axes", default_value="",
            description="Comma-separated drive names, or all. Empty uses axes_file.",
        ),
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
    for terminal in ("el1124", "ed3078", "elm3604", "ed4072", "el2124"):
        args.append(DeclareLaunchArgument(
            terminal + "_positions", default_value="",
            description="Comma-separated absolute ring positions, or none. Empty uses axes_file.",
        ))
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
        DeclareLaunchArgument("force_plates", default_value="", choices=["", "true", "false"])
    )
    args.append(DeclareLaunchArgument("pendulum_mode", default_value="",
                                      choices=["", "footplate", "backboard", "ml"]))
    args.append(DeclareLaunchArgument(
        "coordinates_file",
        default_value=str(Path(get_package_share_directory("riser_bringup")) /
                          "config/control_coordinates.json"),
    ))
    args.append(DeclareLaunchArgument("footplate_position_gain_s_inv", default_value="0"))
    args.append(DeclareLaunchArgument("backboard_position_gain_s_inv", default_value="0"))
    return LaunchDescription(args + [OpaqueFunction(function=setup)])
