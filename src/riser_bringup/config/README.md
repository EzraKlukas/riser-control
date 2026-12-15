# Runtime configuration

| File | Purpose |
| --- | --- |
| `axes.yaml` | EtherCAT drive identities, slave selection, scaling, travel, speed, and separation limits. |
| `control_coordinates.json` | Public joint order, lateral mapping, operating limits, servo gains and physical-state publication rate. |
| `controllers.yaml` | Controller types, interfaces, wrench geometry/transforms/gains and controller-manager update rate. |
| `force_plate_wrench_calibration.yaml` | Factory matrices, amplifier gains, excitation voltages, and transducer offsets used by the EtherCAT backend. |
| `force_plate_bridge.yaml` | Gazebo-to-ROS force-sensor topic and message mappings. |
| `riser.rviz` | RViz display settings for `view.launch.py`. |

Commands support position and velocity. State feedback exposes position, velocity
and effort. Servo gains and limits are provisional simulation values.

## EtherCAT selection and top axis

The 2026-12-14 inventory on riserms found this ring order.

| Position | Slave | ROS resource or selection |
| --- | --- | --- |
| 0–2 | KN04L-ECT | `bottom_motor`, `hip_motor`, `torso_motor` |
| 3 | KN15H-ECT, product `0x0000000a`, serial `0x10040034` | `top_motor` |
| 4 | EK1100 | Coupler, discovered automatically |
| 5 | ELM3604-0002 | `elm3604_5` analog inputs |
| 6 | ED3078 | Force-plate acquisition |
| 7 | ED4072 | `ed4072_7`, optional |
| 8–9 | EL1124 | `el1124_8`, `el1124_9` |
| 10 | EL2124 | `el2124_10`, optional |

`top_motor` measures the backboard actuator carriage in metres.
`backboard_pitch` and `foot_plate_pitch` report the respective calibrated angles
in radians.

Set `enabled`, `force_plates`, and the terminal position lists in `axes.yaml`, or pass an
alternate file with `axes_file:=/path/to/axes.yaml`. The CLI overrides these
settings with `enabled_axes:=bottom,hip,torso,top` (or `all`),
`force_plates:=true|false`, and the terminal-specific overrides
`el1124_positions:=8,9`, `ed3078_positions:=6`, `elm3604_positions:=5`, `ed4072_positions:=7`,
and `el2124_positions:=10`. Use `none` to omit that terminal type.
Drive exclusions keep the matching physical slot out of the PDO configuration.
Each selected EL1124 publishes `input_1`–`input_4` and `pdo_valid`. The setting
`button_el1124_position` assigns the legacy `digital_inputs/button_1`–`button_4`
alias when that terminal is selected.

The ELM3604 exposes `elm3604_5/input_1_v` through `input_4_v` independently
of force-plate acquisition. Invalid or stale input samples read as NaN.
The ED3078 is used internally in bipolar ±10 V Real32 mode when
`force_plates:=true`. [ED3078 PDO settings](https://infosys.beckhoff.com/content/1031/ed307x/21577162251.html)

The ED4072 uses bipolar ±10 V and exposes `output_1_v` and
`output_2_v` commands, sent setpoints, and channel status. The EL2124
exposes `output_1`–`output_4` commands accepting 0 and 1, with sent setpoints.
Both output modules start excluded. Verify the field wiring and the effect of
a zero command before selecting either output module. When selected, they
send zero in the commissioning-inhibited mode or on unclaimed channels. Output
faults latch zero until hardware reactivation. Both use the process-data watchdog.
[ED4072 configuration and watchdog](https://infosys.beckhoff.com/content/1033/ed407x/19718402187.html?id=8081389730928412213)

Before running top with `commissioning_disabled:=0`, enter the installed
motor's rated shaft torque under `axes.top.rated_torque_nm`. Verify
`command_units_per_revolution` from the drive feedback and electronic gearing,
`metres_per_revolution` from the mechanism, and the top axis's velocity,
acceleration, per-jog travel, calibration speed, switch span, and calibration
search budget. The current values are provisional. The forward and reverse
torque feed-forward coefficients start at zero. Raw torque in per mille is
available during inhibited checkout. Shaft torque in N·m requires the rating.

For backboard angle control, verify `axes.top.encoder_to_cad_sign` against the
actual carriage direction and confirm that the midpoint of travel gives a
vertical backboard. The driver uses the same CAD neutral and nonlinear
transmission as Gazebo. `axes.top.max_angular_velocity_rad_s` defaults to the
model's 0.012 rad/s. Set `backboard_position_gain_s_inv` above zero only after
commissioning the position loop. A zero gain leaves the velocity angle profile
available.

The EK1100 feeds the terminal electronics over E-bus. The EL1124 input
circuits and EL2124 outputs need their 5 V field supply. `pdo_valid` verifies
cyclic data exchange. Verify field power separately, including the
supplies required by the analog terminals and transducers when
commissioning their signals.
[Beckhoff EK1100](https://www.beckhoff.com/en-ca/products/i-o/ethercat-terminals/ek-ec1xxx-bk1xx0-ethercat-coupler/ek1100.html)
[EL1124 field power](https://infosys.beckhoff.com/content/1033/el10xx_el11xx/1633882891.html)
[EL2124 field power](https://infosys.beckhoff.com/content/1033/el20xx_el2124/1636136843.html)

## Registering a controller

Register the instance name and exported plugin type under
`controller_manager.ros__parameters`. Give its node a block of the same name and
pass that file to the spawner with `--param-file`. The controller's interface
configuration methods define its claims. Load controllers with competing claims
inactive and switch them explicitly.

The EtherCAT and Gazebo launches pass each motor's calibration speed, switch
span and search budget from `axes.yaml` to `calibration_controller`. The
bottom estimate is 154 mm on both backends. Gazebo also uses the configured
spans to place its virtual switches inside the mechanical stroke. The YAML
stores linear motion limits and encoder travel per revolution per motor.
The bottom entry specifies the footplate angle rate directly in rad/s.

Each EtherCAT motor can set `torque_angle_fwd_coef` and
`torque_angle_rev_coef` in `axes.yaml`. Lists are ordered by descending
powers of the motor's reported linear position in metres and produce
shaft torque in N·m. The bottom coefficients come from the stationary
holds in the 2026-12-09 bottom-motor capture, using its position zero.
Missing lists default to zero.

The EtherCAT launch passes the coefficients as hardware parameters
prefixed by the motor joint name, for example
`bottom_motor_torque_angle_fwd_coef`. `RiserSystem::on_configure()`
loads the two arrays into the axis's `torque_angle_rel`. In `G5Axis::stage()`
the sign of the staged velocity selects the curve, and the offset is
bounded to rated motor torque before writing 0x60B2. At zero velocity,
including a travel-switch stop, the controller uses the most recent
approach curve. With no prior direction, a single active switch selects
its curve. During calibration or without a valid position reference,
only the selected curve's constant term is used. Unclaimed, inhibited,
faulted or shut-down axes receive zero offset.

The controller package must separately export its C++ class with
`PLUGINLIB_EXPORT_CLASS`, describe it in `plugins.xml`, call
`pluginlib_export_plugin_description_file(controller_interface plugins.xml)` in
CMake, and install its shared library. See [riser_calibration](../../riser_calibration)
for those files. A YAML `type` entry alone cannot register the C++ plugin.

Rebuild and source the workspace after changing registration or installation:

```bash
colcon build --packages-up-to riser_bringup
source install/setup.bash
ros2 control list_controller_types
ros2 control list_controllers
```

The last two commands require a running controller manager. See the
[motion guide](../../riser_motion/README.md#calibrate-and-balance) for calibration
and controller switches. The Gazebo adapter exports lower and
upper limit-switch state interfaces for all four actuators.

Model geometry, kinematics, rigid-body properties and reduced pitch dynamics live
in `../urdf/model`; plate properties are in `../urdf/riser.urdf.xacro`. Simulation
world `../worlds/riser_world.sdf` is used by launch. Set the force-sensor rate
with `force_plate_rate:=...`.

`reduced_pitch.json` stores full-precision samples in the order listed by
`columns`: angle, inertia, inertia derivative, gravity torque and damping.
Keep the uniform angle grid and columns consistent when changing the table.
Its inertial feedback uses acceleration delayed by one physics step. See
[CAD model derivation](../../../reports/model.md).

## Ankle wrench

Gazebo uses both simulated force plates. Launch EtherCAT with
`force_plates:=true` to use both physical plates with this wiring.

| Plate | Fx | Fy | Fz | Mx | My | Mz |
| --- | --- | --- | --- | --- | --- | --- |
| Left | ED3078 1 | ED3078 2 | ED3078 3 | ED3078 4 | ED3078 5 | ED3078 6 |
| Right | ED3078 7 | ED3078 8 | ELM3604 1 | ELM3604 2 | ELM3604 3 | ELM3604 4 |

When the second ED3078 is installed, list its ring position second in
`ed3078_positions` and move right Fz, Mx, My, and Mz to its channels 1–4.
Keep the ELM3604 selected for general analog input, or use
`elm3604_positions:=none` if it is removed.

The EtherCAT backend converts both terminals' readings to volts, normalizes
each bridge voltage using the corresponding amplifier gain and excitation,
applies the factory matrix, and shifts moments to the plate surface center.
The two wrenches use the `left_force_plate` and `right_force_plate` states.
Both backends use
`RiserSystem/read_time` and export the combined states under `ankle_wrench/`.
Use `/ankle_wrench_plot_broadcaster/dynamic_joint_states` for 25 Hz plots.
Use the EtherCAT cycle capture for full-rate hardware trials.

The output origin is the approximate ankle midpoint, at the foot-platform pitch
pivot. Its **physical axes rotate with the foot platform**: X left, Y forward,
Z down at neutral. This is an explicit controller convention; the paper does
not explicitly identify a rotating ankle frame. The two fixed pivot-to-surface
vectors in `controllers.yaml` use these axes and metres. No TF lookup or pose
state is needed for this platform-attached output. To express the result in fixed
robot/world axes later, rotate both the net force and net torque using foot pitch.
Do not label the present components as fixed `base_link` axes.

Processing order in `WrenchAggregationLogic::compute_wrench()`:

1. Optional custom hook (currently a no-op).
2. Optional row-major 3×3 matrix, applied to force and torque separately.
   `same_transformation=true` selects `symmetric_wrench_transformation` for both
   plates; false selects `left_wrench_transformation` and `right_wrench_transformation`.
3. Optional scalar gain on all six components. Independently,
   `same_scaling=true` selects `ankle_wrench_gain` for both plates; false selects
   `left_wrench_gain` and `right_wrench_gain`.
4. Sum forces and `plate torque + (ankle-to-plate arm × plate force)`.
5. Subtract the latest tare from all six ankle wrench components.
6. Add any enabled AP perturbations to `torque.x` just before export.

Both perturbations default to off. The
[AP perturbation tutorial](perturbation-tutorial.md) covers the parameters,
playback and multisine services, and before/after torque plotting.

Thus a shared matrix with different gains uses `same_transformation=true` and
`same_scaling=false`. Matrix entries are arbitrary experimental operations on
physical components, **not a change of coordinate frame**; geometric moment arms
remain in the physical axes. Defaults are identity matrices and unit gains.
The tare removes a constant offset in platform axes. Gravity and inertial
loads can still change as the platform moves.

The combined wrench carries one `sample_time`, the time the backend read both
plates. `read_time_interface` selects `RiserSystem/read_time` in Gazebo. An
empty setting uses the controller callback time. Gazebo reports a missing or
stale plate through its `valid` flag. At startup, the ankle publishes
`valid=0` until the first valid sample arrives. It then holds the last
valid wrench and its original timestamp for up to five consecutive
updates with invalid plate data. The sixth publishes NaN with `valid=0`
and deactivates the controller. A healthy plate sample resets the count.
Tare and mass captures still abort on the first invalid sample.
Updates use fixed storage without allocation, blocking I/O or logging; this does
not guarantee scheduling latency or hard realtime execution.

### Tare and weigh

With the inverted pendulum inactive, keep the footplate flat and the plates
empty for the first call. For the second call, have the participant stand still
with their full weight supported by the plates. For the third call, have them
hold the upright posture that should define zero for the experiment.

```bash
ros2 service call /ankle_wrench/tare std_srvs/srv/SetBool '{data: true}'
ros2 service call /ankle_wrench/measure_mass std_srvs/srv/Trigger '{}'
ros2 param get /ankle_wrench subject_mass_kg
ros2 service call /ankle_wrench/tare std_srvs/srv/SetBool '{data: false}'
```

Each service replies after averaging one second of valid hardware reads.
Keep acquisition running during capture. Gazebo checks pitch within 0.01 rad
of flat. The EtherCAT launch assumes the footplate is flat. Weighing divides the magnitude
of the mean vertical force above the empty baseline by 9.81 m/s². It assumes
the wrench transforms and gains preserve a calibrated vertical force.
A standing tare uses the mean of the six pre-tare ankle components, so taring
twice replaces the bias without accumulating it. The empty reference and
participant mass survive the standing tare. An empty tare or reconfiguration
clears the previous mass. Zero means no measurement is available.

The pendulum uses its positive `mass` parameter. Set it to the measured mass
when using a participant. See the
[motion and balance workflow](../../riser_motion/README.md#calibrate-and-balance).

While `ankle_wrench` is active, you can edit the transform matrices and
selection flags, shared or per-plate gains, ankle-to-plate offsets, and
perturbation settings. Each matrix takes nine finite, row-major doubles.
Validated settings take effect together at the next wrench update. An
effective transform, gain, or offset change cancels a capture and clears
the previous tare and measured mass. Repeat tare and weighing before
using that reference in a trial.

`right_plate_enabled`, `read_time_interface` and `fixed_flat_footplate` need
reconfiguration because they select state interfaces. `subject_mass_kg`
is a measurement from the weighing service.

Deactivate active consumers before reconfiguring `ankle_wrench`. If both plot
broadcasters are running, stop them with the provider and restart them afterward.

```bash
ros2 control switch_controllers --strict --deactivate \
  ankle_wrench_plot_broadcaster g5_plot ankle_wrench
# Reactivate after any required reconfiguration:
ros2 control switch_controllers --strict --activate \
  g5_plot ankle_wrench ankle_wrench_plot_broadcaster
```

Settings are cached at configuration:
deactivate, edit parameters, then clean up/configure and reactivate the provider
before its consumers. Unloading and respawning with `--param-file controllers.yaml`
is another way to load edited settings. Active parameter edits are rejected.

```bash
ros2 param get /ankle_wrench same_scaling
ros2 param dump /ankle_wrench
ros2 topic echo /ankle_wrench_plot_broadcaster/dynamic_joint_states
ros2 control list_controllers --verbose
ros2 control view_controller_chains
```
