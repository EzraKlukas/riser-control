# Motion console and profiles

`riser_motion` provides bounded motion controllers, the G5 Console, and
recording and maintenance tools. Launch the robot or simulator from
`riser_bringup`.

## Gazebo with ML balance and wrench input

From the sourced Jazzy workspace:

```bash
ros2 launch riser_bringup control.launch.py backend:=gazebo \
  enabled_axes:=hip,torso pendulum_mode:=ml \
  wrench_input:=true plot:=false plot_telemetry:=true
```

In a second terminal on the same ROS domain, run
`ros2 run riser_motion g5_console --local-gazebo` with PySide6 available.
The separate wrench panel injects simulated input. For AP footplate balance,
select `enabled_axes:=bottom pendulum_mode:=footplate`.

## Real hardware

Build the hardware plugin on the Minisforum against stock IgH:

```bash
colcon build --packages-up-to riser_bringup --cmake-args -DRISER_WITH_IGH=ON \
  -DIGH_INCLUDE_DIR=/opt/etherlab/include \
  -DIGH_LIBRARY=/opt/etherlab/lib/libethercat.so
source install/setup.bash
```

The repository [axes.yaml](../riser_bringup/config/axes.yaml) records the three
G5 identities read on riserms. Bottom, hip, and torso are at positions 0–2,
followed by EK1100 and ELM3604 at positions 3 and 4. Verify the motor ratings,
travel limits, and `ml_max_separation_m` against the machine before powered tests.
Set participant geometry in
[control_coordinates.json](../riser_bringup/config/control_coordinates.json).
The launch uses both files by default. Start the drive checkout inhibited:

```bash
ros2 launch riser_bringup ethercat.launch.py enabled_axes:=bottom,hip,torso \
  force_plates:=false commissioning_disabled:=1
ros2 run riser_motion g5_console --ssh-host riserms
```

Run the console on the laptop. Set `force_plates:=true` for wrench acquisition.
The ELM3604 supplies real wrench feedback;
tare and weighing assume the footplate is flat. The lateral-only launch
selects ML automatically. For AP footplate operation, select bottom and use
`pendulum_mode:=footplate`. Only fitted, commissioned axes should be selected.
The driver checks the identity of every connected drive, including excluded
ones. Positive bottom carriage motion must raise the toes. Set
`footplate_position_gain_s_inv` only when the position loop has been
commissioned.

Proceed to powered operation using the
[connected commissioning checklist](../../reports/g5-motion-bringup.md).
With `commissioning_disabled:=0`, hardware activation can release the brakes.
Each unclaimed drive commands zero velocity and reports `ready=2` once
operation is enabled.
The console’s ordered shutdown releases active motor controllers and puts all
supported G5 drives on the selected master into PREOP before releasing the
master. Fault reset offers selected-drive and all-drive actions. Reset requires
an idle master and disabled operation on the targeted drives.

## Calibrate and balance

1. In **System**, activate `calibration_controller` with the motion
   controllers inactive. Wait for `result.<axis>_motor.valid` on each enabled
   motor, then deactivate calibration. Hip and torso expect 560 mm between
   switches and have a 600 mm search budget on hardware.
2. Tare the force plates and set a positive `mass` on `inverted_pendulum`
   when using a participant. See the [wrench configuration](../riser_bringup/config/README.md#tare-and-weigh).
3. Click **Select pendulum**, then **Activate** in the controller lifecycle row.
   Activation holds zero velocity. Use **Start balancing** to begin and
   **Return home** to move to the configured starting angle. Wait until settled
   before starting balance again.

The pendulum claims one angle at a time and uses `ankle_wrench/torque.x` in all
modes. To change `mode` in the GUI, deactivate, **Unconfigure**, set the
parameter, **Configure**, then activate. The selected mode needs a command
interface already exported by the hardware and valid calibration. Hard angle
bounds are set in the startup file; the model parameters can be edited live
within those bounds.

Use **Home position (rad)** to set `home_position_rad` within the pendulum
angle limits. The default is zero. Changing it while holding or balancing
sets the target for the next **Return home** request. Balancing can start
from the current angle, and the home position cannot change during a return.

In **System**, click **Torque delay (ms)**, enter a whole number from 0 to
1000 and click **Set**. The delay can change during balancing. The controller
starts recording torque on lifecycle activation and holds zero velocity if
the requested history is still unavailable. Zero uses the newest sample.
`time_torque_damping_s` sets the torque ramp duration at the start of
balancing. A duration of zero applies torque immediately.

ML uses calibrated hip and torso displacements. Positive ML points toward the
left force plate. A separation limit during balancing triggers a return to
zero. Independent calibration can move each motor separately.

## Jog or play a CSV

In **Motion**, select an axis and one of its available interfaces, activate the
selected profile controller, then start the move. Gazebo supports ML position
and velocity; EtherCAT supports ML velocity. Release the pendulum's claim
before using its angle or the motors it owns in a separate profile.
The host accepts jog timestamps up to 50 ms ahead of its ROS clock
and up to 500 ms old.

CSV headers are `time_s,position` or `time_s,velocity`. Start at time and value
zero and use strictly increasing times. Position offsets are relative to the
held setpoint. Velocity profiles end at zero. Use SI units, including radians
and rad/s for angles. Preview the exact file before starting playback.
The host checks timing, feedback, limits, and the jog heartbeat.

For plots or recording, use `/dynamic_joint_states` at the controller-manager
rate or `/g5_plot/dynamic_joint_states` for the 25 Hz stream. The real console's
**Data** tab can record and export bags. For timing analysis, start with
[bag_timing.ipynb](../../reports/bag_timing.ipynb).

For a mock bench checkout, launch
`ros2 launch riser_bringup ethercat.launch.py drive_backend:=mock commissioning_disabled:=0`.
