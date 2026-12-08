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

For a dry run on the live bus, launch with `commissioning_disabled:=1` and
`load_motion_inactive:=true`. Run calibration and switch controllers as usual.
The controller-facing motion and limit switches are virtual, using the switch
spans in `axes.yaml`. The drives receive a zero controlword and zero velocity
target. Drive diagnostics and ELM wrench feedback still come from hardware.

The console’s ordered shutdown releases active motor controllers and puts all
supported G5 drives on the selected master into PREOP before releasing the
master. Fault reset offers selected-drive and all-drive actions. Reset requires
an idle master and disabled operation on the targeted drives.

On Jazzy, the console switches state-only controllers on the mock backend
through the manager’s service thread. Motion switches use the cyclic path
because the backends share command-mode state with the control loop.
Real and Gazebo state interfaces also share storage with cyclic I/O.

The EtherCAT backend targets its send at half the configured cycle. If command
preparation misses the deadline or the wait overshoots by more than 5% of a
cycle, it sends disabled outputs and latches a cycle timing fault.
Bit 5 of the capture’s `cycle/write_error_mask` marks this condition.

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
The CSV travel cap bounds excursion from the starting position in either
direction. The default ML cap is 5 degrees.
Gazebo and EtherCAT take linear motor speed and profile acceleration limits
from `riser_bringup/config/axes.yaml`. Angular profiles have separate limits.
The host checks timing, feedback, limits, and the jog heartbeat.

Use `/g5_plot/dynamic_joint_states` for 25 Hz joint feedback and
`/ankle_wrench_plot_broadcaster/dynamic_joint_states` for 25 Hz wrench feedback.
Use the console's **Start full-rate capture** for EtherCAT trials.

## Record a synchronized EtherCAT trial

Build the real backend with `-DRISER_WITH_IGH=ON`. For an inhibited session
with all three drives and the ELM, start the recording service in idle mode:

```bash
ros2 launch riser_bringup control.launch.py backend:=ethercat \
  commissioning_disabled:=1 enabled_axes:=bottom,hip,torso force_plates:=true \
  profile_dir:="$PWD/data" capture_on_start:=false
```

Use **Data → Start full-rate capture** in the console after the drives and
wrench are reporting valid feedback. Use **Stop full-rate capture** to
finalize the MCAP and select it for **Verify**, **Export**, and **Transfer**.
Verify checks source sequence and reports how many cycles have a fresh and
valid ankle-wrench result. **Open local bag in PlotJuggler** selects the
full-rate topic when opening a transferred EtherCAT bag. Each Start creates
a fresh bag named `ethercat_YYYYMMDDTHHMMSS` using Vancouver local time
from the host's `America/Vancouver` timezone data. If the name is already
in use, the recorder appends `_2`, `_3`, and so on. The existing topic
recorder is available for supplementary ROS
topics such as `/controller_manager/activity`, `/parameter_events`, and `/rosout`.

The CLI equivalents are:

```bash
ros2 run riser_motion g5_trial capture-start
ros2 run riser_motion g5_trial capture-stop
ros2 run riser_motion g5_trial verify <finalized-trial-name>
```

Omitting `profile_dir` disables full-rate capture. Omitting
`capture_on_start:=false` starts capture at launch for startup profiling.
Allow roughly 4.7 MB/s for the three-axis and ELM configuration. If the recorder
is active when the hardware is unconfigured, it drains and finalizes at
cleanup. Use **Ordered G5 shutdown** or
`bash src/riser_hardware/scripts/shutdown_g5_drives.sh --stop-controllers`
from a sourced terminal in the same ROS domain.

### How the timestamps line up

A `/riser/ethercat_cycle` message contains one completed hardware cycle and
its sequence number. Its integer ROS header stamp is host time just after
EtherCAT receive. The MCAP index uses that same timestamp.

| Fields | When they were sampled |
| --- | --- |
| Drive, transmission and raw ELM feedback | Hardware read. Use `feedback_valid` and `valid` when interpreting the values. The original motor `controlword` field describes the preceding send. |
| `command_*`, calibration and claim fields | Command-interface values at hardware write entry, after controller update and manager command limiting. Check `velocity_claimed` and the angular claim masks before using values from inactive interfaces. `cycle/command_after_acquisition_ns` is the elapsed monotonic time from acquisition to write entry. Add it to the header stamp to estimate the command timestamp. |
| `pdo_controlword`, `pdo_target_velocity_counts_s`, `pdo_mode` | Values staged for the current frame after mapping and interlocks. A successful host send does not attest to drive latching. Check `cycle/write_error_mask`. |
| `ankle_wrench` | Aggregator exports from this cycle, including its own `sample_time`, `valid`, pre-perturbation torque and subject mass. `updated=0` marks a cycle without a complete aggregator update. Perturbation playback, multisine, tare/mass capture and configuration revision are included. |

The footplate command claim bits are 1 for carriage velocity, 2 for pitch
position and 4 for pitch velocity. The lateral claim bits are 1 for torso
velocity, 2 for hip velocity and 4 for ML velocity. Sequence gaps and
`cycle_summary.json` expose queue overflow. The ELM counter delta is modulo
4. A full counter wrap can hide lost terminal conversions.

Timing fields are in ns. `update_ns` covers the interval from read
completion to write entry, and `read_to_send_ns` includes the current send
and staged-output snapshot. Mask bits 0 through 4 are application time,
receive, motor domain process, motor domain state and slave state for
`read_error_mask`. For `write_error_mask` they are reference sync, slave
sync, motor queue, ELM queue and send. EtherCAT WKC states are 0 for zero,
1 for incomplete and 2 for complete.

Open [bag_timing.ipynb](../../reports/bag_timing.ipynb) to check sequence
continuity and timing. Use the [EtherCAT timing review](../../reports/ethercat-timing-review.html)
for the recording path and timing bounds.

For a mock bench checkout, launch
`ros2 launch riser_bringup ethercat.launch.py drive_backend:=mock commissioning_disabled:=0`.
