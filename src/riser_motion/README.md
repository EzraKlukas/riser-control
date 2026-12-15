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

The [EtherCAT configuration](../riser_bringup/config/README.md#ethercat-selection-and-top-axis)
records the four G5 identities read on riserms and the terminal selection.
`top_motor` is the KN15H-ECT at position 3, followed by the EK1100 at 4.
Verify the motor ratings, travel limits, and `ml_max_separation_m` before
powered tests.
Set participant geometry in
[control_coordinates.json](../riser_bringup/config/control_coordinates.json).
The launch uses both files by default. Start the drive checkout inhibited:

```bash
ros2 launch riser_bringup ethercat.launch.py enabled_axes:=all \
  force_plates:=false commissioning_disabled:=1
ros2 run riser_motion g5_console --ssh-host riserms
```

Run the console on the laptop. Set `force_plates:=true` for wrench acquisition.
The ED3078 and ELM3604 supply both physical plate wrenches with the
[configured wiring](../riser_bringup/config/README.md#ankle-wrench).
Tare and weighing assume the footplate is flat. The lateral-only launch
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
Controller-facing motion is virtual, using the switch spans in `axes.yaml`.
A directional limit asserts at the virtual endpoint or when the corresponding
physical G5 switch bit is asserted in fresh feedback. The drives receive zero controlword, target velocity, and
torque offset. Drive raw PDO feedback and ELM wrench feedback come from hardware.

The live feedback is published on `/g5_plot/dynamic_joint_states`. Each drive
exposes status, error, digital inputs, operating mode, actual position and
velocity (`position_counts` and `velocity_counts_s`), and actual torque
(`torque_raw`). The `controlword`, `target_velocity_counts_s`,
`commanded_mode`, and `torque_offset_raw` state interfaces report the last
successfully sent fields. Use `feedback_valid` to check the drive input
sample. Verifying physical brake engagement requires a separate observation.
The shared drive working counter becomes complete after the last selected
drive reaches OP. Startup allows 10 seconds for the first drive plus 6 seconds
per additional drive. The loss-of-feedback interlock applies from the first
complete sample.
Include the first physical G5 in the selected axes with the installed IgH
master. Its scan selects that drive as the distributed-clock reference, even
when ROS excludes it. For inhibited top and ELM work, use
`enabled_axes:=bottom,top` and keep the bottom motion controller inactive.
An excluded reference produced G5 communications alarm 90.0 on this chain.
[IgH reference-selection issue](https://gitlab.com/etherlab.org/ethercat/-/work_items/218)

For a separate bench topology with the NIC connected directly to the top
drive, use an alternate `axes_file` containing only the `top` entry at
position 0. Use the scanned positions for any downstream terminals on that
chain.

The CSV command interfaces cover `velocity` (m/s), `controlword_request`,
`mode_request`, and `torque_offset_nm`, in addition to the calibration
interfaces. Request `6` to shut down or `15` to permit the driver's existing
CiA 402 enable sequence. A shutdown request remains in force until a controller
explicitly permits enabling again or the hardware is reactivated. Mode requests
accept CSV (`9`). The torque override applies with a nonzero staged velocity
outside calibration, within the configured rated torque. Other command values
follow the existing fault and interlock handling.

The console’s ordered shutdown releases active motor controllers and puts all
supported G5 drives on the selected master into PREOP before releasing the
master. Use ordered shutdown while the ROS manager is running. Interrupting
cyclic traffic while the G5s are in OP can latch alarm 83.3. Fault reset offers
selected-drive and all-drive actions and requires an idle master with the
targeted drives disabled.
[Omron G5 communications synchronization alarm](https://files.omron.eu/downloads/latest/manual/en/i576_accurax_g5_servomotors_drives_with_ethercat_control_users_manual_en.pdf?v=1#page=718)

For USB Sysmac tuning on another machine, omit the tuning drive from
`enabled_axes` before launch. If ROS currently owns the drive, perform
ordered shutdown and release the master before the USB session starts. Check
`ethercat master` reports `Active: no`. Omron's G5 USB test operation requires
EtherCAT communications to be released. Coordinate USB ownership explicitly
with the tuning operator. If a drive
loses feedback or unexpectedly drops operation enabled, the host fault latches.
[Omron G5 user manual](https://www.omron.com.tw/data_pdf/mnu/i576-e1-08_r88m-k_r88d-kn_-ect.pdf?id=2644#page=479)
[Sysmac Studio Drive Functions manual](https://assets.omron.eu/downloads/latest/manual/en/i589_sysmac_studio_-_drive_functions_operation_manual_en.pdf)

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
   switches and have a 600 mm search budget on hardware. With `top` selected,
   calibration also finds the top carriage midpoint and switch span.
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
within those bounds. Both `gravity` and `viscosity` accept finite signed values.

For real backboard balance, select `top` and launch with
`pendulum_mode:=backboard force_plates:=true`. Bringup activates
`ankle_wrench` and loads the pendulum inactive. Activate the pendulum after
top calibration with live ankle wrench feedback and the motion profile inactive.

Select `top_motor` and activate `top_profile` for bounded carriage jogs in
metres. After calibration, switch to `backboard_pitch` and activate
`backboard_profile` for angular jogs in radians. `backboard_position_profile`
is available when `backboard_position_gain_s_inv` is positive. Only one
controller can own top carriage motion at a time. An encoder discontinuity or
lost feedback invalidates the angle reference and requires recalibration.

Use **Home position (rad)** to set `home_position_rad` within the pendulum
angle limits. The default is zero. Changing it while holding or balancing
sets the target for the next **Return home** request. Balancing can start
from the current angle, and the home position cannot change during a return.

In **System**, click **Torque delay (ms)**, enter a whole number from 0 to
1000 and click **Set**. The delay can change during balancing. The controller
starts recording torque on lifecycle activation and holds zero velocity if
the requested history is still unavailable. Zero uses the newest sample.
`time_torque_damping_s` sets the torque ramp duration at the start of
balancing. A duration of zero applies torque immediately. The live
`max_acceleration_rad_s2` parameter caps the model's angular acceleration
in either direction in both balance states. Setting it to zero freezes the
model’s integrated angular rate.

Use **Start cosine stability** to enter cosine stability and **Start
balancing** to switch to ordinary balance. Both actions require an active
controller and are available once any return finishes.
The cosine action calls the `/inverted_pendulum/activate_cosine_stability`
Trigger service. ML separation recovery applies in both balance states.

Set the cosine parameters live on `/inverted_pendulum`:

- `cosine_stability_center_rad` is the angle where the correction peaks.
- `cosine_stability_half_width_rad` is the distance from center to either
  edge of the cosine window. The default is 0.01 rad.
- `cosine_stability_strength_rad` is signed. At the center, the model subtracts
  twice this value from the angle in its gravity term. Zero gives ordinary
  pendulum dynamics.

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

On the real EtherCAT backend, the hardware publishes servo feedback on
`/g5_plot/dynamic_joint_states` and `/g5_plot/joint_states`, and the processed
ankle wrench on `/ankle_wrench_plot_broadcaster/dynamic_joint_states`. The
console, PlotJuggler, and robot state publisher use the existing topic names.
The real launch loads no plotting controllers. `ankle_wrench` still runs the
wrench calculation used by the experiment.

Set `servo_plot_decimation` and `wrench_plot_decimation` to positive numbers
of communication cycles between snapshots. Both default to 40, which gives
25 Hz at 1 kHz. A factor of 0 disables that stream. Publishing uses
`RealtimePublisher` worker threads at normal scheduling priority. With
`plot_cpu:=auto` the launch picks the highest allowed CPU outside the controller
manager's configured affinity. Specify `plot_cpu:=<number>` to select an allowed
CPU or `plot_cpu:=none` to use inherited affinity. A busy worker skips that
plot snapshot. Use **Start full-rate capture** for cycle-complete EtherCAT trials.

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
The recorder sizes its preallocated queue to the field list at capture start.
It records the configured drive and terminal PDO fields, including all four
raw ELM3604 sample and status words when the ELM is selected. The capture
includes both calibrated plate wrenches when force-plate acquisition is enabled.
The ED4072 and EL2124 are at ring positions 7 and 10 and require explicit
selection for cyclic capture. The EK1100 has no application PDO fields.
Terminal field power determines the electrical signals independently of
whether the terminal exchanges PDOs.
Allow roughly 7 MB/s for the three-axis and ELM configuration. If the recorder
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
| `controller_update_ns/<controller>` | Jazzy's measured duration of each synchronous controller's update. Zero means it did not run in this row, including inactive controllers and ticks skipped by lower-rate controllers. A triggered update with unavailable timing is NaN, including asynchronous controllers and updates that threw. The real launch takes the controller names from its assembled controller YAML. `controller_timing/available` verifies that the timing hook loaded, and `unlisted_updates` counts any invocations outside that list. |
| `ethercat_slave_<ring-position>` | DC register results from the send identified by `ethercat/receive_send_sequence`. `dc_0910` is the ESC's frame-latched DC time and `sync0_0990` is the G5's next SYNC0. Each has raw timestamp words, register width, reply WKC and one-based transmit frame number. |
| `elm/channel_1_6005_ns_lo`, `_hi` | The ELM's channel 1 sample timestamp in the received PDO. The commissioned ELM3604-0002 revision `0x00130002` already assigns its `0x1a10` timestamp PDO in SM3. Channels convert simultaneously and the live map provides the timestamp for channel 1. |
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
sync, motor queue, ELM queue and send. Bit 5 marks a missed send deadline. EtherCAT WKC states are 0 for zero,
1 for incomplete and 2 for complete.

Add `ethercat/application_time_from_read_ns`,
`reference_target_from_read_ns` or `send_call_from_read_ns` to
`cycle/read_entry_monotonic_ns` to recover the current row's scheduled
application time, DC reference target or host send-call time. To match those
values to a received PDO and its register reads, join the current row's
`receive_send_sequence` to the transmitting row's `staged_send_sequence`.

### Capture distributed clocks

The [cyclic DC profiling patch](../riser_hardware/patches/igh-1.6.13-cyclic-dc-profile.patch)
adds read-only FPRD datagrams to IgH 1.6.13
(`61cc654f5b721ddd54df0f58bdd34106d91c5359`). Apply it in the IgH source
tree with `git apply /path/to/igh-1.6.13-cyclic-dc-profile.patch` and build
with the [bench's existing native igc and kernel options](../../reports/riserms-ethercat-commissioning.md).
The patch requires the matching Linux master module and userspace
`libethercat.so.1`. The application picks up the extension from the library
it loads. Pass `igh_library_dir:=/path/to/igh/lib/.libs` on the EtherCAT
launch to use a staged build and retain the library selection across GUI
restarts. Stock IgH
still records controller, PDO and host timing fields and reports the unavailable
register capture in `ethercat/dc_profile_result` (zero means the exchange API
succeeded). The master queues diagnostic reads only during a capture.
The patched register exchange has 12 read slots. Drive DC registers take
priority over downstream terminal clocks. That diagnostic budget is
independent of the cyclic PDO field list.

Reconstruct each 64-bit timestamp as `(int(hi) << 32) | int(lo)` before
subtracting. For 32-bit registers use modular subtraction on the low words.
Use WKC 1 and matching frame numbers. A missing register response has NaN
values and a zero-width register is unavailable. Wait for OP, valid/fresh
ELM data with a nonzero timestamp and settled DC before interpreting the
differences. An acknowledged
`0x0990` can read zero before a SYNC0 pulse is scheduled. On the bench,
the ELM reached OP with complete WKC while reporting zero samples and a zero
timestamp. Repowering the terminal restored valid samples and advancing timestamps
with the same PDO and DC settings.

For the ELM, compare its `0x0910` against `0x6005` on the same receive row for
an approximate sample age at frame arrival. For each G5, compare its
`0x0990` against its `0x0910` on that row for the interval from the frame latch
to the reported next pulse. The ESC's `0x0910` includes the DC delay behavior,
and a SyncManager output buffer can commit only after a valid frame ends.
Allow for these effects when translating the differences into command margin.
The three-G5 plus ELM capture adds eight 20-byte datagrams, or 12.8 µs of
serialization at 100 Mbit/s when carried in the same frame. Use the reported
frame numbers to detect spillover. See the [ESC register description](https://download.beckhoff.com/download/document/io/ethercat-development-products/ethercat_esc_datasheet_sec2_registers_v3.3.pdf)
and [ELM360x technical data](https://infosys.beckhoff.com/content/1033/elm3xxx/3275194379.html).

### Phase consistency at 1 kHz

The hardware uses a 1 ms ELM SYNC0 period and a zero SYNC1 interval with
AssignActivate `0x0700`. With zero interval, SYNC1 follows SYNC0 and IgH
aligns the first pulse to the same 1 ms grid as the sends. With the previous
20 µs interval, IgH aligned the first pulse using the sum of the two
intervals, 1.020 ms. The resulting sample phase could change on restart
even while the terminal continued to produce exactly one sample per
millisecond. [Beckhoff ESC timing description](https://download.beckhoff.com/download/document/io/ethercat-development-products/ethercat_esc_datasheet_sec1_technology_v2.5.pdf#page=100).

For an inhibited baseline on the commissioned three-drive and ELM chain, use
`sync0_shift_ns:=600000 elm_sync0_shift_ns:=400000`. These are the shift
parameters for the G5s and the ELM, respectively. At those settings the
drive frame-start-to-SYNC0 interval was 92–103 µs and the ELM sample age
at frame arrival was 247–258 µs across two inhibited launches. A trial at
an ELM shift of 475 µs gave about
1.175 ms of age because the frame picked up the previous cycle's sample.
The terminal still reported a complete WKC and valid data. Check the sample
age band as well as timestamp increments and WKC in each launch before
using a run to evaluate deadlines. The G5 interval starts at frame arrival.
It includes the frame tail and the drive's internal time to accept the PDO,
so it does not measure the command-latching margin directly.

Open [bag_timing.ipynb](../../reports/bag_timing.ipynb) to check sequence
continuity and timing. Use the [EtherCAT timing review](../../reports/ethercat-timing-review.html)
for the recording path and timing bounds.

For a mock bench checkout, launch
`ros2 launch riser_bringup ethercat.launch.py drive_backend:=mock commissioning_disabled:=0`.
