# Ankle torque input

In wrench-driven balance, `ml` uses the aggregated `ankle_wrench/torque.y`.
The pitch modes use `ankle_wrench/torque.x`. Footplate mode reverses its sign
for toes-up pitch, and backboard mode uses its published sign.

# Feed-forward mode

`feed_forward` is a boolean ROS parameter. Gazebo bringup defaults to
`true`, and the controller defaults to `false`. Change it in either
direction while the active controller is holding, for example after a
return to home completes.

```sh
ros2 param set /inverted_pendulum feed_forward true
```

Feed-forward seeds the model from measured joint position and velocity
when balance starts from hold. The pendulum dynamics then use the
integrated model angle and commanded rate. Angular limits and
return-to-home use measured joint state.

Closed-loop balance predicts 7 ms ahead using recent velocity commands.
The acceleration estimate uses the elapsed update times between commands.
Deactivation clears the prediction history.

# Button torque perturbation

The controller claims `digital_inputs/button_1` through
`digital_inputs/button_4` when declared by the backend. Button 4 triggers
the perturbation. The waveform still uses the existing
`button_1_csv_path` startup parameter. It selects a
headerless CSV with one torque in N·m per line. The default is the installed
`config/button_negative.csv`, a 3 N·m half-cosine pulse lasting 0.5 s at
1 kHz. An empty path disables button mode.

Activate the calibrated controller, then choose **Start buttons** in the
console or call `/inverted_pendulum/activate_buttons` (Trigger).
`button_cooldown_cycles` defaults to 50. Button 4 must read low for that many
updates before a high is accepted. After a press, the same cooldown and
low interval are required to arm it again. Accepted presses can overlap.
The torque scales with absolute angle up to full amplitude at 0.07 rad
and goes through the existing soft and hard limits. If button 4 becomes
unavailable in button mode, the controller sends zero velocity and reports
an update error.

`button_torque_gain` defaults to `1.0`. Change it while the controller is
active to scale the button waveform, including a pulse already playing.
Use `-1.0` to reverse the waveform, `2.0` to double it, or `0.0` to mute it.

```sh
ros2 param set /inverted_pendulum button_torque_gain -1.0
```

On EtherCAT, the EL1124 channels map in terminal order to buttons 1–4.
The driver locates the terminal by product identity downstream of the
EK1100, with either ordering relative to the ELM3604. Healthy PDOs give
0 or 1 for every channel, including unwired channels. A missing terminal
or invalid process data gives NaN. The channels appear in
`/g5_plot/dynamic_joint_states` with feedback enabled. Use
`commissioning_disabled:=1` to check input states with drive motion inhibited.

See the [Gazebo backend README](../riser_gazebo/README.md#simulated-digital-inputs)
for the equivalent simulation controls.

## Plot pendulum torque

Use the controller manager's built-in ros2_control introspection. The
signals are available while the pendulum controller is active and running
synchronously, as it does by default. In PlotJuggler, select **ROS2 Topic
Subscriber** under **Streaming**, press **Start**, and select both topics.

- `/controller_manager/introspection_data/names`
- `/controller_manager/introspection_data/values`

Filter the series list for `inverted_pendulum.`. The values stream carries
the full registry at the controller manager rate when subscribed. You can
close the stream when you finish inspecting a trial. The same topics can
be recorded together for offline analysis. [ros2_control Jazzy introspection guide](https://control.ros.org/jazzy/doc/ros2_control/doc/introspection.html)

| Series suffix | Torque in N·m |
| --- | --- |
| `button_csv_torque_nm` | Sum of the currently playing button CSV samples, before scaling |
| `button_scaled_torque_nm` | CSV torque after the angle-dependent gain and `button_torque_gain` |
| `button_applied_torque_nm` | Button torque fed into the model after soft-limit attenuation |
| `input_torque_nm` | Scaled button torque or projected, delayed ankle torque |
| `user_torque_nm` | Input torque after the entry ramp and soft-limit attenuation |
| `soft_limit_restoring_torque_nm`, `soft_limit_damping_torque_nm` | Weighted soft-limit contributions |
| `gravity_torque_nm`, `viscous_torque_nm` | Signed model contributions |
| `net_torque_nm` | Total model torque before acceleration and velocity limits |

The button-specific signals are unavailable outside button mode. The
model torque signals are unavailable while holding or returning.

### Add another signal

For example, to plot the already calculated `limited_acceleration`:

1. Add persistent storage to `Introspection` in
   [inverted_pendulum_logic.hpp](include/riser_inverted_pendulum/inverted_pendulum_logic.hpp).

   ```cpp
   double limited_acceleration_rad_s2 = Unavailable;
   ```

2. Copy the value immediately after computing it in `update()`.

   ```cpp
   introspection_.limited_acceleration_rad_s2 = limited_acceleration;
   ```

3. Add one line to `for_each_introspection_value()`.

   ```cpp
   visit("limited_acceleration_rad_s2", &introspection_.limited_acceleration_rad_s2);
   ```

The controller registers these addresses during configuration. The snapshot
resets to NaN each cycle, so signals assigned only in certain branches show
NaN elsewhere. For an enum or boolean, copy a numeric value into a
`double` field. For a vector or struct, use a named field for each component
you want to plot. Store the result in the snapshot so the registered address
survives every update.

Rebuild from the workspace, source the overlay, and restart the usual
launch. Once the controller is active, the example appears as
`inverted_pendulum.limited_acceleration_rad_s2`. ROS also lets you check for
the series before opening PlotJuggler.

```sh
colcon build --symlink-install --packages-select riser_inverted_pendulum
source install/setup.bash
ros2 topic echo --once --qos-durability transient_local \
  /controller_manager/introspection_data/names
```
