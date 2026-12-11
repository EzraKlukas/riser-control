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
