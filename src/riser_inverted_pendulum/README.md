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

# Button torque perturbations

Set `button_1_csv_path` and `button_2_csv_path` on `inverted_pendulum` before
configuration. Use absolute paths to headerless CSVs with one torque in N·m
per line and one sample per update. The installed `config/button_positive.csv`
and `config/button_negative.csv` are opposite 3 N·m half-cosine pulses lasting
0.5 s at 1 kHz.

Activate the controller and use **Start buttons** in the console or call
`/inverted_pendulum/activate_buttons` (Trigger). Button 1 reads published
`ankle_wrench/torque.x` and button 2 reads `ankle_wrench/force.z`. Set
`button_1_threshold` and `button_2_threshold` in the corresponding published
units. Measure the released and pressed values with the temporary wiring to
pick thresholds after the existing calibration, transforms, and tare.

`button_cooldown_cycles` defaults to 50. Each input must read low for that
many updates on entry. After a press, the controller waits for the cooldown,
then requires the same number of consecutive low updates to arm it again.
Each accepted press adds its CSV to the already playing pulses. Both
contributions scale with the current absolute angle, from zero at neutral
to full amplitude at 0.07 rad. Their sum goes through the existing soft and
hard limits. With buttons wired, use this mode for balance.
