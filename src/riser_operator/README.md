# RISER operator

The Stage 1 console runs independently from bringup on the operator workstation.
It supports an owned local Gazebo session and an inhibited robot session adapter
via the existing SSH alias. The robot adapter has stand-in tests and still requires
a matching deployed checkpoint and inhibited bus acceptance. See [the checkpoint](../../docs/operator_gui_progress.md)
for current limits and tests.

In the lab's Ubuntu 24.04 Jazzy Distrobox, build from the shared checkout.
Source the underlay for the build, then source the resulting overlay and use
the existing ROS-compatible PySide6 environment:

```bash
distrobox enter --no-tty riser-jazzy
cd ~/riser-control
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select riser_bringup riser_operator
source install/setup.bash
source ~/.venvs/riser-jazzy-noble/bin/activate
ros2 run --prefix "$VIRTUAL_ENV/bin/python" riser_operator operator --local-gazebo
```

Use `--ssh-host riserms` for robot discovery. Start system on that target requires
clean matching Git checkouts, the built operator package on riserms, an idle
PREOP EtherCAT bus and no observed ROS manager. The Stage 1 real launch recipe
uses `commissioning_disabled:=1` and the bottom-only footplate configuration.
The target retains a session record and log, and Shutdown system uses the existing
ordered drive shutdown before interrupting the owned launch. Real deployment and
physical servo power-off confirmation follow the handoff procedure. If PySide6 is
installed on the system Python, the `--prefix` is unnecessary. The same
entry point can also be run as `python -m riser_operator.app`.

Select one supported angle at unity motor gain before Start system.
The local launch sets the corresponding axis mask, leaves the calibration
and model controllers inactive, enables telemetry, and suppresses the legacy
wrench input GUI. Calibrate becomes available after the matching owned graph
and healthy motor feedback appear. The existing calibration controller performs
the simulated motion and the operator observes its result parameters and
releases it on completion. Use Shutdown system before closing or changing
targets. Restart repeats the owned launch after verified teardown.

The command log is stored under `~/.local/state/riser_operator/` on the GUI
workstation. References, model execution, perturbations, recording and advanced
motion controls remain unavailable in this stage. Existing engineering
commissioning workflows can still use `riser_motion g5_console`.

For the opt-in integration test, choose an unused local-only ROS domain and
set `QT_QPA_PLATFORM=offscreen` before executing
`python src/riser_operator/test/gazebo_lifecycle.py`.
