# RISER operator GUI checkpoint

## Stage 1 — independent console, lifecycle, shared session

2026-12-18. Stage 1 implementation checkpoint, local Gazebo and stand-in
acceptance passed. Actual robot launch acceptance is pending a matched
deployment. Stage 2 has not started.

- Implementation commit `61aa514b0507e8d193e39da8b77b94b5ef4eaf76`, based
  on workstation `6c44082a70775559086abe0d0fb9e3bad7e659d2` (development).
- The pre-existing local edit in `src/riser_bringup/config/axes.yaml` zeros
  the bottom torque-angle coefficients. It was present during local simulation
  tests and excluded from the commit.
- riserms was rechecked after Ezra's push. Clean development at
  `a1ad1e0f9171ccf17065356619688bd55c1b5bcd` (Cyclic dc profiling script enable).
  The workstation checkpoint and this newer remote revision must be reconciled
  through normal Git workflow before deployment. No push or remote source/build
  changes were made.
- Host Ubuntu 26.04; all ROS/Qt commands ran inside the existing Ubuntu 24.04
  `riser-jazzy` Distrobox. Existing `~/.venvs/riser-jazzy-noble` supplies
  PySide6 6.12.1. No installation or system service changes.

### Completed

- New `riser_operator` package with stable operator entry point, six pages,
  persistent reference and trial sidebar, main-column command log, copy,
  collapse, pop-out, and durable log. The existing commissioning console
  remains available. Future reference/model/wrench/recording controls are
  explicitly unavailable.
- Shared target and ROS graph adapters, typed asynchronous controller state,
  calibration result and switch requests, source/receipt freshness, mode mask,
  reserved gain validation, unique launch identity, and external read-only
  observation. Local Gazebo starts with `wrench_input:=false` and selected
  axes, uses existing calibration, and restarts after verified teardown.
- Robot SSH adapter uses controlled argv, BatchMode, strict known host keys,
  timeouts, clean matching Git revisions, PREOP/idle bus and graph preflight.
  Target-side process identity, boot ID, launch argv, SHA and log are retained.
  Existing `commissioning_disabled:=1` bottom-only recipe and ordered
  `shutdown_g5_drives.sh --stop-controllers` are used. The adapter was tested
  with stand-ins only. No physical launch was attempted.
- Both launch entry points accept optional `operator_session` description
  identity. Defaults and existing command semantics are preserved. No new
  control law, motor angle gain execution, real-bus mask change or servo flag
  rename in this stage.

### Verification

Commands below ran inside `distrobox enter --no-tty riser-jazzy -- bash -c '…'`
from the workspace. Source `/opt/ros/jazzy/setup.bash` for build, and
`install/setup.bash` plus the existing PySide6 venv for tests.

- `colcon build --symlink-install --packages-select riser_bringup riser_operator --event-handlers console_direct+`
  — both packages passed; no compiler warnings. No C++ target was changed.
- `QT_QPA_PLATFORM=offscreen python -m pytest -q src/riser_operator/test src/riser_bringup/test/test_g5_calibration.py src/riser_bringup/test/test_reference_limits.py src/riser_bringup/test/test_xacro.py`
  — 35 passed. Includes strict switch acceptance/refusal, fresh/unique graph
  and mask, SSH quoting/error/timeout stand-ins, checked inhibited remote
  recipe, target PID ownership and ordered stop, and existing bringup tests.
- `QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python src/riser_operator/test/gazebo_lifecycle.py`
  — exit 0. Offline start, bottom-only graph and valid feedback, strict
  calibration activation accepted, bottom calibration results valid,
  controller deactivation observed, new owned token after restart, ordered
  local shutdown and absence of manager/feedback publishers. Local log
  `~/.local/state/riser_operator/20261218T115216117838.log`. A first probe
  exposed GPIO mask parsing and a Gazebo server orphan after the ruby wrapper
  exited; corrected and repeated the integration successfully. The isolated
  test domain was checked empty after teardown. No duplicate wrench GUI.
- Styled offscreen Home at 1280×800 and 1440×900: sidebar scrollbar maximum
  0 at both dimensions, persistent reference fields and command log in main
  pane verified. `ros2 run --prefix "$VIRTUAL_ENV/bin/python" riser_operator operator --help`
  returned the installed CLI options.
- Actual read-only GUI SSH discovery of riserms, domain 0, exit 0, log
  `~/.local/state/riser_operator/20261218T113929300463.log`. Remote diagnostics
  `ethercat slaves` and `ethercat master` showed 11 slaves PREOP, master Idle,
  Active no, reference clock Slave 0, link UP. Remote node list was empty at
  diagnostic time. No inferred physical power state.

### Remaining acceptance and next stage

1. Review the checkpoint and reconcile workstation/riserms branches and the
   existing local axes configuration with Ezra. User controls push. Build
   matching clean intended deployment on riserms, verify exact SHA and package
   prefixes. Only then exercise the Stage 1 robot launch/attach, inhibited
   feedback, calibration if feasible, ordered shutdown and reconnect using
   the existing disabled flag and explicitly confirmed physically OFF servo
   power. External ownership remains read-only. A restarted GUI attaches read-only;
   recovery of ownership after GUI process death is a remaining limitation.
2. Local GUI requires shutdown before normal close. Remote process persists
   independently. The local isolated process group handles the Gazebo server
   left behind by the launch wrapper. IP state currently displays controller
   lifecycle only; authoritative experimental state arrives in Stage 3.
3. Stage 2 remains the next implementation stage after Stage 1 acceptance.
   Implement servo_disabled rename, reference-only bottom DC participation,
   actual motion claims and System/Motion commissioning diagnostics per handoff.
   Do not infer physical actuation, signs, power or brake safety.

Quickstart: [riser_operator README](../src/riser_operator/README.md).
