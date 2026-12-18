# RISER operator GUI checkpoint

## Stage 1 — independent console, lifecycle, shared session

2026-12-18. Stage 1 acceptance passed on local Gazebo, stand-ins and the real
EtherCAT bus with the existing servo-disabled commissioning mode. Stage 2
has not started. See the matched-revision acceptance addendum below.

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

### Remaining limitations and next stage

1. External ownership remains read-only. A restarted GUI attaches read-only;
   recovery of ownership after GUI process death is a remaining limitation.
   The real-bus test covered owned startup, observed feedback, virtual
   calibration and ordered shutdown; restart was verified on Gazebo and the
   SSH stand-in.
2. Local GUI requires shutdown before normal close. Remote process persists
   independently. The local isolated process group handles the Gazebo server
   left behind by the launch wrapper. IP state currently displays controller
   lifecycle only; authoritative experimental state arrives in Stage 3.
3. Stage 2 is the next implementation stage.
   Implement servo_disabled rename, reference-only bottom DC participation,
   actual motion claims and System/Motion commissioning diagnostics per handoff.
   Do not infer physical actuation, signs, power or brake safety.

Quickstart: [riser_operator README](../src/riser_operator/README.md).


## Matched-revision real-bus acceptance — 2026-12-18

- Ezra reconciled the branches and committed the existing bottom torque-angle
  coefficient change. Both clean checkouts were verified at
  `c534858dc600f5248b329463f137340c391b20da`.
  Built `riser_bringup riser_operator` on both hosts using
  `colcon build --symlink-install --packages-select riser_bringup riser_operator --event-handlers console_direct+`.
  The existing riserms hardware build has `RISER_WITH_IGH=ON`; its code did
  not change. Checked package prefixes under `~/riser-control/install`.
- Initial GUI preflight failed before launch because EtherCAT descriptions
  contained byte 0xb1. Status reported absent, master inactive, all 11
  slaves PREOP. Fixed diagnostic decoding with a focused regression test in
  `bc96aca2190b85a5d598989b004d3a30155e7569`.
  Ezra pushed and synchronized both hosts to that exact clean SHA.
  Rebuilt the operator on riserms and the operator/bringup on riserhost.
  Actual read-only `remote_session.bus_idle()` then returned True.
- Final regression command from the previous section: **36 passed**.
  Build succeeded with no project compile warnings.
- Actual acceptance ran the PySide6 Window for riserms offscreen from the
  Jazzy container with `ROS_DOMAIN_ID=0` (existing lab domain).
  Verified clean SHA, empty manager graph, master idle/inactive, all 11 slaves
  PREOP, and user-confirmed physical servo power OFF before launch.
  Launch was `ros2 launch riser_bringup ethercat.launch.py drive_backend:=real commissioning_disabled:=1 enabled_axes:=bottom pendulum_mode:=footplate force_plates:=true load_motion_inactive:=true operator_session:=2fc878309e8943889ea48d17fe7da2d9`.
  GUI matched token and real graph, observed bottom ready=2, feedback_valid=1,
  controlword=0, statusword=608 (0x0260), fault_code=0, host_fault=0,
  target_velocity_counts_s=0. Bottom ring position 0 and terminals 4–10 OP;
  excluded motor positions 1–3 PREOP; DC reference slave 0.
- Strict calibration activation response ok=true. Only bottom velocity and
  calibration resources were claimed by calibration; ankle-wrench capture
  claim remained active. Virtual limits -0.077000 m and +0.077000 m,
  midpoint 0.000000 m, `result.bottom_motor.valid=true`, strict deactivation
  accepted and controller observed inactive. Final virtual position
  approximately -0.0000005 m and actual encoder counts -6 (unchanged from
  initial sampled counts); controlword 0, statusword 0x0260.
- GUI Shutdown invoked the existing ordered script, set RiserSystem inactive
  then unconfigured, and interrupted the verified launch. Driver summary:
  OP=42188, incomplete=0, enabled=0, faulted=0, WKC incomplete counts all 0,
  longest burst=0, actual encoder range [-7,-5], max interval 1155590 ns.
  Final independent diagnostics: master Idle/Active no, all 11 slaves PREOP,
  four drives each status 0x0260 and error/detail 0x0000, empty ROS graph.
  Target status `exited`, `ordered_stop=true`, `idle_confirmed=true`.
  The existing ROS controller manager emitted duplicate-cleanup warnings
  and pal_statistics invalid-context errors during process teardown;
  both owned processes exited cleanly and final bus checks passed.
- Local log `~/.local/state/riser_operator/20261218T120527095159.log`;
  target log `~/.local/state/riser_operator/robot/2fc878309e8943889ea48d17fe7da2d9.log`.
  Failed preflight log `~/.local/state/riser_operator/20261218T120310991999.log`.
  No powered motion, SDO writes, service/module installation, or physical
  sign/mechanism verification. Physical actuation remains outside scope.
