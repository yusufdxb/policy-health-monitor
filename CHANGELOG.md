# Changelog

All notable changes to this project are documented here. Format loosely follows
[Keep a Changelog](https://keepachangelog.com/); versions follow semantic versioning.

## [Unreleased]

### Added
- `phm_core/stream_detectors.hpp`: per-tick detectors for sensor and action streams (z-score,
  rate limit, CUSUM, repeat fraction, saturation, roughness, shrinkage Mahalanobis, kinematic,
  state-action and command-tracking residuals), per-mode scaling, max fusion and a
  recording-level threshold. Library only; no node publishes them.
- `phm_fault_eval` and `benchmark/fault_eval/`: comparison with the existing detectors and simple
  limits on a closed-loop synthetic robot and on recordings with injected faults, with session
  splits, a tested leakage check, and the protocol committed before the results. The new fusion is
  a candidate only: its false alarms on robot data depend on the calibration sessions
  (`phm_fault_eval split-sensitivity`).
- `docs/JANUARY_VALIDATION.md`: fixed criteria for the planned hardware recordings.
- `docs/STAGE1_RUNBOOK.md` and `phm_stage1`: operator runbook, recording and day checks, sealing and the
  stage 1 stop rule of that plan. Rehearsed on synthetic recordings only.
- `docs/JANUARY_VALIDATION.md`, amendment of 2026-12-21 before any data: threshold recordings over three power
  cycles, a restart summary and a pooled secondary analysis. No criterion changed. `phm_stage1` enforces the schedule,
  checks restarts from the log and binds policy, latent limit, sequence and format before the robot moves.
- `phm_stage1` logs stopped trials, natural events and repeated days, refuses to repeat a completed trial, and checks signs
  and units of a recording against physics.
- `phm_fault_eval` and `phm_stage1` score each fault from a saved detector state. Same output to the last byte, about
  15 times less CPU time. `StreamDetector::clone()` and `OodCore::copy_state_from()` are new.
- `docs/RECORDING_FORMAT.md`: `phm-recording/1`. `scripts/rehearse_stage1.sh`: stage 1 from acquisition to verdict, with
  failures.
- `benchmark/exploratory/calibration_transfer`: exploratory diagnosis of the calibration instability on
  development data. The candidate, its thresholds and the January criteria are unchanged.
- `benchmark/exploratory/calibration_sample_size`: exploratory, false-alarm events against the number of threshold
  recordings, and calibration designs under the registered January rule.
- `benchmark/exploratory/acceptance_redesign`: exploratory proposal on the January pass/fail test, for the owner to decide. The
  registered plan is unchanged.
- `docs/go2/trials_2026-10-06.csv` and `scripts/go2_trial_table.sh`: per-trial table of the 10-fault GO2 session, computed
  from the private recordings.
- `test_detectors_node` and `test_recovery_node` no longer depend on host load.
- GO2 shadow integration: a third software-induced fault, `freeze_sensors`. The policy is
  fed the sensor reading of the first faulted tick (observation terms 0 to 35) together
  with its own live previous action (terms 36 to 47), so the latent need not become
  constant, unlike `freeze_obs`. Available in the shadow node (`fault:=freeze_sensors`),
  the offline replay (`--fault freeze_sensors`) and the session script (`FAULTS`
  variable, kind `sensors`, default `freeze stop` unchanged). `phm_go2_summarize` emits
  `fault_sensors` and `phm_go2_plot` writes `go2_sensors_fault.svg` only when such trials
  exist. Run on the robot on 2026-10-09 (one trial) and 2026-10-17 (5 standing and 5
  walking trials, shadow mode); results in the README.
- `phm_core::StaleSignalAdapter`: flags a sensor channel group that repeats exactly for
  more than a set number of ticks. The GO2 shadow node runs it on the gyroscope and on each
  joint's q and dq with `stale_check:=true` (limits `stale_gyro_max_repeats` 5,
  `stale_joint_max_repeats` 12 ticks) and publishes its verdicts on `/phm/verdicts`
  (source `stale:/lowstate`). It detects exactly held values only.
- `phm_go2_stale_monitor`: the same stale-input check on live `/lowstate` without a shadow
  policy.
- Two partial shadow faults, `gyro_stuck` and `joint_stuck` (front-left calf q and dq),
  and the session-script switches `FAULTS` kinds `gyro` and `joint` and `STALE_CHECK`.
- `phm_detectors_node` parameter `dead_startup_grace_sec` (default 0, unchanged
  behavior): no dead-topic verdict for a topic not yet seen until this long after startup.
  The GO2 configs use 5 s; every earlier session raised dead-topic alerts during DDS
  discovery.
- `phoenix_live_session.sh` and `phm_go2_phoenix_detectors.yaml`: PHM beside a
  go2-phoenix policy that is in control of the robot, scoring the policy's own published
  latent with a fixed threshold. Advisory only: no shadow policy, no `phm_recovery`, and
  nothing it publishes is read by the policy. Stops on `<out_dir>/STOP`; `BAG_EXTRA` adds
  topics to the recording.
- `phm_go2_ood_replay` and `phm_go2_stale_replay`: the deployed latent detector and
  stale-input check run offline on arrays in an `.npz`, for labeled fault replay.

### Hardware results (documented in the README)
- 2026-10-09: live-sensor shadow check, one `freeze_sensors` trial.
- 2026-10-17, shadow mode, robot walking under the Unitree sport controller: 352 s of
  scripted walking, turning and stopping with no alarm; `freeze_sensors`, `gyro_stuck`
  and `joint_stuck` while walking, 5 trials each.
- 2026-10-17, the Phoenix walking policy model_2750 in control (scripted stand-up ramp,
  then a policy stand and four 2 s walks at 0.3 m/s): PHM advisory on the policy's own
  latent, 0 of 2,445 latent and 0 of 2,451 stale-check verdicts violating. Faults for
  these runs, including drift, clipping, noisy holds and spikes, were replayed offline;
  neither detector caught the non-exact faults.

## [0.2.0] - 2026-10-06

### Changed (0.2.0: C++ migration)
- Every package is C++ (`ament_cmake`). The detector, calibration, severity, hysteresis,
  OOD, health-detector, arbitration, recovery and synthetic-stream logic is the
  ROS-independent library `phm_core`, which also builds with plain CMake and installs a
  `find_package(phm_core)` config. The Python packages, their setuptools / pip / pytest /
  ruff metadata and the pip distribution are removed.
- `phm_ood` and `phm_ood_cpp` run one lifecycle-node implementation over one OOD core.
  Each keeps its node name, verdict source, parameters, QoS, stamping and malformed-input
  behavior. `phm_ood` now declares its parameters at construction (so configure, cleanup,
  configure works) and answers a mid-stream dimension change with a bad-input verdict
  instead of raising.
- The plain rolling-spread kernel reads the window in place from a ring buffer (no
  per-frame copy or allocation) and reproduces NumPy's evaluation order, so a threshold
  calibrated offline scores identically at runtime. It is built with `-ffp-contract=off`.
- Launch files are XML (`*.launch.xml`), replacing `*.launch.py`.
- The GO2 integration is the colcon package `phm_go2`: `phoenix_shadow_embedder` (ONNX
  Runtime C++ API; observation assembly ported from go2-phoenix and pinned by a parity
  fixture), `phm_go2_probe`, `phm_go2_summarize`, `phm_go2_plot` (SVG figures) and the
  offline `phoenix_shadow_replay`. `onboard_session.sh` runs these executables directly.
- The benchmark (`phm_benchmark`) and the alpha-sweep demo (`vla_monitor_demo`) are C++,
  with NumPy-compatible random streams and PyTorch-identical initialization. Benchmark
  rows `RND (numpy)` and `RND (torch, gradient-trained)` are now `RND (closed-form)` and
  `RND (MLP, gradient-trained)`; the demo figure is `alpha_sweep.svg`.
- CI builds the ROS-free superbuild (`standalone/`) and the colcon packages, and runs
  `scripts/check_public_hygiene.sh`, `scripts/check_no_project_python.sh`,
  `scripts/check_install_overlay.sh` and `scripts/check_benchmark_reproduces.sh`.

### Added
- `phm_tools` (header-only JSON / SVG / small-MLP helpers for the offline tools).
- `phm_sim`'s `phm_chain_bench` and `scripts/measure_chain.sh`: end-to-end timing of a
  running graph (embedding to verdict, health and recovery output, CPU and memory).
- ROS graph tests (gtest on live rclcpp graphs) for the detectors, OOD, arbiter and
  recovery nodes.
- First onboard run on a Unitree GO2 (shadow mode, robot standing): session results,
  figures and the isolated end-to-end chain timing on the onboard computer are in the
  README's "On a real robot" section and status table.

### Fixed
- Treat non-finite rolling spread as a detector-health fault.
- Align the C++ embedding subscriber with the best-effort QoS contract.
- The 0.1.x Python `phm_ood` node created its verdict publisher in `on_activate` but never
  activated it, so on a live graph it dropped every verdict (reproduced: 0 verdicts on
  `/phm/verdicts` during 6 s of 10 Hz embeddings). The C++ node activates its publisher,
  and `phm_ood_cpp/test/test_ood_node.cpp` checks that both interfaces publish.
- Warn when a non-positive threshold leaves either OOD node inert.
- The docs said the arbiter turns a non-finite-spread verdict into a health degradation. It
  does not: a fresh non-violating verdict never changes `/phm/health`. The docs now state
  this limit; the behavior is unchanged.
- Hardened the `.npz` / `.npy` reader against malformed files (out-of-range lengths and
  offsets, overflowing shapes), which could read past the buffer.
- An empty first embedding no longer pins the OOD dimension to 0; `window` beyond 100000
  and hysteresis / `compute_every` values that do not fit in an int now fail configure for
  both OOD node interfaces (`phm_ood` declares no parameter ranges); the hysteresis run
  counter saturates instead of overflowing.
- `phoenix_shadow_embedder` refuses a model without an `action` output at startup;
  `phoenix_shadow_replay` validates its input arrays.
- GO2 session: `onboard_session.sh` measured CPU in whole seconds (`ps -o times`), which
  rounds the C++ nodes (about 1% of a core) to zero; it now reads clock ticks from `/proc`.
  Its `ARB_STALENESS` default is 1.5 s instead of 1.0 s: with 1 Hz detector verdicts, a
  1.0 s limit produced brief stale `DEGRADED` reports when the arbiter's timer lined up
  with the detectors' tick (seen in a desktop rehearsal: 4 of 1200 nominal health
  messages). `preflight.sh` checks the setup before a session.
- `phm_go2_plot` titled the nominal figure "spread stays above the collapse threshold"
  whatever the data showed. A 1st-percentile threshold leaves about 1% of nominal samples
  below it (119 of 14,971 on the robot), filtered by the OOD node's hysteresis and severity
  floor. The title now follows the data and the subtitle counts the samples below the
  threshold. The stop-fault figure drops a y label that overlapped its tick labels.
- `vla_monitor_demo/README.md` stated a +0.050 lead time on a 41-point alpha grid
  (monitor 0.325, output 0.375). Neither the Python demo nor its C++ port reproduces that:
  both give +0.025 (monitor 0.350, output 0.375). The README now says so; the 21-point
  headline (+0.05) is unchanged.

### Changed
- Publish reproducible native-runtime evidence and add a CI guard against publishing
  machine-local paths or private hardware identifiers.

## [0.1.0] - 2026-06-06

First public release.

### Added
- Top-level `pyproject.toml`: the ROS-free stack (`phm_core`, `phm_detectors`, `phm_ood`,
  `phm_arbiter`, `phm_recovery`, `phm_sim`) is now `pip install`-able without ROS.
- CI jobs for a clean-environment `pip install` + import smoke and the full pure-Python
  test suite, alongside the existing `colcon build` job on `ros:humble`.
- Installation section in the README (pip for the library, colcon for the full ROS 2 graph).

### Fixed
- Corrected the author email in `phm_core` package metadata.

### Notes
- Foundation stack from the initial build: 8 ROS 2 packages (`phm_msgs`, `phm_core`,
  `phm_detectors`, `phm_ood`, `phm_arbiter`, `phm_recovery`, `phm_ood_cpp`, `phm_sim`),
  a threshold-free reliability benchmark vs Mahalanobis / RMD / KNN / RND, and a C++
  `rclcpp` runtime node (plain / Eigen / LibTorch backends).
- Target-platform validation with real-policy embeddings, on-device latency, false-positive
  rate, and an induced-failure hardware demo remains pending.
