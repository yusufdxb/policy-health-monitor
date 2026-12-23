# Validation

Evidence per component, moved from the top-level README.


- **Test suites**: Evidence: colcon on Humble: 300 tests in 10 packages, 0 failures (gtest, including live rclcpp-graph tests of the detectors, OOD, arbiter and recovery nodes, plus ament lint). Standalone CMake, no ROS: 26 CTest entries (gtest suites and the docs/RESULTS.md example), 0 failures; Environment: Desktop, ROS 2 Humble (colcon) and standalone CMake
- **ROS 2 graph**: Evidence: 10 `ament_cmake` packages build with `colcon` on Humble; the install overlay passes `scripts/check_install_overlay.sh`. On the GO2's onboard computer (aarch64) the C++ tree builds 10/10, `phm_core` (160 tests) and `phm_go2` (35 tests) pass, and an offline replay of the shadow policy matches the desktop reference (sensor observation terms bit-identical, action and latent within 2e-6); Environment: Desktop and GO2 onboard computer (aarch64)
- **Benchmark: collapse failure**: Evidence: PHM AUROC 1.000 (95% CI [1.000, 1.000]), FPR@95 0.000. Best baseline is KNN at AUROC 0.419; the rest are 0.03 to 0.12; Environment: Synthetic policy streams
- **Benchmark: shift failure**: Evidence: PHM AUROC 1.000, and Mahalanobis, Relative Mahalanobis, unnormalized KNN and both RND forms also 1.000; Environment: Synthetic policy streams
- **Stream detectors against simple limits**: Evidence: [benchmark/fault_eval/README.md](../benchmark/fault_eval/README.md): mean detection over non-exact faults on GO2 recordings with injected faults 0.414, against 0.341 (simple limits), 0.388 (simple limits or existing) and 0.059 (existing), for one calibration. False alarms: 0 in 70 s (95% upper limit 190 per hour); over 160 calibration splits a median of 1 and up to 8 of 11 healthy recordings alarmed; 4 of 16 with calibration and test days swapped. Synthetic robot: 0.598 against 0.252, 0.51 false alarms per hour. A candidate, not recommended; Environment: Offline, desktop; not run on the robot, no natural failures
- **Detector cost**: Evidence: Benchmark: 0.54 us per frame, fit and score amortised over the stream, median of 30 repeats (C++, [benchmark/RESULTS.md](../benchmark/RESULTS.md)). Detector core per frame (`bench_latency`, D=384, W=30, plain backend): p50 3.9 to 4.0 us, p99 4.4 to 5.1 us over 3 runs; the pre-migration C++ core measured p50 7.4 us on the same machine. On the GO2's onboard computer: p50 14.7 to 14.8 us, p99 15.8 us over 3 runs, against p50 25.4 us for the pre-migration core; Environment: Desktop x86-64 and GO2 onboard computer
- **End-to-end chain**: Evidence: `scripts/measure_chain.sh`, synthetic 50 Hz embeddings, D=384, 500 Hz auxiliary topic: embedding to OOD verdict p50 0.08 ms, p99 0.17 to 0.22 ms, 4850 of 4850 verdicts received (two runs); fault to `/phm/cmd_vel` zero velocity 0.48 to 0.49 s (mostly window refill and hysteresis); each C++ node 0.2% to 1.0% of one core and 24 to 28 MB RSS, against 1.7% to 6.4% and 58 to 63 MB for the Python nodes it replaced. One run with 5 trials on the GO2: embedding to OOD verdict p50 0.19 ms, p99 0.37 ms, 4850 of 4850 verdicts received; fault to `/phm/cmd_vel` zero velocity 0.47 s in 5 of 5 trials, with `/phm/cmd_vel` reaching nothing because the recovery output is not connected to the robot; each node 0.3% to 2.2% of one core and 10 to 13 MB peak RSS; Environment: Isolated localhost graph, on a desktop x86-64 machine and on the GO2's onboard computer
- **Shadow-mode health monitoring**: Evidence: Onboard build, CPU cost, nominal health output, time to software `STOP` for `freeze_obs`, `stop`, `freeze_sensors`, and, during scripted walking, `freeze_sensors`, `gyro_stuck` and `joint_stuck`; 352 s of scripted walking, turning and stopping with no alarm ([On a real robot](RESULTS.md#on-a-real-robot)); Environment: GO2, 2026-10-06, 2026-10-09 and 2026-10-17
- **Policy in control, advisory PHM**: Evidence: 1 stand drill and 4 short forward walks (49 s in all) with 0 false alarms, an upper limit of 272 per hour; synthetic faults replayed offline on those recordings; Environment: GO2 (Phoenix model_2750), 2026-10-17; offline replay
- **Data used**: Evidence: Benchmark: synthetic policy streams. Shadow mode: the 384-D latent of the go2-phoenix stand-v3 policy on live `/lowstate`, with the robot standing (2026-10-06), under external operator control (2026-10-09), and walking under the Unitree sport controller (2026-10-17). In control: the 384-D latent of the Phoenix walking policy model_2750 while it controlled the robot for one stand and four 2 s walks (2026-10-17), plus offline fault replay on those recordings; Environment: Synthetic streams; GO2

Release 0.2.0 (2026-10-06): the C++ runtime and the first onboard GO2 trial; see [CHANGELOG.md](../CHANGELOG.md).


## Scope of the evidence

- The benchmark numbers come from synthetic policy streams.
- The on-robot numbers come from one GO2: shadow-mode trials standing and during scripted
  walking under the robot's own sport controller, and five short runs with the Phoenix
  walking policy in control (one stand, four 2 s forward walks at 0.3 m/s).
- The stand-up in the in-control runs was a scripted ramp, and the faults for those runs
  were replayed offline on the recordings.
- Faults on the robot were induced in software.
- Every fault in the evidence was induced in software or replayed offline; recovery was exercised in the isolated synthetic graph.
- After four stops with the policy in control, no alarm was raised, and the raw spread
  dipped below the threshold after every stop.
- In offline replay on the walking policy's own runs, neither detector caught drift,
  clipping or spikes at any tested severity, standing or walking, and noisy
  holds were caught by the latent detector in 2 of 39 episodes (see docs/RESULTS.md). Both detectors target exact freezes and held values.
- `phm_recovery` has run on the onboard computer in the isolated synthetic graph above;
  its `/phm/cmd_vel` output was observed there.

## Limitations

- One GO2, standing or on short walks at 0.3 m/s or less. Every fault was induced in software or replayed offline.
- The recovery output was exercised only in an isolated synthetic graph (fault to zero velocity 0.48 to 0.49 s on a desktop).
- The collapse benchmark (AUROC 1.000, best baseline 0.419) uses synthetic policy streams ([benchmark/RESULTS.md](../benchmark/RESULTS.md)).
- The raw robot recordings are private, so readers cannot recompute the robot numbers.
