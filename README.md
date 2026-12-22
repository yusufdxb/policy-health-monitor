# Policy Health Monitor (PHM)

A C++ runtime watchdog for learned robot policies. It reads the policy's own internal embeddings and raises `OK`, `DEGRADED`, `INTERVENE` or `STOP`, each with a reason and a recommended action, when the policy's internal state freezes or collapses. On the Unitree GO2 it runs as an advisory monitor next to the policy: its verdicts are published and recorded, and nothing in it commands the robot.

**On a standing GO2, 10 of 10 software-induced faults reached a STOP verdict: five frozen policy latents and five policies that stopped publishing. 0 of 6,001 health messages were non-OK without a fault.**

Both faults are easy, and simpler checks can catch them: a repeated-value check for the frozen latent, a message timeout for the silent policy. In these trials the silent policy was in fact caught by PHM's own topic-rate check, not by the latent detector. The policy ran in shadow mode and commanded nothing. Per-trial values: [docs/go2/trials_2026-10-06.csv](docs/go2/README.md).

## What it does

- Taps a policy's hidden state and tracks the trace of its rolling covariance, so a frozen or collapsed internal state shows up as a variance drop.
- Runs detectors for out-of-distribution embeddings, dead or slow topics, stale sensor inputs and host load.
- Fuses detector verdicts, node health and sensor health with a worst-wins arbiter and hysteresis, so one noisy frame does not raise a stop.
- Provides an optional recovery layer that holds or zeroes velocity; it is off by default and is not connected to the robot.
- Offline, scores sensor, action and latent streams for drift, clipping, spikes, noisy holds and command-tracking errors (`phm_core/stream_detectors.hpp`). These detectors are evaluated on recordings and simulation only and are not yet in a ROS node.
- Builds as plain C++ (no ROS) or as ROS 2 Humble packages.

## Results

**On the robot** (one GO2, PHM advisory)

| Measure | Value | Conditions |
|---|---|---|
| Frozen observation, latent constant | 5 of 5 reach STOP, median 0.57 s | Standing, shadow mode, fault induced in software |
| Policy stops publishing | 5 of 5 reach STOP, median 2.10 s | Same session; caught by the topic-rate check |
| Non-OK health messages, no fault | 0 of 6,001 | Same session, 300 s |
| Latent-detector violations, policy in control | 0 of 2,445 | 1 stand, 4 short walks |
| Policy forward pass p50 | 0.079 ms | Onboard CPU, shadow mode |

**Replay: faults injected offline into GO2 recordings**

| Measure | Value | Conditions |
|---|---|---|
| Drift, clipping, spikes, holds, delay: mean detection | 0.41 all new detectors fused, 0.39 simple limits plus existing detectors, 0.06 existing detectors | 11 recordings, one calibration |
| False alarms of the new fusion | 0 of 11 healthy recordings (70 s); 0 to 8 of 11 over 160 calibration splits; 4 of 16 with the days swapped | Why it is a candidate, not a recommendation |

**Synthetic streams, no robot data**

| Measure | Value | Conditions |
|---|---|---|
| Collapse benchmark AUROC | 1.000 | Synthetic policy streams |
| Mean detection, as in the replay table | 0.60, 0.30, 0.06 | Synthetic robot; new fusion 0.5 false alarms per hour over 9.75 h |
| Fault to zero velocity | 0.48 to 0.49 s | Synthetic chain, desktop |

## Quick start

```bash
git clone https://github.com/yusufdxb/policy-health-monitor.git
cd policy-health-monitor
cmake -S standalone -B build/standalone -DCMAKE_BUILD_TYPE=Release
cmake --build build/standalone -j
ctest --test-dir build/standalone --output-on-failure
```

This builds the ROS-independent library, the benchmark and the tests (needs a C++17 compiler, CMake 3.16 or newer, zlib, Eigen 3 and GoogleTest). The ROS 2 Humble build, the launch files and a worked example are in [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md) and [docs/RESULTS.md](docs/RESULTS.md).

## Architecture

![PHM signal flow, from policy internals through the OOD detectors and worst-wins arbiter to the recovery layer](docs/architecture.png)

Ten C++ packages: messages, the ROS-independent core, offline tools (`phm_tools`), detectors, two OOD nodes, the arbiter, the recovery layer, a synthetic stream publisher and the GO2 integration (`integrations/go2/`, which runs a shadow-mode policy and a fault-injection trial runner).

## Validation

| Component | Evidence | Environment |
|---|---|---|
| ROS 2 tests | 300 tests in 10 packages, 0 failures | Desktop, Humble |
| Standalone tests | 26 CTest entries, 0 failures | Desktop, plain CMake |
| Onboard build | 10 of 10 packages build; 160 + 35 tests pass | GO2 onboard computer |
| Shadow-mode faults | 10 of 10 reach STOP; 0 false alarms in 6,001 | GO2, standing |
| Walking, shadow mode | 7,045 of 7,045 health messages OK | GO2, scripted walking |
| Policy in control | 0 false alarms; faults replayed offline | GO2, 1 stand, 4 walks |
| Benchmark, collapse | AUROC 1.000; best baseline 0.419 | Synthetic streams |

## Limitations

- Advisory only: PHM publishes and records verdicts and does not command the robot. The recovery output was exercised only in an isolated synthetic graph.
- The on-robot faults were induced in software or replayed offline, on one GO2, standing or on short scripted walks.
- The two detectors that run on the robot look for inputs or latents that stop changing exactly. In offline replay on the walking policy's runs, drift, clipping and spikes went undetected at every tested severity, and noisy holds were detected in 2 of 39 episodes.
- Of the 10 faults, 5 are an exactly frozen latent, the easiest case for this detector, and 5 are a policy that stopped publishing (the process stayed up) caught by the topic-rate check; the threshold was calibrated on the standing state.
- The new stream detectors are a candidate, not recommended yet. On robot data their gain over simple per-channel limits is +0.07 with one calibration (+0.055 when both run next to the existing detectors), they are worse on 4 of 12 faults, and their false alarms change with the calibration sessions. No natural failure has been recorded; see [benchmark/fault_eval/README.md](benchmark/fault_eval/README.md).
- The collapse and shift benchmark numbers come from synthetic policy streams.

## Documentation

Start with [docs/RESULTS.md](docs/RESULTS.md) (every on-robot trial with its scope) and [docs/VALIDATION.md](docs/VALIDATION.md) (evidence per component). [docs/README.md](docs/README.md) lists the rest: benchmarks, development, and separately the plans and calibration studies. [CHANGELOG.md](CHANGELOG.md): release history.

MIT license, see [LICENSE](LICENSE).
