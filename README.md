# Policy Health Monitor (PHM)

A C++ runtime watchdog for learned robot policies. It reads the policy's own internal embeddings and raises `OK`, `DEGRADED`, `INTERVENE` or `STOP`, each with a reason and a recommended action, when the policy's internal state freezes or collapses. On the Unitree GO2 it runs as an advisory monitor next to the policy: its verdicts are published and recorded, and nothing in it commands the robot.

## Headline result

**10 of 10 induced faults detected on the GO2, with zero false alarms, by a C++ watchdog that reads a learned policy's internals.**

Shadow mode on a standing robot: freeze_obs and stop faults induced in software, 5 trials each, every one raising a STOP verdict, and 0 non-OK of 6,001 health messages with no fault. Policy forward pass p50 0.079 ms on the robot's onboard CPU during the trial. Advisory: verdicts are published and recorded.

## What it does

- Taps a policy's hidden state and tracks the trace of its rolling covariance, so a frozen or collapsed internal state shows up as a variance drop.
- Runs detectors for out-of-distribution embeddings, dead or slow topics, stale sensor inputs and host load.
- Fuses detector verdicts, node health and sensor health with a worst-wins arbiter and hysteresis, so one noisy frame does not raise a stop.
- Provides an optional recovery layer that holds or zeroes velocity; it is off by default and is not connected to the robot.
- Builds as plain C++ (no ROS) or as ROS 2 Humble packages.

## Results

| Measure | Value | Basis |
|---|---|---|
| Induced faults reaching STOP | 10 of 10 | GO2, standing, shadow mode |
| Non-OK health messages, no fault | 0 of 6,001 | GO2, standing, 300 s |
| Median time to STOP, frozen observation | 0.57 s | 5 trials |
| Median time to STOP, stopped policy process | 2.10 s | 5 trials |
| Policy forward pass p50 | 0.079 ms | GO2 onboard CPU |
| Latent-detector violations, policy in control | 0 of 2,445 | 1 stand, 4 short walks, advisory |
| Collapse benchmark AUROC | 1.000 | Synthetic streams |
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
| ROS 2 tests | 267 tests in 10 packages, 0 failures | Desktop, Humble |
| Standalone tests | 20 CTest entries, 0 failures | Desktop, plain CMake |
| Onboard build | 10 of 10 packages build; 160 + 35 tests pass | GO2 onboard computer |
| Shadow-mode faults | 10 of 10 reach STOP; 0 false alarms in 6,001 | GO2, standing |
| Walking, shadow mode | 7,045 of 7,045 health messages OK | GO2, scripted walking |
| Policy in control | 0 false alarms; faults replayed offline | GO2, 1 stand, 4 walks |
| Benchmark, collapse | AUROC 1.000; best baseline 0.419 | Synthetic streams |

## Limitations

- Advisory only: PHM publishes and records verdicts and does not command the robot. The recovery output was exercised only in an isolated synthetic graph.
- The on-robot faults were induced in software or replayed offline, on one GO2, standing or on short scripted walks.
- Both detectors look for inputs or latents that stop changing exactly. In offline replay on the walking policy's runs, drift, clipping and spikes went undetected at every tested severity, and noisy holds were detected in 2 of 39 episodes.
- Of the 10 faults, 5 are an exactly frozen latent, the easiest case for this detector, and 5 are a silenced policy process caught by liveness checks; the threshold was calibrated on the standing state.
- The benchmark numbers come from synthetic policy streams.

## Documentation

- [docs/RESULTS.md](docs/RESULTS.md): the worked example, every on-robot trial with its scope, and the benchmark.
- [docs/VALIDATION.md](docs/VALIDATION.md): evidence per component and the scope of the evidence.
- [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md): packages, installation, running the OOD detector, development checks, roadmap.
- [integrations/go2/README.md](integrations/go2/README.md): reproducing the GO2 trials.
- [benchmark/RESULTS.md](benchmark/RESULTS.md): full benchmark numbers. [CHANGELOG.md](CHANGELOG.md): release history.

MIT license, see [LICENSE](LICENSE).
