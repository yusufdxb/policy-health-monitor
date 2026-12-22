# Policy Health Monitor (PHM)

A C++ runtime watchdog for learned robot policies. It reads a policy's internal embedding and the robot's health signals and publishes one status, `OK`, `DEGRADED`, `INTERVENE` or `STOP`, with a reason. It is advisory: on the Unitree GO2 its verdicts are published and recorded, and nothing in it commands the robot.

**On a standing GO2, 10 of 10 software-induced faults reached a STOP verdict: five frozen policy latents and five policies that stopped publishing. Without a fault, 0 of 6,001 health messages were non-OK over 300 s, which only bounds false alarms below about 44 per hour.**

Both faults are easy, and simpler checks can catch them: a repeated-value check for the frozen latent, a message timeout for the silent policy. In these trials the silent policy was in fact caught by PHM's own topic-rate check, not by the latent detector. The policy ran in shadow mode, so its actions were never sent. Not shown: detection of a natural failure, or any effect on the robot's behavior.

## Results on the robot

One GO2, PHM advisory. Per-trial values: [docs/go2](docs/go2/README.md). Every trial with its scope: [docs/RESULTS.md](docs/RESULTS.md).

| Measure | Value | Conditions |
|---|---|---|
| Frozen observation, latent constant | 5 of 5 reach STOP, median 0.57 s | Standing, shadow mode, software fault |
| Policy stops publishing | 5 of 5 reach STOP, median 2.10 s | Same session, topic-rate check |
| Non-OK health messages, no fault | 0 of 6,001 | Same session, 300 s: below 44 false alarms per hour |
| Non-OK health messages, walking | 0 of 7,045 | Scripted walking, shadow mode, 352 s: below 38 per hour |
| Latent-detector violations, policy in control | 0 of 2,445 | 1 stand, 4 walks of 2 s, 49 s in all: below 272 per hour |
| Policy forward pass, p50 | 0.079 ms | Onboard CPU, shadow mode |

The bounds are 95% upper limits ([calculation](docs/RESULTS.md#what-zero-false-alarms-means)). The recordings are too short to show a low false-alarm rate.

## What the monitor cannot see

The two detectors that run on the robot look for one thing: a latent or an input that stops changing. Faults replayed offline into recordings of the walking policy show the limit:

| Fault, replayed offline | Latent detector | Stale-input check |
|---|---|---|
| Whole observation frozen | detected in 0.3 to 0.6 s | detected in 0.12 s |
| Gyro stuck at one value | detected late, 0.4 to 6 s | detected in 0.12 s |
| One joint encoder stuck | never | detected in 0.26 s |
| Drift, clipping, spikes | 0 of 195 episodes | 0 of 195 |
| Value held with noise | 2 of 78 episodes | 0 of 78 |

## Stronger detectors: a candidate, not a recommendation

New per-channel detectors target drift, clipping, spikes, noisy holds and delay. They exist as a library and offline tools, not in a ROS node.

| Mean detection, injected faults | GO2 recordings (replay) | Synthetic robot |
|---|---|---|
| Existing detectors | 0.06 | 0.06 |
| Existing detectors plus three simple limits | 0.39 | 0.30 |
| New detectors, fused | 0.41 | 0.60 |

On robot data the gain over simple limits is small, and the false alarms depend on which sessions set the thresholds: 0 of 11 healthy recordings (70 s) with the chosen calibration, 0 to 8 of 11 over all 160 valid splits. With the calibration and test days swapped they alarm on 4 of 16 healthy recordings, against 10 of 16 for the simple limits. Details: [benchmark/fault_eval](benchmark/fault_eval/README.md).

## Calibration

The new detectors take their threshold from the largest score in a set of healthy recordings, and only one or two of those were walks. That is few enough to explain the varying false alarms without any other cause, although other causes are not excluded ([study](benchmark/exploratory/calibration_transfer/README.md)). A hardware test with criteria fixed in advance is [planned for January](docs/JANUARY_VALIDATION.md); no data has been collected.

## Quick start

```bash
git clone https://github.com/yusufdxb/policy-health-monitor.git
cd policy-health-monitor
cmake -S standalone -B build/standalone -DCMAKE_BUILD_TYPE=Release
cmake --build build/standalone -j
ctest --test-dir build/standalone --output-on-failure
```

This builds the library, benchmarks and tests without ROS or a robot (C++17, CMake 3.16 or newer, zlib, Eigen 3, GoogleTest). The ROS 2 Humble build is in [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md).

## How it works

```mermaid
flowchart TD
    P["Policy latent"] --> L["Latent detector: rolling spread too low"]
    S["Robot sensor topics"] --> C["Stale-input, topic-rate and dead-topic checks"]
    H["Host CPU, memory, GPU temperature"] --> C
    L --> A["Arbiter: worst verdict wins"]
    C --> A
    A --> O["/phm/health: status, reason, recommended action"]
    O -.-> R["Recovery layer: off by default, not connected to the robot"]
```

Hysteresis keeps one noisy frame from raising a stop. The watched policy comes from [go2-phoenix](https://github.com/yusufdxb/go2-phoenix); [integrations/go2](integrations/go2/README.md) runs PHM beside it.

## Limitations

- One GO2, standing or on short walks at 0.3 m/s or less. Every fault was induced in software or replayed offline.
- The recovery output was exercised only in an isolated synthetic graph (fault to zero velocity 0.48 to 0.49 s on a desktop).
- The collapse benchmark (AUROC 1.000, best baseline 0.419) uses synthetic policy streams ([benchmark/RESULTS.md](benchmark/RESULTS.md)).
- The raw robot recordings are private, so readers cannot recompute the robot numbers.

## Documentation

[docs/README.md](docs/README.md) lists results first, then development, then plans and calibration studies. [docs/VALIDATION.md](docs/VALIDATION.md): evidence and tests per component. [CHANGELOG.md](CHANGELOG.md): release history.

MIT license, see [LICENSE](LICENSE).
