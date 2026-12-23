# Policy Health Monitor

A C++ monitor that runs beside a learned robot policy and reports when the policy has frozen or gone silent.

<a href="docs/go2/README.md"><picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/freeze-dark.svg"><img src="docs/figures/freeze-light.svg" alt="Five trials on the robot. When the policy's input freezes at time zero, the spread of its hidden layer falls below the alarm limit, and STOP is reported after 0.57 s in the median."></picture></a>
<sub>Recorded on a Unitree GO2: the policy's input is frozen at 0 s, five times.</sub>

| On a standing GO2 | STOP reported | Median time |
|---|---|---|
| Policy input frozen | **5 of 5** | 0.57 s |
| Policy stops publishing | **5 of 5** | 2.10 s |
| No fault, 300 s | 0 of 6,001 messages | |

One robot, faults switched on in software, the watched policy in shadow mode (its actions were not sent). Zero alarms in 300 s means fewer than 44 per hour at 95% confidence.

## What I built

- **The latent check.** A policy gives no error code, so the monitor reads its 384-value hidden layer and tracks how much it varies over 30 frames. A frozen policy stops varying. On the robot's computer this takes 15 us per frame.
- **Signal checks** for repeated sensor values, topic rates, dead topics and host load.
- **An arbiter** that takes the worst verdict, waits out single noisy frames and publishes one status with a reason: OK, DEGRADED, INTERVENE or STOP.
- **Trials beyond standing:** 352 s of scripted walking and 49 s with [Phoenix](https://github.com/yusufdxb/go2-phoenix) in control of the robot, without a false alarm.
- **Ten ROS 2 packages.** The core library also builds without ROS.

## How it works

<picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/flow-dark.svg"><img src="docs/figures/flow-light.svg" alt="The policy's hidden layer goes to the latent check, sensor topics to the signal checks. An arbiter takes the worst verdict and publishes one status."></picture>

The monitor advises: on the GO2 it published its verdicts and sent no command. A fallback layer is included and off by default.

## Run it

```bash
git clone https://github.com/yusufdxb/policy-health-monitor.git
cd policy-health-monitor
cmake -S standalone -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

Builds the library, benchmarks and tests without ROS or a robot. Needs C++17, CMake 3.16, zlib, Eigen 3 and GoogleTest ([ROS 2 Humble build](docs/DEVELOPMENT.md)).

## Evidence

[Every trial on the robot](docs/RESULTS.md) · [Comparison with simpler checks](docs/RESULTS.md#summary-of-the-robot-results-and-what-simpler-checks-catch) · [Validation and limitations](docs/VALIDATION.md) · [Detector benchmark](benchmark/RESULTS.md) · [All documents](docs/README.md)

MIT license.
