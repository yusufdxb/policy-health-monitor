# Results

Detail moved from the top-level README: the example, every on-robot trial, and the benchmark.

## What problem this solves

A learned policy has no error code. When it drifts out of distribution it keeps
publishing confident, well-formed commands, and the first visible symptom is the robot
already doing the wrong thing. A watchdog on the policy's *output* only fires after that
point, and a watchdog on the input images misses the case where the scene looks normal
but the policy's internal state has quietly frozen.

PHM taps the hidden state instead. It tracks the trace of the rolling covariance of the
policy embedding, so a frozen or collapsed internal state shows up as a variance drop
even though the embedding never leaves the in-distribution region. Detector verdicts,
node health, and sensor health are then fused by a worst-wins arbiter into one health
signal, with hysteresis so a single noisy frame does not stop the robot.

It is for engineers running a learned controller on a robot who need a health signal for it.

## Concrete example

A healthy policy stream, then the same policy collapsing at frame 200. The threshold is
calibrated on the healthy phase only, at its 1st percentile:

```cpp
#include "phm_core/calibration.hpp"
#include "phm_core/sim.hpp"

auto batch = phm_core::generate_embeddings(/*dim=*/64, /*n_frames=*/200, 1.0, 0.01, /*seed=*/42);
double threshold = phm_core::calibrate_threshold(phm_core::rolling_spread(batch.in_dist, 20), 1.0);

auto stream = phm_core::vstack({&batch.in_dist, &batch.ood});  // collapses at frame 200
std::vector<double> spread = phm_core::rolling_spread(stream, 20);  // NaN until the window fills
// spread[t] < threshold flags frame t as out of distribution
```

The complete program is `src/phm_core/examples/collapse_example.cpp`
(`phm_collapse_example`, also run as a test), and it prints:

```text
calibrated threshold   56.86
mean spread, healthy   61.87
mean spread, collapsed 0.01
first alarm at/after collapse   frame 200
false alarms on healthy frames  2 / 181
```

Two false alarms out of 181 healthy frames is what a 1st-percentile calibration is
supposed to produce; the hysteresis stage in `phm_core` exists to absorb exactly those. The
synthetic stream is the one `numpy.random.default_rng(42)` produces, and the threshold
and spreads are bit-identical to the NumPy implementation this C++ replaced.

## On a real robot

Four on-robot trials on a Unitree GO2, oldest first. Each is described in its own
subsection below.

- **2026-10-06**: Trial: Shadow mode, standing robot; Setup: stand-v3 shadow policy on live `/lowstate`; `freeze_obs` and `stop` faults induced in software, 5 trials each; Result: `STOP` in 5 of 5 trials for both faults; nominal 0 non-OK of 6,001 `/phm/health` messages; Evidence: [2026-10-06 trial](#2026-10-06-shadow-mode-standing-robot), `docs/go2/` figures
- **2026-10-09**: Trial: Live-sensor stale-input check; Setup: stand-v3 shadow policy, external operator in control, one `freeze_sensors` trial; Result: first violating OOD verdict 0.240 s, `STOP` 0.566 s; nominal 1,200 of 1,200 health messages `OK`; Evidence: [2026-10-09 trial](#2026-10-09-live-sensor-stale-input-check)
- **2026-10-17**: Trial: Scripted walking and partial sensor faults; Setup: stand-v3 shadow policy on a robot walking under its own sport controller, 352 s of scripted motion; Result: 7,045 of 7,045 health messages `OK`; `freeze_sensors` `STOP` 5/5 while walking; `gyro_stuck`/`joint_stuck` caught by the stale-input check 5/5, latent detector late (first violation 6.3 to 21.5 s) or 0/5; Evidence: [2026-10-17 walking trial](#2026-10-17-scripted-walking-and-partial-sensor-faults)
- **2026-10-17**: Trial: Phoenix model_2750 in control; Setup: Phoenix walking policy in control, PHM advisory on its latent, 1 drill and 4 walks; Result: 0 of 2,445 latent-detector verdicts and 0 of 2,451 stale-check verdicts violating (no false alarms); fault replay offline on the recordings detects exact freezes, with drift, clipping, noise and spikes outside the detectors' scope; Evidence: [2026-10-17 in-control trial](#2026-10-17-phoenix-model_2750-in-control-stand-and-short-walks)

### 2026-10-06: shadow mode, standing robot

PHM has run on the onboard computer of a Unitree GO2 (aarch64, ROS 2 Humble), with all
10 packages of the 0.2.0 C++ tree built there with `colcon`. The watched policy was the
[go2-phoenix](https://github.com/yusufdxb/go2-phoenix) stand-v3 locomotion policy in
shadow mode: it read the robot's live `/lowstate` at 50 Hz, computed actions that were
never sent, and published its 384-D hidden-layer latent for PHM to score. The robot stood
still under its own controller (Unitree sport mode). Two
faults were then induced in software, 5 trials each: `freeze_obs` feeds the
policy a stale observation snapshot, and `stop` makes the policy process go silent.

![Rolling spread of the live policy latent around each freeze_obs fault, with the calibrated threshold and the /phm/health state of each trial](go2/go2_freeze_fault.svg)

- **Nominal, no fault, 300 s**: 0 non-OK of 6,001 `/phm/health` messages; 0 violating of 15,000 OOD verdicts
- **`freeze_obs` fault**: `STOP` in 5 of 5 trials; first violating OOD verdict at median 0.38 s; `STOP` at median 0.57 s, max 0.60 s
- **`stop` fault**: `STOP` in 5 of 5 trials; first non-OK health at median 1.50 s; `STOP` at median 2.10 s, max 2.20 s
- **CPU in the nominal phase, % of one core**: detectors 6.0%, C++ OOD node 1.4%, arbiter 1.3%, shadow policy 4.6%
- **Rolling-spread step, C++ `bench_latency`, D=384, W=30, 5000 frames, 3 runs per backend**: plain backend p50 14.7 to 14.8 us, p99 15.8 us; Eigen backend p50 17.8 to 18.0 us, p99 18.7 to 21.8 us. The pre-migration C++ core measured plain p50 25.4 us and Eigen p50 48.2 us on the same computer
- **Shadow policy, ONNX Runtime C++ API on CPU, 1 thread, 10 s stats windows over the trial (63 windows)**: forward pass p50 0.079 ms (median over windows; window p50 0.06 to 0.19 ms), window p99 at most 0.43 ms; whole tick (observation, forward pass, publish) p50 0.15 ms. The 0.1.x Python node measured a forward pass p50 of 0.135 ms

Latencies run from the moment the fault is injected (the shadow policy's log timestamp)
to the moment a separate subscriber receives the PHM message, both on the robot's clock,
so they include delivery and detector compute. The threshold (0.00566) is the 1st
percentile of the 30-frame rolling spread over 3,001 live latent frames recorded
at the start of the trial. As a 1st-percentile threshold implies, the spread dipped below
it on 119 of 14,971 nominal frames (0.8%); none produced a violating verdict, because each
dip was either shorter than the OOD node's 3-frame hysteresis or too shallow to clear its
severity floor. In the `stop` fault the first non-OK message is the arbiter marking the
silent OOD source stale, so its time follows the arbiter's 1.5 s staleness limit (the
earlier 0.1.x trial used 1.0 s and saw 0.99 s). The C++ benchmark times the detector core only
(`OodCore::update`), not DDS or executor time.

![/phm/health state of each trial around the stop fault](go2/go2_stop_fault.svg)

![Histogram of the rolling spread over the nominal phase, with the calibrated threshold](go2/go2_nominal.svg)

**Scope of the 2026-10-06 trial.** The robot stood still under its own controller. The
policy ran in shadow mode and published no commands (`phm_recovery` was left out of the
launch). The threshold was calibrated, and the false-alarm rate measured, on that
standing-still state. Both faults were induced in software, so the results describe
detection of induced faults. `freeze_obs` holds the whole observation constant, including
the policy's own last-action term, so the latent becomes exactly constant, which is the
easiest case for this detector. `stop` removes the embedding stream, so it exercises
liveness checks rather than the latent statistics.

**Moving to still.** A rolling-spread collapse detector calibrated on a still robot could
read "the robot is still" as "the policy collapsed" when the robot goes from moving to
still. This was tested on 2026-10-17: no alarm after 16 stops in shadow mode or 4 stops
with the policy in control, with a thin margin after the stops (see below). The opposite
change was recorded once, in an earlier 0.1.x trial calibrated with the robot lying down:
when the operator stood the robot up with the remote, the rolling spread peaked at about
80,000 times its lying-down median, then settled about 1.6 times higher while standing.
PHM stayed `OK` throughout (4,369 of 4,369 `/phm/health` messages; 0 of 10,922 OOD
verdicts violating). The detector tests for low spread only, so a burst of variance never
raises it.

**Bugs that only the robot found.** Running on the GO2 exposed three bugs the test suite
had missed, all fixed in commit `0c01a83`:

1. The arbiter crashed on the first live verdict. It set an attribute on the received
   message, and generated rclpy message classes use `__slots__`, so `/phm/health` had
   never been published on a real graph. The unit tests passed plain objects and could not
   see it. The arbiter is C++ now, and `phm_arbiter/test/test_arbiter_node.cpp` sends real
   `DetectorVerdict` messages over a live rclcpp graph and checks `/phm/health`.
2. The detectors node built its CPU, memory, and GPU-temperature checks but never fed
   them a reading.
3. The liveness and rate checks deserialized every message on the topics they watch,
   though they only need arrival times. Raw subscriptions cut the (then Python) detectors
   node from about 81% to 52% of one core with the 500 Hz `/lowstate` in the watched set.
   The C++ node keeps raw generic subscriptions.

How to reproduce the trial, and exactly what publishes what, is in
[integrations/go2/README.md](../integrations/go2/README.md).

### 2026-10-09: live-sensor stale-input check

A later short trial used the same stand-v3 shadow policy on live robot sensors while
an external operator retained control. Calibration collected 3,001 embeddings at
50.02 Hz, with a 30-frame window and a 1st-percentile threshold of 0.003588. During
60 seconds of nominal monitoring, all 1,200 health messages were `OK`, and none of
3,000 OOD verdicts violated the threshold.

One `freeze_sensors` trial froze the sensor observation terms while keeping the
shadow policy's previous-action term live. The first violating OOD verdict arrived
0.240 s after injection; health reached `DEGRADED` at 0.266 s, `INTERVENE` at 0.416 s,
and `STOP` at 0.566 s. These are single-trial observations.
 Nominal CPU use, as percentages of one core, was 4.91% for the detectors,
0.96% for the arbiter, 1.11% for OOD, and 3.59% for the shadow policy.

`STOP` was a software health verdict: the trial ran with no recovery node or motion-command
publisher, and cleanup left no PHM processes or `/phm/cmd_vel` publisher.
The trial measured health verdicts with an external operator in control of a standing robot. The
calibrated threshold describes this particular shadow-policy sensor stream.

### 2026-10-17: scripted walking and partial sensor faults

All motion in this trial was scripted through the robot's own sport controller
(Unitree sport API `Move` at 20 Hz, `StopMove` between segments, speeds capped, auto
stop on stale state, tilt or low body height), with an operator holding the remote as
the stop. PHM ran passive: the stand-v3 shadow policy on live `/lowstate`, no recovery
node, no motion publisher. The shadow policy is not the controller that walked the
robot, so these numbers describe PHM watching a stand policy's latent on a walking
robot's sensors, not the walking controller's internal state.

- **`freeze_sensors`, standing, 5 trials**: `STOP` 5/5; first violating verdict median 0.38 s, `STOP` median 0.56 s (max 0.58 s)
- **Scripted motion, 352 s (forward and back 0.3 m/s, turns 0.5 rad/s, stops and restarts)**: 7,045 of 7,045 health messages `OK`; 0 non-OK within 3 s of any of 16 stops or 16 starts. Measured: forward 0.22 m/s, back 0.16 m/s, turns 0.29 rad/s
- **`freeze_sensors` 6 s into a forward walk (measured 0.19 to 0.21 m/s), 5 trials**: `STOP` 5/5; first violating verdict median 0.76 s, `STOP` median 0.78 s (max 0.82 s); 0 non-OK while walking before the fault
- **`gyro_stuck` while walking, 5 trials**: stale-input check 5/5 at 0.12 s, `STOP` median 0.20 s. Latent detector: first violation 6.3 to 21.5 s after the fault, every time at least 1.5 s after the robot stopped
- **`joint_stuck` (one calf encoder) while walking, 5 trials**: stale-input check 5/5 at 0.26 s, `STOP` median 0.42 s. Latent detector: 0/5
- **Outside fault episodes (that trial)**: 264.6 s, 0 non-OK health, 0 of 16,443 stale-check verdicts violating

Walking takes the shadow latent's rolling spread from about 0.008 at rest to 20 to 300;
it returns to the rest level within 1 to 5 s of a stop. Freeze faults during walking are
detected about 0.4 s later than standing because the 30-frame window must first flush
the moving frames.

The partial faults exposed a blind spot: a single stuck channel barely changes the
latent spread while the robot moves, so the latent detector sees it only after the
robot stops, or never. Replay on recordings of the Phoenix walking policy (model_2750)
gave the same result (`gyro_stuck` 0/9 and `joint_stuck` 0/9 detected during motion).
The added stale-input check (`StaleSignalAdapter`, embedder parameter `stale_check`)
flags a gyro group or a joint's q and dq that repeat exactly for more than 5 or 12
ticks. The limits were set from the longest healthy repeat in two standing trials
(1 and 6 ticks) before any held-out data was scored; on 0.51 h of held-out healthy
recordings (walking included) it raised no alarm, with a longest healthy run of 7 ticks.
It detects values held exactly; a sensor that drifts, saturates or adds noise while stuck is outside its scope.

The dead-topic adapters fired 2 s after startup in every earlier trial, before DDS
discovery completed (2 to 3 s). `dead_startup_grace_sec` (5 s for the GO2) removed
these alerts in both later trials.

### 2026-10-17: Phoenix model_2750 in control, stand and short walks

The robot was driven by the Phoenix walking policy (model_2750, ONNX Runtime on the
onboard computer, one `/lowcmd` writer, the sport controller released) through the
Phoenix FREE_FLOOR harness. An operator held the remote as a deadman. Each run had the
same sequence:

- from lying down, a scripted 2 s joint-space ramp to the default stance (Kp 60, Kd 5);
- the policy in control: 5 s of standing (drill), or about 4 s standing, a 0.3 m/s
  forward command for 2 s, then a stop and about 4 s standing (walk);
- a scripted sit.

**Stand-up.** The stand-up is a scripted posture ramp. The policy was trained from resets near the default
stance, so the stand-up is a scripted posture ramp (estimated body height 0.05 to 0.27 m,
peak tilt 6.5 to 9.3 degrees).

PHM watched the executing policy's own latent. The policy node published its 384-D
hidden layers to `/policy/embedding`, with live parity checks against a separate ONNX
session. It used the fixed threshold from the 2026-10-06 stands, the stale-input check
on `/lowstate` (`phm_go2_stale_monitor`) and the dead-topic and rate detectors.
PHM ran advisory, with `phm_recovery` off, and its outputs were recorded. The script is `phoenix_live_session.sh`. The lists below cover the five runs that have both the
policy log and the PHM bag: one drill and four walks. Later drills that only gated a walk are not included.

- **Policy runs**: 1 drill (250 ticks at 50 Hz) and 4 walks (549 to 551 ticks); no fall, no abort during policy control, 0 action-limit or slew clips
- **Distance (tape, 3 walks)**: 34.0, 27.4 and 36.8 cm forward against 0.60 m commanded (46 to 61 percent); sideways -0.6, +4.4 and under 1.3 cm. The first measured walk was taken at the head, the other two at the rear feet. Heading was not measured. The earliest walk had no tape
- **Latent stream**: 2,444 of 2,450 published latents recorded (the 6 missing are the first 3 of two runs, before the recorder subscribed); every live parity check passed; offline replay from the logged observations matched the recorded latent within 1.2e-6 and the logged action within 4.8e-7
- **False alarms**: 0 of 2,445 latent-detector verdicts and 0 of 2,451 stale-check verdicts violating while the policy was in control; arbitrated health `OK` throughout (standing, walking, after the stop)
- **Latent spread, rolling, W=30**: standing before the walk min 0.0086 to 0.0097; walking min 0.0089 to 0.0163; after the stop min 0.0071 to 0.0083, with 5 to 66 frames below the threshold (0.00857) in each walk. None became a violation: the core reports one only when the score also reaches the `DEGRADED` band (spread under about 0.0064)
- **Timing**: Policy session p50 0.23 to 0.25 ms, p99 1.7 to 3.4 ms, max 16 ms; latent publish p50 0.41 to 0.44 ms. Interval between logged ticks p99 22 to 26 ms, 3 to 7 over 25 ms per walk, max 47 ms. These are late ticks, not lost periods: the timer woke with p99 20.4 to 21.4 ms and a mean rate of 49.9 to 50.1 Hz, and no command sequence number was skipped. The delay is work inside a tick (median 2 ms, occasionally 8 to 33 ms)
- **PHM CPU, onboard**: 14 to 16 percent of one core in total: recorder 3.9 to 4.7, detectors 4.1 to 4.8, stale check 3.3 to 3.9, arbiter 1.1 to 1.4, OOD node 0.7 to 0.9

**Offline fault replay.** The faults were synthetic and applied to the recorded
observations at the middle of each phase, never on the robot. The deployed detectors
and limits were used, with no recalibration. Freeze faults ran the policy open loop on
its own action. All five runs give 5 stand phases; the four walks give 4 walk and
4 after-stop phases. The list shows first-violation latency in seconds.

- **`freeze_obs`**: Standing: latent 0.34 to 0.48, stale 0.12; Walking: latent 0.62, stale 0.12; After the stop: latent 0.30 to 0.48, stale 0.12
- **`freeze_sensors`**: Standing: latent 0.36 to 0.48, stale 0.12; Walking: latent 0.68 to 1.94, stale 0.12; After the stop: latent 0.28 to 0.52, stale 0.12
- **`gyro_stuck`**: Standing: latent 0.54 to 5.96, stale 0.12; Walking: latent 2.40 to 3.48, stale 0.12; After the stop: latent 0.44 to 0.58, stale 0.12
- **`joint_stuck` (FL calf)**: Standing: latent never, stale 0.26; Walking: latent never, stale 0.26; After the stop: latent never, stale 0.26

The healthy replay of the same runs gave 0 violations in every phase, so these latencies
are not inherited alarms.

**Faults that are not exact freezes** were replayed the same way: the raw readings were
changed and the observation rebuilt with the robot's own builder. The detectors were not
recalibrated, and the severities were fixed before any result. Each fault ran from the middle
of every phase in all five runs, 13 episodes per severity and 312 in total. "Action change"
is the largest change in the policy's output, in action units (scale 0.25 rad), within 1 s
of the onset.

- **Gyro bias drift, 0.1 to 2 rad/s per s**: Latent detector: 0 of 39; Stale-input check: 0 of 39; Action change: 0.04 to 1.26
- **FL calf encoder drift, 0.05 to 1 rad/s**: Latent detector: 0 of 39; Stale-input check: 0 of 39; Action change: 0.04 to 1.41
- **Gyro clipped at 0.05 to 0.5 rad/s, or FL calf dq clipped at 0.5 to 5 rad/s**: Latent detector: 0 of 78; Stale-input check: 0 of 78; Action change: 0 to 0.16
- **Gyro held with noise, sigma 0.005 to 0.1 rad/s**: Latent detector: 2 of 39 (7.3 and 8.6 s); Stale-input check: 0 of 39; Action change: 0.01 to 0.34
- **FL calf held with noise, sigma 0.0005 to 0.01 rad**: Latent detector: 0 of 39; Stale-input check: 0 of 39; Action change: 0.003 to 0.28
- **All sensors held for 3 / 8 / 15 of every 25 ticks**: Latent detector: 0 / 4 / 11 of 13; Stale-input check: 0 / 13 / 13 of 13 (0.12 s); Action change: 0.006 to 0.73
- **One-tick gyro spike of 1 to 20 rad/s every 25 ticks**: Latent detector: 0 of 39; Stale-input check: 0 of 39; Action change: 0.35 to 6.9

Both detectors look for one thing: an input or a latent that stops changing. They detect
exact freezes and held values. A sensor that drifts, saturates, spikes or stays noisy keeps
the latent moving, so neither detector sees it, even when the policy's output moved by up
to 6.9 action units (1.7 rad of joint target) in those episodes.

**Expanded temporal, distributional, dynamics-consistency and conformal-fusion replay.**
To address the non-exact blind spot, `phm_core` adds modular C++ detectors (`FirstDiffJump`,
`CusumDrift`, `EwmaDrift`, `WindowedRepeat`, `ClippingSaturation`, `RoughnessVariance`,
`ShrinkageMahalanobis`, `TwoSidedSpread`, `DynamicsConsistency` covering kinematic
`dq - Delta q / dt` and ridge-regularized 1-step linear state-action residuals, and
`ConformalFusionDetector`). Evaluated offline with `phm_go2_fault_eval` on the recorded
Phoenix hardware runs under a strict chronological zero-leakage split (fit on early drills
and 1 walk; threshold/conformal calibration on 1 disjoint drill + 1 disjoint walk; held-out
evaluation on the final 2 drills + 2 walks, 1,194 post-warmup ticks = 23.88 s, target
per-frame FPR 0.002, pre-specified cross-session margin 2.0):

- **Compute cost (all 9 fused detectors + conformal fusion):** p50 5.00 us, p99 5.13 us per
  50 Hz tick on desktop C++.
- **Clean held-out false alarms:** `StaleSignal`, `WindowedRepeat`, `ClippingSaturation`,
  and `KinematicConsistency` each raised 0 false alarms (0.0 FA/h). `ConformalFusion` at
  margin 2.0 raised 1 clean alarm episode (27 ticks of 1,194, 150.8 FA/h due to the short
  23.88 s denominator and 1-walk calibration set); at a stricter 2.85 threshold it raised
  0 false alarms (0.0 FA/h) while still detecting 87 of 160 active non-exact episodes (54.4%).
- **Non-exact active-corruption episodes (160 of 192 total; 32 clipping episodes during
  standing had zero signal difference from clean):** `ConformalFusion` (margin 2.0) detected
  **108 of 160 active episodes (67.5%)** vs **16 of 160 (10.0%)** for deployed `StaleSignal`:
  - `gyro_spike`: AUROC 1.000, 24/24 detected (median latency 0.000 s) vs `StaleSignal` 0/24
  - `intermittent_freeze` (3, 8, 15 / 25 ticks): AUROC 0.978, 19/24 detected (`WindowedRepeat`
    alone AUROC 0.996, 24/24 at 0.0 FA/h) vs `StaleSignal` 16/24 (missed all 3/25 episodes)
  - `gyro_drift`: AUROC 0.927, 20/24 detected (median 0.53 s) vs `StaleSignal` 0/24
  - `joint_drift`: AUROC 0.842, 14/24 detected (`ArDynamicsResidual` AUROC 0.893, 18/24) vs
    `StaleSignal` 0/24
  - `gyro_stuck_noisy`: AUROC 0.794, 13/24 detected (`RoughnessVariance` AUROC 0.858, 16/24)
    vs `StaleSignal` 0/24
  - `joint_stuck_noisy`: AUROC 0.707, 6/24 detected (`RoughnessVariance` AUROC 0.755, 16/24;
    `KinematicConsistency` AUROC 0.738) vs `StaleSignal` 0/24
  - `gyro_clip` (8 active of 24): AUROC 0.618, 6/8 active detected (`ClippingSaturation` AUROC
    0.669, 6/8 at 0.0 FA/h) vs `StaleSignal` 0/8
  - `joint_dq_clip` (8 active of 24): AUROC 0.594, 6/8 active detected (`ClippingSaturation`
    AUROC 0.607, 4/8 at 0.0 FA/h) vs `StaleSignal` 0/8
- **Exact freezes (`freeze_sensors`, `gyro_stuck`, `joint_stuck`):** `ConformalFusion`
  preserved 24/24 detection (AUROC 0.986 to 0.994, median latency 0.12 to 0.34 s).

All fault episodes above remain **injected offline on recorded hardware telemetry**. Natural
physical walking failures (friction mismatch, payload, push, slope) have not yet been
collected and are pre-registered in
[JANUARY_HARDWARE_VALIDATION_PROTOCOL.md](JANUARY_HARDWARE_VALIDATION_PROTOCOL.md).

**Scope of the in-control runs.**

- The policy was in control for one stand and four 2 s forward walks at 0.3 m/s.
- The stand-up was the scripted ramp.
- Displacement was measured by tape (the onboard odometry was not available with the sport
  controller released).
- Faults for these runs were replayed offline on the recordings.
- After the stop, the raw spread went below the threshold in every walk, so the margin to
  the severity floor is small.


## Benchmark

The PHM OOD detector is benchmarked against Mahalanobis, Relative Mahalanobis, KNN, and
RND (closed-form and a gradient-trained MLP) on two synthetic failure families. Metrics are
threshold-free (AUROC, AUPR, FPR@95TPR) with stratified-bootstrap 95% CIs. Full numbers
and methodology in [benchmark/RESULTS.md](../benchmark/RESULTS.md). The benchmark is C++
(`benchmark/`, binary `phm_benchmark`); its seeded streams and bootstrap resamples are the
ones the original NumPy harness drew, and every AUROC, AUPR, FPR@95 and CI bound matches
the NumPy / PyTorch harness it replaced at the printed precision
(`scripts/check_benchmark_reproduces.sh` re-checks this in CI).

Headline: on the **collapse** failure (a frozen, low-variance embedding) the PHM
rolling-spread detector is perfect (AUROC 1.000, FPR@95 0.000) while every location-based
baseline is at or below chance (AUROC 0.03 to 0.42). A collapse is a second-order anomaly
(within-window variance drops while the embedding's location does not move), so first-order
location detectors are structurally blind to it. On the **shift** failure both the location
baselines and PHM are perfect. The two scenarios make the contrast explicit; PHM covers the
failure mode the standard baselines miss on these streams. Both scenarios use synthetic
streams, so these numbers describe the detector's structural coverage on synthetic data.

### Multi-fault benchmark (`phm_fault_benchmark`)

To benchmark the expanded detector suite reproducibly in CI without relying on private lab
recordings, `benchmark/phm_fault_benchmark` generates coupled 50 Hz synthetic streams (27-D
sensor state obeying kinematic `q`/`dq` integration + 12-D action + 64-D policy latent)
with a strict 3-way zero-leakage split (`cal_fit` 3,000 ticks, `cal_thresh` 5,000 ticks,
`eval_clean` 10,000 ticks = 200 s, plus 124 held-out fault episodes across 11 fault classes).
Full per-fault tables with bootstrap 95% CIs, TPR at fixed FPR, latency (ticks and seconds),
FA/h, and per-tick compute overhead are in
[benchmark/RESULTS_MULTIFAULT.md](../benchmark/RESULTS_MULTIFAULT.md) and reproduced by
`scripts/check_benchmark_reproduces.sh`.

Headline on synthetic coupled streams: `ConformalFusion` detects **118 of 124 episodes
(95.2%)** across exact freeze, intermittent freeze, drift, clipping, noisy holds, spikes,
latent collapse and latent shift (1 clean alarm in 200 s = 18.1 FA/h; 8.04 us p50 / 34.46 us
p99 per tick), compared to **18 of 124 (14.5%)** for `OodCore` alone and **16 of 124
(12.9%)** for exact `StaleSignal` alone.
