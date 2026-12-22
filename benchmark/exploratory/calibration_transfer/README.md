# Exploratory: why the calibration of `fusion_all` does not transfer

**Exploratory. The frozen candidate, its thresholds, the published results and the January criteria are
unchanged, and nothing here is promoted.** Rules first: [PROTOCOL.md](PROTOCOL.md) (commit ba7d08a), code
before scoring (abab319). Data: the 16 development recordings (8 sessions, 2 days, recorded on a GO2,
faults injected in software) and synthetic sessions. The 2026-10-20 test recordings are refused by the tool,
by name and by content; their published aggregates were known when this was planned, so ideas that follow
from them are not blind.

## Diagnosis

**The spread of false alarms over calibration splits is what this design gives without any shift.** The
published sensitivity was 0 to 8 of 11 healthy recordings, median 1, 90th percentile 5. Synthetic worlds
with the same number of walking and standing sessions, all drawn from one distribution, give median 1, 90th
percentile 5 and up to 10; in 24 of 40 worlds some split alarms on 8 or more
(`results/synthetic/synthetic_split_counts.csv`). The match of the quantiles is partly luck, because the
synthetic robot is ours. The reason behind it does not depend on the simulator:

- The limit is the largest score of the threshold recordings, and walking sets the largest scores. Only
  one or two walks were ever in the threshold set. A new walk exceeds the largest of n exchangeable ones
  with probability 1/(n+1): 1/2 or 1/3, not the nominal 1/6.
- Held-out development walks alarm in 0.35 of the cases where that bound is 0.50; stands in 0.11
  (`rank_bound.csv`, `interventions.csv`). Grouped by kind and by
  the number of threshold recordings of that kind, **no group alarms more often than too few recordings
  explain.**

What the alarms look like (`results/diagnosis`, every held-out session, every valid split; 91 s judged, so
rates per hour are only for comparison):

| Condition | Alarm events per hour |
|---|---|
| Standing recordings | 98 |
| Walks: standing before | 0 |
| Walks: ramp up / steady 0.3 m/s / ramp down | 522 / 598 / 31 |
| Walks: first second after the stop / standing after | 150 / 157 |
| 10-06 / 10-17 | 128 / 138 |

- **Mode**: walking raises four to six times the standing rate. The ramp up is no worse than steady walking.
- **Components**: saturation 31 percent of the events, z-score 20, CUSUM 16, repeat fraction 16, Mahalanobis
  9, kinematic residual 6. No single culprit: leaving any one out changes the recording alarm rate (0.169)
  by 0.010 at most. The channels differ from alarm to alarm; the hip 0 angle is the most frequent (20
  percent, through z-score and CUSUM), and the gyro sets 2 percent.
- **Location shift: present, not the cause.** Standing hip angles differ between sessions by 8 to 17 times
  their spread within a recording, gyro means by at most 0.2 times. But the fitting data already hold
  several sessions. Moving a held-out session exactly onto the calibration means, which needs its own data,
  lowers the alarm rate from 0.169 to 0.157.
- **Scale shift: no.** Matching the bulk of the score raises it to 0.212.
- **What remains is the tail**: single peaks against a limit set by one or two peaks.
- **Session**: two recordings carry most alarms, the walk of S6 (0.88) and the last 10 s stand of S0 (0.49).
  With one walk per session that is not evidence of a bad session.
- **Length and battery**: rank correlation of the standing score with length 0.32 (n = 12), with session
  order, which is falling battery, 0.14 (n = 7). Neither can be told from zero.

**What this data cannot separate**

- day, session, software configuration and "stand only": the other day is one session without a walk;
- battery, time of day and session order;
- length and day: all 10 s stands are from 10-06;
- turns, other speeds and other policies: none recorded. Motor temperature is not in the converted data;
- whether there is a day shift at all. No sign of one is not absence: with one walk setting the limit, a
  held-out walk alarms half of the time either way. January is the first data that can show it.

## Methods

Held-out development sessions, injected faults. "Matched" scales every limit until 10 percent of the held-out
healthy recordings alarm (`results/methods`). Synthetic: 40 worlds with fresh test sessions
(`results/synthetic`).

| Method | Alarm rate, own limit | Detection, own limit | Matched detection minus frozen | Sessions better | Synthetic: matched minus frozen | Worlds better |
|---|---|---|---|---|---|---|
| frozen | 0.136 | 0.519 | | | | |
| robust scaling | 0.097 | 0.580 | +0.064 | 8 of 8 | +0.024 | 32 of 40 |
| re-zeroing | 0.140 | 0.519 | -0.006 | 1 of 8 | +0.100 | 40 of 40 |
| limit per mode | 0.195 | 0.516 | +0.002 | 3 of 8 | +0.013 | 27 of 40 |
| between-session bound | 0.000 | 0.519 | +0.093 | 6 of 8 | +0.020 | 28 of 40 |
| start-up gain | 0.148 | 0.509 | -0.010 | 4 of 8 | +0.003 | 22 of 40 |

- **Adaptation at run time (re-zeroing, start-up gain) is not justified.** It gains nothing on the robot data
  and hides faults, see below. Re-zeroing helps in simulation only because the simulator draws a constant
  offset per session.
- **Robust scaling passes all three conditions of the protocol**: 8 of 8 sessions, on the other day's session
  0.10 alarms against 0.24, and no fault group loses more than 0.031. It is a better way to weigh the
  components, **not a cure for the false alarms**: its own alarm rate is no lower than frozen in simulation
  (0.168 against 0.163). The smallest session gain is 0.017, five methods were tried, and the sessions share
  calibration data. Hypothesis only.
- **The between-session bound** had no false alarm on 15 held-out recordings at the detection of the frozen
  limit, and 0.025 per recording in simulation, where it detects less (0.414 against 0.478). It fails the
  protocol (6 of 8). It uses all sessions for fitting and limit, so part of its advantage is more data.
- *Post hoc*, not part of the protocol: the gain of robust scaling depends on the matched rate. It is above frozen
  in 8, 8, 7 and 6 of 8 sessions at 0.05, 0.10, 0.15 and 0.20 (+0.088 down to +0.035;
  `posthoc_matched_rate.csv`). At 0.20 it would have failed condition 1.

## Absorbing a real fault

Faults present from the first tick, so the healthy window contains them. Detection at the matched rate, mean
over five severities (`absorption.csv`):

| Fault | frozen | robust | re-zero | per mode | between | start-up gain |
|---|---|---|---|---|---|---|
| Gyro bias | 0.533 | 0.510 | **0.000** | 0.535 | 0.619 | **0.029** |
| Joint offset | 0.389 | 0.358 | **0.000** | 0.394 | 0.523 | **0.026** |
| Slow gyro drift | 0.419 | 0.406 | 0.345 | 0.424 | 0.510 | 0.299 |
| Slow encoder drift | 0.422 | 0.403 | 0.330 | 0.422 | 0.558 | 0.332 |

- Re-zeroing misses **every** bias and offset that is there when it starts, up to 1 rad/s and 0.5 rad, where
  frozen finds 0.90 of them.
- Robust scaling loses little on average but 0.14 at a gyro bias of 0.2 rad/s and 0.13 at a joint offset of
  0.2 rad.

If the window is not healthy but the rest is (`unhealthy_window.csv`, own limits):

| | frozen | re-zero | start-up gain |
|---|---|---|---|
| 0.2 rad/s gyro bias in the window only: healthy rest alarms | 0.94 | 0.95 | 0.05 |
| the same: detection of a later fault (0.52, 0.52, 0.51 with a healthy window) | 0.52 | **0.04** | **0.25** |
| 0.1 rad/s gyro noise in the window only: detection of a later fault | 0.52 | 0.52 | **0.27** |

Frozen also alarms just after such a window, because CUSUM and the smoothed detectors need time to come
down; it recovers. After re-zeroing on a biased window the healthy signal itself is wrong for the rest of the
session. A start-up window would need its own health check with absolute limits, which is the thing that was
missing in the first place.

## What January can test

The January design already addresses the cause found here: 12 threshold recordings that all contain walking
instead of one or two. Two secondary analyses, **outside the primary criteria, with no decision attached**,
run only after `stop_rule.csv` or the stage decision is written. They cannot rescue a stopped candidate:

1. **Is there a day shift?** With 12 threshold and 20 test recordings that are exchangeable, 1.5 of 20
   alarm on average, and 6 or more with probability 0.043 (product of (20-i)/(32-i), i = 0 to 5). More than
   that in several transfers would be the first evidence of a shift; the threshold recordings share one power
   cycle, so a shift between power cycles would look the same.
2. **Robust scaling, one method, no variants**: per transfer, false alarms per hour and mean detection at its
   own limit against `fusion_all`. Supported if detection is higher in 5 of 5 pairs and pooled false alarms
   are no higher; anything else ends it.

## Reproduce

```bash
exe=build/standalone/benchmark/phm_calibration_transfer
$exe synthetic --out OUT                                   # 40 worlds, about 20 CPU minutes
$exe diagnose --data DIR --manifest DEV.csv --out OUT      # private recordings
$exe compare  --data DIR --manifest DEV.csv --out OUT
```

Choices the protocol left open, fixed in code before scoring: a component whose 95th percentile equals its
median (counts) is divided by its maximum minus median instead; a test recording needs 10 judged ticks, which
drops one 2 s stand from Parts 2 and 3; Part 3 uses recordings of at least 140 ticks. Part 1 judges from 1 s
on, as the published evaluation does, Parts 2 and 3 from 2 s on.
