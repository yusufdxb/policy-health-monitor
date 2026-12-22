# Exploratory: why does the calibration not transfer?

**Exploratory. Nothing here changes the frozen candidate (`fusion_all`), its thresholds, a published
result or the January criteria, and nothing here is promoted automatically.** Written and committed
before any detector was scored for this study.

## What was already known

- The published aggregates of the 2026-10-20 test recordings (PR #13), including the per-detector
  alarm counts of `recorded_swapped`. Ideas motivated by those are **not blind**.
- From the development recordings, before this file: lengths, commands, tick gaps, battery readings,
  and the mean and spread of gyro and joint angles while standing. No detector score.

## Data

- **Development recordings only**: the 16 calibration recordings, 8 sessions, 2 days. The tool holds
  a list of their content hashes and refuses every other recording; a name from 2026-10-20 is
  refused before the file is opened.
- **Synthetic worlds** from `simulate_session`: sessions exchangeable by construction.

| Session | Day | Recordings |
|---|---|---|
| S0 | 10-06 | 5 stands (2 to 10 s) |
| S1, S2, S4 | 10-17 | 1 stand each |
| S3, S5, S6, S7 | 10-17 | 1 stand and 1 walk each (0.3 m/s, about 2.4 s of command) |

Decided by the design, before any score:

- **Day is one session.** S0 is the only session of its day and has no walk. Day, session, software
  configuration and "stand only" cannot be separated. Leave-one-day-out exists in one direction only
  (calibrate 10-17, test 10-06) and equals the S0 fold.
- **No turns, one speed, one policy** (same weights both days). None of these can be studied.
- **Battery** fell steadily from 63 to 50 percent through 10-17, so it equals time of day and session
  order. Motor temperature is not in the converted recordings.
- **Leave-one-session-out false alarms are partly fixed by symmetry.** With the largest of n
  threshold maxima as the limit, an exchangeable new maximum exceeds it with probability 1/(n+1),
  whatever the scores are. With one walk held out of four, two fitted on and one setting the limit,
  swapping the last two shows that half of the comparisons alarm by construction. A rank-based
  method therefore cannot show a lower rate here, only a better detection at the same rate. Methods
  are compared at a matched false-alarm rate for this reason.

## Part 1: diagnosis (descriptive)

For every held-out session, every valid split of the other sessions (at least two walking sessions
to fit on, one to threshold on), frozen `fusion_all`:

- alarm rate and events by session, recording kind, phase (standing before, ramp up, steady, ramp
  down, first second after the stop, standing after), time in the recording, component, channel for
  the components that work per channel;
- observed recording alarm rate against 1/(n+1), with n counted over all threshold recordings and
  over those of the same kind;
- two oracles that use the held-out recording itself: **location** (sensor means while standing moved
  to the calibration means) and **scale** (fused score multiplied, per mode, to the calibration
  median). An alarm that both leave standing is counted as tail;
- per channel, between-session variance of the standing mean against the within-session spread;
- the same split sensitivity in synthetic worlds with the same number of walking and standing
  sessions, where there is no shift at all.

## Part 2: methods, fixed here

All use the ten components of `fusion_all` unchanged. "Limit" is the frozen rule unless stated:
the conformal rank over threshold recordings at 1/6, which is the maximum for five or fewer.

| Method | Change |
|---|---|
| frozen | none |
| robust | component scores centred on the median and divided by (95th percentile minus median) per mode, from cross-fitted scores, instead of by maxima |
| rezero | each sensor channel minus its median over one second (ticks 50 to 100 of the session's first recording); applied to fitting, threshold and test sessions alike |
| mode_limit | one limit for standing and one for moving |
| between | no fit/threshold split: every session is scored by detectors fitted on the others, and the limit is a prediction bound over sessions, exp(mean + t(5/6, k-1) s sqrt(1 + 1/k)) of the log session maxima, per mode, the larger mode limit applied |
| startup_gain | the fused score divided by its own median over ticks 50 to 100 of the same recording |

`rezero` and `startup_gain` are blind until tick 100, so all methods are judged from tick 100 on.

**Faults**: the 12 non-exact faults and 5 severities of the frozen evaluation, injected in software
into copies of the held-out development recording, 2 s horizon, one onset in the middle of each
command phase of at least 60 judged ticks.

**Metrics**, averaged over splits, then recordings, then sessions: recording alarm rate; mean
detection at the method's own limit; and the primary metric, **mean detection at a matched alarm
rate**: each method's limit is multiplied by the smallest factor that brings its held-out recording
alarm rate to 0.10 or less. The factor is chosen on the same held-out data for every method, so
the level is optimistic for all of them.

**Justified** needs all of:

1. matched detection above `frozen` in all 8 sessions. Five methods are tried; Bonferroni at 0.05
   needs p of 0.01 or less, and a one-sided sign test over 8 sessions gives 0.0039 for 8 of 8 and
   0.035 for 7 of 8;
2. on the S0 fold (the other day), an alarm rate at its own limit no higher than `frozen`;
3. detection loss of at most 0.05 against `frozen` on each fault group of Part 3, at the matched rate.

The folds share calibration sessions, so the p-value is nominal. **Whatever the outcome, this is
hypothesis-generating**: the result could at most motivate a secondary analysis in January.

## Part 3: does adaptation absorb the fault?

Injected from the first tick of the session, so the healthy window already contains them; scored
from tick 100 to the end, three random channel and sign draws:

- gyro bias (0.05 to 1.0 rad/s), joint encoder offset (0.01 to 0.5 rad);
- slow gyro drift (0.005 to 0.1 rad/s per s), slow encoder drift (0.003 to 0.1 rad/s, angle only).

Unhealthy window, fault gone afterwards: a gyro bias of 0.2 rad/s, or gyro noise of 0.1 rad/s, only
in ticks 50 to 100 of each recording. Reported: alarm rate on the healthy rest, and detection of the
standard faults injected later.

## Synthetic check of the methods

40 worlds. Each has 8 calibration sessions (4 with a walk, 4 standing) and 11 fresh test sessions
(4 with a walk), the counts of the recorded data; 8 random valid splits per world. Same methods, same
faults, open-loop injection. This says how the methods behave when nothing shifts but the
session itself; it is not evidence about the robot.
