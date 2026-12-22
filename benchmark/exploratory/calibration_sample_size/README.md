# Exploratory: threshold recordings, false-alarm events, and designs beyond stage 1

**Exploratory. No registered criterion changes.** The adopted schedule is in the
[January plan](../../../docs/JANUARY_VALIDATION.md#amendments); nothing here overrides it. Rules and definitions were committed before
scoring: [PROTOCOL.md](PROTOCOL.md) (5b515ea, sections 5 to 7 in 8648171). The 2026-10-20 recordings were not read. All faults are injected in
software. A "walk" is a recording that contains walking.

## Short answer

- **No design tried is adequately powered under the registered rule**, by the definition fixed beforehand: with 14.8 to
  48.5 robot hours it rejects a detector with 4 false alarms per hour and a detection gain of 0.10 in 21 to 33 percent of
  campaigns (at most 20 was asked), and one with exactly 6 per hour and a gain of 0.05 in 57 to 82.
- **The adopted three power cycles are not a mistake.** If restarts matter (assumed sd 0.25 in log2 score) they halve the
  simulated false-alarm rate, 31.7 to 15.8 per hour, and stage 1 stops, 0.36 to 0.20. If restarts do not matter they change nothing. They cost about
  1.7 h over ten days, assumed.
- **Nothing here supports committing to more than stage 1 now.** The spread between restarts decides between the designs, it is
  unknown, and stage 1 is the first data on it.

## Analysis: what follows from the rule alone

The threshold is the largest score of n recordings. **If** old and new recordings are exchangeable, a new one exceeds it with
probability 1/(n+1), whatever the detector, the robot or the score distribution. This is arithmetic, not a result. Also
without data: the confidence that a recording alarms with probability at most p is 1 - (1 - p)^n, and correlation within a power
cycle lowers it (`calculated_*.csv`).

This guarantee is **per recording**. The January criterion is events per hour, merged within 1 s, and one recording can hold
several events. The rate is guaranteed only for an assumed mean number of events per alarmed recording (`calculated_event_rate_walks.csv`,
independent recordings, one count for all):

- 1.00 events: 29 recordings for 6 per hour with 95 percent confidence, 14 for 12 per hour;
- 1.29 (published recorded splits): 38 and 19; 1.50: 45 and 22; 1.77: 53 and 26; 2.50: 75 and 37.
- Pooling ten transfers asks less of each: both false-alarm limits of "keep" are met with probability 0.80 from 13, 18, 22,
  27 and 41 recordings, in the same order.

**Withdrawn:** "31 walks for 6 per hour, 16 for 12" as statements on the event rate. They hold for an alarm probability of 0.094 and 0.179 per
recording, nothing more. **Also withdrawn:** 53 as a sufficient number, see below.

## What is empirical

**Recorded data say nothing about this curve.** Four walks allow n = 1 to 3; enumerating all choices gives the
alarm shares 1/2, 1/3 and 1/4 exactly, by arithmetic (`recorded_learning_curve.csv`). What they do add:

- fitting needs walks too: with one fitted walk instead of two, detection falls from 0.46 to 0.20;
- 1.17 events per alarmed recording leaving one session out, 1.29 in the published splits;
- the spread of the standing score is 0.31 [0.19, 0.89] between recordings of a session and 0.00 [0.00, 0.57] between sessions. **These
  sessions are not restarts**: all recordings of 10-17 come from one boot of the onboard computer. The restart
  spread of the robot is unknown. A day variance is not identifiable: two days, one of them a single session without a walk.

## What is simulated, and what it adds to the formula

24 worlds, 60 s recordings that mix standing and walking, frozen rule and event merging as they run, existing detectors silent as on the
recorded data (`synthetic_event_rate.csv`). The alarm share per recording follows 1/(n+1), as it must. Beyond the formula:

- **Events**: with n = 12, 8.4 per hour [6.7, 10.2]; 0.53 [0.42, 0.64] of calibrations are at or under 6. With 31 it is 0.79, with 53
  0.89, with 80 0.96. The conditional numbers above are optimistic, because a low threshold brings more alarms *and* more events in each.
- **Detection falls slowly**: 0.47 at 12, 0.44 at 32 (`options_keep.csv`), with the gain over the comparator near 0.26.
- **Standing sets the threshold** in 0.66 of the cases, although it is scaled separately. "Walks set the limit" is wrong for these
  60 s recordings.

## Designs under the registered rule

Truth has two separate axes. *lambda* is the long-run rate of false-alarm events on days that did not calibrate; *delta* the long-run detection gain. A
calibration can transfer perfectly and the detector be useless, or the reverse. Adequate: lambda at most 6, delta at least 0.05. Inadequate: lambda over
12, or delta 0 or less. Between them neither verdict counts as an error.

Existing detectors silent. Each cell: no restart effect / restart sd 0.25 (assumed). Monte Carlo standard error at most 0.011. All
states, scenarios and the setting with the simulator's existing detectors: `designs_states.csv`, `designs_summary.csv`.

| Threshold recordings per day | Hours, days | Rejects lambda 4, delta 0.10 | Accepts lambda 18 | Accepts delta 0 | Own lambda | Own detection | "Keep" as it is | Stage 1 stops as it is |
|---|---|---|---|---|---|---|---|---|
| 12 in 1 cycle (first plan) | 23.0, 11 | 0.23 / 0.21 | 0.01 / 0.12 | 0.03 / 0.03 | 8.5 / 31.7 | 0.47 / 0.46 | 0.26 / 0.02 | 0.07 / 0.36 |
| **12 in 3 cycles (adopted)** | 24.7, 11 | 0.22 / 0.23 | 0.01 / 0.05 | 0.03 / 0.02 | 8.6 / 15.8 | 0.47 / 0.46 | 0.24 / 0.08 | 0.06 / 0.20 |
| 12 of 120 s in 3 cycles | 26.7, 11 | 0.33 / 0.30 | 0.04 / 0.10 | 0.03 / 0.04 | 3.1 / 6.2 | 0.42 / 0.41 | 0.89 / 0.61 | 0.01 / 0.06 |
| 24 in 6 cycles | 38.6, 11 | 0.21 / 0.23 | 0.01 / 0.05 | 0.02 / 0.02 | 4.6 / 6.5 | 0.44 / 0.43 | 0.72 / 0.53 | 0.01 / 0.05 |
| 32 in 8 cycles | 48.5, 11 | 0.25 / 0.22 | 0.02 / 0.06 | 0.02 / 0.02 | 3.7 / 4.7 | 0.44 / 0.42 | 0.83 / 0.73 | 0.01 / 0.02 |
| Adopted, 3 pairs (rule carried over) | 14.8, 7 | 0.27 / 0.26 | 0.04 / 0.11 | 0.09 / 0.09 | 8.6 / 16.0 | 0.47 / 0.46 | 0.29 / 0.15 | 0.07 / 0.20 |
| Adopted, 8 pairs (rule carried over) | 39.5, 16 | 0.21 / 0.21 | 0.00 / 0.02 | 0.00 / 0.00 | 8.6 / 16.0 | 0.47 / 0.46 | 0.17 / 0.03 | 0.06 / 0.20 |

- **More threshold recordings do not make the test better. They make the detector quieter**: its own rate falls from 8.6 to 3.7. With
  12 recordings the simulated candidate sits between adequate and inadequate, so a failed "keep" there is not a wrong verdict.
- A limit of 6 per hour cannot reliably accept a detector whose rate is 6. That is the rule, not the design.
- With stopping, the adopted design expects 20.4 h (16.2 h with a restart effect) of its 24.7. A day effect of 0.25 raises its own rate to
  31, and no schedule of restarts helps against that.
- Costs contain assumptions: 5 minutes per extra power cycle, 10 per battery change, one per 12 recordings. 120 s recordings are
  untested in room and battery, and their advantage is the simulator's.

**A narrower question an affordable design can answer**: is detection higher than the comparator's in every one of five pairs? The adopted design finds a gain
of 0.10 with probability 0.97 and errs in 0.03 without a gain, but finds 0.05 in only 0.6. It says nothing on
false alarms. It needs all ten days, so it is no reason to go beyond stage 1 by itself. The other candidate, a t bound showing a
rate under 12 per hour, failed: it claims so in 0.23 of campaigns where the rate is 12.

**Pooled calibration** (secondary in the January plan): thresholds from the other nine days at level 1/13 meet the false-alarm limits in 0.53 [0.32,
0.68] of simulated campaigns; the variant with the largest of 108 in 1.00 [0.99, 1.00], at detection 0.38 instead of 0.47. It answers
another question, needs the whole campaign, and cannot rescue stage 1.

## Validation of the simulator

- On identical files its path gives the same events, detection and stage 1 decision as `phm_stage1`, which runs the published harness
  (`test_sample_size.cpp`). In the Monte Carlo, limits are rounded to 0.005 in log2, which changes the count in 2 percent of recordings.
- The recorded data fall inside the range of 40 development-shaped worlds: walks alarmed 0.25 in [0.22, 0.50], stands 0.16 in [0.00, 0.28], events per
  alarmed recording 1.17 in [1.07, 1.84].
- **Weak**: these ranges are wide, the recorded side is 16 recordings, and nothing recorded lasts 60 s, turns, or follows a restart. Restart and day effects are
  multipliers on the score, not changes of the robot. The simulator and the detectors have the same author. Two banks of the same
  worlds put "keep" limits at 12 recordings at 0.26 and 0.40, so differences below about 0.15 between tables mean nothing.

## Reproduce

```bash
exe=build/standalone/benchmark/phm_sample_size
$exe calculate --out OUT
$exe synthetic --out OUT                                   # about 40 CPU minutes
$exe recorded --data DIR --manifest DEV.csv --out OUT      # private recordings
```
