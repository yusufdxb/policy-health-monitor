# Exploratory: threshold recordings, false-alarm events, and designs beyond stage 1

**Exploratory. No registered criterion changes.** The adopted schedule is in the
[January plan](../../../docs/JANUARY_VALIDATION.md#amendments); nothing here overrides it. Rules and definitions were committed before
scoring: [PROTOCOL.md](PROTOCOL.md). The 2026-10-20 recordings were not read. All faults are injected in software. A "walk" is a recording
that contains walking.

## Short answer

- **Borderline; none clearly passes.** The registered rule rejects a good detector (4 false alarms per hour, detection gain 0.10) in 0.19 to
  0.22 of simulated campaigns in the five designs of the breakdown. The bar set beforehand was 0.20. With the choice of simulated worlds in the interval, none of the
  five can be told apart from 0.20.
- **Two more designs were tried and are not in the breakdown**; they did worse under the earlier detection metric (one onset on 10 recordings): the adopted
  schedule with 3 pairs of days 0.27 without and 0.25 with a restart effect, 120 s threshold recordings 0.33 and 0.31.
- **What rejects it is the pooled limit of 19 events**: it fails in 0.17 of campaigns and is the only reason in 0.09. The main source is
  **calibration uncertainty**; clustering of events is second; the five-of-five detection requirement matters least.
- **The adopted three power cycles are not a mistake.** If restarts matter (assumed sd 0.25 in log2 score) they halve the
  simulated false-alarm rate, 31.7 to 15.8 per hour, and stage 1 stops, 0.36 to 0.20. If restarts do not matter they change nothing. They cost
  about 1.7 h over ten days, assumed.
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

Existing detectors silent, as on the recorded data. Each cell: no restart effect / restart sd 0.25 (assumed). Brackets: 95 percent over 48 simulated
worlds; the Monte Carlo standard error alone is 0.003.

| Threshold recordings per day | Hours, days | Rejects lambda 4, delta 0.10 | Accepts lambda 18 | Accepts delta 0 | Own lambda | Own detection |
|---|---|---|---|---|---|---|
| 12 in 1 cycle (first plan) | 23.0, 11 | 0.21 [0.18, 0.24] / 0.21 [0.18, 0.23] | 0.01 / 0.12 | 0.03 / 0.03 | 8.5 / 31.7 | 0.47 / 0.46 |
| **12 in 3 cycles (adopted)** | 24.7, 11 | 0.20 [0.18, 0.23] / 0.21 [0.20, 0.24] | 0.01 / 0.05 | 0.03 / 0.02 | 8.6 / 15.8 | 0.47 / 0.46 |
| 24 in 6 cycles | 38.6, 11 | 0.20 [0.18, 0.23] / 0.22 [0.20, 0.24] | 0.01 / 0.05 | 0.02 / 0.02 | 4.6 / 6.5 | 0.44 / 0.43 |
| 32 in 8 cycles | 48.5, 11 | 0.21 [0.18, 0.23] / 0.22 [0.20, 0.24] | 0.02 / 0.06 | 0.02 / 0.02 | 3.7 / 4.7 | 0.44 / 0.42 |
| Adopted, 8 pairs (rule carried over) | 39.5, 16 | 0.19 [0.16, 0.23] / 0.21 [0.19, 0.24] | 0.00 / 0.02 | 0.00 / 0.00 | 8.6 / 16.0 | 0.47 / 0.46 |

(`rejection_by_source.csv` for the rejections, `designs_summary.csv` and `designs_states.csv` for the rest, also with the simulator's existing
detectors, a day effect, 3 pairs and 120 s threshold recordings.)

- **The detection metric now matches the registered one**: every fault onset of 20 recordings instead of one onset on 10. The spread of the gain between
  pairs falls from 0.037 to 0.032, not by half, because most of it comes from the world and the threshold. The rejection of the adopted design moves from
  0.212 to 0.205, and from 0.220 to 0.213 with a restart effect.
- **More threshold recordings do not make the test better. They make the detector quieter**: its own rate falls from 8.6 to 3.7. With
  12 recordings the simulated candidate sits between adequate and inadequate, so a failed "keep" there is not a wrong verdict.
- A detector at exactly 6 per hour with a gain of 0.05 is rejected in 0.57 to 0.81. The limit equals the requirement; that is the rule, not the design.
- A day effect of 0.25 raises the adopted design's own rate to 31, and no schedule of restarts helps against that.
- Costs contain assumptions: 5 minutes per extra power cycle, 10 per battery change, one per 12 recordings.

### Why a good detector is rejected

Adopted design; the detector is held at lambda 4 and delta 0.10 while one source at a time is switched off (`rejection_by_source.csv`):

- **No restart or day effect: 0.205.** Without calibration uncertainty (oracle threshold) 0.113; with one event per alarmed recording 0.150; with the gain
  known exactly 0.192. With everything off 0.039 remains: counting events against the limits, the rule itself.
- **Restart sd 0.25: 0.213.** Oracle 0.177, single events 0.176, known gain 0.202, no restart effect 0.204. A threshold from any number of
  recordings cannot undo a restart that follows it.
- **Day sd 0.25: 0.190.** Known gain 0.174, no day effect 0.206. Oracle 0.213 and single events 0.240 do not help here: at the same mean rate the events move
  into more campaigns. Now a pair is lost in 0.064 of campaigns, against 0.018 without the day effect.
- **Criteria** (no effects): more than 19 events in all fails in 0.172 and alone in 0.093; more than 3 events in more than 2 transfers in 0.089, alone in 0.016;
  a pair without a gain in 0.018, alone in 0.016; 16 events in the first pair in 0.009, almost never alone; the small-gain clause never. The first two fail
  together in 0.073. All combinations: `rejection_by_criteria.csv`.
- The larger designs give the same picture: 24 in 6 cycles 0.201, oracle 0.108, single events 0.152, known gain 0.188.

**A narrower question**: is detection higher than the comparator's in every one of five pairs? The adopted design finds a gain of 0.10 with
probability 0.97 and errs in 0.03 without a gain, but finds 0.05 in only 0.6. It says nothing on false alarms and needs all ten days, so it is no
reason to go beyond stage 1 by itself. A t bound showing a rate under 12 per hour does not work: it claims so in 0.23 of campaigns where the rate is 12.

**Pooled calibration** (secondary in the January plan): thresholds from the other nine days at level 1/13 meet the false-alarm limits in 0.53 [0.32,
0.68] of simulated campaigns; the variant with the largest of 108 in 1.00 [0.99, 1.00], at detection 0.38 instead of 0.47. It answers
another question, needs the whole campaign, and cannot rescue stage 1.

## The command sequence is part of the protocol

- **Recorded**: 4 of the 5 false alarms of `fusion_all` in the published `recorded_swapped` run follow a command change by less than 1 s. That is right, but
  these walks last 2.4 s and ramp in small steps: 8.8 of their 10.4 s with a command given are within 1 s of a change. Walking and nearness to a change cannot be told
  apart there, and five events are few.
- **Simulated** (`synthetic_command_changes.csv`): 8.4 events per hour within 1 s after a change against 3.6 elsewhere; while standing 27 against 6. The number of
  changes per recording shows no trend: 4.6, 5.1 and 3.6 per hour in the thirds with 8.8, 10.6 and 12.4 changes, with overlapping intervals.
- So the sequence can move the false-alarm rate, and rates from two sequences are not comparable. It has to be fixed before the first
  recording. `phm_stage1` binds its hash in the plan. A sequence with fewer changes would make "continue" easier to reach.

## Validation of the simulator

- On identical files its path gives the same events, detection and stage 1 decision as `phm_stage1`, which runs the published harness: in a test on short synthetic
  files, and on the 40 full-length files of the go2-phoenix exporter with the October policy, both directions (`validation_exporter_files.csv`). In the Monte Carlo, limits are rounded to 0.005 in log2, which changes the count in 2 percent of recordings.
- The recorded data fall inside the range of 40 development-shaped worlds: walks alarmed 0.25 in [0.22, 0.50], stands 0.16 in [0.00, 0.28], events per
  alarmed recording 1.17 in [1.07, 1.84].
- **Weak**: these ranges are wide, the recorded side is 16 recordings, and nothing recorded lasts 60 s, turns, or follows a restart. Restart and day effects are
  multipliers on the score, not changes of the robot. The simulator and the detectors have the same author. Two banks of the same
  worlds put "keep" limits at 12 recordings at 0.26 and 0.40, so differences below about 0.15 between tables mean nothing.
- Runs of the breakdown before the final one were discarded because lambda was not held at 4 ([PROTOCOL.md](PROTOCOL.md), section 8). It is within 0.005 in every cell now.

## Separate future study, not evaluated here

The registered criteria stay. Another study could ask whether a false-alarm criterion with a stated error rate, for example a bound that
accounts for clustered events, or thresholds from pooled days, would accept good detectors more often. It would need its own protocol and new data.

## Reproduce

```bash
exe=build/standalone/benchmark/phm_sample_size
$exe calculate --out OUT
$exe synthetic --out OUT                                   # about 40 CPU minutes
$exe decompose --worlds 48 --stages 20000 --out OUT        # about 100 CPU minutes
$exe commands --out OUT [--data DIR --manifest DEV.csv]
$exe validate --data CAMPAIGN --latent-limit L --out OUT   # after phm_stage1 stop-rule
$exe recorded --data DIR --manifest DEV.csv --out OUT      # private recordings
```
