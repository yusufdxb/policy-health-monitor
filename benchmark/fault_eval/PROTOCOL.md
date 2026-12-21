# Fault detection evaluation: protocol

Written and committed before the final runs. The results commit comes after this one; the
detector code, the fault list, the severities and the rules below do not change in between.

## Question

The existing detectors (latent rolling spread, exact-repeat check) catch exact freezes. Do the
detectors in `phm_core/stream_detectors.hpp` catch drift, clipping, spikes, noisy holds and
delays better than simple per-channel limits do, at a comparable false-alarm level?

## Data

| Set | What it is | Fit | Threshold | Healthy test | Faulted |
|---|---|---|---|---|---|
| Synthetic | `simulate_session`, closed loop, 40 s sessions, seed 1 | 24 | 199 | 900 sessions (about 9.8 h judged) | 40 more sessions |
| Recorded | GO2 with one walking policy in control, standing and 0.3 m/s walks, 50 Hz | 11 recordings, 2026-10-06 and 10-17 | 5 recordings, 2026-10-17, other sessions | 11 recordings, 2026-10-20 | copies of those 11 |

- A session is never in two splits, and the loader rejects repeated sensor rows across splits.
- Faults in the recorded set are **injected into recorded data** in software. The robot did not
  react to them; the logged action and motion stay as they were. In the synthetic set the fault
  acts inside the loop, so the policy and the body react.
- There are **no natural failures** in either set. None of the recordings contains one.
- The recorded files are private. `example_recordings/` is a small synthetic set in the same
  format for running the same code path.
- The 2026-10-20 recordings are not untouched: an earlier analysis ran the two *existing*
  detectors on them. No detector or baseline added here was run on them before this commit.
  The 2026-10-06 and 10-17 recordings were used for development.
- The synthetic robot was written by the author of the detectors. Its motion amplitudes were set
  near those of the development recordings. It is a check that the method works with enough data,
  not evidence about a robot.

## Development choices, made on development data only

Synthetic seed 90 and the 2026-10-06 and 10-17 recordings were used to decide that:

- the first 1.0 s after the policy takes over is neither fitted nor judged;
- every detector, the baselines included, is scaled separately for standing and moving
  (command nonzero within the last 1.0 s);
- the latent Mahalanobis distance is reported alone but left out of the fusions.

## Thresholds

- Existing detectors, as deployed: spread threshold 0.008572 on recorded data (the value used on
  the robot; on synthetic data its rule, the 1st percentile of healthy spread), three consecutive
  ticks, and the 0.25 severity floor in `OodCore`, which means an alarm needs the spread under
  0.75 of the threshold. Repeat limits 5 (gyro) and 12 (joint) ticks.
- Everything else: the split-conformal rank over **recording maxima** on the threshold split, at
  0.02 per recording for synthetic data. Five recorded threshold recordings cannot support less
  than 1/6 per recording, so the largest maximum is used. The bound assumes exchangeable
  recordings; robot sessions on different days are not guaranteed to be.

## Scoring

- Detection: an alarm within the horizon after onset (5 s synthetic, 2 s recorded) while the
  fault-free copy of the same recording is silent in the same window. If the copy also alarms, the
  episode counts as missed.
- Episodes in which the fault changed no sample (a clip limit never reached) are listed but not
  scored: there is nothing to detect.
- AUROC per fault and severity compares window peaks of faulted copies with those of their
  fault-free twins. No AUROC is pooled over faults.
- False alarms: events per judged healthy hour, alarms within 1 s merged, exact Poisson interval.
  A bootstrap interval over recordings is also given because events can cluster.
- Other intervals: 95 percent percentile bootstrap over recordings; where all episodes agree, the
  exact binomial interval with one trial per recording.
- Summary: detection rate averaged over all non-exact fault and severity cells.

## Decision rule

`fusion_all` is recommended over the fusion of the three simple baselines only if, on **both**
sets, (a) the 95 percent interval of its mean detection minus that of `fusion_baselines` lies
above zero, and (b) it alarms on no more healthy test recordings than `fusion_baselines`.
Otherwise the simple baselines are recommended.

## Added after the results (post hoc)

Everything above is unchanged since commit 62b0bd9. After an independent review the detector code was
hardened: a sensor channel that is constant in the fitting data is refused, a constant latent unit is
ignored, and a count that was always zero while fitting is scaled by one count. No window, setting,
threshold rule or fault changed, and all earlier numbers, thresholds included, are identical with the
hardened code. The review also led to these additions:

- the evaluation over all session-level splits of the calibration recordings;
- the rows that put the existing detectors next to each fusion;
- the breakdown by severity level and fault.

The decision rule passed on the primary split. The review showed that its false-alarm condition has
no power at 0 against 0 in 70 s and fails on other calibration splits, so `fusion_all` is reported as
a candidate and not recommended.
