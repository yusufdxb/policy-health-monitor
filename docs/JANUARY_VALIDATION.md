# January hardware validation: does the calibration transfer between days?

Status: planned, nothing collected. Everything below is fixed before the first January recording.

Offline, the fused stream detectors (`fusion_all`) found more injected faults than simple limits, but
their false alarms changed with the sessions they were calibrated on: 0 to 8 of 11 healthy recordings
over 160 calibration splits, and 4 of 16 with the days swapped
([benchmark/fault_eval/README.md](../benchmark/fault_eval/README.md)). The question for January is
whether limits set on one day hold on another.

## Fixed in advance

- **PHM is advisory only.** It reads topics and logs verdicts. `phm_recovery` is not launched,
  nothing PHM publishes is subscribed to by a controller, and no trial depends on a PHM verdict to be
  safe. The operator holds the robot's own stop at all times.
- **Candidate**: `fusion_all` or the existing detectors, either alarming.
- **Comparator**: the three simple limits (`fusion_baselines`) or the existing detectors, either
  alarming. This is what a PHM user would get without the new detectors.
- Detector code, windows, 1.0 s warm-up and mode scaling as committed for the offline evaluation.
  Existing limits as deployed (0.008572, 5 and 12 ticks). No threshold is changed after a day's
  calibration is computed.
- Scoring is offline, `phm_fault_eval recordings`, one manifest per transfer. There is no live node
  for the new detectors, so this campaign says nothing about live operation.

## Design

The independent unit is a **pair of days**, not a recording and not a tick. Within a pair, day A
calibrates and day B is tested, then the reverse: two transfers. No day is in two pairs. The days of
a pair are at least two calendar days apart.

| | Full | Fallback |
|---|---|---|
| Pairs of days | 5 (10 days) | 3 (6 days) |
| Recordings per day, 60 s each | 30: two power cycles of 5 to fit, one of 20 for thresholds | 20: two of 4, one of 12 |
| Nominal false-alarm level per recording | 1/21 | 1/13 |
| Policy in control | 5.0 h | 2.0 h |
| **Robot time, with setup** | **about 25 h, 2.5 h per day** | **about 11 h, 1.8 h per day** |

All of a day's recordings are the healthy test set when the partner day calibrates. Each one mixes
standing, walking at 0.2 to 0.5 m/s, turns, starts and stops. Robot time assumes 4 minutes from one
recording to the next, the pace of the 2026-10-20 recordings, plus 30 minutes of setup per day.

**Why five pairs.** The test is one-sided over pairs: is the candidate better in every pair? If the
two were equally good, five wins in five pairs would have probability 1/32 = 0.031. Four pairs give
0.063 and cannot reach 0.05. More recordings per day do not help, because days, not recordings, are
what differs. If the candidate truly wins a pair with probability 0.95, five of five happens with
probability 0.77; at 0.90, with 0.59. The fallback cannot reach significance (1/8 at best). It can
only show failure, or that the full version is worth running.

## Primary endpoint

For each transfer, on the day that did not calibrate:

1. **False alarms per hour** on the healthy recordings (events, merged within 1 s). Full version:
   about 0.49 h per transfer, 4.9 h in total.
2. **Detection**: mean over the non-exact faults and severities of the offline evaluation, injected
   into software copies of the same recordings. The policy and the robot never see a fault.

The two transfers of a pair are averaged. Reported per transfer, per pair and pooled, with the spread
over pairs. No interval over ticks or recordings is used for the decision.

## Decision

At the nominal level the candidate should raise about 3 false alarms per hour (full version). Offline
the median over calibration splits was 51, so failure is a realistic outcome.

**Keep the candidate** if both hold:

- its detection is higher than the comparator's in 5 of 5 pairs;
- it raises at most 6 false alarms per hour pooled, and at most 12 per hour in at least 8 of 10
  transfers.

**Abandon it and use the simple limits with the existing detectors** if any holds:

- its detection is not higher in 2 or more pairs;
- it raises more than 12 false alarms per hour pooled, or more than 12 per hour in 5 or more transfers;
- it raises more than twice the comparator's false alarms per hour pooled for a mean detection gain
  under 0.05.

**Otherwise** the question stays open and the simple limits remain the default. If the comparator also
exceeds 12 per hour pooled, neither set of limits transfers between days, and per-day calibration
becomes the thing to study.

**Fallback version**: abandon if detection is not higher in 2 or more of 3 pairs, or under the same
false-alarm rules with 3 or more of 6 transfers over 12 per hour. It cannot lead to "keep".

## Secondary, no decision attached

- Detection within 2 s per fault at: freeze_all, gyro_spike 2 rad/s, joint_spike 0.1 rad,
  encoder_drift 0.3 rad/s, gyro_bias 0.5 rad/s, gyro_clip 0.1 rad/s (where the limit is reached).
- False alarms within 1 s of a command change against steady motion.
- `fusion_all` time per tick on the robot's computer, measured offline there with the robot idle.
  Target p99 under 200 us.
- Natural failures. None will be provoked. If a slip, stumble, sensor dropout or controller abort
  happens, the recording leaves the healthy set, the onset is marked from the operator's note and the
  robot's log before PHM scores are looked at, and it is reported as a case, not a rate.

## Stop and abort

- Stop the trial: any fall or stumble, tilt over 25 degrees, controller fault, motor or battery
  warning, lost operator link, or a person inside the test area. The operator stops the robot with
  its own remote.
- Stop the day: two stopped trials, a log with missing topics or more than 1 percent missing ticks,
  or a policy, controller or firmware version other than on the first day. A day that yields fewer
  recordings than planned is repeated in full, not topped up. This is decided before scoring.
- Stop the campaign: any sign that a PHM process affected control timing, or an abandon condition
  that later pairs can no longer undo.

All pairs collected are reported whatever the outcome. Anything that makes a fault reach the policy in
control, or connects PHM to anything that moves the robot, is outside this protocol and needs its own
review.
