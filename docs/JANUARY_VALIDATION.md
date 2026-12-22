# January hardware validation: does the calibration transfer between days?

Status: planned, nothing collected. Everything below is fixed before the first January recording.
**Amended on 2026-12-21 and 2026-12-22, before any data: see [Amendments](#amendments).** Only stage 1 is planned now. Stages 2 and 3
stay described because the rules refer to them; running them is a separate decision.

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

Every day is the same, in every stage: 20 recordings of 60 s, each mixing standing, walking at 0.2 to
0.5 m/s, turns, starts and stops. Two power cycles of 4 are for fitting, and three further power cycles
of 4 set the thresholds, all 12 threshold recordings together (nominal false-alarm level 1/13 per recording, about 4.7
per hour if each alarmed recording has one event). All 20 are the healthy test set when the partner day calibrates.

The study runs in stages, so that robot time is spent only while "keep" is still reachable.

| Stage | Pairs, total | Robot time, this stage | Robot time, total | Healthy time judged, total |
|---|---|---|---|---|
| 1 | 1 (2 days) | 4.3 h | 4.3 h | 0.66 h |
| 2 | 3 (6 days) | 8.5 h | 12.8 h | 1.97 h |
| 3 | 5 (10 days) | 8.5 h | 21.3 h | 3.28 h |

**Robot time is an estimate.** The 2026-10-20 recordings started about 4 minutes apart but averaged
only 7 s, so a 60 s recording is taken as 4.9 minutes, plus 30 minutes of setup per day. With 30
recordings per day, as first planned, five pairs would take about 29 h. The extra recordings would
tighten the thresholds but add no days, and days are what differs.

**Not checked yet:** whether the room allows 60 s of walking, and whether the battery lasts 20 such
recordings. Check both before stage 1. If 60 s does not fit, use the longest duration that does, keep
the healthy time per day the same with more recordings, and recompute the times and the nominal level
before the first recording.

**Why five pairs.** The final test is one-sided over pairs: is the candidate's detection higher in
every pair? If the two were equally good, five wins in five pairs would have probability
1/32 = 0.031. Four pairs give 0.063 and cannot reach 0.05.

**Power.** If the candidate truly wins a pair with probability 0.95, five of five happens with
probability 0.77; at 0.90, with 0.59. **This covers detection only.** False alarms are the likelier
reason to fail: the offline median over calibration splits was 51 per hour against a limit of 6. With
Poisson events the pooled limit is met with probability 0.85 at a true rate of 4.7 per hour, 0.50 at 6
and under 0.001 at 12. Events that cluster by day make all of these figures less certain. A later simulation gives
much lower figures: see the [note of 2026-12-22](#2026-12-22-note-on-the-quoted-power).

## Primary endpoint

For each transfer, on the day that did not calibrate:

1. **False alarms per hour** on the healthy recordings (events, merged within 1 s), 0.33 h per
   transfer.
2. **Detection**: mean over the non-exact faults and severities of the offline evaluation, injected
   into software copies of the same recordings. The policy and the robot never see a fault.

The two transfers of a pair are averaged. Reported per transfer, per pair and pooled, with the spread
over pairs. No interval over ticks or recordings is used for the decision.

## Stopping after stage 1 or 2

Stopping is **for futility only**. No stage before the last can end in "keep", however good the
numbers look. The final test is unchanged: it uses all five pairs, the early ones included, and still
needs five wins of five. Stopping early can only turn a possible "keep" into no "keep", so the looks
cannot raise the 0.031 chance of a false win. They can only cost power.

Stop after the stage if any holds, counting the candidate's false alarms from all pairs so far:

| | After stage 1 | After stage 2 |
|---|---|---|
| False alarms | 16 or more (24 per hour) | 20 or more (10 per hour) |
| Transfers with 4 or more false alarms (over 12 per hour) | no rule | 3 or more of 6 |
| Detection not higher than the comparator's | in the pair | in any pair |

- Stage 1: about 33 events are expected at 51 per hour and 8 at 12 per hour. The rule stops with
  probability over 0.99 at 51 per hour, 0.51 at 24, 0.01 at 12 and under 0.001 at 6.
- Stage 2: "keep" allows at most 19 events in all five pairs, at most 2 transfers over 12 per hour,
  and no lost pair, so each of these rules stops only when "keep" can no longer happen.

A stop is final. The data so far go through the decision below, which can then end in anything but
"keep".

## Decision

Rates are pooled over all transfers collected. The steps are taken **in this order**, and the first
that applies decides.

1. **Neither transfers.** The candidate and the comparator both raise more than 12 false alarms per
   hour. Neither is preferred, whichever is lower. Only the existing detectors stay in use, and
   per-day calibration becomes the thing to study.
2. **Only the comparator fails to transfer.** It raises more than 12 per hour and the candidate does
   not. The simple limits are not chosen. The candidate is kept if step 4 holds; otherwise the
   question stays open and only the existing detectors stay in use.
3. **Abandon the candidate, use the simple limits with the existing detectors.** The comparator is at
   or under 12 per hour, and any holds:
   - the candidate raises more than 12 per hour;
   - its detection is not higher than the comparator's in 2 or more pairs;
   - it raises more than twice the comparator's false alarms for a mean detection gain under 0.05.
4. **Keep the candidate.** Only after stage 3, and only if both hold:
   - its detection is higher than the comparator's in 5 of 5 pairs;
   - it raises at most 6 false alarms per hour (19 events), and at most 12 per hour (3 events) in at
     least 8 of 10 transfers.
5. **Otherwise** the question stays open and the simple limits with the existing detectors are the
   default.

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
- Stop the campaign: any sign that a PHM process affected control timing, or a stopping rule above.

All pairs collected are reported whatever the outcome. Anything that makes a fault reach the policy in
control, or connects PHM to anything that moves the robot, is outside this protocol and needs its own
review.

## Amendments

### 2026-12-21, before any January recording

Decided by the owner. **The primary endpoint, the stopping rules, the decision steps and every number in them are
unchanged, word for word.** So are the candidate, the comparator, the fitting recordings, the 20 recordings per day and the
12 that set the thresholds.

**1. Threshold recordings over three power cycles.**

- Old text: "Two power cycles of 4 are for fitting and one of 12 sets the thresholds (nominal false-alarm level 1/13
  per recording, about 4.7 per hour if each alarmed recording has one event)."
- New text: "Two power cycles of 4 are for fitting, and three further power cycles of 4 set the thresholds, all 12 threshold
  recordings together (nominal false-alarm level 1/13 per recording, about 4.7 per hour if each alarmed recording has
  one event)."
- Reason: with all 12 in one power cycle, whatever is particular to that cycle goes into the threshold and cannot be told
  from anything else. With three cycles the spread between restarts can be measured.
- **Recordings and walks.** The registered text counts recordings: 12 of 60 s, each mixing standing, walking, turns, starts
  and stops. The decision behind this amendment was worded as "12 walks". They are the same 12 units: a "walk" is one such
  recording, not one stretch of walking, of which a recording holds several. Standing ticks of these recordings count towards the
  threshold as before. Recordings without walking do not count as threshold recordings.
- Fitting and threshold recordings never share a power cycle.
- A power cycle means that the robot is switched off and on. It is checked from the log
  ([RECORDING_FORMAT.md](RECORDING_FORMAT.md)), not from a note.
- Cost: two more power cycles per day. The robot times in the table above do not contain them, nor battery changes. Five minutes
  each is an assumption; it would add about 0.3 h to the 4.3 h of stage 1.

**2. What stage 1 is for.** Stage 1 is an early screen on one pair of days. It characterizes the variability between
restarts and shows whether the calibration procedure is feasible on the robot. It applies the registered stop rule. **Two days
do not establish day-to-day effects**, whatever the outcome:

| Outcome | Means | Does not mean |
|---|---|---|
| Stop | a registered futility rule was met on this pair | that days differ, or which of restart, chance or day caused it |
| Continue | no futility rule was met on this pair | that the calibration holds from day to day, or that the candidate is good |

Stage 1 commits nobody to stage 2 or 3.

**3. Restart variability, stage 1, no decision attached.** Fixed now, computed by `phm_stage1 stop-rule` after both days are
sealed:

- Score of a threshold recording: log2 of its largest `fusion_all` score after the 1.0 s warm-up, from the detectors
  fitted on that day's 8 fitting recordings. The same for `fusion_baselines`. The existing detectors are not in it.
- Within each day, one-way analysis of variance of the 12 scores over 3 power cycles. The mean squares are
  averaged over the two days (4 and 18 degrees of freedom). Reported: the sd between recordings of one cycle, sqrt(MSW); the sd between
  restarts, sqrt(max(0, (MSB - MSW) / 4)); and a 95 percent interval for the latter from the two chi-square pivots (100000
  draws, fixed seed).
- Leave one cycle out: thresholds from the 8 recordings of two cycles, tested on the 4 of the third, for each cycle and
  day. Reported: recordings that alarm out of 24, events, and the 1 in 9 expected if restarts made no difference.
- With 4 degrees of freedom the interval is wide: even without sampling error in MSW, the sd is only known to within a factor of about 0.6 to 2.9.
  A result near zero does not show that restarts are harmless.
- No difference between the two days is reported as a day effect.

**4. Pooled leave-one-day-out calibration, secondary, no decision attached.**

- For every complete day d of the campaign: the detectors are fitted on the fitting recordings of all other days, one group per power
  cycle, and the threshold is set by the same conformal rule at the same level 1/13 on the threshold recordings of all other
  days. With ten days that is the 101st smallest of 108 maxima. Day d's 20 recordings are the healthy test set, with
  the same faults, events and detection as the primary endpoint, for the candidate and the comparator.
- One variant and no other: the largest of those maxima instead of level 1/13.
- Reported: false alarms per hour and detection per day and pooled, next to the primary numbers.
- It needs more than two days: with one pair, leaving one day out *is* the primary transfer. So it is not computed in stage 1. It is
  computed once, after the last day of the campaign, on all complete days, and only if there are at least six.
  It is not coded yet.
- It answers another question, whether limits from many days hold on a new day. **It can never override, soften or
  replace the primary verdict**, turn a stop into a continuation, or be a reason to change a threshold.

### 2026-12-22, before any January recording: trials and days

**No endpoint, stopping rule, decision step or number changes**, the rule of two stopped trials and the campaign rules included.

Decided by the owner:

- A stopped trial may be repeated in the same power cycle once its cause is resolved and the whole preflight passes again.
- The original recording of a stopped trial, the reason and the times are kept.
- A trial is never repeated because of a detector result.
- A genuine natural fault or an incomplete day repeats the entire day. All original recordings are kept, and the natural event is reported
  separately.
- Exclusions are made before scoring, and the record has to show that order.

Two readings of the text above, used by the tool, **pending the owner's confirmation**:

- "A day that yields fewer recordings than planned is repeated in full, not topped up": repeating a stopped trial at once, in the same
  power cycle, is not topping up. Adding recordings to a day that has ended is.
- Which reasons allow a repeat. "Stop the trial" above also names falls, stumbles, tilt and controller faults, some of which are natural
  failures as well. The tool takes the stricter side: only a battery warning, a motor warning, a lost operator link or a person in the area
  allow a repeat; a slip, stumble, fall, tilt, sensor dropout or controller fault repeats the day.

### 2026-12-22, note on the quoted power

**A note, not an amendment. No endpoint, rule, threshold or number of the plan changes.**

The probability of 0.85 under "Power" assumes a true rate of 4.7 false alarms per hour: the nominal 1/13 per recording, one
event per alarmed recording and an exact limit. A later exploratory
[calibration study](../benchmark/exploratory/calibration_transfer/README.md#what-january-can-test) simulated the full
rules on 100 pairs of days **without any shift between the days** (95% intervals in brackets):

| | Existing detectors silent, as on the recorded data | Existing detectors included |
|---|---|---|
| Candidate, false alarms per hour | 7.3 [5.7, 8.9] | 10.0 [8.1, 12.1] |
| Pooled false-alarm limit met | 0.41 [0.26, 0.60] | 0.19 [0.09, 0.33] |
| "Keep" | 0.38 [0.24, 0.56] | 0.17 [0.08, 0.31] |

So in this simulation a candidate whose calibration transfers perfectly would more often fail "keep" than reach it, and a
failed "keep" is not evidence against transfer. The figures are simulated, not measured on the robot. Whether to change
the design is the owner's decision and has to be made before any data.
