# Exploratory: how many walks must set the limit, and can stage 1 show a day effect?

**Exploratory. The frozen candidate, the published results and `docs/JANUARY_VALIDATION.md` are unchanged.**
Written and committed before the runs. It follows
[calibration_transfer](../calibration_transfer/README.md), whose results on the same development
recordings were known, so nothing here is blind. The 2026-10-20 recordings stay closed: the same guard
refuses them. No adaptive recalibration is studied.

Every table says **recorded** (development recordings, injected faults), **synthetic** (simulated
sessions, injected faults) or **calculated** (no data). They are never pooled.

## Definitions

- **Walk**: a recording that contains walking. **Independent**: from its own power cycle.
- **n**: walks that set the limit. The frozen rule takes the largest of their maxima.
- **p**: probability that a new healthy recording alarms, given the detectors and the limit.
- **Reliable at 6 (or 12) per hour**: p at or below p0 = 1 - exp(-rate x 59 s), the alarm probability of a
  60 s recording with 59 s judged and Poisson events at that rate: **0.094** and **0.179**. This must hold with
  **95 percent confidence over calibrations**; the weaker "on average" is given next to it.

## 1. Learning curve

- **Recorded.** Four walks exist (S3, S5, S6, S7). One is tested, f of the others are fitted on, n set the
  limit, together with the stand of their session; the four sessions without a walk are always fitted
  on. All choices with f + n of at most 3 are enumerated: n = 1 at f = 2, n = 1, 2 at f = 1, n = 1, 2, 3
  at f = 0. The frozen evaluation requires f of at least 2; the rest is only possible by breaking that and is
  marked. Reported: alarm share, events, detection over the 60 non-exact fault cells, range over the four
  tested walks, number of configurations and mean overlap (Jaccard) of the limit sets.
- Known beforehand: with one fit and exchangeable walks the enumerated alarm share is 1/(n+1) **by
  arithmetic**. That curve can confirm nothing. Only the detection column carries information.
- **Synthetic.** 24 worlds. Each: 8 fitting recordings in two groups of 4, 80 limit candidates, 40 test
  recordings, all 60 s, each its own session. n = 1, 2, 3, 5, 8, 12, 20, 31, 50, 80; 200 random subsets per
  world and n. Intervals: 95 percent bootstrap over worlds.

## 2. Walks needed

- Distribution-free, independent recordings: confidence 1 - (1 - p0)^n, mean alarm probability 1/(n+1).
- Correlated: a normal copula with correlation rho between recordings of one power cycle, m recordings in each of
  J cycles, tested on a new cycle; exact by numerical integration. rho = 0, 0.2, 0.5, 0.8.
- Length: for 10, 20, 30 and 60 s recordings, calculated, and synthetic from the first part of each recording.
- Tail shape: the rule "largest of n" does not depend on it. A model-based limit does: mean plus k standard
  deviations of the log maxima, k the 95 percent normal tolerance factor for p0. Its actual confidence and its
  height are simulated for normal, Gumbel, GEV with shape 0.2 and the synthetic maxima. The model-based
  answer is the smallest n whose average height is within half a standard deviation of the true quantile.

## 3. Recording, session, day

- Score: log2 of the largest fused score in the first 50 judged ticks of every standing recording, from
  detectors fitted on all other sessions. Same length for all.
- Recording variance from the 5 stands of S0 (4 degrees of freedom); session plus recording from the 7 stands
  of 10-17 (6). Intervals by simulation of the two chi-square pivots. Day contrast: S0 against the mean of
  10-17, with the session variance in its error. Walks: total variance only.
- Design: power of the day-against-cycle F test at level 0.05 for days, cycles per day and walks per cycle.

## 4. Stage 1 as frozen

- Layout: 20 recordings of 60 s per day in cycles of 4, 4 (fit) and 12 (limit); two transfers. The rule: stop at
  16 or more candidate events, or if detection is not higher than the comparator's.
- Simulated from the synthetic bank: detectors from a random world per day, limit and test recordings drawn
  from its pool. A score multiplier 2^(cycle + day) is added; cycle effects are normal, one per power
  cycle, sd 0, 0.25, 0.5, 1. Day effect: none; **scale**, normal per day with sd 0.25, 0.5, 1, which
  raises one transfer and lowers the other; **location**, +0.25, 0.5, 1 in both transfers. The existing detectors
  are included, unshifted, with the limit the simulator's policy gets from the fitting recordings (amended
  before scoring, after the review of #14). 10000 stages per case, 1000 for detection. Also reported: how often
  five such pairs meet both false-alarm limits of "keep".
- **Stage 1 can tell a day effect apart** if a test on its alarmed recordings has power of at least 0.8 at a day
  effect of 0.5, at level 0.05 under **every** cycle sd above.
- Alternatives, same rule and same 20 test recordings: B, limit walks in three cycles of 4 instead of one of 12;
  C, B plus three more cycles of 4 for calibration only; D, B plus five more. For these a within-day control
  exists: limit from all limit cycles but one, tested on the one left out. The statistic is the alarm share
  across days minus within the day, with the same limits.
- Robot time: 4.9 minutes per recording as in the January plan, and 5 minutes per extra power cycle, an
  assumption.

## 5. Amendment after the review of PR #15, before the added runs

The review's own numbers were known: without the simulator's existing detectors the false-alarm part of "keep" is
met in 0.33, 0.30, 0.81 and 0.89 of campaigns for the frozen layout, B, C and D; 0.87 to 0.98 for pooled-day limits;
0.97 for B with 120 s limit walks.

- Section 4 is repeated with the existing detectors silent, as on the recorded data. Both versions are shown.
- Options are compared on "both false-alarm limits of keep met after five pairs", 4000 campaigns each, 95 percent
  bootstrap over the 24 worlds, existing detectors included and silent, cycle sd 0, 0.25, 0.5 without a day effect
  and a day scale effect of 0.25 without a cycle effect. Detection is the mean without effects.
- Added options: **B120**, B with the 12 limit walks 120 s long and everything else 60 s; **pooled**, every day
  tested with a limit from the 108 limit walks of the other nine days, as the largest of them and at the
  frozen level of 1/13 (the 101st of 108).
- Pooled campaigns use one world and one detector for all ten days, fitted on 8 recordings, and 200 further
  recordings of that world. The nine days would in fact also give more recordings to fit on.

## 6. Amendment on the owner's request, before the added runs: the event rate itself

"Reliable" above is about alarms per recording. The January criterion is events per hour, merged within 1 s,
pooled over ten transfers, with at most 3 events in at least 8 of them. Added:

- **Calculated, conditional on clustering.** kappa is the mean number of events in a recording that alarms, 1 plus a
  geometric number. The event rate is kappa p / 59 s, so "at most 6 per hour" is p at most 0.0983 / kappa. For
  kappa = 1, 1.29 (published recorded splits), 1.5, 1.77 and 2.5: confidence per calibration, and the probability that ten
  independent transfers of 20 recordings meet both limits; for independent walks and for cycles of 4 or 12 with
  correlation 0.2 and 0.5 in the limit and in the test recordings.
- **Simulated full chain.** Frozen rule and event merging as they run, 60 s recordings that mix standing and walking, limit from
  n recordings. A calibration's true rate is measured on 240 further recordings of its world (3.9 h). Reported: share of
  calibrations at or under 6 and 12 per hour, both "keep" limits met over ten transfers, events per alarmed
  recording, and how often the largest score falls in standing.
- Any number of walks in the first version that does not survive as a statement on events per hour is withdrawn.

## 7. Coarse comparison of designs, committed before running

Non-blocking: the three-power-cycle schedule is adopted (amendment of 2026-12-21 to the January plan). This study only informs
whether to go beyond stage 1. The registered criteria are applied as they are.

**Truth.** The object under test is a detector with the calibration a design gives it. It has two separate properties, and
neither implies the other:

- *lambda*: long-run false-alarm events per hour (1 s merge) on days that did not calibrate, averaged over calibrations,
  power cycles and days. This is what transfer means here.
- *delta*: long-run mean detection minus the registered comparator's.

Adequate: lambda at most 6 and delta at least 0.05 ("keep" allows 6 per hour; 0.05 is the smallest gain the decision names).
Inadequate: lambda over 12 ("abandon"), or delta 0 or less ("not higher"). Everything between is an indifference zone. Grid: lambda 2, 4, 6, 9, 12,
18, 24; delta 0, 0.05, 0.10. A state is reached by one constant added to the log2 candidate score of all test recordings, solved per
design and scenario, and by moving the mean of the simulated gain; the spread between calibrations stays the design's
own. Also run: the **native** state, nothing added.

**Designs**, 8 fitting and 20 test recordings per day always; threshold recordings x power cycles: 12x1 (first registered), 12x3
(adopted), 12x3 with 120 s threshold recordings, 24x6, 32x8, each with 5 pairs of days; 12x3 also with 3 and 8 pairs, where the rule is carried over
(every pair won, 6 per hour pooled, at most 12 in 80 percent of the transfers) and is **not** the registered one.
Threshold recordings beyond 12 a day only calibrate.

**Scenarios**, sd of log2 score for power cycle / day: 0/0, 0.25/0, 0.5/0, 0/0.25. With a recording sd near 0.25 the first
three are correlations of 0, 0.5 and 0.8 within a cycle. All assumed. Existing detectors silent and as simulated. Clustering is
covered by section 6.

**Outcomes.** Wrong rejection: not "keep" in an adequate state. Wrong acceptance: "keep" in an inadequate one. Stops after
stages 1 and 2, expected hours. 2000 campaigns per cell, Monte Carlo standard error at most 0.011. **Adequately powered**: at lambda 4
and delta 0.10 wrong rejection at most 0.20, and wrong acceptance at most 0.05 at lambda 18 and at delta 0, in scenarios 0/0 and
0.25/0, existing detectors silent.

**Cost.** 4.9 minutes per 60 s recording (5.9 for 120 s), 30 minutes setup per day, 5 minutes per power cycle beyond 3, 10 minutes per
battery change, one per 12 recordings after the first 12. All but the first two are assumptions. Pairs interleaved, two days apart.

**Narrower questions** in case the rule fails, from the same campaigns: (a) is detection higher than the comparator's in every pair;
(b) is lambda under 12 per hour, by a one-sided 95 percent t bound over pairs.

**Validation first.** (1) On identical files the simulator's path and `phm_stage1` must give the same events, detection and stage 1
decision; the limit grid of the Monte Carlo is compared with exact limits. (2) Leave-one-session-out on 40 development-shaped synthetic
worlds, 8 random splits per held-out session, against the same on the recorded data: alarm share of walks, of stands, and events per alarmed recording must lie
inside the simulated range.

## 8. Which criterion rejects a good detector (committed before running)

Known beforehand: section 7 put wrong rejection of lambda 4, delta 0.10 at 0.21 to 0.33, standard error 0.011, just above the
0.20 fixed there. The registered criteria do not change.

**Good detector**: lambda 4, delta 0.10, existing detectors silent. Designs: 12x1, 12x3 (adopted), 24x6, 32x8, five pairs. Scenarios 0/0, 0.25/0 and 0/0.25
(power cycle / day sd).

**Criteria**, each judged on all five pairs, stopped or not, so that they can be counted alone and together:

- P: more than 19 events in all; T: more than 3 events in more than 2 of 10 transfers; D: detection not higher in at least one pair;
- S: 16 or more events in the first pair; G: more than twice the comparator's events with a mean gain under 0.05.

"Keep" fails exactly when at least one holds; the other registered conditions are implied by these (tested). Reported per
criterion: how often it fails, how often it alone fails, and all combinations.

**Sources, switched off one at a time.** After each switch the added constant is solved again, so lambda stays 4: otherwise the detector
would change, not the source.

- *calibration*: every transfer gets the threshold at which its own world has the wanted rate (oracle);
- *clustering*: an alarmed recording counts one event;
- *detection noise*: every pair shows exactly delta;
- *restart effect* and *day effect*: sd zero;
- *all of them*: what is left is counting events against the limits, the decision rule itself.

The bottleneck is the source whose removal lowers the rejection most, and the criterion that fails alone most often.

**The metric is matched to the registered one first** (added after the review of PR #15, before any run of this section). So
far each world had one fault onset on each of 10 recordings. The registered detection uses one onset in the middle of every
command phase of at least 60 ticks, on all 20 test recordings. Each world now has 24 recordings with every such onset; a transfer draws
20 of them with replacement and averages over the 60 fault cells as the harness does. Both versions are reported for the
unswitched case. 8 pairs of days with 12x3 (rule carried over) are added to the designs.

**Precision.** 48 worlds, 20000 campaigns per cell: Monte Carlo standard error at most 0.004 at 0.20. Separately, a 95 percent interval from 200
bootstrap samples of the worlds, because the bank is itself a sample; this is
the interval that counts. A design is called above or below 0.20 only if this interval excludes 0.20;
otherwise it cannot be told apart.

**Discarded runs of this section.** (1) The first complete run: its solver left lambda between 3.5 and 4.3 instead of 4, which favoured the switched
cases. (2) A second run stopped itself without a table, at lambda 3.54 in an oracle cell, because the rate jumps where many scores share a limit; each world's
oracle now mixes two neighbouring limits. (3) A third stopped the same way at 4.07; transfers are now split between the two sides of such
a jump. An earlier attempt was lost to a crash before it wrote anything. Definitions and cells are the same in all of them, and the final run holds lambda within 0.005 of 4
in every cell.

## 9. Command changes (definitions before running)

Reported by the go2-phoenix side: 4 of 5 false alarms on recorded data came within 1 s of a command change. That is the published
`recorded_swapped` row of `fusion_all` (5 events, known here). Checked without new data:

- **Recorded**: every held-out development session, 8 random valid splits. For walks, events per second within 1 s after a command change and
  elsewhere, with the seconds of each. The ramps change the command every few ticks, so most of the walking of a 2.4 s walk is
  "near a change": nearness and walking cannot be separated there.
- **Synthetic**: 24 worlds, threshold from 12 recordings, 40 test recordings of 60 s. Events near and away from a change, separately while standing and
  while a command is given, and events per recording for the third of recordings with the fewest and with the most changes.
