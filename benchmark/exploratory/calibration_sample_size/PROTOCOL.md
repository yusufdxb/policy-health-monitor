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
