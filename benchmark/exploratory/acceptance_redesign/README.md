# Exploratory: should January have a different pass/fail test?

**A proposal. Nothing is replaced.** The registered plan ([JANUARY_VALIDATION.md](../../../docs/JANUARY_VALIDATION.md)), its amendments,
thresholds and results are unchanged. Everything below is simulated unless it says otherwise. Criteria were [fixed and committed](PROTOCOL.md) before the runs.

## One page

**Decided by the owner, 2026-12-22:** "Keep Stage 1 preparation only. Defer additional robot days until evidence justifies them. Keep the false-alarm requirement undecided until we assess its operational consequences alongside missed detections. Do not change registered criteria."

| | State |
|---|---|
| Stage 1 | the only stage, in preparation |
| More robot days | deferred |
| False alarms per hour that are acceptable | open; the consequences are in [OPERATIONAL_TRADEOFF.md](OPERATIONAL_TRADEOFF.md) |
| Registered criteria | unchanged |

The rest of this page is the proposal as it was put to the owner.

**None of the nine tests we tried meets both error limits in ten days.** A useful test should pass a bad detector (12 false alarms per hour, or no better than simple limits) at most 1 time
in 20, and turn down a good one (4 per hour, clearly better) at most 1 time in 5. That is what we find for these tests and these two limits, not a proof that no test exists.

**The closest one takes the threshold for each day from all nine other days.** It costs no extra robot time and is already planned as a secondary analysis. It passes a bad detector in 1 to 3 of 100
campaigns and turns down a good one in about 30 of 100. With a slightly milder count (16 alarms): 3 to 6 and about 21; the reviewer's own simulation gives 4 to 7 and 22. It also copes better with days that differ. Two things are missing: its proof of a
*benefit* passes a useless detector too often (12 to 16 of 100), and see the next point.

**There are two ways to be bad, and most of our numbers cover only one.** "Bad" above means: too many alarms on every day alike. A detector can also be fine on most days and very loud on a few, because days differ. Ten days may simply not contain
such a day. At the same 12 per hour on average, that kind passes the closest test in 18 of 100 campaigns (26 with the milder count, 30 in the reviewer's simulation) and the registered rule in 32. The tests that stop it (at most 2 of 100) also turn down 6 to 9 of 10 good detectors.

**What "good" means decides a lot.** If good is 1 false alarm per hour instead of 4, the sequential test passes it in 90 of 100 campaigns, and the closest test in 99. The simulated detector makes about 6.

**Why the registered rule turns down a working detector.** Its limit is 6 per hour, and the simulated detector makes about 6. On the limit, any rule passes about half the time. A detector at 4 it turns down 1 time in 5.
It also passes a bad one in 10 of 100 campaigns if days are alike and in about 39 if they differ moderately.

**How little ten days contain:** 3.3 hours of *recording*. The robot moves in only about half to two thirds of that; the rest is standing.

**What we recommend: do Stage 1, then decide.** Stage 1 is two days and the only part authorised, for preparation. It shows whether the procedure works, what a day really costs, a rough idea of how much restarts matter, and whether the detector is far too loud. It cannot show how much *days* differ.

**Stage 1 can already end the campaign.** The [registered stop rule](../../../docs/JANUARY_VALIDATION.md#stopping-after-stage-1-or-2) applies there: 16 or more false alarms, or detection not higher than that of the simple limits, is a final stop, and "keep" is then no longer possible. Passing Stage 1 is not a "keep" either.

**Stage 1 data cannot count towards a new test if the pass rule is changed after Stage 1.** The rule would then have been chosen with those data in view. They could still be used to plan and size the new test, which would need new days.

| Option | Robot days, two people | What you get |
|---|---|---|
| **Stage 1, then decide** (recommended) | 2, in preparation | the above; either a final stop under the present rule, or no verdict yet |
| (a) January as a measurement | 10, **8 more than authorised** | benefit over simple limits; false-alarm rate with its uncertainty; how much days differ, but only to within a factor of 0.7 to 1.8; no verdict |
| (b) keep the registered rule | up to 10, also 8 more than authorised | a verdict with the error rates above |
| (c) a real test later | at least 16 to 24 with thresholds from all other days; at least 16, 24 or 60 with the present thresholds (days alike, restarts differ, days differ) | a verdict against detectors that are too loud on every day; not against those that are loud on few days |

The days in (c) are 40, 60 and 150 robot hours and are **lower bounds**: they assume we already know how much days differ.

Measuring instead of passing or failing is **not a relaxed test**. It gives up a verdict that ten days cannot support. The registered plan stands.

### The three questions that were asked

1. Run only the two Stage 1 days first, knowing that the present rule can end the campaign there? **Stage 1 only, in preparation.**
2. Later eight more days of measuring, or at least 16 to 60 days for a real pass or fail test? **Deferred until evidence justifies them.**
3. How many false alarms per hour are acceptable in use, 1 or 4? **Open.** At 1, ten days could be enough for the false-alarm part, instead of 16 to 60; the gain test would still have to be replaced. But the simulated detector, at about 6, would have to become quieter and would then find fewer faults.

---

## Details

There were two rounds. **Round 1**: designs R to F on two banks of 60 simulated worlds, written "first / second". **Round 2**, after a statistical review: designs G1 and G2, the second kind of bad detector, and all designs again on
a third bank of 80 worlds with 1000 test recordings each ([results/round2](results/round2)). Its criteria were [committed before it ran](PROTOCOL.md), but the review's own numbers were known. Brackets are 95 percent intervals over worlds; Monte Carlo
standard errors are at most 0.008 for the designs.

### 1. Why the registered rule rejects

Five day pairs, no shift, no day or restart effect, the detector as it is. One thing removed at a time ([why_rejected.csv](results/why_rejected.csv)):

| Removed | False alarms per hour | "Keep" | With existing detectors: per hour | "Keep" |
|---|---|---|---|---|
| nothing | 6.0 / 5.8 | 0.55 [0.45, 0.66] / 0.57 | 9.8 / 8.5 | 0.25 [0.10, 0.42] / 0.26 |
| variance of the threshold | 6.5 / 5.8 | 0.46 / 0.58 | 10.2 / 8.5 | 0.17 / 0.22 |
| few hours (true rate instead of a count) | 6.0 / 5.8 | 0.55 / 0.60 | 9.7 / 8.5 | 0.21 / 0.22 |
| one threshold for a whole day | 6.0 / 5.8 | 0.53 / 0.57 | 9.7 / 8.5 | 0.21 / 0.23 |
| several events per recording | 3.8 / 4.3 | 0.89 / 0.83 | 5.2 / 5.5 | 0.65 / 0.59 |
| few threshold recordings (48, not 12) | 1.5 / 1.8 | 0.99 / 1.00 | 5.2 / 4.5 | 0.69 / 0.74 |
| *2 threshold recordings instead of 12* | 37 / 35 | 0.00 | 40 / 38 | 0.00 |
| *1 threshold recording* | 72 / 71 | 0.00 | 75 / 73 | 0.00 |

- **What helps is what lowers the rate.** Removing only noise (threshold variance, few hours, shared threshold) changes little, because the mean sits on the limit of 6.
- **Conjunction.** The pooled limit fails in 0.43 / 0.40 and is the only failure in 0.18. The per-transfer limit fails in 0.26 / 0.24, but almost never alone (0.02). The detection criteria never fail.
  The conjunction costs about 0.02.
- For a detector *held* at 4 per hour noise does matter: an [earlier breakdown](../calibration_sample_size/README.md) gave a rejection of 0.21, of which removing calibration noise takes away 0.09
  and clustering 0.06.
- The 0.38 [0.24, 0.56] and 0.17 [0.08, 0.31] quoted in the plan come from other simulated worlds, where the detector made 7.3 and 10.0 per hour. The intervals overlap with those here.

### 2. The designs

| | Threshold | Accept if | Robot hours | Easier to pass than R? |
|---|---|---|---|---|
| **R** registered | largest of 12 | registered rule | 24.7 | |
| **A** rate test | largest of 12 | at most 4 events in 3.3 h, and gain | 24.7 | no, much harder |
| **B** quantile | second largest of 24 | at most 6 events, and gain | 38.6 | no |
| **C** pooled days | level 1/13 of all earlier days | at most 3 events in 2.6 h, and gain | 24.7 | no on alarms; **yes on gain** |
| **D** by mode | standing and moving apart | at most 5 events, and gain | 24.7 | no |
| **E** sequential | largest of 12 | looks after 3, 5, 8 pairs | up to 39.5 | no |
| **F** paired | largest of 12 | under 3 per hour more than the simple limits, and gain | 24.7 | **yes for a loud detector** if the simple limits are loud too |
| **G1** all other days | level 1/13 of the 108 recordings of the nine other days | at most 14 events in 3.3 h, and gain | 24.7 | no on alarms; **yes on gain** |
| **G1-16** | same | at most 16 events (count from the review, not from our rule) | 24.7 | as G1 |
| **G2** | largest of the 108 | at most 1 event, and gain | 24.7 | no |

- The limits come from use: 6 per hour is one false alarm in ten minutes, 12 is one in five. They are the plan's own numbers, not fitted to the detector.
- A to E count *against* the detector: they pass only if 12 per hour is ruled out at 5 percent. The registered rule never had that guarantee.
- Ten days at 20 recordings mean 200 recordings, 50 power cycles and 10 battery changes; B 320, 80 and 20; E up to 320, 80 and 16. Setup, restart and battery times are assumptions.

### 3. Operating characteristics

Probability to accept by true false-alarm rate, at a gain of 0.10. Bad by a **constant** added to all scores; round 2 ([all scenarios and the gain axis](results/round2/operating_characteristics.csv)). Round 1 differs
by at most 0.08 at 4 and 12 per hour, about what the choice of worlds explains; its values are in [operating_characteristics.csv](results/operating_characteristics.csv).

| Restart / day sd | Design | 1 | 2 | 4 | 6 | 8 | 12 | 18 | 24 |
|---|---|---|---|---|---|---|---|---|---|
| 0 / 0 | R | 0.99 | 0.98 | 0.81 | 0.52 | 0.31 | 0.10 | 0.02 | 0.01 |
|  | A | 0.75 | 0.33 | 0.06 | 0.02 | 0.01 | 0.00 | 0.00 | 0.00 |
|  | B | 0.85 | 0.43 | 0.07 | 0.01 | 0.00 | 0.00 | 0.00 | 0.00 |
|  | C | 0.71 | 0.35 | 0.08 | 0.02 | 0.01 | 0.00 | 0.00 | 0.00 |
|  | D | 0.74 | 0.33 | 0.04 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
|  | E | 0.91 | 0.49 | 0.07 | 0.01 | 0.00 | 0.00 | 0.00 | 0.00 |
|  | F | 0.96 | 0.90 | 0.62 | 0.34 | 0.18 | 0.04 | 0.01 | 0.00 |
|  | G1 | 1.00 | 0.96 | 0.69 | 0.27 | 0.16 | 0.02 | 0.00 | 0.00 |
|  | G1-16 | 1.00 | 0.98 | 0.79 | 0.42 | 0.28 | 0.05 | 0.01 | 0.01 |
|  | G2 | 0.31 | 0.12 | 0.05 | 0.04 | 0.02 | 0.01 | 0.01 | 0.00 |
| 0.25 / 0.25 | R | 0.94 | 0.91 | 0.81 | 0.69 | 0.57 | 0.39 | 0.21 | 0.11 |
|  | A | 0.80 | 0.59 | 0.32 | 0.19 | 0.11 | 0.04 | 0.01 | 0.00 |
|  | B | 0.85 | 0.65 | 0.35 | 0.18 | 0.10 | 0.03 | 0.01 | 0.00 |
|  | C | 0.75 | 0.50 | 0.26 | 0.14 | 0.09 | 0.04 | 0.02 | 0.01 |
|  | D | 0.78 | 0.58 | 0.31 | 0.17 | 0.10 | 0.04 | 0.01 | 0.00 |
|  | E | 0.90 | 0.71 | 0.39 | 0.20 | 0.11 | 0.03 | 0.01 | 0.00 |
|  | F | 0.75 | 0.73 | 0.60 | 0.45 | 0.30 | 0.13 | 0.04 | 0.02 |
|  | G1 | 0.99 | 0.93 | 0.71 | 0.43 | 0.20 | 0.03 | 0.00 | 0.00 |
|  | G1-16 | 0.99 | 0.95 | 0.78 | 0.53 | 0.30 | 0.06 | 0.01 | 0.00 |
|  | G2 | 0.36 | 0.16 | 0.06 | 0.03 | 0.02 | 0.01 | 0.00 | 0.00 |

**Both kinds of bad, and other meanings of good.** Ranges are over the four scenarios; the last column but two keeps the constant that gives 4 per hour and raises the day sd until the design reaches 12 per hour on average
([bad_by_day_spread.csv](results/round2/bad_by_day_spread.csv), also 8, 18 and 24).

| | Rejects good, 4 per hour (bar 0.20) | Accepts 12 per hour, constant (bar 0.05) | Accepts 12 per hour, from day spread (bar 0.05) | Accepts 1 per hour | Accepts 2 per hour |
|---|---|---|---|---|---|
| R | 0.17 to 0.21 | 0.10 to 0.42 | 0.32 [0.24, 0.40] | 0.94 to 0.99 | 0.91 to 0.98 |
| A | 0.68 to 0.94 | 0.00 to 0.04 | 0.01 [0.00, 0.03] | 0.75 to 0.80 | 0.33 to 0.59 |
| B | 0.65 to 0.93 | 0.00 to 0.03 | 0.01 [0.00, 0.02] | 0.84 to 0.85 | 0.43 to 0.65 |
| C | 0.74 to 0.92 | 0.00 to 0.04 | 0.10 [0.07, 0.12] | 0.71 to 0.75 | 0.35 to 0.50 |
| D | 0.69 to 0.96 | 0.00 to 0.04 | 0.00 [0.00, 0.01] | 0.74 to 0.78 | 0.33 to 0.58 |
| E | 0.61 to 0.93 | 0.00 to 0.03 | 0.01 [0.00, 0.02] | 0.90 to 0.91 | 0.49 to 0.71 |
| F | 0.37 to 0.46 | 0.04 to 0.16 | 0.10 [0.06, 0.14] | 0.75 to 0.96 | 0.73 to 0.90 |
| G1 | 0.28 to 0.31 | 0.01 to 0.03 | 0.18 [0.15, 0.23] | 0.99 to 1.00 | 0.93 to 0.96 |
| G1-16 | 0.21 to 0.22 | 0.03 to 0.06 | 0.26 [0.21, 0.32] | 0.99 to 1.00 | 0.95 to 0.98 |
| G2 | 0.94 to 0.95 | 0.01 to 0.01 | 0.02 [0.01, 0.04] | 0.29 to 0.36 | 0.12 to 0.16 |

- **No design meets the bar**, not even against a constant alone ([adequacy.csv](results/round2/adequacy.csv)). G1 misses it with its false rejection and its gain test.
- **We expected no design to stop the second kind. That was wrong**: A, B, D, E and G2 do, because they accept hardly anything.
- G1 needs a larger day sd (0.47) than R (0.20) to become this bad: with thresholds from many days, the same differences between days do less harm. It is then harder to notice.
- For G1-16 the review first found 0.78 to 0.86 at 4 per hour and 0.01 to 0.04 at 12, and corrected this to 0.78, 0.04 to 0.07, and 0.30 at 12 from day spread. We find 0.78 to 0.79, 0.03 to 0.06 and 0.26 [0.21, 0.32]. A campaign of G uses 200 recordings, the whole test pool of a round 1 world; round 2 worlds have 1000. This also replaces the values of C from round 1.
- Judged per detector instead of for the average detector, G1 gives 0.29 to 0.33 and 0.00 to 0.02.
- **The gain test of G and C is not valid.** All days share nearly the same thresholds, so their gains are not independent. A detector without gain passes that test alone in 0.18 to 0.31 (G1), 0.33 to 0.41 (G2) and 0.17 to 0.26 (C), not 0.05. It would have to be replaced before use.

**With more days** and the count set for the scenario ([leave_one_out_days.csv](results/round2/leave_one_out_days.csv), alarms only), G1 gives:

| Days | Robot hours | Rejects 4 per hour | Accepts 12, constant | Accepts 12, day spread |
|---|---|---|---|---|
| 10 | 25 | 0.18 to 0.25 | 0.03 to 0.07 | 0.18 to 0.30 |
| 16 | 39 | 0.12 to 0.19 | 0.04 to 0.07 | 0.18 to 0.29 |
| 24 | 59 | 0.08 to 0.12 | 0.04 to 0.06 | 0.19 to 0.30 |
| 40 | 99 | 0.05 to 0.10 | 0.04 to 0.09 | 0.15 to 0.23 |

More days hardly help against the second kind when only the total is counted. That needs a rule about loud days: to meet, with 95 percent, a kind of day that comes once in ten, takes 29 days (arithmetic).

**Do designs with R's thresholds fail only because the counts guard against the worst scenario?** No. With the scenario *known* and false acceptance at 0.05, a good detector is still rejected this often
([tradeoff.csv](results/tradeoff.csv), false-alarm criterion alone):

| Pairs | Robot hours | 0 / 0 | restart 0.25 | day 0.25 | both |
|---|---|---|---|---|---|
| 5 | 25 | 0.37 / 0.33 | 0.50 / 0.45 | 0.62 / 0.65 | 0.63 / 0.68 |
| 8 | 39 | 0.17 / 0.13 | 0.32 / 0.28 | 0.50 / 0.54 | 0.52 / 0.54 |
| 12 | 59 | 0.06 / 0.03 | 0.18 / 0.16 | 0.40 / 0.43 | 0.43 / 0.40 |
| 20 | 99 | 0.00 | 0.06 / 0.05 | 0.28 / 0.29 | 0.30 / 0.31 |
| 30 | 148 | 0.00 | 0.01 | 0.20 / 0.19 | 0.21 / 0.21 |
| 40 | 197 | 0.00 | 0.00 | 0.13 / 0.13 | 0.14 / 0.14 |

The 40, 60 and 150 hours on the first page are read from this table, 16 to 24 days for G1 from the one before. They assume that the spread is known, so they are lower bounds. With five pairs, the smallest limit a detector at 4 per
hour can be shown to meet is about 30 per hour, one false alarm in two minutes ([testable_limit.csv](results/testable_limit.csv)). That is of no use to an operator.

**If calibration shifts between days** the table above hides it, because it fixes the true rate. What the shift does is raise the rate ([own_state.csv](results/own_state.csv)):

| Restart / day sd, shift | Rate with R's threshold | "Keep" | Rate with C's threshold |
|---|---|---|---|
| 0 / 0 | 6.3 / 5.7 | 0.50 / 0.58 | 5.5 / 4.8 |
| 0.25 / 0 | 11 / 12 | 0.21 / 0.17 | 6.6 / 6.5 |
| 0.25 / 0.25 | 25 / 27 | 0.07 / 0.06 | 9.7 / 9.7 |
| 0.25 / 0.25, all test days 19 percent higher | 54 / 58 | 0.00 | 26 / 27 |

So January would very likely notice a calibration that does not transfer. Thresholds pooled over days are the better *calibration* if days differ.

The detector as it is, by day sd, without shift ([as_it_is.csv](results/round2/as_it_is.csv)): false alarms per hour, then detection and gain over the simple limits:

| Threshold | 0 | 0.25 | 0.5 | 1.5 | Detection at 0 | Gain at 0 |
|---|---|---|---|---|---|---|
| largest of 12 of one day (R) | 5.7 | 24 | 65 | 89 | 0.44 | 0.26 |
| 1/13 of all other days (G1) | 5.7 | 8.2 | 17 | 30 | 0.47 | 0.27 |
| largest of all other days (G2) | 0.7 | 0.8 | 2.3 | 14 | 0.35 | 0.22 |

G2 buys few false alarms with a fifth of the detection. At a day sd of 1.5 it makes 14 per hour and still passes its test in 0.13 (0.33 in the review, at up to 4 events). A threshold between G1 and G2 could give about 2 per hour, a rate that G1's test accepts in 0.93 to 0.96. That is a different candidate and was not studied.

**The gain is testable.** With "higher in every pair", as registered, a useless detector passes this criterion in 0.04 and one with a gain of 0.10 in 0.95 to 0.97; at a day sd of 0.5 in 0.08 and 0.68. The t test is
more powerful (0.99) but passes a useless one in 0.06 to 0.07, and in 0.13 at a day sd of 0.5. For C and G see above.
The gain compares each detector at its own limits, so it says nothing about equal false-alarm rates.

### 4. If the simulator is wrong

- **Other generators** ([other_generators.csv](results/other_generators.csv)): normal or heavy-tailed scores, 1 to 2.5 events per alarm, half or twice the spread. For the good detector A, B, C and E reject in 0.54 to 0.97, F in 0.30 to 0.70, R in 0.15 to 0.30; R accepts the bad
  one in 0.01 to 0.23. G1 and G2 were not run on them. For the others the conclusion does not hang on the robot simulator. It does hang on rates near 4 and 12 and on independent recordings within a restart.
- **The 11 real recordings.** Their files stay closed. Only published aggregates were used, and those were known beforehand. Over 160 ways to split the calibration recordings, 1 (median), 5 (90 percent) and 8 (most) of 11 recordings alarmed. Simulated worlds come
  within 1 of all three in 0.35 of cases without session or day effects, 0.12 at a day or session-and-day sd of 0.25, 0.07 at a day sd of 0.5 ([published_splits.csv](results/published_splits.csv)). This leans towards small
  effects but excludes none. With the original calibration 0 of 11 alarmed, but they hold only 70 s of recording (0.0195 h), which fits 4 and 12 per hour alike.
- One day of tests cannot show how much days differ. That is the gap January can fill.

- **Why fewer test recordings exceeded the threshold than expected** ([exceedance.csv](results/round2/exceedance.csv)). Share of test recordings above the largest of 12 threshold recordings, against the same share when both come from the same
  recordings: 0.061 / 0.070 in the first bank, 0.067 / 0.068 in the second, 0.064 / 0.071 in the third. The third showed it again (3 standard errors), so it was tested on 1200 new worlds: 0.069 / 0.071 in 200, and 0.0705 / 0.0709 in 1000 (difference -0.0004, standard error 0.0007).
  **It was chance.** The score of a recording does not depend on the order of scoring. It makes "the detector as it is" slightly too quiet in the first and third bank; the curves do not depend on it, because they fix the true rate.
  The share is 0.071 and not 1/13 = 0.077 because many largest scores are tied.

### 5. What ten days in January could conclude

| | |
|---|---|
| Can | more faults found than by the simple limits; a calibration that fails badly; the spread between restarts and days. Ten days give a sd to within a factor of about 0.7 to 1.8 (chi-square, 9 degrees of freedom, best case) |
| Cannot | that the rate is under 12 per hour, or under 6; that calibration transfers; anything about real faults, as they are injected into software copies |

Weaknesses of the recommendation: no positive verdict in January; the follow-up may be unaffordable if days differ; ten days are eight more than authorised, and Stage 1 alone gives no value for the day spread; a rate estimate can be misread as a pass, so it must always carry its interval; and
the follow-up needs its own registration, *before* its data, with January's data used only to size it and to calibrate.

Not studied: longer recordings. A 60 s recording costs about 5 minutes, so longer ones could give more test time per robot hour. How alarms cluster in a longer recording is unknown.

### Limits

- Detectors are made bad by a constant or by day spread. Other ways, such as one bad joint or one gait, were not studied.
- Day and restart effects are assumed normal, and equal for all detector components. Test recordings of a simulated world are reused between campaigns.
- In the third bank the last 89 of 1000 test recordings of a world are the same simulated robots as the first recordings of the next world, scored by another detector. A G campaign draws 200 of 1000 without repeats, which makes the spread of its total up to about a tenth too small.
- D counts an alarm that crosses from standing to moving twice, and has two thresholds, each at the full level. That makes its own rate about twice as high (12 per hour).
- In the second bank the part with other generators is not a replication: those worlds are the same.

### Reproduce

```bash
cmake -S standalone -B build -G Ninja && cmake --build build
R=build/benchmark/phm_redesign; mkdir -p cache out
$R worlds --cache cache --worlds 60 --threads 4      # 30 CPU seconds per world, resumable
for m in why compare robustness tradeoff; do $R $m --cache cache --out out --threads 4; done
$R splits --out out --threads 4
# second bank: add --first 1000 to every command but the last
for m in large exceed second operational; do $R $m --cache cache --out out --threads 4; done   # round 2, about 1 h on 4 threads
```
