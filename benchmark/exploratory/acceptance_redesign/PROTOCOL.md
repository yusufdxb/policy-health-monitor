# Exploratory: a different pass/fail test for January? Comparison criteria

**Exploratory and a proposal only.** The registered protocol ([JANUARY_VALIDATION.md](../../../docs/JANUARY_VALIDATION.md)), its amendments,
thresholds and results stay as they are. Nothing here replaces the primary criteria unless the owner decides so. Only stage 1 is
authorised, for preparation. This file is committed before the comparison is run.

## Known beforehand

- The earlier studies on the same simulator ([calibration_sample_size](../calibration_sample_size/README.md)): the registered rule
  rejects a good detector (4 false alarms per hour, gain 0.10) in about 0.2 of campaigns, 12 threshold recordings give the simulated detector about 8 per
  hour, and a t bound over five pairs accepts a rate of 12 per hour in 0.23.
- The published aggregates of the 11 test recordings of 2026-10-20. **The files stay closed**; only those aggregates are used here.

## Truth

The object under test is the detector together with the way it gets its thresholds.

- *lambda*: long-run false-alarm events per hour, merged within 1 s, on days that did not calibrate.
- *delta*: long-run mean detection minus that of the simple limits.

**Limits from use, not from the detector.** PHM is advisory: every alarm costs the operator a look. A recording day holds about 20 minutes of policy time. 6 per
hour is 2 false alarms in such a day, one in ten minutes; 12 per hour is 4, one in five minutes. The registered plan calls the
first acceptable and the second a reason to abandon. Both are kept. Whether they are the right numbers is the owner's question, not one
that data can answer.

- **Bad**: lambda of 12 or more, or delta of 0 or less. Accepting it is a *false acceptance*.
- **Good**: lambda of 4 or less and delta of 0.10 or more. Not accepting it is a *false rejection*.
- Between them neither verdict is counted as an error, but every curve shows the whole range.

## Part 1: why the registered rule rejects

The simulated detector as it is, five pairs without any shift, the registered stops and decision, existing detectors silent and included. One thing
removed at a time, everything else unchanged; the detector's own rate is reported next to each, because some removals change it:

1. *variance of the threshold*: every day gets the threshold with the exact nominal level 1/13 of its world;
2. *few recordings*: 48 threshold recordings, and the other way round 1 and 2;
3. *few hours*: the decision sees each transfer's true rate for its threshold instead of a count in 0.33 h;
4. *clustering in a recording*: one event per alarmed recording;
5. *clustering by day*: every test recording gets a threshold of its own instead of one per transfer;
6. *conjunction*: each criterion alone, and all but one.

## Part 2: designs

All use the frozen detectors. Days have 8 fitting recordings and 20 test recordings of 60 s unless stated. "Gain" is a one-sided 5 percent t test over pairs or days that delta
is above 0, except in R.

| | Threshold | Accept if | Test data |
|---|---|---|---|
| **R** registered | largest of 12, 3 restarts | the registered rule | 5 pairs |
| **A** rate test | as R | events at or under a critical count, and gain | 5 pairs |
| **B** quantile | second largest of 24, 6 restarts | as A | 5 pairs |
| **C** pooled days | level 1/13 of the threshold recordings of all earlier days, from day 3 on | as A | 10 days, 8 tested |
| **D** by mode | largest of 12 while standing, and while moving | as A | 5 pairs |
| **E** sequential | as R | as A at looks after 3, 5 and 8 pairs, error split 0.01, 0.015, 0.025; stop to reject above 12 per hour | up to 8 pairs |
| **F** paired | as R | candidate minus simple limits: 95 percent t bound under 3 per hour, and gain | 5 pairs |

- **Critical counts** of A to E: the largest count for which a detector at lambda 12 is accepted with probability at most 0.05 in the worst of four
  scenarios, sd of log2 score for restart / day: 0/0, 0.25/0, 0/0.25, 0.25/0.25. They are set on one half of the simulated worlds and evaluated on the other.
- **Margin of F**: 3 per hour, one more false alarm in a recording day than the simple limits. The rate of the simple limits is held at 6, and at
  12 to show what a paired test cannot see.

## Part 3: operating characteristics

- lambda 1, 2, 3, 4, 6, 8, 10, 12, 15, 18, 24 at delta 0.10; delta -0.05, 0, 0.02, 0.05, 0.10, 0.15, 0.20 at lambda 4. A lambda is reached by one constant on
  the log2 score, a delta by moving the mean gain.
- Scenarios: restart / day sd 0/0, 0.25/0, 0/0.25, 0.25/0.25, 0.5/0, 0/0.5, and a **shift**: +0.25 on every test day, on top of 0.25/0.25. With a recording sd near 0.25 an
  sd of 0.25 is a correlation of 0.5 within a restart or day. Three days of data cannot fix these values.
- 4000 campaigns per cell, Monte Carlo standard error at most 0.008. At the good and at the bad point also a 95 percent interval over worlds.
- **Own state**: lambda, delta and acceptance of the simulated detector as each design would run it, nothing adjusted.
- Cost: 4.9 minutes per recording, 30 per day of setup, 5 per restart beyond 3, 10 per battery change, one per 12 recordings after the first 12. The last
  three are assumptions.
- **Testable limit**: for 3, 5, 8, 12 and 20 pairs, the smallest limit that a test like A can show at 0.05 for a detector at lambda 4 with probability 0.8.

## Part 4: if the simulator is wrong

- Other generators with the same critical counts: normal and heavy-tailed (GEV 0.2) log scores, 1, 1.3 and 2.5 events per alarmed recording, recording sd 0.15 and 0.5.
- The published split sensitivity of the 11 recordings (alarmed 0 to 8, median 1, 90 percent 5) against development-shaped worlds with restart and day sd from 0 to 1:
  which values can produce it. This says which part of the scenario range is plausible, no more.

## What counts as adequate, fixed now

A design is **adequate** if, in the first four scenarios, false acceptance is at most 0.05 at lambda 12 and at delta 0, and false rejection at most 0.20 at lambda 4, delta 0.10.
The upper end of the interval over worlds decides. Among adequate designs the one with the fewest robot hours is recommended. If none is adequate this is said, with
what January can do instead. A design that is easier to pass than the registered rule is named as such, with the reason.

## Added after the first results, before the README

The runs above were made once, with 60 worlds, and none was discarded. Their results stay the primary ones. After seeing them:

- **A second bank** of 60 worlds with other seeds, all studies repeated. Reason: in the first bank a test recording exceeds the largest of 12 in 0.061, where
  exchanging the roles of the recordings gives 0.078 and drawing both from the same recordings 0.070. (The nominal 1/13 = 0.077 is not reached because 0.39 of the largest scores are tied.) Nothing in the code or the seeds explains the
  difference; it lowers the detector's own rate, so it is checked on new worlds.
- **A trade-off table**: the false rejection when the count is set for a false acceptance of 0.05 in each scenario *as if the scenario were known*, the reverse,
  and up to 40 pairs. Reason: the counts of A to E protect against the worst of four scenarios, which could by itself explain that no design is adequate.

## Second round, after the statistical review. Written before it is run

**Not blind.** The review of the first round reports, from its own simulation on both banks: thresholds from the nine other days at level 1/13, passing at up to
16 events, accept a detector at 4 per hour in 0.78 to 0.86 and one at 12 in 0.01 to 0.04; the largest of the 108 brings the rate to about 1 per hour, with less detection and gain;
and with a day sd of 1.5 (true rate 14) it still passes in 0.33 at up to 4 events.

### Design G: leave one day out

Ten days as in R, no extra robot time. The threshold for day d comes from the 108 threshold recordings of the nine other days, day d is tested with all 20 recordings, all ten days are tested.

- **G1**: level 1/13, the 101st smallest of 108, as in the registered secondary analysis. **G2**: the largest of 108.
- Accept if the total is at most the critical count and the gain test passes, one-sided 5 percent t test over the ten days.
- The critical count comes from the same rule as for A to E: false acceptance at most 0.05 at 12 per hour in the worst of the four scenarios, set on half the worlds, judged on the other.
  The count of 16 from the review is shown next to it as **G1-16** and marked as not chosen by this rule.

### Dependence

- Every day is a test day and also a threshold day for nine others. Its day effect, restart effects and recordings are drawn **once per campaign** and used in both roles, so a loud day
  raises its own count and lowers the counts of the others.
- One detector per campaign, fitted once. In the registered analysis the fits of two test days share eight of nine days, so one fit is nearer to it than ten independent ones.
- **A campaign uses 200 recordings, which was the whole test pool of a world.** Campaigns of one world would then differ only in their order, and the spread of the total would be too small. This also affects C in the
  first round (160 of 200). So a **third bank** is made: 80 new worlds with 1000 test recordings each, 40 to set counts and 40 to judge. *All* designs are run again on it.

### Truth for designs that follow one detector (C, G)

- *Average*: one constant for all worlds, so the average detector has the stated rate; single detectors lie above and below. As in the first round.
- *Per detector*: each world gets its own constant, and its own mean gain is moved to delta. A campaign of C or G judges one detector, so this is the question it answers.

Critical counts use *average*, the harder one. False acceptance for lambda and false rejection must meet the bar under **both**. For delta 0 only *per detector* counts: on average zero gain, some detectors do have a gain, and accepting those is no error.

### Two kinds of bad detector

1. **Constant**: as before, every score raised by one constant.
2. **Day spread**: the constant that gives 4 per hour without any effects stays, and the day sd is raised until the long-run rate *of that design* is 8, 12, 18 or 24. For every design,
   acceptance and the day sd needed. If a rate is not reached at an sd of 4 this is said.

Also the detector as it is, at day sd 0, 0.25, 0.5, 1, 1.5, 2: rate, detection, gain, acceptance.

The bar of the first round used kind 1 only and stays as it is. A design that meets it is called **adequate against a constant shift**. It is called adequate without
qualification only if it also keeps acceptance at 0.05 or less at 12 per hour of kind 2. Expected beforehand: none does, because a detector that is loud on one day in ten shows no loud day in ten with probability 0.35.

### Also

- Tradeoff with the scenario known, for G1 at 10, 16, 24 and 40 days, and the acceptance of kind 2 at the same count.
- A good detector at 1, 2 and 4 per hour for every design. The bar stays at 4.
- 0.061 against 0.070: share of test recordings above the largest of 12, for all three banks, against the share when both are drawn from the same recordings; difference with its standard error over worlds.
- Settings: 4000 campaigns per cell, intervals over worlds from 200 resamples of 500 campaigns, seeds in the code.
- **Added during the run:** the third bank shows the same difference again (0.0641 against 0.0706, 3 standard errors), so "chance" is not simply assumed. Before looking further: 200 new worlds, used for this question only,
  peaks only, same comparison, reported whatever it shows. The code draws both groups in the same way, from consecutive seeds.
- **Added after the fourth bank** (0.0687 against 0.0708, difference -0.0021, standard error 0.0017): all four differences have the same sign, and together they are 4 standard errors from zero. One more bank of 1000 new worlds decides, whatever it shows. No further one follows.

## Added after the owner's decision of 2026-12-22

Missed faults and time to detection by false-alarm level, for [OPERATIONAL_TRADEOFF.md](OPERATIONAL_TRADEOFF.md), from the stored worlds of the third bank. Descriptive: no criterion, no design and no result above depends on it.
