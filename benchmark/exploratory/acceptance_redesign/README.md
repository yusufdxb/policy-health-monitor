# Exploratory: should January have a different pass/fail test?

**A proposal for the owner. Nothing is decided and nothing is replaced.** The registered plan ([JANUARY_VALIDATION.md](../../../docs/JANUARY_VALIDATION.md)), its amendments,
thresholds and results are unchanged. Everything below is simulated unless it says otherwise. Criteria were [fixed and committed](PROTOCOL.md) before the runs.

## One page

**No pass/fail test we tried is good enough in the hours January has.** We compared the registered rule and six alternatives. A useful test should wrongly pass a bad detector (12 false
alarms per hour, or no better than simple limits) at most 1 time in 20, and wrongly fail a good one (4 per hour, clearly better) at most 1 time in 5. None does both.

**Why.** Ten days of testing contain only 3.3 hours of walking that count. In that time a detector with 4 false alarms per hour gives about 13, and one with 12 about 39. That
would be easy to tell apart if alarms came evenly. They come in bursts, and one unlucky threshold makes a whole day loud. If days and restarts differ moderately, 9 of 10 campaigns with a
good detector show something between 0.3 and 14 per hour, and with a bad one between 2 and 38.

**Why the registered rule turns down a working detector.** Mostly because the simulated detector really makes about 6 false alarms per hour, and 6 is the limit. A detector
that sits on the limit passes about half the time under any rule. It sits there because its threshold is the largest of 12 recordings, and because one bad recording often gives more than one alarm. With 48
recordings it would make 1.5 to 1.8 per hour and nearly always pass. For a detector at 4 per hour the rule is wrong about 1 time in 5.

The registered rule is also **easier to pass than it looks**: a detector with 12 false alarms per hour gets through in 8 to 11 of 100 campaigns if days are alike, and in about 36 of 100 if they differ moderately.

**Recommendation: use January to measure, not to pass or fail.** Same robot, same ten days, same 25 hours. January would then report:

1. whether the detector finds more faults than the simple limits. This *can* be tested: a real gain of 0.10 is found in about 95 of 100 campaigns if days differ no more than moderately;
2. the false-alarm rate as an estimate with its uncertainty, without "keep" or "pass";
3. how much days and restarts really differ. That number decides how large a real test must be, and nobody has it yet;
4. a warning if the detector is far too loud. January can find a very bad calibration. It cannot certify a good one.

The real pass/fail test comes afterwards, sized with those numbers: about 40 robot hours if days and restarts are alike, about 60 if only restarts differ, about 150 if days differ moderately.

This is **not a relaxed test**. It gives up the positive verdict, because January cannot support one. Until you decide, the registered plan stands and only stage 1 is authorised.

**Your decision:** (a) January as a measurement, as above; (b) keep the registered rule, knowing its error rates; or (c) pay for a real test, 40 to 150 robot hours. We recommend (a), then (c).

---

## Details

"0.45 / 0.47" means first / second bank of 60 simulated worlds. The second was added after seeing the first (see [PROTOCOL.md](PROTOCOL.md)). Brackets are 95 percent intervals over worlds.
Monte Carlo standard errors are at most 0.008 for the designs.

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

- The limits come from use: 6 per hour is one false alarm in ten minutes, 12 is one in five. They are the plan's own numbers, not fitted to the detector.
- A to E count *against* the detector: they pass only if 12 per hour is ruled out at 5 percent. The registered rule never had that guarantee.
- Ten days at 20 recordings mean 200 recordings, 50 power cycles and 10 battery changes; B 320, 80 and 20; E up to 320, 80 and 16. Setup, restart and battery times are assumptions.

### 3. Operating characteristics

Probability to accept by true false-alarm rate, at a gain of 0.10 (first bank; every scenario and the gain axis in [operating_characteristics.csv](results/operating_characteristics.csv)):

| Restart / day sd | Design | 1 | 2 | 4 | 6 | 8 | 12 | 18 | 24 |
|---|---|---|---|---|---|---|---|---|---|
| 0 / 0 | R | 0.97 | 0.95 | 0.78 | 0.53 | 0.30 | 0.11 | 0.03 | 0.01 |
| | A | 0.75 | 0.38 | 0.09 | 0.02 | 0.01 | 0.00 | 0.00 | 0.00 |
| | B | 0.89 | 0.58 | 0.15 | 0.03 | 0.00 | 0.00 | 0.00 | 0.00 |
| | C | 0.73 | 0.41 | 0.12 | 0.02 | 0.01 | 0.00 | 0.00 | 0.00 |
| | D | 0.82 | 0.49 | 0.10 | 0.02 | 0.00 | 0.00 | 0.00 | 0.00 |
| | E | 0.92 | 0.59 | 0.12 | 0.03 | 0.00 | 0.00 | 0.00 | 0.00 |
| | F | 0.92 | 0.83 | 0.59 | 0.34 | 0.17 | 0.04 | 0.01 | 0.00 |
| 0.25 / 0.25 | R | 0.95 | 0.91 | 0.79 | 0.67 | 0.56 | 0.36 | 0.17 | 0.08 |
| | A | 0.78 | 0.58 | 0.31 | 0.16 | 0.09 | 0.03 | 0.01 | 0.00 |
| | B | 0.87 | 0.68 | 0.38 | 0.21 | 0.11 | 0.03 | 0.01 | 0.00 |
| | C | 0.74 | 0.48 | 0.23 | 0.12 | 0.07 | 0.03 | 0.01 | 0.00 |
| | D | 0.82 | 0.64 | 0.37 | 0.21 | 0.12 | 0.04 | 0.01 | 0.00 |
| | E | 0.91 | 0.72 | 0.40 | 0.20 | 0.10 | 0.03 | 0.00 | 0.00 |
| | F | 0.73 | 0.67 | 0.54 | 0.36 | 0.25 | 0.11 | 0.03 | 0.01 |

The bar was 0.80 or more at 4 and 0.05 or less at 12, in four scenarios, with the interval over worlds inside it. **No design meets it in either bank** ([adequacy.csv](results/adequacy.csv)).
At a day sd of 0.5, which was not used to set the counts, even A accepts a bad detector in 0.26 and R in 0.57.

**Is that only because the counts guard against the worst scenario?** No. With the scenario *known* and false acceptance at 0.05, a good detector is still rejected this often
([tradeoff.csv](results/tradeoff.csv), false-alarm criterion alone):

| Pairs | Robot hours | 0 / 0 | restart 0.25 | day 0.25 | both |
|---|---|---|---|---|---|
| 5 | 25 | 0.37 / 0.33 | 0.50 / 0.45 | 0.62 / 0.65 | 0.63 / 0.68 |
| 8 | 39 | 0.17 / 0.13 | 0.32 / 0.28 | 0.50 / 0.54 | 0.52 / 0.54 |
| 12 | 59 | 0.06 / 0.03 | 0.18 / 0.16 | 0.40 / 0.43 | 0.43 / 0.40 |
| 20 | 99 | 0.00 | 0.06 / 0.05 | 0.28 / 0.29 | 0.30 / 0.31 |
| 30 | 148 | 0.00 | 0.01 | 0.20 / 0.19 | 0.21 / 0.21 |
| 40 | 197 | 0.00 | 0.00 | 0.13 / 0.13 | 0.14 / 0.14 |

The sizes on the first page are read from this table. They assume that the spread is known, so they are lower bounds. With five pairs, the smallest limit a detector at 4 per
hour can be shown to meet is about 30 per hour, one false alarm in two minutes ([testable_limit.csv](results/testable_limit.csv)). That is of no use to an operator.

**If calibration shifts between days** the table above hides it, because it fixes the true rate. What the shift does is raise the rate ([own_state.csv](results/own_state.csv)):

| Restart / day sd, shift | Rate with R's threshold | "Keep" | Rate with C's threshold |
|---|---|---|---|
| 0 / 0 | 6.3 / 5.7 | 0.50 / 0.58 | 5.5 / 4.8 |
| 0.25 / 0 | 11 / 12 | 0.21 / 0.17 | 6.6 / 6.5 |
| 0.25 / 0.25 | 25 / 27 | 0.07 / 0.06 | 9.7 / 9.7 |
| 0.25 / 0.25, all test days 19 percent higher | 54 / 58 | 0.00 | 26 / 27 |

So January would very likely notice a calibration that does not transfer. Thresholds pooled over days are the better *calibration* if days differ. That is one more reason to collect many days.

**The gain is testable.** With "higher in every pair", as registered, a useless detector passes this criterion in 0.04 and one with a gain of 0.10 in 0.95 to 0.97; at a day sd of 0.5 in 0.08 and 0.68. The t test is
more powerful (0.99) but passes a useless one in 0.06 to 0.07, and in 0.13 at a day sd of 0.5. C's version is not valid for detectors in general: it follows one detector, and accepts in about 0.4 when the average gain is zero.
The gain compares each detector at its own limits, so it says nothing about equal false-alarm rates.

### 4. If the simulator is wrong

- **Other generators** ([other_generators.csv](results/other_generators.csv)): normal or heavy-tailed scores, 1 to 2.5 events per alarm, half or twice the spread. For the good detector A, B, C and E reject in 0.54 to 0.97, F in 0.30 to 0.70, R in 0.15 to 0.30; R accepts the bad
  one in 0.01 to 0.23. The conclusion does not hang on the robot simulator. It does hang on rates near 4 and 12 and on independent recordings within a restart.
- **The 11 real recordings.** Their files stay closed. Only published aggregates were used, and those were known beforehand. Over 160 ways to split the calibration recordings, 1 (median), 5 (90 percent) and 8 (most) of 11 recordings alarmed. Simulated worlds come
  within 1 of all three in 0.35 of cases without session or day effects, 0.12 at a day or session-and-day sd of 0.25, 0.07 at a day sd of 0.5 ([published_splits.csv](results/published_splits.csv)). This leans towards small
  effects but excludes none. With the original calibration 0 of 11 alarmed, but they hold only 70 s of walking (0.0195 h), which fits 4 and 12 per hour alike.
- One day of tests cannot show how much days differ. That is the gap January can fill.

### 5. What January could conclude

| | |
|---|---|
| Can | more faults found than by the simple limits; a calibration that fails badly; the spread between restarts and days. Ten days give a sd to within a factor of about 0.7 to 1.8 (chi-square, 9 degrees of freedom, best case) |
| Cannot | that the rate is under 12 per hour, or under 6; that calibration transfers; anything about real faults, as they are injected into software copies |

Weaknesses of the recommendation: no positive verdict in January; the follow-up may be unaffordable if days differ; a rate estimate can be misread as a pass, so it must always carry its interval; and
the follow-up needs its own registration, *before* its data, with January's data used only to size it and to calibrate.

Not studied: longer recordings. A 60 s recording costs about 5 minutes, so longer ones could give more walking per robot hour. How alarms cluster in a longer walk is unknown.

### Limits

- A true rate is imposed by adding one constant to all scores. Real detectors may be bad in other ways.
- Day and restart effects are assumed normal, and equal for all detector components. Test recordings of a simulated world are reused between campaigns.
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
```
