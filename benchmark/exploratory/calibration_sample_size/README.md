# Exploratory: how many walks must set the limit, and what stage 1 can show

**Exploratory. The frozen candidate, the published results and the January plan are unchanged.** Rules first:
[PROTOCOL.md](PROTOCOL.md) (commit 5b515ea, one amendment before scoring), code before scoring (1e59f56). The
2026-10-20 recordings were not read. Recorded, synthetic and calculated numbers are kept apart. All faults
are injected in software.

## Stage 1 verdict

**As frozen, stage 1 cannot tell a day effect from a power-cycle effect.** All 12 walks that set a day's
limit come from one power cycle, so whatever is particular to that cycle looks like the day.

Probability that stage 1 stops on false alarms (`stage1_stop.csv`, synthetic, 10000 stages per case). Effects
are sd in log2 of the score; 0.25 is about the spread between single recordings (0.25 synthetic, 0.20 [0.11, 0.76]
for the four recorded walks):

| Power-cycle sd | No day effect | Day effect, scale 0.5 | Day effect, location 0.5 |
|---|---|---|---|
| 0 | 0.09 | 0.54 | 0.89 |
| 0.25 | 0.40 | 0.65 | 0.91 |
| 0.5 | 0.68 | 0.76 | 0.94 |
| 1 | 0.84 | 0.86 | 0.96 |

- **Too few walks alone rarely stops stage 1**: 0.09 here, 0.03 with the existing detectors silent
  ([calibration_transfer](../calibration_transfer/README.md#what-january-can-test)). What too few walks spoil
  is "keep": without any effect the false-alarm limits are met in 0.19 of campaigns.
- **One calibration cycle can stop it without any day effect**: 0.40 at a cycle sd of 0.25. The recorded stands
  allow anything from 0 to 0.57, so this is neither shown nor excluded.
- Telling them apart from the alarmed recordings, at level 0.05 for every cycle sd up to 1: power at a day
  effect of 0.5 is at most 0.42 and at worst 0.00. The protocol asked for 0.8.
- So a stop means "the limit from this one power cycle did not hold on the other day". It is not evidence
  that days differ. A "continue" is weak evidence that neither effect is large.

## Learning curve

**Recorded** (`recorded_learning_curve.csv`): four walks exist, one tested, all choices enumerated.

| Walks fitted | Walks setting the limit | Allowed by the frozen rule | Choices | Overlap of limit sets | Alarm share | 1/(n+1) | Detection (range over the 4 walks) |
|---|---|---|---|---|---|---|---|
| 2 | 1 | yes | 12 | 0 | 0.50 | 0.50 | 0.46 (0.27 to 0.57) |
| 1 | 1 | no | 24 | 0 | 0.50 | 0.50 | 0.20 (0.14 to 0.27) |
| 1 | 2 | no | 12 | 0.27 | 0.33 | 0.33 | 0.18 (0.12 to 0.23) |
| 0 | 1 | no | 12 | 0 | 0.50 | 0.50 | 0.13 (0.10 to 0.15) |
| 0 | 2 | no | 12 | 0.27 | 0.33 | 0.33 | 0.14 (0.09 to 0.18) |
| 0 | 3 | no | 4 | 0.50 | 0.25 | 0.25 | 0.14 (0.09 to 0.16) |

The alarm share equals 1/(n+1) exactly because enumeration makes it so. **The recorded data hold no
information on the false-alarm curve.** They do show that walks are also needed for fitting: one walk less there
costs more detection than one walk more in the limit.

**Synthetic** (`synthetic_learning_curve.csv`): 24 worlds, 60 s recordings, each its own session; 95 percent
intervals over worlds.

| Walks setting the limit | Alarm probability per recording | 10 to 90% of calibrations | Events per hour, with existing detectors | Detection | Comparator |
|---|---|---|---|---|---|
| 1 | 0.495 [0.473, 0.512] | 0.08 to 0.91 | 84 [75, 94] | 0.535 | 0.283 |
| 2 | 0.331 [0.319, 0.342] | 0.03 to 0.70 | 45 [39, 51] | 0.528 | 0.281 |
| 3 | 0.245 [0.233, 0.256] | 0.03 to 0.53 | 31 [26, 37] | 0.518 | 0.278 |
| 5 | 0.162 [0.154, 0.169] | 0.02 to 0.37 | 20 [16, 25] | 0.502 | 0.270 |
| 8 | 0.108 [0.102, 0.114] | 0.01 to 0.25 | 13 [10, 17] | 0.487 | 0.261 |
| **12 (January)** | 0.073 [0.067, 0.079] | 0.01 to 0.18 | 9.6 [6.7, 13.3] | 0.472 | 0.252 |
| 20 | 0.046 [0.041, 0.052] | 0.00 to 0.11 | 6.7 [4.0, 10.2] | 0.453 | 0.240 |
| 31 | 0.031 [0.026, 0.037] | 0.00 to 0.08 | 5.2 [2.6, 8.5] | 0.436 | 0.229 |
| 50 | 0.022 [0.015, 0.030] | 0.00 to 0.06 | 4.3 [1.8, 7.5] | 0.418 | 0.218 |

The existing detectors alone give 2.4 per hour here (simulator policy). Going from 12 to 31 walks costs 0.036
detection and leaves the gain over the comparator at about 0.21.

## Walks needed

Reliable: the alarm probability of a 60 s recording is at most 0.094 (6 per hour) or 0.179 (12 per hour), with 95
percent confidence over calibrations.

| | 6 per hour | 12 per hour |
|---|---|---|
| **Independent walks, any score distribution** | **31** | **16** |
| On average only, no confidence | 10 | 5 |
| What 12 independent walks guarantee | confidence 0.69 | 0.91 |
| 12 walks from one power cycle, correlation 0.2 / 0.5 / 0.8 | 0.57 / 0.42 / 0.26 | 0.78 / 0.61 / 0.42 |
| Cycles of 4 needed at correlation 0 / 0.2 / 0.5 / 0.8 | 8 / 9 / 11 / 15 | 4 / 5 / 6 / 8 |

(`calculated_*.csv`.) Assumptions: new and old recordings exchangeable, one event per alarmed recording.

- **Uncertainty**: the correlation within a session is 0.00 on the recorded stands, interval 0.00 to 0.83, and unknown
  for walks. In cycles of 4 that is 32 to 60 walks for 6 per hour, 16 to 32 for 12. One walk per power
  cycle needs 31 and 16 whatever the correlation.
- **Clustered events** raise it. In simulation an alarmed recording holds 1.77 events at n = 12 (existing
  detectors included), so 6 per hour needs an alarm probability near 0.055, which is 53 independent walks
  (ln 0.05 / ln(1 - 0.0555)).
- **Length**: for independent data only the total time counts: about 31 minutes for 6 per hour and 16 for 12, as 31
  walks of 60 s or 200 of 10 s. The synthetic alarm probability at fixed n does not depend on length
  (0.072 to 0.077 at n = 12), so ten second recordings alarm six times as often per hour. With
  correlation within a power cycle, longer or more recordings in the same cycle add little.
- **Tail shape** does not matter for "largest of n". It decides what the limit costs: with 31 walks it sits 0.7 sd
  above the quantile it needs for normal log maxima and 2.0 sd for a heavy tail (GEV 0.2).
- **A model-based limit does not save walks.** Mean plus k sd keeps its 95 percent only if the log maxima are
  normal (0.77 to 0.84 at n = 12 for the other shapes, 6 per hour). By the protocol's height criterion it needs 31 for 6 per
  hour and 31 for 12 (20 misses it at 0.53 sd against 0.50).

## Recording, session, day

| Recorded, log2 of the standing score (`recorded_variance.csv`) | Estimate | 95 percent |
|---|---|---|
| Between recordings of one session (5 stands of S0) | 0.31 | 0.19 to 0.89 |
| Between sessions of one day (7 stands of 10-17, minus the above) | 0.00 | 0.00 to 0.57 |
| 10-06 minus 10-17: day and session together | +0.17 | -0.54 to 0.87 |
| Walks, recording and session together (4 walks) | 0.20 | 0.11 to 0.76 |

**Not identifiable**: a day variance (two days, one of them a single session); day against session; anything about
days for walking (10-06 has no walk); recording against session for walks (one walk per session); robot, policy or
battery effects.

**Design that identifies a day effect** (`calculated_day_design.csv`, F test of day against power cycle, 80 percent power,
variances relative to a single recording, power-cycle variance 0.5):

| Day variance | 3 cycles of 4 walks per day | 5 cycles of 4 walks | 5 cycles of 1 walk |
|---|---|---|---|
| 0.5 | 17 days | 9 days | 17 days |
| 1 | 9 days | 5 days | 9 days |
| 2 | 5 days | 4 days | 5 days |

Without a power-cycle variance it takes 3 to 6 days with 3 cycles of 4. **Two days cannot do it for any effect of this
size.** The ten days planned for all five pairs could, for a day variance of 1 or more, if each day had 3 cycles of 4
that can be compared.

## Proposal for the owner, before any data

Not applied anywhere. The criteria, the 20 test recordings and the rule of 16 events stay. Per pair, against the frozen
plan; false alarms include the simulator's existing detectors.

| | Extra robot time per pair (five pairs) | Stops without a day effect, cycle sd 0 / 0.25 | False-alarm part of "keep" met, cycle sd 0 / 0.25 | Power for location 0.5, cycle sd 0 / 0.25 / worst |
|---|---|---|---|---|
| Frozen: 12 walks, 1 cycle | 0 | 0.09 / 0.40 | 0.19 / 0.01 | 0.42 / 0.33 / 0.21 |
| **B: the same 12 walks in 3 power cycles** | 0.3 h (1.7 h) | 0.08 / 0.24 | 0.16 / 0.04 | 0.91 / 0.78 / 0.23 |
| C: B plus 12 walks for the limit only | 2.8 h (14 h) | 0.03 / 0.07 | 0.53 / 0.36 | 0.79 / 0.65 / 0.23 |
| D: B plus 20 walks for the limit only | 4.4 h (22 h) | 0.02 / 0.04 | 0.63 / 0.53 | 0.73 / 0.61 / 0.24 |

- **B is the smallest change**: no extra recording, two more power cycles per day (5 minutes each, assumed). It buys a
  within-day control: set the limit from two cycles, test on the third, and compare with the other day. It
  does not make "keep" more reachable.
- **C or D** if "keep" should be a fair test: they supply the missing walks.
- **None meets the protocol's 0.8** for every cycle sd, and for a scale effect of 0.5 none exceeds 0.46: one pair of days
  has one contrast. No version of stage 1 by itself identifies a day effect.
- If nothing changes, a stage 1 stop should be reported as "calibration from one power cycle did not transfer",
  cause open.
- `phm_stage1` supports the frozen layout only. B, C and D would need the plan file and the protocol changed first.

## Limits

- The synthetic robot is ours, and effects are multipliers on the score, not changes of the robot. They act on
  the test recordings and the limit, not on the fit.
- The power-cycle sd of the real robot is unknown. The whole stage 1 verdict turns on it; only recordings from
  several power cycles of one day can measure it, which is what B adds.
- No adaptive recalibration was studied or is proposed.

## Reproduce

```bash
exe=build/standalone/benchmark/phm_sample_size
$exe calculate --out OUT
$exe synthetic --out OUT                                   # about 25 CPU minutes
$exe recorded --data DIR --manifest DEV.csv --out OUT      # private recordings
```
