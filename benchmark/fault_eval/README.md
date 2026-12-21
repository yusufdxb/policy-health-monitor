# Fault detection: existing detectors, simple limits and the stream detectors

Rules, splits and the decision rule were committed first: [PROTOCOL.md](PROTOCOL.md) (commit
62b0bd9). Every number below comes from a CSV in `results/`. Analyses marked *post hoc* were added
after an independent review of those results.

**Result.** `fusion_all`, the fusion of all stream detectors, is a candidate, not a recommendation.
It detects more non-exact faults than three simple limits fused, but on robot data its false alarms
depend on which sessions calibrate it: over 160 ways to split the calibration sessions it alarmed on
0 to 8 of the 11 healthy test recordings, and on 4 of 16 when calibrated on a different day's data.

| Mean detection over non-exact fault cells | Synthetic (closed loop, simulated faults) | GO2 recordings (injected faults) |
|---|---|---|
| Existing detectors, as deployed | 0.060 [0.056, 0.064] | 0.059 [0.056, 0.066] |
| Three simple limits, fused | 0.252 [0.237, 0.272] | 0.341 [0.333, 0.368] |
| Simple limits or existing (*post hoc*) | 0.303 [0.287, 0.322] | 0.388 [0.377, 0.427] |
| All detectors, fused (`fusion_all`) | 0.598 [0.582, 0.622] | 0.414 [0.403, 0.449] |
| `fusion_all` or existing (*post hoc*) | 0.604 [0.587, 0.629] | 0.443 [0.429, 0.485] |
| `fusion_all` minus simple limits | +0.346 [0.330, 0.365] | +0.073 [0.064, 0.088] |
| The same, both with the existing detectors (*post hoc*) | +0.302 [0.285, 0.321] | +0.055 [0.048, 0.067] |
| Mean per-cell AUROC, simple / all | 0.658 / 0.880 | 0.711 / 0.828 |
| Healthy time judged | 9.75 h, 900 sessions | 0.0195 h (70 s), 11 recordings |
| False alarms per hour, simple limits | 1.03 [0.49, 1.89] | 0 [0, 190] |
| False alarms per hour, `fusion_all` | 0.51 [0.17, 1.20] | 0 [0, 190]; other calibrations up to 770 |

The recorded detection intervals are **conditional on one calibration**: they resample the test
recordings and hold the fitted detectors and thresholds fixed. They do not cover the choice of
calibration sessions, which moves the gain far more (next section). The recorded faults start at 17
onsets on 9 of the 11 test recordings, from 5 sessions on one day. Brackets are 95 percent, over
recordings; exact Poisson for false alarms.

For someone who already runs PHM the fair question is what to add to the existing checks. Adding the
simple limits gives 0.388. `fusion_all` alone is 0.026 above that, and 0.055 above with the existing
checks beside it.

**Pre-set rule.** It asked for (a) a gain interval above zero and (b) no more alarmed healthy
recordings than the simple limits, on both sets. The primary split passes: +0.346 and 5 against 10
of 900, +0.073 and 0 against 0 of 11. On the recordings (b) compared zero with zero over 70 s and
could hardly fail. It fails in 62 of the 160 splits below, so passing it is not taken as grounds to
recommend `fusion_all`.

## Dependence on the calibration sessions (post hoc)

`results/recorded_splits`: the 11 test recordings stay fixed; the 8 calibration sessions (16
recordings) are divided into fit and threshold sets in every valid way. Valid means at least two
sessions with walking to fit on and one for the thresholds, which gives 160 splits. Nothing was
retuned.

| Over 160 splits | min | 10% | median | 90% | max |
|---|---|---|---|---|---|
| Gain, `fusion_all` minus simple limits | -0.022 | 0.085 | 0.166 | 0.228 | 0.356 |
| Gain, both with the existing detectors | -0.055 | 0.048 | 0.129 | 0.193 | 0.341 |
| Healthy recordings alarmed of 11, simple limits | 0 | 0 | 0 | 4 | 6 |
| Healthy recordings alarmed of 11, `fusion_all` | 0 | 0 | 1 | 5 | 8 |
| False alarms per hour, simple limits | 0 | 0 | 0 | 206 | 463 |
| False alarms per hour, `fusion_all` | 0 | 0 | 51 | 365 | 771 |

- The gain is above zero in 159 of 160 splits (155 with the existing detectors on both sides).
- `fusion_all` raises no false alarm in 66 splits, the simple limits in 89. `fusion_all` alarms on
  more healthy recordings in 62 splits, on fewer in 32.
- In the 48 splits where neither alarms, the median gain is 0.177, so the gain is not only bought
  with false alarms.
- The primary split has one of the smaller gains (13 of 160 are as small) and no false alarms.
  Only 7 of 160 gains fall inside its interval [0.064, 0.088].

The splits share sessions and all use the same test recordings from one day, so these are not 160
independent results. They describe sensitivity; they are not a confidence interval.

Calibrating on the 2026-10-20 recordings and testing on the earlier ones (`recorded_swapped`; used
for development, not held out) gives a gain of +0.118 [0.006, 0.209] and false alarms on 4 of 16
healthy recordings, 4 of the 5 events after a command change. The simple limits alarm on 10 of 16.

## Where the gain comes from

`breakdown.csv`, GO2 recordings, primary split. The mean weights every fault and severity equally,
and it hides losses.

| Severity level | 1 (mildest) | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| Gain | +0.053 | +0.020 | -0.020 | +0.069 | +0.241 |

`fusion_all` is worse than the simple limits on 4 of 12 faults: noisy gyro hold (-0.165), gyro bias
(-0.082), gyro drift (-0.071) and gyro spike (-0.012). Without gyro clipping, where the simple limits
detect nothing, the mean gain is +0.042.

There are no natural failures in the data, and no fault acted on the real robot. The recorded
runs are healthy; the faults were added to copies of the sensor stream in software.

## Why the existing detectors miss these faults

`results/*/diagnosis.csv` has, per fault, the smallest latent spread over its threshold and the
longest exact repeat over its limit.

- The repeat check needs identical samples. On the recordings every non-hold
  fault leaves the longest repeat at or below 0.4 of the limit (median), and holds shorter than the limit reset it.
- The latent check needs the spread to fall. Drift, bias and spikes leave the median smallest
  spread at 1.06 to 2.9 times the threshold on the recordings: the policy still sees changing
  inputs, so its latent keeps moving. In the clipping episodes, which all fall in walking, the
  spread stays above 12,000 times the threshold, because the threshold was set on a standing robot.
- `OodCore` also has a severity floor: it reports a violation only when the spread is under 0.75
  of the threshold. Several mild holds go below the threshold but not below the floor.

## Per fault

Detected / scored episodes over all severities. In brackets: the mildest severity from which at
least 80 percent are detected at that and every higher severity. Episodes where a clip limit was
never reached are not scored.

### GO2 recordings, injected faults

| Fault | Existing | Simple baselines, fused | All detectors, fused | Median latency at highest severity (s) |
|---|---|---|---|---|
| freeze_all | 17/17 (1.0) | 1/17 (none) | 17/17 (1.0) | 0.36 |
| gyro_freeze | 17/17 (1.0) | 1/17 (none) | 17/17 (1.0) | 0.44 |
| joint_freeze | 17/17 (1.0) | 0/17 (none) | 17/17 (1.0) | 0.48 |
| intermittent_freeze | 51/85 (8.0) | 13/85 (none) | 38/85 (18.0) | 0.36 |
| gyro_drift | 0/85 (none) | 38/85 (0.3) | 32/85 (0.3) | 0.30 |
| gyro_bias | 0/85 (none) | 48/85 (0.5) | 41/85 (0.5) | 0.00 |
| encoder_drift | 0/85 (none) | 36/85 (0.3) | 38/85 (0.3) | 0.24 |
| position_drift | 0/85 (none) | 34/85 (0.3) | 39/85 (0.3) | 0.08 |
| gyro_clip | 0/16 (none) | 0/16 (none) | 8/16 (0.1) | 0.98 |
| dq_clip | 0/15 (none) | 0/15 (none) | 3/15 (none) | 0.98 |
| gyro_spike | 0/85 (none) | 79/85 (1.0) | 78/85 (1.0) | 0.00 |
| joint_spike | 0/85 (none) | 58/85 (0.1) | 68/85 (0.05) | 0.00 |
| gyro_noisy_hold | 8/85 (none) | 28/85 (none) | 14/85 (none) | 0.04 |
| joint_noisy_hold | 0/85 (none) | 8/85 (none) | 19/85 (none) | 0.14 |
| sensor_delay | 0/85 (none) | 0/85 (none) | 4/85 (none) | 0.00 |

On the recordings the full fusion is worse than the simple limits for gyro drift, gyro bias and a
noisy gyro hold, and worse than the existing repeat check for intermittent holds. Mild noisy holds
and sensor delay are mostly missed by everything.

### Synthetic, simulated faults

| Fault | Existing | Simple baselines, fused | All detectors, fused | Median latency at highest severity (s) |
|---|---|---|---|---|
| freeze_all | 40/40 (1.0) | 0/40 (none) | 40/40 (1.0) | 0.10 |
| gyro_freeze | 40/40 (1.0) | 0/40 (none) | 40/40 (1.0) | 0.10 |
| joint_freeze | 40/40 (1.0) | 0/40 (none) | 40/40 (1.0) | 0.10 |
| intermittent_freeze | 120/200 (8.0) | 27/200 (none) | 198/200 (2.0) | 0.10 |
| gyro_drift | 0/200 (none) | 75/200 (1.0) | 81/200 (0.3) | 1.17 |
| gyro_bias | 0/200 (none) | 57/200 (1.0) | 51/200 (1.0) | 0.00 |
| encoder_drift | 0/200 (none) | 80/200 (1.0) | 162/200 (0.03) | 0.16 |
| position_drift | 0/200 (none) | 99/200 (0.3) | 165/200 (0.03) | 0.10 |
| gyro_clip | 19/158 (none) | 2/158 (none) | 101/158 (0.1) | 0.83 |
| dq_clip | 0/92 (none) | 0/92 (none) | 69/92 (1.0) | 0.74 |
| gyro_spike | 0/200 (none) | 183/200 (1.0) | 159/200 (2.0) | 0.00 |
| joint_spike | 0/200 (none) | 64/200 (0.5) | 125/200 (0.2) | 0.00 |
| gyro_noisy_hold | 15/200 (none) | 22/200 (none) | 19/200 (none) | 1.29 |
| joint_noisy_hold | 0/200 (none) | 8/200 (none) | 177/200 (0.003) | 0.13 |
| sensor_delay | 0/200 (none) | 0/200 (none) | 81/200 (5.0) | 0.11 |
| motor_weak | 0/200 (none) | 39/200 (0.0) | 103/200 (0.0) | 0.14 |

Units and severities are in `fault_specs()` (`benchmark/src/fault_data.cpp`) and in `faults.csv`,
with detection rate, latency, AUROC and intervals for all 19 rows.

## Limits

- One robot, one policy, one test day, standing and 0.3 m/s forward walks. The 2026-10-20
  recordings had been used before, with the existing detectors only.
- Recorded faults are open loop. In closed loop the policy would react and could make a fault
  easier or harder to see.
- Gyro faults are added to the angular rate only; the recorded gravity vector stays healthy.
- The threshold is conformal over whole recordings. On synthetic data, where sessions are
  exchangeable by construction, the fusions stay under the requested 0.02 per recording, but three
  single detectors do not (z-score 23 of 900, sensor Mahalanobis 37, kinematic residual 42). On robot data
  exchangeability is an assumption and the attainable level is only 1/6 per recording.
- The synthetic robot and the detectors have the same author.
- The detectors assume samples one nominal tick apart. They get no timestamps, so a late tick looks
  like a faster motion.
- The detectors run offline in this tool. No ROS node publishes them yet.

## Cost

Desktop CPU, one thread, per 50 Hz tick on a GO2 recording (`results/recorded/timing.csv`):
- `existing_combined`: p50 5.32 us, p99 5.73 us
- `fusion_baselines`: p50 0.17 us, p99 0.20 us
- `fusion_all`: p50 4.39 us, p99 5.38 us

Not measured on the robot's computer.

## Reproduce

```bash
cmake -S standalone -B build/standalone -DCMAKE_BUILD_TYPE=Release && cmake --build build/standalone -j
exe=build/standalone/benchmark/phm_fault_eval
$exe synthetic --seed 1 --out OUT                     # results/synthetic, a few minutes
$exe synthetic --seed 0 --quick 1 --out OUT           # results/synthetic_quick, checked in CI
$exe recordings --data benchmark/fault_eval/example_recordings --out OUT   # results/example, CI
$exe recordings --data DIR --ood-threshold 0.008572065182597335 --alpha 0.1666 --out OUT  # recorded
$exe split-sensitivity --data DIR --ood-threshold 0.008572065182597335 --alpha 0.1666 --out OUT  # recorded_splits
$exe split-sensitivity --data benchmark/fault_eval/example_recordings --max-splits 12 --out OUT   # example_splits, CI
scripts/fault_eval_table.sh OUT                       # the tables above
```

`DIR` holds `manifest.csv` (`file,session,split`), one `.npz` per recording (`gyro` [T,3] rad/s,
`gravity` [T,3], `cmd` [T,3], `q` [T,12], `dq` [T,12], `action` [T,12], 50 Hz, policy joint order)
and `policy_mlp.npz` (the policy weights, to recompute the latent under a fault). The GO2
recordings are private; `results/recorded*` holds aggregates only.
