# Fault detection: existing detectors, simple limits and the stream detectors

Rules, splits and the decision rule were committed first: [PROTOCOL.md](PROTOCOL.md) (commit
62b0bd9). Every number below comes from a CSV in `results/`.

**Result.** Fusing all stream detectors finds more non-exact faults than fusing three simple
limits, on both sets, so the pre-set rule recommends `fusion_all`. On robot recordings the gain is
small and the false-alarm evidence is weak: 70 s of healthy time. Keep the existing exact-repeat
check next to it.

| Mean detection over non-exact fault cells | Synthetic (closed loop, simulated faults) | GO2 recordings (injected faults) |
|---|---|---|
| Existing detectors, as deployed | 0.060 [0.056, 0.064] | 0.059 [0.056, 0.066] |
| Three simple limits, fused | 0.252 [0.237, 0.272] | 0.341 [0.333, 0.368] |
| Best single new detector | 0.411 [0.388, 0.440] (sensor Mahalanobis) | 0.379 [0.367, 0.406] (state-action residual) |
| All detectors, fused | **0.598 [0.582, 0.622]** | **0.414 [0.403, 0.449]** |
| Fused all minus fused simple | +0.346 [0.330, 0.365] | +0.073 [0.064, 0.088] |
| Mean per-cell AUROC, simple / all | 0.658 / 0.880 | 0.711 / 0.828 |
| Healthy time judged | 9.75 h, 900 sessions | 0.0195 h (70 s), 11 recordings |
| False alarms per hour, existing | 0.41 [0.11, 1.05] | 0 [0, 190] |
| False alarms per hour, fused simple | 1.03 [0.49, 1.89] | 0 [0, 190] |
| False alarms per hour, fused all | 0.51 [0.17, 1.20] | 0 [0, 190] |

Brackets are 95 percent intervals over recordings, exact Poisson for false alarms. The mean
weights every fault and severity equally, so its level depends on the severity grid, which starts
below what any detector should be expected to see. Compare rows, not the level.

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
with detection rate, latency, AUROC and intervals for all 17 detectors.

## Sensitivity to the calibration set

`results/recorded_swapped` calibrates on the 2026-10-20 recordings and tests on the earlier ones.
Those were used for development, so this is not a held-out result. The full fusion again detects
more (0.502 against 0.384, difference +0.118 [0.006, 0.209]), but it alarms on 4 of 16 healthy
recordings, all but one after a command change, and the simple fusion on 10 of 16. Limits
learned from five or six short recordings do not transfer reliably between days. The primary
split's zero false alarms should be read with that in mind.

## Limits

- One robot, one policy, standing and 0.3 m/s forward walks. The 2026-10-20 recordings had been
  used before, with the existing detectors only.
- Recorded faults are open loop. In closed loop the policy would react and could make a fault
  easier or harder to see.
- Gyro faults are added to the angular rate only; the recorded gravity vector stays healthy.
- The threshold is conformal over whole recordings. On synthetic data, where sessions are
  exchangeable by construction, the fusions stay under the requested 0.02 per recording, but three
  single detectors do not (z-score 23 of 900, sensor Mahalanobis 37, kinematic residual 42). On robot data
  exchangeability is an assumption and the attainable level is only 1/6 per recording.
- The synthetic robot and the detectors have the same author.
- The detectors run offline in this tool. No ROS node publishes them yet.

## Cost

Desktop CPU, one thread, per 50 Hz tick on a GO2 recording (`results/recorded/timing.csv`):
- `existing_combined`: p50 4.63 us, p99 6.89 us
- `fusion_baselines`: p50 0.17 us, p99 0.20 us
- `fusion_all`: p50 4.10 us, p99 5.96 us

Not measured on the robot's computer.

## Reproduce

```bash
cmake -S standalone -B build/standalone -DCMAKE_BUILD_TYPE=Release && cmake --build build/standalone -j
exe=build/standalone/benchmark/phm_fault_eval
$exe synthetic --seed 1 --out OUT                     # results/synthetic, a few minutes
$exe synthetic --seed 0 --quick 1 --out OUT           # results/synthetic_quick, checked in CI
$exe recordings --data benchmark/fault_eval/example_recordings --out OUT   # results/example, CI
$exe recordings --data DIR --ood-threshold 0.008572065182597335 --alpha 0.1666 --out OUT  # recorded
scripts/fault_eval_table.sh OUT                       # the tables above
```

`DIR` holds `manifest.csv` (`file,session,split`), one `.npz` per recording (`gyro` [T,3] rad/s,
`gravity` [T,3], `cmd` [T,3], `q` [T,12], `dq` [T,12], `action` [T,12], 50 Hz, policy joint order)
and `policy_mlp.npz` (the policy weights, to recompute the latent under a fault). The GO2
recordings are private; `results/recorded*` holds aggregates only.
