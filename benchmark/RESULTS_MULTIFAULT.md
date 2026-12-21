# Multi-Fault Detector Benchmark (Synthetic Coupled Streams)

Provenance: **Synthetic coupled telemetry streams** (27-D sensor state + 12-D action + 64-D policy latent at 50 Hz). Strictly disjoint splits: `cal_fit` (3,000 ticks, seed 100), `cal_thresh` (5,000 ticks, seed 101), `eval_clean` (10,000 ticks = 200 s, seed 102), and held-out fault episodes (4 episodes per severity, 300 post-onset ticks each). Zero leakage: all model parameters are fit on `cal_fit`, all operating thresholds and conformal scales are calibrated on `cal_thresh` (target per-frame FPR 0.0002), and metrics are measured solely on `eval_clean` and held-out fault episodes.

Note: Natural walking failures on physical hardware are **not** included here; see `docs/JANUARY_HARDWARE_VALIDATION_PROTOCOL.md` for the pre-registered hardware validation plan.

## Clean Held-Out False Alarms & Compute Cost (200 s clean stream)

| Detector | Cal Threshold | Clean Alarm Eps | Held-out FA/h | All-Fault Det Eps | Tick p50 (us) | Tick p99 (us) |
|---|---|---|---|---|---|---|
| OodCore (latent spread) | 0.3975 | 0 | 0.0 | 18 / 124 | 0.96 | 1.12 |
| StaleSignal (exact) | 1.0000 | 0 | 0.0 | 16 / 124 | 0.25 | 0.38 |
| ChannelBounds (z-score) | 3.1464 | 0 | 0.0 | 44 / 124 | 0.04 | 0.04 |
| FirstDiffJump | 3.9898 | 0 | 0.0 | 44 / 124 | 0.04 | 0.04 |
| CusumDrift | 8.2767 | 0 | 0.0 | 48 / 124 | 0.08 | 0.08 |
| EwmaDrift | 1.1581 | 1 | 18.1 | 67 / 124 | 0.04 | 0.04 |
| WindowedRepeat | 0.0000 | 0 | 0.0 | 21 / 124 | 0.04 | 0.12 |
| ClippingSaturation | 1.0000 | 0 | 0.0 | 34 / 124 | 1.42 | 1.50 |
| RoughnessVariance | 3.0605 | 0 | 0.0 | 45 / 124 | 1.54 | 1.71 |
| ShrinkageMahalanobis (sensor) | 1.6217 | 1 | 18.1 | 70 / 124 | 0.21 | 0.29 |
| ShrinkageMahalanobis (latent) | 1.6599 | 5 | 90.5 | 36 / 124 | 1.12 | 11.23 |
| TwoSidedSpread (latent) | 1.2999 | 2 | 36.2 | 31 / 124 | 2.08 | 33.56 |
| KinematicConsistency | 1.8285 | 0 | 0.0 | 48 / 124 | 0.08 | 0.17 |
| ArDynamicsResidual | 1.2985 | 5 | 90.5 | 89 / 124 | 0.71 | 2.38 |
| ConformalFusion | 1.2500 | 1 | 18.1 | 118 / 124 | 8.04 | 34.46 |

## Per-Fault Comparison (Existing vs Baselines vs ConformalFusion)

| Fault | Detector | AUROC (95% CI) | TPR@cal | TPR@FPR=0.1% | Det Eps | Med Lat (ticks / s) | P95 Lat (ticks / s) |
|---|---|---|---|---|---|---|---|
| exact_freeze | OodCore (latent spread) | 0.985 [0.977, 0.992] | 0.957 | 0.957 | 4/4 | 14.0 / 0.28s | 16.0 / 0.32s |
| exact_freeze | StaleSignal (exact) | 0.997 [0.993, 0.999] | 0.980 | 0.993 | 4/4 | 6.0 / 0.12s | 6.0 / 0.12s |
| exact_freeze | ChannelBounds (z-score) | 0.530 [0.504, 0.556] | 0.000 | 0.000 | 0/4 | - | - |
| exact_freeze | FirstDiffJump | 0.003 [0.000, 0.006] | 0.000 | 0.000 | 0/4 | - | - |
| exact_freeze | CusumDrift | 0.646 [0.618, 0.673] | 0.431 | 0.465 | 2/4 | 41.5 / 0.83s | 56.4 / 1.13s |
| exact_freeze | WindowedRepeat | 0.997 [0.993, 0.999] | 0.997 | 0.993 | 4/4 | 1.0 / 0.02s | 1.0 / 0.02s |
| exact_freeze | ClippingSaturation | 0.997 [0.992, 0.999] | 0.993 | 0.993 | 4/4 | 2.0 / 0.04s | 2.0 / 0.04s |
| exact_freeze | RoughnessVariance | 0.956 [0.944, 0.970] | 0.906 | 0.903 | 4/4 | 28.5 / 0.57s | 29.0 / 0.58s |
| exact_freeze | ShrinkageMahalanobis (sensor) | 0.484 [0.449, 0.519] | 0.000 | 0.000 | 0/4 | - | - |
| exact_freeze | ShrinkageMahalanobis (latent) | 0.759 [0.733, 0.785] | 0.000 | 0.000 | 0/4 | - | - |
| exact_freeze | TwoSidedSpread (latent) | 0.980 [0.969, 0.989] | 0.957 | 0.957 | 4/4 | 14.0 / 0.28s | 16.0 / 0.32s |
| exact_freeze | KinematicConsistency | 0.997 [0.993, 1.000] | 0.997 | 0.993 | 4/4 | 1.0 / 0.02s | 1.0 / 0.02s |
| exact_freeze | ArDynamicsResidual | 0.766 [0.739, 0.791] | 0.487 | 0.497 | 2/4 | 7.5 / 0.15s | 12.4 / 0.25s |
| exact_freeze | ConformalFusion | 0.997 [0.992, 1.000] | 0.997 | 0.993 | 4/4 | 1.0 / 0.02s | 1.0 / 0.02s |
| intermittent_freeze | OodCore (latent spread) | 0.522 [0.505, 0.538] | 0.000 | 0.001 | 0/12 | - | - |
| intermittent_freeze | StaleSignal (exact) | 0.653 [0.644, 0.664] | 0.147 | 0.307 | 8/12 | 6.0 / 0.12s | 6.0 / 0.12s |
| intermittent_freeze | ChannelBounds (z-score) | 0.506 [0.490, 0.525] | 0.000 | 0.001 | 0/12 | - | - |
| intermittent_freeze | FirstDiffJump | 0.366 [0.347, 0.384] | 0.032 | 0.034 | 12/12 | 11.5 / 0.23s | 111.7 / 2.23s |
| intermittent_freeze | CusumDrift | 0.505 [0.491, 0.521] | 0.007 | 0.018 | 5/12 | 161.0 / 3.22s | 177.8 / 3.56s |
| intermittent_freeze | WindowedRepeat | 0.997 [0.995, 0.998] | 0.997 | 0.993 | 12/12 | 1.0 / 0.02s | 1.0 / 0.02s |
| intermittent_freeze | ClippingSaturation | 0.956 [0.950, 0.962] | 0.906 | 0.907 | 12/12 | 2.0 / 0.04s | 2.0 / 0.04s |
| intermittent_freeze | RoughnessVariance | 0.840 [0.827, 0.852] | 0.248 | 0.328 | 8/12 | 15.0 / 0.30s | 33.0 / 0.66s |
| intermittent_freeze | ShrinkageMahalanobis (sensor) | 0.497 [0.482, 0.515] | 0.000 | 0.000 | 0/12 | - | - |
| intermittent_freeze | ShrinkageMahalanobis (latent) | 0.496 [0.478, 0.515] | 0.001 | 0.001 | 1/12 | 109.0 / 2.18s | 109.0 / 2.18s |
| intermittent_freeze | TwoSidedSpread (latent) | 0.496 [0.478, 0.515] | 0.001 | 0.002 | 1/12 | 122.0 / 2.44s | 122.0 / 2.44s |
| intermittent_freeze | KinematicConsistency | 0.996 [0.994, 0.998] | 0.993 | 0.991 | 12/12 | 1.0 / 0.02s | 1.0 / 0.02s |
| intermittent_freeze | ArDynamicsResidual | 0.759 [0.745, 0.774] | 0.325 | 0.355 | 12/12 | 8.0 / 0.16s | 32.1 / 0.64s |
| intermittent_freeze | ConformalFusion | 0.997 [0.995, 0.999] | 0.997 | 0.993 | 12/12 | 1.0 / 0.02s | 1.0 / 0.02s |
| gyro_drift | OodCore (latent spread) | 0.462 [0.445, 0.480] | 0.000 | 0.006 | 0/12 | - | - |
| gyro_drift | StaleSignal (exact) | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| gyro_drift | ChannelBounds (z-score) | 0.981 [0.976, 0.985] | 0.891 | 0.907 | 12/12 | 15.5 / 0.31s | 57.7 / 1.15s |
| gyro_drift | FirstDiffJump | 0.646 [0.629, 0.661] | 0.064 | 0.114 | 4/12 | 4.5 / 0.09s | 12.8 / 0.26s |
| gyro_drift | CusumDrift | 0.981 [0.976, 0.985] | 0.907 | 0.914 | 12/12 | 18.0 / 0.36s | 57.6 / 1.15s |
| gyro_drift | WindowedRepeat | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| gyro_drift | ClippingSaturation | 0.490 [0.486, 0.494] | 0.000 | 0.000 | 0/12 | - | - |
| gyro_drift | RoughnessVariance | 0.726 [0.710, 0.740] | 0.320 | 0.321 | 5/12 | 14.0 / 0.28s | 242.4 / 4.85s |
| gyro_drift | ShrinkageMahalanobis (sensor) | 0.983 [0.978, 0.986] | 0.915 | 0.912 | 12/12 | 13.5 / 0.27s | 58.2 / 1.17s |
| gyro_drift | ShrinkageMahalanobis (latent) | 0.782 [0.768, 0.796] | 0.359 | 0.362 | 8/12 | 68.5 / 1.37s | 161.4 / 3.23s |
| gyro_drift | TwoSidedSpread (latent) | 0.478 [0.459, 0.496] | 0.000 | 0.000 | 0/12 | - | - |
| gyro_drift | KinematicConsistency | 0.479 [0.461, 0.496] | 0.000 | 0.002 | 0/12 | - | - |
| gyro_drift | ArDynamicsResidual | 0.980 [0.975, 0.984] | 0.928 | 0.930 | 12/12 | 12.0 / 0.24s | 57.2 / 1.15s |
| gyro_drift | ConformalFusion | 0.984 [0.980, 0.987] | 0.922 | 0.927 | 12/12 | 13.0 / 0.26s | 55.6 / 1.11s |
| joint_drift | OodCore (latent spread) | 0.483 [0.466, 0.499] | 0.004 | 0.008 | 1/12 | 180.0 / 3.60s | 180.0 / 3.60s |
| joint_drift | StaleSignal (exact) | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| joint_drift | ChannelBounds (z-score) | 0.924 [0.916, 0.933] | 0.691 | 0.718 | 12/12 | 51.0 / 1.02s | 204.8 / 4.10s |
| joint_drift | FirstDiffJump | 0.562 [0.545, 0.581] | 0.001 | 0.010 | 1/12 | 11.0 / 0.22s | 11.0 / 0.22s |
| joint_drift | CusumDrift | 0.931 [0.922, 0.940] | 0.775 | 0.785 | 12/12 | 41.0 / 0.82s | 125.8 / 2.52s |
| joint_drift | WindowedRepeat | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| joint_drift | ClippingSaturation | 0.495 [0.490, 0.499] | 0.000 | 0.000 | 0/12 | - | - |
| joint_drift | RoughnessVariance | 0.605 [0.586, 0.622] | 0.000 | 0.002 | 0/12 | - | - |
| joint_drift | ShrinkageMahalanobis (sensor) | 0.970 [0.964, 0.976] | 0.878 | 0.878 | 12/12 | 22.0 / 0.44s | 81.5 / 1.63s |
| joint_drift | ShrinkageMahalanobis (latent) | 0.625 [0.608, 0.643] | 0.094 | 0.094 | 4/12 | 146.5 / 2.93s | 195.3 / 3.91s |
| joint_drift | TwoSidedSpread (latent) | 0.440 [0.424, 0.459] | 0.004 | 0.004 | 1/12 | 180.0 / 3.60s | 180.0 / 3.60s |
| joint_drift | KinematicConsistency | 0.996 [0.993, 0.998] | 0.994 | 0.992 | 12/12 | 1.0 / 0.02s | 3.4 / 0.07s |
| joint_drift | ArDynamicsResidual | 0.973 [0.967, 0.979] | 0.918 | 0.924 | 12/12 | 15.0 / 0.30s | 61.5 / 1.23s |
| joint_drift | ConformalFusion | 0.995 [0.993, 0.998] | 0.993 | 0.991 | 12/12 | 1.0 / 0.02s | 4.4 / 0.09s |
| gyro_clip | OodCore (latent spread) | 0.508 [0.492, 0.526] | 0.000 | 0.000 | 0/12 | - | - |
| gyro_clip | StaleSignal (exact) | 0.522 [0.517, 0.526] | 0.005 | 0.044 | 4/12 | 208.0 / 4.16s | 283.0 / 5.66s |
| gyro_clip | ChannelBounds (z-score) | 0.488 [0.472, 0.504] | 0.000 | 0.001 | 0/12 | - | - |
| gyro_clip | FirstDiffJump | 0.490 [0.474, 0.508] | 0.000 | 0.001 | 0/12 | - | - |
| gyro_clip | CusumDrift | 0.487 [0.472, 0.502] | 0.000 | 0.002 | 0/12 | - | - |
| gyro_clip | WindowedRepeat | 0.607 [0.599, 0.617] | 0.215 | 0.214 | 5/12 | 85.0 / 1.70s | 184.0 / 3.68s |
| gyro_clip | ClippingSaturation | 0.741 [0.730, 0.755] | 0.479 | 0.479 | 9/12 | 14.0 / 0.28s | 164.2 / 3.28s |
| gyro_clip | RoughnessVariance | 0.475 [0.457, 0.492] | 0.000 | 0.000 | 0/12 | - | - |
| gyro_clip | ShrinkageMahalanobis (sensor) | 0.485 [0.468, 0.504] | 0.003 | 0.004 | 2/12 | 84.0 / 1.68s | 121.8 / 2.44s |
| gyro_clip | ShrinkageMahalanobis (latent) | 0.527 [0.508, 0.544] | 0.000 | 0.000 | 0/12 | - | - |
| gyro_clip | TwoSidedSpread (latent) | 0.460 [0.443, 0.477] | 0.000 | 0.001 | 0/12 | - | - |
| gyro_clip | KinematicConsistency | 0.523 [0.505, 0.540] | 0.000 | 0.002 | 0/12 | - | - |
| gyro_clip | ArDynamicsResidual | 0.507 [0.490, 0.525] | 0.004 | 0.010 | 4/12 | 119.5 / 2.39s | 263.9 / 5.28s |
| gyro_clip | ConformalFusion | 0.691 [0.675, 0.710] | 0.482 | 0.483 | 9/12 | 14.0 / 0.28s | 164.2 / 3.28s |
| joint_dq_clip | OodCore (latent spread) | 0.474 [0.459, 0.492] | 0.000 | 0.002 | 0/12 | - | - |
| joint_dq_clip | StaleSignal (exact) | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| joint_dq_clip | ChannelBounds (z-score) | 0.533 [0.515, 0.550] | 0.001 | 0.006 | 2/12 | 41.0 / 0.82s | 64.4 / 1.29s |
| joint_dq_clip | FirstDiffJump | 0.527 [0.508, 0.543] | 0.001 | 0.002 | 1/12 | 0.0 / 0.00s | 0.0 / 0.00s |
| joint_dq_clip | CusumDrift | 0.549 [0.533, 0.564] | 0.001 | 0.008 | 1/12 | 204.0 / 4.08s | 204.0 / 4.08s |
| joint_dq_clip | WindowedRepeat | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| joint_dq_clip | ClippingSaturation | 0.757 [0.746, 0.769] | 0.502 | 0.503 | 9/12 | 14.0 / 0.28s | 200.2 / 4.00s |
| joint_dq_clip | RoughnessVariance | 0.550 [0.534, 0.567] | 0.000 | 0.000 | 0/12 | - | - |
| joint_dq_clip | ShrinkageMahalanobis (sensor) | 0.584 [0.565, 0.601] | 0.162 | 0.169 | 8/12 | 78.5 / 1.57s | 187.8 / 3.75s |
| joint_dq_clip | ShrinkageMahalanobis (latent) | 0.520 [0.501, 0.536] | 0.001 | 0.001 | 1/12 | 141.0 / 2.82s | 141.0 / 2.82s |
| joint_dq_clip | TwoSidedSpread (latent) | 0.541 [0.524, 0.559] | 0.000 | 0.000 | 0/12 | - | - |
| joint_dq_clip | KinematicConsistency | 0.755 [0.740, 0.769] | 0.466 | 0.474 | 8/12 | 2.5 / 0.05s | 58.5 / 1.17s |
| joint_dq_clip | ArDynamicsResidual | 0.586 [0.566, 0.604] | 0.180 | 0.189 | 8/12 | 88.5 / 1.77s | 206.8 / 4.14s |
| joint_dq_clip | ConformalFusion | 0.759 [0.744, 0.775] | 0.513 | 0.513 | 9/12 | 2.0 / 0.04s | 167.4 / 3.35s |
| gyro_stuck_noisy | OodCore (latent spread) | 0.500 [0.484, 0.518] | 0.000 | 0.004 | 0/12 | - | - |
| gyro_stuck_noisy | StaleSignal (exact) | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| gyro_stuck_noisy | ChannelBounds (z-score) | 0.660 [0.644, 0.675] | 0.078 | 0.102 | 4/12 | 7.0 / 0.14s | 24.3 / 0.49s |
| gyro_stuck_noisy | FirstDiffJump | 0.733 [0.717, 0.747] | 0.334 | 0.343 | 8/12 | 3.5 / 0.07s | 68.3 / 1.37s |
| gyro_stuck_noisy | CusumDrift | 0.675 [0.658, 0.690] | 0.172 | 0.190 | 3/12 | 30.0 / 0.60s | 84.9 / 1.70s |
| gyro_stuck_noisy | WindowedRepeat | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| gyro_stuck_noisy | ClippingSaturation | 0.499 [0.494, 0.504] | 0.000 | 0.000 | 0/12 | - | - |
| gyro_stuck_noisy | RoughnessVariance | 0.905 [0.896, 0.913] | 0.639 | 0.642 | 8/12 | 8.0 / 0.16s | 27.3 / 0.55s |
| gyro_stuck_noisy | ShrinkageMahalanobis (sensor) | 0.852 [0.841, 0.864] | 0.360 | 0.381 | 12/12 | 19.5 / 0.39s | 158.4 / 3.17s |
| gyro_stuck_noisy | ShrinkageMahalanobis (latent) | 0.519 [0.501, 0.537] | 0.000 | 0.000 | 0/12 | - | - |
| gyro_stuck_noisy | TwoSidedSpread (latent) | 0.516 [0.499, 0.534] | 0.001 | 0.001 | 1/12 | 244.0 / 4.88s | 244.0 / 4.88s |
| gyro_stuck_noisy | KinematicConsistency | 0.492 [0.472, 0.508] | 0.000 | 0.000 | 0/12 | - | - |
| gyro_stuck_noisy | ArDynamicsResidual | 0.919 [0.909, 0.928] | 0.712 | 0.732 | 12/12 | 8.0 / 0.16s | 141.4 / 2.83s |
| gyro_stuck_noisy | ConformalFusion | 0.930 [0.922, 0.940] | 0.795 | 0.826 | 12/12 | 8.5 / 0.17s | 143.0 / 2.86s |
| joint_stuck_noisy | OodCore (latent spread) | 0.506 [0.490, 0.523] | 0.000 | 0.002 | 0/12 | - | - |
| joint_stuck_noisy | StaleSignal (exact) | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| joint_stuck_noisy | ChannelBounds (z-score) | 0.630 [0.614, 0.645] | 0.001 | 0.004 | 2/12 | 63.0 / 1.26s | 80.1 / 1.60s |
| joint_stuck_noisy | FirstDiffJump | 0.639 [0.620, 0.656] | 0.164 | 0.186 | 5/12 | 0.0 / 0.00s | 60.2 / 1.20s |
| joint_stuck_noisy | CusumDrift | 0.561 [0.545, 0.576] | 0.001 | 0.053 | 1/12 | 105.0 / 2.10s | 105.0 / 2.10s |
| joint_stuck_noisy | WindowedRepeat | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| joint_stuck_noisy | ClippingSaturation | 0.498 [0.493, 0.503] | 0.000 | 0.000 | 0/12 | - | - |
| joint_stuck_noisy | RoughnessVariance | 0.970 [0.964, 0.974] | 0.636 | 0.637 | 8/12 | 14.0 / 0.28s | 25.0 / 0.50s |
| joint_stuck_noisy | ShrinkageMahalanobis (sensor) | 0.989 [0.986, 0.993] | 0.952 | 0.953 | 12/12 | 5.0 / 0.10s | 33.4 / 0.67s |
| joint_stuck_noisy | ShrinkageMahalanobis (latent) | 0.545 [0.526, 0.563] | 0.002 | 0.002 | 1/12 | 49.0 / 0.98s | 49.0 / 0.98s |
| joint_stuck_noisy | TwoSidedSpread (latent) | 0.461 [0.445, 0.480] | 0.000 | 0.000 | 0/12 | - | - |
| joint_stuck_noisy | KinematicConsistency | 1.000 [0.999, 1.000] | 0.998 | 0.997 | 12/12 | 1.0 / 0.02s | 1.0 / 0.02s |
| joint_stuck_noisy | ArDynamicsResidual | 0.992 [0.989, 0.996] | 0.979 | 0.979 | 12/12 | 2.5 / 0.05s | 14.4 / 0.29s |
| joint_stuck_noisy | ConformalFusion | 0.998 [0.997, 1.000] | 0.998 | 0.997 | 12/12 | 1.0 / 0.02s | 1.0 / 0.02s |
| gyro_spike | OodCore (latent spread) | 0.393 [0.376, 0.409] | 0.000 | 0.003 | 0/12 | - | - |
| gyro_spike | StaleSignal (exact) | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| gyro_spike | ChannelBounds (z-score) | 0.544 [0.527, 0.561] | 0.041 | 0.042 | 12/12 | 0.0 / 0.00s | 0.0 / 0.00s |
| gyro_spike | FirstDiffJump | 0.556 [0.539, 0.574] | 0.080 | 0.080 | 12/12 | 0.0 / 0.00s | 0.0 / 0.00s |
| gyro_spike | CusumDrift | 0.899 [0.888, 0.910] | 0.742 | 0.759 | 12/12 | 0.0 / 0.00s | 0.0 / 0.00s |
| gyro_spike | WindowedRepeat | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| gyro_spike | ClippingSaturation | 0.502 [0.496, 0.507] | 0.000 | 0.000 | 0/12 | - | - |
| gyro_spike | RoughnessVariance | 1.000 [1.000, 1.000] | 1.000 | 1.000 | 12/12 | 0.0 / 0.00s | 0.0 / 0.00s |
| gyro_spike | ShrinkageMahalanobis (sensor) | 0.954 [0.946, 0.960] | 0.791 | 0.797 | 12/12 | 0.0 / 0.00s | 0.0 / 0.00s |
| gyro_spike | ShrinkageMahalanobis (latent) | 0.588 [0.569, 0.606] | 0.013 | 0.013 | 8/12 | 50.0 / 1.00s | 153.3 / 3.07s |
| gyro_spike | TwoSidedSpread (latent) | 0.506 [0.488, 0.522] | 0.001 | 0.001 | 1/12 | 100.0 / 2.00s | 100.0 / 2.00s |
| gyro_spike | KinematicConsistency | 0.502 [0.484, 0.520] | 0.000 | 0.001 | 0/12 | - | - |
| gyro_spike | ArDynamicsResidual | 0.912 [0.902, 0.923] | 0.825 | 0.828 | 12/12 | 0.0 / 0.00s | 0.0 / 0.00s |
| gyro_spike | ConformalFusion | 1.000 [1.000, 1.000] | 1.000 | 1.000 | 12/12 | 0.0 / 0.00s | 0.0 / 0.00s |
| latent_collapse | OodCore (latent spread) | 0.987 [0.983, 0.990] | 0.961 | 0.962 | 12/12 | 12.0 / 0.24s | 15.4 / 0.31s |
| latent_collapse | StaleSignal (exact) | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| latent_collapse | ChannelBounds (z-score) | 0.534 [0.517, 0.550] | 0.000 | 0.001 | 0/12 | - | - |
| latent_collapse | FirstDiffJump | 0.518 [0.502, 0.535] | 0.000 | 0.002 | 0/12 | - | - |
| latent_collapse | CusumDrift | 0.528 [0.513, 0.540] | 0.000 | 0.000 | 0/12 | - | - |
| latent_collapse | WindowedRepeat | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| latent_collapse | ClippingSaturation | 0.510 [0.505, 0.517] | 0.000 | 0.000 | 0/12 | - | - |
| latent_collapse | RoughnessVariance | 0.474 [0.457, 0.489] | 0.000 | 0.000 | 0/12 | - | - |
| latent_collapse | ShrinkageMahalanobis (sensor) | 0.501 [0.486, 0.520] | 0.000 | 0.000 | 0/12 | - | - |
| latent_collapse | ShrinkageMahalanobis (latent) | 0.486 [0.466, 0.505] | 0.011 | 0.022 | 1/12 | 38.0 / 0.76s | 38.0 / 0.76s |
| latent_collapse | TwoSidedSpread (latent) | 0.981 [0.976, 0.986] | 0.961 | 0.959 | 12/12 | 12.0 / 0.24s | 15.4 / 0.31s |
| latent_collapse | KinematicConsistency | 0.463 [0.447, 0.481] | 0.000 | 0.001 | 0/12 | - | - |
| latent_collapse | ArDynamicsResidual | 0.477 [0.462, 0.495] | 0.000 | 0.001 | 1/12 | 70.0 / 1.40s | 70.0 / 1.40s |
| latent_collapse | ConformalFusion | 0.980 [0.975, 0.985] | 0.957 | 0.958 | 12/12 | 13.0 / 0.26s | 16.4 / 0.33s |
| latent_shift | OodCore (latent spread) | 0.454 [0.436, 0.474] | 0.000 | 0.003 | 1/12 | 164.0 / 3.28s | 164.0 / 3.28s |
| latent_shift | StaleSignal (exact) | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| latent_shift | ChannelBounds (z-score) | 0.491 [0.475, 0.508] | 0.000 | 0.001 | 0/12 | - | - |
| latent_shift | FirstDiffJump | 0.492 [0.476, 0.510] | 0.000 | 0.001 | 1/12 | 219.0 / 4.38s | 219.0 / 4.38s |
| latent_shift | CusumDrift | 0.495 [0.481, 0.509] | 0.000 | 0.000 | 0/12 | - | - |
| latent_shift | WindowedRepeat | 0.500 [0.500, 0.500] | 0.000 | 0.000 | 0/12 | - | - |
| latent_shift | ClippingSaturation | 0.499 [0.493, 0.504] | 0.000 | 0.000 | 0/12 | - | - |
| latent_shift | RoughnessVariance | 0.511 [0.494, 0.526] | 0.000 | 0.000 | 0/12 | - | - |
| latent_shift | ShrinkageMahalanobis (sensor) | 0.494 [0.479, 0.511] | 0.000 | 0.001 | 0/12 | - | - |
| latent_shift | ShrinkageMahalanobis (latent) | 1.000 [1.000, 1.000] | 0.999 | 0.999 | 12/12 | 0.0 / 0.00s | 1.0 / 0.02s |
| latent_shift | TwoSidedSpread (latent) | 0.538 [0.520, 0.555] | 0.075 | 0.077 | 11/12 | 0.0 / 0.00s | 9.5 / 0.19s |
| latent_shift | KinematicConsistency | 0.477 [0.460, 0.496] | 0.000 | 0.001 | 0/12 | - | - |
| latent_shift | ArDynamicsResidual | 0.474 [0.459, 0.493] | 0.001 | 0.008 | 2/12 | 144.5 / 2.89s | 267.3 / 5.35s |
| latent_shift | ConformalFusion | 1.000 [1.000, 1.000] | 0.999 | 0.998 | 12/12 | 0.0 / 0.00s | 1.0 / 0.02s |
