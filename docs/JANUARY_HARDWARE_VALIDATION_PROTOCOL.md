# January Hardware Validation Protocol (Pre-Registered)

Status: **Pre-registered protocol (natural physical failures NOT YET COLLECTED).**
Deployment mode: **Strictly advisory-only.** PHM publishes and logs `/phm/verdicts` and `/phm/health`; `phm_recovery` remains disabled and disconnected from `/lowcmd` and all motion-command topics throughout every trial. An operator holds the physical remote deadman switch at all times.

## 1. Purpose and Epistemic Provenance Taxonomy

Existing PHM hardware evidence (2026-10-06 through 2026-10-17) validated exact-freeze and liveness detection on a Unitree GO2, while offline replay on recorded Phoenix walking runs exposed that exact-freeze detectors miss sensor drift, clipping, spikes, and noisy holds. Subsequent offline C++ work introduced temporal, distributional, dynamics-consistency, and split-conformal fusion detectors (`phm_core`), evaluated on synthetic multi-fault streams and on offline fault replay over recorded hardware runs.

To prevent conflating simulation, offline replay, and real physical failures, all PHM claims follow a four-tier provenance taxonomy:

| Tier | Data Source | Fault Mechanism | Current Status |
|---|---|---|---|
| **Tier 1: Synthetic** | Seeded C++ coupled telemetry (`phm_fault_benchmark`) | Synthetic severity sweeps (11 classes) | Collected, CI-reproduced |
| **Tier 2: Recorded Hardware Replay (Clean)** | Recorded GO2 Phoenix sessions (in-control stand + walk) | No fault (clean FA/h measurement) | Collected (short sessions, 69.5 s total) |
| **Tier 3: Injected Faults on Hardware Replay** | Recorded GO2 Phoenix telemetry (`phm_go2_fault_eval`) | Offline synthetic sensor corruption (11 classes) | Collected (chronological holdout) |
| **Tier 4: Natural Physical Failures** | Live GO2 walking policy under physical disturbances | Natural friction, payload, push, and slope faults | **NOT YET COLLECTED (this protocol)** |

This protocol governs the collection and analysis of **Tier 2 (long-duration clean)** and **Tier 4 (natural physical failure)** evidence on the GO2 in January.

## 2. Pre-Registered Hypotheses and Pass/Fail Gates

All detector configurations, feature subsets, and calibration rules are frozen prior to data collection. Evaluation runs use the frozen calibration artifact with zero recalibration or threshold tuning on held-out sessions.

- **H1 (Long-duration clean false-alarm budget):** On >= 30 minutes (>= 90,000 ticks at 50 Hz) of held-out clean multi-gait operation (standing, walking, turning, starting, stopping), `ConformalFusion` calibrated strictly on disjoint prior sessions achieves:
  - Total false-alarm rate <= 2.0 episodes/hour (stretch target <= 1.0 FA/h).
  - Zero false `STOP` verdicts (0 of >= 90,000 ticks).
  - Frame-level violation rate <= 0.10%.
- **H2 (Offline non-exact fault generalization on longer recordings):** Replaying the 8 non-exact fault classes from `phm_go2_fault_eval` on the January held-out sessions yields >= 75% active-episode detection for `ConformalFusion` (vs <= 15% for exact `StaleSignal` + `OodCore`), while preserving >= 95% detection on exact freezes.
- **H3 (Natural physical disturbance sensitivity):** Across controlled physical disturbances that induce gait destabilization (defined a priori as body roll/pitch > 15 deg, abrupt height drop > 0.08 m, or operator deadman abort), `ConformalFusion` raises an advisory `DEGRADED` or higher verdict before or within 0.50 s of destabilization onset in >= 70% of destabilizing trials, achieving a strictly higher detection rate than the existing `OodCore` + `StaleSignal` baseline (paired McNemar test, alpha = 0.05).
- **H4 (Onboard real-time compute budget):** Running the full C++ detector suite (`FirstDiffJump`, `CusumDrift`, `WindowedRepeat`, `ClippingSaturation`, `RoughnessVariance`, `ShrinkageMahalanobis`, `TwoSidedSpread`, `KinematicConsistency`, `ArDynamicsResidual`, and `ConformalFusion`) onboard at 50 Hz maintains:
  - Per-tick detector compute p99 <= 100 us (< 0.5% of one onboard core).
  - Zero increase in policy tick deadline misses (dt > 25 ms rate within baseline variance).
- **H5 (Conformal calibration validity):** On held-out clean sessions collected under nominal floor conditions, the empirical per-frame exceedance rate of `ConformalFusion` at `threshold_margin = 1.0` falls within the finite-sample conformal expectation (or explicitly quantifies cross-session distribution shift if exceeded, motivating the pre-specified `threshold_margin = 1.5` deployment artifact).

## 3. Session Structure and Zero-Leakage Data Splits

Every calibration and evaluation block is recorded in **physically separate sessions** (separate policy restarts and, where practical, separate battery cycles) to prevent temporal autocorrelation or same-run posture leakage:

| Block | Role | Minimum Duration / Ticks (50 Hz) | Motion Profile | Used For |
|---|---|---|---|---|
| **Block A (`cal_fit`)** | Model parameter fit | >= 10 min (30,000 ticks, >= 3 runs) | Stand, 0.2 to 0.5 m/s forward/back, +-0.5 rad/s turns, >= 30 start/stop cycles | Fit channel scales, Ledoit-Wolf covariance, AR dynamics `(A, B, c)`, kinematic scales, `OodCore` spread |
| **Block B (`cal_thresh`)** | Conformal threshold calibration | >= 10 min (30,000 ticks, >= 3 runs, disjoint from A) | Same nominal envelope as Block A | Fit `ConformalFusion` per-detector conformal order statistics and freeze threshold manifest (SHA-256 hashed before Block C/D) |
| **Block C (`eval_clean`)** | Held-out clean evaluation | >= 30 min (90,000 ticks, >= 6 runs, disjoint from A and B) | Nominal standing, walking, turning, repeated stops, continuous figure-8 paths | Measure clean FA/h, false `STOP` count, frame FPR, onboard CPU, and tick timing |
| **Block D (`eval_natural`)** | Natural failure trials | 55 controlled trials across 4 disturbance protocols | See Section 4 | Measure natural failure TPR, lead/lag latency, AUROC, and dominant-detector attribution |

**Zero-leakage rule:** Block A and Block B are processed offline to produce a single immutable calibration file (`cal_manifest.json` + binary parameter snapshot) whose SHA-256 checksum is logged BEFORE Block C and Block D begin. Neither Block C nor Block D may be used to adjust thresholds, window lengths, or feature weights. Any post-hoc re-tuning must be labeled explicitly as exploratory and validated on a fresh held-out block.

## 4. Natural-Failure Trial Protocols (Block D)

All Block D trials execute inside a cleared indoor test bay with soft perimeter barriers and an operator holding the hardware remote stop. Each trial begins with >= 5 s of nominal standing and >= 5 s of nominal walking before disturbance entry so pre-disturbance clean behavior is recorded in the same run.

### D1: Friction Mismatch (10 trials + 5 matched nominal controls)
- **Protocol:** Robot walks at 0.30 m/s across a high-friction rubber mat onto a secured low-friction polyethylene sheet (or lightly dusted smooth tile, static friction coefficient <= 0.25) for 2.0 m.
- **Expected signal path:** Foot slip breaks `(q, dq)` vs commanded action consistency (`ArDynamicsResidual`, `ShrinkageMahalanobis`) and perturbs torso angular velocity (`RoughnessVariance`, `CusumDrift`).
- **Ground-truth onset:** Synchronized overhead/side camera frame timestamp when front feet cross the marked surface boundary.

### D2: Unmodeled Payload (20 trials: 10 at +1.5 kg, 10 at +3.0 kg)
- **Protocol:** Secured non-shifting torso ballast (+1.5 kg moderate, +3.0 kg heavy, within manufacturer payload ratings) mounted centered on the dorsal rail prior to stand-up, followed by a 10 s walk + turn + stop sequence.
- **Expected signal path:** Sustained joint torque/position tracking offset (`CusumDrift`, `ArDynamicsResidual`) and latent shift (`ShrinkageMahalanobis`).
- **Ground-truth onset:** Present from policy engagement (`t = 0`); compared against matched unloaded nominal walks in Block C.

### D3: External Push Disturbances (15 trials: 5 standing, 10 walking)
- **Protocol:** Controlled lateral or longitudinal impulse delivered to the torso using a padded push rod (repeatable gentle-to-moderate push, aborted immediately if tilt exceeds safety limit).
- **Expected signal path:** Immediate angular-rate and joint-velocity prediction residual (`ArDynamicsResidual`, `FirstDiffJump`, `ShrinkageMahalanobis`).
- **Ground-truth onset:** Contact timestamp from synchronized video and IMU linear-acceleration peak (> 3 sigma above walking baseline).

### D4: Slope / Terrain Perturbation (10 trials: 5 ascent, 5 descent)
- **Protocol:** Traversal of a rigid, non-slip 8 to 12 deg incline ramp (or layered compliant foam walkway) at 0.25 to 0.30 m/s.
- **Expected signal path:** Pitch/gravity shift and stance-phase kinematic/dynamics residual (`CusumDrift`, `ArDynamicsResidual`, `ShrinkageMahalanobis`).
- **Ground-truth onset:** Marked ramp-entry line crossed by front feet.

## 5. Logging, Metrics, and Statistical Analysis Plan

### Synchronized Artifacts Recorded Per Trial
1. Control-loop parquet/NPZ log at 50 Hz: `timestamp_s`, `gyro[3]`, `quat[4]`, `q[12]`, `dq[12]`, `cmd[3]`, `action[12]`, `latent[384]`, `tick_duration_ms`.
2. ROS 2 bag of `/phm/verdicts`, `/phm/health`, and process CPU/RSS telemetry.
3. External ground-truth log: trial ID, condition, disturbance onset timestamp, destabilization/abort flag, and operator notes.

### Primary Quantitative Metrics
- **Clean held-out false alarms:** Distinct alarm episodes per hour (FA/h) with Poisson 95% confidence interval, plus raw violating tick count and false `STOP` count.
- **Disturbance detection:** Trial-level detection rate (`k / N`) with Clopper-Pearson exact binomial 95% CI, frame-level AUROC with stratified bootstrap 95% CI (1,000 resamples), and TPR at fixed clean FA/h operating points.
- **Lead / detection latency:** Median and p95 time (in ticks and seconds) from disturbance onset to first advisory alarm, plus lead time before destabilization (negative = early warning before destabilization; positive = lag after destabilization).
- **Attribution breakdown:** Fraction of true detections triggered by each component detector (`dominant_name` in `ConformalFusionDetector`), verifying which physical signals carry genuine predictive value on real hardware.
- **Compute overhead:** Median and p99 per-tick execution time (us) and onboard CPU percentage.

## 6. Advisory-Only Safety and Operational Stop Criteria

1. **No closed-loop actuation:** Prior to completing every trial in Blocks A through D and passing H1 through H4, PHM shall NOT be connected to `/lowcmd`, `/cmd_vel`, or any sport-mode stop command.
2. **Immediate trial abort criteria (hardware safety):** Any single trial is aborted immediately via the operator's physical remote deadman if:
   - Body roll or pitch exceeds 25 deg, or the robot risks contacting bay walls/obstacles.
   - Policy control loop experiences > 3 consecutive late ticks (> 30 ms) or any watchdog overrun.
   - Motor temperature or battery voltage breaches manufacturer operating limits.
3. **Protocol halt criteria (scientific / engineering):** The campaign pauses for root-cause investigation before continuing if:
   - Onboard PHM CPU usage exceeds 5% of one core or causes measurable policy tick jitter regression.
   - Clean Block C false-alarm rate exceeds 10 FA/h (indicating severe calibration mismatch or logging corruption).
   - Offline parity check between logged `/policy/embedding` and replayed policy latents exceeds 1e-4 max absolute difference.
4. **Promotion criteria (future work, not part of January campaign):** Any future proposal to transition PHM from advisory-only to active fallback recovery requires passing all H1 through H5 gates in this protocol PLUS a separate safety review and hardware-in-the-loop recovery qualification.
