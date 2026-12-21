// Copyright 2026 Yusuf Guenena. MIT License.
// phm_fault_benchmark: reproducible zero-leakage C++ evaluation of PHM
// temporal, distributional, dynamics-consistency, and conformal-fusion
// detectors against existing PHM detectors (OodCore rolling-spread and
// exact-repeat StaleSignal) and simple baselines across 11 fault classes
// (severity sweeps) on synthetic coupled sensor + action + latent streams.
//
// Zero-leakage split protocol:
//   1. cal_fit    (seed S):     fits all detector parameters (means, scales,
//                               Ledoit-Wolf covariance, AR dynamics, spread)
//   2. cal_thresh (seed S + 1): strictly disjoint out-of-sample split used ONLY
//                               to calibrate per-detector and fusion thresholds
//   3. eval_clean (seed S + 2): held-out clean stream measuring actual FA/h
//   4. eval_fault (seeds S+10+): held-out episodes across all fault severities
//
// Outputs:
//   <out-dir>/results_multifault.csv
//   <out-dir>/RESULTS_MULTIFAULT.md
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "phm_bench/bench.hpp"
#include "phm_core/adapters.hpp"
#include "phm_core/calibration.hpp"
#include "phm_core/distributional_detectors.hpp"
#include "phm_core/format.hpp"
#include "phm_core/fusion.hpp"
#include "phm_core/matrix.hpp"
#include "phm_core/numerics.hpp"
#include "phm_core/numpy_random.hpp"
#include "phm_core/ood_core.hpp"
#include "phm_core/signal_detectors.hpp"
#include "phm_core/spread_backend.hpp"

using phm_core::Matrix;
using phm_core::fmt::fixed;

namespace
{

constexpr std::size_t kGyroDim = 3;
constexpr std::size_t kJointDim = 12;
constexpr std::size_t kSensorDim = kGyroDim + 2 * kJointDim;  // 27
constexpr std::size_t kLatentDim = 64;
constexpr std::size_t kFlCalfIdx = 8;
constexpr std::size_t kPeriodTicks = 25;
constexpr double kDt = 0.02;  // 50 Hz
constexpr std::size_t kWarmup = 50;

struct TelemetryStream
{
  Matrix sensors;  // T x 27: gyro(0..2), q(3..14), dq(15..26)
  Matrix action;   // T x 12
  Matrix latent;   // T x 64
};

// Fixed deterministic projection matrix (27 + 12 -> 64) for coupling the
// synthetic policy latent to sensor observations and actions.
Matrix make_latent_projection()
{
  phm_core::numpy_random::Generator rng(1337);
  Matrix w(kSensorDim + kJointDim, kLatentDim, 0.0);
  const double scale = 1.0 / std::sqrt(static_cast<double>(kSensorDim + kJointDim));
  for (std::size_t r = 0; r < w.rows; ++r) {
    for (std::size_t c = 0; c < w.cols; ++c) {
      w(r, c) = rng.standard_normal() * scale;
    }
  }
  return w;
}

// Generate a synthetic 50 Hz quadruped-like coupled stream alternating between
// standing and walking gait segments, obeying physical q/dq integration and
// closed-loop action-to-velocity dynamics.
TelemetryStream generate_telemetry(
  std::size_t n_ticks, uint64_t seed, const Matrix & proj)
{
  phm_core::numpy_random::Generator rng(seed);
  TelemetryStream out;
  out.sensors = Matrix(n_ticks, kSensorDim, 0.0);
  out.action = Matrix(n_ticks, kJointDim, 0.0);
  out.latent = Matrix(n_ticks, kLatentDim, 0.0);

  std::vector<double> g(kGyroDim, 0.0);
  std::vector<double> q(kJointDim, 0.0);
  std::vector<double> dq(kJointDim, 0.0);
  std::vector<double> act(kJointDim, 0.0);
  std::vector<double> z_ar(kLatentDim, 0.0);

  // Randomize initial gait phase slightly per episode/split.
  const double phase0 = rng.random() * 6.283185307179586;

  for (std::size_t t = 0; t < n_ticks; ++t) {
    const double tt = static_cast<double>(t) * kDt;
    // Smooth walking envelope alternating stand (0.15) and walk (1.0).
    const double gait_env = 0.575 + 0.425 * std::sin(2.0 * 3.141592653589793 * 0.12 * tt + phase0);
    const double gait_omega = 2.0 * 3.141592653589793 * 1.4;

    // 1. Body angular velocity: smooth AR(1) + gait sway.
    for (std::size_t i = 0; i < kGyroDim; ++i) {
      const double freq = (i == 0) ? 1.0 : (i == 1 ? 1.4 : 0.7);
      const double amp = (i == 2) ? 0.18 : 0.28;
      const double target = gait_env * amp * std::sin(gait_omega * freq * tt +
          phase0 + 0.9 * static_cast<double>(i));
      g[i] = 0.88 * g[i] + 0.12 * target + 0.012 * rng.standard_normal();
      out.sensors(t, i) = g[i];
    }

    // 2. Joint dynamics coupled to previous action + smooth gait reference.
    for (std::size_t m = 0; m < kJointDim; ++m) {
      const double leg_phase = phase0 + (m % 4) * 1.57079632679;
      const double q_ref = gait_env * (m >= 8 ? 0.35 : 0.22) *
        std::sin(gait_omega * tt + leg_phase);
      const double dq_prev = dq[m];
      // Closed-loop PD-like velocity driven by previous action.
      const double dq_target = 6.0 * (act[m] - q[m]);
      dq[m] = 0.78 * dq[m] + 0.22 * dq_target + 0.04 * rng.standard_normal();
      if (t > 0) {
        q[m] += 0.5 * (dq[m] + dq_prev) * kDt;
      }
      // Small encoder quantization/noise on logged q and dq.
      out.sensors(t, 3 + m) = q[m] + 0.0002 * rng.standard_normal();
      out.sensors(t, 15 + m) = dq[m] + 0.015 * rng.standard_normal();
      // Policy action tracks gait reference with smooth damping.
      act[m] = 0.85 * act[m] + 0.15 * (q_ref - 0.05 * dq[m] + 0.08 * g[m % 3]) +
        0.006 * rng.standard_normal();
      out.action(t, m) = act[m];
    }

    // 3. Coupled 64-D policy latent: tanh(proj * [sensors, action]) + AR(1).
    for (std::size_t k = 0; k < kLatentDim; ++k) {
      double acc = 0.0;
      for (std::size_t j = 0; j < kSensorDim; ++j) {
        acc += out.sensors(t, j) * proj(j, k);
      }
      for (std::size_t m = 0; m < kJointDim; ++m) {
        acc += out.action(t, m) * proj(kSensorDim + m, k);
      }
      z_ar[k] = 0.82 * z_ar[k] + std::sqrt(1.0 - 0.82 * 0.82) * 0.35 * rng.standard_normal();
      out.latent(t, k) = std::tanh(0.6 * acc) + z_ar[k];
    }
  }
  return out;
}

TelemetryStream inject_fault(
  const TelemetryStream & clean, const std::string & fault, double sev, std::size_t onset,
  const Matrix & proj, phm_core::numpy_random::Generator & rng)
{
  TelemetryStream out = clean;
  const std::size_t n = out.sensors.rows;
  bool sensor_modified = false;

  if (fault == "exact_freeze") {
    sensor_modified = true;
    for (std::size_t t = onset + 1; t < n; ++t) {
      for (std::size_t c = 0; c < kSensorDim; ++c) {
        out.sensors(t, c) = clean.sensors(onset, c);
      }
      for (std::size_t k = 0; k < kLatentDim; ++k) {
        out.latent(t, k) = clean.latent(onset, k);
      }
    }
    return out;
  } else if (fault == "intermittent_freeze") {
    sensor_modified = true;
    const std::size_t hold = static_cast<std::size_t>(std::llround(sev));
    for (std::size_t s = onset; s < n; s += kPeriodTicks) {
      const std::size_t e = std::min(n, s + hold);
      for (std::size_t t = s + 1; t < e; ++t) {
        for (std::size_t c = 0; c < kSensorDim; ++c) {
          out.sensors(t, c) = out.sensors(s, c);
        }
      }
    }
  } else if (fault == "gyro_drift") {
    sensor_modified = true;
    for (std::size_t t = onset; t < n; ++t) {
      const double add = sev * static_cast<double>(t - onset) * kDt;
      for (std::size_t i = 0; i < kGyroDim; ++i) {
        out.sensors(t, i) += add;
      }
    }
  } else if (fault == "joint_drift") {
    sensor_modified = true;
    for (std::size_t t = onset; t < n; ++t) {
      out.sensors(t, 3 + kFlCalfIdx) += sev * static_cast<double>(t - onset) * kDt;
    }
  } else if (fault == "gyro_clip") {
    sensor_modified = true;
    for (std::size_t t = onset; t < n; ++t) {
      for (std::size_t i = 0; i < kGyroDim; ++i) {
        out.sensors(t, i) = std::max(-sev, std::min(sev, out.sensors(t, i)));
      }
    }
  } else if (fault == "joint_dq_clip") {
    sensor_modified = true;
    for (std::size_t t = onset; t < n; ++t) {
      const std::size_t c = 15 + kFlCalfIdx;
      out.sensors(t, c) = std::max(-sev, std::min(sev, out.sensors(t, c)));
    }
  } else if (fault == "gyro_stuck_noisy") {
    sensor_modified = true;
    for (std::size_t t = onset; t < n; ++t) {
      for (std::size_t i = 0; i < kGyroDim; ++i) {
        out.sensors(t, i) = clean.sensors(onset, i) + sev * rng.standard_normal();
      }
    }
  } else if (fault == "joint_stuck_noisy") {
    sensor_modified = true;
    for (std::size_t t = onset; t < n; ++t) {
      out.sensors(t, 3 + kFlCalfIdx) =
        clean.sensors(onset, 3 + kFlCalfIdx) + sev * rng.standard_normal();
      out.sensors(t, 15 + kFlCalfIdx) =
        clean.sensors(onset, 15 + kFlCalfIdx) + 50.0 * sev * rng.standard_normal();
    }
  } else if (fault == "gyro_spike") {
    sensor_modified = true;
    for (std::size_t t = onset; t < n; t += kPeriodTicks) {
      for (std::size_t i = 0; i < kGyroDim; ++i) {
        out.sensors(t, i) += sev;
      }
    }
  } else if (fault == "latent_collapse") {
    // Pure policy-internal variance collapse around the onset latent anchor.
    for (std::size_t t = onset; t < n; ++t) {
      for (std::size_t k = 0; k < kLatentDim; ++k) {
        out.latent(t, k) = clean.latent(onset, k) + sev * rng.standard_normal();
      }
    }
  } else if (fault == "latent_shift") {
    // Pure policy-internal distributional mean shift in latent space.
    for (std::size_t t = onset; t < n; ++t) {
      for (std::size_t k = 0; k < kLatentDim; ++k) {
        const double dir = (k % 2 == 0) ? 1.0 : -1.0;
        out.latent(t, k) = clean.latent(t, k) + dir * sev * 0.35;
      }
    }
  } else {
    throw std::invalid_argument("unknown fault: " + fault);
  }

  // Propagate sensor delta smoothly into the coupled latent stream.
  if (sensor_modified) {
    for (std::size_t t = onset; t < n; ++t) {
      for (std::size_t k = 0; k < kLatentDim; ++k) {
        double d_acc = 0.0;
        for (std::size_t j = 0; j < kSensorDim; ++j) {
          d_acc += (out.sensors(t, j) - clean.sensors(t, j)) * proj(j, k);
        }
        out.latent(t, k) = clean.latent(t, k) + 0.5 * std::tanh(d_acc);
      }
    }
  }
  return out;
}

double tpr_at_fpr(
  const std::vector<double> & neg, const std::vector<double> & pos, double fpr_target)
{
  std::vector<double> fin_neg;
  fin_neg.reserve(neg.size());
  for (double v : neg) {
    if (std::isfinite(v)) {
      fin_neg.push_back(v);
    }
  }
  if (fin_neg.empty()) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double thr = phm_core::quantile(fin_neg, 1.0 - fpr_target);
  std::size_t hits = 0;
  std::size_t total = 0;
  for (double v : pos) {
    if (std::isfinite(v)) {
      ++total;
      if (v > thr) {
        ++hits;
      }
    }
  }
  return total > 0 ? static_cast<double>(hits) / static_cast<double>(total) :
         std::numeric_limits<double>::quiet_NaN();
}

int count_alarm_episodes(const std::vector<double> & scores, double thr, std::size_t warmup)
{
  int eps = 0;
  bool active = false;
  for (std::size_t t = warmup; t < scores.size(); ++t) {
    const bool hit = std::isfinite(scores[t]) && scores[t] > thr;
    if (hit && !active) {
      ++eps;
    }
    active = hit;
  }
  return eps;
}

struct BenchmarkSuite
{
  std::vector<std::string> names;
  double ood_threshold = 0.0;
  phm_core::ChannelBoundsDetector bounds;
  phm_core::FirstDiffJumpDetector jump;
  phm_core::CusumDriftDetector cusum;
  phm_core::EwmaDriftDetector ewma;
  phm_core::WindowedRepeatDetector win_repeat;
  phm_core::ClippingSaturationDetector clip_sat;
  phm_core::RoughnessVarianceDetector rough_var;
  phm_core::ShrinkageMahalanobisDetector maha_sensor;
  phm_core::ShrinkageMahalanobisDetector maha_latent;
  phm_core::TwoSidedSpreadDetector spread_latent;
  phm_core::DynamicsConsistencyDetector dyn_kin;
  phm_core::DynamicsConsistencyDetector dyn_ar;
  std::unique_ptr<phm_core::ConformalFusionDetector> fusion;
  std::vector<double> thresholds;

  // Fusion combines complementary sensor, dynamics, and latent detectors:
  //   3: FirstDiffJump, 4: CusumDrift, 6: WindowedRepeat, 7: ClippingSaturation,
  //   8: RoughnessVariance, 9: ShrinkageMahalanobis (sensor),
  //  10: ShrinkageMahalanobis (latent), 11: TwoSidedSpread (latent),
  //  12: KinematicConsistency, 13: ArDynamicsResidual
  std::vector<std::size_t> fusion_idx = {3, 4, 6, 7, 8, 9, 10, 11, 12, 13};

  BenchmarkSuite()
  : names({
        "OodCore (latent spread)",
        "StaleSignal (exact)",
        "ChannelBounds (z-score)",
        "FirstDiffJump",
        "CusumDrift",
        "EwmaDrift",
        "WindowedRepeat",
        "ClippingSaturation",
        "RoughnessVariance",
        "ShrinkageMahalanobis (sensor)",
        "ShrinkageMahalanobis (latent)",
        "TwoSidedSpread (latent)",
        "KinematicConsistency",
        "ArDynamicsResidual",
        "ConformalFusion"})
  {}

  std::vector<double> score_ood_core(const Matrix & latent) const
  {
    phm_core::OodConfig cfg;
    cfg.window = 30;
    cfg.threshold = ood_threshold;
    cfg.min_consecutive = 3;
    phm_core::OodCore core(cfg, phm_core::make_plain_backend());
    std::vector<double> out(latent.rows, std::numeric_limits<double>::quiet_NaN());
    std::vector<float> frame(latent.cols);
    for (std::size_t t = 0; t < latent.rows; ++t) {
      for (std::size_t c = 0; c < latent.cols; ++c) {
        frame[c] = static_cast<float>(latent(t, c));
      }
      core.update(frame, "bench");
      if (core.has_spread()) {
        out[t] = ood_threshold - core.last_spread();  // > 0 means below threshold
      }
    }
    return out;
  }

  static std::vector<double> score_exact_stale(const Matrix & sensors)
  {
    std::vector<phm_core::StaleGroup> groups{{"gyro", {0, 1, 2}, 5}};
    for (std::size_t m = 0; m < kJointDim; ++m) {
      groups.push_back({"motor" + std::to_string(m), {3 + m, 15 + m}, 12});
    }
    phm_core::StaleSignalAdapter det("/lowstate", groups);
    phm_core::StaleSignalSample s{"/lowstate", std::vector<double>(kSensorDim, 0.0)};
    std::vector<double> out(sensors.rows, 0.0);
    for (std::size_t t = 0; t < sensors.rows; ++t) {
      for (std::size_t c = 0; c < kSensorDim; ++c) {
        s.values[c] = sensors(t, c);
      }
      det.update(s);
      double worst = 0.0;
      for (std::size_t g = 0; g < groups.size(); ++g) {
        worst = std::max(
          worst, static_cast<double>(det.run(g)) / static_cast<double>(groups[g].max_repeats));
      }
      out[t] = worst;
    }
    return out;
  }

  void fit(const TelemetryStream & cal_fit, const TelemetryStream & cal_thresh, double target_fpr)
  {
    ood_threshold = phm_core::calibrate_threshold(
      phm_core::rolling_spread(cal_fit.latent, 30), 1.0);

    bounds = phm_core::ChannelBoundsDetector({1e-4, true});
    bounds.fit(cal_fit.sensors);

    jump = phm_core::FirstDiffJumpDetector({1e-4});
    jump.fit(cal_fit.sensors);

    cusum = phm_core::CusumDriftDetector({1.8, 0.975, 1e-3});
    cusum.fit(cal_fit.sensors);

    ewma = phm_core::EwmaDriftDetector({0.05, 1e-3});
    ewma.fit(cal_fit.sensors);

    phm_core::WindowedRepeatConfig wrc;
    wrc.window = 50;
    wrc.groups.push_back({0, 1, 2});
    for (std::size_t m = 0; m < kJointDim; ++m) {
      wrc.groups.push_back({3 + m, 15 + m});
    }
    win_repeat = phm_core::WindowedRepeatDetector(wrc);
    win_repeat.fit(cal_fit.sensors);

    clip_sat = phm_core::ClippingSaturationDetector({30, 1e-6, 1e-4});
    clip_sat.fit(cal_fit.sensors);

    rough_var = phm_core::RoughnessVarianceDetector({30, 1e-7, 0.04});
    rough_var.fit(cal_fit.sensors);

    maha_sensor = phm_core::ShrinkageMahalanobisDetector({-1.0, 1e-5, 0.25});
    maha_sensor.fit(cal_fit.sensors);

    maha_latent = phm_core::ShrinkageMahalanobisDetector({-1.0, 1e-5, 0.25});
    maha_latent.fit(cal_fit.latent);

    spread_latent = phm_core::TwoSidedSpreadDetector({30, 1e-8});
    spread_latent.fit(cal_fit.latent);

    phm_core::DynamicsConsistencyConfig kcc;
    kcc.dt = kDt;
    kcc.q_indices.resize(kJointDim);
    kcc.dq_indices.resize(kJointDim);
    for (std::size_t m = 0; m < kJointDim; ++m) {
      kcc.q_indices[m] = 3 + m;
      kcc.dq_indices[m] = 15 + m;
    }
    kcc.kin_cusum_allowance = 0.85;
    kcc.kin_cusum_decay = 0.98;
    kcc.rms_window = 20;
    kcc.enable_kinematic = true;
    kcc.enable_ar_dynamics = false;
    kcc.enable_action_jitter = false;
    dyn_kin = phm_core::DynamicsConsistencyDetector(kcc);
    dyn_kin.fit(cal_fit.sensors);

    phm_core::DynamicsConsistencyConfig acc;
    acc.dt = kDt;
    acc.ridge_reg = 2e-2;
    acc.rms_window = 20;
    acc.enable_kinematic = false;
    acc.enable_ar_dynamics = true;
    acc.enable_action_jitter = true;
    dyn_ar = phm_core::DynamicsConsistencyDetector(acc);
    dyn_ar.fit(cal_fit.sensors, cal_fit.action);

    // Strictly out-of-sample threshold + conformal calibration on cal_thresh.
    const auto cal_base = score_base(cal_thresh);
    const std::size_t n_base = names.size() - 1;
    std::vector<std::vector<double>> cal_trimmed(n_base);
    for (std::size_t d = 0; d < n_base; ++d) {
      cal_trimmed[d].assign(cal_base[d].begin() + kWarmup, cal_base[d].end());
    }

    std::vector<std::string> fnames;
    std::vector<std::vector<double>> fcal;
    for (std::size_t idx : fusion_idx) {
      fnames.push_back(names[idx]);
      fcal.push_back(cal_trimmed[idx]);
    }
    phm_core::ConformalFusionConfig fcfg;
    fcfg.ref_quantile = 0.99;
    fcfg.target_fpr = target_fpr;
    fcfg.scale_floor = 1e-4;
    fcfg.threshold_margin = 1.25;
    fusion = std::make_unique<phm_core::ConformalFusionDetector>(fnames, fcfg);
    fusion->fit_calibration(fcal);

    thresholds.assign(names.size(), 1.0);
    thresholds[1] = 1.0;  // StaleSignal deployed run > max_repeats (5 / 12)
    for (std::size_t d = 0; d < n_base; ++d) {
      if (d == 1) {
        continue;
      }
      std::vector<double> fin;
      for (double v : cal_trimmed[d]) {
        if (std::isfinite(v)) {
          fin.push_back(v);
        }
      }
      std::sort(fin.begin(), fin.end());
      const std::size_t nf = fin.size();
      const double rank = std::ceil(static_cast<double>(nf + 1) * (1.0 - target_fpr));
      const std::size_t idx = std::min(
        nf - 1, static_cast<std::size_t>(std::max(1.0, rank)) - 1);
      thresholds[d] = fin[idx];
    }
    thresholds[n_base] = fusion->alarm_threshold();
  }

  std::vector<std::vector<double>> score_base(const TelemetryStream & ts)
  {
    std::vector<std::vector<double>> out;
    out.reserve(14);
    out.push_back(score_ood_core(ts.latent));
    out.push_back(score_exact_stale(ts.sensors));
    out.push_back(bounds.score_stream(ts.sensors));
    out.push_back(jump.score_stream(ts.sensors));
    out.push_back(cusum.score_stream(ts.sensors));
    out.push_back(ewma.score_stream(ts.sensors));
    out.push_back(win_repeat.score_stream(ts.sensors));
    out.push_back(clip_sat.score_stream(ts.sensors));
    out.push_back(rough_var.score_stream(ts.sensors));
    out.push_back(maha_sensor.score_stream(ts.sensors));
    out.push_back(maha_latent.score_stream(ts.latent));
    out.push_back(spread_latent.score_stream(ts.latent));
    out.push_back(dyn_kin.score_stream(ts.sensors));
    out.push_back(dyn_ar.score_stream(ts.sensors, ts.action));
    return out;
  }

  std::vector<std::vector<double>> score_all(const TelemetryStream & ts)
  {
    auto out = score_base(ts);
    std::vector<std::vector<double>> fstreams;
    fstreams.reserve(fusion_idx.size());
    for (std::size_t idx : fusion_idx) {
      fstreams.push_back(out[idx]);
    }
    out.push_back(fusion->score_streams(fstreams));
    return out;
  }

  std::vector<std::pair<double, double>> measure_tick_latencies_us(const TelemetryStream & ts)
  {
    const std::size_t n = std::min<std::size_t>(ts.sensors.rows, 2000);
    std::vector<std::pair<double, double>> res(names.size(), {0.0, 0.0});

    auto time_fn = [&](std::size_t d, auto && fn) {
        std::vector<double> us;
        us.reserve(n - kWarmup);
        for (std::size_t t = 0; t < n; ++t) {
          const auto t0 = std::chrono::steady_clock::now();
          const volatile double v = fn(t);
          const auto t1 = std::chrono::steady_clock::now();
          (void)v;
          if (t >= kWarmup) {
            us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
          }
        }
        res[d] = {phm_core::quantile(us, 0.50), phm_core::quantile(us, 0.99)};
      };

    // 0: OodCore
    {
      phm_core::OodConfig cfg;
      cfg.window = 30;
      cfg.threshold = ood_threshold;
      phm_core::OodCore core(cfg, phm_core::make_plain_backend());
      std::vector<float> frame(kLatentDim);
      time_fn(0, [&](std::size_t t) {
          for (std::size_t c = 0; c < kLatentDim; ++c) {
            frame[c] = static_cast<float>(ts.latent(t, c));
          }
          return core.update(frame, "bench").score;
        });
    }
    // 1: StaleSignal
    {
      std::vector<phm_core::StaleGroup> groups{{"gyro", {0, 1, 2}, 5}};
      for (std::size_t m = 0; m < kJointDim; ++m) {
        groups.push_back({"motor" + std::to_string(m), {3 + m, 15 + m}, 12});
      }
      phm_core::StaleSignalAdapter det("/lowstate", groups);
      phm_core::StaleSignalSample s{"/lowstate", std::vector<double>(kSensorDim, 0.0)};
      time_fn(1, [&](std::size_t t) {
          for (std::size_t c = 0; c < kSensorDim; ++c) {
            s.values[c] = ts.sensors(t, c);
          }
          return det.update(s)->score;
        });
    }
    time_fn(2, [&](std::size_t t) {return bounds.score_frame(ts.sensors.row(t), kSensorDim);});
    jump.reset();
    time_fn(3, [&](std::size_t t) {return jump.score_frame(ts.sensors.row(t), kSensorDim);});
    cusum.reset();
    time_fn(4, [&](std::size_t t) {return cusum.score_frame(ts.sensors.row(t), kSensorDim);});
    ewma.reset();
    time_fn(5, [&](std::size_t t) {return ewma.score_frame(ts.sensors.row(t), kSensorDim);});
    win_repeat.reset();
    time_fn(6, [&](std::size_t t) {return win_repeat.score_frame(ts.sensors.row(t), kSensorDim);});
    clip_sat.reset();
    time_fn(7, [&](std::size_t t) {return clip_sat.score_frame(ts.sensors.row(t), kSensorDim);});
    rough_var.reset();
    time_fn(8, [&](std::size_t t) {return rough_var.score_frame(ts.sensors.row(t), kSensorDim);});
    maha_sensor.reset();
    time_fn(9, [&](std::size_t t) {return maha_sensor.score_frame(ts.sensors.row(t), kSensorDim);});
    maha_latent.reset();
    time_fn(10, [&](std::size_t t) {
        return maha_latent.score_frame(ts.latent.row(t), kLatentDim);
      });
    spread_latent.reset();
    time_fn(11, [&](std::size_t t) {
        return spread_latent.score_frame(ts.latent.row(t), kLatentDim);
      });
    dyn_kin.reset();
    time_fn(12, [&](std::size_t t) {return dyn_kin.score_frame(ts.sensors.row(t), kSensorDim);});
    dyn_ar.reset();
    time_fn(13, [&](std::size_t t) {
        return dyn_ar.score_frame(ts.sensors.row(t), kSensorDim, ts.action.row(t), kJointDim);
      });

    // 14: Full ConformalFusion end-to-end (all 10 component detectors + fusion).
    jump.reset();
    cusum.reset();
    win_repeat.reset();
    clip_sat.reset();
    rough_var.reset();
    maha_sensor.reset();
    maha_latent.reset();
    spread_latent.reset();
    dyn_kin.reset();
    dyn_ar.reset();
    std::vector<double> raw(fusion_idx.size(), 0.0);
    time_fn(14, [&](std::size_t t) {
        const double * s = ts.sensors.row(t);
        const double * a = ts.action.row(t);
        const double * z = ts.latent.row(t);
        raw[0] = jump.score_frame(s, kSensorDim);
        raw[1] = cusum.score_frame(s, kSensorDim);
        raw[2] = win_repeat.score_frame(s, kSensorDim);
        raw[3] = clip_sat.score_frame(s, kSensorDim);
        raw[4] = rough_var.score_frame(s, kSensorDim);
        raw[5] = maha_sensor.score_frame(s, kSensorDim);
        raw[6] = maha_latent.score_frame(z, kLatentDim);
        raw[7] = spread_latent.score_frame(z, kLatentDim);
        raw[8] = dyn_kin.score_frame(s, kSensorDim);
        raw[9] = dyn_ar.score_frame(s, kSensorDim, a, kJointDim);
        return fusion->score_frame(raw).fused_score;
      });
    return res;
  }
};

struct FaultRow
{
  std::string fault;
  std::string detector;
  double auroc = 0.0;
  double auroc_lo = 0.0;
  double auroc_hi = 0.0;
  double tpr_cal = 0.0;
  double tpr_fpr001 = 0.0;
  int det_eps = 0;
  int total_eps = 0;
  double med_lat_ticks = std::numeric_limits<double>::quiet_NaN();
  double p95_lat_ticks = std::numeric_limits<double>::quiet_NaN();
};

std::string csv_escape(const std::string & s)
{
  return s.find(',') == std::string::npos ? s : "\"" + s + "\"";
}

}  // namespace

int main(int argc, char ** argv)
{
  try {
    std::map<std::string, std::string> opt = {
      {"--out-dir", "."},
      {"--seed", "100"},
      {"--n-boot", "400"},
      {"--episodes-per-sev", "4"},
      {"--target-fpr", "0.0002"},
    };
    for (int i = 1; i < argc; i += 2) {
      const std::string k = argv[i];
      if (!opt.count(k) || i + 1 >= argc) {
        std::fprintf(
          stderr,
          "usage: phm_fault_benchmark [--out-dir .] [--seed 100] [--n-boot 400] "
          "[--episodes-per-sev 4] [--target-fpr 0.0002]\n");
        return 2;
      }
      opt[k] = argv[i + 1];
    }
    const std::string out_dir = opt["--out-dir"];
    const uint64_t seed = std::strtoull(opt["--seed"].c_str(), nullptr, 10);
    const int n_boot = std::atoi(opt["--n-boot"].c_str());
    const int eps_per_sev = std::atoi(opt["--episodes-per-sev"].c_str());
    const double target_fpr = std::stod(opt["--target-fpr"]);

    const Matrix proj = make_latent_projection();
    const TelemetryStream cal_fit = generate_telemetry(3000, seed, proj);
    const TelemetryStream cal_thresh = generate_telemetry(5000, seed + 1, proj);
    const TelemetryStream eval_clean = generate_telemetry(10000, seed + 2, proj);

    BenchmarkSuite suite;
    suite.fit(cal_fit, cal_thresh, target_fpr);

    const std::size_t n_det = suite.names.size();
    const auto clean_scores = suite.score_all(eval_clean);
    const double clean_hours = static_cast<double>(eval_clean.sensors.rows - kWarmup) * kDt /
      3600.0;

    std::vector<double> clean_fah(n_det, 0.0);
    std::vector<int> clean_eps(n_det, 0);
    std::vector<int> clean_ticks(n_det, 0);
    std::vector<std::vector<double>> clean_pool(n_det);
    for (std::size_t d = 0; d < n_det; ++d) {
      clean_eps[d] = count_alarm_episodes(clean_scores[d], suite.thresholds[d], kWarmup);
      clean_fah[d] = static_cast<double>(clean_eps[d]) / clean_hours;
      for (std::size_t t = kWarmup; t < clean_scores[d].size(); ++t) {
        const double v = clean_scores[d][t];
        if (std::isfinite(v)) {
          if (v > suite.thresholds[d]) {
            ++clean_ticks[d];
          }
          // Subsample clean pool deterministically (every 4th tick -> ~2487 clean frames)
          // for fast bootstrap CIs while keeping exact FA/h over all 9950 ticks.
          if ((t - kWarmup) % 4 == 0) {
            clean_pool[d].push_back(v);
          }
        }
      }
    }
    const auto tick_us = suite.measure_tick_latencies_us(eval_clean);

    struct FaultDef
    {
      std::string name;
      std::vector<double> severities;
    };
    const std::vector<FaultDef> faults = {
      {"exact_freeze", {1.0}},
      {"intermittent_freeze", {3.0, 8.0, 15.0}},
      {"gyro_drift", {0.1, 0.5, 2.0}},
      {"joint_drift", {0.05, 0.2, 1.0}},
      {"gyro_clip", {0.05, 0.12, 0.20}},
      {"joint_dq_clip", {0.3, 0.8, 1.4}},
      {"gyro_stuck_noisy", {0.005, 0.02, 0.1}},
      {"joint_stuck_noisy", {0.0005, 0.002, 0.01}},
      {"gyro_spike", {1.0, 5.0, 20.0}},
      {"latent_collapse", {0.05, 0.02, 0.005}},
      {"latent_shift", {1.5, 3.0, 5.0}},
    };

    std::vector<FaultRow> rows;
    std::vector<int> total_det_all(n_det, 0);
    int total_eps_all = 0;

    uint64_t ep_seed = seed + 100;
    phm_core::numpy_random::Generator fault_rng(seed + 999);
    const std::size_t ep_len = 450;
    const std::size_t ep_onset = 150;

    for (const auto & fd : faults) {
      std::vector<std::vector<double>> pos_pool(n_det);
      std::vector<int> det_eps(n_det, 0);
      std::vector<std::size_t> pos_hits(n_det, 0);
      std::vector<std::size_t> pos_total(n_det, 0);
      std::vector<std::vector<double>> lat_ticks(n_det);
      int n_eps = 0;

      for (double sev : fd.severities) {
        for (int e = 0; e < eps_per_sev; ++e) {
          ++n_eps;
          const auto clean_ep = generate_telemetry(ep_len, ep_seed++, proj);
          const auto fault_ep = inject_fault(clean_ep, fd.name, sev, ep_onset, proj, fault_rng);
          const auto scores = suite.score_all(fault_ep);
          for (std::size_t d = 0; d < n_det; ++d) {
            bool hit = false;
            for (std::size_t t = ep_onset; t < ep_len; ++t) {
              const double v = scores[d][t];
              if (std::isfinite(v)) {
                ++pos_total[d];
                if (v > suite.thresholds[d]) {
                  ++pos_hits[d];
                }
                if ((t - ep_onset) % 2 == 0) {
                  pos_pool[d].push_back(v);
                }
                if (!hit && v > suite.thresholds[d]) {
                  hit = true;
                  ++det_eps[d];
                  lat_ticks[d].push_back(static_cast<double>(t - ep_onset));
                }
              }
            }
          }
        }
      }
      total_eps_all += n_eps;
      for (std::size_t d = 0; d < n_det; ++d) {
        total_det_all[d] += det_eps[d];

        std::vector<double> comb;
        std::vector<int> labels;
        comb.reserve(clean_pool[d].size() + pos_pool[d].size());
        labels.reserve(clean_pool[d].size() + pos_pool[d].size());
        comb.insert(comb.end(), clean_pool[d].begin(), clean_pool[d].end());
        labels.insert(labels.end(), clean_pool[d].size(), 0);
        comb.insert(comb.end(), pos_pool[d].begin(), pos_pool[d].end());
        labels.insert(labels.end(), pos_pool[d].size(), 1);

        FaultRow fr;
        fr.fault = fd.name;
        fr.detector = suite.names[d];
        fr.auroc = phm_bench::auroc(comb, labels);
        const auto ci = phm_bench::bootstrap_ci(phm_bench::auroc, comb, labels, n_boot, 0.95, 42);
        fr.auroc_lo = ci.lo;
        fr.auroc_hi = ci.hi;
        fr.tpr_cal = pos_total[d] > 0 ?
          static_cast<double>(pos_hits[d]) / static_cast<double>(pos_total[d]) : 0.0;
        fr.tpr_fpr001 = tpr_at_fpr(clean_pool[d], pos_pool[d], 0.001);
        fr.det_eps = det_eps[d];
        fr.total_eps = n_eps;
        if (!lat_ticks[d].empty()) {
          fr.med_lat_ticks = phm_core::quantile(lat_ticks[d], 0.50);
          fr.p95_lat_ticks = phm_core::quantile(lat_ticks[d], 0.95);
        }
        rows.push_back(fr);
      }
    }

    // Write deterministic CSV (CRLF, matching results_<mode>.csv convention).
    {
      std::ofstream f(out_dir + "/results_multifault.csv", std::ios::binary);
      f << "fault,detector,auroc,auroc_ci_lo,auroc_ci_hi,tpr_cal,tpr_fpr001,"
        "det_eps,total_eps,med_lat_ticks,p95_lat_ticks,clean_fah,tick_p50_us,tick_p99_us\r\n";
      for (const auto & fr : rows) {
        std::size_t didx = 0;
        for (std::size_t i = 0; i < n_det; ++i) {
          if (suite.names[i] == fr.detector) {
            didx = i;
            break;
          }
        }
        const std::string ml = std::isfinite(fr.med_lat_ticks) ? fixed(fr.med_lat_ticks, 1) : "";
        const std::string pl = std::isfinite(fr.p95_lat_ticks) ? fixed(fr.p95_lat_ticks, 1) : "";
        f << csv_escape(fr.fault) << ',' << csv_escape(fr.detector) << ',' <<
          fixed(fr.auroc, 4) << ',' << fixed(fr.auroc_lo, 4) << ',' <<
          fixed(fr.auroc_hi, 4) << ',' << fixed(fr.tpr_cal, 4) << ',' <<
          fixed(fr.tpr_fpr001, 4) << ',' << fr.det_eps << ',' << fr.total_eps << ',' <<
          ml << ',' << pl << ',' << fixed(clean_fah[didx], 2) << ',' <<
          fixed(tick_us[didx].first, 2) << ',' << fixed(tick_us[didx].second, 2) << "\r\n";
      }
    }

    // Write Markdown summary report.
    {
      std::ostringstream md;
      md << "# Multi-Fault Detector Benchmark (Synthetic Coupled Streams)\n\n";
      md << "Provenance: **Synthetic coupled telemetry streams** (27-D sensor state + 12-D action "
        "+ 64-D policy latent at 50 Hz). Strictly disjoint splits: `cal_fit` (3,000 ticks, seed "
        << seed << "), `cal_thresh` (5,000 ticks, seed " << (seed + 1) << "), `eval_clean` "
        "(10,000 ticks = 200 s, seed " << (seed + 2) << "), and held-out fault episodes ("
        << eps_per_sev << " episodes per severity, 300 post-onset ticks each). Zero leakage: all "
        "model parameters are fit on `cal_fit`, all operating thresholds and conformal scales are "
        "calibrated on `cal_thresh` (target per-frame FPR " << fixed(target_fpr, 4) << "), and "
        "metrics are measured solely on `eval_clean` and held-out fault episodes.\n\n";
      md << "Note: Natural walking failures on physical hardware are **not** included here; see "
        "`docs/JANUARY_HARDWARE_VALIDATION_PROTOCOL.md` for the pre-registered hardware "
        "validation plan.\n\n";

      md << "## Clean Held-Out False Alarms & Compute Cost (200 s clean stream)\n\n";
      md << "| Detector | Cal Threshold | Clean Alarm Eps | Held-out FA/h | "
        "All-Fault Det Eps | Tick p50 (us) | Tick p99 (us) |\n";
      md << "|---|---|---|---|---|---|---|\n";
      for (std::size_t d = 0; d < n_det; ++d) {
        md << "| " << suite.names[d] << " | " << fixed(suite.thresholds[d], 4) << " | " <<
          clean_eps[d] << " | " << fixed(clean_fah[d], 1) << " | " << total_det_all[d] << " / " <<
          total_eps_all << " | " << fixed(tick_us[d].first, 2) << " | " <<
          fixed(tick_us[d].second, 2) << " |\n";
      }

      md << "\n## Per-Fault Comparison (Existing vs Baselines vs ConformalFusion)\n\n";
      md << "| Fault | Detector | AUROC (95% CI) | TPR@cal | TPR@FPR=0.1% | Det Eps | "
        "Med Lat (ticks / s) | P95 Lat (ticks / s) |\n";
      md << "|---|---|---|---|---|---|---|---|\n";
      const std::vector<std::string> key_dets = {
        "OodCore (latent spread)",
        "StaleSignal (exact)",
        "ChannelBounds (z-score)",
        "FirstDiffJump",
        "CusumDrift",
        "WindowedRepeat",
        "ClippingSaturation",
        "RoughnessVariance",
        "ShrinkageMahalanobis (sensor)",
        "ShrinkageMahalanobis (latent)",
        "TwoSidedSpread (latent)",
        "KinematicConsistency",
        "ArDynamicsResidual",
        "ConformalFusion",
      };
      for (const auto & fr : rows) {
        if (std::find(key_dets.begin(), key_dets.end(), fr.detector) == key_dets.end()) {
          continue;
        }
        const std::string ml = std::isfinite(fr.med_lat_ticks) ?
          fixed(fr.med_lat_ticks, 1) + " / " + fixed(fr.med_lat_ticks * kDt, 2) + "s" : "-";
        const std::string pl = std::isfinite(fr.p95_lat_ticks) ?
          fixed(fr.p95_lat_ticks, 1) + " / " + fixed(fr.p95_lat_ticks * kDt, 2) + "s" : "-";
        md << "| " << fr.fault << " | " << fr.detector << " | " << fixed(fr.auroc, 3) << " [" <<
          fixed(fr.auroc_lo, 3) << ", " << fixed(fr.auroc_hi, 3) << "] | " <<
          fixed(fr.tpr_cal, 3) << " | " << fixed(fr.tpr_fpr001, 3) << " | " << fr.det_eps <<
          "/" << fr.total_eps << " | " << ml << " | " << pl << " |\n";
      }
      std::ofstream(out_dir + "/RESULTS_MULTIFAULT.md") << md.str();
    }

    std::printf("=== Multi-Fault Benchmark Summary (%d total episodes across 11 fault classes) ===\n",
      total_eps_all);
    for (std::size_t d = 0; d < n_det; ++d) {
      std::printf("  %-30s: %3d/%3d eps | clean FA/h=%6.1f | tick p50=%5.2f us p99=%5.2f us\n",
        suite.names[d].c_str(), total_det_all[d], total_eps_all, clean_fah[d],
        tick_us[d].first, tick_us[d].second);
    }
  } catch (const std::exception & e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
  return 0;
}
