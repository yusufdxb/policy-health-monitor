// Copyright 2026 Yusuf Guenena. MIT License.
// phm_go2_fault_eval: offline zero-leakage evaluation of PHM temporal,
// distributional, dynamics-consistency, and conformal-fusion detectors against
// existing exact-stale and simple baselines on recorded GO2 .npz telemetry.
//
// Strictly separates calibration fitting (--cal-fit), threshold / conformal
// calibration (--cal-thresh), and held-out evaluation (--eval). Applies
// synthetic sensor fault sweeps offline to held-out recordings; never commands
// hardware and requires no ROS.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "phm_core/adapters.hpp"
#include "phm_core/distributional_detectors.hpp"
#include "phm_core/format.hpp"
#include "phm_core/fusion.hpp"
#include "phm_core/matrix.hpp"
#include "phm_core/npy.hpp"
#include "phm_core/numerics.hpp"
#include "phm_core/numpy_random.hpp"
#include "phm_core/signal_detectors.hpp"

namespace npy = phm_core::npy;

namespace
{

constexpr std::size_t kGyroDim = 3;
constexpr std::size_t kJointDim = 12;
constexpr std::size_t kSensorDim = kGyroDim + 2 * kJointDim;  // 27
constexpr std::size_t kFlCalfIdx = 8;
constexpr std::size_t kIntermittentPeriod = 25;

struct Recording
{
  std::string name;
  phm_core::Matrix sensors;  // T x 27: gyro(0..2), q(3..14), dq(15..26)
  phm_core::Matrix action;   // T x 12 (empty if absent)
  phm_core::Matrix cmd;      // T x 3  (empty if absent)
};

struct Phase
{
  std::string name;
  std::size_t begin = 0;
  std::size_t end = 0;
};

struct FaultSpec
{
  std::string name;
  std::string unit;
  std::vector<double> severities;
};

phm_core::Matrix load_matrix(
  const std::map<std::string, npy::Array> & npz, const std::string & key,
  std::size_t expected_cols, bool required)
{
  const auto it = npz.find(key);
  if (it == npz.end()) {
    if (required) {
      throw std::runtime_error("missing required key '" + key + "'");
    }
    return phm_core::Matrix();
  }
  const npy::Array & a = it->second;
  if (a.shape.size() != 2 || a.shape[1] != expected_cols) {
    throw std::runtime_error("key '" + key + "' must be [T, " +
            std::to_string(expected_cols) + "]");
  }
  const auto vals = a.as_doubles();
  phm_core::Matrix m(a.shape[0], expected_cols);
  m.data = vals;
  return m;
}

Recording load_recording(const std::string & path)
{
  const auto npz = npy::load_npz(path);
  const auto gyro = load_matrix(npz, "gyro", kGyroDim, true);
  const auto q = load_matrix(npz, "q", kJointDim, true);
  const auto dq = load_matrix(npz, "dq", kJointDim, true);
  const std::size_t t_cnt = gyro.rows;
  if (q.rows != t_cnt || dq.rows != t_cnt) {
    throw std::runtime_error("row count mismatch in " + path);
  }
  Recording rec;
  const auto pos = path.find_last_of('/');
  rec.name = pos == std::string::npos ? path : path.substr(pos + 1);
  rec.sensors = phm_core::Matrix(t_cnt, kSensorDim, 0.0);
  for (std::size_t t = 0; t < t_cnt; ++t) {
    for (std::size_t i = 0; i < kGyroDim; ++i) {
      rec.sensors(t, i) = static_cast<double>(static_cast<float>(gyro(t, i)));
    }
    for (std::size_t m = 0; m < kJointDim; ++m) {
      rec.sensors(t, 3 + m) = static_cast<double>(static_cast<float>(q(t, m)));
      rec.sensors(t, 15 + m) = static_cast<double>(static_cast<float>(dq(t, m)));
    }
  }
  rec.action = load_matrix(npz, "action", kJointDim, false);
  rec.cmd = load_matrix(npz, "cmd", 3, false);
  return rec;
}

std::vector<Phase> extract_phases(const Recording & rec)
{
  std::vector<Phase> phases;
  const std::size_t n = rec.sensors.rows;
  if (rec.cmd.rows != n) {
    if (n >= 60) {
      phases.push_back({"full", 0, n});
    }
    return phases;
  }
  std::size_t first_walk = n;
  std::size_t last_walk = 0;
  bool has_walk = false;
  for (std::size_t t = 0; t < n; ++t) {
    const double s = std::abs(rec.cmd(t, 0)) + std::abs(rec.cmd(t, 1)) + std::abs(rec.cmd(t, 2));
    if (s > 1e-6) {
      if (!has_walk) {
        first_walk = t;
        has_walk = true;
      }
      last_walk = t;
    }
  }
  if (!has_walk) {
    if (n >= 60) {
      phases.push_back({"stand", 0, n});
    }
    return phases;
  }
  if (first_walk >= 60) {
    phases.push_back({"stand_before_walk", 0, first_walk});
  }
  if (last_walk + 1 - first_walk >= 60) {
    phases.push_back({"walk_cmd", first_walk, last_walk + 1});
  }
  if (n - (last_walk + 1) >= 60) {
    phases.push_back({"after_stop", last_walk + 1, n});
  }
  return phases;
}

phm_core::Matrix apply_fault(
  const phm_core::Matrix & clean, const std::string & fault, double sev, std::size_t onset,
  double dt, phm_core::numpy_random::Generator & rng)
{
  phm_core::Matrix out = clean;
  const std::size_t n = out.rows;
  if (fault == "gyro_drift") {
    for (std::size_t t = onset; t < n; ++t) {
      const double add = sev * static_cast<double>(t - onset) * dt;
      for (std::size_t i = 0; i < 3; ++i) {
        out(t, i) += add;
      }
    }
  } else if (fault == "joint_drift") {
    for (std::size_t t = onset; t < n; ++t) {
      out(t, 3 + kFlCalfIdx) += sev * static_cast<double>(t - onset) * dt;
    }
  } else if (fault == "gyro_clip") {
    for (std::size_t t = onset; t < n; ++t) {
      for (std::size_t i = 0; i < 3; ++i) {
        out(t, i) = std::max(-sev, std::min(sev, out(t, i)));
      }
    }
  } else if (fault == "joint_dq_clip") {
    for (std::size_t t = onset; t < n; ++t) {
      const std::size_t c = 15 + kFlCalfIdx;
      out(t, c) = std::max(-sev, std::min(sev, out(t, c)));
    }
  } else if (fault == "gyro_stuck_noisy") {
    for (std::size_t t = onset; t < n; ++t) {
      for (std::size_t i = 0; i < 3; ++i) {
        out(t, i) = clean(onset, i) + sev * rng.standard_normal();
      }
    }
  } else if (fault == "joint_stuck_noisy") {
    for (std::size_t t = onset; t < n; ++t) {
      out(t, 3 + kFlCalfIdx) = clean(onset, 3 + kFlCalfIdx) + sev * rng.standard_normal();
      out(t, 15 + kFlCalfIdx) = clean(onset, 15 + kFlCalfIdx) + 50.0 * sev * rng.standard_normal();
    }
  } else if (fault == "intermittent_freeze") {
    const std::size_t hold = static_cast<std::size_t>(std::llround(sev));
    for (std::size_t s = onset; s < n; s += kIntermittentPeriod) {
      const std::size_t e = std::min(n, s + hold);
      for (std::size_t t = s + 1; t < e; ++t) {
        for (std::size_t c = 0; c < out.cols; ++c) {
          out(t, c) = out(s, c);
        }
      }
    }
  } else if (fault == "gyro_spike") {
    for (std::size_t t = onset; t < n; t += kIntermittentPeriod) {
      for (std::size_t i = 0; i < 3; ++i) {
        out(t, i) += sev;
      }
    }
  } else if (fault == "freeze_sensors") {
    for (std::size_t t = onset + 1; t < n; ++t) {
      for (std::size_t c = 0; c < out.cols; ++c) {
        out(t, c) = clean(onset, c);
      }
    }
  } else if (fault == "gyro_stuck") {
    for (std::size_t t = onset + 1; t < n; ++t) {
      for (std::size_t i = 0; i < 3; ++i) {
        out(t, i) = clean(onset, i);
      }
    }
  } else if (fault == "joint_stuck") {
    for (std::size_t t = onset + 1; t < n; ++t) {
      out(t, 3 + kFlCalfIdx) = clean(onset, 3 + kFlCalfIdx);
      out(t, 15 + kFlCalfIdx) = clean(onset, 15 + kFlCalfIdx);
    }
  } else {
    throw std::invalid_argument("unknown fault: " + fault);
  }
  return out;
}

// AUROC via Mann-Whitney U with exact tie handling (average rank).
double compute_auroc(const std::vector<double> & neg, const std::vector<double> & pos)
{
  std::vector<std::pair<double, int>> pairs;
  pairs.reserve(neg.size() + pos.size());
  std::size_t n0 = 0;
  std::size_t n1 = 0;
  for (double v : neg) {
    if (std::isfinite(v)) {
      pairs.emplace_back(v, 0);
      ++n0;
    }
  }
  for (double v : pos) {
    if (std::isfinite(v)) {
      pairs.emplace_back(v, 1);
      ++n1;
    }
  }
  if (n0 == 0 || n1 == 0) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  std::sort(
    pairs.begin(), pairs.end(),
    [](const auto & a, const auto & b) {return a.first < b.first;});
  double rank_sum = 0.0;
  std::size_t i = 0;
  while (i < pairs.size()) {
    std::size_t j = i + 1;
    while (j < pairs.size() && pairs[j].first == pairs[i].first) {
      ++j;
    }
    const double avg_rank = 0.5 * (static_cast<double>(i + 1) + static_cast<double>(j));
    for (std::size_t k = i; k < j; ++k) {
      if (pairs[k].second == 1) {
        rank_sum += avg_rank;
      }
    }
    i = j;
  }
  const double u = rank_sum - static_cast<double>(n1) * static_cast<double>(n1 + 1) / 2.0;
  return u / (static_cast<double>(n0) * static_cast<double>(n1));
}

// Count distinct alarm episodes (rising edges of score > thr).
int count_alarm_episodes(const std::vector<double> & scores, double thr, std::size_t warmup)
{
  int episodes = 0;
  bool active = false;
  for (std::size_t t = warmup; t < scores.size(); ++t) {
    const bool hit = std::isfinite(scores[t]) && scores[t] > thr;
    if (hit && !active) {
      ++episodes;
    }
    active = hit;
  }
  return episodes;
}

int count_alarm_ticks(const std::vector<double> & scores, double thr, std::size_t warmup)
{
  int ticks = 0;
  for (std::size_t t = warmup; t < scores.size(); ++t) {
    if (std::isfinite(scores[t]) && scores[t] > thr) {
      ++ticks;
    }
  }
  return ticks;
}

struct DetectorSuite
{
  std::vector<std::string> names;
  phm_core::ChannelBoundsDetector bounds;
  phm_core::FirstDiffJumpDetector jump;
  phm_core::CusumDriftDetector cusum;
  phm_core::EwmaDriftDetector ewma;
  phm_core::WindowedRepeatDetector win_repeat;
  phm_core::ClippingSaturationDetector clip_sat;
  phm_core::RoughnessVarianceDetector rough_var;
  phm_core::ShrinkageMahalanobisDetector maha;
  phm_core::TwoSidedSpreadDetector two_spread;
  phm_core::DynamicsConsistencyDetector kin_det;
  phm_core::DynamicsConsistencyDetector ar_dyn;
  std::unique_ptr<phm_core::ConformalFusionDetector> fusion;
  std::vector<double> thresholds;  // calibrated strictly on cal_thresh
  bool has_actions = false;

  // Indices in `names`:
  //  0: StaleSignal (exact)
  //  1: ChannelBounds (z-score)
  //  2: FirstDiffJump
  //  3: CusumDrift
  //  4: EwmaDrift
  //  5: WindowedRepeat
  //  6: ClippingSaturation
  //  7: RoughnessVariance
  //  8: ShrinkageMahalanobis
  //  9: TwoSidedSpread
  // 10: KinematicConsistency
  // 11: ArDynamicsResidual
  // 12: ConformalFusion (fuses 2, 3, 5, 6, 7, 8, 9, 10, 11)
  std::vector<std::size_t> fusion_members = {2, 3, 5, 6, 7, 8, 9, 10, 11};

  DetectorSuite()
  : names({
        "StaleSignal (exact)",
        "ChannelBounds (z-score)",
        "FirstDiffJump",
        "CusumDrift",
        "EwmaDrift",
        "WindowedRepeat",
        "ClippingSaturation",
        "RoughnessVariance",
        "ShrinkageMahalanobis",
        "TwoSidedSpread",
        "KinematicConsistency",
        "ArDynamicsResidual",
        "ConformalFusion"})
  {}

  static std::vector<double> score_exact_stale(const phm_core::Matrix & sensors)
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
      const auto v = det.update(s);
      // Use normalized run ratio (violating <=> > 1.0).
      double worst_ratio = 0.0;
      for (std::size_t g = 0; g < groups.size(); ++g) {
        worst_ratio = std::max(
          worst_ratio,
          static_cast<double>(det.run(g)) / static_cast<double>(groups[g].max_repeats));
      }
      out[t] = worst_ratio;
      (void)v;
    }
    return out;
  }

  void fit(
    const std::vector<Recording> & cal_fit, const std::vector<Recording> & cal_thresh,
    double dt, double target_fpr, double threshold_margin)
  {
    std::vector<const phm_core::Matrix *> s_parts, a_parts;
    has_actions = true;
    for (const auto & r : cal_fit) {
      s_parts.push_back(&r.sensors);
      if (r.action.rows != r.sensors.rows) {
        has_actions = false;
      } else {
        a_parts.push_back(&r.action);
      }
    }
    for (const auto & r : cal_thresh) {
      if (r.action.rows != r.sensors.rows) {
        has_actions = false;
      }
    }
    const phm_core::Matrix s_fit = phm_core::vstack(s_parts);
    const phm_core::Matrix a_fit = has_actions ? phm_core::vstack(a_parts) : phm_core::Matrix();

    bounds = phm_core::ChannelBoundsDetector({1e-4, true});
    bounds.fit(s_fit);

    jump = phm_core::FirstDiffJumpDetector({1e-4});
    jump.fit(s_fit);

    cusum = phm_core::CusumDriftDetector({2.0, 0.97, 1e-3});
    cusum.fit(s_fit);

    ewma = phm_core::EwmaDriftDetector({0.05, 1e-3});
    ewma.fit(s_fit);

    phm_core::WindowedRepeatConfig wrc;
    wrc.window = 50;
    wrc.groups.push_back({0, 1, 2});
    for (std::size_t m = 0; m < kJointDim; ++m) {
      wrc.groups.push_back({3 + m, 15 + m});
    }
    win_repeat = phm_core::WindowedRepeatDetector(wrc);
    win_repeat.fit(s_fit);

    clip_sat = phm_core::ClippingSaturationDetector({30, 1e-6, 1e-4});
    clip_sat.fit(s_fit);

    rough_var = phm_core::RoughnessVarianceDetector({30, 1e-7, 0.05});
    rough_var.fit(s_fit);

    maha = phm_core::ShrinkageMahalanobisDetector({-1.0, 1e-5, 0.2});
    maha.fit(s_fit);

    two_spread = phm_core::TwoSidedSpreadDetector({30, 1e-8});
    two_spread.fit(s_fit);

    phm_core::DynamicsConsistencyConfig kcc;
    kcc.dt = dt;
    kcc.q_indices.resize(kJointDim);
    kcc.dq_indices.resize(kJointDim);
    for (std::size_t m = 0; m < kJointDim; ++m) {
      kcc.q_indices[m] = 3 + m;
      kcc.dq_indices[m] = 15 + m;
    }
    kcc.kin_cusum_allowance = 0.85;
    kcc.kin_cusum_decay = 0.985;
    kcc.rms_window = 20;
    kcc.enable_kinematic = true;
    kcc.enable_ar_dynamics = false;
    kcc.enable_action_jitter = false;
    kin_det = phm_core::DynamicsConsistencyDetector(kcc);
    kin_det.fit(s_fit);

    phm_core::DynamicsConsistencyConfig acc;
    acc.dt = dt;
    acc.ridge_reg = 2e-2;
    acc.rms_window = 20;
    acc.enable_kinematic = false;
    acc.enable_ar_dynamics = true;
    acc.enable_action_jitter = has_actions;
    ar_dyn = phm_core::DynamicsConsistencyDetector(acc);
    ar_dyn.fit(s_fit, a_fit);

    // Collect strictly out-of-sample scores on cal_thresh.
    const std::size_t n_base = names.size() - 1;
    std::vector<std::vector<double>> cal_all(n_base);
    for (const auto & r : cal_thresh) {
      auto per = score_base(r.sensors, has_actions ? r.action : phm_core::Matrix());
      for (std::size_t d = 0; d < n_base; ++d) {
        // Drop first 50 warmup ticks of each calibration run.
        const std::size_t start = std::min<std::size_t>(50, per[d].size());
        cal_all[d].insert(cal_all[d].end(), per[d].begin() + start, per[d].end());
      }
    }

    // Fit conformal fusion strictly on cal_thresh.
    std::vector<std::string> fnames;
    std::vector<std::vector<double>> fcal;
    for (std::size_t idx : fusion_members) {
      fnames.push_back(names[idx]);
      fcal.push_back(cal_all[idx]);
    }
    phm_core::ConformalFusionConfig fcfg;
    fcfg.ref_quantile = 0.99;
    fcfg.target_fpr = target_fpr;
    fcfg.scale_floor = 1e-4;
    fcfg.threshold_margin = threshold_margin;
    fusion = std::make_unique<phm_core::ConformalFusionDetector>(fnames, fcfg);
    fusion->fit_calibration(fcal);

    // Calibrate per-detector finite-sample conformal operating threshold on cal_thresh.
    thresholds.assign(names.size(), 1.0);
    thresholds[0] = 1.0;  // deployed StaleSignal limit (run > max_repeats <=> ratio > 1.0)
    for (std::size_t d = 1; d < n_base; ++d) {
      std::vector<double> fin;
      for (double v : cal_all[d]) {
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

  std::vector<std::vector<double>> score_base(
    const phm_core::Matrix & sensors, const phm_core::Matrix & action)
  {
    std::vector<std::vector<double>> out;
    out.reserve(12);
    out.push_back(score_exact_stale(sensors));
    out.push_back(bounds.score_stream(sensors));
    out.push_back(jump.score_stream(sensors));
    out.push_back(cusum.score_stream(sensors));
    out.push_back(ewma.score_stream(sensors));
    out.push_back(win_repeat.score_stream(sensors));
    out.push_back(clip_sat.score_stream(sensors));
    out.push_back(rough_var.score_stream(sensors));
    out.push_back(maha.score_stream(sensors));
    out.push_back(two_spread.score_stream(sensors));
    out.push_back(kin_det.score_stream(sensors));
    out.push_back(ar_dyn.score_stream(sensors, has_actions ? action : phm_core::Matrix()));
    return out;
  }

  std::vector<std::vector<double>> score_all(
    const phm_core::Matrix & sensors, const phm_core::Matrix & action)
  {
    auto out = score_base(sensors, action);
    std::vector<std::vector<double>> fstreams;
    fstreams.reserve(fusion_members.size());
    for (std::size_t idx : fusion_members) {
      fstreams.push_back(out[idx]);
    }
    out.push_back(fusion->score_streams(fstreams));
    return out;
  }

  // Per-tick steady-state latency (median and p99 microseconds) on one stream.
  std::pair<double, double> measure_fusion_tick_us(
    const phm_core::Matrix & sensors, const phm_core::Matrix & action)
  {
    jump.reset();
    cusum.reset();
    win_repeat.reset();
    clip_sat.reset();
    rough_var.reset();
    maha.reset();
    two_spread.reset();
    kin_det.reset();
    ar_dyn.reset();
    std::vector<double> raw(fusion_members.size(), 0.0);
    std::vector<double> us;
    us.reserve(sensors.rows);
    for (std::size_t t = 0; t < sensors.rows; ++t) {
      const double * s = sensors.row(t);
      const double * a = has_actions ? action.row(t) : nullptr;
      const std::size_t da = has_actions ? action.cols : 0;
      const auto t0 = std::chrono::steady_clock::now();
      raw[0] = jump.score_frame(s, sensors.cols);
      raw[1] = cusum.score_frame(s, sensors.cols);
      raw[2] = win_repeat.score_frame(s, sensors.cols);
      raw[3] = clip_sat.score_frame(s, sensors.cols);
      raw[4] = rough_var.score_frame(s, sensors.cols);
      raw[5] = maha.score_frame(s, sensors.cols);
      raw[6] = two_spread.score_frame(s, sensors.cols);
      raw[7] = kin_det.score_frame(s, sensors.cols);
      raw[8] = ar_dyn.score_frame(s, sensors.cols, a, da);
      const auto res = fusion->score_frame(raw);
      const auto t1 = std::chrono::steady_clock::now();
      (void)res.alarm;
      if (t >= 50) {
        us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
      }
    }
    return {phm_core::quantile(us, 0.50), phm_core::quantile(us, 0.99)};
  }
};

}  // namespace

int main(int argc, char ** argv)
{
  try {
    std::vector<std::string> cal_fit_paths;
    std::vector<std::string> cal_thresh_paths;
    std::vector<std::string> eval_paths;
    double dt = 0.02;
    double target_fpr = 0.002;
    double margin = 1.5;
    uint64_t seed = 0;
    std::string mode;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--cal-fit" || arg == "--cal-thresh" || arg == "--eval") {
        mode = arg;
      } else if (arg == "--dt" && i + 1 < argc) {
        dt = std::stod(argv[++i]);
      } else if (arg == "--target-fpr" && i + 1 < argc) {
        target_fpr = std::stod(argv[++i]);
      } else if (arg == "--margin" && i + 1 < argc) {
        margin = std::stod(argv[++i]);
      } else if (arg == "--seed" && i + 1 < argc) {
        seed = std::stoull(argv[++i]);
      } else if (mode == "--cal-fit") {
        cal_fit_paths.push_back(arg);
      } else if (mode == "--cal-thresh") {
        cal_thresh_paths.push_back(arg);
      } else if (mode == "--eval") {
        eval_paths.push_back(arg);
      } else {
        std::fprintf(
          stderr,
          "usage: %s --cal-fit <npz...> --cal-thresh <npz...> --eval <npz...> "
          "[--dt 0.02] [--target-fpr 0.002] [--seed 0]\n", argv[0]);
        return 2;
      }
    }
    if (cal_fit_paths.empty() || cal_thresh_paths.empty() || eval_paths.empty()) {
      std::fprintf(stderr, "error: --cal-fit, --cal-thresh and --eval are all required\n");
      return 2;
    }

    std::vector<Recording> cal_fit, cal_thresh, eval_recs;
    for (const auto & p : cal_fit_paths) {
      cal_fit.push_back(load_recording(p));
    }
    for (const auto & p : cal_thresh_paths) {
      cal_thresh.push_back(load_recording(p));
    }
    for (const auto & p : eval_paths) {
      eval_recs.push_back(load_recording(p));
    }

    DetectorSuite suite;
    suite.fit(cal_fit, cal_thresh, dt, target_fpr, margin);

    // 1. Clean held-out evaluation (FA/h and clean score pool for AUROC).
    const std::size_t n_det = suite.names.size();
    std::vector<std::vector<double>> clean_pool(n_det);
    std::vector<int> clean_episodes(n_det, 0);
    std::vector<int> clean_ticks(n_det, 0);
    std::size_t total_eval_ticks = 0;
    for (const auto & rec : eval_recs) {
      const auto scores = suite.score_all(rec.sensors, rec.action);
      const std::size_t warm = std::min<std::size_t>(50, rec.sensors.rows);
      total_eval_ticks += rec.sensors.rows - warm;
      for (std::size_t d = 0; d < n_det; ++d) {
        clean_episodes[d] += count_alarm_episodes(scores[d], suite.thresholds[d], warm);
        clean_ticks[d] += count_alarm_ticks(scores[d], suite.thresholds[d], warm);
        clean_pool[d].insert(clean_pool[d].end(), scores[d].begin() + warm, scores[d].end());
      }
    }
    const double clean_hours = static_cast<double>(total_eval_ticks) * dt / 3600.0;
    const auto [lat_p50, lat_p99] = suite.measure_fusion_tick_us(
      eval_recs.front().sensors, eval_recs.front().action);

    std::printf("=== Held-out Clean Evaluation (%zu eval ticks, %.2f s, target_fpr=%.4f) ===\n",
      total_eval_ticks, static_cast<double>(total_eval_ticks) * dt, target_fpr);
    std::printf("ConformalFusion per-tick compute: p50=%.2f us, p99=%.2f us\n\n", lat_p50, lat_p99);
    std::printf("| %-22s | %10s | %10s | %10s | %10s |\n",
      "Detector", "Threshold", "AlarmTicks", "AlarmEps", "FA/h");
    std::printf("|---|---|---|---|---|\n");
    for (std::size_t d = 0; d < n_det; ++d) {
      const double fah = clean_hours > 0.0 ?
        static_cast<double>(clean_episodes[d]) / clean_hours : 0.0;
      std::printf("| %-22s | %10.4f | %10d | %10d | %10.1f |\n",
        suite.names[d].c_str(), suite.thresholds[d], clean_ticks[d], clean_episodes[d], fah);
    }

    // 2. Offline fault severity sweeps on held-out recordings.
    const std::vector<FaultSpec> faults = {
      {"gyro_drift", "rad/s/s", {0.1, 0.5, 2.0}},
      {"joint_drift", "rad/s", {0.05, 0.2, 1.0}},
      {"gyro_clip", "rad/s", {0.05, 0.2, 0.5}},
      {"joint_dq_clip", "rad/s", {0.5, 2.0, 5.0}},
      {"gyro_stuck_noisy", "rad/s sigma", {0.005, 0.02, 0.1}},
      {"joint_stuck_noisy", "rad sigma", {0.0005, 0.002, 0.01}},
      {"intermittent_freeze", "ticks/25", {3.0, 8.0, 15.0}},
      {"gyro_spike", "rad/s", {1.0, 5.0, 20.0}},
      {"freeze_sensors", "exact", {1.0}},
      {"gyro_stuck", "exact", {1.0}},
      {"joint_stuck", "exact", {1.0}},
    };

    phm_core::numpy_random::Generator rng(seed);
    std::printf("\n=== Fault Replay Evaluation (Held-out Recordings) ===\n");
    std::printf("| %-20s | %-22s | %8s | %9s | %9s | %10s | %10s |\n",
      "Fault", "Detector", "AUROC", "Det/All", "Det/Act", "MedLat(s)", "P95Lat(s)");
    std::printf("|---|---|---|---|---|---|---|\n");

    // Track aggregate non-exact episode detection per detector (all and active-only).
    std::vector<int> non_exact_det(n_det, 0);
    std::vector<int> non_exact_act_det(n_det, 0);
    int non_exact_total = 0;
    int non_exact_active = 0;

    for (const auto & fs : faults) {
      std::vector<std::vector<double>> pos_pool(n_det);
      std::vector<int> det_eps(n_det, 0);
      std::vector<int> det_act(n_det, 0);
      std::vector<std::vector<double>> lats(n_det);
      int total_eps = 0;
      int active_eps = 0;

      for (const auto & rec : eval_recs) {
        const auto phases = extract_phases(rec);
        for (const auto & ph : phases) {
          const std::size_t onset = (ph.begin + ph.end) / 2;
          for (double sev : fs.severities) {
            ++total_eps;
            const auto corrupted = apply_fault(rec.sensors, fs.name, sev, onset, dt, rng);
            double max_diff = 0.0;
            for (std::size_t t = onset; t < rec.sensors.rows; ++t) {
              for (std::size_t c = 0; c < rec.sensors.cols; ++c) {
                max_diff = std::max(max_diff, std::abs(corrupted(t, c) - rec.sensors(t, c)));
              }
            }
            const bool active = max_diff > 1e-6;
            if (active) {
              ++active_eps;
            }
            const auto scores = suite.score_all(corrupted, rec.action);
            for (std::size_t d = 0; d < n_det; ++d) {
              bool hit = false;
              for (std::size_t t = onset; t < rec.sensors.rows; ++t) {
                if (active) {
                  pos_pool[d].push_back(scores[d][t]);
                }
                if (!hit && std::isfinite(scores[d][t]) && scores[d][t] > suite.thresholds[d]) {
                  hit = true;
                  ++det_eps[d];
                  if (active) {
                    ++det_act[d];
                    lats[d].push_back(static_cast<double>(t - onset) * dt);
                  }
                }
              }
            }
          }
        }
      }

      const bool is_non_exact =
        fs.name != "freeze_sensors" && fs.name != "gyro_stuck" && fs.name != "joint_stuck";
      if (is_non_exact) {
        non_exact_total += total_eps;
        non_exact_active += active_eps;
        for (std::size_t d = 0; d < n_det; ++d) {
          non_exact_det[d] += det_eps[d];
          non_exact_act_det[d] += det_act[d];
        }
      }

      for (std::size_t d = 0; d < n_det; ++d) {
        const double au = compute_auroc(clean_pool[d], pos_pool[d]);
        const std::string med_s = lats[d].empty() ? "-" :
          phm_core::fmt::fixed(phm_core::quantile(lats[d], 0.50), 3);
        const std::string p95_s = lats[d].empty() ? "-" :
          phm_core::fmt::fixed(phm_core::quantile(lats[d], 0.95), 3);
        std::printf("| %-20s | %-22s | %8.3f | %3d / %-3d | %3d / %-3d | %10s | %10s |\n",
          fs.name.c_str(), suite.names[d].c_str(), au, det_eps[d], total_eps,
          det_act[d], active_eps, med_s.c_str(), p95_s.c_str());
      }
    }

    std::printf("\n=== Summary: Non-Exact Fault Episodes (%d total, %d active-corruption) ===\n",
      non_exact_total, non_exact_active);
    for (std::size_t d = 0; d < n_det; ++d) {
      const double pct_all = non_exact_total > 0 ?
        100.0 * static_cast<double>(non_exact_det[d]) / static_cast<double>(non_exact_total) : 0.0;
      const double pct_act = non_exact_active > 0 ?
        100.0 * static_cast<double>(non_exact_act_det[d]) /
        static_cast<double>(non_exact_active) : 0.0;
      std::printf("  %-22s: %3d/%3d all (%5.1f%%) | %3d/%3d active (%5.1f%%)\n",
        suite.names[d].c_str(), non_exact_det[d], non_exact_total, pct_all,
        non_exact_act_det[d], non_exact_active, pct_act);
    }
  } catch (const std::exception & e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
  return 0;
}
