// Copyright 2026 Yusuf Guenena. MIT License.
#include "phm_core/fusion.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "phm_core/format.hpp"
#include "phm_core/numerics.hpp"
#include "phm_core/severity.hpp"

namespace phm_core
{

ConformalFusionDetector::ConformalFusionDetector(
  std::vector<std::string> detector_names, ConformalFusionConfig cfg)
: names_(std::move(detector_names)), cfg_(std::move(cfg))
{
  if (names_.empty()) {
    throw std::invalid_argument("ConformalFusionDetector: need at least one detector");
  }
  if (!(cfg_.ref_quantile > 0.5 && cfg_.ref_quantile < 1.0)) {
    throw std::invalid_argument("ConformalFusionDetector: ref_quantile must be in (0.5, 1.0)");
  }
  if (!(cfg_.target_fpr > 0.0 && cfg_.target_fpr < 1.0)) {
    throw std::invalid_argument("ConformalFusionDetector: target_fpr must be in (0, 1)");
  }
  if (!(cfg_.scale_floor > 0.0)) {
    throw std::invalid_argument("ConformalFusionDetector: scale_floor must be > 0");
  }
  if (!(cfg_.threshold_margin >= 1.0)) {
    throw std::invalid_argument("ConformalFusionDetector: threshold_margin must be >= 1.0");
  }
  if (!(cfg_.stop_multiplier > 1.0)) {
    throw std::invalid_argument("ConformalFusionDetector: stop_multiplier must be > 1");
  }
}

void ConformalFusionDetector::fit_calibration(
  const std::vector<std::vector<double>> & cal_scores)
{
  const std::size_t m_cnt = names_.size();
  if (cal_scores.size() != m_cnt) {
    throw std::invalid_argument(
            "ConformalFusionDetector::fit_calibration: detector count mismatch");
  }
  const std::size_t n_frames = cal_scores.front().size();
  if (n_frames < 10) {
    throw std::invalid_argument(
            "ConformalFusionDetector::fit_calibration: need >= 10 calibration frames");
  }
  for (std::size_t m = 0; m < m_cnt; ++m) {
    if (cal_scores[m].size() != n_frames) {
      throw std::invalid_argument(
              "ConformalFusionDetector::fit_calibration: stream lengths differ");
    }
  }

  median_.assign(m_cnt, 0.0);
  scale_.assign(m_cnt, cfg_.scale_floor);
  sorted_cal_.assign(m_cnt, {});

  for (std::size_t m = 0; m < m_cnt; ++m) {
    std::vector<double> finite;
    finite.reserve(n_frames);
    for (double v : cal_scores[m]) {
      if (std::isfinite(v)) {
        finite.push_back(v);
      }
    }
    if (finite.empty()) {
      throw std::invalid_argument(
              "ConformalFusionDetector::fit_calibration: no finite scores for " + names_[m]);
    }
    std::sort(finite.begin(), finite.end());
    const double med = quantile(finite, 0.50);
    // Match each detector's upper-tail scale to its own finite-sample conformal
    // order statistic at target_fpr (or ref_quantile, whichever is further in
    // the tail) so heavy-tailed detectors cannot drown out bounded detectors.
    const std::size_t nf = finite.size();
    const double raw_rank = std::ceil(static_cast<double>(nf + 1) * (1.0 - cfg_.target_fpr));
    const std::size_t conf_idx = std::min(
      nf - 1, static_cast<std::size_t>(std::max(1.0, raw_rank)) - 1);
    const double qref = std::max(quantile(finite, cfg_.ref_quantile), finite[conf_idx]);
    median_[m] = med;
    scale_[m] = std::max(qref - med, cfg_.scale_floor);
    sorted_cal_[m] = std::move(finite);
  }

  // Compute fused worst-wins scores on the calibration split to set the
  // finite-sample split-conformal alarm threshold.
  std::vector<double> fused_cal;
  fused_cal.reserve(n_frames);
  for (std::size_t t = 0; t < n_frames; ++t) {
    double best = -std::numeric_limits<double>::infinity();
    bool any = false;
    for (std::size_t m = 0; m < m_cnt; ++m) {
      const double v = cal_scores[m][t];
      if (!std::isfinite(v)) {
        continue;
      }
      const double cs = (v - median_[m]) / scale_[m];
      if (!any || cs > best) {
        best = cs;
        any = true;
      }
    }
    if (any) {
      fused_cal.push_back(best);
    }
  }
  if (fused_cal.empty()) {
    throw std::invalid_argument("ConformalFusionDetector::fit_calibration: no finite fused frames");
  }
  std::sort(fused_cal.begin(), fused_cal.end());
  // Finite-sample conformal rank: ceil((N + 1) * (1 - alpha)) clamped to [1, N].
  const std::size_t nf = fused_cal.size();
  const double raw_rank = std::ceil(static_cast<double>(nf + 1) * (1.0 - cfg_.target_fpr));
  const std::size_t idx = std::min(
    nf - 1, static_cast<std::size_t>(std::max(1.0, raw_rank)) - 1);
  alarm_threshold_ = fused_cal[idx] * cfg_.threshold_margin;
  fitted_ = true;
}

double ConformalFusionDetector::conformal_p_value(std::size_t m, double raw) const
{
  const auto & cal = sorted_cal_[m];
  // Number of calibration scores >= raw.
  const auto it = std::lower_bound(cal.begin(), cal.end(), raw);
  const std::size_t ge = static_cast<std::size_t>(cal.end() - it);
  return static_cast<double>(ge + 1) / static_cast<double>(cal.size() + 1);
}

FusionResult ConformalFusionDetector::score_frame(const std::vector<double> & raw_scores) const
{
  if (!fitted_) {
    throw std::logic_error("ConformalFusionDetector not fitted");
  }
  const std::size_t m_cnt = names_.size();
  if (raw_scores.size() != m_cnt) {
    throw std::invalid_argument("ConformalFusionDetector::score_frame: detector count mismatch");
  }
  FusionResult res;
  res.calibrated_scores.assign(m_cnt, std::numeric_limits<double>::quiet_NaN());
  res.fused_score = -std::numeric_limits<double>::infinity();
  res.min_p_value = 1.0;
  bool any_finite = false;

  for (std::size_t m = 0; m < m_cnt; ++m) {
    const double raw = raw_scores[m];
    if (!std::isfinite(raw)) {
      continue;
    }
    const double cs = (raw - median_[m]) / scale_[m];
    const double pv = conformal_p_value(m, raw);
    res.calibrated_scores[m] = cs;
    if (pv < res.min_p_value) {
      res.min_p_value = pv;
    }
    if (!any_finite || cs > res.fused_score) {
      res.fused_score = cs;
      res.dominant_idx = m;
      any_finite = true;
    }
  }
  if (!any_finite) {
    res.fused_score = std::numeric_limits<double>::quiet_NaN();
    res.dominant_idx = 0;
    res.dominant_name = "none";
    res.alarm = false;
    return res;
  }
  res.dominant_name = names_[res.dominant_idx];
  res.alarm = res.fused_score > alarm_threshold_;
  return res;
}

std::vector<double> ConformalFusionDetector::score_streams(
  const std::vector<std::vector<double>> & raw_streams) const
{
  if (!fitted_) {
    throw std::logic_error("ConformalFusionDetector not fitted");
  }
  const std::size_t m_cnt = names_.size();
  if (raw_streams.size() != m_cnt) {
    throw std::invalid_argument("ConformalFusionDetector::score_streams: detector count mismatch");
  }
  const std::size_t n_frames = raw_streams.front().size();
  for (std::size_t m = 0; m < m_cnt; ++m) {
    if (raw_streams[m].size() != n_frames) {
      throw std::invalid_argument("ConformalFusionDetector::score_streams: lengths differ");
    }
  }
  std::vector<double> out(n_frames, 0.0);
  std::vector<double> row(m_cnt, 0.0);
  for (std::size_t t = 0; t < n_frames; ++t) {
    for (std::size_t m = 0; m < m_cnt; ++m) {
      row[m] = raw_streams[m][t];
    }
    out[t] = score_frame(row).fused_score;
  }
  return out;
}

VerdictData ConformalFusionDetector::to_verdict(
  const FusionResult & res, Hysteresis * hysteresis) const
{
  VerdictData v;
  v.source = cfg_.source;
  if (!std::isfinite(res.fused_score)) {
    v.score = BAD_INPUT_SCORE;
    v.violating = false;
    v.reason = cfg_.source + ": non-finite detector score";
    v.suggested_action = ACTION_NONE;
    return v;
  }
  const bool raw_violating = res.alarm;
  const bool fired = hysteresis != nullptr ? hysteresis->observe(raw_violating) : raw_violating;
  const double worst = std::max(
    alarm_threshold_ * cfg_.stop_multiplier, alarm_threshold_ + 1.0);
  const double norm = raw_violating ?
    std::max(DEGRADED_THRESHOLD, normalize(res.fused_score, alarm_threshold_ * 0.5, worst)) :
    0.0;
  const Severity sev = classify(norm);
  v.score = fired ? sev.score : 0.0;
  v.violating = fired && sev.score >= DEGRADED_THRESHOLD;
  v.suggested_action = v.violating ? sev.suggested_action : ACTION_NONE;
  if (v.violating) {
    v.reason = cfg_.source + ": " + res.dominant_name + " score=" +
      fmt::fixed(res.fused_score, 3) + " > thr=" + fmt::fixed(alarm_threshold_, 3) +
      " (p=" + fmt::fixed(res.min_p_value, 4) + ")";
  } else if (raw_violating) {
    v.reason = cfg_.source + ": " + res.dominant_name + " score=" +
      fmt::fixed(res.fused_score, 3) + " (pre-hysteresis)";
  } else {
    v.reason = cfg_.source + ": nominal (max=" + res.dominant_name + " " +
      fmt::fixed(res.fused_score, 3) + ")";
  }
  return v;
}

}  // namespace phm_core
