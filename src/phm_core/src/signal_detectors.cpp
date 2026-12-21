// Copyright 2026 Yusuf Guenena. MIT License.
#include "phm_core/signal_detectors.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "phm_core/numerics.hpp"

namespace phm_core
{

namespace
{

constexpr double kMadToSigma = 1.4826;

bool all_finite(const double * x, std::size_t n)
{
  for (std::size_t i = 0; i < n; ++i) {
    if (!std::isfinite(x[i])) {
      return false;
    }
  }
  return true;
}

double vec_mean(const std::vector<double> & v)
{
  if (v.empty()) {
    return 0.0;
  }
  double s = 0.0;
  for (double x : v) {
    s += x;
  }
  return s / static_cast<double>(v.size());
}

double vec_std(const std::vector<double> & v, double mean)
{
  if (v.size() < 2) {
    return 0.0;
  }
  double s = 0.0;
  for (double x : v) {
    const double d = x - mean;
    s += d * d;
  }
  return std::sqrt(s / static_cast<double>(v.size()));
}

double vec_mad(const std::vector<double> & v, double med)
{
  if (v.empty()) {
    return 0.0;
  }
  std::vector<double> dev(v.size());
  for (std::size_t i = 0; i < v.size(); ++i) {
    dev[i] = std::abs(v[i] - med);
  }
  return kMadToSigma * quantile(std::move(dev), 0.5);
}

// Cholesky solve for SPD matrix A (p x p) and multiple RHS B (p x m).
// Returns W (p x m) solving A W = B. Uses small jitter escalation if needed.
Matrix solve_spd(const std::vector<double> & a_in, const Matrix & b)
{
  const std::size_t p = b.rows;
  const std::size_t m = b.cols;
  std::vector<double> l(p * p, 0.0);
  bool ok = false;
  double jitter = 0.0;
  for (int attempt = 0; attempt < 8 && !ok; ++attempt) {
    std::fill(l.begin(), l.end(), 0.0);
    ok = true;
    for (std::size_t i = 0; i < p && ok; ++i) {
      for (std::size_t j = 0; j <= i; ++j) {
        double sum = a_in[i * p + j] + (i == j ? jitter : 0.0);
        for (std::size_t k = 0; k < j; ++k) {
          sum -= l[i * p + k] * l[j * p + k];
        }
        if (i == j) {
          if (!(sum > 0.0) || !std::isfinite(sum)) {
            ok = false;
            break;
          }
          l[i * p + j] = std::sqrt(sum);
        } else {
          l[i * p + j] = sum / l[j * p + j];
        }
      }
    }
    if (!ok) {
      jitter = jitter == 0.0 ? 1e-9 : jitter * 10.0;
    }
  }
  if (!ok) {
    throw std::runtime_error("solve_spd: Cholesky factorization failed");
  }
  Matrix y(p, m, 0.0);
  for (std::size_t i = 0; i < p; ++i) {
    const double diag = l[i * p + i];
    for (std::size_t col = 0; col < m; ++col) {
      double s = b(i, col);
      for (std::size_t k = 0; k < i; ++k) {
        s -= l[i * p + k] * y(k, col);
      }
      y(i, col) = s / diag;
    }
  }
  Matrix w(p, m, 0.0);
  for (std::size_t ii = p; ii > 0; --ii) {
    const std::size_t i = ii - 1;
    const double diag = l[i * p + i];
    for (std::size_t col = 0; col < m; ++col) {
      double s = y(i, col);
      for (std::size_t k = i + 1; k < p; ++k) {
        s -= l[k * p + i] * w(k, col);
      }
      w(i, col) = s / diag;
    }
  }
  return w;
}

}  // namespace

// ---------------------------------------------------------------------------
// ChannelBoundsDetector
// ---------------------------------------------------------------------------
ChannelBoundsDetector::ChannelBoundsDetector(ChannelBoundsConfig cfg)
: cfg_(cfg)
{
  if (!(cfg_.min_scale > 0.0)) {
    throw std::invalid_argument("ChannelBoundsDetector: min_scale must be > 0");
  }
}

void ChannelBoundsDetector::fit(const Matrix & cal)
{
  if (cal.rows < 2 || cal.cols == 0) {
    throw std::invalid_argument("ChannelBoundsDetector::fit requires >= 2 rows and >= 1 col");
  }
  const std::size_t d = cal.cols;
  center_.assign(d, 0.0);
  scale_.assign(d, cfg_.min_scale);
  std::vector<double> col(cal.rows);
  for (std::size_t j = 0; j < d; ++j) {
    for (std::size_t r = 0; r < cal.rows; ++r) {
      col[r] = cal(r, j);
    }
    const double mu = vec_mean(col);
    const double sd = vec_std(col, mu);
    if (cfg_.use_robust) {
      const double med = quantile(col, 0.5);
      const double mad = vec_mad(col, med);
      center_[j] = med;
      scale_[j] = std::max({mad, sd, cfg_.min_scale});
    } else {
      center_[j] = mu;
      scale_[j] = std::max(sd, cfg_.min_scale);
    }
  }
  fitted_ = true;
}

double ChannelBoundsDetector::score_frame(const double * x, std::size_t n) const
{
  if (!fitted_) {
    throw std::logic_error("ChannelBoundsDetector not fitted");
  }
  if (n != center_.size()) {
    throw std::invalid_argument("ChannelBoundsDetector: dimension mismatch");
  }
  if (!all_finite(x, n)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  double worst = 0.0;
  for (std::size_t j = 0; j < n; ++j) {
    const double z = std::abs(x[j] - center_[j]) / scale_[j];
    if (z > worst) {
      worst = z;
    }
  }
  return worst;
}

std::vector<double> ChannelBoundsDetector::score_stream(const Matrix & stream) const
{
  std::vector<double> out(stream.rows, 0.0);
  for (std::size_t r = 0; r < stream.rows; ++r) {
    out[r] = score_frame(stream.row(r), stream.cols);
  }
  return out;
}

// ---------------------------------------------------------------------------
// FirstDiffJumpDetector
// ---------------------------------------------------------------------------
FirstDiffJumpDetector::FirstDiffJumpDetector(FirstDiffJumpConfig cfg)
: cfg_(cfg)
{
  if (!(cfg_.min_scale > 0.0)) {
    throw std::invalid_argument("FirstDiffJumpDetector: min_scale must be > 0");
  }
}

void FirstDiffJumpDetector::fit(const Matrix & cal)
{
  if (cal.rows < 3 || cal.cols == 0) {
    throw std::invalid_argument("FirstDiffJumpDetector::fit requires >= 3 rows and >= 1 col");
  }
  const std::size_t d = cal.cols;
  scale_.assign(d, cfg_.min_scale);
  std::vector<double> diffs(cal.rows - 1);
  for (std::size_t j = 0; j < d; ++j) {
    for (std::size_t r = 1; r < cal.rows; ++r) {
      diffs[r - 1] = cal(r, j) - cal(r - 1, j);
    }
    const double mu = vec_mean(diffs);
    const double sd = vec_std(diffs, mu);
    const double med = quantile(diffs, 0.5);
    const double mad = vec_mad(diffs, med);
    scale_[j] = std::max({mad, sd, cfg_.min_scale});
  }
  prev_.assign(d, 0.0);
  has_prev_ = false;
  fitted_ = true;
}

void FirstDiffJumpDetector::reset()
{
  has_prev_ = false;
  std::fill(prev_.begin(), prev_.end(), 0.0);
}

double FirstDiffJumpDetector::score_frame(const double * x, std::size_t n)
{
  if (!fitted_) {
    throw std::logic_error("FirstDiffJumpDetector not fitted");
  }
  if (n != scale_.size()) {
    throw std::invalid_argument("FirstDiffJumpDetector: dimension mismatch");
  }
  if (!all_finite(x, n)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  if (!has_prev_) {
    for (std::size_t j = 0; j < n; ++j) {
      prev_[j] = x[j];
    }
    has_prev_ = true;
    return 0.0;
  }
  double worst = 0.0;
  for (std::size_t j = 0; j < n; ++j) {
    const double z = std::abs(x[j] - prev_[j]) / scale_[j];
    if (z > worst) {
      worst = z;
    }
    prev_[j] = x[j];
  }
  return worst;
}

std::vector<double> FirstDiffJumpDetector::score_stream(const Matrix & stream)
{
  reset();
  std::vector<double> out(stream.rows, 0.0);
  for (std::size_t r = 0; r < stream.rows; ++r) {
    out[r] = score_frame(stream.row(r), stream.cols);
  }
  return out;
}

// ---------------------------------------------------------------------------
// CusumDriftDetector
// ---------------------------------------------------------------------------
CusumDriftDetector::CusumDriftDetector(CusumDriftConfig cfg)
: cfg_(cfg)
{
  if (cfg_.allowance < 0.0) {
    throw std::invalid_argument("CusumDriftDetector: allowance must be >= 0");
  }
  if (!(cfg_.decay > 0.0 && cfg_.decay <= 1.0)) {
    throw std::invalid_argument("CusumDriftDetector: decay must be in (0, 1]");
  }
  if (!(cfg_.min_scale > 0.0)) {
    throw std::invalid_argument("CusumDriftDetector: min_scale must be > 0");
  }
}

void CusumDriftDetector::fit(const Matrix & cal)
{
  if (cal.rows < 2 || cal.cols == 0) {
    throw std::invalid_argument("CusumDriftDetector::fit requires >= 2 rows and >= 1 col");
  }
  const std::size_t d = cal.cols;
  mean_.assign(d, 0.0);
  scale_.assign(d, cfg_.min_scale);
  std::vector<double> col(cal.rows);
  for (std::size_t j = 0; j < d; ++j) {
    for (std::size_t r = 0; r < cal.rows; ++r) {
      col[r] = cal(r, j);
    }
    const double mu = vec_mean(col);
    const double sd = vec_std(col, mu);
    mean_[j] = mu;
    scale_[j] = std::max(sd, cfg_.min_scale);
  }
  s_pos_.assign(d, 0.0);
  s_neg_.assign(d, 0.0);
  fitted_ = true;
}

void CusumDriftDetector::reset()
{
  std::fill(s_pos_.begin(), s_pos_.end(), 0.0);
  std::fill(s_neg_.begin(), s_neg_.end(), 0.0);
}

double CusumDriftDetector::score_frame(const double * x, std::size_t n)
{
  if (!fitted_) {
    throw std::logic_error("CusumDriftDetector not fitted");
  }
  if (n != mean_.size()) {
    throw std::invalid_argument("CusumDriftDetector: dimension mismatch");
  }
  if (!all_finite(x, n)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  double worst = 0.0;
  for (std::size_t j = 0; j < n; ++j) {
    const double z = (x[j] - mean_[j]) / scale_[j];
    s_pos_[j] = std::max(0.0, cfg_.decay * s_pos_[j] + z - cfg_.allowance);
    s_neg_[j] = std::max(0.0, cfg_.decay * s_neg_[j] - z - cfg_.allowance);
    worst = std::max({worst, s_pos_[j], s_neg_[j]});
  }
  return worst;
}

std::vector<double> CusumDriftDetector::score_stream(const Matrix & stream)
{
  reset();
  std::vector<double> out(stream.rows, 0.0);
  for (std::size_t r = 0; r < stream.rows; ++r) {
    out[r] = score_frame(stream.row(r), stream.cols);
  }
  return out;
}

// ---------------------------------------------------------------------------
// EwmaDriftDetector
// ---------------------------------------------------------------------------
EwmaDriftDetector::EwmaDriftDetector(EwmaDriftConfig cfg)
: cfg_(cfg)
{
  if (!(cfg_.alpha > 0.0 && cfg_.alpha <= 1.0)) {
    throw std::invalid_argument("EwmaDriftDetector: alpha must be in (0, 1]");
  }
  if (!(cfg_.min_scale > 0.0)) {
    throw std::invalid_argument("EwmaDriftDetector: min_scale must be > 0");
  }
}

void EwmaDriftDetector::fit(const Matrix & cal)
{
  if (cal.rows < 2 || cal.cols == 0) {
    throw std::invalid_argument("EwmaDriftDetector::fit requires >= 2 rows and >= 1 col");
  }
  const std::size_t d = cal.cols;
  mean_.assign(d, 0.0);
  scale_.assign(d, cfg_.min_scale);
  std::vector<double> col(cal.rows);
  for (std::size_t j = 0; j < d; ++j) {
    for (std::size_t r = 0; r < cal.rows; ++r) {
      col[r] = cal(r, j);
    }
    const double mu = vec_mean(col);
    const double sd = vec_std(col, mu);
    mean_[j] = mu;
    scale_[j] = std::max(sd, cfg_.min_scale);
  }
  ewma_.assign(d, 0.0);
  fitted_ = true;
}

void EwmaDriftDetector::reset()
{
  std::fill(ewma_.begin(), ewma_.end(), 0.0);
}

double EwmaDriftDetector::score_frame(const double * x, std::size_t n)
{
  if (!fitted_) {
    throw std::logic_error("EwmaDriftDetector not fitted");
  }
  if (n != mean_.size()) {
    throw std::invalid_argument("EwmaDriftDetector: dimension mismatch");
  }
  if (!all_finite(x, n)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  double worst = 0.0;
  const double one_m = 1.0 - cfg_.alpha;
  for (std::size_t j = 0; j < n; ++j) {
    const double z = (x[j] - mean_[j]) / scale_[j];
    ewma_[j] = cfg_.alpha * z + one_m * ewma_[j];
    const double a = std::abs(ewma_[j]);
    if (a > worst) {
      worst = a;
    }
  }
  return worst;
}

std::vector<double> EwmaDriftDetector::score_stream(const Matrix & stream)
{
  reset();
  std::vector<double> out(stream.rows, 0.0);
  for (std::size_t r = 0; r < stream.rows; ++r) {
    out[r] = score_frame(stream.row(r), stream.cols);
  }
  return out;
}

// ---------------------------------------------------------------------------
// WindowedRepeatDetector
// ---------------------------------------------------------------------------
WindowedRepeatDetector::WindowedRepeatDetector(WindowedRepeatConfig cfg)
: cfg_(std::move(cfg))
{
  if (cfg_.window < 2) {
    throw std::invalid_argument("WindowedRepeatDetector: window must be >= 2");
  }
}

void WindowedRepeatDetector::fit(const Matrix & cal)
{
  if (cal.rows < cfg_.window + 1 || cal.cols == 0) {
    throw std::invalid_argument("WindowedRepeatDetector::fit: need rows >= window + 1");
  }
  dim_ = cal.cols;
  if (cfg_.groups.empty()) {
    groups_.clear();
    groups_.reserve(dim_);
    for (std::size_t j = 0; j < dim_; ++j) {
      groups_.push_back({j});
    }
  } else {
    groups_ = cfg_.groups;
  }
  for (const auto & g : groups_) {
    if (g.empty()) {
      throw std::invalid_argument("WindowedRepeatDetector: empty group");
    }
    for (std::size_t c : g) {
      if (c >= dim_) {
        throw std::invalid_argument("WindowedRepeatDetector: group channel out of range");
      }
    }
  }
  const std::size_t ng = groups_.size();
  const std::size_t w = cfg_.window;
  base_rate_.assign(ng, 0.0);
  scale_rate_.assign(ng, 1.0 / static_cast<double>(w));

  // Measure calibration repeat-fraction distribution per group.
  std::vector<std::vector<double>> rates(ng);
  for (std::size_t g = 0; g < ng; ++g) {
    rates[g].reserve(cal.rows - 1);
  }
  std::vector<uint8_t> tmp_ring(ng * w, 0);
  std::vector<int> tmp_cnt(ng, 0);
  std::size_t tmp_filled = 0;
  std::size_t tmp_slot = 0;
  for (std::size_t r = 1; r < cal.rows; ++r) {
    const double * cur = cal.row(r);
    const double * prv = cal.row(r - 1);
    const std::size_t denom = std::min(tmp_filled + 1, w);
    for (std::size_t g = 0; g < ng; ++g) {
      bool eq = true;
      for (std::size_t c : groups_[g]) {
        if (cur[c] != prv[c]) {
          eq = false;
          break;
        }
      }
      const uint8_t bit = eq ? 1 : 0;
      const std::size_t idx = g * w + tmp_slot;
      if (tmp_filled >= w) {
        tmp_cnt[g] -= tmp_ring[idx];
      }
      tmp_ring[idx] = bit;
      tmp_cnt[g] += bit;
      if (r >= w) {
        rates[g].push_back(static_cast<double>(tmp_cnt[g]) / static_cast<double>(denom));
      }
    }
    tmp_slot = (tmp_slot + 1) % w;
    if (tmp_filled < w) {
      ++tmp_filled;
    }
  }
  const double step_floor = 1.0 / static_cast<double>(w);
  for (std::size_t g = 0; g < ng; ++g) {
    if (!rates[g].empty()) {
      const double med = quantile(rates[g], 0.5);
      const double q99 = quantile(rates[g], 0.99);
      base_rate_[g] = med;
      scale_rate_[g] = std::max(q99 - med, step_floor);
    }
  }

  ring_.assign(ng * w, 0);
  counts_.assign(ng, 0);
  prev_.assign(dim_, 0.0);
  has_prev_ = false;
  filled_ = 0;
  slot_ = 0;
  fitted_ = true;
}

void WindowedRepeatDetector::reset()
{
  std::fill(ring_.begin(), ring_.end(), 0);
  std::fill(counts_.begin(), counts_.end(), 0);
  std::fill(prev_.begin(), prev_.end(), 0.0);
  has_prev_ = false;
  filled_ = 0;
  slot_ = 0;
}

double WindowedRepeatDetector::score_frame(const double * x, std::size_t n)
{
  if (!fitted_) {
    throw std::logic_error("WindowedRepeatDetector not fitted");
  }
  if (n != dim_) {
    throw std::invalid_argument("WindowedRepeatDetector: dimension mismatch");
  }
  if (!all_finite(x, n)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  if (!has_prev_) {
    for (std::size_t j = 0; j < n; ++j) {
      prev_[j] = x[j];
    }
    has_prev_ = true;
    return 0.0;
  }
  const std::size_t ng = groups_.size();
  const std::size_t w = cfg_.window;
  const std::size_t denom = std::min(filled_ + 1, w);
  double worst = 0.0;
  for (std::size_t g = 0; g < ng; ++g) {
    bool eq = true;
    for (std::size_t c : groups_[g]) {
      if (x[c] != prev_[c]) {
        eq = false;
        break;
      }
    }
    const uint8_t bit = eq ? 1 : 0;
    const std::size_t idx = g * w + slot_;
    if (filled_ >= w) {
      counts_[g] -= ring_[idx];
    }
    ring_[idx] = bit;
    counts_[g] += bit;
    const double rate = static_cast<double>(counts_[g]) / static_cast<double>(denom);
    const double z = std::max(0.0, (rate - base_rate_[g]) / scale_rate_[g]);
    if (z > worst) {
      worst = z;
    }
  }
  for (std::size_t j = 0; j < n; ++j) {
    prev_[j] = x[j];
  }
  slot_ = (slot_ + 1) % w;
  if (filled_ < w) {
    ++filled_;
  }
  return worst;
}

std::vector<double> WindowedRepeatDetector::score_stream(const Matrix & stream)
{
  reset();
  std::vector<double> out(stream.rows, 0.0);
  for (std::size_t r = 0; r < stream.rows; ++r) {
    out[r] = score_frame(stream.row(r), stream.cols);
  }
  return out;
}

// ---------------------------------------------------------------------------
// ClippingSaturationDetector
// ---------------------------------------------------------------------------
ClippingSaturationDetector::ClippingSaturationDetector(ClippingSaturationConfig cfg)
: cfg_(cfg)
{
  if (cfg_.window < 4) {
    throw std::invalid_argument("ClippingSaturationDetector: window must be >= 4");
  }
}

double ClippingSaturationDetector::channel_raw_score(std::size_t ch) const
{
  const std::size_t w = filled_;
  if (w < 3) {
    return 0.0;
  }
  double w_min = std::numeric_limits<double>::infinity();
  double w_max = -std::numeric_limits<double>::infinity();
  for (std::size_t k = 0; k < w; ++k) {
    const double v = ring_[k * dim_ + ch];
    if (v < w_min) {
      w_min = v;
    }
    if (v > w_max) {
      w_max = v;
    }
  }
  const double span = w_max - w_min;
  if (span <= cfg_.flat_tol) {
    // Entire window is flat: count as saturated only if pinned at a nonzero cap.
    return std::abs(w_max) > cfg_.min_abs_flat ? 1.0 : 0.0;
  }
  int touches = 0;
  for (std::size_t k = 0; k < w; ++k) {
    const double v = ring_[k * dim_ + ch];
    if ((w_max - v) <= cfg_.flat_tol || (v - w_min) <= cfg_.flat_tol) {
      ++touches;
    }
  }
  // Every unclipped continuous window has exactly 1 min and 1 max (touches = 2).
  const int excess = std::max(0, touches - 2);
  return static_cast<double>(excess) / static_cast<double>(w - 2);
}

void ClippingSaturationDetector::fit(const Matrix & cal)
{
  if (cal.rows < cfg_.window || cal.cols == 0) {
    throw std::invalid_argument("ClippingSaturationDetector::fit: need rows >= window");
  }
  dim_ = cal.cols;
  base_.assign(dim_, 0.0);
  scale_.assign(dim_, 1.0 / static_cast<double>(cfg_.window - 2));
  ring_.assign(cfg_.window * dim_, 0.0);
  filled_ = 0;
  slot_ = 0;

  std::vector<std::vector<double>> raw(dim_);
  for (std::size_t j = 0; j < dim_; ++j) {
    raw[j].reserve(cal.rows);
  }
  for (std::size_t r = 0; r < cal.rows; ++r) {
    const double * x = cal.row(r);
    for (std::size_t j = 0; j < dim_; ++j) {
      ring_[slot_ * dim_ + j] = x[j];
    }
    slot_ = (slot_ + 1) % cfg_.window;
    if (filled_ < cfg_.window) {
      ++filled_;
    }
    if (filled_ == cfg_.window) {
      for (std::size_t j = 0; j < dim_; ++j) {
        raw[j].push_back(channel_raw_score(j));
      }
    }
  }
  const double step_floor = 1.0 / static_cast<double>(cfg_.window - 2);
  for (std::size_t j = 0; j < dim_; ++j) {
    const double med = quantile(raw[j], 0.5);
    const double q99 = quantile(raw[j], 0.99);
    base_[j] = med;
    scale_[j] = std::max(q99 - med, step_floor);
  }
  reset();
  fitted_ = true;
}

void ClippingSaturationDetector::reset()
{
  std::fill(ring_.begin(), ring_.end(), 0.0);
  filled_ = 0;
  slot_ = 0;
}

double ClippingSaturationDetector::score_frame(const double * x, std::size_t n)
{
  if (!fitted_) {
    throw std::logic_error("ClippingSaturationDetector not fitted");
  }
  if (n != dim_) {
    throw std::invalid_argument("ClippingSaturationDetector: dimension mismatch");
  }
  if (!all_finite(x, n)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  for (std::size_t j = 0; j < dim_; ++j) {
    ring_[slot_ * dim_ + j] = x[j];
  }
  slot_ = (slot_ + 1) % cfg_.window;
  if (filled_ < cfg_.window) {
    ++filled_;
  }
  if (filled_ < cfg_.window) {
    return 0.0;
  }
  double worst = 0.0;
  for (std::size_t j = 0; j < dim_; ++j) {
    const double s = channel_raw_score(j);
    const double z = std::max(0.0, (s - base_[j]) / scale_[j]);
    if (z > worst) {
      worst = z;
    }
  }
  return worst;
}

std::vector<double> ClippingSaturationDetector::score_stream(const Matrix & stream)
{
  reset();
  std::vector<double> out(stream.rows, 0.0);
  for (std::size_t r = 0; r < stream.rows; ++r) {
    out[r] = score_frame(stream.row(r), stream.cols);
  }
  return out;
}

// ---------------------------------------------------------------------------
// RoughnessVarianceDetector
// ---------------------------------------------------------------------------
RoughnessVarianceDetector::RoughnessVarianceDetector(RoughnessVarianceConfig cfg)
: cfg_(cfg)
{
  if (cfg_.window < 4) {
    throw std::invalid_argument("RoughnessVarianceDetector: window must be >= 4");
  }
  if (!(cfg_.min_var > 0.0)) {
    throw std::invalid_argument("RoughnessVarianceDetector: min_var must be > 0");
  }
}

void RoughnessVarianceDetector::compute_window_stats(
  std::size_t ch, double & vn, double & diff_rms, double & log_var) const
{
  const std::size_t w = cfg_.window;
  // Chronological order starts at slot_ when ring is full.
  double mean = 0.0;
  for (std::size_t k = 0; k < w; ++k) {
    const std::size_t idx = ((slot_ + k) % w) * dim_ + ch;
    mean += ring_[idx];
  }
  mean /= static_cast<double>(w);

  double var = 0.0;
  double msd = 0.0;
  double prev = ring_[((slot_) % w) * dim_ + ch];
  for (std::size_t k = 0; k < w; ++k) {
    const double v = ring_[((slot_ + k) % w) * dim_ + ch];
    const double d = v - mean;
    var += d * d;
    if (k > 0) {
      const double dv = v - prev;
      msd += dv * dv;
      prev = v;
    }
  }
  var /= static_cast<double>(w);
  msd /= static_cast<double>(w - 1);

  vn = msd / (2.0 * var + var_floor_[ch]);
  diff_rms = std::sqrt(msd);
  log_var = std::log(var + cfg_.min_var);
}

void RoughnessVarianceDetector::fit(const Matrix & cal)
{
  if (cal.rows < cfg_.window || cal.cols == 0) {
    throw std::invalid_argument("RoughnessVarianceDetector::fit: need rows >= window");
  }
  dim_ = cal.cols;
  var_floor_.assign(dim_, cfg_.min_var);
  for (std::size_t j = 0; j < dim_; ++j) {
    std::vector<double> col(cal.rows);
    for (std::size_t r = 0; r < cal.rows; ++r) {
      col[r] = cal(r, j);
    }
    const double mu = vec_mean(col);
    const double sd = vec_std(col, mu);
    var_floor_[j] = std::max(cfg_.floor_frac * sd * sd, cfg_.min_var);
  }

  ring_.assign(cfg_.window * dim_, 0.0);
  filled_ = 0;
  slot_ = 0;

  std::vector<std::vector<double>> vns(dim_), drms(dim_), lvars(dim_);
  for (std::size_t r = 0; r < cal.rows; ++r) {
    const double * x = cal.row(r);
    for (std::size_t j = 0; j < dim_; ++j) {
      ring_[slot_ * dim_ + j] = x[j];
    }
    slot_ = (slot_ + 1) % cfg_.window;
    if (filled_ < cfg_.window) {
      ++filled_;
    }
    if (filled_ == cfg_.window) {
      for (std::size_t j = 0; j < dim_; ++j) {
        double vn = 0.0;
        double dr = 0.0;
        double lv = 0.0;
        compute_window_stats(j, vn, dr, lv);
        vns[j].push_back(vn);
        drms[j].push_back(dr);
        lvars[j].push_back(lv);
      }
    }
  }

  vn_med_.assign(dim_, 0.0);
  vn_scale_.assign(dim_, 0.1);
  drms_med_.assign(dim_, 0.0);
  drms_scale_.assign(dim_, 1e-3);
  lvar_lo_.assign(dim_, 0.0);
  lvar_scale_.assign(dim_, 1.0);

  for (std::size_t j = 0; j < dim_; ++j) {
    vn_med_[j] = quantile(vns[j], 0.5);
    const double vn99 = quantile(vns[j], 0.99);
    vn_scale_[j] = std::max(vn99 - vn_med_[j], 0.05);

    drms_med_[j] = quantile(drms[j], 0.5);
    const double dr99 = quantile(drms[j], 0.99);
    drms_scale_[j] = std::max(dr99 - drms_med_[j], 1e-4);

    const double lv50 = quantile(lvars[j], 0.5);
    const double lv01 = quantile(lvars[j], 0.01);
    lvar_lo_[j] = lv01;
    lvar_scale_[j] = std::max(lv50 - lv01, 0.5);
  }
  reset();
  fitted_ = true;
}

void RoughnessVarianceDetector::reset()
{
  std::fill(ring_.begin(), ring_.end(), 0.0);
  filled_ = 0;
  slot_ = 0;
}

double RoughnessVarianceDetector::score_frame(const double * x, std::size_t n)
{
  if (!fitted_) {
    throw std::logic_error("RoughnessVarianceDetector not fitted");
  }
  if (n != dim_) {
    throw std::invalid_argument("RoughnessVarianceDetector: dimension mismatch");
  }
  if (!all_finite(x, n)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  for (std::size_t j = 0; j < dim_; ++j) {
    ring_[slot_ * dim_ + j] = x[j];
  }
  slot_ = (slot_ + 1) % cfg_.window;
  if (filled_ < cfg_.window) {
    ++filled_;
  }
  if (filled_ < cfg_.window) {
    return 0.0;
  }
  double worst = 0.0;
  for (std::size_t j = 0; j < dim_; ++j) {
    double vn = 0.0;
    double dr = 0.0;
    double lv = 0.0;
    compute_window_stats(j, vn, dr, lv);
    const double z_vn = std::max(0.0, (vn - vn_med_[j]) / vn_scale_[j]);
    const double z_dr = std::max(0.0, (dr - drms_med_[j]) / drms_scale_[j]);
    const double z_lv = std::max(0.0, (lvar_lo_[j] - lv) / lvar_scale_[j]);
    worst = std::max({worst, z_vn, z_dr, z_lv});
  }
  return worst;
}

std::vector<double> RoughnessVarianceDetector::score_stream(const Matrix & stream)
{
  reset();
  std::vector<double> out(stream.rows, 0.0);
  for (std::size_t r = 0; r < stream.rows; ++r) {
    out[r] = score_frame(stream.row(r), stream.cols);
  }
  return out;
}

// ---------------------------------------------------------------------------
// DynamicsConsistencyDetector
// ---------------------------------------------------------------------------
DynamicsConsistencyDetector::DynamicsConsistencyDetector(DynamicsConsistencyConfig cfg)
: cfg_(std::move(cfg))
{
  if (!(cfg_.dt > 0.0)) {
    throw std::invalid_argument("DynamicsConsistencyDetector: dt must be > 0");
  }
  if (cfg_.q_indices.size() != cfg_.dq_indices.size()) {
    throw std::invalid_argument("DynamicsConsistencyDetector: q_indices/dq_indices size mismatch");
  }
  if (cfg_.rms_window < 2) {
    throw std::invalid_argument("DynamicsConsistencyDetector: rms_window must be >= 2");
  }
  if (!(cfg_.ridge_reg > 0.0)) {
    throw std::invalid_argument("DynamicsConsistencyDetector: ridge_reg must be > 0");
  }
}

void DynamicsConsistencyDetector::fit(const Matrix & cal_state, const Matrix & cal_action)
{
  if (cal_state.rows < cfg_.rms_window + 2 || cal_state.cols == 0) {
    throw std::invalid_argument("DynamicsConsistencyDetector::fit: insufficient calibration rows");
  }
  dx_ = cal_state.cols;
  if (cal_action.rows > 0) {
    if (cal_action.rows != cal_state.rows || cal_action.cols == 0) {
      throw std::invalid_argument("DynamicsConsistencyDetector::fit: action shape mismatch");
    }
    da_ = cal_action.cols;
  } else {
    da_ = 0;
  }
  n_joints_ = cfg_.enable_kinematic ? cfg_.q_indices.size() : 0;
  for (std::size_t m = 0; m < n_joints_; ++m) {
    if (cfg_.q_indices[m] >= dx_ || cfg_.dq_indices[m] >= dx_) {
      throw std::invalid_argument("DynamicsConsistencyDetector::fit: joint index out of range");
    }
  }

  const std::size_t n_trans = cal_state.rows - 1;

  // 1. Kinematic consistency residual: (q[t] - q[t-1]) / dt - 0.5 * (dq[t] + dq[t-1]).
  kin_mean_.assign(n_joints_, 0.0);
  kin_scale_.assign(n_joints_, cfg_.min_scale);
  kin_inst_scale_ = 1.0;
  kin_cusum_scale_ = 1.0;
  kin_rms_scale_ = 1.0;
  if (n_joints_ > 0) {
    std::vector<double> r_col(n_trans);
    for (std::size_t m = 0; m < n_joints_; ++m) {
      const std::size_t iq = cfg_.q_indices[m];
      const std::size_t idq = cfg_.dq_indices[m];
      for (std::size_t t = 1; t < cal_state.rows; ++t) {
        const double fd = (cal_state(t, iq) - cal_state(t - 1, iq)) / cfg_.dt;
        const double avg_dq = 0.5 * (cal_state(t, idq) + cal_state(t - 1, idq));
        r_col[t - 1] = fd - avg_dq;
      }
      const double mu = vec_mean(r_col);
      const double sd = vec_std(r_col, mu);
      const double med = quantile(r_col, 0.5);
      const double mad = vec_mad(r_col, med);
      kin_mean_[m] = mu;
      kin_scale_[m] = std::max({sd, mad, cfg_.min_scale});
    }
    // Calibrate raw-max, CUSUM, and windowed-RMS scales across calibration stream.
    std::vector<double> inst_scores;
    std::vector<double> cusum_scores;
    std::vector<double> rms_scores;
    inst_scores.reserve(n_trans);
    cusum_scores.reserve(n_trans);
    rms_scores.reserve(n_trans);
    std::vector<double> sp(n_joints_, 0.0), sn(n_joints_, 0.0);
    std::vector<double> kring(cfg_.rms_window * n_joints_, 0.0);
    std::vector<double> ksum(n_joints_, 0.0);
    std::size_t kslot = 0;
    std::size_t kfill = 0;
    for (std::size_t t = 1; t < cal_state.rows; ++t) {
      double wi = 0.0;
      double wc = 0.0;
      double wr = 0.0;
      const std::size_t denom = std::min(kfill + 1, cfg_.rms_window);
      for (std::size_t m = 0; m < n_joints_; ++m) {
        const std::size_t iq = cfg_.q_indices[m];
        const std::size_t idq = cfg_.dq_indices[m];
        const double fd = (cal_state(t, iq) - cal_state(t - 1, iq)) / cfg_.dt;
        const double avg_dq = 0.5 * (cal_state(t, idq) + cal_state(t - 1, idq));
        const double z = ((fd - avg_dq) - kin_mean_[m]) / kin_scale_[m];
        wi = std::max(wi, std::abs(z));
        sp[m] = std::max(0.0, cfg_.kin_cusum_decay * sp[m] + z - cfg_.kin_cusum_allowance);
        sn[m] = std::max(0.0, cfg_.kin_cusum_decay * sn[m] - z - cfg_.kin_cusum_allowance);
        wc = std::max({wc, sp[m], sn[m]});
        const std::size_t idx = kslot * n_joints_ + m;
        if (kfill >= cfg_.rms_window) {
          ksum[m] -= kring[idx];
        }
        kring[idx] = z * z;
        ksum[m] += z * z;
        wr = std::max(wr, std::sqrt(std::max(0.0, ksum[m] / static_cast<double>(denom))));
      }
      inst_scores.push_back(wi);
      cusum_scores.push_back(wc);
      if (kfill + 1 >= cfg_.rms_window) {
        rms_scores.push_back(wr);
      }
      kslot = (kslot + 1) % cfg_.rms_window;
      if (kfill < cfg_.rms_window) {
        ++kfill;
      }
    }
    kin_inst_scale_ = std::max(quantile(inst_scores, 0.99), 1.0);
    kin_cusum_scale_ = std::max(quantile(cusum_scores, 0.99), 1.0);
    kin_rms_scale_ = rms_scores.empty() ? 1.0 : std::max(quantile(rms_scores, 0.99), 1.0);
  }

  // 2. Ridge-regularized 1-step linear state-action dynamics model.
  ar_res_mean_.assign(dx_, 0.0);
  ar_res_scale_.assign(dx_, cfg_.min_scale);
  if (cfg_.enable_ar_dynamics) {
    const std::size_t p = dx_ + da_ + 1;
    std::vector<double> ztz(p * p, 0.0);
    Matrix ztx(p, dx_, 0.0);
    std::vector<double> feat(p, 0.0);
    for (std::size_t t = 1; t < cal_state.rows; ++t) {
      const double * xp = cal_state.row(t - 1);
      const double * xn = cal_state.row(t);
      for (std::size_t i = 0; i < dx_; ++i) {
        feat[i] = xp[i];
      }
      if (da_ > 0) {
        const double * ap = cal_action.row(t - 1);
        for (std::size_t i = 0; i < da_; ++i) {
          feat[dx_ + i] = ap[i];
        }
      }
      feat[dx_ + da_] = 1.0;
      for (std::size_t i = 0; i < p; ++i) {
        const double fi = feat[i];
        for (std::size_t j = 0; j <= i; ++j) {
          ztz[i * p + j] += fi * feat[j];
        }
        for (std::size_t j = 0; j < dx_; ++j) {
          ztx(i, j) += fi * xn[j];
        }
      }
    }
    // Symmetrize and add ridge regularization (not on intercept).
    for (std::size_t i = 0; i < p; ++i) {
      for (std::size_t j = 0; j < i; ++j) {
        ztz[j * p + i] = ztz[i * p + j];
      }
      if (i < dx_ + da_) {
        ztz[i * p + i] += cfg_.ridge_reg * static_cast<double>(n_trans);
      } else {
        ztz[i * p + i] += 1e-6;
      }
    }
    ar_weights_ = solve_spd(ztz, ztx);

    // Compute calibration residuals and normalize per channel.
    Matrix res(n_trans, dx_, 0.0);
    for (std::size_t t = 1; t < cal_state.rows; ++t) {
      const double * xp = cal_state.row(t - 1);
      const double * xn = cal_state.row(t);
      for (std::size_t i = 0; i < dx_; ++i) {
        feat[i] = xp[i];
      }
      if (da_ > 0) {
        const double * ap = cal_action.row(t - 1);
        for (std::size_t i = 0; i < da_; ++i) {
          feat[dx_ + i] = ap[i];
        }
      }
      feat[dx_ + da_] = 1.0;
      for (std::size_t j = 0; j < dx_; ++j) {
        double pred = 0.0;
        for (std::size_t i = 0; i < p; ++i) {
          pred += feat[i] * ar_weights_(i, j);
        }
        res(t - 1, j) = xn[j] - pred;
      }
    }
    std::vector<double> col(n_trans);
    for (std::size_t j = 0; j < dx_; ++j) {
      for (std::size_t t = 0; t < n_trans; ++t) {
        col[t] = res(t, j);
      }
      const double mu = vec_mean(col);
      const double sd = vec_std(col, mu);
      ar_res_mean_[j] = mu;
      ar_res_scale_[j] = std::max(sd, cfg_.min_scale);
    }

    // Calibrate AR instantaneous and windowed-RMS sub-score scales.
    std::vector<double> ar_inst(n_trans, 0.0);
    std::vector<double> ar_rms;
    std::vector<double> rring(cfg_.rms_window * dx_, 0.0);
    std::vector<double> rsum(dx_, 0.0);
    std::size_t rslot = 0;
    std::size_t rfill = 0;
    for (std::size_t t = 0; t < n_trans; ++t) {
      double wi = 0.0;
      double wr = 0.0;
      const std::size_t denom = std::min(rfill + 1, cfg_.rms_window);
      for (std::size_t j = 0; j < dx_; ++j) {
        const double z = (res(t, j) - ar_res_mean_[j]) / ar_res_scale_[j];
        const double z2 = z * z;
        wi = std::max(wi, std::abs(z));
        const std::size_t idx = rslot * dx_ + j;
        if (rfill >= cfg_.rms_window) {
          rsum[j] -= rring[idx];
        }
        rring[idx] = z2;
        rsum[j] += z2;
        const double rms = std::sqrt(std::max(0.0, rsum[j] / static_cast<double>(denom)));
        wr = std::max(wr, rms);
      }
      ar_inst[t] = wi;
      if (rfill + 1 >= cfg_.rms_window) {
        ar_rms.push_back(wr);
      }
      rslot = (rslot + 1) % cfg_.rms_window;
      if (rfill < cfg_.rms_window) {
        ++rfill;
      }
    }
    ar_inst_scale_ = std::max(quantile(ar_inst, 0.99), 1.0);
    ar_rms_scale_ = ar_rms.empty() ? 1.0 : std::max(quantile(ar_rms, 0.99), 1.0);
  }

  // 3. Action jitter scale.
  da_scale_.assign(da_, cfg_.min_scale);
  jitter_scale_ = 1.0;
  if (cfg_.enable_action_jitter && da_ > 0) {
    std::vector<double> col(n_trans);
    for (std::size_t k = 0; k < da_; ++k) {
      for (std::size_t t = 1; t < cal_action.rows; ++t) {
        col[t - 1] = cal_action(t, k) - cal_action(t - 1, k);
      }
      const double mu = vec_mean(col);
      const double sd = vec_std(col, mu);
      da_scale_[k] = std::max(sd, cfg_.min_scale);
    }
    std::vector<double> jscores(n_trans, 0.0);
    for (std::size_t t = 1; t < cal_action.rows; ++t) {
      double w = 0.0;
      for (std::size_t k = 0; k < da_; ++k) {
        w = std::max(w, std::abs(cal_action(t, k) - cal_action(t - 1, k)) / da_scale_[k]);
      }
      jscores[t - 1] = w;
    }
    jitter_scale_ = std::max(quantile(jscores, 0.99), 1.0);
  }

  prev_state_.assign(dx_, 0.0);
  prev_action_.assign(da_, 0.0);
  kin_pos_.assign(n_joints_, 0.0);
  kin_neg_.assign(n_joints_, 0.0);
  kin_ring_.assign(cfg_.rms_window * n_joints_, 0.0);
  kin_sq_sum_.assign(n_joints_, 0.0);
  feat_buf_.assign(dx_ + da_ + 1, 0.0);
  res_ring_.assign(cfg_.rms_window * dx_, 0.0);
  res_sq_sum_.assign(dx_, 0.0);
  reset();
  fitted_ = true;
}

void DynamicsConsistencyDetector::reset()
{
  has_prev_ = false;
  std::fill(prev_state_.begin(), prev_state_.end(), 0.0);
  std::fill(prev_action_.begin(), prev_action_.end(), 0.0);
  std::fill(kin_pos_.begin(), kin_pos_.end(), 0.0);
  std::fill(kin_neg_.begin(), kin_neg_.end(), 0.0);
  std::fill(kin_ring_.begin(), kin_ring_.end(), 0.0);
  std::fill(kin_sq_sum_.begin(), kin_sq_sum_.end(), 0.0);
  kin_filled_ = 0;
  kin_slot_ = 0;
  std::fill(res_ring_.begin(), res_ring_.end(), 0.0);
  std::fill(res_sq_sum_.begin(), res_sq_sum_.end(), 0.0);
  res_filled_ = 0;
  res_slot_ = 0;
}

double DynamicsConsistencyDetector::score_frame(
  const double * state, std::size_t n_state, const double * action, std::size_t n_action)
{
  if (!fitted_) {
    throw std::logic_error("DynamicsConsistencyDetector not fitted");
  }
  if (n_state != dx_) {
    throw std::invalid_argument("DynamicsConsistencyDetector: state dimension mismatch");
  }
  if (da_ > 0 && (action == nullptr || n_action != da_)) {
    throw std::invalid_argument("DynamicsConsistencyDetector: action dimension mismatch");
  }
  if (!all_finite(state, n_state) || (da_ > 0 && !all_finite(action, n_action))) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  if (!has_prev_) {
    for (std::size_t i = 0; i < dx_; ++i) {
      prev_state_[i] = state[i];
    }
    for (std::size_t k = 0; k < da_; ++k) {
      prev_action_[k] = action[k];
    }
    has_prev_ = true;
    return 0.0;
  }

  double worst = 0.0;

  // 1. Kinematic consistency residual + CUSUM + windowed RMS.
  if (n_joints_ > 0) {
    double wi = 0.0;
    double wc = 0.0;
    double wr = 0.0;
    const std::size_t denom = std::min(kin_filled_ + 1, cfg_.rms_window);
    for (std::size_t m = 0; m < n_joints_; ++m) {
      const std::size_t iq = cfg_.q_indices[m];
      const std::size_t idq = cfg_.dq_indices[m];
      const double fd = (state[iq] - prev_state_[iq]) / cfg_.dt;
      const double avg_dq = 0.5 * (state[idq] + prev_state_[idq]);
      const double z = ((fd - avg_dq) - kin_mean_[m]) / kin_scale_[m];
      wi = std::max(wi, std::abs(z));
      kin_pos_[m] = std::max(
        0.0, cfg_.kin_cusum_decay * kin_pos_[m] + z - cfg_.kin_cusum_allowance);
      kin_neg_[m] = std::max(
        0.0, cfg_.kin_cusum_decay * kin_neg_[m] - z - cfg_.kin_cusum_allowance);
      wc = std::max({wc, kin_pos_[m], kin_neg_[m]});
      const std::size_t idx = kin_slot_ * n_joints_ + m;
      if (kin_filled_ >= cfg_.rms_window) {
        kin_sq_sum_[m] -= kin_ring_[idx];
      }
      kin_ring_[idx] = z * z;
      kin_sq_sum_[m] += z * z;
      if (kin_filled_ + 1 >= cfg_.rms_window) {
        wr = std::max(wr, std::sqrt(std::max(0.0, kin_sq_sum_[m] / static_cast<double>(denom))));
      }
    }
    kin_slot_ = (kin_slot_ + 1) % cfg_.rms_window;
    if (kin_filled_ < cfg_.rms_window) {
      ++kin_filled_;
    }
    worst = std::max({worst, wi / kin_inst_scale_, wc / kin_cusum_scale_, wr / kin_rms_scale_});
  }

  // 2. Linear AR state-action prediction residual.
  if (cfg_.enable_ar_dynamics) {
    const std::size_t p = dx_ + da_ + 1;
    for (std::size_t i = 0; i < dx_; ++i) {
      feat_buf_[i] = prev_state_[i];
    }
    for (std::size_t k = 0; k < da_; ++k) {
      feat_buf_[dx_ + k] = prev_action_[k];
    }
    feat_buf_[dx_ + da_] = 1.0;

    double wi = 0.0;
    double wr = 0.0;
    const std::size_t denom = std::min(res_filled_ + 1, cfg_.rms_window);
    for (std::size_t j = 0; j < dx_; ++j) {
      double pred = 0.0;
      for (std::size_t i = 0; i < p; ++i) {
        pred += feat_buf_[i] * ar_weights_(i, j);
      }
      const double z = ((state[j] - pred) - ar_res_mean_[j]) / ar_res_scale_[j];
      const double z2 = z * z;
      wi = std::max(wi, std::abs(z));
      const std::size_t idx = res_slot_ * dx_ + j;
      if (res_filled_ >= cfg_.rms_window) {
        res_sq_sum_[j] -= res_ring_[idx];
      }
      res_ring_[idx] = z2;
      res_sq_sum_[j] += z2;
      if (res_filled_ + 1 >= cfg_.rms_window) {
        const double rms = std::sqrt(std::max(0.0, res_sq_sum_[j] / static_cast<double>(denom)));
        wr = std::max(wr, rms);
      }
    }
    res_slot_ = (res_slot_ + 1) % cfg_.rms_window;
    if (res_filled_ < cfg_.rms_window) {
      ++res_filled_;
    }
    worst = std::max({worst, wi / ar_inst_scale_, wr / ar_rms_scale_});
  }

  // 3. Action jitter residual.
  if (cfg_.enable_action_jitter && da_ > 0) {
    double wj = 0.0;
    for (std::size_t k = 0; k < da_; ++k) {
      wj = std::max(wj, std::abs(action[k] - prev_action_[k]) / da_scale_[k]);
    }
    worst = std::max(worst, wj / jitter_scale_);
  }

  for (std::size_t i = 0; i < dx_; ++i) {
    prev_state_[i] = state[i];
  }
  for (std::size_t k = 0; k < da_; ++k) {
    prev_action_[k] = action[k];
  }
  return worst;
}

std::vector<double> DynamicsConsistencyDetector::score_stream(
  const Matrix & state, const Matrix & action)
{
  reset();
  if (da_ > 0 && action.rows != state.rows) {
    throw std::invalid_argument("DynamicsConsistencyDetector::score_stream: row count mismatch");
  }
  std::vector<double> out(state.rows, 0.0);
  for (std::size_t r = 0; r < state.rows; ++r) {
    const double * a = da_ > 0 ? action.row(r) : nullptr;
    out[r] = score_frame(state.row(r), state.cols, a, da_);
  }
  return out;
}

}  // namespace phm_core
