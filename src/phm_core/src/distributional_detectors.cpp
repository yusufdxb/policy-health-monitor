// Copyright 2026 Yusuf Guenena. MIT License.
#include "phm_core/distributional_detectors.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

#include "phm_core/calibration.hpp"
#include "phm_core/numerics.hpp"

namespace phm_core
{

namespace
{

bool all_finite(const double * x, std::size_t n)
{
  for (std::size_t i = 0; i < n; ++i) {
    if (!std::isfinite(x[i])) {
      return false;
    }
  }
  return true;
}

bool cholesky_factor(
  const std::vector<double> & a, std::size_t d, double jitter, std::vector<double> & l)
{
  l.assign(d * d, 0.0);
  for (std::size_t i = 0; i < d; ++i) {
    for (std::size_t j = 0; j <= i; ++j) {
      double sum = a[i * d + j] + (i == j ? jitter : 0.0);
      for (std::size_t k = 0; k < j; ++k) {
        sum -= l[i * d + k] * l[j * d + k];
      }
      if (i == j) {
        if (!(sum > 0.0) || !std::isfinite(sum)) {
          return false;
        }
        l[i * d + j] = std::sqrt(sum);
      } else {
        l[i * d + j] = sum / l[j * d + j];
      }
    }
  }
  return true;
}

}  // namespace

// ---------------------------------------------------------------------------
// ShrinkageMahalanobisDetector
// ---------------------------------------------------------------------------
ShrinkageMahalanobisDetector::ShrinkageMahalanobisDetector(ShrinkageMahalanobisConfig cfg)
: cfg_(cfg)
{
  if (cfg_.shrinkage > 1.0) {
    throw std::invalid_argument("ShrinkageMahalanobisDetector: shrinkage must be <= 1.0");
  }
  if (!(cfg_.reg_floor >= 0.0)) {
    throw std::invalid_argument("ShrinkageMahalanobisDetector: reg_floor must be >= 0");
  }
  if (!(cfg_.ewma_alpha > 0.0 && cfg_.ewma_alpha <= 1.0)) {
    throw std::invalid_argument("ShrinkageMahalanobisDetector: ewma_alpha must be in (0, 1]");
  }
}

void ShrinkageMahalanobisDetector::fit(const Matrix & cal)
{
  if (cal.rows < 3 || cal.cols == 0) {
    throw std::invalid_argument(
            "ShrinkageMahalanobisDetector::fit requires >= 3 rows and >= 1 col");
  }
  const std::size_t n = cal.rows;
  const std::size_t d = cal.cols;
  dim_ = d;

  mean_.assign(d, 0.0);
  for (std::size_t r = 0; r < n; ++r) {
    const double * x = cal.row(r);
    for (std::size_t j = 0; j < d; ++j) {
      mean_[j] += x[j];
    }
  }
  const double inv_n = 1.0 / static_cast<double>(n);
  for (std::size_t j = 0; j < d; ++j) {
    mean_[j] *= inv_n;
  }

  // Sample covariance S = (1/n) X_c^T X_c.
  std::vector<double> cov(d * d, 0.0);
  std::vector<double> centered(d, 0.0);
  for (std::size_t r = 0; r < n; ++r) {
    const double * x = cal.row(r);
    for (std::size_t j = 0; j < d; ++j) {
      centered[j] = x[j] - mean_[j];
    }
    for (std::size_t i = 0; i < d; ++i) {
      const double ci = centered[i];
      for (std::size_t j = 0; j <= i; ++j) {
        cov[i * d + j] += ci * centered[j];
      }
    }
  }
  for (std::size_t i = 0; i < d; ++i) {
    for (std::size_t j = 0; j <= i; ++j) {
      cov[i * d + j] *= inv_n;
      cov[j * d + i] = cov[i * d + j];
    }
  }

  // Target F = mu_tr * I, where mu_tr = trace(S) / d.
  double trace_s = 0.0;
  double frob_s2 = 0.0;
  for (std::size_t i = 0; i < d; ++i) {
    trace_s += cov[i * d + i];
    for (std::size_t j = 0; j < d; ++j) {
      const double s_ij = cov[i * d + j];
      frob_s2 += s_ij * s_ij;
    }
  }
  const double mu_tr = trace_s / static_cast<double>(d);

  double lambda = cfg_.shrinkage;
  if (lambda < 0.0) {
    // Ledoit-Wolf (2004) analytical shrinkage toward mu_tr * I.
    const double delta2 = std::max(0.0, frob_s2 / static_cast<double>(d) - mu_tr * mu_tr);
    double sum_term = 0.0;
    std::vector<double> sx(d, 0.0);
    for (std::size_t r = 0; r < n; ++r) {
      const double * x = cal.row(r);
      double norm2 = 0.0;
      for (std::size_t j = 0; j < d; ++j) {
        centered[j] = x[j] - mean_[j];
        norm2 += centered[j] * centered[j];
      }
      double x_s_x = 0.0;
      for (std::size_t i = 0; i < d; ++i) {
        double acc = 0.0;
        const double * row_i = cov.data() + i * d;
        for (std::size_t j = 0; j < d; ++j) {
          acc += row_i[j] * centered[j];
        }
        x_s_x += centered[i] * acc;
      }
      // ||x x^T - S||_F^2 = (||x||^2)^2 - 2 x^T S x + ||S||_F^2
      sum_term += std::max(0.0, norm2 * norm2 - 2.0 * x_s_x + frob_s2);
    }
    const double beta2_bar = sum_term /
      (static_cast<double>(n) * static_cast<double>(n) * static_cast<double>(d));
    const double beta2 = std::min(beta2_bar, delta2);
    lambda = delta2 > 1e-18 ? std::max(0.0, std::min(1.0, beta2 / delta2)) : 1.0;
  }
  fitted_shrinkage_ = lambda;

  // Sigma_reg = (1 - lambda) * S + lambda * mu_tr * I + reg_floor * I.
  const double diag_add = lambda * mu_tr + cfg_.reg_floor;
  for (std::size_t i = 0; i < d; ++i) {
    for (std::size_t j = 0; j < d; ++j) {
      cov[i * d + j] *= (1.0 - lambda);
    }
    cov[i * d + i] += diag_add;
  }

  bool ok = false;
  double jitter = 0.0;
  for (int attempt = 0; attempt < 10 && !ok; ++attempt) {
    ok = cholesky_factor(cov, d, jitter, chol_l_);
    if (!ok) {
      jitter = jitter == 0.0 ? std::max(cfg_.reg_floor, 1e-8) : jitter * 10.0;
    }
  }
  if (!ok) {
    throw std::runtime_error("ShrinkageMahalanobisDetector: Cholesky factorization failed");
  }

  work_.assign(d, 0.0);
  reset();
  fitted_ = true;
}

void ShrinkageMahalanobisDetector::reset()
{
  has_ewma_ = false;
  ewma_val_ = 0.0;
}

double ShrinkageMahalanobisDetector::score_frame(const double * x, std::size_t n)
{
  if (!fitted_) {
    throw std::logic_error("ShrinkageMahalanobisDetector not fitted");
  }
  if (n != dim_) {
    throw std::invalid_argument("ShrinkageMahalanobisDetector: dimension mismatch");
  }
  if (!all_finite(x, n)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  // Forward solve L y = (x - mean), computing ||y||^2 / d.
  double d2 = 0.0;
  for (std::size_t i = 0; i < dim_; ++i) {
    double s = x[i] - mean_[i];
    const double * row_i = chol_l_.data() + i * dim_;
    for (std::size_t k = 0; k < i; ++k) {
      s -= row_i[k] * work_[k];
    }
    const double yi = s / row_i[i];
    work_[i] = yi;
    d2 += yi * yi;
  }
  const double raw = d2 / static_cast<double>(dim_);
  if (cfg_.ewma_alpha >= 1.0) {
    return raw;
  }
  if (!has_ewma_) {
    ewma_val_ = raw;
    has_ewma_ = true;
  } else {
    ewma_val_ = cfg_.ewma_alpha * raw + (1.0 - cfg_.ewma_alpha) * ewma_val_;
  }
  return ewma_val_;
}

std::vector<double> ShrinkageMahalanobisDetector::score_stream(const Matrix & stream)
{
  reset();
  std::vector<double> out(stream.rows, 0.0);
  for (std::size_t r = 0; r < stream.rows; ++r) {
    out[r] = score_frame(stream.row(r), stream.cols);
  }
  return out;
}

// ---------------------------------------------------------------------------
// TwoSidedSpreadDetector
// ---------------------------------------------------------------------------
TwoSidedSpreadDetector::TwoSidedSpreadDetector(TwoSidedSpreadConfig cfg)
: cfg_(cfg)
{
  if (cfg_.window < 2) {
    throw std::invalid_argument("TwoSidedSpreadDetector: window must be >= 2");
  }
  if (!(cfg_.min_spread > 0.0)) {
    throw std::invalid_argument("TwoSidedSpreadDetector: min_spread must be > 0");
  }
}

double TwoSidedSpreadDetector::current_spread() const
{
  const std::size_t w = cfg_.window;
  double total_var = 0.0;
  for (std::size_t j = 0; j < dim_; ++j) {
    double mean = 0.0;
    for (std::size_t k = 0; k < w; ++k) {
      mean += ring_[k * dim_ + j];
    }
    mean /= static_cast<double>(w);
    double v = 0.0;
    for (std::size_t k = 0; k < w; ++k) {
      const double diff = ring_[k * dim_ + j] - mean;
      v += diff * diff;
    }
    total_var += v / static_cast<double>(w);
  }
  return total_var;
}

void TwoSidedSpreadDetector::fit(const Matrix & cal)
{
  if (cal.rows < cfg_.window || cal.cols == 0) {
    throw std::invalid_argument("TwoSidedSpreadDetector::fit: need rows >= window");
  }
  dim_ = cal.cols;
  const std::vector<double> spreads = rolling_spread(cal, cfg_.window);
  std::vector<double> log_s;
  log_s.reserve(spreads.size());
  for (double s : spreads) {
    if (std::isfinite(s)) {
      log_s.push_back(std::log(std::max(s, 0.0) + cfg_.min_spread));
    }
  }
  if (log_s.empty()) {
    throw std::invalid_argument("TwoSidedSpreadDetector::fit: no finite spreads");
  }
  log_med_ = quantile(log_s, 0.50);
  const double q01 = quantile(log_s, 0.01);
  const double q99 = quantile(log_s, 0.99);
  lo_scale_ = std::max(log_med_ - q01, 0.1);
  hi_scale_ = std::max(q99 - log_med_, 0.1);

  ring_.assign(cfg_.window * dim_, 0.0);
  reset();
  fitted_ = true;
}

void TwoSidedSpreadDetector::reset()
{
  std::fill(ring_.begin(), ring_.end(), 0.0);
  filled_ = 0;
  slot_ = 0;
}

double TwoSidedSpreadDetector::score_frame(const double * x, std::size_t n)
{
  if (!fitted_) {
    throw std::logic_error("TwoSidedSpreadDetector not fitted");
  }
  if (n != dim_) {
    throw std::invalid_argument("TwoSidedSpreadDetector: dimension mismatch");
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
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double ls = std::log(std::max(current_spread(), 0.0) + cfg_.min_spread);
  if (ls < log_med_) {
    return (log_med_ - ls) / lo_scale_;
  }
  return (ls - log_med_) / hi_scale_;
}

std::vector<double> TwoSidedSpreadDetector::score_stream(const Matrix & stream)
{
  reset();
  std::vector<double> out(stream.rows, 0.0);
  for (std::size_t r = 0; r < stream.rows; ++r) {
    out[r] = score_frame(stream.row(r), stream.cols);
  }
  return out;
}

}  // namespace phm_core
