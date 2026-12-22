// Copyright 2026 Yusuf Guenena. MIT License.
#include "phm_core/stream_detectors.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "phm_core/numerics.hpp"

namespace phm_core
{

namespace
{

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kTiny = 1e-9;

bool finite(const double * v, std::size_t n)
{
  for (std::size_t i = 0; i < n; ++i) {
    if (!std::isfinite(v[i])) {
      return false;
    }
  }
  return true;
}

// Running mean and variance per channel (Welford).
struct Moments
{
  explicit Moments(std::size_t d)
  : mean(d, 0.0), m2(d, 0.0) {}
  void add(const double * v)
  {
    n += 1.0;
    for (std::size_t j = 0; j < mean.size(); ++j) {
      const double d = v[j] - mean[j];
      mean[j] += d / n;
      m2[j] += d * (v[j] - mean[j]);
    }
  }
  // Standard deviation per channel. A channel that did not vary has no scale:
  // it is reported as +infinity, so that dividing by it ignores the channel.
  std::vector<double> stddev() const
  {
    std::vector<double> s(m2.size(), kInf);
    for (std::size_t j = 0; j < m2.size(); ++j) {
      const double v = std::sqrt(m2[j] / std::max(1.0, n));
      if (v > 1e-9 * std::max(1.0, std::abs(mean[j]))) {
        s[j] = v;
      }
    }
    return s;
  }
  double n = 0.0;
  std::vector<double> mean;
  std::vector<double> m2;
};

// A constant sensor channel would make any later change infinitely unlikely,
// or be ignored without notice. Neither is a fit, so it is refused.
void require_variation(const std::vector<double> & scale, const char * what)
{
  for (std::size_t j = 0; j < scale.size(); ++j) {
    if (!std::isfinite(scale[j])) {
      throw std::invalid_argument(
              std::string("stream detector: ") + what + " " + std::to_string(j) +
              " did not vary in the fitting data");
    }
  }
}

Moments sensor_moments(const RecordingRefs & recs, std::size_t nx)
{
  Moments m(nx);
  for (const auto * r : recs) {
    for (std::size_t t = 0; t < r->x.rows; ++t) {
      m.add(r->x.row(t));
    }
  }
  return m;
}

// Lower Cholesky factor of a symmetric positive definite matrix, in place.
void cholesky(Matrix & a)
{
  const std::size_t n = a.rows;
  for (std::size_t i = 0; i < n; ++i) {
    for (std::size_t j = 0; j <= i; ++j) {
      double s = a(i, j);
      for (std::size_t k = 0; k < j; ++k) {
        s -= a(i, k) * a(j, k);
      }
      if (i == j) {
        if (!(s > 0.0)) {
          throw std::runtime_error("stream detector fit: matrix is not positive definite");
        }
        a(i, i) = std::sqrt(s);
      } else {
        a(i, j) = s / a(j, j);
      }
    }
  }
}

// Ridge regression y = w * (feature - mean) / std + intercept, accumulated one
// sample at a time from standardized features.
class Ridge
{
public:
  Ridge(std::vector<double> mean, std::vector<double> scale, std::size_t ny)
  : mean_(std::move(mean)), scale_(std::move(scale)), ny_(ny),
    f_(mean_.size() + 1, 1.0), xtx_(f_.size(), f_.size()), xty_(f_.size(), ny) {}

  void add(const double * feature, const double * y)
  {
    standardize(feature);
    for (std::size_t i = 0; i < f_.size(); ++i) {
      for (std::size_t j = 0; j <= i; ++j) {
        xtx_(i, j) += f_[i] * f_[j];
      }
      for (std::size_t k = 0; k < ny_; ++k) {
        xty_(i, k) += f_[i] * y[k];
      }
    }
    ++n_;
  }

  void solve(double lambda)
  {
    const std::size_t p = f_.size();
    for (std::size_t i = 0; i < p; ++i) {
      // The intercept (last feature) gets only a numerical jitter.
      xtx_(i, i) += (i + 1 < p ? lambda : 1e-9) * static_cast<double>(std::max<std::size_t>(n_, 1));
    }
    cholesky(xtx_);
    w_ = Matrix(ny_, p);
    std::vector<double> v(p);
    for (std::size_t k = 0; k < ny_; ++k) {
      for (std::size_t i = 0; i < p; ++i) {
        double s = xty_(i, k);
        for (std::size_t j = 0; j < i; ++j) {
          s -= xtx_(i, j) * v[j];
        }
        v[i] = s / xtx_(i, i);
      }
      for (std::size_t i = p; i-- > 0; ) {
        double s = v[i];
        for (std::size_t j = i + 1; j < p; ++j) {
          s -= xtx_(j, i) * v[j];
        }
        v[i] = s / xtx_(i, i);
        w_(k, i) = v[i];
      }
    }
  }

  void predict(const double * feature, double * y)
  {
    standardize(feature);
    for (std::size_t k = 0; k < ny_; ++k) {
      double s = 0.0;
      const double * w = w_.row(k);
      for (std::size_t i = 0; i < f_.size(); ++i) {
        s += w[i] * f_[i];
      }
      y[k] = s;
    }
  }

private:
  void standardize(const double * feature)
  {
    for (std::size_t i = 0; i < mean_.size(); ++i) {
      f_[i] = (feature[i] - mean_[i]) / scale_[i];
    }
  }
  std::vector<double> mean_;
  std::vector<double> scale_;
  std::size_t ny_;
  std::vector<double> f_;
  Matrix xtx_;
  Matrix xty_;
  Matrix w_;
  std::size_t n_ = 0;
};

// Turns a residual vector per tick into one score: for each channel the
// instantaneous size, a signed exponential average (drift) and a short RMS
// (noise), each divided by the 99.9th percentile it reached while fitting.
class ResidualMonitor
{
public:
  void fit(const std::vector<Matrix> & residuals)
  {
    d_ = residuals.front().cols;
    Moments m(d_);
    for (const auto & r : residuals) {
      for (std::size_t t = 0; t < r.rows; ++t) {
        m.add(r.row(t));
      }
    }
    mean_ = m.mean;
    std_ = m.stddev();
    require_variation(std_, "residual");
    for (auto & s : scale_) {
      s.assign(d_, 1.0);
    }
    std::vector<std::vector<double>> stats[3];
    for (auto & s : stats) {
      s.resize(d_);
    }
    for (const auto & r : residuals) {
      reset();
      for (std::size_t t = 0; t < r.rows; ++t) {
        step(r.row(t));
        for (std::size_t j = 0; j < d_; ++j) {
          stats[0][j].push_back(inst_[j]);
          stats[1][j].push_back(std::abs(ewma_[j]));
          stats[2][j].push_back(rms(j));
        }
      }
    }
    for (int k = 0; k < 3; ++k) {
      for (std::size_t j = 0; j < d_; ++j) {
        scale_[k][j] = std::max(kTiny, quantile(std::move(stats[k][j]), 0.999));
      }
    }
    reset();
  }
  void reset()
  {
    inst_.assign(d_, 0.0);
    ewma_.assign(d_, 0.0);
    ring_ = Matrix(kWindow, d_);
    n_ = 0;
  }
  double update(const double * r)
  {
    step(r);
    double worst = 0.0;
    for (std::size_t j = 0; j < d_; ++j) {
      worst = std::max(
        {worst, inst_[j] / scale_[0][j], std::abs(ewma_[j]) / scale_[1][j],
          rms(j) / scale_[2][j]});
    }
    return worst;
  }

private:
  static constexpr std::size_t kWindow = 10;
  static constexpr double kSmoothing = 0.1;
  void step(const double * r)
  {
    double * slot = ring_.row(n_ % kWindow);
    for (std::size_t j = 0; j < d_; ++j) {
      const double z = (r[j] - mean_[j]) / std_[j];
      inst_[j] = std::abs(z);
      ewma_[j] += kSmoothing * (z - ewma_[j]);
      slot[j] = z * z;
    }
    ++n_;
  }
  double rms(std::size_t j) const
  {
    double s = 0.0;
    for (std::size_t k = 0; k < kWindow; ++k) {
      s += ring_(k, j);
    }
    return std::sqrt(s / static_cast<double>(kWindow));
  }
  std::size_t d_ = 0;
  std::size_t n_ = 0;
  std::vector<double> mean_;
  std::vector<double> std_;
  std::vector<double> scale_[3];
  std::vector<double> inst_;
  std::vector<double> ewma_;
  Matrix ring_;
};

// ---------------------------------------------------------------------------

class ZScore : public StreamDetector
{
public:
  DetectorPtr clone() const override {return std::make_unique<ZScore>(*this);}
  void reset() override {}

protected:
  void do_fit(const RecordingRefs & recs) override
  {
    const Moments m = sensor_moments(recs, nx_);
    mean_ = m.mean;
    std_ = m.stddev();
  }
  double do_update(const double * x, const double *, const double *) override
  {
    double worst = 0.0;
    for (std::size_t j = 0; j < nx_; ++j) {
      worst = std::max(worst, std::abs(x[j] - mean_[j]) / std_[j]);
    }
    return worst;
  }

private:
  std::vector<double> mean_;
  std::vector<double> std_;
};

class RateLimit : public StreamDetector
{
public:
  DetectorPtr clone() const override {return std::make_unique<RateLimit>(*this);}
  void reset() override {has_prev_ = false;}

protected:
  void do_fit(const RecordingRefs & recs) override
  {
    Moments m(nx_);
    std::vector<double> d(nx_);
    for (const auto * r : recs) {
      for (std::size_t t = 1; t < r->x.rows; ++t) {
        for (std::size_t j = 0; j < nx_; ++j) {
          d[j] = r->x(t, j) - r->x(t - 1, j);
        }
        m.add(d.data());
      }
    }
    std_ = m.stddev();
    require_variation(std_, "difference of sensor channel");
    prev_.assign(nx_, 0.0);
  }
  double do_update(const double * x, const double *, const double *) override
  {
    double worst = 0.0;
    for (std::size_t j = 0; j < nx_; ++j) {
      if (has_prev_) {
        worst = std::max(worst, std::abs(x[j] - prev_[j]) / std_[j]);
      }
      prev_[j] = x[j];
    }
    has_prev_ = true;
    return worst;
  }

private:
  std::vector<double> std_;
  std::vector<double> prev_;
  bool has_prev_ = false;
};

class Cusum : public StreamDetector
{
public:
  DetectorPtr clone() const override {return std::make_unique<Cusum>(*this);}
  explicit Cusum(double slack)
  : slack_(slack) {}
  void reset() override
  {
    pos_.assign(nx_, 0.0);
    neg_.assign(nx_, 0.0);
  }

protected:
  void do_fit(const RecordingRefs & recs) override
  {
    const Moments m = sensor_moments(recs, nx_);
    mean_ = m.mean;
    std_ = m.stddev();
  }
  double do_update(const double * x, const double *, const double *) override
  {
    double worst = 0.0;
    for (std::size_t j = 0; j < nx_; ++j) {
      const double z = (x[j] - mean_[j]) / std_[j];
      pos_[j] = std::max(0.0, pos_[j] + z - slack_);
      neg_[j] = std::max(0.0, neg_[j] - z - slack_);
      worst = std::max({worst, pos_[j], neg_[j]});
    }
    return worst;
  }

private:
  double slack_;
  std::vector<double> mean_;
  std::vector<double> std_;
  std::vector<double> pos_;
  std::vector<double> neg_;
};

// ---------------------------------------------------------------------------

class RepeatFraction : public StreamDetector
{
public:
  DetectorPtr clone() const override {return std::make_unique<RepeatFraction>(*this);}
  RepeatFraction(const SignalLayout & layout, std::size_t window)
  : window_(window)
  {
    if (window < 2) {
      throw std::invalid_argument("repeat fraction: window must be >= 2");
    }
    if (!layout.gyro.empty()) {
      groups_.push_back(layout.gyro);
    }
    for (std::size_t m = 0; m < layout.q.size(); ++m) {
      groups_.push_back({layout.q[m], layout.dq.at(m)});
    }
    if (groups_.empty()) {
      throw std::invalid_argument("repeat fraction: the layout names no channels");
    }
  }
  void reset() override
  {
    ring_.assign(window_ * groups_.size(), 0);
    count_.assign(groups_.size(), 0);
    prev_.assign(nx_, 0.0);
    has_prev_ = false;
    n_ = 0;
  }

protected:
  double do_resolution() const override {return 1.0 / static_cast<double>(window_);}
  void do_fit(const RecordingRefs &) override
  {
    for (const auto & g : groups_) {
      for (std::size_t c : g) {
        if (c >= nx_) {
          throw std::invalid_argument("repeat fraction: channel out of range");
        }
      }
    }
  }
  double do_update(const double * x, const double *, const double *) override
  {
    int worst = 0;
    const std::size_t slot = n_ % window_;
    for (std::size_t g = 0; g < groups_.size(); ++g) {
      bool same = has_prev_;
      for (std::size_t c : groups_[g]) {
        same = same && x[c] == prev_[c];
      }
      uint8_t & cell = ring_[slot * groups_.size() + g];
      count_[g] += static_cast<int>(same) - static_cast<int>(cell);
      cell = same ? 1 : 0;
      worst = std::max(worst, count_[g]);
    }
    std::copy(x, x + nx_, prev_.begin());
    has_prev_ = true;
    ++n_;
    return static_cast<double>(worst) / static_cast<double>(window_);
  }

private:
  std::size_t window_;
  std::vector<std::vector<std::size_t>> groups_;
  std::vector<uint8_t> ring_;
  std::vector<int> count_;
  std::vector<double> prev_;
  bool has_prev_ = false;
  std::size_t n_ = 0;
};

class Saturation : public StreamDetector
{
public:
  DetectorPtr clone() const override {return std::make_unique<Saturation>(*this);}
  explicit Saturation(std::size_t window)
  : window_(window)
  {
    if (window < 4) {
      throw std::invalid_argument("saturation: window must be >= 4");
    }
  }
  void reset() override
  {
    ring_ = Matrix(window_, nx_);
    n_ = 0;
  }

protected:
  // One extra tie in the most tolerant channel.
  double do_resolution() const override
  {
    return 1.0 / (1.0 + *std::max_element(healthy_.begin(), healthy_.end()));
  }
  void do_fit(const RecordingRefs & recs) override
  {
    healthy_.assign(nx_, 0);
    std::vector<int> worst(nx_, 0);
    for (const auto * r : recs) {
      reset();
      for (std::size_t t = 0; t < r->x.rows; ++t) {
        push(r->x.row(t));
        for (std::size_t j = 0; n_ >= window_ && j < nx_; ++j) {
          worst[j] = std::max(worst[j], excess(j));
        }
      }
    }
    healthy_ = worst;
  }
  double do_update(const double * x, const double *, const double *) override
  {
    push(x);
    double worst = 0.0;
    for (std::size_t j = 0; n_ >= window_ && j < nx_; ++j) {
      worst = std::max(
        worst, static_cast<double>(excess(j)) / static_cast<double>(1 + healthy_[j]));
    }
    return worst;
  }

private:
  void push(const double * x)
  {
    std::copy(x, x + nx_, ring_.row(n_ % window_));
    ++n_;
  }
  // Samples on the window extremes beyond the one each that any window has.
  int excess(std::size_t j) const
  {
    double lo = kInf;
    double hi = -kInf;
    int at_lo = 0;
    int at_hi = 0;
    for (std::size_t k = 0; k < window_; ++k) {
      const double v = ring_(k, j);
      if (v < lo) {
        lo = v;
        at_lo = 0;
      }
      if (v > hi) {
        hi = v;
        at_hi = 0;
      }
      at_lo += v == lo ? 1 : 0;
      at_hi += v == hi ? 1 : 0;
    }
    return lo == hi ? static_cast<int>(window_) : at_lo + at_hi - 2;
  }
  std::size_t window_;
  Matrix ring_;
  std::size_t n_ = 0;
  std::vector<int> healthy_;
};

class Roughness : public StreamDetector
{
public:
  DetectorPtr clone() const override {return std::make_unique<Roughness>(*this);}
  explicit Roughness(std::size_t window)
  : window_(window)
  {
    if (window < 4) {
      throw std::invalid_argument("roughness: window must be >= 4");
    }
  }
  void reset() override
  {
    ring_ = Matrix(window_, nx_);
    n_ = 0;
  }

protected:
  void do_fit(const RecordingRefs & recs) override
  {
    const std::vector<double> sd = sensor_moments(recs, nx_).stddev();
    floor_.resize(nx_);
    for (std::size_t j = 0; j < nx_; ++j) {
      floor_[j] = 1e-6 * sd[j] * sd[j];
    }
    std::vector<std::vector<double>> level(nx_);
    std::vector<std::vector<double>> ratio(nx_);
    for (const auto * r : recs) {
      reset();
      for (std::size_t t = 0; t < r->x.rows; ++t) {
        push(r->x.row(t));
        for (std::size_t j = 0; n_ >= window_ && j < nx_; ++j) {
          const Stat s = stat(j);
          level[j].push_back(s.level);
          ratio[j].push_back(s.ratio);
        }
      }
    }
    if (level[0].empty()) {
      throw std::invalid_argument("roughness: every recording is shorter than the window");
    }
    level_ = ranges(level);
    ratio_ = ranges(ratio);
  }
  double do_update(const double * x, const double *, const double *) override
  {
    push(x);
    double worst = 0.0;
    for (std::size_t j = 0; n_ >= window_ && j < nx_; ++j) {
      const Stat s = stat(j);
      worst = std::max(
        {worst, (s.level - level_[j].mid) / level_[j].up,
          (level_[j].mid - s.level) / level_[j].down,
          (s.ratio - ratio_[j].mid) / ratio_[j].up});
    }
    return worst;
  }

private:
  struct Stat
  {
    double level;  // log mean squared difference
    double ratio;  // log von Neumann ratio, 0 for white noise
  };
  struct Range
  {
    double mid;
    double up;
    double down;
  };
  static std::vector<Range> ranges(const std::vector<std::vector<double>> & v)
  {
    std::vector<Range> out;
    for (const auto & c : v) {
      const double mid = quantile(c, 0.5);
      // At least a factor of e^0.1, so a channel that never varied while
      // fitting does not get an arbitrarily small range.
      out.push_back(
        {mid, std::max(0.1, quantile(c, 0.999) - mid), std::max(0.1, mid - quantile(c, 0.001))});
    }
    return out;
  }
  void push(const double * x)
  {
    std::copy(x, x + nx_, ring_.row(n_ % window_));
    ++n_;
  }
  Stat stat(std::size_t j) const
  {
    double sum = 0.0;
    double sq = 0.0;
    double diff = 0.0;
    double prev = 0.0;
    const double ref = ring_(0, j);  // keeps sum and sq small
    for (std::size_t k = 0; k < window_; ++k) {
      const double v = ring_((n_ + k) % window_, j) - ref;
      sum += v;
      sq += v * v;
      if (k > 0) {
        diff += (v - prev) * (v - prev);
      }
      prev = v;
    }
    const double w = static_cast<double>(window_);
    const double var = std::max(0.0, sq / w - (sum / w) * (sum / w));
    const double msd = diff / (w - 1.0);
    return {std::log(msd + floor_[j]), std::log((msd + floor_[j]) / (2.0 * var + floor_[j]))};
  }
  std::size_t window_;
  Matrix ring_;
  std::size_t n_ = 0;
  std::vector<double> floor_;
  std::vector<Range> level_;
  std::vector<Range> ratio_;
};

// ---------------------------------------------------------------------------

class Mahalanobis : public StreamDetector
{
public:
  DetectorPtr clone() const override {return std::make_unique<Mahalanobis>(*this);}
  Mahalanobis(bool latent, double smoothing)
  : latent_(latent), smoothing_(smoothing)
  {
    if (!(smoothing > 0.0 && smoothing <= 1.0)) {
      throw std::invalid_argument("mahalanobis: smoothing must be in (0, 1]");
    }
  }
  void reset() override {has_value_ = false;}

protected:
  bool uses_latent() const override {return latent_;}
  void do_fit(const RecordingRefs & recs) override
  {
    const std::size_t d = latent_ ? nz_ : nx_;
    Moments m(d);
    for (const auto * r : recs) {
      const Matrix & v = latent_ ? r->z : r->x;
      for (std::size_t t = 0; t < v.rows; ++t) {
        m.add(v.row(t));
      }
    }
    mean_ = m.mean;
    std_ = m.stddev();
    // A latent unit that was constant while fitting (a dead unit) has an
    // infinite scale here and does not contribute to the distance.
    // Correlation matrix S, then Ledoit and Wolf (2004) shrinkage toward the
    // identity, which is mean(diag(S)) * I once the channels are standardized.
    Matrix s(d, d);
    std::vector<double> u(d);
    double fourth = 0.0;  // sum of |u|^4
    for (const auto * r : recs) {
      const Matrix & v = latent_ ? r->z : r->x;
      for (std::size_t t = 0; t < v.rows; ++t) {
        double norm2 = 0.0;
        for (std::size_t i = 0; i < d; ++i) {
          u[i] = (v(t, i) - mean_[i]) / std_[i];
          norm2 += u[i] * u[i];
          for (std::size_t j = 0; j <= i; ++j) {
            s(i, j) += u[i] * u[j];
          }
        }
        fourth += norm2 * norm2;
      }
    }
    double frob2 = 0.0;
    double trace = 0.0;
    for (std::size_t i = 0; i < d; ++i) {
      for (std::size_t j = 0; j <= i; ++j) {
        s(i, j) /= m.n;
        frob2 += (i == j ? 1.0 : 2.0) * s(i, j) * s(i, j);
      }
      trace += s(i, i);
    }
    const double mu = trace / static_cast<double>(d);
    const double delta2 = frob2 - mu * mu * static_cast<double>(d);
    // sum_t |u u' - S|^2 / n^2 = (sum_t |u|^4 - n |S|^2) / n^2.
    const double beta2 = std::max(0.0, (fourth / m.n - frob2) / m.n);
    const double lambda = delta2 > 0.0 ? std::min(1.0, beta2 / delta2) : 1.0;
    for (std::size_t i = 0; i < d; ++i) {
      for (std::size_t j = 0; j <= i; ++j) {
        s(i, j) *= 1.0 - lambda;
      }
      s(i, i) += lambda * mu + 1e-6;
    }
    cholesky(s);
    // Kept by columns: do_update() subtracts one solved unknown from all later
    // rows at a time. Every row sees the same subtractions in the same order
    // as row by row, so the result is the same to the last bit.
    columns_ = Matrix(d, d);
    for (std::size_t i = 0; i < d; ++i) {
      for (std::size_t k = 0; k <= i; ++k) {
        columns_(k, i) = s(i, k);
      }
    }
    y_.assign(d, 0.0);
  }
  double do_update(const double * x, const double *, const double * z) override
  {
    const double * v = latent_ ? z : x;
    double d2 = 0.0;
    const std::size_t d = y_.size();
    double * y = y_.data();
    for (std::size_t i = 0; i < d; ++i) {
      y[i] = (v[i] - mean_[i]) / std_[i];
    }
    for (std::size_t k = 0; k < d; ++k) {
      const double * l = columns_.row(k);
      const double solved = y[k] / l[k];
      y[k] = solved;
      d2 += solved * solved;
      for (std::size_t i = k + 1; i < d; ++i) {
        y[i] -= l[i] * solved;
      }
    }
    const double value = d2 / static_cast<double>(y_.size());
    smoothed_ = has_value_ ? smoothed_ + smoothing_ * (value - smoothed_) : value;
    has_value_ = true;
    return smoothed_;
  }

private:
  bool latent_;
  double smoothing_;
  std::vector<double> mean_;
  std::vector<double> std_;
  Matrix columns_;  // row k: column k of the Cholesky factor
  std::vector<double> y_;
  double smoothed_ = 0.0;
  bool has_value_ = false;
};

// ---------------------------------------------------------------------------

// Shared driver: a subclass turns the current tick plus its own history into a
// residual vector; the monitor scores it.
class ResidualDetector : public StreamDetector
{
public:
  void reset() override
  {
    monitor_.reset();
    clear_history();
  }

protected:
  bool uses_action() const override {return true;}
  virtual void prepare(const RecordingRefs & recs) = 0;
  virtual void clear_history() = 0;
  // Fills `r`; false while the history is too short.
  virtual bool residual(const double * x, const double * a, std::vector<double> & r) = 0;

  void do_fit(const RecordingRefs & recs) override
  {
    prepare(recs);
    std::vector<Matrix> all;
    for (const auto * rec : recs) {
      clear_history();
      Matrix m;
      for (std::size_t t = 0; t < rec->x.rows; ++t) {
        if (residual(rec->x.row(t), rec->a.row(t), r_)) {
          m.cols = r_.size();
          ++m.rows;
          m.data.insert(m.data.end(), r_.begin(), r_.end());
        }
      }
      if (m.rows > 0) {
        all.push_back(std::move(m));
      }
    }
    if (all.empty()) {
      throw std::invalid_argument("residual detector: recordings are too short");
    }
    monitor_.fit(all);
  }
  double do_update(const double * x, const double * a, const double *) override
  {
    return residual(x, a, r_) ? monitor_.update(r_.data()) : 0.0;
  }

private:
  ResidualMonitor monitor_;
  std::vector<double> r_;
};

void check_joints(const SignalLayout & l, std::size_t nx)
{
  if (l.q.empty() || l.q.size() != l.dq.size() || !(l.dt > 0.0)) {
    throw std::invalid_argument("signal layout: q and dq must match and dt must be > 0");
  }
  for (std::size_t m = 0; m < l.q.size(); ++m) {
    if (l.q[m] >= nx || l.dq[m] >= nx) {
      throw std::invalid_argument("signal layout: joint channel out of range");
    }
  }
}

class KinematicResidual : public ResidualDetector
{
public:
  DetectorPtr clone() const override {return std::make_unique<KinematicResidual>(*this);}
  explicit KinematicResidual(SignalLayout layout)
  : l_(std::move(layout)) {}

protected:
  void prepare(const RecordingRefs &) override
  {
    check_joints(l_, nx_);
    prev_.assign(nx_, 0.0);
  }
  void clear_history() override {has_prev_ = false;}
  bool residual(const double * x, const double *, std::vector<double> & r) override
  {
    const bool ready = has_prev_;
    r.resize(l_.q.size());
    for (std::size_t m = 0; ready && m < r.size(); ++m) {
      const std::size_t q = l_.q[m];
      const std::size_t dq = l_.dq[m];
      r[m] = (x[q] - prev_[q]) / l_.dt - 0.5 * (x[dq] + prev_[dq]);
    }
    std::copy(x, x + nx_, prev_.begin());
    has_prev_ = true;
    return ready;
  }

private:
  SignalLayout l_;
  std::vector<double> prev_;
  bool has_prev_ = false;
};

// Ridge prediction of selected sensor channels from a feature vector the
// subclass assembles out of past ticks.
class PredictionResidual : public ResidualDetector
{
protected:
  virtual std::size_t feature_size() const = 0;
  // Fills `f` from the history; false while it is too short.
  virtual bool feature(std::vector<double> & f) const = 0;
  virtual void push(const double * x, const double * a) = 0;
  virtual const std::vector<std::size_t> & targets() const = 0;
  // One model per target channel, or one shared model for all of them.
  virtual std::size_t models() const = 0;

  void fit_models(const RecordingRefs & recs)
  {
    f_.assign(feature_size(), 0.0);
    y_.assign(targets().size(), 0.0);
    const std::size_t per_f = f_.size() / models();
    const std::size_t per_y = y_.size() / models();
    Moments fm(f_.size());
    each(recs, [&](const double *) {fm.add(f_.data());});
    const std::vector<double> sd = fm.stddev();
    ridge_.clear();
    for (std::size_t k = 0; k < models(); ++k) {
      const auto b = static_cast<std::ptrdiff_t>(k * per_f);
      const auto e = static_cast<std::ptrdiff_t>((k + 1) * per_f);
      ridge_.emplace_back(
        std::vector<double>(fm.mean.begin() + b, fm.mean.begin() + e),
        std::vector<double>(sd.begin() + b, sd.begin() + e), per_y);
    }
    each(
      recs, [&](const double * x) {
        for (std::size_t i = 0; i < y_.size(); ++i) {
          y_[i] = x[targets()[i]];
        }
        for (std::size_t k = 0; k < ridge_.size(); ++k) {
          ridge_[k].add(f_.data() + k * per_f, y_.data() + k * per_y);
        }
      });
    for (auto & r : ridge_) {
      r.solve(1e-3);
    }
  }
  bool residual(const double * x, const double * a, std::vector<double> & r) override
  {
    const bool ready = feature(f_);
    if (ready) {
      r.resize(y_.size());
      const std::size_t per_f = f_.size() / ridge_.size();
      const std::size_t per_y = y_.size() / ridge_.size();
      for (std::size_t k = 0; k < ridge_.size(); ++k) {
        ridge_[k].predict(f_.data() + k * per_f, y_.data() + k * per_y);
      }
      for (std::size_t i = 0; i < y_.size(); ++i) {
        r[i] = x[targets()[i]] - y_[i];
      }
    }
    push(x, a);
    return ready;
  }

private:
  void each(const RecordingRefs & recs, const std::function<void(const double *)> & fn)
  {
    for (const auto * r : recs) {
      clear_history();
      for (std::size_t t = 0; t < r->x.rows; ++t) {
        if (feature(f_)) {
          fn(r->x.row(t));
        }
        push(r->x.row(t), r->a.row(t));
      }
    }
  }
  std::vector<double> f_;
  std::vector<double> y_;
  std::vector<Ridge> ridge_;
};

class StateActionResidual : public PredictionResidual
{
public:
  DetectorPtr clone() const override {return std::make_unique<StateActionResidual>(*this);}

protected:
  void prepare(const RecordingRefs & recs) override
  {
    targets_.resize(nx_);
    for (std::size_t j = 0; j < nx_; ++j) {
      targets_[j] = j;
    }
    fit_models(recs);
  }
  void clear_history() override {n_ = 0;}
  std::size_t models() const override {return 1;}
  std::size_t feature_size() const override {return nx_ + 2 * na_;}
  const std::vector<std::size_t> & targets() const override {return targets_;}
  bool feature(std::vector<double> & f) const override
  {
    if (n_ < 2) {
      return false;
    }
    std::copy(hist_.begin(), hist_.end(), f.begin());
    return true;
  }
  void push(const double * x, const double * a) override
  {
    hist_.resize(nx_ + 2 * na_);
    const auto a1 = hist_.begin() + static_cast<std::ptrdiff_t>(nx_);
    std::copy(a1, a1 + static_cast<std::ptrdiff_t>(na_), a1 + static_cast<std::ptrdiff_t>(na_));
    std::copy(x, x + nx_, hist_.begin());
    std::copy(a, a + na_, a1);
    ++n_;
  }

private:
  std::vector<std::size_t> targets_;
  std::vector<double> hist_;  // x[t-1], a[t-1], a[t-2]
  std::size_t n_ = 0;
};

class CommandTracking : public PredictionResidual
{
public:
  DetectorPtr clone() const override {return std::make_unique<CommandTracking>(*this);}
  CommandTracking(SignalLayout layout, std::size_t lags)
  : l_(std::move(layout)), lags_(lags)
  {
    if (lags < 1) {
      throw std::invalid_argument("command tracking: lags must be >= 1");
    }
  }

protected:
  void prepare(const RecordingRefs & recs) override
  {
    check_joints(l_, nx_);
    if (na_ != l_.q.size()) {
      throw std::invalid_argument("command tracking: one action element per joint is required");
    }
    hist_ = Matrix(lags_, na_);
    fit_models(recs);
  }
  void clear_history() override {n_ = 0;}
  std::size_t models() const override {return na_;}
  std::size_t feature_size() const override {return na_ * lags_;}
  const std::vector<std::size_t> & targets() const override {return l_.q;}
  bool feature(std::vector<double> & f) const override
  {
    if (n_ < lags_) {
      return false;
    }
    for (std::size_t m = 0; m < na_; ++m) {
      for (std::size_t k = 0; k < lags_; ++k) {
        f[m * lags_ + k] = hist_((n_ - 1 - k) % lags_, m);
      }
    }
    return true;
  }
  void push(const double *, const double * a) override
  {
    std::copy(a, a + na_, hist_.row(n_ % lags_));
    ++n_;
  }

private:
  SignalLayout l_;
  std::size_t lags_;
  Matrix hist_;
  std::size_t n_ = 0;
};

class ModeScaled : public StreamDetector
{
public:
  DetectorPtr clone() const override {return std::make_unique<ModeScaled>(*this);}
  explicit ModeScaled(DetectorPtr inner)
  : inner_(std::move(inner))
  {
    if (!inner_) {
      throw std::invalid_argument("mode scaling: no detector given");
    }
  }
  ModeScaled(const ModeScaled & o)
  : StreamDetector(o), inner_(o.inner_->clone()), scale_(o.scale_) {}
  void reset() override {inner_->reset();}

protected:
  // Input checks for unused streams are left to the inner detector.
  void do_fit(const RecordingRefs & recs) override
  {
    inner_->fit(recs);
    scale_.assign(kModes, 0.0);
    for (const auto * r : recs) {
      const std::vector<double> s = inner_->score(*r);
      for (std::size_t t = 0; t < s.size(); ++t) {
        double & m = scale_[r->mode.empty() ? 0 : r->mode[t]];
        m = std::max(m, s[t]);
      }
    }
    const double widest =
      std::max({kTiny, inner_->resolution(), *std::max_element(scale_.begin(), scale_.end())});
    for (double & v : scale_) {
      // A mode that scored exactly 0 throughout says nothing about its range.
      v = v > 0.0 ? v : widest;
    }
  }
  double do_update(const double * x, const double * a, const double * z) override
  {
    return inner_->update(x, a, z, mode_) / scale_[mode_];
  }

  double do_resolution() const override
  {
    return inner_->resolution() / *std::max_element(scale_.begin(), scale_.end());
  }

private:
  DetectorPtr inner_;
  std::vector<double> scale_;
};

}  // namespace

// ---------------------------------------------------------------------------

void StreamDetector::fit(const RecordingRefs & recordings)
{
  if (recordings.empty()) {
    throw std::invalid_argument("stream detector: no recordings to fit on");
  }
  nx_ = recordings.front()->x.cols;
  na_ = recordings.front()->a.cols;
  nz_ = recordings.front()->z.cols;
  if (nx_ == 0 || (uses_latent() && nz_ == 0)) {
    throw std::invalid_argument("stream detector: an input it needs is not recorded");
  }
  for (const auto * r : recordings) {
    if (r->x.rows == 0 || r->x.cols != nx_ || r->a.cols != na_ || r->a.rows != r->x.rows ||
      r->z.cols != nz_ || (nz_ > 0 && r->z.rows != r->x.rows) ||
      (!r->mode.empty() && r->mode.size() != r->x.rows))
    {
      throw std::invalid_argument("stream detector: recording dimensions differ");
    }
    if (std::any_of(r->mode.begin(), r->mode.end(), [](uint8_t m) {return m >= kModes;})) {
      throw std::invalid_argument("stream detector: unknown mode");
    }
    if (!finite(r->x.data.data(), r->x.data.size()) ||
      !finite(r->a.data.data(), r->a.data.size()) || !finite(r->z.data.data(), r->z.data.size()))
    {
      throw std::invalid_argument("stream detector: fitting data contains NaN or Inf");
    }
  }
  require_variation(sensor_moments(recordings, nx_).stddev(), "sensor channel");
  do_fit(recordings);
  fitted_ = true;
  reset();
}

double StreamDetector::resolution() const
{
  if (!fitted_) {
    throw std::logic_error("stream detector: resolution before fit");
  }
  return do_resolution();
}

double StreamDetector::update(
  const double * x, const double * a, const double * z, std::size_t mode)
{
  if (!fitted_) {
    throw std::logic_error("stream detector: update before fit");
  }
  if (mode >= kModes) {
    throw std::invalid_argument("stream detector: unknown mode");
  }
  mode_ = mode;
  if (!finite(x, nx_) || (uses_action() && !finite(a, na_)) || (uses_latent() && !finite(z, nz_))) {
    return kInf;
  }
  return do_update(x, a, z);
}

std::vector<double> StreamDetector::score(const StreamRecording & r)
{
  if (r.x.cols != nx_ || r.a.cols != na_ || r.a.rows != r.x.rows || r.z.cols != nz_ ||
    (nz_ > 0 && r.z.rows != r.x.rows) || (!r.mode.empty() && r.mode.size() != r.x.rows))
  {
    throw std::invalid_argument("stream detector: recording dimensions differ from the fit");
  }
  reset();
  std::vector<double> out(r.x.rows);
  for (std::size_t t = 0; t < r.x.rows; ++t) {
    out[t] = update(r.x.row(t), r.a.row(t), nz_ > 0 ? r.z.row(t) : nullptr,
        r.mode.empty() ? 0 : r.mode[t]);
  }
  return out;
}

DetectorPtr make_zscore() {return std::make_unique<ZScore>();}
DetectorPtr make_rate_limit() {return std::make_unique<RateLimit>();}
DetectorPtr make_cusum(double slack) {return std::make_unique<Cusum>(slack);}
DetectorPtr make_repeat_fraction(const SignalLayout & layout, std::size_t window)
{
  return std::make_unique<RepeatFraction>(layout, window);
}
DetectorPtr make_saturation(std::size_t window) {return std::make_unique<Saturation>(window);}
DetectorPtr make_roughness(std::size_t window) {return std::make_unique<Roughness>(window);}
DetectorPtr make_mahalanobis_sensor(double smoothing)
{
  return std::make_unique<Mahalanobis>(false, smoothing);
}
DetectorPtr make_mahalanobis_latent(double smoothing)
{
  return std::make_unique<Mahalanobis>(true, smoothing);
}
DetectorPtr make_kinematic_residual(const SignalLayout & layout)
{
  return std::make_unique<KinematicResidual>(layout);
}
DetectorPtr make_state_action_residual() {return std::make_unique<StateActionResidual>();}
DetectorPtr make_mode_scaled(DetectorPtr inner)
{
  return std::make_unique<ModeScaled>(std::move(inner));
}
DetectorPtr make_command_tracking(const SignalLayout & layout, std::size_t lags)
{
  return std::make_unique<CommandTracking>(layout, lags);
}

// ---------------------------------------------------------------------------

MaxFusion::MaxFusion(std::vector<Factory> factories, std::size_t folds)
: factories_(std::move(factories)), folds_(folds)
{
  if (factories_.empty() || folds < 2) {
    throw std::invalid_argument("max fusion: need at least one detector and two folds");
  }
}

MaxFusion::MaxFusion(const MaxFusion & o)
: StreamDetector(o), factories_(o.factories_), folds_(o.folds_), scale_(o.scale_),
  dominant_(o.dominant_)
{
  for (const auto & m : o.members_) {
    members_.push_back(m->clone());
  }
}

DetectorPtr MaxFusion::clone() const {return std::make_unique<MaxFusion>(*this);}

void MaxFusion::reset()
{
  for (auto & m : members_) {
    m->reset();
  }
  dominant_ = 0;
}

void MaxFusion::do_fit(const RecordingRefs & recordings)
{
  // Assign whole groups to folds, in order of first appearance.
  std::map<std::string, std::size_t> group_index;
  for (const auto * r : recordings) {
    group_index.emplace(r->group, group_index.size());
  }
  if (group_index.size() < 2) {
    throw std::invalid_argument("max fusion: cross-fitting needs at least two groups");
  }
  const std::size_t folds = std::min(folds_, group_index.size());
  scale_.assign(factories_.size(), kTiny);
  for (std::size_t f = 0; f < folds; ++f) {
    RecordingRefs fit;
    RecordingRefs held;
    for (const auto * r : recordings) {
      (group_index.at(r->group) % folds == f ? held : fit).push_back(r);
    }
    for (std::size_t i = 0; i < factories_.size(); ++i) {
      const DetectorPtr d = factories_[i]();
      d->fit(fit);
      for (const auto * r : held) {
        const std::vector<double> s = d->score(*r);
        scale_[i] = std::max({scale_[i], d->resolution(), *std::max_element(s.begin(), s.end())});
      }
    }
  }
  members_.clear();
  for (const auto & make : factories_) {
    members_.push_back(make());
    members_.back()->fit(recordings);
  }
}

double MaxFusion::do_update(const double * x, const double * a, const double * z)
{
  double worst = 0.0;
  dominant_ = 0;
  for (std::size_t i = 0; i < members_.size(); ++i) {
    const double s = members_[i]->update(x, a, z, mode_) / scale_[i];
    if (s > worst) {
      worst = s;
      dominant_ = i;
    }
  }
  return worst;
}

RecordingThreshold recording_threshold(std::vector<double> recording_maxima, double alpha)
{
  if (recording_maxima.empty() || !(alpha > 0.0 && alpha < 1.0)) {
    throw std::invalid_argument("recording_threshold: need maxima and alpha in (0, 1)");
  }
  std::sort(recording_maxima.begin(), recording_maxima.end());
  const double n = static_cast<double>(recording_maxima.size());
  // The small offset keeps an exact integer from being rounded up.
  const double rank = std::min(n, std::ceil((n + 1.0) * (1.0 - alpha) - 1e-9));
  RecordingThreshold out;
  out.threshold = recording_maxima[static_cast<std::size_t>(std::max(1.0, rank)) - 1];
  out.alpha = 1.0 - rank / (n + 1.0);
  return out;
}

}  // namespace phm_core
