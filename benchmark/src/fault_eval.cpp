// Copyright 2026 Yusuf Guenena. MIT License.
// Detector bank, recording-level scoring and the two evaluation modes.
#include "phm_bench/fault_eval.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "phm_core/adapters.hpp"
#include "phm_core/calibration.hpp"
#include "phm_core/format.hpp"
#include "phm_core/numerics.hpp"
#include "phm_core/ood_core.hpp"
#include "phm_core/spread_backend.hpp"

namespace phm_bench
{

using phm_core::MaxFusion;
using phm_core::StreamRecording;
using phm_core::fmt::fixed;
using phm_core::numpy_random::Generator;

namespace
{

// The existing detectors with their deployed settings.
constexpr std::size_t kOodWindow = 30;
constexpr int kOodConsecutive = 3;
constexpr int kGyroRepeats = 5;
constexpr int kJointRepeats = 12;
constexpr std::size_t kExisting = 3;  // names() before the stream detectors

std::vector<MaxFusion::Factory> baseline_factories()
{
  return {
    []() {return phm_core::make_mode_scaled(phm_core::make_zscore());},
    []() {return phm_core::make_mode_scaled(phm_core::make_rate_limit());},
    []() {return phm_core::make_mode_scaled(phm_core::make_cusum());}};
}

// Every stream detector is scaled per mode, the baselines included.
std::vector<MaxFusion::Factory> new_factories(bool with_latent)
{
  std::vector<MaxFusion::Factory> f = {
    []() {return phm_core::make_mode_scaled(phm_core::make_repeat_fraction(sensor_layout()));},
    []() {return phm_core::make_mode_scaled(phm_core::make_saturation());},
    []() {return phm_core::make_mode_scaled(phm_core::make_roughness());},
    []() {return phm_core::make_mode_scaled(phm_core::make_mahalanobis_sensor());},
    []() {return phm_core::make_mode_scaled(phm_core::make_kinematic_residual(sensor_layout()));},
    []() {return phm_core::make_mode_scaled(phm_core::make_state_action_residual());},
    []() {return phm_core::make_mode_scaled(phm_core::make_command_tracking(sensor_layout()));}};
  if (with_latent) {
    f.insert(
      f.begin() + 4,
      []() {return phm_core::make_mode_scaled(phm_core::make_mahalanobis_latent());});
  }
  return f;
}

phm_core::StaleSignalAdapter stale_adapter()
{
  std::vector<phm_core::StaleGroup> groups{{"gyro", {0, 1, 2}, kGyroRepeats}};
  for (std::size_t m = 0; m < kJoints; ++m) {
    groups.push_back({"joint" + std::to_string(m), {kQ + m, kDq + m}, kJointRepeats});
  }
  return phm_core::StaleSignalAdapter("sensors", groups);
}

phm_core::OodCore ood_core(double threshold)
{
  phm_core::OodConfig c;
  c.window = kOodWindow;
  c.threshold = threshold;
  c.min_consecutive = kOodConsecutive;
  return phm_core::OodCore(c, phm_core::make_plain_backend());
}

StreamRecording rows(const StreamRecording & r, std::size_t begin, std::size_t end)
{
  begin = std::min(begin, r.x.rows);
  end = std::min(end, r.x.rows);
  return {r.group, r.x.slice_rows(begin, end), r.a.slice_rows(begin, end),
    r.z.slice_rows(begin, end),
    std::vector<uint8_t>(
      r.mode.begin() + static_cast<std::ptrdiff_t>(begin),
      r.mode.begin() + static_cast<std::ptrdiff_t>(end))};
}

void parallel_for(std::size_t n, int threads, const std::function<void(std::size_t, int)> & fn)
{
  std::atomic<std::size_t> next{0};
  std::exception_ptr error;
  std::mutex mutex;
  std::vector<std::thread> pool;
  for (int w = 0; w < std::max(1, threads); ++w) {
    pool.emplace_back(
      [&, w]() {
        try {
          for (std::size_t i = next++; i < n; i = next++) {
            fn(i, w);
          }
        } catch (...) {
          const std::lock_guard<std::mutex> lock(mutex);
          error = std::current_exception();
          next = n;
        }
      });
  }
  for (auto & t : pool) {
    t.join();
  }
  if (error) {
    std::rethrow_exception(error);
  }
}

}  // namespace

// ---------------------------------------------------------------------------
// Detector bank
// ---------------------------------------------------------------------------
const std::vector<std::string> & DetectorBank::names()
{
  static const std::vector<std::string> n = {
    "existing_latent_spread", "existing_stale", "existing_combined",
    "baseline_zscore", "baseline_rate_limit", "baseline_cusum",
    "repeat_fraction", "saturation", "roughness", "mahalanobis_sensor", "mahalanobis_latent",
    "kinematic_residual", "state_action_residual", "command_tracking",
    "fusion_baselines", "fusion_new", "fusion_all"};
  return n;
}

DetectorBank::DetectorBank(
  const std::vector<StreamRecording> & fit, const std::vector<StreamRecording> & threshold,
  const EvalConfig & cfg)
: warmup_(cfg.warmup), ood_threshold_(cfg.ood_threshold)
{
  if (fit.empty() || threshold.empty()) {
    throw std::invalid_argument("evaluation needs both fit and threshold recordings");
  }
  if (!(ood_threshold_ > 0.0)) {
    std::vector<double> spreads;
    for (const auto & r : fit) {
      const auto s = phm_core::rolling_spread(r.z, kOodWindow);
      spreads.insert(spreads.end(), s.begin(), s.end());
    }
    ood_threshold_ = phm_core::calibrate_threshold(spreads, 1.0);
  }
  for (const auto & make : baseline_factories()) {
    stream_.push_back(make());
  }
  for (const auto & make : new_factories(true)) {
    stream_.push_back(make());
  }
  stream_.push_back(std::make_unique<MaxFusion>(baseline_factories()));
  // The latent Mahalanobis distance stays out of the fusions: on the
  // development recordings one healthy walk moved its scale, and with it the
  // fused threshold, by more than a factor of ten.
  stream_.push_back(std::make_unique<MaxFusion>(new_factories(false)));
  auto all = baseline_factories();
  const auto more = new_factories(false);
  all.insert(all.end(), more.begin(), more.end());
  stream_.push_back(std::make_unique<MaxFusion>(all));

  // The takeover transient is neither fitted nor judged: every stream detector
  // starts from reset at the end of the warm-up.
  std::vector<StreamRecording> judged;
  for (const auto & r : fit) {
    if (r.x.rows > warmup_) {
      judged.push_back(rows(r, warmup_, r.x.rows));
    }
  }
  phm_core::RecordingRefs refs;
  for (const auto & r : judged) {
    refs.push_back(&r);
  }
  const double nan = std::numeric_limits<double>::quiet_NaN();
  thresholds_ = {ood_threshold_, 1.0, nan};
  alphas_ = {nan, nan, nan};
  for (auto & d : stream_) {
    d->fit(refs);
    std::vector<double> maxima;
    for (const auto & r : threshold) {
      if (r.x.rows > warmup_) {
        const auto s = d->score(rows(r, warmup_, r.x.rows));
        maxima.push_back(*std::max_element(s.begin(), s.end()));
      }
    }
    const auto thr = phm_core::recording_threshold(maxima, cfg.alpha);
    thresholds_.push_back(thr.threshold);
    alphas_.push_back(thr.alpha);
  }
  if (thresholds_.size() != names().size()) {
    throw std::logic_error("detector bank: name list out of step");
  }
}

Trace DetectorBank::run_latent_spread(const StreamRecording & r) const
{
  // Alarm: the verdict as published, with its 3-tick hysteresis and the 0.25
  // severity floor inside OodCore. Score: 1 - spread / threshold.
  auto core = ood_core(ood_threshold_);
  Trace out;
  std::vector<float> z(r.z.cols);
  for (std::size_t t = 0; t < r.z.rows; ++t) {
    std::copy(r.z.row(t), r.z.row(t) + r.z.cols, z.begin());
    const bool alarm = core.update(z, "").violating;
    out.alarm.push_back(alarm ? 1 : 0);
    out.score.push_back(core.has_spread() ? 1.0 - core.last_spread() / ood_threshold_ : -1e9);
  }
  return out;
}

Trace DetectorBank::run_stale(const StreamRecording & r) const
{
  auto det = stale_adapter();
  Trace out;
  phm_core::StaleSignalSample s{"sensors", std::vector<double>(kSensors)};
  for (std::size_t t = 0; t < r.x.rows; ++t) {
    std::copy(r.x.row(t), r.x.row(t) + kSensors, s.values.begin());
    const auto v = det.update(s);
    double run = 0.0;
    for (std::size_t g = 0; g < det.groups().size(); ++g) {
      run = std::max(run, static_cast<double>(det.run(g)) / det.groups()[g].max_repeats);
    }
    out.alarm.push_back(v && v->violating ? 1 : 0);
    out.score.push_back(run);
  }
  return out;
}

std::vector<Trace> DetectorBank::run(const StreamRecording & r)
{
  std::vector<Trace> out;
  out.push_back(run_latent_spread(r));
  out.push_back(run_stale(r));
  Trace both = out[1];
  for (std::size_t t = 0; t < both.score.size(); ++t) {
    // Each part is 1 at its own alarm boundary: spread 0.75 x threshold is
    // where the severity floor lets a verdict through.
    both.score[t] = std::max(both.score[t], out[0].score[t] / phm_core::DEGRADED_THRESHOLD);
    both.alarm[t] = both.alarm[t] || out[0].alarm[t] ? 1 : 0;
  }
  out.push_back(std::move(both));
  const StreamRecording judged = rows(r, warmup_, r.x.rows);
  for (std::size_t i = 0; i < stream_.size(); ++i) {
    Trace tr;
    tr.score = stream_[i]->score(judged);
    tr.score.insert(tr.score.begin(), r.x.rows - judged.x.rows, 0.0);
    for (double s : tr.score) {
      tr.alarm.push_back(s > thresholds_[kExisting + i] ? 1 : 0);
    }
    out.push_back(std::move(tr));
  }
  return out;
}

std::vector<std::vector<double>> DetectorBank::time_ticks(const StreamRecording & r)
{
  std::vector<std::vector<double>> out(names().size());
  const auto time = [&](std::size_t d, const std::function<double(std::size_t)> & fn) {
      volatile double sink = 0.0;
      for (std::size_t t = 0; t < r.x.rows; ++t) {
        const auto t0 = std::chrono::steady_clock::now();
        sink = sink + fn(t);
        const std::chrono::duration<double, std::micro> us = std::chrono::steady_clock::now() - t0;
        if (t >= 100) {
          out[d].push_back(us.count());
        }
      }
    };
  auto core = ood_core(ood_threshold_);
  std::vector<float> z(r.z.data.begin(), r.z.data.end());
  const auto latent = [&](std::size_t t) {
      return core.update(z.data() + t * r.z.cols, r.z.cols, "").score;
    };
  auto det = stale_adapter();
  std::vector<phm_core::StaleSignalSample> samples(r.x.rows, {"sensors", {}});
  for (std::size_t t = 0; t < r.x.rows; ++t) {
    samples[t].values.assign(r.x.row(t), r.x.row(t) + kSensors);
  }
  const auto stale = [&](std::size_t t) {return det.update(samples[t])->score;};
  time(0, latent);
  time(1, stale);
  core.reset();
  time(2, [&](std::size_t t) {return latent(t) + stale(t);});
  for (std::size_t i = 0; i < stream_.size(); ++i) {
    stream_[i]->reset();
    time(
      kExisting + i, [&](std::size_t t) {
        return stream_[i]->update(r.x.row(t), r.a.row(t), r.z.row(t), r.mode[t]);
      });
  }
  return out;
}

// ---------------------------------------------------------------------------
// Statistics
// ---------------------------------------------------------------------------
EpisodeScore score_window(
  const Trace & faulted, const Trace & clean, std::size_t onset, std::size_t horizon)
{
  EpisodeScore e;
  const std::size_t end = std::min({faulted.score.size(), clean.score.size(), onset + horizon});
  if (onset >= end) {
    throw std::invalid_argument("score_window: onset past the end of the trace");
  }
  e.peak = e.clean_peak = -std::numeric_limits<double>::infinity();
  // An alarm already standing when the fault starts is not a detection.
  e.clean_alarm = onset > 0 && clean.alarm[onset - 1] != 0;
  bool alarmed = false;
  for (std::size_t t = onset; t < end; ++t) {
    e.peak = std::max(e.peak, faulted.score[t]);
    e.clean_peak = std::max(e.clean_peak, clean.score[t]);
    e.clean_alarm = e.clean_alarm || clean.alarm[t] != 0;
    if (!alarmed && faulted.alarm[t] != 0) {
      alarmed = true;
      e.latency_s = static_cast<double>(t - onset) * kTick;
    }
  }
  e.detected = alarmed && !e.clean_alarm;
  return e;
}

namespace
{

// Smallest x in [0, hi] with f(x) >= target for increasing f.
double bisect(const std::function<double(double)> & f, double target, double hi)
{
  double lo = 0.0;
  for (int i = 0; i < 200; ++i) {
    const double mid = 0.5 * (lo + hi);
    (f(mid) < target ? lo : hi) = mid;
  }
  return 0.5 * (lo + hi);
}

double poisson_cdf(int k, double mean)
{
  double s = 0.0;
  for (int i = 0; i <= k; ++i) {
    s += std::exp(i * std::log(std::max(mean, 1e-300)) - mean - std::lgamma(i + 1.0));
  }
  return s;
}

double binomial_cdf(int k, int n, double p)
{
  double s = 0.0;
  for (int i = 0; i <= k; ++i) {
    s += std::exp(
      std::lgamma(n + 1.0) - std::lgamma(i + 1.0) - std::lgamma(n - i + 1.0) +
      i * std::log(std::max(p, 1e-300)) + (n - i) * std::log(std::max(1.0 - p, 1e-300)));
  }
  return s;
}

}  // namespace

Interval poisson_rate(int events, double hours, double confidence)
{
  const double a = 0.5 * (1.0 - confidence);
  const double top = 10.0 * (events + 10.0);
  Interval r;
  r.value = events / hours;
  r.lo = events == 0 ? 0.0 :
    bisect([&](double m) {return 1.0 - poisson_cdf(events - 1, m);}, a, top) / hours;
  r.hi = bisect([&](double m) {return 1.0 - poisson_cdf(events, m);}, 1.0 - a, top) / hours;
  return r;
}

Interval clopper_pearson(int k, int n, double confidence)
{
  const double a = 0.5 * (1.0 - confidence);
  Interval r;
  r.value = static_cast<double>(k) / n;
  r.lo = k == 0 ? 0.0 :
    bisect([&](double p) {return 1.0 - binomial_cdf(k - 1, n, p);}, a, 1.0);
  r.hi = k == n ? 1.0 :
    bisect([&](double p) {return 1.0 - binomial_cdf(k, n, p);}, 1.0 - a, 1.0);
  return r;
}

std::vector<std::size_t> alarm_events(const std::vector<uint8_t> & alarm, std::size_t warmup)
{
  const std::size_t merge = static_cast<std::size_t>(1.0 / kTick);
  std::vector<std::size_t> out;
  std::size_t last = 0;
  bool seen = false;
  for (std::size_t t = warmup; t < alarm.size(); ++t) {
    if (alarm[t] != 0) {
      if (!seen || t - last > merge) {
        out.push_back(t);
      }
      last = t;
      seen = true;
    }
  }
  return out;
}

// ---------------------------------------------------------------------------
// Evaluation
// ---------------------------------------------------------------------------
namespace
{

struct HealthyRun
{
  double hours = 0.0;
  std::vector<int> transition;  // events per detector within 1 s of a command change
  std::vector<int> steady;
};

HealthyRun healthy_run(
  const std::vector<Trace> & traces, const Matrix & cmd, std::size_t warmup)
{
  HealthyRun h;
  h.hours = static_cast<double>(cmd.rows - std::min(cmd.rows, warmup)) * kTick / 3600.0;
  for (const auto & tr : traces) {
    int near = 0;
    int far = 0;
    for (std::size_t t : alarm_events(tr.alarm, warmup)) {
      bool changed = false;
      for (std::size_t k = t > 50 ? t - 50 : 1; k <= t; ++k) {
        for (std::size_t j = 0; j < cmd.cols; ++j) {
          changed = changed || cmd(k, j) != cmd(k - 1, j);
        }
      }
      ++(changed ? near : far);
    }
    h.transition.push_back(near);
    h.steady.push_back(far);
  }
  return h;
}

Episode make_episode(
  const std::vector<Trace> & faulted, const std::vector<Trace> & clean, std::size_t onset,
  std::size_t horizon)
{
  Episode e;
  for (std::size_t d = 0; d < faulted.size(); ++d) {
    e.score.push_back(score_window(faulted[d], clean[d], onset, horizon));
  }
  e.min_spread_ratio = 1.0 - e.score[0].peak;
  e.max_run_ratio = e.score[1].peak;
  return e;
}

double median(std::vector<double> v) {return phm_core::quantile(std::move(v), 0.5);}

std::string num(double v, int digits)
{
  return std::isfinite(v) ? fixed(v, digits) : "";
}

// Resamples recordings with replacement; fn sees one multiplicity per
// recording. Returns the percentile interval of the finite results.
Interval bootstrap(
  std::size_t recordings, int rounds, const std::function<double(const std::vector<int> &)> & fn)
{
  Interval r;
  std::vector<int> count(recordings, 1);
  r.value = fn(count);
  r.lo = r.hi = std::numeric_limits<double>::quiet_NaN();
  Generator g(7);
  std::vector<double> draws;
  for (int b = 0; b < rounds; ++b) {
    std::fill(count.begin(), count.end(), 0);
    for (std::size_t i = 0; i < recordings; ++i) {
      ++count[std::min(recordings - 1,
        static_cast<std::size_t>(g.random() * static_cast<double>(recordings)))];
    }
    const double v = fn(count);
    if (std::isfinite(v)) {
      draws.push_back(v);
    }
  }
  if (!draws.empty()) {
    r.lo = phm_core::quantile(draws, 0.025);
    r.hi = phm_core::quantile(draws, 0.975);
  }
  return r;
}

using EpisodeRefs = std::vector<const Episode *>;

double detection_rate(const EpisodeRefs & eps, std::size_t d, const std::vector<int> & count)
{
  double hit = 0.0;
  double n = 0.0;
  for (const auto * e : eps) {
    const double w = count[e->recording];
    n += w;
    hit += e->score[d].detected ? w : 0.0;
  }
  return n > 0.0 ? hit / n : std::numeric_limits<double>::quiet_NaN();
}

// Episode-level AUROC: window peaks of the faulted copies against the peaks of
// their fault-free twins over the same window.
double episode_auroc(const EpisodeRefs & eps, std::size_t d, const std::vector<int> & count)
{
  double wins = 0.0;
  double pairs = 0.0;
  for (const auto * p : eps) {
    for (const auto * n : eps) {
      const double w = static_cast<double>(count[p->recording]) * count[n->recording];
      const double a = p->score[d].peak;
      const double b = n->score[d].clean_peak;
      pairs += w;
      wins += w * (a > b ? 1.0 : a == b ? 0.5 : 0.0);
    }
  }
  return pairs > 0.0 ? wins / pairs : std::numeric_limits<double>::quiet_NaN();
}

EvalOutput report(
  const DetectorBank & bank, const EvalConfig & cfg, const std::vector<HealthyRun> & healthy,
  const std::vector<Episode> & episodes, std::size_t fault_recordings,
  const std::vector<std::vector<double>> & timing)
{
  const auto & names = DetectorBank::names();
  const auto & specs = fault_specs();
  EvalOutput out;

  // --- Healthy recordings ---
  std::ostringstream h;
  h << "detector,threshold,recording_alpha,recordings,healthy_hours,recordings_alarmed,events,"
    "fa_per_hour,poisson_lo,poisson_hi,bootstrap_lo,bootstrap_hi,events_after_command_change,"
    "events_steady\n";
  double hours = 0.0;
  for (const auto & r : healthy) {
    hours += r.hours;
  }
  for (std::size_t d = 0; d < names.size(); ++d) {
    int near = 0;
    int far = 0;
    int recs = 0;
    for (const auto & r : healthy) {
      near += r.transition[d];
      far += r.steady[d];
      recs += r.transition[d] + r.steady[d] > 0 ? 1 : 0;
    }
    const Interval p = poisson_rate(near + far, hours);
    const Interval b = bootstrap(
      healthy.size(), cfg.bootstrap, [&](const std::vector<int> & c) {
        double ev = 0.0;
        double hr = 0.0;
        for (std::size_t i = 0; i < healthy.size(); ++i) {
          ev += c[i] * (healthy[i].transition[d] + healthy[i].steady[d]);
          hr += c[i] * healthy[i].hours;
        }
        return ev / hr;
      });
    h << names[d] << ',' << num(bank.threshold(d), 6) << ',' << num(bank.alpha(d), 4) << ',' <<
      healthy.size() << ',' << fixed(hours, 4) << ',' << recs << ',' << near + far << ',' <<
      fixed(p.value, 2) << ',' << fixed(p.lo, 2) << ',' << fixed(p.hi, 2) << ',' <<
      fixed(b.lo, 2) << ',' << fixed(b.hi, 2) << ',' << near << ',' << far << '\n';
  }
  out.healthy_csv = h.str();

  // --- Per fault and severity ---
  std::ostringstream f;
  f << "fault,severity,unit,detector,episodes,active,detected,detection_rate,rate_lo,rate_hi,"
    "clean_alarms,latency_median_s,latency_p90_s,auroc,auroc_lo,auroc_hi\n";
  std::ostringstream g;
  g << "fault,severity,active,median_min_latent_spread_over_threshold,"
    "episodes_spread_below_threshold,median_longest_repeat_over_limit\n";
  std::vector<EpisodeRefs> cells;  // non-exact cells, for the summary
  for (std::size_t i = 0; i < specs.size(); ++i) {
    for (std::size_t s = 0; s < specs[i].severities.size(); ++s) {
      int total = 0;
      EpisodeRefs eps;
      for (const auto & e : episodes) {
        if (e.fault == i && e.severity == s) {
          ++total;
          if (e.active) {
            eps.push_back(&e);
          }
        }
      }
      if (total == 0) {
        continue;
      }
      const std::string cell = specs[i].name + "," + phm_core::fmt::repr(specs[i].severities[s]);
      std::vector<double> spread;
      std::vector<double> run;
      int below = 0;
      for (const auto * e : eps) {
        spread.push_back(e->min_spread_ratio);
        run.push_back(e->max_run_ratio);
        below += e->min_spread_ratio < 1.0 ? 1 : 0;
      }
      g << cell << ',' << eps.size() << ',' << (eps.empty() ? "" : fixed(median(spread), 3)) <<
        ',' << below << ',' << (eps.empty() ? "" : fixed(median(run), 3)) << '\n';
      if (!eps.empty() && !specs[i].exact_hold) {
        cells.push_back(eps);
      }
      std::vector<uint8_t> used(fault_recordings, 0);
      for (const auto * e : eps) {
        used[e->recording] = 1;
      }
      const int clusters = static_cast<int>(std::count(used.begin(), used.end(), 1));
      for (std::size_t d = 0; d < names.size(); ++d) {
        int hit = 0;
        int clean = 0;
        std::vector<double> latency;
        for (const auto * e : eps) {
          hit += e->score[d].detected ? 1 : 0;
          clean += e->score[d].clean_alarm ? 1 : 0;
          if (e->score[d].detected) {
            latency.push_back(e->score[d].latency_s);
          }
        }
        f << cell << ",\"" << specs[i].unit << "\"," << names[d] << ',' << total << ',' <<
          eps.size() << ',' << hit << ',';
        if (eps.empty()) {
          f << ",,,,,,,,\n";
          continue;
        }
        Interval rate = bootstrap(
          fault_recordings, cfg.bootstrap,
          [&](const std::vector<int> & c) {return detection_rate(eps, d, c);});
        if (hit == 0 || hit == static_cast<int>(eps.size())) {
          // Resampling cannot show uncertainty when every episode agrees; use
          // the exact binomial interval with one trial per recording.
          const Interval cp = clopper_pearson(hit == 0 ? 0 : clusters, clusters);
          rate.lo = cp.lo;
          rate.hi = cp.hi;
        }
        const Interval au = bootstrap(
          fault_recordings, cfg.bootstrap / 10,
          [&](const std::vector<int> & c) {return episode_auroc(eps, d, c);});
        f << fixed(rate.value, 3) << ',' << fixed(rate.lo, 3) << ',' << fixed(rate.hi, 3) << ',' <<
          clean << ',' << (latency.empty() ? "" : fixed(median(latency), 2)) << ',' <<
          (latency.empty() ? "" : fixed(phm_core::quantile(latency, 0.9), 2)) << ',' <<
          fixed(au.value, 3) << ',' << fixed(au.lo, 3) << ',' << fixed(au.hi, 3) << '\n';
      }
    }
  }
  out.faults_csv = f.str();
  out.diagnosis_csv = g.str();

  // --- Means over all non-exact fault cells ---
  using CellStat = double (*)(const EpisodeRefs &, std::size_t, const std::vector<int> &);
  const auto mean = [&](CellStat stat, std::size_t d, const std::vector<int> & c) {
      double s = 0.0;
      double n = 0.0;
      for (const auto & cell : cells) {
        const double v = stat(cell, d, c);
        if (std::isfinite(v)) {
          s += v;
          n += 1.0;
        }
      }
      return n > 0.0 ? s / n : std::numeric_limits<double>::quiet_NaN();
    };
  const auto index = [&](const std::string & n) {
      return static_cast<std::size_t>(std::find(names.begin(), names.end(), n) - names.begin());
    };
  std::ostringstream m;
  m << "detector,cells,mean_detection,lo,hi,minus_existing,minus_existing_lo,minus_existing_hi,"
    "minus_fusion_baselines,minus_fusion_baselines_lo,minus_fusion_baselines_hi,"
    "mean_auroc,auroc_lo,auroc_hi\n";
  for (std::size_t d = 0; d < names.size(); ++d) {
    m << names[d] << ',' << cells.size();
    const auto add = [&](int rounds, const std::function<double(const std::vector<int> &)> & fn) {
        const Interval r = bootstrap(fault_recordings, rounds, fn);
        m << ',' << fixed(r.value, 3) << ',' << fixed(r.lo, 3) << ',' << fixed(r.hi, 3);
      };
    const auto rate = [&](const std::string & other) {
        const std::size_t o = index(other);
        return [&, o](const std::vector<int> & c) {
                 return mean(detection_rate, d, c) - mean(detection_rate, o, c);
               };
      };
    add(cfg.bootstrap, [&](const std::vector<int> & c) {return mean(detection_rate, d, c);});
    add(cfg.bootstrap, rate("existing_combined"));
    add(cfg.bootstrap, rate("fusion_baselines"));
    add(cfg.bootstrap / 10, [&](const std::vector<int> & c) {return mean(episode_auroc, d, c);});
    m << '\n';
  }
  out.summary_csv = m.str();

  std::ostringstream c;
  c << "detector,ticks,p50_us,p99_us\n";
  for (std::size_t d = 0; d < names.size(); ++d) {
    c << names[d] << ',' << timing[d].size() << ',' << fixed(phm_core::quantile(timing[d], 0.5), 2)
      << ',' << fixed(phm_core::quantile(timing[d], 0.99), 2) << '\n';
  }
  out.timing_csv = c.str();
  return out;
}

std::vector<std::unique_ptr<DetectorBank>> make_banks(
  const std::vector<StreamRecording> & fit, const std::vector<StreamRecording> & threshold,
  const EvalConfig & cfg)
{
  // One bank per worker: detectors carry per-stream state. Fits are identical.
  std::vector<std::unique_ptr<DetectorBank>> banks(static_cast<std::size_t>(
      std::max(1, cfg.threads)));
  parallel_for(
    banks.size(), cfg.threads, [&](std::size_t i, int) {
      banks[i] = std::make_unique<DetectorBank>(fit, threshold, cfg);
    });
  return banks;
}

uint64_t fault_seed(std::size_t recording, std::size_t fault)
{
  return 1000003ull * (recording + 1) + 7919ull * (fault + 1);
}

}  // namespace

EvalOutput evaluate_recordings(const Dataset & data, const EvalConfig & cfg)
{
  check_no_leakage(data.recordings);
  std::vector<StreamRecording> fit;
  std::vector<StreamRecording> threshold;
  std::vector<const RobotRecording *> eval;
  for (const auto & r : data.recordings) {
    if (r.split == Split::kEval) {
      eval.push_back(&r);
    } else {
      (r.split == Split::kFit ? fit : threshold).push_back(to_stream(r, data.policy));
    }
  }
  if (eval.empty()) {
    throw std::runtime_error("no eval recordings");
  }
  const auto banks = make_banks(fit, threshold, cfg);

  struct Job
  {
    std::size_t recording;
    std::size_t fault;
    std::size_t severity;
    std::size_t onset;
  };
  std::vector<Job> jobs;
  const std::size_t shortest = 40;  // ticks a fault must have to act in
  for (std::size_t i = 0; i < eval.size(); ++i) {
    const Matrix & cmd = eval[i]->cmd;
    // Phases of constant command; a fault starts in the middle of each.
    std::size_t begin = cfg.warmup;
    for (std::size_t t = begin + 1; t <= cmd.rows; ++t) {
      const bool ends = t == cmd.rows ||
        !std::equal(cmd.row(t), cmd.row(t) + cmd.cols, cmd.row(t - 1));
      if (!ends) {
        continue;
      }
      const std::size_t onset = (begin + t) / 2;
      if (t - begin >= 60 && cmd.rows - onset >= shortest) {
        for (std::size_t f = 0; f < fault_specs().size(); ++f) {
          for (std::size_t s = 0; !fault_specs()[f].synthetic_only &&
            s < fault_specs()[f].severities.size(); ++s)
          {
            jobs.push_back({i, f, s, onset});
          }
        }
      }
      begin = t;
    }
  }

  std::vector<StreamRecording> streams(eval.size());
  std::vector<std::vector<Trace>> clean(eval.size());
  std::vector<HealthyRun> healthy(eval.size());
  parallel_for(
    eval.size(), cfg.threads, [&](std::size_t i, int w) {
      streams[i] = to_stream(*eval[i], data.policy);
      clean[i] = banks[static_cast<std::size_t>(w)]->run(streams[i]);
      healthy[i] = healthy_run(clean[i], eval[i]->cmd, cfg.warmup);
    });
  std::vector<Episode> episodes(jobs.size());
  parallel_for(
    jobs.size(), cfg.threads, [&](std::size_t k, int w) {
      const Job & j = jobs[k];
      const auto & spec = fault_specs()[j.fault];
      RobotRecording bad = *eval[j.recording];
      FaultInjector fault(
        spec.name, spec.severities[j.severity], j.onset, fault_seed(j.recording, j.fault));
      const std::size_t end = std::min(bad.x.rows, j.onset + cfg.horizon);
      for (std::size_t t = 0; t < end; ++t) {
        fault.apply(t, bad.x.row(t));
      }
      const StreamRecording s = rows(to_stream(bad, data.policy), 0, end);
      Episode e = make_episode(
        banks[static_cast<std::size_t>(w)]->run(s), clean[j.recording], j.onset, cfg.horizon);
      e.fault = j.fault;
      e.severity = j.severity;
      e.recording = j.recording;
      e.active = fault.active();
      episodes[k] = std::move(e);
    });
  const auto longest = std::max_element(
    streams.begin(), streams.end(), [](const StreamRecording & a, const StreamRecording & b) {
      return a.x.rows < b.x.rows;
    });
  return report(*banks[0], cfg, healthy, episodes, eval.size(), banks[0]->time_ticks(*longest));
}

EvalOutput evaluate_synthetic(const SyntheticConfig & sc, const EvalConfig & cfg)
{
  const PolicyMlp policy = synthetic_policy();
  // Disjoint seed ranges per role; every session is an independent draw.
  const uint64_t base = 1000000ull * (sc.seed + 1);
  const auto batch = [&](uint64_t offset, int n) {
      std::vector<StreamRecording> out(static_cast<std::size_t>(n));
      parallel_for(
        out.size(), cfg.threads, [&](std::size_t i, int) {
          out[i] = to_stream(
            simulate_session(base + offset + i, sc.ticks).recording, policy);
        });
      return out;
    };
  const auto banks = make_banks(batch(0, sc.fit), batch(100000, sc.threshold), cfg);

  std::vector<HealthyRun> healthy(static_cast<std::size_t>(sc.healthy));
  parallel_for(
    healthy.size(), cfg.threads, [&](std::size_t i, int w) {
      const RobotRecording r = simulate_session(base + 200000 + i, sc.ticks).recording;
      healthy[i] = healthy_run(
        banks[static_cast<std::size_t>(w)]->run(to_stream(r, policy)), r.cmd, cfg.warmup);
    });

  // Onset at a random time in the middle half of each fault session.
  const std::size_t sessions = static_cast<std::size_t>(sc.fault);
  std::vector<std::size_t> onset(sessions);
  std::vector<std::vector<Trace>> clean(sessions);
  std::vector<StreamRecording> twin(sessions);
  parallel_for(
    sessions, cfg.threads, [&](std::size_t i, int w) {
      Generator g(base + 400000 + i);
      onset[i] = sc.ticks / 4 +
      static_cast<std::size_t>(g.random() * static_cast<double>(sc.ticks / 2));
      twin[i] = to_stream(
        simulate_session(base + 300000 + i, onset[i] + cfg.horizon).recording, policy);
      clean[i] = banks[static_cast<std::size_t>(w)]->run(twin[i]);
    });
  struct Job
  {
    std::size_t recording;
    std::size_t fault;
    std::size_t severity;
  };
  std::vector<Job> jobs;
  for (std::size_t f = 0; f < fault_specs().size(); ++f) {
    for (std::size_t s = 0; s < fault_specs()[f].severities.size(); ++s) {
      for (std::size_t i = 0; i < sessions; ++i) {
        jobs.push_back({i, f, s});
      }
    }
  }
  std::vector<Episode> episodes(jobs.size());
  parallel_for(
    jobs.size(), cfg.threads, [&](std::size_t k, int w) {
      const Job & j = jobs[k];
      const auto & spec = fault_specs()[j.fault];
      FaultInjector fault(
        spec.name, spec.severities[j.severity], onset[j.recording],
        fault_seed(j.recording, j.fault));
      const auto bad = simulate_session(
        base + 300000 + j.recording, onset[j.recording] + cfg.horizon, &fault);
      Episode e = make_episode(
        banks[static_cast<std::size_t>(w)]->run(to_stream(bad.recording, policy)),
        clean[j.recording], onset[j.recording], cfg.horizon);
      e.fault = j.fault;
      e.severity = j.severity;
      e.recording = j.recording;
      e.active = bad.fault_active;
      episodes[k] = std::move(e);
    });
  return report(*banks[0], cfg, healthy, episodes, sessions, banks[0]->time_ticks(twin[0]));
}

}  // namespace phm_bench
