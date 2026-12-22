// Copyright 2026 Yusuf Guenena. MIT License.
// Detector bank, recording-level scoring and the two evaluation modes.
#include "phm_bench/fault_eval.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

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
constexpr std::size_t kSingles = 11;  // stream detectors before the fusions
// Members of the three fusions, as indices of the single detectors. The latent
// distance (7) is in none.
const std::vector<std::vector<std::size_t>> kFusionMembers = {
  {0, 1, 2}, {3, 4, 5, 6, 8, 9, 10}, {0, 1, 2, 3, 4, 5, 6, 8, 9, 10}};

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
    "fusion_baselines", "fusion_new", "fusion_all",
    "fusion_baselines_or_existing", "fusion_all_or_existing"};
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
  for (std::size_t i = 0; i < stream_.size(); ++i) {
    auto & d = stream_[i];
    d->fit(refs);
    if (i >= kSingles) {
      fusion_scales_.push_back(static_cast<const MaxFusion &>(*d).scales());
    }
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
  for (int i = 0; i < 2; ++i) {  // the two combinations use their parts' limits
    thresholds_.push_back(nan);
    alphas_.push_back(nan);
  }
  for (const auto * set : {&fit, &threshold}) {
    for (const auto & r : *set) {
      calibration_.insert(r.group);
    }
  }
  if (thresholds_.size() != names().size()) {
    throw std::logic_error("detector bank: name list out of step");
  }
}

namespace
{

Trace run_latent_spread(const StreamRecording & r, double ood_threshold)
{
  // Alarm: the verdict as published, with its 3-tick hysteresis and the 0.25
  // severity floor inside OodCore. Score: 1 - spread / threshold.
  auto core = ood_core(ood_threshold);
  Trace out;
  std::vector<float> z(r.z.cols);
  for (std::size_t t = 0; t < r.z.rows; ++t) {
    std::copy(r.z.row(t), r.z.row(t) + r.z.cols, z.begin());
    const bool alarm = core.update(z, "").violating;
    out.alarm.push_back(alarm ? 1 : 0);
    out.score.push_back(core.has_spread() ? 1.0 - core.last_spread() / ood_threshold : -1e9);
  }
  return out;
}

Trace run_stale(const StreamRecording & r)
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

// Alarm if either part alarms. Each part is 1 at its own alarm boundary;
// for the spread that is 0.75 x threshold, where the severity floor lets a
// verdict through.
Trace combine_existing(const Trace & spread, const Trace & stale)
{
  Trace both = stale;
  for (std::size_t t = 0; t < both.score.size(); ++t) {
    both.score[t] = std::max(both.score[t], spread.score[t] / phm_core::DEGRADED_THRESHOLD);
    both.alarm[t] = both.alarm[t] || spread.alarm[t] ? 1 : 0;
  }
  return both;
}

// A stream detector next to the existing ones, each with its own limit.
Trace add_existing(const Trace & stream, double threshold, const Trace & existing)
{
  Trace both = existing;
  for (std::size_t t = 0; t < both.score.size(); ++t) {
    both.score[t] = std::max(both.score[t], stream.score[t] / threshold);
    both.alarm[t] = both.alarm[t] || stream.alarm[t] ? 1 : 0;
  }
  return both;
}

// Scores `r` from the end of the warm-up on; earlier ticks score 0.
Trace run_stream(
  phm_core::StreamDetector & d, double threshold, const StreamRecording & judged,
  std::size_t skipped)
{
  Trace tr;
  tr.score = d.score(judged);
  tr.score.insert(tr.score.begin(), skipped, 0.0);
  for (double v : tr.score) {
    tr.alarm.push_back(v > threshold ? 1 : 0);
  }
  return tr;
}

}  // namespace

void DetectorBank::check_unseen(const StreamRecording & r) const
{
  if (calibration_.count(r.group) > 0) {
    throw std::logic_error("leakage: session " + r.group + " was used for calibration");
  }
}

DetectorBank::State::State(const State & o)
: tick(o.tick), latent(std::make_unique<phm_core::OodCore>(ood_core(o.latent->threshold()))),
  stale(std::make_unique<phm_core::StaleSignalAdapter>(*o.stale))
{
  latent->copy_state_from(*o.latent);
  for (const auto & d : o.stream) {
    stream.push_back(d->clone());
  }
}

DetectorBank::State DetectorBank::start() const
{
  State s;
  s.latent = std::make_unique<phm_core::OodCore>(ood_core(ood_threshold_));
  s.stale = std::make_unique<phm_core::StaleSignalAdapter>(stale_adapter());
  for (std::size_t i = 0; i < kSingles; ++i) {
    s.stream.push_back(stream_[i]->clone());
    s.stream.back()->reset();
  }
  return s;
}

void DetectorBank::score_singles(
  const StreamRecording & r, State * state, std::size_t end, std::vector<Trace> * traces) const
{
  end = std::min(end, r.x.rows);
  std::vector<float> z(r.z.cols);
  phm_core::StaleSignalSample sample{"sensors", std::vector<double>(kSensors)};
  for (std::size_t t = state->tick; t < end; ++t) {
    std::copy(r.z.row(t), r.z.row(t) + r.z.cols, z.begin());
    auto & core = *state->latent;
    const bool collapsed = core.update(z, "").violating;
    std::copy(r.x.row(t), r.x.row(t) + kSensors, sample.values.begin());
    auto & stale = *state->stale;
    const auto verdict = stale.update(sample);
    if (traces != nullptr) {
      double run = 0.0;
      for (std::size_t g = 0; g < stale.groups().size(); ++g) {
        run = std::max(run, static_cast<double>(stale.run(g)) / stale.groups()[g].max_repeats);
      }
      (*traces)[0].alarm[t] = collapsed ? 1 : 0;
      (*traces)[0].score[t] = core.has_spread() ? 1.0 - core.last_spread() / ood_threshold_ : -1e9;
      (*traces)[1].alarm[t] = verdict && verdict->violating ? 1 : 0;
      (*traces)[1].score[t] = run;
    }
    for (std::size_t i = 0; t >= warmup_ && i < kSingles; ++i) {
      const double s = state->stream[i]->update(
        r.x.row(t), r.a.row(t), r.z.cols > 0 ? r.z.row(t) : nullptr,
        r.mode.empty() ? 0 : r.mode[t]);
      if (traces != nullptr) {
        (*traces)[kExisting + i].score[t] = s;
      }
    }
  }
  state->tick = std::max(state->tick, end);
}

void DetectorBank::combine(std::size_t begin, std::vector<Trace> * traces) const
{
  auto & out = *traces;
  const std::size_t rows = out[0].score.size();
  const std::size_t n = kExisting + stream_.size();
  for (std::size_t t = begin; t < rows; ++t) {
    out[2].score[t] = std::max(out[1].score[t], out[0].score[t] / phm_core::DEGRADED_THRESHOLD);
    out[2].alarm[t] = out[1].alarm[t] || out[0].alarm[t] ? 1 : 0;
    for (std::size_t f = 0; f < kFusionMembers.size(); ++f) {
      double worst = 0.0;
      for (std::size_t m = 0; t >= warmup_ && m < kFusionMembers[f].size(); ++m) {
        const double s =
          out[kExisting + kFusionMembers[f][m]].score[t] / fusion_scales_[f][m];
        if (s > worst) {
          worst = s;
        }
      }
      out[kExisting + kSingles + f].score[t] = worst;
    }
    for (std::size_t d = kExisting; d < n; ++d) {
      out[d].alarm[t] = out[d].score[t] > thresholds_[d] ? 1 : 0;
    }
    for (const auto & [stream, both] : {std::make_pair(n - 3, n), std::make_pair(n - 1, n + 1)}) {
      out[both].score[t] = std::max(out[2].score[t], out[stream].score[t] / thresholds_[stream]);
      out[both].alarm[t] = out[2].alarm[t] || out[stream].alarm[t] ? 1 : 0;
    }
  }
}

namespace
{

// A fusion stops updating all its members when an action is not finite, a
// single detector only if it reads the action. Such input takes the long way.
bool actions_finite(const StreamRecording & r)
{
  return std::all_of(r.a.data.begin(), r.a.data.end(), [](double v) {return std::isfinite(v);});
}

}  // namespace

void DetectorBank::advance(const StreamRecording & r, State * state, std::size_t tick) const
{
  score_singles(r, state, tick, nullptr);
}

std::vector<Trace> DetectorBank::run(const StreamRecording & r)
{
  check_unseen(r);
  if (!actions_finite(r)) {
    const std::lock_guard<std::mutex> lock(*reference_mutex_);  // uses the shared detectors
    return run_reference(r);
  }
  std::vector<Trace> out(names().size());
  for (auto & t : out) {
    t.score.assign(r.x.rows, 0.0);
    t.alarm.assign(r.x.rows, 0);
  }
  State state = start();
  score_singles(r, &state, r.x.rows, &out);
  combine(0, &out);
  return out;
}

std::vector<Trace> DetectorBank::resume(
  const StreamRecording & r, const State & state, const std::vector<Trace> & earlier)
{
  check_unseen(r);
  if (!actions_finite(r)) {
    return run(r);
  }
  if (state.tick > r.x.rows || earlier.size() != names().size() ||
    earlier.front().score.size() < state.tick)
  {
    throw std::invalid_argument("resume: the state does not belong to this recording");
  }
  std::vector<Trace> out(earlier.size());
  const auto kept = static_cast<std::ptrdiff_t>(state.tick);
  for (std::size_t d = 0; d < out.size(); ++d) {
    out[d].score.assign(earlier[d].score.begin(), earlier[d].score.begin() + kept);
    out[d].alarm.assign(earlier[d].alarm.begin(), earlier[d].alarm.begin() + kept);
    out[d].score.resize(r.x.rows, 0.0);
    out[d].alarm.resize(r.x.rows, 0);
  }
  State own(state);
  const std::size_t begin = own.tick;
  score_singles(r, &own, r.x.rows, &out);
  combine(begin, &out);
  return out;
}

std::vector<Trace> DetectorBank::run_reference(const StreamRecording & r)
{
  check_unseen(r);
  std::vector<Trace> out;
  out.push_back(run_latent_spread(r, ood_threshold_));
  out.push_back(run_stale(r));
  out.push_back(combine_existing(out[0], out[1]));
  const StreamRecording judged = rows(r, warmup_, r.x.rows);
  for (std::size_t i = 0; i < stream_.size(); ++i) {
    out.push_back(
      run_stream(
        *stream_[i], thresholds_[kExisting + i], judged, r.x.rows - judged.x.rows));
  }
  const std::size_t n = kExisting + stream_.size();
  out.push_back(add_existing(out[n - 3], thresholds_[n - 3], out[2]));  // fusion_baselines
  out.push_back(add_existing(out[n - 1], thresholds_[n - 1], out[2]));  // fusion_all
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
  for (std::size_t i : {stream_.size() - 3, stream_.size() - 1}) {
    core.reset();
    stream_[i]->reset();
    time(
      kExisting + stream_.size() + (i + 1 == stream_.size() ? 1 : 0), [&](std::size_t t) {
        return latent(t) + stale(t) +
               stream_[i]->update(r.x.row(t), r.a.row(t), r.z.row(t), r.mode[t]);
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

// Episodes of one cell summed per recording. The bootstrap weighs whole
// recordings, and every sum below is over integers or halves, which a double
// holds exactly: the result does not depend on the order of the additions.
struct Cell
{
  Cell(const EpisodeRefs & eps, std::size_t recordings, std::size_t detectors)
  : first(eps.front()), recordings(recordings), n(recordings, 0.0),
    hit(detectors, std::vector<double>(recordings, 0.0)),
    wins(detectors, std::vector<double>(recordings * recordings, 0.0))
  {
    for (const auto * p : eps) {
      n[p->recording] += 1.0;
      for (std::size_t d = 0; d < detectors; ++d) {
        hit[d][p->recording] += p->score[d].detected ? 1.0 : 0.0;
        for (const auto * q : eps) {
          const double a = p->score[d].peak;
          const double b = q->score[d].clean_peak;
          wins[d][p->recording * recordings + q->recording] += a > b ? 1.0 : a == b ? 0.5 : 0.0;
        }
      }
    }
  }
  const Episode * first;
  std::size_t recordings;
  std::vector<double> n;                  // episodes per recording
  std::vector<std::vector<double>> hit;   // [detector][recording]
  std::vector<std::vector<double>> wins;  // [detector][faulted recording, clean recording]
};

double detection_rate(const Cell & c, std::size_t d, const std::vector<int> & count)
{
  double hit = 0.0;
  double n = 0.0;
  for (std::size_t i = 0; i < c.recordings; ++i) {
    n += count[i] * c.n[i];
    hit += count[i] * c.hit[d][i];
  }
  return n > 0.0 ? hit / n : std::numeric_limits<double>::quiet_NaN();
}

// Episode-level AUROC: window peaks of the faulted copies against the peaks of
// their fault-free twins over the same window.
double episode_auroc(const Cell & c, std::size_t d, const std::vector<int> & count)
{
  double wins = 0.0;
  double pairs = 0.0;
  for (std::size_t p = 0; p < c.recordings; ++p) {
    for (std::size_t q = 0; count[p] > 0 && q < c.recordings; ++q) {
      const double w = static_cast<double>(count[p]) * count[q];
      pairs += w * c.n[p] * c.n[q];
      wins += w * c.wins[d][p * c.recordings + q];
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
  std::vector<Cell> cells;  // non-exact cells, for the summary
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
      std::vector<Cell> table;  // empty without active episodes
      if (!eps.empty()) {
        table.emplace_back(eps, fault_recordings, names.size());
        if (!specs[i].exact_hold) {
          cells.push_back(table.front());
        }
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
          [&](const std::vector<int> & c) {return detection_rate(table.front(), d, c);});
        if (hit == 0 || hit == static_cast<int>(eps.size())) {
          // Resampling cannot show uncertainty when every episode agrees; use
          // the exact binomial interval with one trial per recording.
          const Interval cp = clopper_pearson(hit == 0 ? 0 : clusters, clusters);
          rate.lo = cp.lo;
          rate.hi = cp.hi;
        }
        const Interval au = bootstrap(
          fault_recordings, cfg.bootstrap / 10,
          [&](const std::vector<int> & c) {return episode_auroc(table.front(), d, c);});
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
  using CellStat = double (*)(const Cell &, std::size_t, const std::vector<int> &);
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
    "mean_auroc,auroc_lo,auroc_hi,minus_fusion_baselines_or_existing,"
    "minus_fusion_baselines_or_existing_lo,minus_fusion_baselines_or_existing_hi\n";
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
    add(cfg.bootstrap, rate("fusion_baselines_or_existing"));
    m << '\n';
  }
  out.summary_csv = m.str();

  // --- Where the difference between the two fusions comes from ---
  std::ostringstream k;
  k << "group,name,cells,fusion_baselines,fusion_all,difference\n";
  const std::vector<int> once(fault_recordings, 1);
  const auto row = [&](const std::string & group, const std::string & name,
      const std::function<bool(const Episode &)> & keep) {
      double sum[2] = {0.0, 0.0};
      int n = 0;
      for (const auto & cell : cells) {
        if (keep(*cell.first)) {
          sum[0] += detection_rate(cell, index("fusion_baselines"), once);
          sum[1] += detection_rate(cell, index("fusion_all"), once);
          ++n;
        }
      }
      if (n > 0) {
        k << group << ',' << name << ',' << n << ',' << fixed(sum[0] / n, 3) << ',' <<
          fixed(sum[1] / n, 3) << ',' << fixed((sum[1] - sum[0]) / n, 3) << '\n';
      }
    };
  row("all", "all", [](const Episode &) {return true;});
  for (std::size_t v = 0; v < 5; ++v) {
    row(
      "severity_level", std::to_string(v + 1), [v](const Episode & e) {return e.severity == v;});
  }
  for (std::size_t i = 0; i < specs.size(); ++i) {
    row("fault", specs[i].name, [i](const Episode & e) {return e.fault == i;});
  }
  for (std::size_t i = 0; i < specs.size(); ++i) {
    const bool scored = std::any_of(
      cells.begin(), cells.end(), [i](const Cell & c) {return c.first->fault == i;});
    if (scored) {
      row("without_fault", specs[i].name, [i](const Episode & e) {return e.fault != i;});
    }
  }
  out.breakdown_csv = k.str();

  std::ostringstream c;
  c << "detector,ticks,p50_us,p99_us\n";
  for (std::size_t d = 0; d < names.size(); ++d) {
    c << names[d] << ',' << timing[d].size() << ',' << fixed(phm_core::quantile(timing[d], 0.5), 2)
      << ',' << fixed(phm_core::quantile(timing[d], 0.99), 2) << '\n';
  }
  out.timing_csv = c.str();
  return out;
}

// The latent up to tick `from` is that of the clean recording: only later
// samples were changed.
StreamRecording to_stream_after(
  const RobotRecording & bad, const PolicyMlp & policy, const StreamRecording & clean,
  std::size_t from)
{
  RobotRecording tail;  // starts one tick early, for the last action
  const std::size_t begin = from > 0 ? from - 1 : 0;
  tail.session = bad.session;
  tail.x = bad.x.slice_rows(begin, bad.x.rows);
  tail.gravity = bad.gravity.slice_rows(begin, bad.x.rows);
  tail.cmd = bad.cmd.slice_rows(begin, bad.x.rows);
  tail.action = bad.action.slice_rows(begin, bad.x.rows);
  const StreamRecording late = to_stream(tail, policy);
  StreamRecording s;
  s.group = bad.session;
  s.x = bad.x;
  s.a = bad.action;
  s.z = Matrix(bad.x.rows, clean.z.cols);
  std::copy(clean.z.row(0), clean.z.row(0) + from * clean.z.cols, s.z.row(0));
  std::copy(
    late.z.row(from - begin), late.z.row(0) + late.z.data.size(), s.z.row(0) + from * s.z.cols);
  s.mode.assign(clean.mode.begin(), clean.mode.begin() + static_cast<std::ptrdiff_t>(bad.x.rows));
  return s;
}

uint64_t fault_seed(std::size_t recording, std::size_t fault)
{
  return 1000003ull * (recording + 1) + 7919ull * (fault + 1);
}

// One fault, severity and onset on one eval recording.
struct Job
{
  std::size_t recording;
  std::size_t fault;
  std::size_t severity;
  std::size_t onset;
};

std::vector<Job> plan_jobs(
  const std::vector<const RobotRecording *> & eval, const EvalConfig & cfg)
{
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
  return jobs;
}

// The recording up to the end of the scored window, with the fault added.
RobotRecording corrupted(
  const RobotRecording & r, const Job & j, const EvalConfig & cfg, bool * active)
{
  const auto & spec = fault_specs()[j.fault];
  const std::size_t end = std::min(r.x.rows, j.onset + cfg.horizon);
  RobotRecording bad = r;
  bad.x = r.x.slice_rows(0, end);
  bad.gravity = r.gravity.slice_rows(0, end);
  bad.cmd = r.cmd.slice_rows(0, end);
  bad.action = r.action.slice_rows(0, end);
  FaultInjector fault(
    spec.name, spec.severities[j.severity], j.onset, fault_seed(j.recording, j.fault));
  for (std::size_t t = 0; t < end; ++t) {
    fault.apply(t, bad.x.row(t));
  }
  *active = fault.active();
  return bad;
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
  DetectorBank bank(fit, threshold, cfg);

  const std::vector<Job> jobs = plan_jobs(eval, cfg);

  std::vector<StreamRecording> streams(eval.size());
  std::vector<std::vector<Trace>> clean(eval.size());
  std::vector<HealthyRun> healthy(eval.size());
  parallel_for(
    eval.size(), cfg.threads, [&](std::size_t i, int) {
      streams[i] = to_stream(*eval[i], data.policy);
      clean[i] = bank.run(streams[i]);
      healthy[i] = healthy_run(clean[i], eval[i]->cmd, cfg.warmup);
    });
  std::vector<Episode> episodes(jobs.size());
  // All faults of one onset continue from one saved detector state.
  std::vector<std::size_t> starts;
  for (std::size_t k = 0; k < jobs.size(); ++k) {
    if (k == 0 || jobs[k].recording != jobs[k - 1].recording || jobs[k].onset != jobs[k - 1].onset) {
      starts.push_back(k);
    }
  }
  starts.push_back(jobs.size());
  parallel_for(
    starts.size() - 1, cfg.threads, [&](std::size_t g, int) {
      const std::size_t i = jobs[starts[g]].recording;
      DetectorBank::State state = bank.start();
      bank.advance(streams[i], &state, jobs[starts[g]].onset);
      for (std::size_t k = starts[g]; k < starts[g + 1]; ++k) {
        const Job & j = jobs[k];
        bool active = false;
        const StreamRecording s = to_stream_after(
          corrupted(*eval[i], j, cfg, &active), data.policy, streams[i], j.onset);
        Episode e = make_episode(bank.resume(s, state, clean[i]), clean[i], j.onset, cfg.horizon);
        e.fault = j.fault;
        e.severity = j.severity;
        e.recording = j.recording;
        e.active = active;
        episodes[k] = std::move(e);
      }
    });
  const auto longest = std::max_element(
    streams.begin(), streams.end(), [](const StreamRecording & a, const StreamRecording & b) {
      return a.x.rows < b.x.rows;
    });
  return report(bank, cfg, healthy, episodes, eval.size(), bank.time_ticks(*longest));
}

std::string evaluate_calibration_splits(
  const Dataset & data, const EvalConfig & cfg, std::size_t max_splits, std::string * summary)
{
  check_no_leakage(data.recordings);
  // Calibration sessions in manifest order, without the latent: neither fusion
  // reads it, and the existing detectors do not depend on the calibration.
  struct Session
  {
    std::string name;
    std::vector<StreamRecording> recordings;
    bool moving = false;
  };
  std::vector<Session> sessions;
  std::vector<const RobotRecording *> eval;
  std::vector<StreamRecording> primary_fit;
  uint64_t primary = 0;
  const auto judged = [&](StreamRecording s) {
      s.z = Matrix(s.x.rows, 0);
      return rows(s, cfg.warmup, s.x.rows);
    };
  for (const auto & r : data.recordings) {
    if (r.split == Split::kEval) {
      eval.push_back(&r);
      continue;
    }
    StreamRecording s = to_stream(r, data.policy);
    auto it = std::find_if(
      sessions.begin(), sessions.end(), [&](const Session & x) {return x.name == r.session;});
    if (it == sessions.end()) {
      it = sessions.insert(it, Session{r.session, {}, false});
      if (r.split == Split::kFit) {
        primary |= uint64_t{1} << (sessions.size() - 1);
      }
    }
    it->moving = it->moving || std::count(s.mode.begin(), s.mode.end(), 1) > 0;
    if (r.split == Split::kFit) {
      primary_fit.push_back(s);
    }
    if (s.x.rows > cfg.warmup) {
      it->recordings.push_back(judged(std::move(s)));
    }
  }
  if (sessions.size() > 20 || eval.empty()) {
    throw std::runtime_error("split sensitivity: needs eval recordings and at most 20 sessions");
  }
  double ood_threshold = cfg.ood_threshold;
  if (!(ood_threshold > 0.0)) {
    std::vector<double> spreads;
    for (const auto & r : primary_fit) {
      const auto v = phm_core::rolling_spread(r.z, kOodWindow);
      spreads.insert(spreads.end(), v.begin(), v.end());
    }
    ood_threshold = phm_core::calibrate_threshold(spreads, 1.0);
  }

  // Valid: at least two moving sessions to fit on (one is held out in the
  // cross-fit), at least one moving session for the thresholds.
  std::vector<uint64_t> splits;
  for (uint64_t mask = 0; mask < uint64_t{1} << sessions.size(); ++mask) {
    int fit = 0;
    int threshold = 0;
    for (std::size_t i = 0; i < sessions.size(); ++i) {
      if (sessions[i].moving) {
        ++((mask >> i & 1) != 0 ? fit : threshold);
      }
    }
    if (fit >= 2 && threshold >= 1) {
      splits.push_back(mask);
    }
  }
  const std::size_t valid = splits.size();
  if (max_splits > 0 && valid > max_splits) {
    Generator g(11);  // partial Fisher-Yates with a fixed seed
    for (std::size_t i = 0; i < max_splits; ++i) {
      std::swap(
        splits[i], splits[i + std::min(
          valid - i - 1,
          static_cast<std::size_t>(g.random() * static_cast<double>(valid - i)))]);
    }
    splits.resize(max_splits);
  }
  if (splits.empty()) {
    throw std::runtime_error("split sensitivity: no valid split of the calibration sessions");
  }

  // Everything that does not depend on the split, once.
  struct Prepared
  {
    StreamRecording judged;
    std::size_t skipped = 0;
    Trace existing;
    bool active = true;
  };
  const auto prepare = [&](const RobotRecording & r) {
      Prepared p;
      const StreamRecording s = to_stream(r, data.policy);
      p.existing = combine_existing(run_latent_spread(s, ood_threshold), run_stale(s));
      p.judged = judged(s);
      p.skipped = s.x.rows - p.judged.x.rows;
      return p;
    };
  const std::vector<Job> jobs = plan_jobs(eval, cfg);
  std::vector<Prepared> clean(eval.size());
  std::vector<Prepared> faulted(jobs.size());
  parallel_for(
    eval.size(), cfg.threads, [&](std::size_t i, int) {clean[i] = prepare(*eval[i]);});
  parallel_for(
    jobs.size(), cfg.threads, [&](std::size_t k, int) {
      bool active = false;
      faulted[k] = prepare(corrupted(*eval[jobs[k].recording], jobs[k], cfg, &active));
      faulted[k].active = active;
    });

  // Columns: simple limits, all detectors, and both with the existing ones.
  constexpr std::size_t kColumns = 4;
  struct Result
  {
    std::size_t threshold_recordings = 0;
    std::array<double, kColumns> detection{};
    std::array<int, kColumns> alarmed{};
    std::array<int, kColumns> events{};
  };
  std::vector<Result> results(splits.size());
  parallel_for(
    splits.size(), cfg.threads, [&](std::size_t n, int) {
      phm_core::RecordingRefs fit;
      phm_core::RecordingRefs threshold;
      for (std::size_t i = 0; i < sessions.size(); ++i) {
        for (const auto & r : sessions[i].recordings) {
          ((splits[n] >> i & 1) != 0 ? fit : threshold).push_back(&r);
        }
      }
      auto all = baseline_factories();
      const auto more = new_factories(false);
      all.insert(all.end(), more.begin(), more.end());
      MaxFusion detectors[2] = {MaxFusion(baseline_factories()), MaxFusion(all)};
      double limit[2];
      for (int d = 0; d < 2; ++d) {
        detectors[d].fit(fit);
        std::vector<double> maxima;
        for (const auto * r : threshold) {
          const auto s = detectors[d].score(*r);
          maxima.push_back(*std::max_element(s.begin(), s.end()));
        }
        limit[d] = phm_core::recording_threshold(maxima, cfg.alpha).threshold;
      }
      const auto traces = [&](const Prepared & p) {
          std::vector<Trace> t;
          for (int d = 0; d < 2; ++d) {
            t.push_back(run_stream(detectors[d], limit[d], p.judged, p.skipped));
          }
          for (int d = 0; d < 2; ++d) {
            t.push_back(add_existing(t[static_cast<std::size_t>(d)], limit[d], p.existing));
          }
          return t;
        };
      Result & out = results[n];
      out.threshold_recordings = threshold.size();
      std::vector<std::vector<Trace>> healthy;
      for (const auto & c : clean) {
        healthy.push_back(traces(c));
        for (std::size_t d = 0; d < kColumns; ++d) {
          const int e = static_cast<int>(alarm_events(healthy.back()[d].alarm, cfg.warmup).size());
          out.events[d] += e;
          out.alarmed[d] += e > 0 ? 1 : 0;
        }
      }
      // Same mean over non-exact cells as in summary.csv.
      std::map<std::pair<std::size_t, std::size_t>, std::array<double, kColumns + 1>> cells;
      for (std::size_t k = 0; k < jobs.size(); ++k) {
        if (!faulted[k].active || fault_specs()[jobs[k].fault].exact_hold) {
          continue;
        }
        const auto t = traces(faulted[k]);
        auto & cell = cells[{jobs[k].fault, jobs[k].severity}];
        cell[kColumns] += 1.0;
        for (std::size_t d = 0; d < kColumns; ++d) {
          cell[d] += score_window(
            t[d], healthy[jobs[k].recording][d], jobs[k].onset, cfg.horizon).detected ? 1.0 : 0.0;
        }
      }
      for (const auto & [key, cell] : cells) {
        for (std::size_t d = 0; d < kColumns; ++d) {
          out.detection[d] += cell[d] / cell[kColumns] / static_cast<double>(cells.size());
        }
      }
    });

  std::ostringstream o;
  o << "fit_sessions,primary,threshold_recordings,fusion_baselines,fusion_all,"
    "fusion_baselines_or_existing,fusion_all_or_existing,gain,gain_with_existing,"
    "alarmed_baselines,alarmed_all,alarmed_baselines_or_existing,alarmed_all_or_existing,"
    "events_baselines,events_all\n";
  for (std::size_t n = 0; n < splits.size(); ++n) {
    const Result & r = results[n];
    for (std::size_t i = 0; i < sessions.size(); ++i) {
      o << ((splits[n] >> i & 1) != 0 ? '1' : '0');
    }
    o << ',' << (splits[n] == primary ? 1 : 0) << ',' << r.threshold_recordings;
    for (double v : r.detection) {
      o << ',' << fixed(v, 3);
    }
    o << ',' << fixed(r.detection[1] - r.detection[0], 3) << ',' <<
      fixed(r.detection[3] - r.detection[2], 3);
    for (int v : r.alarmed) {
      o << ',' << v;
    }
    o << ',' << r.events[0] << ',' << r.events[1] << '\n';
  }

  // Distribution over splits, for all of them and for those with at least as
  // many threshold recordings as the primary split has.
  std::size_t primary_threshold = 0;
  for (std::size_t i = 0; i < sessions.size(); ++i) {
    primary_threshold += (primary >> i & 1) != 0 ? 0 : sessions[i].recordings.size();
  }
  double hours = 0.0;
  for (const auto & c : clean) {
    hours += static_cast<double>(c.judged.x.rows) * kTick / 3600.0;
  }
  std::ostringstream m;
  m << "splits,quantity,count,valid,min,p10,median,p90,max\n";
  for (const std::size_t least : {std::size_t{0}, primary_threshold}) {
    std::vector<const Result *> use;
    for (const auto & r : results) {
      if (r.threshold_recordings >= least) {
        use.push_back(&r);
      }
    }
    if (use.empty()) {
      continue;
    }
    const std::string label =
      least == 0 ? "all" : "threshold_recordings>=" + std::to_string(least);
    const auto line = [&](const std::string & name, int digits,
        const std::function<double(const Result &)> & fn) {
        std::vector<double> v;
        for (const auto * r : use) {
          v.push_back(fn(*r));
        }
        m << label << ',' << name << ',' << v.size() << ',' << valid;
        for (double q : {0.0, 0.1, 0.5, 0.9, 1.0}) {
          m << ',' << fixed(phm_core::quantile(v, q), digits);
        }
        m << '\n';
      };
    const std::string names[kColumns] = {
      "fusion_baselines", "fusion_all", "fusion_baselines_or_existing", "fusion_all_or_existing"};
    for (std::size_t d = 0; d < kColumns; ++d) {
      line("detection_" + names[d], 3, [d](const Result & r) {return r.detection[d];});
    }
    line("gain", 3, [](const Result & r) {return r.detection[1] - r.detection[0];});
    line("gain_with_existing", 3, [](const Result & r) {return r.detection[3] - r.detection[2];});
    for (std::size_t d = 0; d < kColumns; ++d) {
      line("alarmed_" + names[d], 1, [d](const Result & r) {return 1.0 * r.alarmed[d];});
    }
    for (std::size_t d = 0; d < 2; ++d) {
      line(
        "fa_per_hour_" + names[d], 1, [d, hours](const Result & r) {return r.events[d] / hours;});
    }
    const auto share = [&](const std::string & name, const std::function<bool(const Result &)> & fn) {
        const auto n = std::count_if(
          use.begin(), use.end(), [&](const Result * r) {return fn(*r);});
        m << label << ',' << name << ',' << n << ',' << use.size() << ",,,,,\n";
      };
    share("splits_gain_above_zero", [](const Result & r) {return r.detection[1] > r.detection[0];});
    share(
      "splits_gain_with_existing_above_zero",
      [](const Result & r) {return r.detection[3] > r.detection[2];});
    share(
      "splits_all_alarms_on_more_recordings",
      [](const Result & r) {return r.alarmed[1] > r.alarmed[0];});
    share("splits_all_without_false_alarm", [](const Result & r) {return r.alarmed[1] == 0;});
    share("splits_baselines_without_false_alarm", [](const Result & r) {return r.alarmed[0] == 0;});
  }
  *summary = m.str();
  return o.str();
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
  DetectorBank bank(batch(0, sc.fit), batch(100000, sc.threshold), cfg);

  std::vector<HealthyRun> healthy(static_cast<std::size_t>(sc.healthy));
  parallel_for(
    healthy.size(), cfg.threads, [&](std::size_t i, int) {
      const RobotRecording r = simulate_session(base + 200000 + i, sc.ticks).recording;
      healthy[i] = healthy_run(
        bank.run(to_stream(r, policy)), r.cmd, cfg.warmup);
    });

  // Onset at a random time in the middle half of each fault session.
  const std::size_t sessions = static_cast<std::size_t>(sc.fault);
  std::vector<std::size_t> onset(sessions);
  std::vector<std::vector<Trace>> clean(sessions);
  std::vector<StreamRecording> twin(sessions);
  std::vector<DetectorBank::State> state(sessions);
  parallel_for(
    sessions, cfg.threads, [&](std::size_t i, int) {
      Generator g(base + 400000 + i);
      onset[i] = sc.ticks / 4 +
      static_cast<std::size_t>(g.random() * static_cast<double>(sc.ticks / 2));
      twin[i] = to_stream(
        simulate_session(base + 300000 + i, onset[i] + cfg.horizon).recording, policy);
      clean[i] = bank.run(twin[i]);
      state[i] = bank.start();
      bank.advance(twin[i], &state[i], onset[i]);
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
    jobs.size(), cfg.threads, [&](std::size_t k, int) {
      const Job & j = jobs[k];
      const auto & spec = fault_specs()[j.fault];
      FaultInjector fault(
        spec.name, spec.severities[j.severity], onset[j.recording],
        fault_seed(j.recording, j.fault));
      const auto bad = simulate_session(
        base + 300000 + j.recording, onset[j.recording] + cfg.horizon, &fault);
      Episode e = make_episode(
        bank.resume(
          to_stream_after(bad.recording, policy, twin[j.recording], onset[j.recording]),
          state[j.recording], clean[j.recording]),
        clean[j.recording], onset[j.recording], cfg.horizon);
      e.fault = j.fault;
      e.severity = j.severity;
      e.recording = j.recording;
      e.active = bad.fault_active;
      episodes[k] = std::move(e);
    });
  return report(bank, cfg, healthy, episodes, sessions, bank.time_ticks(twin[0]));
}

}  // namespace phm_bench
