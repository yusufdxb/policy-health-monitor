// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. Data guard, the frozen fusion taken apart, the candidate limits.
#include "calibration_transfer.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "phm_core/numerics.hpp"
#include "phm_core/numpy_random.hpp"

namespace phm_explore
{

using phm_bench::kDq;
using phm_bench::kJoints;
using phm_bench::kQ;
using phm_core::kModes;
using phm_core::quantile;

namespace
{

constexpr double kTiny = 1e-9;
constexpr double kAlpha = 0.1666;  // as in the published recorded evaluation

// FNV-1a over the file bytes of the 16 calibration recordings.
const std::set<uint64_t> & development_hashes()
{
  static const std::set<uint64_t> h = {
    0x5df802b9e6ab56a5ull, 0x2d2effb1d927ca0full, 0xb6609d09e76e794dull, 0xabb7262a58f470deull,
    0xbcd810e9f9c934edull, 0x0cca44758b622d11ull, 0x5d53abc00ec1e118ull, 0x7a26c67c8a2626ffull,
    0xd65e89c1bf47fcf7ull, 0x5fb8ced2f1c3f696ull, 0x4941198c01bd2dedull, 0xa8c51e2a553c7cd4ull,
    0x8f6f15e5394f2708ull, 0x5a349445de835233ull, 0x3cb8b524610b8e37ull, 0x747b5dc7242ef58eull};
  return h;
}

}  // namespace

void require_development_file(const std::string & path)
{
  const std::string name = path.substr(path.find_last_of('/') + 1);
  if (name.find("1020") != std::string::npos) {
    throw std::runtime_error("refused: " + name + " is named like a 2026-10-20 test recording");
  }
  std::ifstream f(path, std::ios::binary);
  if (!f) {
    throw std::runtime_error("cannot read " + path);
  }
  uint64_t h = 1469598103934665603ull;
  for (std::istreambuf_iterator<char> it(f), end; it != end; ++it) {
    h = (h ^ static_cast<unsigned char>(*it)) * 1099511628211ull;
  }
  if (development_hashes().count(h) == 0) {
    throw std::runtime_error("refused: " + name + " is not one of the development recordings");
  }
}

std::vector<RobotRecording> load_development(
  const std::string & dir, const std::string & manifest)
{
  std::ifstream f(dir + "/" + manifest);
  std::string line;
  if (!std::getline(f, line)) {
    throw std::runtime_error("cannot read " + dir + "/" + manifest);
  }
  while (std::getline(f, line)) {
    if (!line.empty()) {
      require_development_file(dir + "/" + line.substr(0, line.find(',')));
    }
  }
  return phm_bench::load_dataset(dir, manifest).recordings;
}

// ---------------------------------------------------------------------------
const std::vector<phm_core::MaxFusion::Factory> & components()
{
  using phm_core::make_mode_scaled;
  static const std::vector<phm_core::MaxFusion::Factory> f = {
    []() {return make_mode_scaled(phm_core::make_zscore());},
    []() {return make_mode_scaled(phm_core::make_rate_limit());},
    []() {return make_mode_scaled(phm_core::make_cusum());},
    []() {return make_mode_scaled(phm_core::make_repeat_fraction(phm_bench::sensor_layout()));},
    []() {return make_mode_scaled(phm_core::make_saturation());},
    []() {return make_mode_scaled(phm_core::make_roughness());},
    []() {return make_mode_scaled(phm_core::make_mahalanobis_sensor());},
    []() {return make_mode_scaled(phm_core::make_kinematic_residual(phm_bench::sensor_layout()));},
    []() {return make_mode_scaled(phm_core::make_state_action_residual());},
    []() {return make_mode_scaled(phm_core::make_command_tracking(phm_bench::sensor_layout()));}};
  return f;
}

const std::vector<std::string> & component_names()
{
  static const std::vector<std::string> n = {
    "baseline_zscore", "baseline_rate_limit", "baseline_cusum", "repeat_fraction", "saturation",
    "roughness", "mahalanobis_sensor", "kinematic_residual", "state_action_residual",
    "command_tracking"};
  return n;
}

StreamRecording judged_stream(const RobotRecording & r)
{
  StreamRecording s;
  s.group = r.session;
  const std::size_t begin = std::min(kWarmup, r.x.rows);
  s.x = r.x.slice_rows(begin, r.x.rows);
  s.a = r.action.slice_rows(begin, r.x.rows);
  s.z = Matrix(s.x.rows, 0);
  std::size_t still = phm_bench::kSettle;
  for (std::size_t t = 0; t < r.x.rows; ++t) {
    const double * c = r.cmd.row(t);
    still = std::any_of(c, c + 3, [](double v) {return v != 0.0;}) ? 0 : still + 1;
    if (t >= begin) {
      s.mode.push_back(still < phm_bench::kSettle ? 1 : 0);
    }
  }
  return s;
}

// ---------------------------------------------------------------------------
Components::Components(const Refs & fit, std::size_t folds)
: scale_(components().size(), kTiny), floor_(components().size(), kTiny), held_out_(fit.size())
{
  // Whole sessions per fold, in order of first appearance, as in MaxFusion.
  std::map<std::string, std::size_t> group;
  for (const auto * r : fit) {
    group.emplace(r->group, group.size());
  }
  folds = std::min(folds, group.size());
  if (folds < 2) {
    throw std::invalid_argument("components: cross-fitting needs two sessions");
  }
  const std::size_t n = components().size();
  for (std::size_t f = 0; f < folds; ++f) {
    Refs in;
    for (const auto * r : fit) {
      if (group.at(r->group) % folds != f) {
        in.push_back(r);
      }
    }
    for (std::size_t i = 0; i < n; ++i) {
      const auto d = components()[i]();
      d->fit(in);
      floor_[i] = std::max(floor_[i], d->resolution());
      for (std::size_t k = 0; k < fit.size(); ++k) {
        if (group.at(fit[k]->group) % folds != f) {
          continue;
        }
        if (held_out_[k].rows == 0) {
          held_out_[k] = Matrix(fit[k]->x.rows, n);
        }
        const auto s = d->score(*fit[k]);
        for (std::size_t t = 0; t < s.size(); ++t) {
          held_out_[k](t, i) = s[t];
          scale_[i] = std::max(scale_[i], s[t]);
        }
      }
    }
  }
  for (std::size_t i = 0; i < n; ++i) {
    scale_[i] = std::max(scale_[i], floor_[i]);
    members_.push_back(components()[i]());
    members_.back()->fit(fit);
  }
}

Matrix Components::score(const StreamRecording & r)
{
  Matrix out(r.x.rows, members_.size());
  for (std::size_t i = 0; i < members_.size(); ++i) {
    const auto s = members_[i]->score(r);
    for (std::size_t t = 0; t < s.size(); ++t) {
      out(t, i) = s[t];
    }
  }
  return out;
}

const std::array<const char *, kMethods> & method_names()
{
  static const std::array<const char *, kMethods> n = {
    "frozen", "robust", "rezero", "mode_limit", "between", "startup_gain"};
  return n;
}

// ---------------------------------------------------------------------------
std::vector<double> Rule::ratio(const Matrix & s, const std::vector<uint8_t> & mode) const
{
  std::vector<double> out(s.rows, 0.0);
  for (std::size_t t = 0; t < s.rows; ++t) {
    const std::size_t m = mode[t];
    for (std::size_t i = 0; i < s.cols; ++i) {
      out[t] = std::max(out[t], (s(t, i) - center[m][i]) / width[m][i]);
    }
  }
  double gain = 1.0;
  if (startup_gain && !out.empty()) {
    const auto end = out.begin() + static_cast<std::ptrdiff_t>(std::min(kWindow, out.size()));
    gain = 1.0 / std::max(1e-6, quantile(std::vector<double>(out.begin(), end), 0.5));
  }
  for (std::size_t t = 0; t < s.rows; ++t) {
    out[t] *= gain / limit[mode[t]];
  }
  return out;
}

Rule make_rule(Method method, Components & c, const Refs & fit, const Refs & threshold)
{
  if (method == kBetween) {
    throw std::invalid_argument("make_rule: use between_session_rule");
  }
  const std::size_t n = c.scale().size();
  Rule r;
  r.startup_gain = method == kStartupGain;
  for (std::size_t m = 0; m < kModes; ++m) {
    r.center[m].assign(n, 0.0);
    r.width[m] = c.scale();
  }
  if (method == kRobust) {
    for (std::size_t m = 0; m < kModes; ++m) {
      for (std::size_t i = 0; i < n; ++i) {
        std::vector<double> v;
        for (std::size_t k = 0; k < fit.size(); ++k) {
          for (std::size_t t = 0; t < fit[k]->mode.size(); ++t) {
            if (fit[k]->mode[t] == m) {
              v.push_back(c.held_out()[k](t, i));
            }
          }
        }
        if (v.empty()) {
          throw std::invalid_argument("robust scaling: a mode is missing from the fitting data");
        }
        const double mid = quantile(v, 0.5);
        double w = quantile(v, 0.95) - mid;
        if (!(w > kTiny)) {  // a count that is almost always the same
          w = std::max(*std::max_element(v.begin(), v.end()) - mid, c.floor()[i]);
        }
        r.center[m][i] = mid;
        r.width[m][i] = w;
      }
    }
  }
  // The adaptive methods cannot judge their own window, here as in use.
  const std::size_t first = method == kRezero || method == kStartupGain ? kWindow : 0;
  std::array<std::vector<double>, kModes> top;
  std::vector<double> any;
  for (const auto * s : threshold) {
    if (s->x.rows <= first) {
      continue;
    }
    const auto v = r.ratio(c.score(*s), s->mode);
    std::array<double, kModes> best{-1.0, -1.0};
    for (std::size_t t = first; t < v.size(); ++t) {
      best[s->mode[t]] = std::max(best[s->mode[t]], v[t]);
    }
    for (std::size_t m = 0; m < kModes; ++m) {
      if (best[m] >= 0.0) {
        top[m].push_back(best[m]);
      }
    }
    any.push_back(std::max(best[0], best[1]));
  }
  for (std::size_t m = 0; m < kModes; ++m) {
    r.limit[m] = std::max(
      kTiny, phm_core::recording_threshold(method == kModeLimit ? top[m] : any, kAlpha).threshold);
  }
  return r;
}

double t_five_sixths(std::size_t degrees)
{
  static const double t[] = {1.732051, 1.264911, 1.150476, 1.099356, 1.070480, 1.051947, 1.039052,
    1.029566, 1.022295, 1.016545};
  if (degrees < 1 || degrees > 10) {
    throw std::invalid_argument("t quantile: 1 to 10 degrees of freedom");
  }
  return t[degrees - 1];
}

Rule between_session_rule(const Components & c, const Refs & sessions)
{
  const std::size_t n = c.scale().size();
  std::map<std::string, std::vector<std::size_t>> group;
  for (std::size_t k = 0; k < sessions.size(); ++k) {
    group[sessions[k]->group].push_back(k);
  }
  std::array<std::vector<double>, kModes> logs;
  for (const auto & [name, members] : group) {
    // Scales from the other sessions, so a session cannot set its own.
    std::vector<double> scale = c.floor();
    for (std::size_t k = 0; k < sessions.size(); ++k) {
      if (sessions[k]->group != name) {
        for (std::size_t t = 0; t < c.held_out()[k].rows; ++t) {
          for (std::size_t i = 0; i < n; ++i) {
            scale[i] = std::max(scale[i], c.held_out()[k](t, i));
          }
        }
      }
    }
    std::array<double, kModes> top{};
    for (std::size_t k : members) {
      for (std::size_t t = 0; t < c.held_out()[k].rows; ++t) {
        double & best = top[sessions[k]->mode[t]];
        for (std::size_t i = 0; i < n; ++i) {
          best = std::max(best, c.held_out()[k](t, i) / scale[i]);
        }
      }
    }
    for (std::size_t m = 0; m < kModes; ++m) {
      if (top[m] > 0.0) {
        logs[m].push_back(std::log(top[m]));
      }
    }
  }
  double limit = 0.0;
  for (const auto & v : logs) {
    const double k = static_cast<double>(v.size());
    if (v.size() < 2) {
      throw std::invalid_argument("between-session limit: a mode has fewer than two sessions");
    }
    double mean = 0.0;
    double var = 0.0;
    for (double x : v) {
      mean += x / k;
    }
    for (double x : v) {
      var += (x - mean) * (x - mean) / (k - 1.0);
    }
    limit = std::max(
      limit, std::exp(mean + t_five_sixths(v.size() - 1) * std::sqrt(var * (1.0 + 1.0 / k))));
  }
  Rule r;
  r.limit = {limit, limit};
  for (std::size_t m = 0; m < kModes; ++m) {
    r.center[m].assign(n, 0.0);
    r.width[m] = c.scale();
  }
  return r;
}

// ---------------------------------------------------------------------------
bool inject(Matrix & x, const Injection & f)
{
  const std::size_t end = std::min(f.end, x.rows);
  bool active = false;
  if (f.fault == "joint_offset" || f.fault == "gyro_noise") {
    phm_core::numpy_random::Generator g(f.seed);
    const auto joint = std::min<std::size_t>(
      kJoints - 1, static_cast<std::size_t>(g.random() * kJoints));
    const double sign = g.random() < 0.5 ? -1.0 : 1.0;
    for (std::size_t t = f.begin; t < end; ++t) {
      if (f.fault == "joint_offset") {
        x(t, kQ + joint) += sign * f.severity;
      } else {
        for (std::size_t i = 0; i < 3; ++i) {
          x(t, i) += f.severity * g.standard_normal();
        }
      }
      active = true;
    }
    return active;
  }
  phm_bench::FaultInjector fault(f.fault, f.severity, f.begin, f.seed);
  for (std::size_t t = 0; t < end; ++t) {
    fault.apply(t, x.row(t));
  }
  return fault.active();
}

std::vector<double> window_median(const Matrix & x)
{
  if (x.rows <= kWarmup) {
    throw std::invalid_argument("healthy window: the recording is too short");
  }
  std::vector<double> out(x.cols);
  for (std::size_t j = 0; j < x.cols; ++j) {
    std::vector<double> v;
    for (std::size_t t = kWarmup; t < std::min(x.rows, kWarmup + kWindow); ++t) {
      v.push_back(x(t, j));
    }
    out[j] = quantile(std::move(v), 0.5);
  }
  return out;
}

std::vector<uint64_t> valid_splits(const std::vector<bool> & moving)
{
  std::vector<uint64_t> out;
  for (uint64_t mask = 0; mask < uint64_t{1} << moving.size(); ++mask) {
    int fit = 0;
    int threshold = 0;
    for (std::size_t i = 0; i < moving.size(); ++i) {
      if (moving[i]) {
        ++((mask >> i & 1) != 0 ? fit : threshold);
      }
    }
    if (fit >= 2 && threshold >= 1) {
      out.push_back(mask);
    }
  }
  return out;
}

double matched_factor(std::vector<std::pair<double, double>> v, double rate)
{
  std::sort(v.begin(), v.end(), [](const auto & a, const auto & b) {return a.first > b.first;});
  double total = 0.0;
  for (const auto & p : v) {
    total += p.second;
  }
  double above = 0.0;
  for (std::size_t i = 0; i < v.size(); ) {
    // Everything tied at this value alarms together once the factor is lower.
    double tied = 0.0;
    std::size_t j = i;
    for (; j < v.size() && v[j].first == v[i].first; ++j) {
      tied += v[j].second;
    }
    if (above + tied > rate * total + 1e-12) {
      return v[i].first;
    }
    above += tied;
    i = j;
  }
  return 0.0;
}

}  // namespace phm_explore
