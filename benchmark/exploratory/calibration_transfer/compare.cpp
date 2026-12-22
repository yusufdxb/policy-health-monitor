// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. Parts 2 and 3 of PROTOCOL.md: the methods compared on held-out
// development sessions and in synthetic worlds.
#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "calibration_transfer.hpp"
#include "parallel.hpp"
#include "phm_core/format.hpp"
#include "phm_core/numerics.hpp"
#include "phm_core/numpy_random.hpp"

namespace phm_explore
{

using phm_core::fmt::fixed;
using phm_core::quantile;

namespace
{

constexpr std::size_t kFirst = kWarmup + kWindow;  // every method is judged from here
constexpr std::size_t kHorizon = 100;              // 2 s
constexpr std::size_t kMinJudged = 10;             // ticks a test recording must offer
const std::array<const char *, 3> kBases = {"healthy", "bias_in_window", "noise_in_window"};

using Session = std::vector<const RobotRecording *>;

struct Unit
{
  std::vector<Session> calibration;
  std::vector<Session> test;
  std::vector<uint64_t> splits;
  bool full = false;  // with the persistent faults and unhealthy windows of Part 3
};

struct Job
{
  std::size_t stream = 0;  // index into UnitResult recordings
  std::size_t base = 0;    // which twin
  std::string group;       // "standard" or a Part 3 group
  std::string fault;
  double severity = 0.0;
  std::size_t begin = 0;   // scored ticks [begin, end) of the raw recording
  std::size_t end = 0;
  bool active = false;
  StreamRecording raw;
  StreamRecording rezeroed;
};

struct UnitResult
{
  std::vector<Job> jobs;
  std::size_t recordings = 0;
  // [method][base][recording], one value per split: largest ratio when judged
  std::array<std::array<std::vector<std::vector<float>>, 3>, kMethods> healthy;
  // [method][job], one value per split
  std::array<std::vector<std::vector<float>>, kMethods> peak;
  std::array<std::vector<std::vector<float>>, kMethods> twin;
};

StreamRecording shifted(StreamRecording s, const std::vector<double> & offset)
{
  for (std::size_t t = 0; t < s.x.rows; ++t) {
    for (std::size_t j = 0; j < s.x.cols; ++j) {
      s.x(t, j) -= offset[j];
    }
  }
  return s;
}

StreamRecording corrupted(
  const RobotRecording & r, const std::vector<Injection> & faults, std::size_t end, bool * active)
{
  RobotRecording c;
  c.session = r.session;
  end = std::min(end, r.x.rows);
  c.x = r.x.slice_rows(0, end);
  c.cmd = r.cmd.slice_rows(0, end);
  c.action = r.action.slice_rows(0, end);
  for (const auto & f : faults) {
    const bool a = inject(c.x, f);
    if (active != nullptr) {
      *active = a;  // of the last one, the fault under test
    }
  }
  return judged_stream(c);
}

std::vector<double> offset_of(const RobotRecording & first, const std::vector<Injection> & faults)
{
  Matrix x = first.x;
  for (const auto & f : faults) {
    inject(x, f);
  }
  return window_median(x);
}

uint64_t fault_seed(std::size_t recording, std::size_t fault)
{
  return 1000003ull * (recording + 1) + 7919ull * (fault + 1);
}

std::vector<Injection> window_fault(std::size_t base, std::size_t session)
{
  if (base == 0) {
    return {};
  }
  return {{base == 1 ? "gyro_bias" : "gyro_noise", base == 1 ? 0.2 : 0.1, kWarmup, kFirst,
      fault_seed(session, 77)}};
}

struct Persistent
{
  const char * group;
  const char * fault;
  std::vector<double> severities;
};
const std::vector<Persistent> & persistent_faults()
{
  static const std::vector<Persistent> f = {
    {"gyro_bias_from_start", "gyro_bias", {0.05, 0.1, 0.2, 0.5, 1.0}},
    {"joint_offset_from_start", "joint_offset", {0.01, 0.03, 0.1, 0.2, 0.5}},
    {"slow_gyro_drift", "gyro_drift", {0.005, 0.01, 0.02, 0.05, 0.1}},
    {"slow_encoder_drift", "position_drift", {0.003, 0.01, 0.03, 0.05, 0.1}}};
  return f;
}

float peak(const std::vector<double> & ratio, std::size_t begin, std::size_t end)
{
  double best = 0.0;
  for (std::size_t t = begin - kWarmup; t < std::min(end - kWarmup, ratio.size()); ++t) {
    best = std::max(best, ratio[t]);
  }
  return static_cast<float>(best);
}

UnitResult evaluate(const Unit & u, int threads)
{
  UnitResult out;
  struct Base
  {
    std::array<StreamRecording, 3> raw;
    std::array<StreamRecording, 3> rezeroed;
  };
  std::vector<Base> tests;
  const std::size_t bases = u.full ? 3 : 1;
  for (std::size_t s = 0; s < u.test.size(); ++s) {
    for (const auto * r : u.test[s]) {
      if (r->x.rows < kFirst + kMinJudged) {
        continue;
      }
      const std::size_t index = tests.size();
      tests.emplace_back();
      const auto add = [&](const std::vector<Injection> & session, const std::vector<Injection> & own,
          Job j) {
          auto all = session;
          all.insert(all.end(), own.begin(), own.end());
          j.stream = index;
          j.raw = corrupted(*r, all, j.end, &j.active);
          j.rezeroed = shifted(j.raw, offset_of(*u.test[s].front(), session));
          out.jobs.push_back(std::move(j));
        };
      for (std::size_t b = 0; b < bases; ++b) {
        const auto window = window_fault(b, s);
        tests.back().raw[b] = corrupted(*r, window, r->x.rows, nullptr);
        tests.back().rezeroed[b] =
          shifted(tests.back().raw[b], offset_of(*u.test[s].front(), window));
        // Standard faults, one onset per command phase.
        std::size_t begin = kFirst;
        for (std::size_t t = begin + 1; t <= r->x.rows; ++t) {
          if (t < r->x.rows && std::equal(r->cmd.row(t), r->cmd.row(t) + 3, r->cmd.row(t - 1))) {
            continue;
          }
          const std::size_t onset = (begin + t) / 2;
          if (t - begin >= 60 && r->x.rows - onset >= 40) {
            const auto & specs = phm_bench::fault_specs();
            for (std::size_t f = 0; f < specs.size(); ++f) {
              if (specs[f].exact_hold || specs[f].synthetic_only) {
                continue;
              }
              for (double v : specs[f].severities) {
                Job j;
                j.base = b;
                j.group = "standard";
                j.fault = specs[f].name;
                j.severity = v;
                j.begin = onset;
                j.end = std::min(r->x.rows, onset + kHorizon);
                add(window, {{j.fault, v, onset, j.end, fault_seed(index, f)}}, j);
              }
            }
          }
          begin = t;
        }
      }
      // Faults that are there before the healthy window.
      for (std::size_t f = 0; u.full && r->x.rows >= 140 && f < persistent_faults().size(); ++f) {
        for (double v : persistent_faults()[f].severities) {
          for (uint64_t draw = 0; draw < 3; ++draw) {
            Job j;
            j.group = persistent_faults()[f].group;
            j.fault = persistent_faults()[f].fault;
            j.severity = v;
            j.begin = kFirst;
            j.end = r->x.rows;
            add({{j.fault, v, 0, r->x.rows, fault_seed(1000 * s + draw, f)}}, {}, j);
          }
        }
      }
    }
  }
  out.recordings = tests.size();
  for (std::size_t m = 0; m < kMethods; ++m) {
    for (auto & b : out.healthy[m]) {
      b.assign(tests.size(), std::vector<float>(u.splits.size()));
    }
    out.peak[m].assign(out.jobs.size(), std::vector<float>(u.splits.size()));
    out.twin[m].assign(out.jobs.size(), std::vector<float>(u.splits.size()));
  }

  std::vector<std::vector<StreamRecording>> raw(u.calibration.size());
  std::vector<std::vector<StreamRecording>> rezeroed(u.calibration.size());
  for (std::size_t s = 0; s < u.calibration.size(); ++s) {
    const auto offset = window_median(u.calibration[s].front()->x);
    for (const auto * r : u.calibration[s]) {
      raw[s].push_back(judged_stream(*r));
      rezeroed[s].push_back(shifted(raw[s].back(), offset));
    }
  }

  const auto fill = [&](std::size_t n, std::size_t m, Components & c, const Rule & rule) {
      const bool zero = m == kRezero;
      std::vector<std::array<std::vector<double>, 3>> clean(tests.size());
      for (std::size_t i = 0; i < tests.size(); ++i) {
        for (std::size_t b = 0; b < bases; ++b) {
          const auto & s = zero ? tests[i].rezeroed[b] : tests[i].raw[b];
          clean[i][b] = rule.ratio(c.score(s), s.mode);
          out.healthy[m][b][i][n] = peak(clean[i][b], kFirst, kWarmup + s.x.rows);
        }
      }
      return clean;
    };
  const auto fill_jobs = [&](std::size_t n, Components & c, bool zero,
      const std::vector<std::pair<std::size_t, Rule>> & rules) {
      std::vector<std::vector<std::array<std::vector<double>, 3>>> clean;
      for (const auto & [m, rule] : rules) {
        clean.push_back(fill(n, m, c, rule));
      }
      for (std::size_t k = 0; k < out.jobs.size(); ++k) {
        const Job & j = out.jobs[k];
        if (!j.active) {
          continue;
        }
        const auto & s = zero ? j.rezeroed : j.raw;
        const Matrix scores = c.score(s);
        for (std::size_t i = 0; i < rules.size(); ++i) {
          const std::size_t m = rules[i].first;
          out.peak[m][k][n] = peak(rules[i].second.ratio(scores, s.mode), j.begin, j.end);
          // The tick before the onset counts: a standing alarm is no detection.
          out.twin[m][k][n] =
            peak(clean[i][j.stream][j.base], std::max(j.begin - 1, kFirst), j.end);
        }
      }
    };

  parallel_for(
    u.splits.size() + 1, threads, [&](std::size_t n) {
      if (n == u.splits.size()) {  // between: one calibration, whatever the split
        Refs all;
        for (const auto & s : raw) {
          for (const auto & r : s) {
            all.push_back(&r);
          }
        }
        Components c(all, raw.size());
        fill_jobs(0, c, false, {{kBetween, between_session_rule(c, all)}});
        return;
      }
      for (const bool zero : {false, true}) {
        Refs fit;
        Refs threshold;
        for (std::size_t s = 0; s < raw.size(); ++s) {
          for (const auto & r : (zero ? rezeroed : raw)[s]) {
            ((u.splits[n] >> s & 1) != 0 ? fit : threshold).push_back(&r);
          }
        }
        Components c(fit, 4);
        std::vector<std::pair<std::size_t, Rule>> rules;
        for (const Method m : {kFrozen, kRobust, kRezero, kModeLimit, kStartupGain}) {
          if ((m == kRezero) == zero) {
            rules.emplace_back(m, make_rule(m, c, fit, threshold));
          }
        }
        fill_jobs(n, c, zero, rules);
      }
    });
  const auto spread_first = [](std::vector<float> & v) {std::fill(v.begin(), v.end(), v.front());};
  for (auto & b : out.healthy[kBetween]) {
    std::for_each(b.begin(), b.end(), spread_first);
  }
  std::for_each(out.peak[kBetween].begin(), out.peak[kBetween].end(), spread_first);
  std::for_each(out.twin[kBetween].begin(), out.twin[kBetween].end(), spread_first);
  for (auto & j : out.jobs) {  // the streams are no longer needed
    j.raw = j.rezeroed = StreamRecording();
  }
  return out;
}

// Share of (recording, split) pairs with an alarm.
double alarm_rate(const UnitResult & r, std::size_t m, std::size_t base, double factor)
{
  double hit = 0.0;
  double n = 0.0;
  for (const auto & rec : r.healthy[m][base]) {
    for (float v : rec) {
      hit += v > factor ? 1.0 : 0.0;
      n += 1.0;
    }
  }
  return hit / n;
}

using Filter = std::function<bool (const Job &)>;

// Mean over fault and severity cells of the detected share. NaN without cells.
double detection(const UnitResult & r, std::size_t m, double factor, const Filter & keep)
{
  std::map<std::pair<std::string, double>, std::pair<double, double>> cells;
  for (std::size_t k = 0; k < r.jobs.size(); ++k) {
    const Job & j = r.jobs[k];
    if (!j.active || !keep(j)) {
      continue;
    }
    auto & c = cells[{j.fault, j.severity}];
    for (std::size_t n = 0; n < r.peak[m][k].size(); ++n) {
      c.first += r.peak[m][k][n] > factor && !(r.twin[m][k][n] > factor) ? 1.0 : 0.0;
      c.second += 1.0;
    }
  }
  double sum = 0.0;
  for (const auto & [key, c] : cells) {
    sum += c.first / c.second;
  }
  return cells.empty() ? std::nan("") : sum / static_cast<double>(cells.size());
}

double mean_finite(const std::vector<double> & v)
{
  double s = 0.0;
  double n = 0.0;
  for (double x : v) {
    if (std::isfinite(x)) {
      s += x;
      n += 1.0;
    }
  }
  return s / n;
}

std::array<double, kMethods> matched_factors(const std::vector<UnitResult> & units, double rate = 0.10)
{
  std::array<double, kMethods> f{};
  for (std::size_t m = 0; m < kMethods; ++m) {
    std::vector<std::pair<double, double>> v;
    for (const auto & u : units) {
      for (const auto & rec : u.healthy[m][0]) {
        for (float x : rec) {
          v.emplace_back(x, 1.0 / static_cast<double>(u.recordings * rec.size()));
        }
      }
    }
    f[m] = matched_factor(std::move(v), rate);
  }
  return f;
}

Filter standard(std::size_t base)
{
  return [base](const Job & j) {return j.group == "standard" && j.base == base;};
}

void summarize(
  const std::vector<UnitResult> & units, const std::vector<std::string> & names,
  const std::string & prefix, Tables * out)
{
  const auto factor = matched_factors(units);
  const auto over = [&](const std::function<double(const UnitResult &)> & fn) {
      std::vector<double> v;
      for (const auto & u : units) {
        v.push_back(fn(u));
      }
      return v;
    };
  std::ostringstream s;
  s << "method,alarm_rate_own_limit,detection_own_limit,matched_factor,alarm_rate_matched,"
    "detection_matched,matched_minus_frozen,units_above_frozen,units_below_frozen,units\n";
  std::ostringstream b;
  b << "unit,method,recordings,alarm_rate_own_limit,detection_own_limit,detection_matched,"
    "matched_minus_frozen\n";
  const auto base = over(
    [&](const UnitResult & u) {return detection(u, kFrozen, factor[kFrozen], standard(0));});
  for (std::size_t m = 0; m < kMethods; ++m) {
    const auto own = over([&](const UnitResult & u) {return alarm_rate(u, m, 0, 1.0);});
    const auto hit = over([&](const UnitResult & u) {return detection(u, m, 1.0, standard(0));});
    const auto matched =
      over([&](const UnitResult & u) {return detection(u, m, factor[m], standard(0));});
    int above = 0;
    int below = 0;
    for (std::size_t i = 0; i < units.size(); ++i) {
      above += matched[i] > base[i] ? 1 : 0;
      below += matched[i] < base[i] ? 1 : 0;
      b << names[i] << ',' << method_names()[m] << ',' << units[i].recordings << ',' <<
        fixed(own[i], 3) << ',' << fixed(hit[i], 3) << ',' << fixed(matched[i], 3) << ',' <<
        fixed(matched[i] - base[i], 3) << '\n';
    }
    s << method_names()[m] << ',' << fixed(mean_finite(own), 3) << ',' <<
      fixed(mean_finite(hit), 3) << ',' << fixed(factor[m], 3) << ',' << fixed(
      mean_finite(over([&](const UnitResult & u) {return alarm_rate(u, m, 0, factor[m]);})), 3) <<
      ',' << fixed(mean_finite(matched), 3) << ',' <<
      fixed(mean_finite(matched) - mean_finite(base), 3) << ',' << above << ',' << below << ',' <<
      units.size() << '\n';
  }
  (*out)[prefix + "methods.csv"] = s.str();
  (*out)[prefix + "methods_by_unit.csv"] = b.str();

  std::ostringstream f;
  f << "fault,method,detection_matched\n";
  for (const auto & spec : phm_bench::fault_specs()) {
    if (spec.exact_hold || spec.synthetic_only) {
      continue;
    }
    for (std::size_t m = 0; m < kMethods; ++m) {
      f << spec.name << ',' << method_names()[m] << ',' << fixed(
        mean_finite(
          over(
            [&](const UnitResult & u) {
              return detection(
                u, m, factor[m], [&](const Job & j) {
                  return j.group == "standard" && j.base == 0 && j.fault == spec.name;
                });
            })), 3) << '\n';
    }
  }
  (*out)[prefix + "methods_by_fault.csv"] = f.str();
}

}  // namespace

// ---------------------------------------------------------------------------
Tables compare_methods(const std::vector<RobotRecording> & recordings, int threads)
{
  std::vector<std::string> order;
  std::map<std::string, Session> sessions;
  for (const auto & r : recordings) {
    if (sessions[r.session].empty()) {
      order.push_back(r.session);
    }
    sessions[r.session].push_back(&r);
  }
  std::vector<UnitResult> units;
  std::vector<std::string> names;
  for (std::size_t held = 0; held < order.size(); ++held) {
    Unit u;
    u.full = true;
    u.test = {sessions[order[held]]};
    std::vector<bool> moving;
    for (std::size_t s = 0; s < order.size(); ++s) {
      if (s != held) {
        u.calibration.push_back(sessions[order[s]]);
        moving.push_back(
          std::any_of(
            u.calibration.back().begin(), u.calibration.back().end(), [](const auto * r) {
              return std::any_of(
                r->cmd.data.begin(), r->cmd.data.end(), [](double v) {return v != 0.0;});
            }));
      }
    }
    u.splits = valid_splits(moving);
    names.push_back("S" + std::to_string(held));
    units.push_back(evaluate(u, threads));
  }
  Tables out;
  summarize(units, names, "", &out);

  const auto factor = matched_factors(units);
  const auto mean = [&](const std::function<double(const UnitResult &)> & fn) {
      std::vector<double> v;
      for (const auto & u : units) {
        v.push_back(fn(u));
      }
      return mean_finite(v);
    };
  std::ostringstream a;
  a << "fault_group,severity,method,detection_own_limit,detection_matched,matched_minus_frozen\n";
  for (const auto & p : persistent_faults()) {
    std::vector<double> severities = p.severities;
    severities.push_back(-1.0);  // all of them
    for (double v : severities) {
      const Filter keep = [&](const Job & j) {
          return j.group == p.group && (v < 0.0 || j.severity == v);
        };
      const double frozen = mean(
        [&](const UnitResult & u) {return detection(u, kFrozen, factor[kFrozen], keep);});
      for (std::size_t m = 0; m < kMethods; ++m) {
        const double hit = mean([&](const UnitResult & u) {return detection(u, m, factor[m], keep);});
        a << p.group << ',' << (v < 0.0 ? "all" : phm_core::fmt::repr(v)) << ',' <<
          method_names()[m] << ',' << fixed(
          mean([&](const UnitResult & u) {return detection(u, m, 1.0, keep);}), 3) << ',' <<
          fixed(hit, 3) << ',' << fixed(hit - frozen, 3) << '\n';
      }
    }
  }
  out["absorption.csv"] = a.str();

  std::ostringstream w;
  w << "window,method,alarm_rate_after_window_own_limit,alarm_rate_after_window_matched,"
    "later_fault_detection_own_limit,later_fault_detection_matched\n";
  for (std::size_t b = 0; b < kBases.size(); ++b) {
    for (std::size_t m = 0; m < kMethods; ++m) {
      w << kBases[b] << ',' << method_names()[m];
      for (double f : {1.0, factor[m]}) {
        w << ',' << fixed(mean([&](const UnitResult & u) {return alarm_rate(u, m, b, f);}), 3);
      }
      for (double f : {1.0, factor[m]}) {
        w << ',' << fixed(
          mean([&](const UnitResult & u) {return detection(u, m, f, standard(b));}), 3);
      }
      w << '\n';
    }
  }
  out["unhealthy_window.csv"] = w.str();

  // Post hoc: does the comparison depend on the matched rate of 0.10?
  std::ostringstream h;
  h << "matched_rate,method,detection_matched,matched_minus_frozen,units_above_frozen,units\n";
  for (const double rate : {0.05, 0.10, 0.15, 0.20}) {
    const auto at = matched_factors(units, rate);
    for (std::size_t m = 0; m < kMethods; ++m) {
      int above = 0;
      for (const auto & u : units) {
        above += detection(u, m, at[m], standard(0)) > detection(u, kFrozen, at[kFrozen], standard(0));
      }
      const double hit = mean([&](const UnitResult & u) {return detection(u, m, at[m], standard(0));});
      const double base =
        mean([&](const UnitResult & u) {return detection(u, kFrozen, at[kFrozen], standard(0));});
      h << fixed(rate, 2) << ',' << method_names()[m] << ',' << fixed(hit, 3) << ',' <<
        fixed(hit - base, 3) << ',' << above << ',' << units.size() << '\n';
    }
  }
  out["posthoc_matched_rate.csv"] = h.str();
  return out;
}

// ---------------------------------------------------------------------------
namespace
{

// A synthetic session shaped like the recorded ones: at least 3.2 s standing,
// and for a walk then 2 to 4 s forward and at least 2 s standing again.
RobotRecording shaped_session(uint64_t * seed, bool walk)
{
  for (;; ) {
    RobotRecording r = phm_bench::simulate_session((*seed)++, walk ? 700 : 260).recording;
    const auto change = [&](std::size_t from) {
        std::size_t t = from + 1;
        while (t < r.cmd.rows && std::equal(r.cmd.row(t), r.cmd.row(t) + 3, r.cmd.row(t - 1))) {
          ++t;
        }
        return t;
      };
    const std::size_t a = change(0);
    std::size_t end = a;
    if (a < 160) {
      continue;
    }
    if (walk) {
      if (a >= r.cmd.rows || !(r.cmd(a, 0) > 0.0) || r.cmd(a, 2) != 0.0) {
        continue;
      }
      const std::size_t b = change(a);
      if (b - a < 100 || b - a > 200 || b >= r.cmd.rows || r.cmd(b, 0) != 0.0 || r.cmd(b, 2) != 0.0) {
        continue;
      }
      end = std::min(change(b), b + 200);
      if (end - b < 100) {
        continue;
      }
    }
    r.x = r.x.slice_rows(0, end);
    r.cmd = r.cmd.slice_rows(0, end);
    r.action = r.action.slice_rows(0, end);
    r.gravity = r.gravity.slice_rows(0, end);
    return r;
  }
}

}  // namespace

Tables synthetic_worlds(std::size_t worlds, std::size_t splits, int threads)
{
  constexpr std::size_t kTests = 11;
  struct World
  {
    std::vector<RobotRecording> calibration;
    std::vector<RobotRecording> test;
    std::vector<uint64_t> all;
    std::vector<int> alarmed;  // of 11, per valid split, judged from the warm-up on
    UnitResult result;
  };
  std::vector<World> w(worlds);
  parallel_for(
    worlds, threads, [&](std::size_t i) {
      uint64_t seed = 70000000ull + 100000ull * i;
      for (std::size_t s = 0; s < 8; ++s) {
        w[i].calibration.push_back(shaped_session(&seed, s % 2 == 1));
      }
      for (std::size_t s = 0; s < kTests; ++s) {
        w[i].test.push_back(shaped_session(&seed, s < 4));
      }
    });
  const std::vector<bool> moving = {false, true, false, true, false, true, false, true};
  for (std::size_t i = 0; i < worlds; ++i) {
    World & x = w[i];
    x.all = valid_splits(moving);
    x.alarmed.assign(x.all.size(), 0);
    std::vector<StreamRecording> cal;
    std::vector<StreamRecording> test;
    for (const auto & r : x.calibration) {
      cal.push_back(judged_stream(r));
    }
    for (const auto & r : x.test) {
      test.push_back(judged_stream(r));
    }
    parallel_for(
      x.all.size(), threads, [&](std::size_t n) {
        Refs fit;
        Refs threshold;
        for (std::size_t s = 0; s < cal.size(); ++s) {
          ((x.all[n] >> s & 1) != 0 ? fit : threshold).push_back(&cal[s]);
        }
        Components c(fit, 4);
        const Rule rule = make_rule(kFrozen, c, fit, threshold);
        for (const auto & s : test) {
          const auto v = rule.ratio(c.score(s), s.mode);
          x.alarmed[n] += *std::max_element(v.begin(), v.end()) > 1.0 ? 1 : 0;
        }
      });
    Unit u;
    for (const auto & r : x.calibration) {
      u.calibration.push_back({&r});
    }
    for (const auto & r : x.test) {
      u.test.push_back({&r});
    }
    phm_core::numpy_random::Generator g(500 + i);
    std::set<uint64_t> pick;
    while (pick.size() < std::min(splits, x.all.size())) {
      pick.insert(
        x.all[std::min(
            x.all.size() - 1,
            static_cast<std::size_t>(g.random() * static_cast<double>(x.all.size())))]);
    }
    u.splits.assign(pick.begin(), pick.end());
    x.result = evaluate(u, threads);
  }
  Tables out;
  std::vector<UnitResult> units;
  std::vector<std::string> names;
  std::ostringstream c;
  c << "world,splits,min,p10,median,p90,max\n";
  std::vector<double> pooled;
  const auto line = [&](const std::string & name, const std::vector<double> & v) {
      c << name << ',' << v.size();
      for (double q : {0.0, 0.1, 0.5, 0.9, 1.0}) {
        c << ',' << fixed(quantile(v, q), 1);
      }
      c << '\n';
    };
  std::vector<double> widest;
  for (std::size_t i = 0; i < worlds; ++i) {
    const std::vector<double> v(w[i].alarmed.begin(), w[i].alarmed.end());
    line("W" + std::to_string(i), v);
    pooled.insert(pooled.end(), v.begin(), v.end());
    widest.push_back(*std::max_element(v.begin(), v.end()));
    names.push_back("W" + std::to_string(i));
    units.push_back(std::move(w[i].result));
  }
  line("all", pooled);
  line("largest_per_world", widest);
  out["synthetic_split_counts.csv"] = c.str();
  summarize(units, names, "synthetic_", &out);
  return out;
}

}  // namespace phm_explore
