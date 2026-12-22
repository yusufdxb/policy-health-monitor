// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. A bank of scored synthetic recordings, the learning curve on it,
// the tail study and the stage 1 simulation.
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "../calibration_transfer/parallel.hpp"
#include "phm_core/format.hpp"
#include "phm_core/numerics.hpp"
#include "phm_core/numpy_random.hpp"
#include "sample_size.hpp"

namespace phm_sample_size
{

using phm_core::StreamRecording;
using phm_core::fmt::fixed;
using phm_core::numpy_random::Generator;
using phm_core::quantile;

namespace
{

constexpr std::size_t kTicks = 3000;  // 60 s
constexpr std::size_t kWarm = 50;
constexpr std::size_t kHorizon = 100;
constexpr std::size_t kLimit = 80;    // recordings per world
constexpr std::size_t kTest = 40;
constexpr std::size_t kFaulted = 10;  // of the test recordings
const std::array<std::size_t, 4> kLengths = {500, 1000, 1500, 3000};
constexpr int kGrid = 700;            // log2 limits from -6 to 8 in steps of 0.02
constexpr double kStep = 0.02;
constexpr double kLow = -6.0;

struct Scored
{
  std::array<double, 4> top{};   // log2 of the largest fusion_all score in the first ticks
  double base = 0.0;             // the same for fusion_baselines, whole recording
  std::vector<uint8_t> events;   // candidate events (or existing) per log2 limit of the grid
  int existing = 0;
};
struct Episode
{
  std::size_t cell = 0;
  float peak[2];                 // log2, all and baselines
  float twin[2];
  bool existing = false;
  bool existing_twin = false;
};
struct World
{
  std::vector<Scored> limit;
  std::vector<Scored> test;
  std::vector<std::vector<Episode>> faults;  // of the first kFaulted test recordings
};

double lg(double v) {return std::log2(std::max(v, 1e-6));}

double largest(const std::vector<double> & v, std::size_t begin, std::size_t end)
{
  return lg(
    *std::max_element(
      v.begin() + static_cast<std::ptrdiff_t>(begin), v.begin() + static_cast<std::ptrdiff_t>(end)));
}

std::size_t index_of(const std::string & n)
{
  const auto & names = phm_bench::DetectorBank::names();
  return static_cast<std::size_t>(std::find(names.begin(), names.end(), n) - names.begin());
}

World make_world(uint64_t seed)
{
  const auto policy = phm_bench::synthetic_policy();
  const std::size_t all = index_of("fusion_all");
  const std::size_t base = index_of("fusion_baselines");
  const std::size_t existing = index_of("existing_combined");
  std::vector<StreamRecording> fit;
  for (std::size_t i = 0; i < 8; ++i) {
    auto r = phm_bench::simulate_session(seed++, kTicks).recording;
    r.session = i < 4 ? "fit1" : "fit2";
    fit.push_back(phm_bench::to_stream(r, policy));
  }
  auto any = phm_bench::simulate_session(seed++, kTicks).recording;
  phm_bench::DetectorBank bank(fit, {phm_bench::to_stream(any, policy)}, phm_bench::EvalConfig());
  World w;
  for (std::size_t i = 0; i < kLimit + kTest; ++i) {
    const auto r = phm_bench::simulate_session(seed++, kTicks).recording;
    const auto clean = bank.run(phm_bench::to_stream(r, policy));
    Scored s;
    for (std::size_t k = 0; k < kLengths.size(); ++k) {
      s.top[k] = largest(clean[all].score, kWarm, kLengths[k]);
    }
    s.base = largest(clean[base].score, kWarm, kTicks);
    s.existing = static_cast<int>(phm_bench::alarm_events(clean[existing].alarm, kWarm).size());
    if (i < kLimit) {
      w.limit.push_back(std::move(s));
      continue;
    }
    std::vector<uint8_t> alarm(kTicks);
    for (int g = 0; g < kGrid; ++g) {
      const double l = std::exp2(kLow + g * kStep);
      for (std::size_t t = 0; t < kTicks; ++t) {
        alarm[t] = clean[all].score[t] > l || clean[existing].alarm[t] != 0 ? 1 : 0;
      }
      s.events.push_back(
        static_cast<uint8_t>(std::min<std::size_t>(255, phm_bench::alarm_events(alarm, kWarm).size())));
    }
    w.test.push_back(std::move(s));
    if (w.faults.size() >= kFaulted) {
      continue;
    }
    Generator g(seed);
    const std::size_t onset = 500 + static_cast<std::size_t>(g.random() * 2000.0);
    const std::size_t end = onset + kHorizon;
    std::vector<Episode> eps;
    std::size_t cell = 0;
    const auto & specs = phm_bench::fault_specs();
    for (std::size_t f = 0; f < specs.size(); ++f) {
      if (specs[f].exact_hold || specs[f].synthetic_only) {
        continue;
      }
      for (double v : specs[f].severities) {
        phm_bench::RobotRecording bad;
        bad.session = r.session;
        bad.x = r.x.slice_rows(0, end);
        bad.gravity = r.gravity.slice_rows(0, end);
        bad.cmd = r.cmd.slice_rows(0, end);
        bad.action = r.action.slice_rows(0, end);
        if (phm_explore::inject(bad.x, {specs[f].name, v, onset, end, 7919ull * (f + 1) + seed})) {
          const auto h = bank.run(phm_bench::to_stream(bad, policy));
          Episode e;
          e.cell = cell;
          e.peak[0] = static_cast<float>(largest(h[all].score, onset, end));
          e.peak[1] = static_cast<float>(largest(h[base].score, onset, end));
          e.twin[0] = static_cast<float>(largest(clean[all].score, onset - 1, end));
          e.twin[1] = static_cast<float>(largest(clean[base].score, onset - 1, end));
          for (std::size_t t = onset - 1; t < end; ++t) {
            e.existing = e.existing || (t >= onset && h[existing].alarm[t] != 0);
            e.existing_twin = e.existing_twin || clean[existing].alarm[t] != 0;
          }
          eps.push_back(e);
        }
        ++cell;
      }
    }
    w.faults.push_back(std::move(eps));
  }
  return w;
}

int events_at(const Scored & s, double log2_limit)
{
  const int g = static_cast<int>(std::lround((log2_limit - kLow) / kStep));
  return s.events[static_cast<std::size_t>(std::max(0, std::min(kGrid - 1, g)))];
}

// Mean over fault cells, detector `d` or the existing ones; `effect` is the
// log2 score multiplier of each faulted recording.
double detection(
  const World & w, std::size_t d, double limit, const std::function<double(std::size_t)> & effect)
{
  std::array<double, 60> hit{};
  std::array<double, 60> n{};
  for (std::size_t i = 0; i < w.faults.size(); ++i) {
    const double l = limit - effect(i);
    for (const auto & e : w.faults[i]) {
      n[e.cell] += 1.0;
      hit[e.cell] += (e.peak[d] > l || e.existing) && !(e.twin[d] > l || e.existing_twin) ? 1.0 : 0.0;
    }
  }
  double s = 0.0;
  double cells = 0.0;
  for (std::size_t c = 0; c < n.size(); ++c) {
    if (n[c] > 0.0) {
      s += hit[c] / n[c];
      cells += 1.0;
    }
  }
  return s / cells;
}

std::vector<std::size_t> sample(Generator & g, std::size_t from, std::size_t n)
{
  std::vector<std::size_t> v(from);
  for (std::size_t i = 0; i < from; ++i) {
    v[i] = i;
  }
  for (std::size_t i = 0; i < n; ++i) {
    std::swap(v[i], v[i + std::min(from - i - 1, static_cast<std::size_t>(g.random() * static_cast<double>(from - i)))]);
  }
  v.resize(n);
  return v;
}

double no_effect(std::size_t) {return 0.0;}

struct Bounds
{
  double value;
  double lo;
  double hi;
};
Bounds over_worlds(const std::vector<double> & v)
{
  Generator g(9);
  std::vector<double> draws;
  double mean = 0.0;
  for (double x : v) {
    mean += x / static_cast<double>(v.size());
  }
  for (int b = 0; b < 2000; ++b) {
    double s = 0.0;
    for (std::size_t i = 0; i < v.size(); ++i) {
      s += v[std::min(v.size() - 1, static_cast<std::size_t>(g.random() * static_cast<double>(v.size())))];
    }
    draws.push_back(s / static_cast<double>(v.size()));
  }
  return {mean, quantile(draws, 0.025), quantile(draws, 0.975)};
}
std::string text(const Bounds & b, int digits)
{
  return fixed(b.value, digits) + "," + fixed(b.lo, digits) + "," + fixed(b.hi, digits);
}

void learning_curve(const std::vector<World> & worlds, Tables * out)
{
  const double p6 = alarm_probability(6.0, 59.0);
  const double p12 = alarm_probability(12.0, 59.0);
  std::ostringstream o;
  o << "data,walks_setting_limit,alarm_probability,lo,hi,one_over_n_plus_1,p10_over_calibrations,"
    "p90_over_calibrations,calibrations_within_6_per_hour,calibrations_within_12_per_hour,"
    "events_per_hour_with_existing,lo,hi,detection,lo,hi,comparator_detection,lo,hi\n";
  std::ostringstream le;
  le << "data,recording_s,walks_setting_limit,minutes_setting_limit,alarm_probability,lo,hi,"
    "alarmed_recordings_per_hour\n";
  for (std::size_t n : {1, 2, 3, 5, 8, 12, 20, 31, 50, 80}) {
    std::vector<double> p;
    std::vector<double> spread;
    std::vector<double> ev;
    std::array<std::vector<double>, 2> det;
    std::array<std::vector<double>, 4> by_length;
    double within6 = 0.0;
    double within12 = 0.0;
    for (std::size_t w = 0; w < worlds.size(); ++w) {
      const World & x = worlds[w];
      Generator g(100 * n + w);
      double wp = 0.0;
      double we = 0.0;
      std::array<double, 2> wd{};
      std::array<double, 4> wl{};
      const int rounds = 200;
      for (int k = 0; k < rounds; ++k) {
        const auto pick = sample(g, kLimit, n);
        std::array<double, 4> limit;
        limit.fill(-1e9);
        double base = -1e9;
        std::vector<bool> used(kLimit, false);
        for (std::size_t i : pick) {
          used[i] = true;
          for (std::size_t l = 0; l < 4; ++l) {
            limit[l] = std::max(limit[l], x.limit[i].top[l]);
          }
          base = std::max(base, x.limit[i].base);
        }
        std::array<double, 4> hit{};
        double tested = 0.0;
        const auto judge = [&](const Scored & s) {
            tested += 1.0;
            for (std::size_t l = 0; l < 4; ++l) {
              hit[l] += s.top[l] > limit[l] ? 1.0 : 0.0;
            }
          };
        for (std::size_t i = 0; i < kLimit; ++i) {
          if (!used[i]) {
            judge(x.limit[i]);
          }
        }
        for (const auto & s : x.test) {
          judge(s);
          we += events_at(s, limit[3]) / (static_cast<double>(kTest) * 59.0 / 3600.0) / rounds;
        }
        const double share = hit[3] / tested;
        spread.push_back(share);
        within6 += share <= p6 ? 1.0 : 0.0;
        within12 += share <= p12 ? 1.0 : 0.0;
        wp += share / rounds;
        for (std::size_t l = 0; l < 4; ++l) {
          wl[l] += hit[l] / tested / rounds;
        }
        wd[0] += detection(x, 0, limit[3], no_effect) / rounds;
        wd[1] += detection(x, 1, base, no_effect) / rounds;
      }
      p.push_back(wp);
      ev.push_back(we);
      det[0].push_back(wd[0]);
      det[1].push_back(wd[1]);
      for (std::size_t l = 0; l < 4; ++l) {
        by_length[l].push_back(wl[l]);
      }
    }
    const double total = static_cast<double>(spread.size());
    o << "synthetic," << n << ',' << text(over_worlds(p), 3) << ',' <<
      fixed(1.0 / (static_cast<double>(n) + 1.0), 3) << ',' << fixed(quantile(spread, 0.1), 3) << ',' <<
      fixed(quantile(spread, 0.9), 3) << ',' << fixed(within6 / total, 2) << ',' <<
      fixed(within12 / total, 2) << ',' << text(over_worlds(ev), 1) << ',' <<
      text(over_worlds(det[0]), 3) << ',' << text(over_worlds(det[1]), 3) << '\n';
    for (std::size_t l = 0; l < 4; ++l) {
      const double s = static_cast<double>(kLengths[l]) * 0.02;
      const Bounds b = over_worlds(by_length[l]);
      le << "synthetic," << fixed(s, 0) << ',' << n << ',' << fixed(s * static_cast<double>(n) / 60.0, 1) <<
        ',' << text(b, 3) << ',' << fixed(b.value * 3600.0 / (s - 1.0), 1) << '\n';
    }
  }
  (*out)["synthetic_learning_curve.csv"] = o.str();
  (*out)["synthetic_recording_length.csv"] = le.str();
}

// Max-of-n against mean + k sd (95 percent normal tolerance factor) for log
// maxima of different tail shape, all standardized.
void tails(const std::vector<World> & worlds, Tables * out)
{
  std::vector<double> empirical;
  for (const auto & w : worlds) {
    double m = 0.0;
    double s = 0.0;
    for (const auto & r : w.limit) {
      m += r.top[3] / kLimit;
    }
    for (const auto & r : w.limit) {
      s += (r.top[3] - m) * (r.top[3] - m) / (kLimit - 1);
    }
    for (const auto & r : w.limit) {
      empirical.push_back((r.top[3] - m) / std::sqrt(s));
    }
  }
  std::sort(empirical.begin(), empirical.end());
  const double euler = 0.5772156649015329;
  const double xi = 0.2;
  const double g1 = std::tgamma(1.0 - xi);
  const double g2 = std::tgamma(1.0 - 2.0 * xi);
  struct Shape
  {
    const char * name;
    std::function<double(double)> at;  // quantile function
  };
  const std::vector<Shape> shapes = {
    {"normal", [](double u) {return normal_quantile(u);}},
    {"gumbel", [&](double u) {
        return (-std::log(-std::log(u)) - euler) / (3.141592653589793 / std::sqrt(6.0));
      }},
    {"gev_0.2", [&](double u) {
        return ((std::pow(-std::log(u), -xi) - g1) / xi) / (std::sqrt(g2 - g1 * g1) / xi);
      }},
    {"synthetic_maxima", [&](double u) {return quantile(empirical, u);}}};
  std::ostringstream o;
  o << "log_maxima,events_per_hour,rule,walks,confidence,mean_alarm_probability,"
    "mean_limit_above_true_quantile_sd\n";
  const std::vector<std::size_t> sizes = {3, 5, 8, 12, 20, 31, 50};
  constexpr int kRounds = 20000;
  std::map<std::string, std::size_t> smallest;
  for (const auto & shape : shapes) {
    // A table of the quantile function keeps the simulation cheap.
    std::vector<double> table;
    for (int i = 0; i < 20000; ++i) {
      table.push_back(shape.at((i + 0.5) / 20000.0));
    }
    for (double rate : {6.0, 12.0}) {
      const double p = alarm_probability(rate, 59.0);
      const double truth = quantile(table, 1.0 - p);
      for (std::size_t n : sizes) {
        Generator gn(3 * n);
        std::vector<double> pivot;
        for (int k = 0; k < kRounds; ++k) {
          double m = 0.0;
          double s = 0.0;
          std::vector<double> z(n);
          for (double & v : z) {
            v = gn.standard_normal();
            m += v / static_cast<double>(n);
          }
          for (double v : z) {
            s += (v - m) * (v - m) / (static_cast<double>(n) - 1.0);
          }
          pivot.push_back((normal_quantile(1.0 - p) - m) / std::sqrt(s));
        }
        const double factor = quantile(pivot, 0.95);
        Generator g(5 * n + 1);
        std::array<double, 2> ok{};
        std::array<double, 2> alarm{};
        std::array<double, 2> height{};
        for (int k = 0; k < kRounds; ++k) {
          double m = 0.0;
          double s = 0.0;
          double top = -1e9;
          std::vector<double> z(n);
          for (double & v : z) {
            v = table[std::min<std::size_t>(19999, static_cast<std::size_t>(g.random() * 20000.0))];
            m += v / static_cast<double>(n);
            top = std::max(top, v);
          }
          for (double v : z) {
            s += (v - m) * (v - m) / (static_cast<double>(n) - 1.0);
          }
          const std::array<double, 2> limit = {top, m + factor * std::sqrt(s)};
          for (std::size_t r = 0; r < 2; ++r) {
            const double above = static_cast<double>(
              table.end() - std::upper_bound(table.begin(), table.end(), limit[r])) / 20000.0;
            ok[r] += above <= p ? 1.0 / kRounds : 0.0;
            alarm[r] += above / kRounds;
            height[r] += (limit[r] - truth) / kRounds;
          }
        }
        for (std::size_t r = 0; r < 2; ++r) {
          o << shape.name << ',' << fixed(rate, 0) << ',' << (r == 0 ? "largest" : "mean_plus_k_sd") <<
            ',' << n << ',' << fixed(ok[r], 3) << ',' << fixed(alarm[r], 3) << ',' <<
            fixed(height[r], 2) << '\n';
        }
      }
    }
  }
  (*out)["tail_shape.csv"] = o.str();
}

struct Layout
{
  const char * name;
  std::vector<std::size_t> limit_cycles;
  double extra_minutes_per_day;  // over the frozen layout
};
struct Effect
{
  std::string kind;  // none, scale, location
  double size;
};

void stage_one(const std::vector<World> & worlds, std::size_t stages, int threads, Tables * out)
{
  const std::vector<Layout> layouts = {
    {"frozen: one cycle of 12", {12}, 0.0},
    {"B: three cycles of 4", {4, 4, 4}, 10.0},
    {"C: six cycles of 4", {4, 4, 4, 4, 4, 4}, 12 * 4.9 + 25.0},
    {"D: eight cycles of 4", {4, 4, 4, 4, 4, 4, 4, 4}, 20 * 4.9 + 35.0}};
  const std::vector<Effect> effects = {
    {"none", 0.0}, {"scale", 0.25}, {"scale", 0.5}, {"scale", 1.0}, {"location", 0.25},
    {"location", 0.5}, {"location", 1.0}};
  const std::vector<double> cycle_sd = {0.0, 0.25, 0.5, 1.0};
  struct Result
  {
    std::vector<int> events;
    std::vector<int> alarmed;
    std::vector<double> contrast;
    double loud = 0.0;
    double keep_alarms = 0.0;
    double detection_lost = 0.0;
    double stop = 0.0;
  };
  std::vector<Result> results(layouts.size() * effects.size() * cycle_sd.size());
  const auto at = [&](std::size_t l, std::size_t e, std::size_t c) {
      return (l * effects.size() + e) * cycle_sd.size() + c;
    };
  constexpr std::size_t kDetectionStages = 1000;
  phm_explore::parallel_for(
    results.size(), threads, [&](std::size_t job) {
      const Layout & layout = layouts[job / (effects.size() * cycle_sd.size())];
      const Effect & effect = effects[job / cycle_sd.size() % effects.size()];
      const double sd = cycle_sd[job % cycle_sd.size()];
      Result & r = results[job];
      Generator g(4000 + job % (effects.size() * cycle_sd.size()));  // paired over layouts
      const auto pick = [&](std::size_t n) {
          return std::min(n - 1, static_cast<std::size_t>(g.random() * static_cast<double>(n)));
        };
      std::vector<phm_explore::JanuaryPair> pairs;
      double lost = 0.0;
      double stop_alarms = 0.0;
      for (std::size_t s = 0; s < stages; ++s) {
        struct Day
        {
          const World * world;
          double day;
          std::array<double, 2> fit_cycles;
          std::vector<double> limit_cycles;
        };
        std::array<Day, 2> day;
        for (auto & d : day) {
          d.world = &worlds[pick(worlds.size())];
          d.day = effect.kind == "scale" ? effect.size * g.standard_normal() : 0.0;
          for (double & c : d.fit_cycles) {
            c = sd * g.standard_normal();
          }
          for (std::size_t c = 0; c < layout.limit_cycles.size(); ++c) {
            d.limit_cycles.push_back(sd * g.standard_normal());
          }
        }
        phm_explore::JanuaryPair pair;
        double within = 0.0;
        double cross = 0.0;
        std::array<double, 2> found{};
        for (std::size_t k = 0; k < 2; ++k) {
          const Day & a = day[k];      // calibrates
          const Day & b = day[1 - k];  // tested
          std::vector<double> cycle_top;
          std::vector<double> cycle_base;
          std::vector<std::vector<double>> scores;
          std::size_t total = 0;
          for (std::size_t n : layout.limit_cycles) {
            total += n;
          }
          const auto recs = sample(g, kLimit, total);
          std::size_t used = 0;
          for (std::size_t c = 0; c < layout.limit_cycles.size(); ++c) {
            scores.emplace_back();
            double base = -1e9;
            for (std::size_t i = 0; i < layout.limit_cycles[c]; ++i, ++used) {
              scores.back().push_back(a.world->limit[recs[used]].top[3] + a.limit_cycles[c] + a.day);
              base = std::max(base, a.world->limit[recs[used]].base + a.limit_cycles[c] + a.day);
            }
            cycle_top.push_back(*std::max_element(scores.back().begin(), scores.back().end()));
            cycle_base.push_back(base);
          }
          const double limit = *std::max_element(cycle_top.begin(), cycle_top.end());
          const double base = *std::max_element(cycle_base.begin(), cycle_base.end());
          // The 20 test recordings of the other day: 4 and 4 of the fitting
          // cycles, then the first 12 of its limit recordings.
          const double shift = b.day + (effect.kind == "location" ? effect.size : 0.0);
          const auto effect_of = [&](std::size_t i) {
              if (i < 8) {
                return b.fit_cycles[i / 4] + shift;
              }
              return b.limit_cycles[layout.limit_cycles.size() == 1 ? 0 : (i - 8) / 4] + shift;
            };
          const auto test = sample(g, kTest, 20);
          for (std::size_t i = 0; i < 20; ++i) {
            const Scored & t = a.world->test[test[i]];
            const int e = events_at(t, limit - effect_of(i));
            pair.candidate[k] += e;
            pair.alarmed[k] += e > 0 ? 1 : 0;
          }
          for (std::size_t c = 0; layout.limit_cycles.size() > 1 && c < cycle_top.size(); ++c) {
            double rest = -1e9;
            for (std::size_t o = 0; o < cycle_top.size(); ++o) {
              rest = o == c ? rest : std::max(rest, cycle_top[o]);
            }
            const double parts = 2.0 * static_cast<double>(cycle_top.size());
            for (double v : scores[c]) {
              within += (v > rest ? 1.0 : 0.0) / static_cast<double>(scores[c].size()) / parts;
            }
            for (std::size_t i = 0; i < 20; ++i) {
              cross += (a.world->test[test[i]].top[3] + effect_of(i) > rest ? 1.0 : 0.0) / 20.0 / parts;
            }
          }
          if (s < kDetectionStages) {
            const auto spread = [&](std::size_t i) {return effect_of(2 * i);};
            found[0] += detection(*a.world, 0, limit, spread);
            found[1] += detection(*a.world, 1, base, spread);
          }
        }
        const int events = pair.candidate[0] + pair.candidate[1];
        r.events.push_back(events);
        r.alarmed.push_back(pair.alarmed[0] + pair.alarmed[1]);
        r.contrast.push_back(cross - within);
        stop_alarms += events >= 16 ? 1.0 : 0.0;
        if (s < kDetectionStages) {
          const bool no_gain = !(found[0] > found[1]);
          lost += no_gain ? 1.0 / kDetectionStages : 0.0;
          r.stop += no_gain || events >= 16 ? 1.0 / kDetectionStages : 0.0;
        }
        pair.gain = 1.0;  // false-alarm part only
        pairs.push_back(pair);
        if (pairs.size() == 5) {
          r.keep_alarms += phm_explore::january_decision(pairs).alarms_ok ? 5.0 / static_cast<double>(stages) : 0.0;
          pairs.clear();
        }
      }
      r.loud = stop_alarms / static_cast<double>(stages);
      r.detection_lost = lost;
    });

  std::ostringstream o;
  o << "layout,day_effect,day_size_log2,cycle_sd_log2,stop_probability,stop_on_false_alarms,"
    "detection_not_higher,mean_events,p90_events,false_alarms_per_hour,"
    "false_alarm_part_of_keep_met_in_5_pairs\n";
  std::ostringstream t;
  t << "layout,statistic,critical_value,day_effect,day_size_log2,power_cycle_sd_0,power_cycle_sd_0.25,"
    "power_cycle_sd_0.5,power_cycle_sd_1,lowest\n";
  std::ostringstream m;
  m << "layout,limit_walks,limit_cycles,extra_minutes_per_day,extra_hours_per_pair\n";
  for (std::size_t l = 0; l < layouts.size(); ++l) {
    std::size_t total = 0;
    for (std::size_t n : layouts[l].limit_cycles) {
      total += n;
    }
    m << layouts[l].name << ',' << total << ',' << layouts[l].limit_cycles.size() << ',' <<
      fixed(layouts[l].extra_minutes_per_day, 0) << ',' <<
      fixed(layouts[l].extra_minutes_per_day / 30.0, 1) << '\n';
    for (std::size_t e = 0; e < effects.size(); ++e) {
      for (std::size_t c = 0; c < cycle_sd.size(); ++c) {
        const Result & r = results[at(l, e, c)];
        const std::vector<double> v(r.events.begin(), r.events.end());
        double mean = 0.0;
        for (double x : v) {
          mean += x / static_cast<double>(v.size());
        }
        o << layouts[l].name << ',' << effects[e].kind << ',' << fixed(effects[e].size, 2) << ',' <<
          fixed(cycle_sd[c], 2) << ',' << fixed(r.stop, 3) << ',' << fixed(r.loud, 3) << ',' <<
          fixed(r.detection_lost, 3) << ',' << fixed(mean, 1) << ',' << fixed(quantile(v, 0.9), 0) << ',' <<
          fixed(mean / (40.0 * 59.0 / 3600.0), 1) << ',' << fixed(r.keep_alarms, 2) << '\n';
      }
    }
    // Level 0.05 whatever the cycle sd is: the critical value of the worst null.
    for (const bool control : {false, true}) {
      if (control && layouts[l].limit_cycles.size() == 1) {
        continue;  // one limit cycle leaves nothing to compare within the day
      }
      const auto values = [&](std::size_t e, std::size_t c) {
          const Result & r = results[at(l, e, c)];
          return control ? r.contrast : std::vector<double>(r.alarmed.begin(), r.alarmed.end());
        };
      double critical = -1.0;
      for (std::size_t c = 0; c < cycle_sd.size(); ++c) {
        critical = std::max(critical, quantile(values(0, c), 0.95));
      }
      for (std::size_t e = 0; e < effects.size(); ++e) {
        t << layouts[l].name << ',' <<
          (control ? "alarm share across days minus within the day" : "alarmed recordings of 40") << ',' <<
          fixed(critical, 3) << ',' << effects[e].kind << ',' << fixed(effects[e].size, 2);
        double lowest = 1.0;
        for (std::size_t c = 0; c < cycle_sd.size(); ++c) {
          const auto v = values(e, c);
          const double power = static_cast<double>(
            std::count_if(v.begin(), v.end(), [&](double x) {return x > critical + 1e-12;})) /
            static_cast<double>(v.size());
          lowest = std::min(lowest, power);
          t << ',' << fixed(power, 2);
        }
        t << ',' << fixed(lowest, 2) << '\n';
      }
    }
  }
  (*out)["stage1_stop.csv"] = o.str();
  (*out)["stage1_day_or_cycle.csv"] = t.str();
  (*out)["stage1_layouts.csv"] = m.str();
}

}  // namespace

Tables synthetic(std::size_t count, std::size_t stages, int threads)
{
  std::vector<World> worlds(count);
  phm_explore::parallel_for(
    count, threads, [&](std::size_t i) {worlds[i] = make_world(600000000ull + 1000ull * i);});
  Tables out;
  learning_curve(worlds, &out);
  tails(worlds, &out);
  stage_one(worlds, stages, threads, &out);
  // What one unit of the effects means.
  std::vector<double> sd;
  double per_alarm = 0.0;
  double existing = 0.0;
  double alarmed = 0.0;
  for (const auto & w : worlds) {
    double m = 0.0;
    double s = 0.0;
    double top = -1e9;
    for (const auto & r : w.limit) {
      m += r.top[3] / kLimit;
      existing += r.existing;
    }
    for (std::size_t i = 0; i < kLimit; ++i) {
      const double x = w.limit[i].top[3];
      s += (x - m) * (x - m) / (kLimit - 1);
      top = i < 12 ? std::max(top, x) : top;
    }
    sd.push_back(std::sqrt(s));
    for (const auto & r : w.test) {
      existing += r.existing;
      const int e = events_at(r, top);
      per_alarm += e;
      alarmed += e > 0 ? 1.0 : 0.0;
    }
  }
  std::ostringstream b;
  b << "quantity,value\nworlds," << count << "\nsd_of_log2_recording_maximum_median," <<
    fixed(quantile(sd, 0.5), 3) << "\nsd_of_log2_recording_maximum_largest_world," <<
    fixed(quantile(sd, 1.0), 3) << "\nevents_per_alarmed_recording_limit_from_12," <<
    fixed(per_alarm / alarmed, 2) << "\nexisting_detectors_events_per_hour," <<
    fixed(existing / (static_cast<double>(count * (kLimit + kTest)) * 59.0 / 3600.0), 2) << '\n';
  out["synthetic_bank.csv"] = b.str();
  return out;
}

}  // namespace phm_sample_size
