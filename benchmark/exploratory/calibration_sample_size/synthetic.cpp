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
#include "bank.hpp"
#include "designs.hpp"
#include "sample_size.hpp"

namespace phm_sample_size
{

using phm_core::StreamRecording;
using phm_core::fmt::fixed;
using phm_core::numpy_random::Generator;
using phm_core::quantile;

namespace
{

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

void stage_one(
  const std::vector<World> & worlds, std::size_t stages, int threads, bool silent, Tables * out)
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
            const int e = events_at(t, limit - effect_of(i), silent);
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
            found[0] += detection(*a.world, 0, limit, spread, silent);
            found[1] += detection(*a.world, 1, base, spread, silent);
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
  const std::string suffix = silent ? "_existing_silent.csv" : ".csv";
  (*out)["stage1_stop" + suffix] = o.str();
  (*out)["stage1_day_or_cycle" + suffix] = t.str();
  (*out)["stage1_layouts.csv"] = m.str();
}

// How often five pairs meet both false-alarm limits of "keep", for the layouts
// above and the options added after review.
struct Option
{
  const char * name;
  std::vector<std::size_t> limit_cycles;
  bool longer;                // 120 s limit walks
  int pooled;                 // 0 no, 1 largest of 108, 2 the 101st
  double extra_minutes_per_day;
};

struct Case
{
  double cycle_sd;
  double day_sd;
};

double keep_share(
  const std::vector<World> & worlds, const std::vector<std::size_t> & use, const Option & o,
  const Case & c, bool silent, std::size_t campaigns, uint64_t seed)
{
  Generator g(seed);
  const auto world = [&]() {
      return use[std::min(
                 use.size() - 1, static_cast<std::size_t>(g.random() * static_cast<double>(use.size())))];
    };
  struct Day
  {
    std::size_t world;
    double day;
    std::array<double, 5> test;       // effect of recordings 4 by 4
    std::vector<double> limit;
  };
  const auto draw_day = [&](std::size_t w) {
      Day d{w, c.day_sd * g.standard_normal(), {}, {}};
      d.test[0] = c.cycle_sd * g.standard_normal();
      d.test[1] = c.cycle_sd * g.standard_normal();
      for (std::size_t k = 0; k < o.limit_cycles.size(); ++k) {
        d.limit.push_back(c.cycle_sd * g.standard_normal());
      }
      for (std::size_t k = 0; k < 3; ++k) {
        d.test[2 + k] = d.limit[o.limit_cycles.size() == 1 ? 0 : k];
      }
      return d;
    };
  double met = 0.0;
  for (std::size_t n = 0; n < campaigns; ++n) {
    std::vector<phm_explore::JanuaryPair> pairs(5);
    if (o.pooled != 0) {
      const std::size_t w = world();
      const auto recs = sample(g, kCampaign, kCampaign);  // 20 a day: 8, then the 12 limit walks
      std::vector<Day> days;
      for (std::size_t d = 0; d < 10; ++d) {
        days.push_back(draw_day(w));
      }
      const auto score = [&](std::size_t d, std::size_t i) {
          return worlds[w].campaign[recs[20 * d + i]].top[3] + days[d].day + days[d].test[i / 4];
        };
      for (std::size_t d = 0; d < 10; ++d) {
        std::vector<double> v;
        for (std::size_t other = 0; other < 10; ++other) {
          for (std::size_t i = 8; other != d && i < 20; ++i) {
            v.push_back(score(other, i));
          }
        }
        std::sort(v.begin(), v.end());
        const double limit = v[o.pooled == 1 ? 107 : 100];
        for (std::size_t i = 0; i < 20; ++i) {
          pairs[d / 2].candidate[d % 2] += events_at(
            worlds[w].campaign[recs[20 * d + i]], limit - days[d].day - days[d].test[i / 4], silent);
        }
      }
    } else {
      for (auto & pair : pairs) {
        const std::array<Day, 2> day = {draw_day(world()), draw_day(world())};
        for (std::size_t k = 0; k < 2; ++k) {
          const World & w = worlds[day[k].world];
          const auto & pool = o.longer ? w.longer : w.limit;
          std::size_t total = 0;
          for (std::size_t m : o.limit_cycles) {
            total += m;
          }
          const auto recs = sample(g, pool.size(), total);
          double limit = -1e9;
          std::size_t used = 0;
          for (std::size_t m = 0; m < o.limit_cycles.size(); ++m) {
            for (std::size_t i = 0; i < o.limit_cycles[m]; ++i, ++used) {
              limit = std::max(limit, pool[recs[used]].top[3] + day[k].limit[m] + day[k].day);
            }
          }
          const auto test = sample(g, kTest, 20);
          for (std::size_t i = 0; i < 20; ++i) {
            pair.candidate[k] += events_at(
              w.test[test[i]], limit - day[1 - k].day - day[1 - k].test[i / 4], silent);
          }
        }
      }
    }
    met += phm_explore::january_decision(pairs).alarms_ok ? 1.0 / static_cast<double>(campaigns) : 0.0;
  }
  return met;
}

// Mean detection without effects, candidate and comparator.
std::array<Bounds, 2> option_detection(const std::vector<World> & worlds, const Option & o, bool silent)
{
  std::array<std::vector<double>, 2> by_world;
  for (std::size_t w = 0; w < worlds.size(); ++w) {
    Generator g(800 + w);
    const World & x = worlds[w];
    const auto & pool = o.pooled != 0 ? x.campaign : o.longer ? x.longer : x.limit;
    std::size_t total = 0;
    for (std::size_t m : o.limit_cycles) {
      total += m;
    }
    total = o.pooled != 0 ? 108 : total;
    const std::size_t rank = o.pooled == 2 ? 101 : total;
    std::array<double, 2> sum{};
    constexpr int kRounds = 200;
    for (int k = 0; k < kRounds; ++k) {
      std::vector<double> all;
      std::vector<double> base;
      for (std::size_t i : sample(g, pool.size(), total)) {
        all.push_back(pool[i].top[3]);
        base.push_back(pool[i].base);
      }
      std::sort(all.begin(), all.end());
      std::sort(base.begin(), base.end());
      sum[0] += detection(x, 0, all[rank - 1], no_effect, silent) / kRounds;
      sum[1] += detection(x, 1, base[rank - 1], no_effect, silent) / kRounds;
    }
    by_world[0].push_back(sum[0]);
    by_world[1].push_back(sum[1]);
  }
  return {over_worlds(by_world[0]), over_worlds(by_world[1])};
}

// The frozen rule judged by what January counts: events per hour.
void event_rate(const std::vector<World> & worlds, Tables * out)
{
  constexpr int kRounds = 200;
  std::ostringstream o;
  o << "data,existing_detectors,walks_setting_limit,events_per_hour,lo,hi,calibrations_at_most_6,lo,hi,"
    "calibrations_at_most_12,lo,hi,both_january_limits_met,lo,hi,events_per_alarmed_recording\n";
  for (const bool silent : {true, false}) {
    for (std::size_t n : {1, 2, 3, 5, 8, 12, 16, 20, 24, 31, 38, 53, 80}) {
      std::vector<double> rate(worlds.size());
      std::vector<double> six(worlds.size());
      std::vector<double> twelve(worlds.size());
      double events = 0.0;
      double alarmed = 0.0;
      std::vector<std::vector<double>> limits(worlds.size());
      for (std::size_t w = 0; w < worlds.size(); ++w) {
        Generator g(7000 + 100 * n + w);
        for (int k = 0; k < kRounds; ++k) {
          double limit = -1e9;
          for (std::size_t i : sample(g, kLimit, n)) {
            limit = std::max(limit, worlds[w].limit[i].top[3]);
          }
          limits[w].push_back(limit);
          double count = 0.0;
          for (const auto * set : {&worlds[w].test, &worlds[w].campaign}) {
            for (const auto & r : *set) {
              const int e = events_at(r, limit, silent);
              count += e;
              alarmed += e > 0 ? 1.0 : 0.0;
            }
          }
          events += count;
          const double hourly = count / (static_cast<double>(kTest + kCampaign) * 59.0 / 3600.0);
          rate[w] += hourly / kRounds;
          six[w] += hourly <= 6.0 ? 1.0 / kRounds : 0.0;
          twelve[w] += hourly <= 12.0 ? 1.0 / kRounds : 0.0;
        }
      }
      // Ten independent transfers, each from its own world and calibration.
      const auto met = [&](const std::vector<std::size_t> & use, int campaigns, uint64_t seed) {
          Generator g(seed);
          const auto pick = [&g](std::size_t k) {
              return std::min(k - 1, static_cast<std::size_t>(g.random() * static_cast<double>(k)));
            };
          double share = 0.0;
          for (int c = 0; c < campaigns; ++c) {
            std::vector<phm_explore::JanuaryPair> pairs(5);
            for (std::size_t t = 0; t < 10; ++t) {
              const std::size_t w = use[pick(use.size())];
              const double limit = limits[w][pick(kRounds)];
              for (std::size_t i : sample(g, kCampaign, 20)) {
                pairs[t / 2].candidate[t % 2] += events_at(worlds[w].campaign[i], limit, silent);
              }
            }
            share += phm_explore::january_decision(pairs).alarms_ok ? 1.0 / campaigns : 0.0;
          }
          return share;
        };
      std::vector<std::size_t> every(worlds.size());
      for (std::size_t i = 0; i < every.size(); ++i) {
        every[i] = i;
      }
      std::vector<double> boot;
      Generator g(42);
      for (uint64_t b = 0; b < 200; ++b) {
        auto use = every;
        for (auto & x : use) {
          x = std::min(
            every.size() - 1,
            static_cast<std::size_t>(g.random() * static_cast<double>(every.size())));
        }
        boot.push_back(met(use, 300, 100 + b));
      }
      o << "synthetic," << (silent ? "silent" : "included") << ',' << n << ',' <<
        text(over_worlds(rate), 1) << ',' << text(over_worlds(six), 2) << ',' <<
        text(over_worlds(twelve), 2) << ',' << fixed(met(every, 4000, 99), 2) << ',' <<
        fixed(quantile(boot, 0.025), 2) << ',' << fixed(quantile(boot, 0.975), 2) << ',' <<
        fixed(events / alarmed, 2) << '\n';
    }
  }
  (*out)["synthetic_event_rate.csv"] = o.str();

  double standing = 0.0;
  double setting = 0.0;
  double sets = 0.0;
  for (const auto & w : worlds) {
    for (std::size_t i = 0; i < kCampaign; ++i) {
      standing += w.campaign[i].standing ? 1.0 : 0.0;
    }
    for (std::size_t first = 0; first + 12 <= kCampaign; first += 12) {
      const auto top = std::max_element(
        w.campaign.begin() + static_cast<std::ptrdiff_t>(first),
        w.campaign.begin() + static_cast<std::ptrdiff_t>(first + 12),
        [](const Scored & a, const Scored & b) {return a.top[3] < b.top[3];});
      setting += top->standing ? 1.0 : 0.0;
      sets += 1.0;
    }
  }
  std::ostringstream s;
  s << "data,quantity,share\nsynthetic,largest score of a recording falls in standing," <<
    fixed(standing / static_cast<double>(worlds.size() * kCampaign), 2) <<
    "\nsynthetic,limit from 12 recordings is set while standing," << fixed(setting / sets, 2) << '\n';
  (*out)["synthetic_standing_share.csv"] = s.str();
}

void options(const std::vector<World> & worlds, std::size_t campaigns, int threads, Tables * out)
{
  const std::vector<Option> all = {
    {"frozen", {12}, false, 0, 0.0},
    {"B", {4, 4, 4}, false, 0, 10.0},
    {"C", {4, 4, 4, 4, 4, 4}, false, 0, 12 * 4.9 + 25.0},
    {"D", {4, 4, 4, 4, 4, 4, 4, 4}, false, 0, 20 * 4.9 + 35.0},
    {"B120", {4, 4, 4}, true, 0, 10.0 + 12.0},
    {"frozen + pooled days, largest", {12}, false, 1, 0.0},
    {"B + pooled days, largest", {4, 4, 4}, false, 1, 10.0},
    {"B + pooled days, level 1/13", {4, 4, 4}, false, 2, 10.0}};
  const std::vector<Case> cases = {{0.0, 0.0}, {0.25, 0.0}, {0.5, 0.0}, {0.0, 0.25}};
  std::vector<std::string> rows(all.size() * cases.size() * 2);
  std::vector<std::size_t> every(worlds.size());
  for (std::size_t i = 0; i < every.size(); ++i) {
    every[i] = i;
  }
  phm_explore::parallel_for(
    rows.size(), threads, [&](std::size_t job) {
      const Option & o = all[job / (2 * cases.size())];
      const Case & c = cases[job / 2 % cases.size()];
      const bool silent = job % 2 == 1;
      const double value = keep_share(worlds, every, o, c, silent, campaigns, 77 + job % 8);
      Generator g(41);
      std::vector<double> boot;
      for (uint64_t b = 0; b < 200; ++b) {
        std::vector<std::size_t> use(worlds.size());
        for (auto & w : use) {
          w = std::min(
            worlds.size() - 1,
            static_cast<std::size_t>(g.random() * static_cast<double>(worlds.size())));
        }
        boot.push_back(
          keep_share(worlds, use, o, c, silent, std::max<std::size_t>(1, campaigns / 10), 9000 + b));
      }
      const auto d = option_detection(worlds, o, silent);
      std::ostringstream r;
      r << "synthetic," << o.name << ',' << (silent ? "silent" : "included") << ',' <<
        fixed(c.cycle_sd, 2) << ',' << fixed(c.day_sd, 2) << ',' << fixed(value, 2) << ',' <<
        fixed(quantile(boot, 0.025), 2) << ',' << fixed(quantile(boot, 0.975), 2) << ',' <<
        text(d[0], 3) << ',' << fixed(d[1].value, 3) << ',' << fixed(o.extra_minutes_per_day, 0) << ',' <<
        fixed(o.extra_minutes_per_day / 30.0, 1) << '\n';
      rows[job] = r.str();
    });
  std::string s = "data,option,existing_detectors,cycle_sd_log2,day_scale_sd_log2,keep_alarm_limits_met,lo,hi,"
    "detection,lo,hi,comparator_detection,extra_minutes_per_day,extra_hours_per_pair\n";
  for (const auto & r : rows) {
    s += r;
  }
  (*out)["options_keep.csv"] = s;

  // Events per recording that alarms, with the limit from 12 walks.
  std::ostringstream e;
  e << "data,existing_detectors,events_per_alarmed_recording\n";
  for (const bool silent : {false, true}) {
    double events = 0.0;
    double alarmed = 0.0;
    for (std::size_t w = 0; w < worlds.size(); ++w) {
      Generator g(300 + w);
      for (int k = 0; k < 200; ++k) {
        double limit = -1e9;
        for (std::size_t i : sample(g, kLimit, 12)) {
          limit = std::max(limit, worlds[w].limit[i].top[3]);
        }
        for (const auto & t : worlds[w].test) {
          const int n = events_at(t, limit, silent);
          events += n;
          alarmed += n > 0 ? 1.0 : 0.0;
        }
      }
    }
    e << "synthetic," << (silent ? "silent" : "included") << ',' << fixed(events / alarmed, 2) << '\n';
  }
  (*out)["synthetic_events_per_alarm.csv"] = e.str();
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
  stage_one(worlds, stages, threads, false, &out);
  stage_one(worlds, stages, threads, true, &out);
  event_rate(worlds, &out);
  for (const auto & [name, table] : compare_designs(worlds, std::max<std::size_t>(1, stages / 5), threads)) {
    out[name] = table;
  }
  // Validation: development-shaped worlds, and the limit grid.
  std::vector<std::array<double, 3>> shape(std::max<std::size_t>(2, count * 5 / 3));
  phm_explore::parallel_for(
    shape.size(), threads, [&](std::size_t i) {
      uint64_t seed = 80000000ull + 100000ull * i;
      std::vector<phm_bench::RobotRecording> r;
      for (std::size_t s = 0; s < 8; ++s) {
        r.push_back(phm_explore::shaped_session(&seed, s % 2 == 1));
      }
      shape[i] = leave_one_session_out(r, 8);
    });
  std::ostringstream v;
  v << "data,quantity,worlds,lo,median,hi\n";
  const std::array<const char *, 3> quantity = {
    "walks_alarmed", "stands_alarmed", "events_per_alarmed_recording"};
  for (std::size_t q = 0; q < 3; ++q) {
    std::vector<double> x;
    for (const auto & w : shape) {
      x.push_back(w[q]);
    }
    v << "synthetic," << quantity[q] << ',' << x.size() << ',' << fixed(quantile(x, 0.025), 3) << ',' <<
      fixed(quantile(x, 0.5), 3) << ',' << fixed(quantile(x, 0.975), 3) << '\n';
  }
  int checked = 0;
  int differs = 0;
  for (const auto & w : worlds) {
    checked += w.grid_checked;
    differs += w.grid_differs;
  }
  v << "synthetic,recordings_where_the_limit_grid_changes_the_count," << count << ",," <<
    fixed(static_cast<double>(differs) / checked, 4) << ",\n";
  out["synthetic_shape.csv"] = v.str();
  options(worlds, std::max<std::size_t>(1, stages * 2 / 5), threads, &out);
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

Tables decompose(std::size_t count, std::size_t campaigns, int threads)
{
  std::vector<World> worlds(count);
  phm_explore::parallel_for(
    count, threads, [&](std::size_t i) {worlds[i] = make_world(600000000ull + 1000ull * i, true);});
  return decompose_rejection(worlds, campaigns, threads);
}

}  // namespace phm_sample_size
