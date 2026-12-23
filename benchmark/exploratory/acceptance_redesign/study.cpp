// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. The studies of PROTOCOL.md: why the registered rule rejects,
// the designs, and what happens if the simulator is wrong.
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "../calibration_transfer/parallel.hpp"
#include "calibration_transfer.hpp"
#include "designs.hpp"
#include "phm_core/format.hpp"
#include "phm_core/numerics.hpp"

namespace phm_redesign
{

using phm_core::fmt::fixed;
using phm_core::numpy_random::Generator;
using phm_core::quantile;
using phm_explore::parallel_for;

namespace
{

std::size_t pick(Generator & g, std::size_t n)
{
  return std::min(n - 1, static_cast<std::size_t>(g.random() * static_cast<double>(n)));
}

Worlds resample(const Worlds & w, Generator & g)
{
  Worlds out;
  for (std::size_t i = 0; i < w.size(); ++i) {
    out.push_back(w[pick(g, w.size())]);
  }
  return out;
}

double standard_error(double p, std::size_t n)
{
  return std::sqrt(p * (1.0 - p) / static_cast<double>(n));
}

// --- Part 1 -----------------------------------------------------------------
struct Removal
{
  const char * name;
  std::size_t threshold_recordings;  // 0: the exact nominal level of the world
  bool true_rate;                    // judged by the rate behind the count
  bool single_events;
  bool own_thresholds;               // one per test recording
};

struct Failures
{
  double lambda = 0.0;
  double keep = 0.0;
  std::array<double, 5> fails{};     // P, T, D, S, G
  std::array<double, 5> alone{};
  std::array<double, 5> without{};   // "keep" if this criterion did not exist
};

Failures registered_rule(
  const Worlds & worlds, const Removal & r, bool existing, std::size_t campaigns, uint64_t seed)
{
  Generator g(seed);
  const Curve mine = existing ? kCandidateOr : kCandidate;
  const Curve theirs = existing ? kSimpleOr : kSimple;
  const double per_transfer = 12.0 * kHoursPerTransfer;  // 3.93 events
  const auto limits = [&](const World & w, double * candidate, double * simple) {
      std::vector<double> top;
      std::vector<double> base;
      if (r.threshold_recordings == 0) {
        for (const auto * set : {&w.limit, &w.test}) {
          for (const auto & x : *set) {
            top.push_back(x.top);
            base.push_back(x.simple);
          }
        }
        *candidate = quantile(top, 12.0 / 13.0);
        *simple = quantile(base, 12.0 / 13.0);
        return;
      }
      *candidate = *simple = -1e9;
      std::vector<bool> used(w.limit.size(), false);
      for (std::size_t i = 0; i < r.threshold_recordings; ) {
        const std::size_t k = pick(g, w.limit.size());
        if (!used[k]) {
          used[k] = true;
          ++i;
          *candidate = std::max<double>(*candidate, w.limit[k].top);
          *simple = std::max<double>(*simple, w.limit[k].simple);
        }
      }
    };
  const auto value = [&](int events) {
      return static_cast<double>(r.single_events ? std::min(events, 1) : events);
    };
  Failures f;
  const double unit = 1.0 / static_cast<double>(campaigns);
  for (std::size_t c = 0; c < campaigns; ++c) {
    double events = 0.0;
    double other = 0.0;
    double first = 0.0;
    int loud = 0;
    int loud_early = 0;
    double early = 0.0;
    double gain = 0.0;
    bool lost = false;
    for (std::size_t p = 0; p < 5; ++p) {
      double pair = 0.0;
      double pair_gain = 0.0;
      for (std::size_t t = 0; t < 2; ++t) {
        Transfer x;
        x.world = worlds[pick(g, worlds.size())];
        limits(*x.world, &x.stand, &x.simple);
        x.move = x.stand;
        pair_gain += 0.5 * gain_of(x, g);
        double n = 0.0;
        double m = 0.0;
        if (r.true_rate) {
          for (const auto & rec : x.world->test) {
            n += 20.0 * value(rec.at(mine, x.stand)) / static_cast<double>(kTestPool);
            m += 20.0 * value(rec.at(theirs, x.simple)) / static_cast<double>(kTestPool);
          }
        } else {
          std::vector<bool> used(x.world->test.size(), false);
          for (std::size_t i = 0; i < 20; ) {
            const std::size_t k = pick(g, x.world->test.size());
            if (used[k]) {
              continue;
            }
            used[k] = true;
            ++i;
            double a = x.stand;
            double b = x.simple;
            if (r.own_thresholds) {
              limits(*x.world, &a, &b);
            }
            n += value(x.world->test[k].at(mine, a));
            m += value(x.world->test[k].at(theirs, b));
          }
        }
        pair += n;
        other += m;
        loud += n > per_transfer ? 1 : 0;
      }
      events += pair;
      gain += pair_gain / 5.0;
      lost = lost || !(pair_gain > 0.0);
      first = p == 0 ? pair : first;
      if (p == 2) {
        early = events;
        loud_early = loud;
      }
    }
    f.lambda += events * unit / (10.0 * kHoursPerTransfer);
    // The stop after pair 3 is implied by P and T, except for its own counts.
    const double most = 60.0 * kHoursPerTransfer;  // 19.67 events
    const std::array<bool, 5> fails = {
      events > most || early > most, loud > 2 || loud_early > 2, lost,
      first > 48.0 * kHoursPerTransfer, events > 2.0 * other && gain < 0.05};
    const int failed = static_cast<int>(std::count(fails.begin(), fails.end(), true));
    f.keep += failed == 0 ? unit : 0.0;
    for (std::size_t i = 0; i < 5; ++i) {
      f.fails[i] += fails[i] ? unit : 0.0;
      f.alone[i] += fails[i] && failed == 1 ? unit : 0.0;
      f.without[i] += failed == 0 || (failed == 1 && fails[i]) ? unit : 0.0;
    }
  }
  return f;
}

}  // namespace

Tables why_rejected(const Worlds & worlds, int threads)
{
  const std::vector<Removal> removals = {
    {"nothing", 12, false, false, false},
    {"variance of the threshold (exact level 1/13)", 0, false, false, false},
    {"few recordings: 48 set the threshold", 48, false, false, false},
    {"few hours: true rate of each threshold", 12, true, false, false},
    {"clustering in a recording: one event", 12, false, true, false},
    {"clustering by day: a threshold per recording", 12, false, false, true},
    {"all of the above", 48, true, true, false},
    {"(more of it) 2 recordings set the threshold", 2, false, false, false},
    {"(more of it) 1 recording sets the threshold", 1, false, false, false}};
  std::vector<std::string> rows(2 * removals.size());
  parallel_for(
    rows.size(), threads, [&](std::size_t job) {
      const Removal & r = removals[job / 2];
      const bool existing = job % 2 == 1;
      const Failures f = registered_rule(worlds, r, existing, 20000, 51);
      std::vector<double> keep;
      std::vector<double> lambda;
      Generator g(52);
      for (uint64_t b = 0; b < 200; ++b) {
        const Failures x = registered_rule(resample(worlds, g), r, existing, 500, 5300 + b);
        keep.push_back(x.keep);
        lambda.push_back(x.lambda);
      }
      std::ostringstream o;
      o << (existing ? "included" : "silent") << ',' << r.name << ',' << fixed(f.lambda, 1) << ',' <<
        fixed(quantile(lambda, 0.025), 1) << ',' << fixed(quantile(lambda, 0.975), 1) << ',' <<
        fixed(f.keep, 3) << ',' << fixed(quantile(keep, 0.025), 2) << ',' <<
        fixed(quantile(keep, 0.975), 2);
      for (std::size_t i = 0; i < 5; ++i) {
        o << ',' << fixed(f.fails[i], 3) << ',' << fixed(f.alone[i], 3) << ',' << fixed(f.without[i], 3);
      }
      o << '\n';
      rows[job] = o.str();
    });
  Tables out;
  std::string & s = out["why_rejected.csv"];
  s = "existing_detectors,removed,lambda,lo,hi,keep,lo,hi";
  for (const char * c : {"pooled", "per_transfer", "gain_every_pair", "first_pair", "small_gain"}) {
    s += std::string(",") + c + "_fails," + c + "_alone,keep_without_" + c;
  }
  s += "\n";
  for (std::size_t e = 0; e < 2; ++e) {
    for (std::size_t i = 0; i < removals.size(); ++i) {
      s += rows[2 * i + e];
    }
  }
  return out;
}

// --- Parts 2 and 3 ------------------------------------------------------------
namespace
{

std::string scenario(const Scenario & s)
{
  return fixed(s.restart, 2) + "," + fixed(s.day, 2) + "," + fixed(s.shift, 2);
}

std::vector<int> native_simple(const Campaigns & c)
{
  std::vector<int> n;
  for (const auto & t : c.transfers) {
    n.push_back(simple_events(t, 0.0));
  }
  return n;
}

Worlds every_second(const Worlds & w, std::size_t from)
{
  Worlds out;
  for (std::size_t i = from; i < w.size(); i += 2) {
    out.push_back(w[i]);
  }
  return out;
}

struct Point
{
  double lambda;
  double delta;
};
const Point kGood = {4.0, 0.10};
const Point kLoud = {12.0, 0.10};
const Point kUseless = {4.0, 0.0};

Verdicts at_point(
  const Campaigns & c, const std::vector<int> & simple, const Point & p,
  const CriticalCounts & critical, uint64_t seed)
{
  return judge(c, events_at_rate(c, p.lambda, seed), simple, p.delta, critical);
}

}  // namespace

Tables compare(const Worlds & worlds, int threads)
{
  const Worlds setting = every_second(worlds, 0);
  const Worlds judging = every_second(worlds, 1);
  std::vector<Scenario> scenarios = assumed();
  scenarios.push_back({0.5, 0.0, 0.0});
  scenarios.push_back({0.0, 0.5, 0.0});
  scenarios.push_back({0.25, 0.25, 0.25});
  const std::vector<double> lambdas = {1, 2, 3, 4, 6, 8, 10, 12, 15, 18, 24};
  const std::vector<double> deltas = {-0.05, 0.0, 0.02, 0.05, 0.10, 0.15, 0.20};
  constexpr std::size_t kCampaigns = 4000;

  std::vector<CriticalCounts> critical(kFirstRound);
  parallel_for(
    kFirstRound, threads, [&](std::size_t d) {
      critical[d] = critical_counts(static_cast<Design>(d), setting, 10000);
    });
  std::string counts = "design,hours_tested,critical_count,look_3_pairs,look_5_pairs,look_8_pairs\n";
  for (std::size_t d = 0; d < kFirstRound; ++d) {
    const auto & c = critical[d];
    const double days = d == kSequential ? 16.0 : d == kPooledDays ? 8.0 : 10.0;
    counts += std::string(design_name(static_cast<Design>(d))) + "," + fixed(days * kHoursPerTransfer, 2) +
      "," + (c.rate >= 0 ? std::to_string(c.rate) : "") + "," +
      (d == kSequential ? std::to_string(c.looks[0]) + "," + std::to_string(c.looks[1]) + "," +
      std::to_string(c.looks[2]) : ",,") + "\n";
  }

  const std::size_t jobs = kFirstRound * scenarios.size();
  std::vector<std::string> curve(jobs);
  std::vector<std::string> points(jobs);
  std::vector<std::string> own(jobs);
  parallel_for(
    jobs, threads, [&](std::size_t job) {
      const Design d = static_cast<Design>(job / scenarios.size());
      const Scenario & s = scenarios[job % scenarios.size()];
      const std::string head = std::string(design_name(d)) + "," + scenario(s) + ",";
      const Campaigns c = draw_campaigns(d, judging, s, kCampaigns, 1000 + job % scenarios.size());
      const Cost money = cost(d);
      std::ostringstream o;
      const auto line = [&](const char * axis, const Point & p, double simple_rate, const std::vector<int> & simple) {
          const Verdicts v = at_point(c, simple, p, critical[d], 31);
          o << head << axis << ',' << fixed(p.lambda, 0) << ',' << fixed(p.delta, 2) << ',' <<
            (simple_rate > 0.0 ? fixed(simple_rate, 0) : "own") << ',' << fixed(v.accept, 4) << ',' <<
            fixed(standard_error(v.accept, kCampaigns), 4) << ',' << fixed(v.events_ok, 4) << ',' <<
            fixed(v.gain_ok, 4) << ',' << fixed(v.tested_days, 1) << ',' <<
            fixed(v.tested_days * money.hours_per_day + (d == kPooledDays ? 2.0 * money.hours_per_day : 0.0), 1) <<
            '\n';
        };
      const std::vector<double> simple_rates =
        d == kPaired ? std::vector<double>{6.0, 12.0} : std::vector<double>{0.0};
      for (double r : simple_rates) {
        const auto simple = r > 0.0 ? simple_at_rate(c, r, 32) : native_simple(c);
        for (double l : lambdas) {
          line("lambda", {l, 0.10}, r, simple);
        }
        for (double x : deltas) {
          line("delta", {4.0, x}, r, simple);
        }
      }
      curve[job] = o.str();

      // The detector as this design would run it.
      std::vector<int> events;
      double native_gain = 0.0;
      for (const auto & t : c.transfers) {
        events.push_back(candidate_events(t, 0.0, d == kByMode));
      }
      for (double v : c.gain) {
        native_gain += v / static_cast<double>(c.gain.size());
      }
      const auto simple = native_simple(c);
      const Verdicts v = judge(c, events, simple, native_gain, critical[d]);
      double other = 0.0;
      for (int n : simple) {
        other += n / (static_cast<double>(simple.size()) * kHoursPerTransfer);
      }
      own[job] = head + fixed(rate(c, 0.0), 1) + "," + fixed(other, 1) + "," + fixed(native_gain, 3) + "," +
        fixed(v.accept, 3) + "," + fixed(v.events_ok, 3) + "," + fixed(v.gain_ok, 3) + "\n";

      // Good and bad points, with the choice of worlds in the interval.
      if (job % scenarios.size() < assumed().size()) {
        std::ostringstream q;
        const std::array<std::pair<const char *, Point>, 3> which = {{
          {"false rejection, lambda 4, delta 0.10", kGood},
          {"false acceptance, lambda 12, delta 0.10", kLoud},
          {"false acceptance, lambda 4, delta 0", kUseless}}};
        std::array<std::vector<double>, 3> draws;
        Generator g(61);
        for (uint64_t b = 0; b < 200; ++b) {
          const Campaigns x = draw_campaigns(d, resample(judging, g), s, 500, 6200 + b);
          const auto y = d == kPaired ? simple_at_rate(x, 6.0, 63) : native_simple(x);
          for (std::size_t i = 0; i < 3; ++i) {
            draws[i].push_back(at_point(x, y, which[i].second, critical[d], 64).accept);
          }
        }
        const auto y = d == kPaired ? simple_at_rate(c, 6.0, 32) : simple;
        for (std::size_t i = 0; i < 3; ++i) {
          const double a = at_point(c, y, which[i].second, critical[d], 31).accept;
          double lo = quantile(draws[i], 0.025);
          double hi = quantile(draws[i], 0.975);
          const double e = i == 0 ? 1.0 - a : a;
          if (i == 0) {
            std::swap(lo, hi);
            lo = 1.0 - lo;
            hi = 1.0 - hi;
          }
          const double bar = i == 0 ? 0.20 : 0.05;
          q << head << which[i].first << ',' << fixed(e, 4) << ',' <<
            fixed(standard_error(e, kCampaigns), 4) << ',' << fixed(lo, 3) << ',' << fixed(hi, 3) << ',' <<
            fixed(bar, 2) << ',' << (hi <= bar ? "met" : e <= bar ? "not shown" : "missed") << '\n';
        }
        points[job] = q.str();
      }
    });

  std::string price = "design,days,recordings_per_day,restarts_per_day,battery_changes_per_day,hours_per_day,hours\n";
  for (std::size_t d = 0; d < kFirstRound; ++d) {
    const Cost m = cost(static_cast<Design>(d));
    price += std::string(design_name(static_cast<Design>(d))) + "," + std::to_string(m.days) + "," +
      std::to_string(m.recordings_per_day) + "," + std::to_string(m.restarts_per_day) + "," +
      std::to_string(m.batteries_per_day) + "," + fixed(m.hours_per_day, 2) + "," +
      fixed(m.hours_per_day * static_cast<double>(m.days), 1) + "\n";
  }

  // The smallest limit a pooled count can show, by number of pairs.
  const std::vector<double> limits = {6, 8, 10, 12, 15, 18, 24, 30, 40, 60};
  const std::vector<std::size_t> pairs = {3, 5, 8, 12, 20};
  constexpr std::size_t kRuns = 2000;
  std::vector<std::vector<std::vector<int>>> table(assumed().size());  // [scenario][rate][transfer]
  parallel_for(
    assumed().size(), threads, [&](std::size_t s) {
      const Campaigns c = draw_campaigns(kRate, judging, assumed()[s], kRuns, 8100 + s, 40);
      table[s].push_back(events_at_rate(c, 4.0, 81));
      for (double l : limits) {
        table[s].push_back(events_at_rate(c, l, 82));
      }
    });
  std::string testable = "pairs,hours_judged,robot_hours,limit_per_hour,critical_count,power_worst_scenario,"
    "power_without_restart_or_day_effect\n";
  for (std::size_t k : pairs) {
    const auto totals = [&](std::size_t s, std::size_t row) {
        std::vector<int> v;
        for (std::size_t c = 0; c < kRuns; ++c) {
          int n = 0;
          for (std::size_t t = 0; t < 2 * k; ++t) {
            n += table[s][row][40 * c + t];
          }
          v.push_back(n);
        }
        std::sort(v.begin(), v.end());
        return v;
      };
    for (std::size_t l = 0; l < limits.size(); ++l) {
      int count = 100000;
      for (std::size_t s = 0; s < assumed().size(); ++s) {
        count = std::min(count, totals(s, l + 1)[kRuns / 20] - 1);
      }
      double worst = 1.0;
      double calm = 0.0;
      for (std::size_t s = 0; s < assumed().size(); ++s) {
        const auto v = totals(s, 0);
        const double power = static_cast<double>(
          std::upper_bound(v.begin(), v.end(), count) - v.begin()) / static_cast<double>(kRuns);
        worst = std::min(worst, power);
        calm = s == 0 ? power : calm;
      }
      testable += std::to_string(k) + "," + fixed(2.0 * static_cast<double>(k) * kHoursPerTransfer, 2) + "," +
        fixed(2.0 * static_cast<double>(k) * cost(kRate).hours_per_day, 0) + "," + fixed(limits[l], 0) + "," +
        std::to_string(count) + "," + fixed(worst, 3) + "," + fixed(calm, 3) + "\n";
    }
  }

  const auto join = [](const std::string & head, const std::vector<std::string> & rows) {
      std::string s = head;
      for (const auto & r : rows) {
        s += r;
      }
      return s;
    };
  Tables out;
  const std::string keys = "design,restart_sd,day_sd,shift,";
  out["critical_counts.csv"] = counts;
  out["cost.csv"] = price;
  out["testable_limit.csv"] = testable;
  out["operating_characteristics.csv"] = join(
    keys + "axis,lambda,delta,simple_limits_lambda,accept,monte_carlo_se,false_alarm_criterion_met,"
    "gain_criterion_met,tested_days,robot_hours\n", curve);
  out["adequacy.csv"] = join(keys + "error,share,monte_carlo_se,lo,hi,bar,verdict\n", points);
  out["own_state.csv"] = join(
    keys + "lambda,simple_limits_lambda,delta,accept,false_alarm_criterion_met,gain_criterion_met\n", own);
  return out;
}

// --- Part 4 -------------------------------------------------------------------
Tables robustness(const Worlds & worlds, int threads)
{
  const Worlds setting = every_second(worlds, 0);
  const std::vector<Design> designs = {kRegistered, kRate, kQuantile, kPooledDays, kSequential, kPaired};
  std::vector<CriticalCounts> critical(designs.size());
  parallel_for(
    designs.size(), threads, [&](std::size_t i) {
      critical[i] = critical_counts(designs[i], setting, 10000);
    });
  struct Generated
  {
    const char * name;
    double sd;
    double tail;
    double events;
  };
  const std::vector<Generated> kinds = {
    {"normal; 1.3 events", 0.25, 0.0, 1.3}, {"heavy tail; 1.3 events", 0.25, 0.2, 1.3},
    {"normal; 1 event", 0.25, 0.0, 1.0}, {"normal; 2.5 events", 0.25, 0.0, 2.5},
    {"normal; sd 0.15", 0.15, 0.0, 1.3}, {"normal; sd 0.50", 0.50, 0.0, 1.3}};
  std::vector<std::vector<World>> made(kinds.size());
  parallel_for(
    kinds.size(), threads, [&](std::size_t k) {
      for (uint64_t i = 0; i < 24; ++i) {
        made[k].push_back(parametric_world(40000 + 100 * k + i, kinds[k].sd, kinds[k].tail, kinds[k].events));
      }
    });
  const std::size_t jobs = kinds.size() * designs.size() * assumed().size();
  std::vector<std::string> rows(jobs);
  parallel_for(
    jobs, threads, [&](std::size_t job) {
      const std::size_t k = job / (designs.size() * assumed().size());
      const std::size_t i = job / assumed().size() % designs.size();
      const Scenario & s = assumed()[job % assumed().size()];
      Worlds w;
      for (const auto & x : made[k]) {
        w.push_back(&x);
      }
      const Campaigns c = draw_campaigns(designs[i], w, s, 4000, 1400 + job % assumed().size());
      const auto simple = simple_at_rate(c, 6.0, 33);
      std::ostringstream o;
      o << kinds[k].name << ',' << design_name(designs[i]) << ',' << scenario(s);
      for (const Point & p : {kGood, kLoud, kUseless}) {
        const double a = at_point(c, simple, p, critical[i], 34).accept;
        o << ',' << fixed(p.lambda == 4.0 && p.delta > 0.0 ? 1.0 - a : a, 4);
      }
      o << '\n';
      rows[job] = o.str();
    });
  Tables out;
  std::string & t = out["other_generators.csv"];
  t = "generator,design,restart_sd,day_sd,shift,false_rejection_lambda_4,false_acceptance_lambda_12,"
    "false_acceptance_delta_0\n";
  for (const auto & r : rows) {
    t += r;
  }
  return out;
}

Tables tradeoff(const Worlds & worlds, int threads)
{
  constexpr std::size_t kRuns = 2000;
  const std::vector<std::size_t> pairs = {5, 8, 12, 20, 30, 40};
  std::vector<std::string> rows(assumed().size());
  parallel_for(
    assumed().size(), threads, [&](std::size_t s) {
      const Campaigns c = draw_campaigns(kRate, worlds, assumed()[s], kRuns, 8500 + s, 80);
      const auto good = events_at_rate(c, 4.0, 86);
      const auto bad = events_at_rate(c, 12.0, 87);
      std::ostringstream o;
      for (std::size_t k : pairs) {
        const auto totals = [&](const std::vector<int> & events) {
            std::vector<int> v;
            for (std::size_t r = 0; r < kRuns; ++r) {
              int n = 0;
              for (std::size_t t = 0; t < 2 * k; ++t) {
                n += events[80 * r + t];
              }
              v.push_back(n);
            }
            std::sort(v.begin(), v.end());
            return v;
          };
        const auto g = totals(good);
        const auto b = totals(bad);
        const auto at_most = [&](const std::vector<int> & v, int n) {
            return static_cast<double>(std::upper_bound(v.begin(), v.end(), n) - v.begin()) /
                   static_cast<double>(kRuns);
          };
        const int strict = b[kRuns / 20] - 1;          // false acceptance at most 0.05
        const int lenient = g[kRuns * 4 / 5 - 1];      // false rejection at most 0.20
        const double hours = 2.0 * static_cast<double>(k) * kHoursPerTransfer;
        o << k << ',' << fixed(hours, 2) << ',' <<
          fixed(2.0 * static_cast<double>(k) * cost(kRate).hours_per_day, 0) << ',' << scenario(assumed()[s]) <<
          ',' << strict << ',' << fixed(1.0 - at_most(g, strict), 3) << ',' << lenient << ',' <<
          fixed(at_most(b, lenient), 3);
        for (const auto * v : {&g, &b}) {
          o << ',' << fixed((*v)[kRuns / 20] / hours, 1) << ',' << fixed((*v)[kRuns * 19 / 20] / hours, 1);
        }
        o << '\n';
      }
      rows[s] = o.str();
    });
  Tables out;
  std::string & t = out["tradeoff.csv"];
  t = "pairs,hours_judged,robot_hours,restart_sd,day_sd,shift,count_for_false_acceptance_0.05,"
    "false_rejection_there,count_for_false_rejection_0.20,false_acceptance_there,"
    "observed_rate_at_4_p05,p95,observed_rate_at_12_p05,p95\n";
  for (const auto & r : rows) {
    t += r;
  }
  return out;
}

Tables published_splits(int threads)
{
  constexpr std::size_t kWorlds = 40;
  constexpr std::size_t kDraws = 25;
  const std::vector<bool> moving = {false, true, false, true, false, true, false, true};
  const auto splits = phm_explore::valid_splits(moving);
  // log2 of every recording's largest score, per split: thresholds and tests.
  struct Tops
  {
    std::vector<std::array<double, 8>> limit;   // -1e9 where a session is fitted on
    std::vector<std::array<double, 11>> test;
  };
  std::vector<Tops> tops(kWorlds);
  parallel_for(
    kWorlds, threads, [&](std::size_t w) {
      uint64_t seed = 70000000ull + 100000ull * w;
      std::vector<phm_core::StreamRecording> cal;
      std::vector<phm_core::StreamRecording> test;
      for (std::size_t s = 0; s < 8; ++s) {
        cal.push_back(phm_explore::judged_stream(phm_explore::shaped_session(&seed, moving[s])));
      }
      for (std::size_t s = 0; s < 11; ++s) {
        test.push_back(phm_explore::judged_stream(phm_explore::shaped_session(&seed, s < 4)));
      }
      for (const uint64_t split : splits) {
        phm_explore::Refs fit;
        for (std::size_t s = 0; s < 8; ++s) {
          if ((split >> s & 1) != 0) {
            fit.push_back(&cal[s]);
          }
        }
        phm_explore::Components parts(fit, 4);
        const auto top = [&](const phm_core::StreamRecording & r) {
            const auto m = parts.score(r);
            double best = 1e-6;
            for (std::size_t t = 0; t < m.rows; ++t) {
              for (std::size_t i = 0; i < m.cols; ++i) {
                best = std::max(best, m(t, i) / parts.scale()[i]);
              }
            }
            return std::log2(best);
          };
        std::array<double, 8> l;
        for (std::size_t s = 0; s < 8; ++s) {
          l[s] = (split >> s & 1) != 0 ? -1e9 : top(cal[s]);
        }
        std::array<double, 11> e;
        for (std::size_t s = 0; s < 11; ++s) {
          e[s] = top(test[s]);
        }
        tops[w].limit.push_back(l);
        tops[w].test.push_back(e);
      }
    });
  std::string s = "session_sd,day_sd,worlds_and_draws,median_mean,p90_mean,max_mean,share_near_published\n";
  for (double session : {0.0, 0.25, 0.5, 1.0}) {
    for (double day : {0.0, 0.25, 0.5, 1.0}) {
      Generator g(900);
      double near = 0.0;
      std::array<double, 3> mean{};
      for (std::size_t w = 0; w < kWorlds; ++w) {
        for (std::size_t k = 0; k < kDraws; ++k) {
          std::array<double, 8> cal;
          std::array<double, 5> of_test;  // the 11 recordings came from 5 sessions of one day
          for (double & x : cal) {
            x = session * g.standard_normal();
          }
          for (double & x : of_test) {
            x = session * g.standard_normal();
          }
          // The calibration sessions came from two days: one, and seven.
          const std::array<double, 3> days = {
            day * g.standard_normal(), day * g.standard_normal(), day * g.standard_normal()};
          std::vector<double> alarmed;
          for (std::size_t n = 0; n < splits.size(); ++n) {
            double limit = -1e9;
            for (std::size_t c = 0; c < 8; ++c) {
              limit = std::max(limit, tops[w].limit[n][c] + cal[c] + days[c == 0 ? 0 : 1]);
            }
            double count = 0.0;
            for (std::size_t t = 0; t < 11; ++t) {
              count += tops[w].test[n][t] + of_test[t % 5] + days[2] > limit ? 1.0 : 0.0;
            }
            alarmed.push_back(count);
          }
          const std::array<double, 3> q = {
            quantile(alarmed, 0.5), quantile(alarmed, 0.9), quantile(alarmed, 1.0)};
          near += std::abs(q[0] - 1.0) <= 1.0 && std::abs(q[1] - 5.0) <= 1.0 && std::abs(q[2] - 8.0) <= 1.0 ?
            1.0 : 0.0;
          for (std::size_t i = 0; i < 3; ++i) {
            mean[i] += q[i] / static_cast<double>(kWorlds * kDraws);
          }
        }
      }
      s += fixed(session, 2) + "," + fixed(day, 2) + "," + std::to_string(kWorlds * kDraws) + "," +
        fixed(mean[0], 1) + "," + fixed(mean[1], 1) + "," + fixed(mean[2], 1) + "," +
        fixed(near / static_cast<double>(kWorlds * kDraws), 3) + "\n";
    }
  }
  Tables out;
  out["published_splits.csv"] = s;
  return out;
}

}  // namespace phm_redesign
