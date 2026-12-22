// Copyright 2026 Yusuf Guenena. MIT License.
#include "designs.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "../calibration_transfer/parallel.hpp"
#include "phm_core/format.hpp"

namespace phm_sample_size
{

using phm_core::fmt::fixed;
using phm_core::numpy_random::Generator;

Outcome decide(const std::vector<PairResult> & p)
{
  constexpr double kTransferHours = 20.0 * 59.0 / 3600.0;
  const std::size_t n = p.size();
  const int most = static_cast<int>(std::floor(12.0 * kTransferHours * static_cast<double>(n)));
  const int most_loud = static_cast<int>(2 * n / 5);
  Outcome o;
  int events = 0;
  int other = 0;
  int loud = 0;
  std::size_t lost = 0;
  double gain = 0.0;
  double sum = 0.0;
  double squares = 0.0;
  for (std::size_t k = 0; k < n; ++k) {
    for (std::size_t t = 0; t < 2; ++t) {
      events += p[k].candidate[t];
      other += p[k].comparator[t];
      loud += p[k].candidate[t] >= 4 ? 1 : 0;
    }
    lost += p[k].gain > 0.0 ? 0 : 1;
    gain += p[k].gain / static_cast<double>(n);
    const double rate = (p[k].candidate[0] + p[k].candidate[1]) / (2.0 * kTransferHours);
    sum += rate;
    squares += rate * rate;
    if (k == 0) {
      o.stop1 = events >= 16 || lost > 0;
    } else if (k == 2 && n > 3) {
      o.stop2 = !o.stop1 && (events > most || loud > most_loud || lost > 0);
    }
  }
  const double hours = 2.0 * kTransferHours * static_cast<double>(n);
  const bool abandon = events / hours > 12.0 || lost >= 2 || (events > 2 * other && gain < 0.05);
  o.won_all = lost == 0;
  o.keep = !o.stop1 && !o.stop2 && !abandon && lost == 0 && events <= most && loud <= most_loud;
  static const std::map<std::size_t, double> t95 = {{3, 2.920}, {5, 2.132}, {8, 1.895}};
  const auto t = t95.find(n);
  if (t != t95.end()) {
    const double k = static_cast<double>(n);
    const double sd = std::sqrt(std::max(0.0, (squares - sum * sum / k) / (k - 1.0)));
    o.under_12 = sum / k + t->second * sd / std::sqrt(k) < 12.0;
  }
  return o;
}

namespace
{

struct Design
{
  const char * name;
  std::vector<std::size_t> cycles;   // threshold recordings per power cycle
  bool longer;
  std::size_t pairs;
};
const std::vector<Design> & designs()
{
  const std::vector<std::size_t> six(6, 4);
  const std::vector<std::size_t> eight(8, 4);
  static const std::vector<Design> d = {
    {"12 in 1 cycle", {12}, false, 5}, {"12 in 3 cycles (adopted)", {4, 4, 4}, false, 5},
    {"12 of 120 s in 3 cycles", {4, 4, 4}, true, 5}, {"24 in 6 cycles", six, false, 5},
    {"32 in 8 cycles", eight, false, 5}, {"12 in 3 cycles, 3 pairs", {4, 4, 4}, false, 3},
    {"12 in 3 cycles, 8 pairs", {4, 4, 4}, false, 8}};
  return d;
}

double hours_per_day(const Design & d)
{
  std::size_t limit = 0;
  for (std::size_t n : d.cycles) {
    limit += n;
  }
  const std::size_t recordings = 8 + std::max<std::size_t>(12, limit);
  const double extra_cycles = static_cast<double>(d.cycles.size()) - 1.0;
  const double batteries = std::ceil(static_cast<double>(recordings) / 12.0) - 1.0;
  return (4.9 * static_cast<double>(recordings) + (d.longer ? static_cast<double>(limit) : 0.0) +
         30.0 + 5.0 * extra_cycles + 10.0 * batteries) / 60.0;
}

struct Scenario
{
  double cycle;
  double day;
};

struct Transfer
{
  const World * world;
  double limit;
  double base;
  std::array<std::size_t, 20> test;
  std::array<double, 20> effect;
};

Transfer draw_transfer(
  const Design & d, const World & w, const std::vector<double> & own, double own_day,
  const std::array<double, 5> & other, double other_day, Generator & g)
{
  Transfer t{&w, -1e9, -1e9, {}, {}};
  const auto & pool = d.longer ? w.longer : w.limit;
  std::size_t total = 0;
  for (std::size_t n : d.cycles) {
    total += n;
  }
  const auto recs = sample(g, pool.size(), total);
  std::size_t used = 0;
  for (std::size_t c = 0; c < d.cycles.size(); ++c) {
    for (std::size_t i = 0; i < d.cycles[c]; ++i, ++used) {
      t.limit = std::max(t.limit, pool[recs[used]].top[3] + own[c] + own_day);
      t.base = std::max(t.base, pool[recs[used]].base + own[c] + own_day);
    }
  }
  const auto test = sample(g, kCampaign, 20);
  for (std::size_t i = 0; i < 20; ++i) {
    t.test[i] = test[i];
    t.effect[i] = other[i / 4] + other_day;
  }
  return t;
}

int candidate_events(const Transfer & t, double shift, bool silent)
{
  int n = 0;
  for (std::size_t i = 0; i < 20; ++i) {
    n += events_at(t.world->campaign[t.test[i]], t.limit - t.effect[i] - shift, silent);
  }
  return n;
}

int comparator_events(const Transfer & t, bool silent)
{
  int n = 0;
  for (std::size_t i = 0; i < 20; ++i) {
    const Scored & s = t.world->campaign[t.test[i]];
    const int g = static_cast<int>(std::lround((t.base - t.effect[i] - kLow) / kStep));
    n += (silent ? s.events_base_alone : s.events_base)[static_cast<std::size_t>(
          std::max(0, std::min(kGrid - 1, g)))];
  }
  return n;
}

const std::vector<double> kLambda = {2.0, 4.0, 6.0, 9.0, 12.0, 18.0, 24.0};
const std::vector<double> kDelta = {0.0, 0.05, 0.10};

struct Shares
{
  double keep = 0.0;
  double stop1 = 0.0;
  double stop2 = 0.0;
  double won = 0.0;
  double under = 0.0;
};

}  // namespace

Tables compare_designs(const std::vector<World> & worlds, std::size_t campaigns, int threads)
{
  const std::vector<Scenario> scenarios = {{0.0, 0.0}, {0.25, 0.0}, {0.5, 0.0}, {0.0, 0.25}};
  const std::size_t jobs = designs().size() * scenarios.size() * 2;
  std::vector<std::string> grid(jobs);
  std::vector<std::string> summary(jobs);
  phm_explore::parallel_for(
    jobs, threads, [&](std::size_t job) {
      const Design & d = designs()[job / (2 * scenarios.size())];
      const Scenario & s = scenarios[job / 2 % scenarios.size()];
      const bool silent = job % 2 == 0;
      Generator g(1300 + job / 2 % scenarios.size());
      const double hours = 20.0 * 59.0 / 3600.0;
      std::vector<Transfer> transfers;   // pairs of a campaign follow each other
      std::vector<double> gain;
      std::vector<int> comparator;
      for (std::size_t p = 0; p < campaigns * d.pairs; ++p) {
        std::array<const World *, 2> world;
        std::array<double, 2> day;
        std::array<std::vector<double>, 2> cycle;
        std::array<std::array<double, 5>, 2> test;
        for (std::size_t k = 0; k < 2; ++k) {
          world[k] = &worlds[std::min(
                worlds.size() - 1,
                static_cast<std::size_t>(g.random() * static_cast<double>(worlds.size())))];
          day[k] = s.day * g.standard_normal();
          test[k][0] = s.cycle * g.standard_normal();
          test[k][1] = s.cycle * g.standard_normal();
          for (std::size_t c = 0; c < d.cycles.size(); ++c) {
            cycle[k].push_back(s.cycle * g.standard_normal());
          }
          for (std::size_t c = 0; c < 3; ++c) {
            test[k][2 + c] = cycle[k][d.cycles.size() == 1 ? 0 : c];
          }
        }
        double found = 0.0;
        for (std::size_t k = 0; k < 2; ++k) {
          transfers.push_back(
            draw_transfer(d, *world[k], cycle[k], day[k], test[1 - k], day[1 - k], g));
          const Transfer & t = transfers.back();
          const auto effect = [&t](std::size_t i) {return t.effect[2 * i];};
          found += 0.5 * (detection(*t.world, 0, t.limit, effect, silent) -
            detection(*t.world, 1, t.base, effect, silent));
          comparator.push_back(comparator_events(t, silent));
        }
        gain.push_back(found);
      }
      double native_gain = 0.0;
      for (double v : gain) {
        native_gain += v / static_cast<double>(gain.size());
      }
      // Rates from the first 4000 transfers while solving, from all in the end.
      const auto rate = [&](double shift, std::size_t n) {
          double e = 0.0;
          for (std::size_t i = 0; i < n; ++i) {
            e += candidate_events(transfers[i], shift, silent);
          }
          return e / (static_cast<double>(n) * hours);
        };
      const auto run = [&](double shift, double move) {
          Shares r;
          const double w = 1.0 / static_cast<double>(campaigns);
          for (std::size_t c = 0; c < campaigns; ++c) {
            std::vector<PairResult> pairs(d.pairs);
            for (std::size_t p = 0; p < d.pairs; ++p) {
              const std::size_t at = c * d.pairs + p;
              pairs[p].gain = gain[at] + move;
              for (std::size_t k = 0; k < 2; ++k) {
                pairs[p].candidate[k] = candidate_events(transfers[2 * at + k], shift, silent);
                pairs[p].comparator[k] = comparator[2 * at + k];
              }
            }
            const Outcome o = decide(pairs);
            r.keep += o.keep ? w : 0.0;
            r.stop1 += o.stop1 ? w : 0.0;
            r.stop2 += o.stop2 ? w : 0.0;
            r.won += o.won_all ? w : 0.0;
            r.under += o.under_12 ? w : 0.0;
          }
          return r;
        };
      const double per_day = hours_per_day(d);
      const double all = 2.0 * static_cast<double>(d.pairs) * per_day;
      const auto expected = [&](const Shares & r) {
          return r.stop1 * 2.0 * per_day + r.stop2 * 6.0 * per_day + (1.0 - r.stop1 - r.stop2) * all;
        };
      const std::string head = std::string(d.name) + "," + std::to_string(d.pairs) + "," +
        (d.pairs == 5 ? "yes" : "no") + "," + (silent ? "silent" : "included") + "," + fixed(s.cycle, 2) +
        "," + fixed(s.day, 2) + ",";
      std::ostringstream o;
      std::map<std::pair<double, double>, Shares> at;
      for (double lambda : kLambda) {
        double lo = -8.0;
        double hi = 4.0;
        const std::size_t n = std::min<std::size_t>(4000, transfers.size());
        const bool possible = rate(lo, transfers.size()) < 0.97 * lambda;
        for (int i = 0; possible && i < 14; ++i) {
          const double mid = 0.5 * (lo + hi);
          (rate(mid, n) < lambda ? lo : hi) = mid;
        }
        for (int i = 0; possible && i < 4; ++i) {  // finish on all transfers
          const double r = rate(0.5 * (lo + hi), transfers.size());
          const double step = 0.03 / (1 << i);
          lo = hi = 0.5 * (lo + hi) + (r < lambda ? step : -step);
        }
        const double shift = 0.5 * (lo + hi);
        for (double delta : kDelta) {
          if (!possible) {  // the existing detectors alone alarm more often
            o << head << fixed(lambda, 0) << ',' << fixed(delta, 2) << ",not reachable,,,,,,,\n";
            continue;
          }
          const Shares r = run(shift, delta - native_gain);
          at[{lambda, delta}] = r;
          const char * state = lambda > 12.0 || delta <= 0.0 ? "inadequate" :
            lambda <= 6.0 && delta >= 0.05 ? "adequate" : "indifference";
          o << head << fixed(lambda, 0) << ',' << fixed(delta, 2) << ',' << state << ',' <<
            fixed(rate(shift, transfers.size()), 1) << ',' << fixed(r.keep, 3) << ',' <<
            fixed(r.stop1, 3) << ',' << fixed(r.stop2, 3) << ',' << fixed(expected(r), 1) << ',' <<
            fixed(r.won, 3) << ',' << fixed(r.under, 3) << '\n';
        }
      }
      grid[job] = o.str();
      const Shares native = run(0.0, 0.0);
      double found = 0.0;
      const std::size_t some = std::min<std::size_t>(2000, transfers.size());
      for (std::size_t i = 0; i < some; ++i) {
        const Transfer & t = transfers[i];
        found += detection(
          *t.world, 0, t.limit, [&t](std::size_t k) {return t.effect[2 * k];}, silent) /
          static_cast<double>(some);
      }
      const auto pick = [&](double lambda, double delta, bool reject) {
          const auto it = at.find({lambda, delta});
          return it == at.end() ? std::string() :
                 fixed(reject ? 1.0 - it->second.keep : it->second.keep, 3);
        };
      summary[job] = head + fixed(per_day, 2) + "," + fixed(all, 1) + "," +
        std::to_string(2 * d.pairs + d.pairs % 2) + "," + pick(4.0, 0.10, true) + "," +
        pick(6.0, 0.05, true) + "," + pick(18.0, 0.10, false) + "," + pick(4.0, 0.0, false) + "," +
        fixed(rate(0.0, transfers.size()), 1) + "," + fixed(found, 3) + "," + fixed(native_gain, 3) + "," +
        fixed(native.keep, 3) + "," + fixed(native.stop1, 3) + "," + fixed(native.stop2, 3) + "," +
        fixed(expected(native), 1) + "," + fixed(native.won, 3) + "\n";
    });
  const std::string keys = "design,pairs,registered_rule,existing_detectors,cycle_sd_log2,day_sd_log2,";
  Tables out;
  std::string & a = out["designs_states.csv"];
  a = keys + "lambda,delta,state,lambda_reached,keep,stopped_after_stage_1,stopped_after_stage_2,"
    "expected_hours,gain_in_every_pair,rate_shown_under_12\n";
  std::string & b = out["designs_summary.csv"];
  b = keys + "hours_per_day,hours_total,calendar_days_at_least,wrong_rejection_lambda_4_delta_0.10,"
    "wrong_rejection_lambda_6_delta_0.05,wrong_acceptance_lambda_18_delta_0.10,"
    "wrong_acceptance_lambda_4_delta_0,native_lambda,native_detection,native_delta,native_keep,"
    "native_stopped_after_stage_1,native_stopped_after_stage_2,native_expected_hours,"
    "native_gain_in_every_pair\n";
  for (std::size_t j = 0; j < jobs; ++j) {
    a += grid[j];
    b += summary[j];
  }
  return out;
}

}  // namespace phm_sample_size
