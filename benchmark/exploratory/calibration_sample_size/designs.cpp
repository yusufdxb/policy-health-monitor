// Copyright 2026 Yusuf Guenena. MIT License.
#include "designs.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <stdexcept>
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

Failed failed_criteria(const std::vector<PairResult> & p)
{
  Failed f;
  int events = 0;
  int other = 0;
  int loud = 0;
  double gain = 0.0;
  for (const auto & x : p) {
    for (std::size_t t = 0; t < 2; ++t) {
      events += x.candidate[t];
      other += x.comparator[t];
      loud += x.candidate[t] >= 4 ? 1 : 0;
    }
    f.detection = f.detection || !(x.gain > 0.0);
    gain += x.gain / static_cast<double>(p.size());
  }
  // For five pairs 19 events and 2 transfers; the same as rates otherwise.
  const double n = static_cast<double>(p.size());
  f.pooled = events > static_cast<int>(std::floor(12.0 * 20.0 * 59.0 / 3600.0 * n));
  f.transfers = loud > static_cast<int>(2 * p.size() / 5);
  f.first_pair = p.front().candidate[0] + p.front().candidate[1] >= 16;
  f.small_gain = events > 2 * other && gain < 0.05;
  return f;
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
    {"32 in 8 cycles", eight, false, 5}, {"12 in 3 cycles; 3 pairs", {4, 4, 4}, false, 3},
    {"12 in 3 cycles; 8 pairs", {4, 4, 4}, false, 8}};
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
        const bool possible = rate(lo, transfers.size()) < 0.97 * lambda;
        for (int i = 0; possible && i < 18; ++i) {
          const double mid = 0.5 * (lo + hi);
          (rate(mid, transfers.size()) < lambda ? lo : hi) = mid;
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

// ---------------------------------------------------------------------------
namespace
{

struct Switches
{
  bool oracle = false;
  bool single_events = false;
  bool exact_gain = false;
  bool no_restart = false;
  bool no_day = false;
};

struct Rejection
{
  double rejected = 0.0;
  std::array<double, 5> fails{};
  std::array<double, 5> alone{};
  std::array<double, 32> pattern{};
  double lambda = 0.0;
  double gain_sd = 0.0;  // between pairs
};

constexpr double kGoodLambda = 4.0;
constexpr double kGoodDelta = 0.10;

// Thresholds at which a world has the wanted rate on its own recordings. The
// rate is a step function of the threshold, so two neighbouring limits are
// mixed: `low` with probability `share`, `high` otherwise, give it exactly.
struct Oracle
{
  double low = 0.0;
  double high = 0.0;
  double share = 0.0;
};
Oracle oracle_limit(const World & w, bool single)
{
  const auto rate = [&](int g) {
      double n = 0.0;
      for (const auto & r : w.campaign) {
        const int e = r.events_alone[static_cast<std::size_t>(g)];
        n += single ? std::min(e, 1) : e;
      }
      return n * 3600.0 / (static_cast<double>(kCampaign) * 59.0);
    };
  int g = kGrid - 1;
  while (g > 0 && rate(g) < kGoodLambda) {
    --g;
  }
  const double above = rate(g);
  const double below = rate(std::min(g + 1, kGrid - 1));
  Oracle o;
  o.low = kLow + g * kStep;
  o.high = kLow + std::min(g + 1, kGrid - 1) * kStep;
  o.share = above > below ? (kGoodLambda - below) / (above - below) : 1.0;
  return o;
}

Rejection simulate_rejection(
  const std::vector<World> & worlds, const std::vector<std::size_t> & use, const Design & d,
  Scenario s, const Switches & off, bool matched, std::size_t campaigns, uint64_t seed)
{
  s.cycle = off.no_restart ? 0.0 : s.cycle;
  s.day = off.no_day ? 0.0 : s.day;
  Generator g(seed);
  std::map<const World *, Oracle> oracle;
  if (off.oracle) {
    for (std::size_t w : use) {
      if (oracle.count(&worlds[w]) == 0) {
        oracle[&worlds[w]] = oracle_limit(worlds[w], off.single_events);
      }
    }
  }
  const std::size_t pairs = campaigns * d.pairs;
  std::vector<Transfer> transfers;
  std::vector<int> comparator;
  std::vector<double> gain;
  double mean_gain = 0.0;
  for (std::size_t p = 0; p < pairs; ++p) {
    std::array<const World *, 2> world;
    std::array<double, 2> day;
    std::array<std::vector<double>, 2> cycle;
    std::array<std::array<double, 5>, 2> test;
    for (std::size_t k = 0; k < 2; ++k) {
      world[k] = &worlds[use[std::min(
              use.size() - 1,
              static_cast<std::size_t>(g.random() * static_cast<double>(use.size())))]];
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
      transfers.push_back(draw_transfer(d, *world[k], cycle[k], day[k], test[1 - k], day[1 - k], g));
      Transfer & t = transfers.back();
      if (!off.exact_gain && matched) {
        std::array<std::size_t, 20> recs;
        for (auto & x : recs) {
          x = std::min(kMatched - 1, static_cast<std::size_t>(g.random() * kMatched));
        }
        found += 0.5 * (matched_detection(*t.world, 0, t.limit, recs, t.effect) -
          matched_detection(*t.world, 1, t.base, recs, t.effect));
      } else if (!off.exact_gain) {
        const auto effect = [&t](std::size_t i) {return t.effect[2 * i];};
        found += 0.5 * (detection(*t.world, 0, t.limit, effect, true) -
          detection(*t.world, 1, t.base, effect, true));
      }
      comparator.push_back(comparator_events(t, true));
      if (off.oracle) {
        const Oracle & o = oracle.at(t.world);
        t.limit = g.random() < o.share ? o.low : o.high;
      }
    }
    gain.push_back(found);
    mean_gain += found / static_cast<double>(pairs);
  }
  const auto count = [&](const Transfer & t, double shift) {
      int n = 0;
      for (std::size_t i = 0; i < 20; ++i) {
        const int e = events_at(t.world->campaign[t.test[i]], t.limit - t.effect[i] - shift, true);
        n += off.single_events ? std::min(e, 1) : e;
      }
      return n;
    };
  const auto rate = [&](double shift, std::size_t n) {
      double e = 0.0;
      for (std::size_t i = 0; i < n; ++i) {
        e += count(transfers[i], shift);
      }
      return e * 3600.0 / (static_cast<double>(n) * 20.0 * 59.0);
    };
  // On all transfers: a detector at another rate would be another detector.
  double lo = -8.0;
  double hi = 4.0;
  for (int i = 0; i < 18; ++i) {
    const double mid = 0.5 * (lo + hi);
    (rate(mid, transfers.size()) < kGoodLambda ? lo : hi) = mid;
  }
  const double below = rate(lo, transfers.size());
  const double above = rate(hi, transfers.size());
  // The rate can jump at a shift, where many scores share a limit: transfers are
  // then split between its two sides so that the mean is right.
  const double share = above > below ? (kGoodLambda - below) / (above - below) : 1.0;
  std::vector<double> shift;
  for (std::size_t i = 0; i < transfers.size(); ++i) {
    shift.push_back(g.random() < share ? hi : lo);
  }
  Rejection r;
  for (std::size_t i = 0; i < transfers.size(); ++i) {
    r.lambda += count(transfers[i], shift[i]);
  }
  r.lambda *= 3600.0 / (static_cast<double>(transfers.size()) * 20.0 * 59.0);
  for (double v : gain) {
    r.gain_sd += (v - mean_gain) * (v - mean_gain) / static_cast<double>(pairs);
  }
  r.gain_sd = std::sqrt(r.gain_sd);
  if (campaigns >= 10000 && std::abs(r.lambda - kGoodLambda) > 0.05) {
    throw std::runtime_error("decomposition: lambda is " + fixed(r.lambda, 3) + ", not 4");
  }
  const double w = 1.0 / static_cast<double>(campaigns);
  for (std::size_t c = 0; c < campaigns; ++c) {
    std::vector<PairResult> five(d.pairs);
    for (std::size_t p = 0; p < d.pairs; ++p) {
      const std::size_t at = c * d.pairs + p;
      five[p].gain = kGoodDelta + (off.exact_gain ? 0.0 : gain[at] - mean_gain);
      for (std::size_t k = 0; k < 2; ++k) {
        five[p].candidate[k] = count(transfers[2 * at + k], shift[2 * at + k]);
        five[p].comparator[k] = comparator[2 * at + k];
      }
    }
    const Failed f = failed_criteria(five);
    const std::array<bool, 5> fails = {
      f.pooled, f.transfers, f.detection, f.first_pair, f.small_gain};
    std::size_t bits = 0;
    for (std::size_t i = 0; i < 5; ++i) {
      bits |= fails[i] ? std::size_t{1} << i : 0;
      r.fails[i] += fails[i] ? w : 0.0;
    }
    for (std::size_t i = 0; i < 5; ++i) {
      r.alone[i] += bits == std::size_t{1} << i ? w : 0.0;
    }
    r.pattern[bits] += w;
    r.rejected += f.any() ? w : 0.0;
  }
  return r;
}

}  // namespace

Tables decompose_rejection(const std::vector<World> & worlds, std::size_t campaigns, int threads)
{
  const std::vector<std::size_t> which = {0, 1, 3, 4, 6};  // of designs()
  const std::vector<Scenario> scenarios = {{0.0, 0.0}, {0.25, 0.0}, {0.0, 0.25}};
  struct Case
  {
    const char * name;
    Switches off;
    bool matched;
  };
  const std::vector<Case> cases = {
    {"nothing, one onset on 10 recordings", {}, false}, {"nothing", {}, true},
    {"calibration", {true, false, false, false, false}, true},
    {"clustering", {false, true, false, false, false}, true},
    {"detection noise", {false, false, true, false, false}, true},
    {"restart effect", {false, false, false, true, false}, true},
    {"day effect", {false, false, false, false, true}, true},
    {"all", {true, true, true, true, true}, true}};
  std::vector<std::size_t> every(worlds.size());
  for (std::size_t i = 0; i < every.size(); ++i) {
    every[i] = i;
  }
  const std::size_t jobs = which.size() * scenarios.size() * cases.size();
  std::vector<std::string> rows(jobs);
  std::vector<std::string> patterns(jobs);
  phm_explore::parallel_for(
    jobs, threads, [&](std::size_t job) {
      const Design & d = designs()[which[job / (scenarios.size() * cases.size())]];
      const Scenario & s = scenarios[job / cases.size() % scenarios.size()];
      const Case & c = cases[job % cases.size()];
      if ((c.off.no_restart && !c.off.oracle && s.cycle <= 0.0) ||
        (c.off.no_day && !c.off.oracle && s.day <= 0.0))
      {
        return;  // that source is off already
      }
      const uint64_t seed = 2100 + job / cases.size() % scenarios.size();
      const Rejection r = simulate_rejection(worlds, every, d, s, c.off, c.matched, campaigns, seed);
      Generator g(43);
      std::vector<double> boot;
      for (uint64_t b = 0; b < 200; ++b) {
        auto use = every;
        for (auto & w : use) {
          w = std::min(
            every.size() - 1,
            static_cast<std::size_t>(g.random() * static_cast<double>(every.size())));
        }
        boot.push_back(
          simulate_rejection(
            worlds, use, d, s, c.off, c.matched, std::max<std::size_t>(10, campaigns / 10), 5000 + b).rejected);
      }
      std::sort(boot.begin(), boot.end());
      const double lo = boot[static_cast<std::size_t>(0.025 * static_cast<double>(boot.size()))];
      const double hi = boot[static_cast<std::size_t>(0.975 * static_cast<double>(boot.size()))];
      const double se = std::sqrt(r.rejected * (1.0 - r.rejected) / static_cast<double>(campaigns));
      std::ostringstream o;
      const std::string head = std::string(d.name) + "," + fixed(s.cycle, 2) + "," + fixed(s.day, 2) +
        ",\"" + c.name + "\",";
      o << head << fixed(r.lambda, 2) << ',' << fixed(r.rejected, 4) << ',' << fixed(se, 4) << ',' <<
        fixed(lo, 3) << ',' << fixed(hi, 3) << ',' <<
        (lo > 0.20 ? "above" : hi < 0.20 ? "below" : "cannot be told apart");
      for (std::size_t i = 0; i < 5; ++i) {
        o << ',' << fixed(r.fails[i], 4) << ',' << fixed(r.alone[i], 4);
      }
      o << ',' << fixed(r.gain_sd, 4) << '\n';
      rows[job] = o.str();
      for (std::size_t p = 1; p < r.pattern.size(); ++p) {
        if (r.pattern[p] > 0.0) {
          std::string letters;
          for (std::size_t i = 0; i < 5; ++i) {
            letters += (p >> i & 1) != 0 ? std::string(1, "PTDSG"[i]) : "";
          }
          patterns[job] += head + letters + "," + fixed(r.pattern[p], 4) + "\n";
        }
      }
    });
  Tables out;
  std::string & a = out["rejection_by_source.csv"];
  a = "design,cycle_sd_log2,day_sd_log2,switched_off,lambda,rejected,monte_carlo_se,lo,hi,against_0.20,"
    "P_fails,P_alone,T_fails,T_alone,D_fails,D_alone,S_fails,S_alone,G_fails,G_alone,"
    "gain_sd_between_pairs\n";
  std::string & b = out["rejection_by_criteria.csv"];
  b = "design,cycle_sd_log2,day_sd_log2,switched_off,criteria_failed,share\n";
  for (std::size_t j = 0; j < jobs; ++j) {
    a += rows[j];
    b += patterns[j];
  }
  return out;
}

// One transfer of a campaign on disk through the simulator's own path.
PairResult simulator_path(
  double latent_limit, const std::string & root, const std::string & manifest,
  std::size_t side, double * detection)
{
  const auto data = phm_bench::load_dataset(root, manifest);
  std::vector<phm_core::StreamRecording> fit;
  std::vector<phm_core::StreamRecording> limit;
  std::vector<const phm_bench::RobotRecording *> test;
  for (const auto & r : data.recordings) {
    if (r.split == phm_bench::Split::kEval) {
      test.push_back(&r);
    } else {
      (r.split == phm_bench::Split::kFit ? fit : limit).push_back(
        phm_bench::to_stream(r, data.policy));
    }
  }
  phm_bench::EvalConfig cfg;
  cfg.ood_threshold = latent_limit;
  phm_bench::DetectorBank bank(fit, {limit.front()}, cfg);  // its own threshold is not used
  double top[2] = {-1e9, -1e9};
  for (auto s : limit) {
    s.group += " scored";
    const auto x = score_recording(bank.run(s), s.mode, false);
    top[0] = std::max(top[0], x.top[3]);
    top[1] = std::max(top[1], x.base);
  }
  PairResult out;
  double hit[2][60] = {};
  double n[60] = {};
  for (std::size_t i = 0; i < test.size(); ++i) {
    const auto & r = *test[i];
    const auto stream = phm_bench::to_stream(r, data.policy);
    const auto clean = bank.run(stream);
    out.candidate[side] += exact_events(clean, 0, top[0], false);
    out.comparator[side] += exact_events(clean, 1, top[1], false);
    for (const std::size_t onset : fault_onsets(r.cmd)) {
      for (const auto & e : fault_episodes(
          bank, data.policy, r, stream, clean, onset,
          [i](std::size_t f) {return 1000003ull * (i + 1) + 7919ull * (f + 1);}))
      {
        n[e.cell] += 1.0;
        for (int d = 0; d < 2; ++d) {
          hit[d][e.cell] += (e.peak[d] > top[d] || e.existing) &&
            !(e.twin[d] > top[d] || e.existing_twin) ? 1.0 : 0.0;
        }
      }
    }
  }
  double cells = 0.0;
  detection[0] = detection[1] = 0.0;
  for (int c = 0; c < 60; ++c) {
    if (n[c] > 0.0) {
      cells += 1.0;
      detection[0] += hit[0][c] / n[c];
      detection[1] += hit[1][c] / n[c];
    }
  }
  detection[0] /= cells;
  detection[1] /= cells;
  return out;
}

}  // namespace phm_sample_size
