// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. Second round of PROTOCOL.md: thresholds from all other days,
// and detectors that are bad because days differ.
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "../calibration_transfer/parallel.hpp"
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

constexpr std::size_t kCampaigns = 4000;
constexpr std::size_t kResamples = 200;
constexpr std::size_t kResampled = 500;

std::string se(double p)
{
  return fixed(std::sqrt(p * (1.0 - p) / static_cast<double>(kCampaigns)), 4);
}

int events_of(const Campaigns & c, std::size_t i, double shift)
{
  return candidate_events(c.transfers[i], shift, c.design == kByMode);
}

// The constant that gives one detector a rate, between two grid steps.
struct Constant
{
  double lo = 0.0;
  double hi = 0.0;
  double share = 1.0;
};
using Constants = std::map<const World *, Constant>;

Constants per_detector(const Campaigns & c, double lambda)
{
  std::map<const World *, std::vector<std::size_t>> of;
  for (std::size_t i = 0; i < c.transfers.size(); ++i) {
    of[c.transfers[i].world].push_back(i);
  }
  Constants out;
  for (const auto & [world, index] : of) {
    const auto mean = [&](double shift) {
        double e = 0.0;
        for (std::size_t i : index) {
          e += events_of(c, i, shift);
        }
        return e / (static_cast<double>(index.size()) * kHoursPerTransfer);
      };
    Constant k{-7.0, 5.0, 1.0};
    for (int i = 0; i < 14; ++i) {
      const double mid = 0.5 * (k.lo + k.hi);
      (mean(mid) < lambda ? k.lo : k.hi) = mid;
    }
    const double below = mean(k.lo);
    const double above = mean(k.hi);
    k.share = above > below ? (lambda - below) / (above - below) : 1.0;
    out[world] = k;
  }
  return out;
}

std::vector<int> events_with(const Campaigns & c, const Constants & k, uint64_t seed)
{
  Generator g(seed);
  std::vector<int> e;
  for (std::size_t i = 0; i < c.transfers.size(); ++i) {
    const Constant & x = k.at(c.transfers[i].world);
    e.push_back(events_of(c, i, g.random() < x.share ? x.hi : x.lo));
  }
  return e;
}

std::map<const World *, double> gain_per_detector(const Campaigns & c)
{
  std::map<const World *, std::pair<double, double>> sum;
  for (std::size_t i = 0; i < c.gain.size(); ++i) {
    auto & s = sum[c.transfers[i].world];
    s.first += c.gain[i];
    s.second += 1.0;
  }
  std::map<const World *, double> out;
  for (const auto & [w, s] : sum) {
    out[w] = s.first / s.second;
  }
  return out;
}

std::vector<int> events_as_is(const Campaigns & c, double shift)
{
  std::vector<int> e;
  for (std::size_t i = 0; i < c.transfers.size(); ++i) {
    e.push_back(events_of(c, i, shift));
  }
  return e;
}
std::vector<int> simple_for(const Campaigns & c, uint64_t seed)
{
  if (c.design == kPaired) {
    return simple_at_rate(c, 6.0, seed);
  }
  std::vector<int> e;
  for (const auto & t : c.transfers) {
    e.push_back(simple_events(t, 0.0));
  }
  return e;
}

Worlds resample(const Worlds & w, Generator & g)
{
  Worlds out;
  for (std::size_t i = 0; i < w.size(); ++i) {
    out.push_back(
      w[std::min(w.size() - 1, static_cast<std::size_t>(g.random() * static_cast<double>(w.size())))]);
  }
  return out;
}

struct Rule                    // a design with its critical count
{
  Design design;
  std::string name;
  CriticalCounts critical;
};

// Rate of a design at a day sd, with a constant shift; the random numbers are
// the same for every sd, so the rate can be solved for.
double rate_at(Design d, const Worlds & w, double sd, double shift)
{
  return rate(draw_campaigns(d, w, {0.0, sd, 0.0}, 1500, 7001, 0, false), shift);
}

}  // namespace

Tables second_round(const Worlds & worlds, int threads)
{
  Worlds setting;
  Worlds judging;
  for (std::size_t i = 0; i < worlds.size(); ++i) {
    (i % 2 == 0 ? setting : judging).push_back(worlds[i]);
  }
  std::vector<Rule> rules(kDesigns);
  parallel_for(
    kDesigns, threads, [&](std::size_t d) {
      const Design x = static_cast<Design>(d);
      rules[d] = {x, design_name(x), critical_counts(x, setting, 10000)};
    });
  Rule sixteen = rules[kLeaveOut];
  sixteen.name = "G1-16 count from a second simulation";
  sixteen.critical.rate = 16;
  rules.push_back(sixteen);

  Tables out;
  std::string & counts = out["critical_counts.csv"];
  counts = "design,critical_count,look_3_pairs,look_5_pairs,look_8_pairs\n";
  for (const auto & r : rules) {
    counts += r.name + "," + (r.critical.rate >= 0 ? std::to_string(r.critical.rate) : "");
    for (int n : r.critical.looks) {
      counts += "," + (r.design == kSequential ? std::to_string(n) : std::string());
    }
    counts += "\n";
  }

  // Bad by a constant.
  std::vector<Scenario> scenarios = assumed();
  scenarios.push_back({0.0, 0.5, 0.0});
  const std::vector<double> lambdas = {1, 2, 3, 4, 6, 8, 12, 18, 24};
  const std::vector<double> deltas = {0.0, 0.05, 0.10};
  std::vector<std::string> curves(rules.size() * scenarios.size());
  std::vector<std::string> bars(curves.size());
  parallel_for(
    curves.size(), threads, [&](std::size_t job) {
      const Rule & r = rules[job / scenarios.size()];
      const std::size_t at = job % scenarios.size();
      const Scenario & s = scenarios[at];
      const Campaigns c = draw_campaigns(r.design, judging, s, kCampaigns, 21000 + at);
      const auto simple = simple_for(c, 41);
      const auto own_gain = gain_per_detector(c);
      std::ostringstream o;
      std::ostringstream q;
      for (int own = 0; own < (one_detector(r.design) ? 2 : 1); ++own) {
        const std::string head = r.name + "," + fixed(s.restart, 2) + "," + fixed(s.day, 2) + "," +
          (own ? "per detector" : "average") + ",";
        const auto * centre = own ? &own_gain : nullptr;
        std::map<double, Constants> constants;
        const auto accept = [&](double lambda, double delta) {
            if (own && constants.count(lambda) == 0) {
              constants[lambda] = per_detector(c, lambda);
            }
            const auto e = own ? events_with(c, constants[lambda], 42) : events_at_rate(c, lambda, 42);
            return judge(c, e, simple, delta, r.critical, centre);
          };
        const auto line = [&](const char * axis, double lambda, double delta) {
            const Verdicts v = accept(lambda, delta);
            o << head << axis << ',' << fixed(lambda, 0) << ',' << fixed(delta, 2) << ',' <<
              fixed(v.accept, 4) << ',' << se(v.accept) << ',' << fixed(v.events_ok, 4) << ',' <<
              fixed(v.gain_ok, 4) << '\n';
          };
        for (double l : lambdas) {
          line("lambda", l, 0.10);
        }
        for (double x : deltas) {
          line("delta", 4.0, x);
        }
        if (at >= assumed().size()) {
          continue;
        }
        const std::array<std::array<double, 2>, 3> points = {{{4.0, 0.10}, {12.0, 0.10}, {4.0, 0.0}}};
        std::array<std::vector<double>, 3> draws;
        Generator g(61);
        for (uint64_t b = 0; b < kResamples; ++b) {
          const Campaigns x = draw_campaigns(r.design, resample(judging, g), s, kResampled, 26200 + b);
          const auto y = simple_for(x, 63);
          for (std::size_t i = 0; i < points.size(); ++i) {
            const auto e = own ? events_with(x, constants[points[i][0]], 64) :
              events_at_rate(x, points[i][0], 64);
            draws[i].push_back(judge(x, e, y, points[i][1], r.critical, centre).accept);
          }
        }
        const std::array<const char *, 3> what = {
          "false rejection lambda 4", "false acceptance lambda 12", "false acceptance delta 0"};
        for (std::size_t i = 0; i < points.size(); ++i) {
          const double a = accept(points[i][0], points[i][1]).accept;
          const double lo = quantile(draws[i], 0.025);
          const double hi = quantile(draws[i], 0.975);
          const double e = i == 0 ? 1.0 - a : a;
          const double low = i == 0 ? 1.0 - hi : lo;
          const double high = i == 0 ? 1.0 - lo : hi;
          const double bar = i == 0 ? 0.20 : 0.05;
          const bool counts_here = i < 2 || own || !one_detector(r.design);
          q << head << what[i] << ',' << fixed(e, 4) << ',' << se(e) << ',' << fixed(low, 3) << ',' <<
            fixed(high, 3) << ',' << fixed(bar, 2) << ',' <<
            (!counts_here ? "not judged" : high <= bar ? "met" : e <= bar ? "not shown" : "missed") << '\n';
        }
      }
      curves[job] = o.str();
      bars[job] = q.str();
    });
  out["operating_characteristics.csv"] =
    "design,restart_sd,day_sd,truth,axis,lambda,delta,accept,monte_carlo_se,false_alarm_criterion_met,"
    "gain_criterion_met\n";
  out["adequacy.csv"] = "design,restart_sd,day_sd,truth,error,share,monte_carlo_se,lo,hi,bar,verdict\n";
  for (std::size_t i = 0; i < curves.size(); ++i) {
    out["operating_characteristics.csv"] += curves[i];
    out["adequacy.csv"] += bars[i];
  }

  // Bad because days differ: the constant for 4 per hour without effects, and
  // the day sd that brings the design to the rate.
  const std::vector<double> targets = {4, 8, 12, 18, 24};
  std::vector<std::string> spread(rules.size() * targets.size());
  parallel_for(
    spread.size(), threads, [&](std::size_t job) {
      const Rule & r = rules[job / targets.size()];
      const double target = targets[job % targets.size()];
      const Campaigns calm = draw_campaigns(r.design, judging, {}, 1500, 7001, 0, false);
      double lo = -7.0;
      double hi = 5.0;
      for (int i = 0; i < 16; ++i) {
        const double mid = 0.5 * (lo + hi);
        (rate(calm, mid) < 4.0 ? lo : hi) = mid;
      }
      const double shift = hi;
      double sd = 0.0;
      if (target > 4.0) {
        double small = 0.0;
        double large = 4.0;
        for (int i = 0; i < 12; ++i) {
          const double mid = 0.5 * (small + large);
          (rate_at(r.design, judging, mid, shift) < target ? small : large) = mid;
        }
        sd = large;
      }
      const Campaigns c = draw_campaigns(r.design, judging, {0.0, sd, 0.0}, kCampaigns, 7100);
      const Verdicts v = judge(c, events_as_is(c, shift), simple_for(c, 41), 0.10, r.critical);
      std::vector<double> draws;
      Generator g(61);
      for (uint64_t b = 0; b < kResamples; ++b) {
        const Campaigns x = draw_campaigns(r.design, resample(judging, g), {0.0, sd, 0.0}, kResampled, 7200 + b);
        draws.push_back(judge(x, events_as_is(x, shift), simple_for(x, 63), 0.10, r.critical).accept);
      }
      const double got = rate(c, shift);
      spread[job] = r.name + "," + fixed(target, 0) + "," + fixed(sd, 2) + "," + fixed(got, 1) + "," +
        (sd >= 3.99 ? "no" : "yes") + "," + fixed(v.accept, 4) + "," + se(v.accept) + "," +
        fixed(quantile(draws, 0.025), 3) + "," + fixed(quantile(draws, 0.975), 3) + "," +
        fixed(v.events_ok, 4) + "," + fixed(v.gain_ok, 4) + "\n";
    });
  std::string & bad = out["bad_by_day_spread.csv"];
  bad = "design,lambda_wanted,day_sd,lambda,reached,accept,monte_carlo_se,lo,hi,false_alarm_criterion_met,"
    "gain_criterion_met\n";
  for (const auto & x : spread) {
    bad += x;
  }

  // The detector as it is.
  const std::vector<double> sds = {0.0, 0.25, 0.5, 1.0, 1.5, 2.0};
  std::vector<std::string> as_is(rules.size() * sds.size());
  parallel_for(
    as_is.size(), threads, [&](std::size_t job) {
      const Rule & r = rules[job / sds.size()];
      const double sd = sds[job % sds.size()];
      const Campaigns c = draw_campaigns(r.design, judging, {0.0, sd, 0.0}, kCampaigns, 7300);
      double gain = 0.0;
      for (double x : c.gain) {
        gain += x / static_cast<double>(c.gain.size());
      }
      std::vector<int> simple;
      double other = 0.0;
      for (const auto & t : c.transfers) {
        simple.push_back(simple_events(t, 0.0));
        other += simple.back() / (static_cast<double>(c.transfers.size()) * kHoursPerTransfer);
      }
      const Verdicts v = judge(c, events_as_is(c, 0.0), simple, gain, r.critical);
      as_is[job] = r.name + "," + fixed(sd, 2) + "," + fixed(rate(c, 0.0), 1) + "," + fixed(other, 1) + "," +
        fixed(c.detection, 3) + "," + fixed(gain, 3) + "," + fixed(v.accept, 4) + "," +
        fixed(v.events_ok, 4) + "\n";
    });
  std::string & native = out["as_it_is.csv"];
  native = "design,day_sd,lambda,simple_limits_lambda,detection,gain,accept,false_alarm_criterion_met\n";
  for (const auto & x : as_is) {
    native += x;
  }

  // G1 with more days, the count set with the scenario known.
  const std::vector<std::size_t> lengths = {10, 16, 24, 40};
  const std::size_t known = assumed().size();
  std::vector<std::string> longer(lengths.size() * known);
  parallel_for(
    longer.size(), threads, [&](std::size_t job) {
      const std::size_t days = lengths[job / known];
      const Scenario & s = assumed()[job % known];
      constexpr std::size_t kRuns = 2000;
      const auto totals = [&](const Campaigns & c, const std::vector<int> & e) {
          std::vector<int> v(kRuns, 0);
          for (std::size_t i = 0; i < e.size(); ++i) {
            v[i / c.days] += e[i];
          }
          std::sort(v.begin(), v.end());
          return v;
        };
      const auto share = [](const std::vector<int> & v, int n) {
          return static_cast<double>(std::upper_bound(v.begin(), v.end(), n) - v.begin()) /
                 static_cast<double>(v.size());
        };
      const Campaigns a = draw_campaigns(kLeaveOut, setting, s, kRuns, 7400, days, false);
      const Campaigns b = draw_campaigns(kLeaveOut, judging, s, kRuns, 7401, days, false);
      const int count = totals(a, events_at_rate(a, 12.0, 43))[kRuns / 20] - 1;
      const auto good = totals(b, events_at_rate(b, 4.0, 44));
      const auto loud = totals(b, events_at_rate(b, 12.0, 45));
      // The same rate of 12 from days, on top of this restart sd.
      const Campaigns calm = draw_campaigns(kLeaveOut, judging, {}, 1000, 7402, days, false);
      double lo = -7.0;
      double hi = 5.0;
      for (int i = 0; i < 16; ++i) {
        const double mid = 0.5 * (lo + hi);
        (rate(calm, mid) < 4.0 ? lo : hi) = mid;
      }
      double small = 0.0;
      double large = 4.0;
      for (int i = 0; i < 10; ++i) {
        const double mid = 0.5 * (small + large);
        const Campaigns c = draw_campaigns(kLeaveOut, judging, {s.restart, mid, 0.0}, 500, 7403, days, false);
        (rate(c, hi) < 12.0 ? small : large) = mid;
      }
      const Campaigns c = draw_campaigns(kLeaveOut, judging, {s.restart, large, 0.0}, kRuns, 7404, days, false);
      longer[job] = std::to_string(days) + "," + fixed(static_cast<double>(days) * cost(kLeaveOut).hours_per_day, 0) +
        "," + fixed(s.restart, 2) + "," + fixed(s.day, 2) + "," + std::to_string(count) + "," +
        fixed(1.0 - share(good, count), 3) + "," + fixed(share(loud, count), 3) + "," + fixed(large, 2) + "," +
        fixed(rate(c, hi), 1) + "," + fixed(share(totals(c, events_as_is(c, hi)), count), 3) + "\n";
    });
  std::string & more = out["leave_one_out_days.csv"];
  more = "days,robot_hours,restart_sd,day_sd,critical_count,false_rejection_lambda_4,false_acceptance_lambda_12,"
    "bad_by_days_sd,bad_by_days_lambda,bad_by_days_accepted\n";
  for (const auto & x : longer) {
    more += x;
  }
  return out;
}

std::string exceedance_header()
{
  return "bank,worlds,test_above_largest_of_12_limit_recordings,se,same_recordings_for_both,se,difference,se\n";
}

std::string exceedance(const std::string & bank, const Worlds & worlds, int threads)
{
  std::vector<std::array<double, 2>> share(worlds.size());
  parallel_for(
    worlds.size(), threads, [&](std::size_t i) {
      // Exact: P(value above the largest of 12 draws without replacement) from
      // `from`, for the mean value of `of`; its own copy is left out.
      const auto exact = [](const std::vector<Recording> & of, const std::vector<Recording> & from, bool same) {
          std::vector<float> v;
          for (const auto & r : from) {
            v.push_back(r.top);
          }
          std::sort(v.begin(), v.end());
          double sum = 0.0;
          for (const auto & r : of) {
            const double below = static_cast<double>(std::lower_bound(v.begin(), v.end(), r.top) - v.begin());
            const double n = static_cast<double>(v.size()) - (same ? 1.0 : 0.0);
            double p = 1.0;
            for (int k = 0; k < 12; ++k) {
              p *= std::max(0.0, (below - k) / (n - k));
            }
            sum += p / static_cast<double>(of.size());
          }
          return sum;
        };
      std::vector<Recording> all;
      for (const auto * set : {&worlds[i]->limit, &worlds[i]->test}) {
        for (const auto & r : *set) {
          Recording x;
          x.top = r.top;
          all.push_back(x);
        }
      }
      share[i] = {exact(worlds[i]->test, worlds[i]->limit, false), exact(all, all, true)};
    });
  const auto summary = [&](const auto & value) {
      const double n = static_cast<double>(share.size());
      double m = 0.0;
      double s = 0.0;
      for (const auto & x : share) {
        m += value(x) / n;
      }
      for (const auto & x : share) {
        s += (value(x) - m) * (value(x) - m) / (n - 1.0);
      }
      return fixed(m, 4) + "," + fixed(std::sqrt(s / n), 4);
    };
  return bank + "," + std::to_string(worlds.size()) + "," +
         summary([](const std::array<double, 2> & x) {return x[0];}) + "," +
         summary([](const std::array<double, 2> & x) {return x[1];}) + "," +
         summary([](const std::array<double, 2> & x) {return x[0] - x[1];}) + "\n";
}

}  // namespace phm_redesign
