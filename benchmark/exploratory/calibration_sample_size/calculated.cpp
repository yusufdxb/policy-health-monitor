// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. Order statistics, correlation, tail shape and the design that
// would identify a day effect. No data.
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

#include "phm_core/format.hpp"
#include "phm_core/numerics.hpp"
#include "phm_core/numpy_random.hpp"
#include "sample_size.hpp"

namespace phm_sample_size
{

using phm_core::fmt::fixed;
using phm_core::numpy_random::Generator;
using phm_core::quantile;

double alarm_probability(double events_per_hour, double judged_s)
{
  return 1.0 - std::exp(-events_per_hour * judged_s / 3600.0);
}
double confidence_independent(std::size_t n, double p)
{
  return 1.0 - std::pow(1.0 - p, static_cast<double>(n));
}
std::size_t walks_for_confidence(double p, double confidence)
{
  std::size_t n = 1;
  while (confidence_independent(n, p) < confidence) {
    ++n;
  }
  return n;
}
double normal_cdf(double z) {return 0.5 * std::erfc(-z / std::sqrt(2.0));}
double normal_quantile(double p)
{
  double lo = -10.0;
  double hi = 10.0;
  for (int i = 0; i < 100; ++i) {
    const double mid = 0.5 * (lo + hi);
    (normal_cdf(mid) < p ? lo : hi) = mid;
  }
  return 0.5 * (lo + hi);
}

namespace
{

double integrate_normal(const std::function<double(double)> & f)
{
  double s = 0.0;
  const double h = 0.01;
  for (int i = -800; i <= 800; ++i) {
    const double z = i * h;
    s += h * std::exp(-0.5 * z * z) / std::sqrt(2.0 * 3.141592653589793) * f(z);
  }
  return s;
}

// P(all recordings of all cycles are at most z).
double all_below(std::size_t cycles, std::size_t m, double rho, double z)
{
  const double one = rho <= 0.0 ? std::pow(normal_cdf(z), static_cast<double>(m)) :
    integrate_normal(
    [&](double a) {
      return std::pow(
        normal_cdf((z - std::sqrt(rho) * a) / std::sqrt(1.0 - rho)), static_cast<double>(m));
    });
  return std::pow(one, static_cast<double>(cycles));
}

}  // namespace

double confidence_correlated(std::size_t cycles, std::size_t m, double rho, double p)
{
  return 1.0 - all_below(cycles, m, rho, normal_quantile(1.0 - p));
}
double mean_alarm_correlated(std::size_t cycles, std::size_t m, double rho)
{
  double s = 0.0;  // the new recording at z is above everything
  const double h = 0.05;
  for (int i = -160; i <= 160; ++i) {
    const double z = i * h;
    s += h * std::exp(-0.5 * z * z) / std::sqrt(2.0 * 3.141592653589793) *
      all_below(cycles, m, rho, z);
  }
  return s;
}

namespace
{

double chi_square(Generator & g, std::size_t df)
{
  double s = 0.0;
  for (std::size_t i = 0; i < df; ++i) {
    const double z = g.standard_normal();
    s += z * z;
  }
  return s;
}

// Smallest number of days that gives the F test of day against power cycle 80
// percent power; 0 if 40 are not enough.
std::size_t days_needed(double day, double cycle, std::size_t cycles, std::size_t walks)
{
  const double m = static_cast<double>(walks);
  const double noise = 1.0 + m * cycle;
  const double lift = (noise + static_cast<double>(cycles) * m * day) / noise;
  for (std::size_t d = 2; d <= 40; ++d) {
    Generator g(1000 * d + cycles);
    std::vector<double> f;
    for (int i = 0; i < 4000; ++i) {
      f.push_back(
        chi_square(g, d - 1) / static_cast<double>(d - 1) /
        (chi_square(g, d * (cycles - 1)) / static_cast<double>(d * (cycles - 1))));
    }
    const double critical = quantile(f, 0.95);
    const auto hits = std::count_if(f.begin(), f.end(), [&](double x) {return x * lift > critical;});
    if (hits >= 3200) {
      return d;
    }
  }
  return 0;
}

// Probability that ten transfers of 20 recordings meet the January limits:
// at most 19 events, and at most 3 in at least 8 transfers. The limit of each
// transfer is the largest of cycles x m walks; a recording that alarms holds
// 1 + geometric events with mean kappa. rho correlates recordings of one power
// cycle, in the limit and in the test (cycles of 4, 4 and 12).
double january_limits_met(
  std::size_t cycles, std::size_t m, double rho, double kappa, int campaigns, uint64_t seed)
{
  Generator g(seed);
  const double a = std::sqrt(rho);
  const double b = std::sqrt(1.0 - rho);
  const double n = static_cast<double>(cycles * m);
  int met = 0;
  for (int c = 0; c < campaigns; ++c) {
    int total = 0;
    int loud = 0;
    for (int t = 0; t < 10; ++t) {
      double limit = -1e9;
      double p = 0.0;
      if (rho > 0.0) {
        for (std::size_t k = 0; k < cycles; ++k) {
          const double shared = a * g.standard_normal();
          for (std::size_t i = 0; i < m; ++i) {
            limit = std::max(limit, shared + b * g.standard_normal());
          }
        }
      } else {
        p = 1.0 - std::pow(g.random(), 1.0 / n);  // exceedance of the largest of n
      }
      int events = 0;
      double shared = 0.0;
      for (int i = 0; i < 20; ++i) {
        if (rho > 0.0 && (i == 0 || i == 4 || i == 8)) {
          shared = a * g.standard_normal();
        }
        const bool alarm = rho > 0.0 ? shared + b * g.standard_normal() > limit : g.random() < p;
        if (alarm) {
          ++events;
          while (g.random() < 1.0 - 1.0 / kappa) {
            ++events;
          }
        }
      }
      total += events;
      loud += events >= 4 ? 1 : 0;
    }
    met += total <= 19 && loud <= 2 ? 1 : 0;
  }
  return static_cast<double>(met) / campaigns;
}

}  // namespace

Tables calculate()
{
  Tables out;
  const std::array<double, 5> kappas = {1.0, 1.29, 1.5, 1.77, 2.5};
  const auto exceedance = [](double rate, double kappa) {return rate * 59.0 / 3600.0 / kappa;};
  std::ostringstream e;
  e << "data,events_per_alarmed_recording,rho,power_cycles,walks_per_cycle,walks,"
    "confidence_rate_at_most_6_per_hour,confidence_rate_at_most_12_per_hour,"
    "both_january_limits_met\n";
  const std::array<std::array<std::size_t, 2>, 5> plans = {{
    {{1, 12}}, {{3, 4}}, {{6, 4}}, {{8, 4}}, {{3, 12}}}};
  for (double kappa : kappas) {
    for (double rho : {0.0, 0.2, 0.5}) {
      for (const auto & l : plans) {
        e << "calculated," << fixed(kappa, 2) << ',' << fixed(rho, 1) << ',' << l[0] << ',' << l[1] <<
          ',' << l[0] * l[1] << ',' <<
          fixed(confidence_correlated(l[0], l[1], rho, exceedance(6.0, kappa)), 2) << ',' <<
          fixed(confidence_correlated(l[0], l[1], rho, exceedance(12.0, kappa)), 2) << ',' <<
          fixed(january_limits_met(l[0], l[1], rho, kappa, 10000, 51), 2) << '\n';
      }
    }
  }
  out["calculated_event_rate.csv"] = e.str();
  std::ostringstream w;
  w << "data,events_per_alarmed_recording,walks_95_percent_at_most_6_per_hour,"
    "walks_95_percent_at_most_12_per_hour,walks_both_january_limits_80_percent,"
    "walks_both_january_limits_95_percent\n";
  for (double kappa : kappas) {
    w << "calculated," << fixed(kappa, 2) << ',' <<
      walks_for_confidence(exceedance(6.0, kappa), 0.95) << ',' <<
      walks_for_confidence(exceedance(12.0, kappa), 0.95);
    for (double target : {0.80, 0.95}) {
      std::size_t n = 1;
      while (january_limits_met(n, 1, 0.0, kappa, 10000, 52) < target) {
        ++n;
      }
      w << ',' << n;
    }
    w << '\n';
  }
  out["calculated_event_rate_walks.csv"] = w.str();
  std::ostringstream n;
  // Alarms per recording only. The rate in the first column is what each alarm
  // probability would be if events were Poisson; see calculated_event_rate.csv.
  n << "poisson_rate_behind_the_probability,recording_s,alarm_probability_per_recording,"
    "recordings_on_average,recordings_90_percent,recordings_95_percent,minutes_95_percent\n";
  for (double rate : {6.0, 12.0}) {
    for (double s : {10.0, 20.0, 30.0, 60.0, 120.0}) {
      const double p = alarm_probability(rate, s - 1.0);
      const std::size_t w = walks_for_confidence(p, 0.95);
      n << fixed(rate, 0) << ',' << fixed(s, 0) << ',' << fixed(p, 4) << ',' <<
        static_cast<std::size_t>(std::ceil(1.0 / p - 1.0 - 1e-9)) << ',' <<
        walks_for_confidence(p, 0.90) << ',' << w << ',' <<
        fixed(static_cast<double>(w) * s / 60.0, 0) << '\n';
    }
  }
  out["calculated_walks_needed.csv"] = n.str();

  const double p6 = alarm_probability(6.0, 59.0);
  const double p12 = alarm_probability(12.0, 59.0);
  std::ostringstream c;
  c << "rho,power_cycles,walks_per_cycle,walks,mean_alarm_probability,confidence_6_per_hour,"
    "confidence_12_per_hour\n";
  const std::array<std::array<std::size_t, 2>, 8> layouts = {{
    {{1, 1}}, {{1, 2}}, {{1, 12}}, {{3, 4}}, {{6, 4}}, {{8, 4}}, {{12, 1}}, {{31, 1}}}};
  for (double rho : {0.0, 0.2, 0.5, 0.8}) {
    for (const auto & l : layouts) {
      c << fixed(rho, 1) << ',' << l[0] << ',' << l[1] << ',' << l[0] * l[1] << ',' <<
        fixed(mean_alarm_correlated(l[0], l[1], rho), 3) << ',' <<
        fixed(confidence_correlated(l[0], l[1], rho, p6), 3) << ',' <<
        fixed(confidence_correlated(l[0], l[1], rho, p12), 3) << '\n';
    }
  }
  out["calculated_correlation.csv"] = c.str();
  std::ostringstream k;
  k << "events_per_hour,rho,walks_per_cycle,power_cycles_95_percent,walks\n";
  for (double p : {p6, p12}) {
    for (double rho : {0.0, 0.2, 0.5, 0.8}) {
      for (std::size_t m : {1, 4, 12}) {
        std::size_t j = 1;
        while (confidence_correlated(j, m, rho, p) < 0.95) {
          ++j;
        }
        k << (p == p6 ? 6 : 12) << ',' << fixed(rho, 1) << ',' << m << ',' << j << ',' << j * m << '\n';
      }
    }
  }
  out["calculated_cycles_needed.csv"] = k.str();

  std::ostringstream d;
  d << "day_variance,cycle_variance,cycles_per_day,walks_per_cycle,days_for_80_percent_power,walks\n";
  for (double day : {0.25, 0.5, 1.0, 2.0}) {
    for (double cycle : {0.0, 0.5}) {
      for (std::size_t cycles : {2, 3, 5}) {
        for (std::size_t w : {1, 4}) {
          const std::size_t days = days_needed(day, cycle, cycles, w);
          d << fixed(day, 2) << ',' << fixed(cycle, 1) << ',' << cycles << ',' << w << ',' <<
            (days == 0 ? "over 40" : std::to_string(days)) << ',' <<
            (days == 0 ? "" : std::to_string(days * cycles * w)) << '\n';
        }
      }
    }
  }
  out["calculated_day_design.csv"] = d.str();
  return out;
}

}  // namespace phm_sample_size
