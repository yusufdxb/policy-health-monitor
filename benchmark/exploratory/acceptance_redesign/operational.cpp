// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. What a false-alarm level costs in missed faults and time, on
// the simulated recordings of the second round. Descriptive, no test.
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "../calibration_transfer/parallel.hpp"
#include "designs.hpp"
#include "phm_bench/fault_eval.hpp"
#include "phm_core/format.hpp"
#include "phm_core/numerics.hpp"

namespace phm_redesign
{

using phm_core::fmt::fixed;
using phm_core::quantile;

Tables operational(const Worlds & worlds, std::size_t first, int threads)
{
  const std::vector<double> levels = {0.5, 1, 2, 4, 6, 12};
  const auto & specs = phm_bench::fault_specs();
  const std::size_t n = worlds.size();
  std::vector<std::vector<Timed>> timed(n);
  std::vector<std::vector<double>> reached(n);
  phm_explore::parallel_for(
    n, threads, [&](std::size_t i) {
      const World & w = *worlds[i];
      const double hours = static_cast<double>(w.test.size()) * 59.0 / 3600.0;
      std::vector<double> limits;
      for (double level : levels) {
        // The lowest limit above which the rate stays at or under the level.
        int g = kGrid - 1;
        double rate = 0.0;
        for (; g >= 0; --g) {
          double e = 0.0;
          for (const auto & r : w.test) {
            e += r.events[kCandidate * kGrid + static_cast<std::size_t>(g)];
          }
          if (e / hours > level) {
            break;
          }
          rate = e / hours;
        }
        limits.push_back(kLow + (g + 1) * kStep);
        reached[i].push_back(rate);
      }
      timed[i] = timed_faults(world_seed(first + i), w, limits);
    });

  // Missed share: mean over severities, then over worlds; interval from the
  // spread between worlds. `only` restricts to one severity.
  struct Missed
  {
    double mean = 0.0;
    double half = 0.0;
  };
  const auto missed = [&](std::size_t level, const auto & keep) {
      std::vector<double> per_world;
      for (const auto & episodes : timed) {
        std::vector<std::vector<double>> count(specs.size(), std::vector<double>(5, 0.0));
        auto miss = count;
        for (const auto & t : episodes) {
          if (keep(t)) {
            count[t.fault][t.severity] += 1.0;
            miss[t.fault][t.severity] += t.seconds[level] < 0.0 ? 1.0 : 0.0;
          }
        }
        double sum = 0.0;
        double cells = 0.0;
        for (std::size_t f = 0; f < specs.size(); ++f) {
          for (std::size_t k = 0; k < 5; ++k) {
            if (count[f][k] > 0.0) {
              sum += miss[f][k] / count[f][k];
              cells += 1.0;
            }
          }
        }
        if (cells > 0.0) {
          per_world.push_back(sum / cells);
        }
      }
      Missed m;
      const double k = static_cast<double>(per_world.size());
      double squares = 0.0;
      for (double x : per_world) {
        m.mean += x / k;
      }
      for (double x : per_world) {
        squares += (x - m.mean) * (x - m.mean);
      }
      m.half = 1.96 * std::sqrt(squares / (k - 1.0) / k);
      return m;
    };
  const auto seconds = [&](std::size_t level, const auto & keep, double q) {
      std::vector<double> s;
      for (const auto & episodes : timed) {
        for (const auto & t : episodes) {
          if (keep(t) && t.seconds[level] >= 0.0) {
            s.push_back(t.seconds[level]);
          }
        }
      }
      return s.empty() ? std::string() : fixed(quantile(s, q), 2);
    };
  const auto row = [&](std::size_t level, const auto & keep) {
      const Missed m = missed(level, keep);
      return fixed(m.mean, 3) + "," + fixed(m.mean - m.half, 3) + "," + fixed(m.mean + m.half, 3) + "," +
             seconds(level, keep, 0.5) + "," + seconds(level, keep, 0.9);
    };

  Tables out;
  std::string & all = out["operational_levels.csv"];
  all = "false_alarms_per_hour,reached,missed,lo,hi,median_s,p90_s\n";
  std::string & by = out["operational_by_fault.csv"];
  by = "false_alarms_per_hour,fault,severity,missed,lo,hi,median_s,p90_s\n";
  for (std::size_t l = 0; l < levels.size(); ++l) {
    double r = 0.0;
    for (const auto & x : reached) {
      r += x[l] / static_cast<double>(n);
    }
    const std::string level = fixed(levels[l], 1);
    all += level + "," + fixed(r, 2) + "," +
      row(l, [&](const Timed & t) {return !specs[t.fault].exact_hold;}) + "\n";
    for (std::size_t f = 0; f < specs.size(); ++f) {
      if (specs[f].synthetic_only) {
        continue;
      }
      by += level + "," + specs[f].name + ",all," + row(l, [&](const Timed & t) {return t.fault == f;}) + "\n";
      for (std::size_t k = 0; k < specs[f].severities.size(); ++k) {
        by += level + "," + specs[f].name + "," + phm_core::fmt::fixed(specs[f].severities[k], 4) + "," +
          row(l, [&](const Timed & t) {return t.fault == f && t.severity == k;}) + "\n";
      }
    }
  }
  return out;
}

}  // namespace phm_redesign
