// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. Section 9 of PROTOCOL.md: false alarms and command changes.
#include <algorithm>
#include <array>
#include <cstdint>
#include <sstream>
#include <string>
#include <vector>

#include "../calibration_transfer/parallel.hpp"
#include "phm_core/format.hpp"
#include "phm_core/numerics.hpp"
#include "phm_core/numpy_random.hpp"
#include "sample_size.hpp"

namespace phm_sample_size
{

using phm_bench::RobotRecording;
using phm_core::StreamRecording;
using phm_core::fmt::fixed;
using phm_explore::Components;
using phm_explore::judged_stream;
using phm_explore::kWarmup;
using phm_explore::Refs;

namespace
{

// Judged ticks and events: [near a change][command given].
struct Tally
{
  std::array<std::array<double, 2>, 2> seconds{};
  std::array<std::array<double, 2>, 2> events{};
};

bool changed(const phm_core::Matrix & cmd, std::size_t t)
{
  return t > 0 && !std::equal(cmd.row(t), cmd.row(t) + cmd.cols, cmd.row(t - 1));
}

void judge(
  const RobotRecording & r, const std::vector<double> & ratio, double weight, Tally * tally,
  double * events)
{
  std::vector<uint8_t> alarm;
  for (double v : ratio) {
    alarm.push_back(v > 1.0 ? 1 : 0);
  }
  const auto kind = [&](std::size_t judged) {
      const std::size_t t = judged + kWarmup;
      bool near = false;
      for (std::size_t k = t > 50 ? t - 50 : 1; k <= t; ++k) {
        near = near || changed(r.cmd, k);
      }
      const bool given = std::any_of(r.cmd.row(t), r.cmd.row(t) + 3, [](double v) {return v != 0.0;});
      return std::make_pair(near ? 1 : 0, given ? 1 : 0);
    };
  for (std::size_t t = 0; t < ratio.size(); ++t) {
    const auto [near, given] = kind(t);
    tally->seconds[near][given] += 0.02 * weight;
  }
  for (std::size_t t : phm_bench::alarm_events(alarm, 0)) {
    const auto [near, given] = kind(t);
    tally->events[near][given] += weight;
    *events += 1.0;
  }
}

std::string rows(const std::string & data, const Tally & t)
{
  std::string s;
  const std::array<const char *, 2> near = {"elsewhere", "within 1 s after a change"};
  const std::array<const char *, 2> given = {"standing", "command given"};
  for (std::size_t n = 0; n < 2; ++n) {
    for (std::size_t g = 0; g < 2; ++g) {
      s += data + "," + near[n] + "," + given[g] + "," + fixed(t.seconds[n][g], 1) + "," +
        fixed(t.events[n][g], 2) + "," + (t.seconds[n][g] > 0.0 ?
        fixed(3600.0 * t.events[n][g] / t.seconds[n][g], 1) : "") + "\n";
    }
  }
  return s;
}
const char * kHeader = "data,when,mode,seconds,events,events_per_hour\n";

}  // namespace

Tables recorded_commands(const std::vector<RobotRecording> & r)
{
  std::vector<std::string> order;
  std::vector<StreamRecording> stream;
  std::vector<bool> walk;
  for (const auto & x : r) {
    if (std::find(order.begin(), order.end(), x.session) == order.end()) {
      order.push_back(x.session);
    }
    stream.push_back(judged_stream(x));
    walk.push_back(
      std::any_of(x.cmd.data.begin(), x.cmd.data.end(), [](double v) {return v != 0.0;}));
  }
  constexpr std::size_t kSplits = 8;
  Tally tally;
  double events = 0.0;
  phm_core::numpy_random::Generator g(17);
  for (const auto & held : order) {
    std::vector<std::string> others;
    std::vector<bool> moving;
    for (const auto & s : order) {
      if (s != held) {
        others.push_back(s);
        bool m = false;
        for (std::size_t i = 0; i < r.size(); ++i) {
          m = m || (r[i].session == s && walk[i]);
        }
        moving.push_back(m);
      }
    }
    const auto valid = phm_explore::valid_splits(moving);
    for (std::size_t k = 0; k < kSplits; ++k) {
      const uint64_t mask = valid[std::min(
            valid.size() - 1, static_cast<std::size_t>(g.random() * static_cast<double>(valid.size())))];
      Refs fit;
      Refs limit;
      for (std::size_t i = 0; i < r.size(); ++i) {
        const auto at = std::find(others.begin(), others.end(), r[i].session);
        if (at != others.end()) {
          ((mask >> (at - others.begin()) & 1) != 0 ? fit : limit).push_back(&stream[i]);
        }
      }
      Components parts(fit, 4);
      const auto rule = phm_explore::make_rule(phm_explore::kFrozen, parts, fit, limit);
      for (std::size_t i = 0; i < r.size(); ++i) {
        if (r[i].session == held && walk[i]) {
          judge(r[i], rule.ratio(parts.score(stream[i]), stream[i].mode), 1.0 / kSplits, &tally, &events);
        }
      }
    }
  }
  Tables out;
  out["recorded_command_changes.csv"] = kHeader + rows("recorded walks, per split", tally);
  return out;
}

Tables synthetic_commands(std::size_t worlds, int threads)
{
  constexpr std::size_t kTests = 40;
  std::vector<Tally> tally(worlds);
  std::vector<std::vector<std::pair<double, double>>> each(worlds);  // changes, events
  phm_explore::parallel_for(
    worlds, threads, [&](std::size_t w) {
      uint64_t seed = 610000000ull + 1000ull * w;
      std::vector<StreamRecording> cal;
      for (std::size_t i = 0; i < 20; ++i) {
        auto r = phm_bench::simulate_session(seed++, 3000).recording;
        r.session = i < 4 ? "c1" : i < 8 ? "c2" : "limit";
        cal.push_back(judged_stream(r));
      }
      Refs fit;
      Refs limit;
      for (std::size_t i = 0; i < cal.size(); ++i) {
        (i < 8 ? fit : limit).push_back(&cal[i]);
      }
      Components parts(fit, 4);
      const auto rule = phm_explore::make_rule(phm_explore::kFrozen, parts, fit, {limit[0]});
      double top = 0.0;  // the largest of all 12, relative to the first
      for (const auto * l : limit) {
        const auto v = rule.ratio(parts.score(*l), l->mode);
        top = std::max(top, *std::max_element(v.begin(), v.end()));
      }
      for (std::size_t i = 0; i < kTests; ++i) {
        const auto r = phm_bench::simulate_session(seed++, 3000).recording;
        const auto s = judged_stream(r);
        auto v = rule.ratio(parts.score(s), s.mode);
        for (double & x : v) {
          x /= top;
        }
        double changes = 0.0;
        for (std::size_t t = kWarmup; t < r.cmd.rows; ++t) {
          changes += changed(r.cmd, t) ? 1.0 : 0.0;
        }
        double events = 0.0;
        judge(r, v, 1.0, &tally[w], &events);
        each[w].emplace_back(changes, events);
      }
    });
  Tally all;
  std::vector<std::pair<double, double>> recs;
  for (std::size_t w = 0; w < worlds; ++w) {
    for (std::size_t n = 0; n < 2; ++n) {
      for (std::size_t g = 0; g < 2; ++g) {
        all.seconds[n][g] += tally[w].seconds[n][g];
        all.events[n][g] += tally[w].events[n][g];
      }
    }
    recs.insert(recs.end(), each[w].begin(), each[w].end());
  }
  Tables out;
  out["synthetic_command_changes.csv"] = kHeader + rows("synthetic", all);
  std::stable_sort(
    recs.begin(), recs.end(), [](const auto & a, const auto & b) {return a.first < b.first;});
  std::string s = "data,third,recordings,changes_per_recording,events_per_hour,lo,hi\n";
  const std::size_t third = recs.size() / 3;
  const std::array<const char *, 3> names = {"fewest changes", "middle", "most changes"};
  for (std::size_t k = 0; k < 3; ++k) {
    double changes = 0.0;
    std::vector<double> e;
    for (std::size_t i = k * third; i < (k + 1) * third; ++i) {
      changes += recs[i].first / static_cast<double>(third);
      e.push_back(recs[i].second * 3600.0 / 59.0);
    }
    phm_core::numpy_random::Generator g(6);
    std::vector<double> draws;
    double mean = 0.0;
    for (double v : e) {
      mean += v / static_cast<double>(e.size());
    }
    for (int b = 0; b < 2000; ++b) {
      double m = 0.0;
      for (std::size_t i = 0; i < e.size(); ++i) {
        m += e[std::min(e.size() - 1, static_cast<std::size_t>(g.random() * static_cast<double>(e.size())))] /
          static_cast<double>(e.size());
      }
      draws.push_back(m);
    }
    s += std::string("synthetic,") + names[k] + "," + std::to_string(third) + "," + fixed(changes, 1) + "," +
      fixed(mean, 1) + "," + fixed(phm_core::quantile(draws, 0.025), 1) + "," +
      fixed(phm_core::quantile(draws, 0.975), 1) + "\n";
  }
  out["synthetic_command_count.csv"] = s;
  return out;
}

}  // namespace phm_sample_size
