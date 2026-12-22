// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. The learning curve and the variance components on the
// development recordings.
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <mutex>
#include <set>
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

using phm_bench::RobotRecording;
using phm_core::StreamRecording;
using phm_core::fmt::fixed;
using phm_core::numpy_random::Generator;
using phm_core::quantile;
using phm_explore::Components;
using phm_explore::judged_stream;
using phm_explore::kWarmup;
using phm_explore::Refs;

namespace
{

struct Episode
{
  StreamRecording stream;
  std::size_t cell = 0;
  std::size_t begin = 0;  // judged ticks
  std::size_t end = 0;
};

std::vector<Episode> episodes(const RobotRecording & r)
{
  std::vector<Episode> out;
  std::size_t begin = kWarmup;
  for (std::size_t t = begin + 1; t <= r.x.rows; ++t) {
    if (t < r.x.rows && std::equal(r.cmd.row(t), r.cmd.row(t) + 3, r.cmd.row(t - 1))) {
      continue;
    }
    const std::size_t onset = (begin + t) / 2;
    if (t - begin >= 60 && r.x.rows - onset >= 40) {
      const std::size_t end = std::min(r.x.rows, onset + 100);
      const auto & specs = phm_bench::fault_specs();
      std::size_t cell = 0;
      for (std::size_t f = 0; f < specs.size(); ++f) {
        if (specs[f].exact_hold || specs[f].synthetic_only) {
          continue;
        }
        for (double v : specs[f].severities) {
          RobotRecording c;
          c.session = r.session;
          c.x = r.x.slice_rows(0, end);
          c.cmd = r.cmd.slice_rows(0, end);
          c.action = r.action.slice_rows(0, end);
          if (phm_explore::inject(c.x, {specs[f].name, v, onset, end, 1000003ull + 7919ull * (f + 1)})) {
            out.push_back({judged_stream(c), cell, onset - kWarmup, end - kWarmup});
          }
          ++cell;
        }
      }
    }
    begin = t;
  }
  return out;
}

double top(const std::vector<double> & v, std::size_t begin, std::size_t end)
{
  return *std::max_element(
    v.begin() + static_cast<std::ptrdiff_t>(begin),
    v.begin() + static_cast<std::ptrdiff_t>(std::min(end, v.size())));
}

std::vector<double> fused(Components & c, const StreamRecording & s)
{
  const auto m = c.score(s);
  std::vector<double> out(m.rows, 0.0);
  for (std::size_t t = 0; t < m.rows; ++t) {
    for (std::size_t i = 0; i < m.cols; ++i) {
      out[t] = std::max(out[t], m(t, i) / c.scale()[i]);
    }
  }
  return out;
}

double chi_square(Generator & g, int df)
{
  double s = 0.0;
  for (int i = 0; i < df; ++i) {
    const double z = g.standard_normal();
    s += z * z;
  }
  return s;
}

}  // namespace

std::array<double, 3> leave_one_session_out(
  const std::vector<RobotRecording> & r, std::size_t splits)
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
  std::array<double, 2> alarmed{};
  std::array<double, 2> total{};
  double events = 0.0;
  Generator g(17);
  for (const auto & held : order) {
    std::vector<std::string> others;
    std::vector<bool> moving;
    for (const auto & s : order) {
      if (s == held) {
        continue;
      }
      others.push_back(s);
      bool m = false;
      for (std::size_t i = 0; i < r.size(); ++i) {
        m = m || (r[i].session == s && walk[i]);
      }
      moving.push_back(m);
    }
    const auto valid = phm_explore::valid_splits(moving);
    for (std::size_t k = 0; k < splits; ++k) {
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
        if (r[i].session != held) {
          continue;
        }
        std::vector<uint8_t> alarm;
        for (double v : rule.ratio(parts.score(stream[i]), stream[i].mode)) {
          alarm.push_back(v > 1.0 ? 1 : 0);
        }
        const double n = static_cast<double>(phm_bench::alarm_events(alarm, 0).size());
        const std::size_t kind = walk[i] ? 0 : 1;
        total[kind] += 1.0;
        alarmed[kind] += n > 0.0 ? 1.0 : 0.0;
        events += n;
      }
    }
  }
  return {alarmed[0] / total[0], alarmed[1] / total[1], events / std::max(1.0, alarmed[0] + alarmed[1])};
}

Tables recorded(const std::vector<RobotRecording> & recordings, int threads)
{
  std::vector<std::string> order;
  std::map<std::string, std::vector<const RobotRecording *>> session;
  std::map<std::string, const RobotRecording *> walk;
  for (const auto & r : recordings) {
    if (session[r.session].empty()) {
      order.push_back(r.session);
    }
    session[r.session].push_back(&r);
    if (std::any_of(r.cmd.data.begin(), r.cmd.data.end(), [](double v) {return v != 0.0;})) {
      walk[r.session] = &r;
    }
  }
  std::map<const RobotRecording *, StreamRecording> stream;
  for (const auto & r : recordings) {
    stream[&r] = judged_stream(r);
  }
  std::vector<std::string> walks;
  for (const auto & s : order) {
    if (walk.count(s) > 0) {
      walks.push_back(s);
    }
  }

  struct Config
  {
    std::size_t test;
    std::set<std::size_t> fit;
    std::set<std::size_t> limit;
    bool alarm = false;
    int events = 0;
    double detection = 0.0;
  };
  std::vector<Config> configs;
  for (std::size_t test = 0; test < walks.size(); ++test) {
    int all = 1;
    for (std::size_t i = 0; i < walks.size(); ++i) {
      all *= 3;
    }
    for (int code = 0; code < all; ++code) {  // each other walk: unused, fit or limit
      Config c;
      c.test = test;
      bool ok = true;
      int rest = code;
      for (std::size_t i = 0; i < walks.size(); ++i, rest /= 3) {
        const int role = rest % 3;
        ok = ok && (i != test || role == 0);
        if (role == 1) {
          c.fit.insert(i);
        } else if (role == 2) {
          c.limit.insert(i);
        }
      }
      if (ok && !c.limit.empty()) {
        configs.push_back(std::move(c));
      }
    }
  }
  std::vector<std::vector<Episode>> faults(walks.size());
  phm_explore::parallel_for(
    walks.size(), threads, [&](std::size_t i) {faults[i] = episodes(*walk.at(walks[i]));});
  phm_explore::parallel_for(
    configs.size(), threads, [&](std::size_t k) {
      Config & c = configs[k];
      Refs fit;
      Refs limit;
      for (const auto & s : order) {
        const auto w = static_cast<std::size_t>(std::find(walks.begin(), walks.end(), s) - walks.begin());
        for (const auto * r : session.at(s)) {
          if (w == walks.size() || c.fit.count(w) > 0) {
            fit.push_back(&stream.at(r));
          } else if (c.limit.count(w) > 0) {
            limit.push_back(&stream.at(r));
          }
        }
      }
      Components parts(fit, 4);
      double l = 0.0;
      for (const auto * r : limit) {
        const auto v = fused(parts, *r);
        l = std::max(l, top(v, 0, v.size()));
      }
      const auto clean = fused(parts, stream.at(walk.at(walks[c.test])));
      std::vector<uint8_t> alarm;
      for (double v : clean) {
        alarm.push_back(v > l ? 1 : 0);
      }
      c.events = static_cast<int>(phm_bench::alarm_events(alarm, 0).size());
      c.alarm = c.events > 0;
      std::map<std::size_t, std::pair<double, double>> cells;
      for (const auto & e : faults[c.test]) {
        const auto v = fused(parts, e.stream);
        auto & cell = cells[e.cell];
        cell.second += 1.0;
        cell.first += top(v, e.begin, e.end) > l && !(top(clean, e.begin - 1, e.end) > l) ? 1.0 : 0.0;
      }
      for (const auto & [key, v] : cells) {
        c.detection += v.first / v.second / static_cast<double>(cells.size());
      }
    });

  Tables out;
  std::ostringstream o;
  o << "data,walks_fitted,walks_setting_limit,allowed_by_frozen_rule,configurations,tested_walks,"
    "distinct_limit_sets,mean_jaccard_of_limit_sets,alarm_share,one_over_n_plus_1,events_per_hour,"
    "detection,detection_lowest_walk,detection_highest_walk\n";
  for (std::size_t f = 3; f-- > 0; ) {
    for (std::size_t n = 1; n + f <= 3; ++n) {
      std::vector<const Config *> use;
      for (const auto & c : configs) {
        if (c.fit.size() == f && c.limit.size() == n) {
          use.push_back(&c);
        }
      }
      std::set<std::set<std::size_t>> sets;
      std::array<std::pair<double, double>, 8> by_walk{};
      double alarm = 0.0;
      double events = 0.0;
      double hours = 0.0;
      double hit = 0.0;
      for (const auto * c : use) {
        sets.insert(c->limit);
        by_walk[c->test].first += c->detection;
        by_walk[c->test].second += 1.0;
        alarm += c->alarm ? 1.0 : 0.0;
        events += c->events;
        hours += static_cast<double>(stream.at(walk.at(walks[c->test])).x.rows) * 0.02 / 3600.0;
        hit += c->detection;
      }
      double jaccard = 0.0;
      double pairs = 0.0;
      for (auto a = sets.begin(); a != sets.end(); ++a) {
        for (auto b = std::next(a); b != sets.end(); ++b) {
          double both = 0.0;
          for (std::size_t x : *a) {
            both += static_cast<double>(b->count(x));
          }
          jaccard += both / (static_cast<double>(a->size() + b->size()) - both);
          pairs += 1.0;
        }
      }
      double lo = 1.0;
      double hi = 0.0;
      for (std::size_t w = 0; w < walks.size(); ++w) {
        lo = std::min(lo, by_walk[w].first / by_walk[w].second);
        hi = std::max(hi, by_walk[w].first / by_walk[w].second);
      }
      const double k = static_cast<double>(use.size());
      o << "recorded," << f << ',' << n << ',' << (f >= 2 ? "yes" : "no") << ',' << use.size() << ',' <<
        walks.size() << ',' << sets.size() << ',' << fixed(jaccard / pairs, 2) << ',' <<
        fixed(alarm / k, 3) << ',' << fixed(1.0 / (static_cast<double>(n) + 1.0), 3) << ',' <<
        fixed(events / hours, 0) << ',' << fixed(hit / k, 3) << ',' << fixed(lo, 3) << ',' <<
        fixed(hi, 3) << '\n';
    }
  }
  out["recorded_learning_curve.csv"] = o.str();

  // --- Variance components of the standing score ---
  std::vector<double> s0;
  std::vector<double> later;
  std::vector<double> moving;
  for (std::size_t held = 0; held < order.size(); ++held) {
    Refs fit;
    for (std::size_t s = 0; s < order.size(); ++s) {
      for (const auto * r : session.at(order[s])) {
        if (s != held) {
          fit.push_back(&stream.at(r));
        }
      }
    }
    Components parts(fit, 4);
    for (const auto * r : session.at(order[held])) {
      const auto v = fused(parts, stream.at(r));
      if (walk.count(order[held]) > 0 && walk.at(order[held]) == r) {
        moving.push_back(std::log2(top(v, 0, v.size())));
      } else {
        (held == 0 ? s0 : later).push_back(std::log2(top(v, 0, 50)));
      }
    }
  }
  const auto stats = [](const std::vector<double> & v) {
      double m = 0.0;
      double s = 0.0;
      for (double x : v) {
        m += x / static_cast<double>(v.size());
      }
      for (double x : v) {
        s += (x - m) * (x - m);
      }
      return std::make_pair(m, s);
    };
  const auto [m0, ss0] = stats(s0);
  const auto [m1, ss1] = stats(later);
  const auto [mw, ssw] = stats(moving);
  (void)mw;
  const int d0 = static_cast<int>(s0.size()) - 1;
  const int d1 = static_cast<int>(later.size()) - 1;
  const int dw = static_cast<int>(moving.size()) - 1;
  const double n0 = static_cast<double>(s0.size());
  const double n1 = static_cast<double>(later.size());
  Generator g(31);
  std::array<std::vector<double>, 5> draw;
  for (int i = 0; i < 100000; ++i) {
    const double rec = ss0 / chi_square(g, d0);
    const double both = ss1 / chi_square(g, d1);
    const double ses = std::max(0.0, both - rec);
    draw[0].push_back(std::sqrt(rec));
    draw[1].push_back(std::sqrt(ses));
    draw[2].push_back(ses / (ses + rec));
    draw[3].push_back(
      m0 - m1 + g.standard_normal() * std::sqrt(ses * (1.0 + 1.0 / n1) + rec * (1.0 / n0 + 1.0 / n1)));
    draw[4].push_back(std::sqrt(ssw / chi_square(g, dw)));
  }
  const double rec = ss0 / d0;
  const double ses = std::max(0.0, ss1 / d1 - rec);
  std::ostringstream v;
  v << "data,quantity,recordings,estimate,lo,hi\n";
  const auto line = [&](const std::string & name, std::size_t n, double value, std::size_t i) {
      v << "recorded," << name << ',' << n << ',' << fixed(value, 2) << ',' <<
        fixed(quantile(draw[i], 0.025), 2) << ',' << fixed(quantile(draw[i], 0.975), 2) << '\n';
    };
  line("standing: sd between recordings of one session (log2)", s0.size(), std::sqrt(rec), 0);
  line("standing: sd between sessions of one day (log2)", s0.size() + later.size(), std::sqrt(ses), 1);
  line("standing: correlation within a session", s0.size() + later.size(), ses / (ses + rec), 2);
  line("standing: 10-06 minus 10-17, day and session together (log2)", s0.size() + later.size(), m0 - m1, 3);
  line("walking: total sd, recording and session together (log2)", moving.size(), std::sqrt(ssw / dw), 4);
  out["recorded_variance.csv"] = v.str();
  const auto shape = leave_one_session_out(recordings, 8);
  out["recorded_shape.csv"] = "data,walks_alarmed,stands_alarmed,events_per_alarmed_recording\nrecorded," +
    fixed(shape[0], 3) + "," + fixed(shape[1], 3) + "," + fixed(shape[2], 2) + "\n";
  return out;
}

}  // namespace phm_sample_size
