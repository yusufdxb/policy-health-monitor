// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. Part 1 of PROTOCOL.md: when, where and why the frozen fusion
// alarms on held-out healthy development sessions.
#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "calibration_transfer.hpp"
#include "parallel.hpp"
#include "phm_core/format.hpp"
#include "phm_core/numerics.hpp"
#include "phm_core/numpy_random.hpp"

namespace phm_explore
{

using phm_bench::kDq;
using phm_bench::kJoints;
using phm_bench::kQ;
using phm_core::fmt::fixed;
using phm_core::quantile;

namespace
{

const std::vector<std::string> kPhases = {
  "stand_recording", "walk_standing_before", "walk_ramp_up", "walk_steady", "walk_ramp_down",
  "walk_first_second_after_stop", "walk_standing_after"};

// Phase of every judged tick, as an index into kPhases.
std::vector<std::size_t> phases(const RobotRecording & r)
{
  double top = 0.0;
  for (std::size_t t = 0; t < r.cmd.rows; ++t) {
    top = std::max(top, std::abs(r.cmd(t, 0)));
  }
  std::vector<std::size_t> out;
  std::size_t stop = 0;
  bool steady = false;
  bool moved = false;
  for (std::size_t t = 0; t < r.cmd.rows; ++t) {
    const double v = std::abs(r.cmd(t, 0));
    std::size_t p = 0;
    if (top > 0.0) {
      if (v > 0.0) {
        steady = steady || v == top;
        moved = true;
        stop = t + 1;
        p = !steady ? 2 : v == top ? 3 : 4;
      } else {
        p = !moved ? 1 : t - stop < phm_bench::kSettle ? 5 : 6;
      }
    }
    if (t >= kWarmup) {
      out.push_back(p);
    }
  }
  return out;
}

std::string channel_name(std::size_t j)
{
  static const char * type[] = {"hip", "thigh", "calf"};
  if (j < kQ) {
    return std::string("gyro_") + "xyz"[j];
  }
  const std::size_t m = j < kDq ? j - kQ : j - kDq;
  return std::string(j < kDq ? "q_" : "dq_") + type[m / 4] + std::to_string(m % 4);
}

StreamRecording one_channel(const StreamRecording & r, const std::vector<std::size_t> & x, bool action)
{
  StreamRecording s = r;
  s.x = Matrix(r.x.rows, x.size());
  s.a = Matrix(r.x.rows, 1);
  for (std::size_t t = 0; t < r.x.rows; ++t) {
    for (std::size_t j = 0; j < x.size(); ++j) {
      s.x(t, j) = r.x(t, x[j]);
    }
    s.a(t, 0) = action ? r.a(t, x[0] - kQ) : 0.0;
  }
  return s;
}

// Channel with the largest score of a per-channel component at tick t; empty
// for components that mix channels.
std::string channel_at(
  std::size_t component, const Refs & fit, const StreamRecording & r, std::size_t t)
{
  const std::string & name = component_names()[component];
  const bool joint = name == "kinematic_residual" || name == "command_tracking";
  if (name == "mahalanobis_sensor" || name == "state_action_residual" || name == "repeat_fraction") {
    return "mixed";
  }
  double best = -1.0;
  std::string at;
  for (std::size_t j = 0; j < (joint ? kJoints : phm_bench::kSensors); ++j) {
    phm_core::SignalLayout l;
    l.q = {0};
    l.dq = {1};
    const phm_core::DetectorPtr d =
      name == "baseline_zscore" ? phm_core::make_zscore() :
      name == "baseline_rate_limit" ? phm_core::make_rate_limit() :
      name == "baseline_cusum" ? phm_core::make_cusum() :
      name == "saturation" ? phm_core::make_saturation() :
      name == "roughness" ? phm_core::make_roughness() :
      name == "kinematic_residual" ? phm_core::make_kinematic_residual(l) :
      phm_core::make_command_tracking(l);
    const std::vector<std::size_t> x =
      joint ? std::vector<std::size_t>{kQ + j, kDq + j} : std::vector<std::size_t>{j};
    std::vector<StreamRecording> one;
    for (const auto * f : fit) {
      one.push_back(one_channel(*f, x, joint));
    }
    Refs refs;
    for (const auto & o : one) {
      refs.push_back(&o);
    }
    d->fit(refs);
    const double s = d->score(one_channel(r, x, joint))[t];
    if (s > best) {
      best = s;
      at = channel_name(x[0]);
    }
  }
  return at;
}

double mean(const std::vector<double> & v)
{
  double s = 0.0;
  for (double x : v) {
    s += x / static_cast<double>(v.size());
  }
  return s;
}

double sd(const std::vector<double> & v)
{
  const double m = mean(v);
  double s = 0.0;
  for (double x : v) {
    s += (x - m) * (x - m);
  }
  return std::sqrt(s / std::max(1.0, static_cast<double>(v.size()) - 1.0));
}

double spearman(const std::vector<double> & a, const std::vector<double> & b)
{
  const auto rank = [](const std::vector<double> & v) {
      std::vector<double> r;
      for (double x : v) {
        double below = 0.0;
        for (double y : v) {
          below += y < x ? 1.0 : y == x ? 0.5 : 0.0;
        }
        r.push_back(below);
      }
      return r;
    };
  const auto x = rank(a);
  const auto y = rank(b);
  double c = 0.0;
  for (std::size_t i = 0; i < x.size(); ++i) {
    c += (x[i] - mean(x)) * (y[i] - mean(y));
  }
  return c / (static_cast<double>(x.size()) - 1.0) / (sd(x) * sd(y));
}

// Ticks before the first command, where every recording stands still.
bool standing_before(std::size_t phase) {return phase < 2;}

}  // namespace

Tables diagnose(const std::vector<RobotRecording> & recordings, int threads)
{
  const std::size_t n = recordings.size();
  std::vector<StreamRecording> stream;
  std::vector<std::vector<std::size_t>> phase;
  std::vector<std::string> order;
  std::vector<std::size_t> session;
  std::vector<bool> walk;
  std::vector<std::string> label;
  for (const auto & r : recordings) {
    stream.push_back(judged_stream(r));
    phase.push_back(phases(r));
    if (std::find(order.begin(), order.end(), r.session) == order.end()) {
      order.push_back(r.session);
    }
    session.push_back(static_cast<std::size_t>(
        std::find(order.begin(), order.end(), r.session) - order.begin()));
    walk.push_back(phase.back().back() != 0);
    const auto same = std::count(session.begin(), session.end(), session.back());
    label.push_back("S" + std::to_string(session.back()) + static_cast<char>('a' + same - 1));
  }

  struct Case  // one held-out recording under one split
  {
    std::size_t recording;
    double ratio = 0.0;
    std::array<double, 4> oracle{};   // none, location, scale, both
    std::vector<double> without;      // ratio with one component left out
    std::vector<double> alone;        // and with only that one
    std::size_t same_kind = 0;        // threshold recordings
    std::size_t all = 0;
    std::vector<std::array<std::string, 4>> events;  // phase, component, channel, time
    double weight = 0.0;
  };
  std::vector<Case> cases;
  std::mutex mutex;
  for (std::size_t held = 0; held < order.size(); ++held) {
    std::vector<std::size_t> others;
    std::vector<bool> moving;
    for (std::size_t s = 0; s < order.size(); ++s) {
      if (s != held) {
        others.push_back(s);
        bool m = false;
        for (std::size_t i = 0; i < n; ++i) {
          m = m || (session[i] == s && walk[i]);
        }
        moving.push_back(m);
      }
    }
    const auto splits = valid_splits(moving);
    parallel_for(
      splits.size(), threads, [&](std::size_t k) {
        Refs fit;
        Refs threshold;
        std::array<std::size_t, 2> kind{};
        std::vector<double> before(phm_bench::kSensors, 0.0);
        double before_n = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
          const auto at = std::find(others.begin(), others.end(), session[i]);
          if (at == others.end()) {
            continue;
          }
          const bool in_fit = (splits[k] >> (at - others.begin()) & 1) != 0;
          (in_fit ? fit : threshold).push_back(&stream[i]);
          kind[walk[i] ? 1 : 0] += in_fit ? 0 : 1;
          for (std::size_t t = 0; in_fit && t < stream[i].x.rows; ++t) {
            if (standing_before(phase[i][t])) {
              before_n += 1.0;
              for (std::size_t j = 0; j < before.size(); ++j) {
                before[j] += stream[i].x(t, j);
              }
            }
          }
        }
        Components c(fit, 4);
        const Rule rule = make_rule(kFrozen, c, fit, threshold);
        // Calibration median of the fused score per mode.
        std::array<std::vector<double>, 2> bulk;
        std::vector<Matrix> limit_scores;
        for (const auto * r : threshold) {
          limit_scores.push_back(c.score(*r));
          const auto v = rule.ratio(limit_scores.back(), r->mode);
          for (std::size_t t = 0; t < v.size(); ++t) {
            bulk[r->mode[t]].push_back(v[t]);
          }
        }
        const std::size_t parts = c.scale().size();
        // Largest member score / scale, leaving out or keeping only member i.
        const auto top = [&](const Matrix & s, std::size_t i, bool only) {
            double best = 0.0;
            for (std::size_t t = 0; t < s.rows; ++t) {
              for (std::size_t p = 0; p < parts; ++p) {
                if ((p == i) == only) {
                  best = std::max(best, s(t, p) / c.scale()[p]);
                }
              }
            }
            return best;
          };
        const auto scaled = [&](const std::vector<double> & v, const std::vector<uint8_t> & mode) {
            std::array<std::vector<double>, 2> own;
            for (std::size_t t = 0; t < v.size(); ++t) {
              own[mode[t]].push_back(v[t]);
            }
            std::array<double, 2> gain{1.0, 1.0};
            for (std::size_t m = 0; m < 2; ++m) {
              if (!own[m].empty()) {
                gain[m] = quantile(bulk[m], 0.5) / quantile(own[m], 0.5);
              }
            }
            double best = 0.0;
            for (std::size_t t = 0; t < v.size(); ++t) {
              best = std::max(best, v[t] * gain[mode[t]]);
            }
            return best;
          };
        for (std::size_t i = 0; i < n; ++i) {
          if (session[i] != held) {
            continue;
          }
          Case e;
          e.recording = i;
          e.same_kind = kind[walk[i] ? 1 : 0];
          e.all = threshold.size();
          e.weight = 1.0 / static_cast<double>(splits.size());
          const Matrix scores = c.score(stream[i]);
          const auto v = rule.ratio(scores, stream[i].mode);
          e.ratio = *std::max_element(v.begin(), v.end());

          StreamRecording moved = stream[i];
          std::vector<double> own(before.size(), 0.0);
          double own_n = 0.0;
          for (std::size_t t = 0; t < moved.x.rows; ++t) {
            if (standing_before(phase[i][t])) {
              own_n += 1.0;
              for (std::size_t j = 0; j < own.size(); ++j) {
                own[j] += moved.x(t, j);
              }
            }
          }
          for (std::size_t t = 0; t < moved.x.rows; ++t) {
            for (std::size_t j = 0; j < own.size(); ++j) {
              moved.x(t, j) += before[j] / before_n - own[j] / own_n;
            }
          }
          const auto located = rule.ratio(c.score(moved), moved.mode);
          e.oracle = {e.ratio, *std::max_element(located.begin(), located.end()),
            scaled(v, stream[i].mode), scaled(located, stream[i].mode)};

          for (const bool only : {false, true}) {
            for (std::size_t p = 0; p < parts; ++p) {
              std::vector<double> maxima;
              for (const auto & s : limit_scores) {
                maxima.push_back(top(s, p, only));
              }
              (only ? e.alone : e.without).push_back(
                top(scores, p, only) /
                std::max(1e-9, phm_core::recording_threshold(maxima, 0.1666).threshold));
            }
          }
          std::vector<uint8_t> alarm;
          for (double x : v) {
            alarm.push_back(x > 1.0 ? 1 : 0);
          }
          for (std::size_t t : phm_bench::alarm_events(alarm, 0)) {
            std::size_t worst = 0;
            for (std::size_t p = 1; p < parts; ++p) {
              if (scores(t, p) / c.scale()[p] > scores(t, worst) / c.scale()[worst]) {
                worst = p;
              }
            }
            const std::size_t left = v.size() - 1 - t;
            e.events.push_back(
              {kPhases[phase[i][t]], component_names()[worst], channel_at(worst, fit, stream[i], t),
                t < 50 ? "first_judged_second" : left < 25 ? "last_half_second" : "between"});
          }
          const std::lock_guard<std::mutex> lock(mutex);
          cases.push_back(std::move(e));
        }
      });
  }

  Tables out;
  // --- Per recording ---
  std::ostringstream rec;
  rec << "recording,kind,judged_s,splits,alarm_rate,log2_ratio_p10,log2_ratio_median,log2_ratio_p90\n";
  std::vector<double> stand_length;
  std::vector<double> stand_ratio;
  std::vector<double> day_order;
  std::vector<double> day_ratio;
  std::vector<double> median_log(n);
  for (std::size_t i = 0; i < n; ++i) {
    std::vector<double> l;
    double hit = 0.0;
    for (const auto & e : cases) {
      if (e.recording == i) {
        l.push_back(std::log2(std::max(1e-6, e.ratio)));
        hit += e.ratio > 1.0 ? 1.0 : 0.0;
      }
    }
    median_log[i] = quantile(l, 0.5);
    rec << label[i] << ',' << (walk[i] ? "walk" : "stand") << ',' <<
      fixed(static_cast<double>(stream[i].x.rows) * phm_bench::kTick, 1) << ',' << l.size() << ',' <<
      fixed(hit / static_cast<double>(l.size()), 3) << ',' << fixed(quantile(l, 0.1), 2) << ',' <<
      fixed(median_log[i], 2) << ',' << fixed(quantile(l, 0.9), 2) << '\n';
    if (!walk[i]) {
      stand_length.push_back(static_cast<double>(stream[i].x.rows));
      stand_ratio.push_back(median_log[i]);
      if (session[i] > 0) {
        day_order.push_back(static_cast<double>(session[i]));
        day_ratio.push_back(median_log[i]);
      }
    }
  }
  out["recordings.csv"] = rec.str();

  std::ostringstream tr;
  tr << "relation,n,spearman\n";
  tr << "standing: judged length against median log ratio," << stand_length.size() << ',' <<
    fixed(spearman(stand_length, stand_ratio), 2) << '\n';
  tr << "standing on 10-17: session order (= falling battery) against median log ratio," <<
    day_order.size() << ',' << fixed(spearman(day_order, day_ratio), 2) << '\n';
  out["trends.csv"] = tr.str();

  // --- Alarm events, each split weighted so that a held-out session counts once ---
  std::map<std::pair<std::string, std::string>, double> events;
  double total = 0.0;
  for (const auto & e : cases) {
    for (const auto & v : e.events) {
      total += e.weight;
      events[{"phase", v[0]}] += e.weight;
      events[{"component", v[1]}] += e.weight;
      events[{"component_channel", v[1] + ":" + v[2]}] += e.weight;
      events[{walk[e.recording] ? "time_in_walk" : "time_in_stand", v[3]}] += e.weight;
      events[{"recording_kind", walk[e.recording] ? "walk" : "stand"}] += e.weight;
      events[{"day", session[e.recording] == 0 ? "10-06" : "10-17"}] += e.weight;
    }
  }
  std::map<std::pair<std::string, std::string>, double> hours;
  for (std::size_t i = 0; i < n; ++i) {
    for (std::size_t t = 0; t < stream[i].x.rows; ++t) {
      const double h = phm_bench::kTick / 3600.0;
      const std::size_t left = stream[i].x.rows - 1 - t;
      hours[{"phase", kPhases[phase[i][t]]}] += h;
      hours[{walk[i] ? "time_in_walk" : "time_in_stand",
          t < 50 ? "first_judged_second" : left < 25 ? "last_half_second" : "between"}] += h;
      hours[{"recording_kind", walk[i] ? "walk" : "stand"}] += h;
      hours[{"day", session[i] == 0 ? "10-06" : "10-17"}] += h;
    }
  }
  for (const auto & [key, h] : hours) {
    events[key] += 0.0;
  }
  std::ostringstream ev;
  ev << "factor,value,judged_s,events_per_split,share_of_events,events_per_hour\n";
  for (const auto & [key, e] : events) {
    const auto h = hours.find(key);
    ev << key.first << ',' << key.second << ',' <<
      (h == hours.end() ? "" : fixed(h->second * 3600.0, 1)) << ',' << fixed(e, 3) << ',' <<
      fixed(e / total, 3) << ',' << (h == hours.end() ? "" : fixed(e / h->second, 0)) << '\n';
  }
  out["events.csv"] = ev.str();

  // --- Observed rate against the rank bound ---
  std::map<std::tuple<std::string, std::size_t, std::size_t>, std::pair<double, double>> ranks;
  for (const auto & e : cases) {
    const std::string kind = walk[e.recording] ? "walk" : "stand";
    for (const std::size_t all : {std::size_t{0}, e.all}) {  // 0: pooled over the total
      auto & r = ranks[{kind, e.same_kind, all}];
      r.first += e.ratio > 1.0 ? 1.0 : 0.0;
      r.second += 1.0;
    }
  }
  const auto expected = [](std::size_t k) {
      return phm_core::recording_threshold(std::vector<double>(k, 1.0), 0.1666).alpha;
    };
  std::ostringstream ra;
  ra << "kind,threshold_recordings_same_kind,threshold_recordings_all,cases,alarm_rate,"
    "rank_bound_same_kind,rank_bound_all\n";
  for (const auto & [key, r] : ranks) {
    const auto & [kind, same, all] = key;
    ra << kind << ',' << same << ',' << (all == 0 ? "any" : std::to_string(all)) << ',' <<
      fixed(r.second, 0) << ',' << fixed(r.first / r.second, 3) << ',' <<
      (same == 0 ? "" : fixed(expected(same), 3)) << ',' <<
      (all == 0 ? "" : fixed(expected(all), 3)) << '\n';
  }
  out["rank_bound.csv"] = ra.str();

  // --- Oracles and leave-one-component-out, as recording alarm rates ---
  std::ostringstream o;
  o << "kind,change,alarm_rate,change_from_frozen\n";
  for (const std::string kind : {"stand", "walk", "all"}) {
    const auto rate = [&](const std::function<double(const Case &)> & fn) {
        double hit = 0.0;
        double w = 0.0;
        for (const auto & e : cases) {
          if (kind == "all" || walk[e.recording] == (kind == "walk")) {
            hit += fn(e) > 1.0 ? e.weight : 0.0;
            w += e.weight;
          }
        }
        return hit / w;
      };
    const double frozen = rate([](const Case & e) {return e.ratio;});
    const auto line = [&](const std::string & name, double r) {
        o << kind << ',' << name << ',' << fixed(r, 3) << ',' << fixed(r - frozen, 3) << '\n';
      };
    line("frozen", frozen);
    line("oracle_location", rate([](const Case & e) {return e.oracle[1];}));
    line("oracle_scale", rate([](const Case & e) {return e.oracle[2];}));
    line("oracle_location_and_scale", rate([](const Case & e) {return e.oracle[3];}));
    for (std::size_t p = 0; p < component_names().size(); ++p) {
      line("without_" + component_names()[p], rate([p](const Case & e) {return e.without[p];}));
    }
    for (std::size_t p = 0; p < component_names().size(); ++p) {
      line("only_" + component_names()[p], rate([p](const Case & e) {return e.alone[p];}));
    }
  }
  out["interventions.csv"] = o.str();

  // Intervals for the oracle changes, resampling the held-out sessions.
  std::ostringstream oi;
  oi << "change,change_from_frozen,lo,hi\n";
  const std::array<const char *, 4> changes = {
    "", "oracle_location", "oracle_scale", "oracle_location_and_scale"};
  for (std::size_t k = 1; k < changes.size(); ++k) {
    std::vector<double> hit(order.size(), 0.0);
    std::vector<double> weight(order.size(), 0.0);
    for (const auto & e : cases) {
      hit[session[e.recording]] +=
        e.weight * ((e.oracle[k] > 1.0 ? 1.0 : 0.0) - (e.ratio > 1.0 ? 1.0 : 0.0));
      weight[session[e.recording]] += e.weight;
    }
    phm_core::numpy_random::Generator g(21);
    std::vector<double> draws;
    double total_hit = 0.0;
    double total_weight = 0.0;
    for (std::size_t s = 0; s < order.size(); ++s) {
      total_hit += hit[s];
      total_weight += weight[s];
    }
    for (int b = 0; b < 10000; ++b) {
      double h = 0.0;
      double w = 0.0;
      for (std::size_t i = 0; i < order.size(); ++i) {
        const auto s = std::min(
          order.size() - 1,
          static_cast<std::size_t>(g.random() * static_cast<double>(order.size())));
        h += hit[s];
        w += weight[s];
      }
      draws.push_back(h / w);
    }
    oi << changes[k] << ',' << fixed(total_hit / total_weight, 3) << ',' <<
      fixed(quantile(draws, 0.025), 3) << ',' << fixed(quantile(draws, 0.975), 3) << '\n';
  }
  out["interventions_interval.csv"] = oi.str();

  // --- Channels: where a session stands, how much it moves, how heavy the tail is ---
  std::ostringstream ch;
  ch << "channel,within_recording_sd,between_recording_sd_S0,between_session_sd_10_17,"
    "day_difference,between_session_over_within,log2_sd_between_sessions,median_peak_z,max_peak_z\n";
  for (std::size_t j = 0; j < phm_bench::kSensors; ++j) {
    std::vector<double> s0;
    std::vector<double> later;
    std::vector<double> within;
    std::vector<double> log_sd;
    std::vector<double> peak;
    for (std::size_t i = 0; i < n; ++i) {
      if (walk[i] || stream[i].x.rows < 60) {  // one standing recording per session of 10-17
        continue;
      }
      std::vector<double> v;
      for (std::size_t t = 0; t < stream[i].x.rows; ++t) {
        v.push_back(stream[i].x(t, j));
      }
      (session[i] == 0 ? s0 : later).push_back(mean(v));
      within.push_back(sd(v) * sd(v));
      log_sd.push_back(std::log2(sd(v)));
      double z = 0.0;
      for (double x : v) {
        z = std::max(z, std::abs(x - mean(v)) / sd(v));
      }
      peak.push_back(z);
    }
    const double w = std::sqrt(mean(within));
    ch << channel_name(j) << ',' << fixed(w, 5) << ',' << fixed(sd(s0), 5) << ',' <<
      fixed(sd(later), 5) << ',' << fixed(mean(s0) - mean(later), 5) << ',' <<
      fixed(sd(later) / w, 2) << ',' << fixed(sd(log_sd), 2) << ',' <<
      fixed(quantile(peak, 0.5), 1) << ',' << fixed(*std::max_element(peak.begin(), peak.end()), 1) <<
      '\n';
  }
  out["channels.csv"] = ch.str();
  return out;
}

}  // namespace phm_explore
