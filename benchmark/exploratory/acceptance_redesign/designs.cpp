// Copyright 2026 Yusuf Guenena. MIT License.
#include "designs.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

#include "../calibration_sample_size/designs.hpp"

namespace phm_redesign
{

using phm_core::numpy_random::Generator;

namespace
{

constexpr double kFixedGainSd = 0.035;  // between pairs, for worlds without faults

std::size_t pick(Generator & g, std::size_t n)
{
  return std::min(n - 1, static_cast<std::size_t>(g.random() * static_cast<double>(n)));
}

std::vector<std::size_t> without_replacement(Generator & g, std::size_t from, std::size_t n)
{
  std::vector<std::size_t> v(from);
  for (std::size_t i = 0; i < from; ++i) {
    v[i] = i;
  }
  for (std::size_t i = 0; i < n; ++i) {
    std::swap(v[i], v[i + pick(g, from - i)]);
  }
  v.resize(n);
  return v;
}

// The rank-th largest value.
double largest(std::vector<double> v, std::size_t rank)
{
  std::nth_element(
    v.begin(), v.begin() + static_cast<std::ptrdiff_t>(rank - 1), v.end(), std::greater<double>());
  return v[rank - 1];
}

struct DayEffects
{
  double day = 0.0;
  std::array<double, 2> fit{};
  std::vector<double> threshold;  // per restart
  double test(std::size_t recording) const   // 8 fitting, then 12 threshold recordings
  {
    return day + (recording < 8 ? fit[recording / 4] : threshold[(recording - 8) / 4]);
  }
};
DayEffects draw_day(const Scenario & s, std::size_t restarts, Generator & g)
{
  DayEffects d;
  d.day = s.day * g.standard_normal();
  for (double & x : d.fit) {
    x = s.restart * g.standard_normal();
  }
  for (std::size_t i = 0; i < std::max<std::size_t>(3, restarts); ++i) {
    d.threshold.push_back(s.restart * g.standard_normal());
  }
  return d;
}

// `n` threshold recordings, 4 per restart, `rank` of the largest.
void set_limits(Transfer * t, const DayEffects & d, std::size_t n, std::size_t rank, Generator & g)
{
  std::vector<double> all;
  std::vector<double> stand;
  std::vector<double> move;
  std::vector<double> simple;
  const auto recs = without_replacement(g, t->world->limit.size(), n);
  for (std::size_t i = 0; i < n; ++i) {
    const Recording & r = t->world->limit[recs[i]];
    const double e = d.day + d.threshold[(i / 4) % d.threshold.size()];
    all.push_back(r.top + e);
    stand.push_back(r.top_stand + e);
    move.push_back(r.top_move + e);
    simple.push_back(r.simple + e);
  }
  t->stand = t->move = largest(all, rank);
  if (t->simple < -1e8) {  // by mode
    t->stand = largest(stand, rank);
    t->move = largest(move, rank);
  }
  t->simple = largest(simple, rank);
}

int split_events(
  const Campaigns & c, std::size_t i, double shift, bool simple)
{
  return simple ? simple_events(c.transfers[i], shift) :
         candidate_events(c.transfers[i], shift, c.design == kByMode);
}

std::vector<int> solve(const Campaigns & c, double lambda, bool simple, uint64_t seed)
{
  const std::size_t n = c.transfers.size();
  const auto mean = [&](double shift) {
      double e = 0.0;
      for (std::size_t i = 0; i < n; ++i) {
        e += split_events(c, i, shift, simple);
      }
      return e / (static_cast<double>(n) * kHoursPerTransfer);
    };
  double lo = -7.0;
  double hi = 5.0;
  for (int i = 0; i < 16; ++i) {
    const double mid = 0.5 * (lo + hi);
    (mean(mid) < lambda ? lo : hi) = mid;
  }
  const double below = mean(lo);
  const double above = mean(hi);
  const double share = above > below ? (lambda - below) / (above - below) : 1.0;
  Generator g(seed);
  std::vector<int> events;
  for (std::size_t i = 0; i < n; ++i) {
    events.push_back(split_events(c, i, g.random() < share ? hi : lo, simple));
  }
  return events;
}

// One campaign: each day is tested with thresholds from all other days, so a
// day's effects and recordings are drawn once and used in both roles.
void leave_one_day_out(
  Campaigns * out, const Worlds & worlds, const Scenario & s, Generator & g, bool with_gain)
{
  const std::size_t days = out->days;
  const World * w = worlds[pick(g, worlds.size())];
  std::vector<std::size_t> recs;
  if (days <= 10) {
    recs = without_replacement(g, w->test.size(), 20 * days);
  } else {  // the pool is too small: no repeats within a day only
    for (std::size_t day = 0; day < days; ++day) {
      const auto r = without_replacement(g, w->test.size(), 20);
      recs.insert(recs.end(), r.begin(), r.end());
    }
  }
  std::vector<DayEffects> effects;
  for (std::size_t day = 0; day < days; ++day) {
    effects.push_back(draw_day(s, 3, g));
  }
  const std::size_t n = 12 * (days - 1);
  const std::size_t rank = out->design == kLeaveOutMax ? 1 :
    n + 1 - static_cast<std::size_t>(std::ceil((static_cast<double>(n) + 1.0) * 12.0 / 13.0 - 1e-9));
  for (std::size_t day = 0; day < days; ++day) {
    std::vector<double> all;
    std::vector<double> simple;
    for (std::size_t other = 0; other < days; ++other) {
      for (std::size_t i = 8; other != day && i < 20; ++i) {
        const Recording & r = w->test[recs[20 * other + i]];
        all.push_back(r.top + effects[other].test(i));
        simple.push_back(r.simple + effects[other].test(i));
      }
    }
    Transfer t;
    t.world = w;
    t.stand = t.move = largest(all, rank);
    t.simple = largest(simple, rank);
    for (std::size_t i = 0; i < 20; ++i) {
      t.test[i] = static_cast<uint16_t>(recs[20 * day + i]);
      t.effect[i] = static_cast<float>(effects[day].test(i) + s.shift);
    }
    out->gain.push_back(with_gain ? gain_of(t, g, &out->detection) : 0.0);
    out->transfers.push_back(t);
  }
}

std::size_t tested_days(Design d)
{
  return d == kSequential ? 16 : d == kPooledDays ? 8 : 10;
}

int count_of(const std::vector<int> & events, std::size_t first, std::size_t n)
{
  int s = 0;
  for (std::size_t i = 0; i < n; ++i) {
    s += events[first + i];
  }
  return s;
}

constexpr std::array<std::size_t, 3> kLookPairs = {3, 5, 8};
constexpr std::array<double, 3> kLookLevel = {0.01, 0.015, 0.025};

bool futile(int events, std::size_t pairs)
{
  return events / (2.0 * static_cast<double>(pairs) * kHoursPerTransfer) > 12.0;
}

}  // namespace

// ---------------------------------------------------------------------------
const std::vector<Scenario> & assumed()
{
  static const std::vector<Scenario> s = {{0.0, 0.0, 0.0}, {0.25, 0.0, 0.0}, {0.0, 0.25, 0.0}, {0.25, 0.25, 0.0}};
  return s;
}

double t_quantile(std::size_t df, double level)
{
  static const std::map<std::pair<std::size_t, int>, double> t = {
    {{4, 50}, 2.131847}, {{7, 50}, 1.894579}, {{2, 10}, 6.964557}, {{4, 15}, 3.297630},
    {{7, 25}, 2.364624}, {{9, 50}, 1.833113}};
  const auto it = t.find({df, static_cast<int>(std::lround(level * 1000.0))});
  if (it == t.end()) {
    throw std::invalid_argument("t quantile: not tabulated");
  }
  return it->second;
}

bool mean_above(const std::vector<double> & x, double null, double level)
{
  const double n = static_cast<double>(x.size());
  double m = 0.0;
  double s = 0.0;
  for (double v : x) {
    m += v / n;
  }
  for (double v : x) {
    s += (v - m) * (v - m) / (n - 1.0);
  }
  return m - t_quantile(x.size() - 1, level) * std::sqrt(s / n) > null;
}

// Detection of the candidate minus that of the simple limits, over 20 of the
// faulted recordings, as the mean over fault cells.
double gain_of(const Transfer & t, Generator & g, double * detection)
{
  if (t.world->faults.empty()) {
    return kFixedGainSd * std::sqrt(2.0) * g.standard_normal();
  }
  std::array<int, kCells> n{};
  std::array<int, kCells> mine{};
  std::array<int, kCells> theirs{};
  for (std::size_t i = 0; i < 20; ++i) {
    const float stand = static_cast<float>(t.stand) - t.effect[i];
    const float move = static_cast<float>(t.move) - t.effect[i];
    const float simple = static_cast<float>(t.simple) - t.effect[i];
    for (const auto & e : t.world->faults[pick(g, t.world->faults.size())]) {
      ++n[e.cell];
      mine[e.cell] += (e.stand > stand || e.move > move) &&
        !(e.clean_stand > stand || e.clean_move > move) ? 1 : 0;
      theirs[e.cell] += e.simple > simple && !(e.clean_simple > simple) ? 1 : 0;
    }
  }
  double sum = 0.0;
  double cells = 0.0;
  double found = 0.0;
  for (std::size_t c = 0; c < kCells; ++c) {
    if (n[c] > 0) {
      sum += static_cast<double>(mine[c] - theirs[c]) / n[c];
      found += static_cast<double>(mine[c]) / n[c];
      cells += 1.0;
    }
  }
  if (detection != nullptr) {
    *detection += found / cells;
  }
  return sum / cells;
}

int candidate_events(const Transfer & t, double shift, bool by_mode, Curve curve)
{
  int n = 0;
  for (std::size_t i = 0; i < 20; ++i) {
    const Recording & r = t.world->test[t.test[i]];
    const double off = t.effect[i] + shift;
    n += by_mode ? r.at(kStand, t.stand - off) + r.at(kMove, t.move - off) : r.at(curve, t.stand - off);
  }
  return n;
}

int simple_events(const Transfer & t, double shift, Curve curve)
{
  int n = 0;
  for (std::size_t i = 0; i < 20; ++i) {
    n += t.world->test[t.test[i]].at(curve, t.simple - t.effect[i] - shift);
  }
  return n;
}

Campaigns draw_campaigns(
  Design d, const Worlds & worlds, const Scenario & s, std::size_t campaigns, uint64_t seed,
  std::size_t days, bool with_gain)
{
  Generator g(seed);
  Campaigns out;
  out.design = d;
  out.days = days > 0 ? days : tested_days(d);
  for (std::size_t c = 0; c < campaigns; ++c) {
    if (d == kLeaveOut || d == kLeaveOutMax) {
      leave_one_day_out(&out, worlds, s, g, with_gain);
      continue;
    }
    if (d == kPooledDays) {
      // One detector and ten days of 20 recordings; from day 3 on a day is
      // tested with the threshold recordings of all days before it.
      const World * w = worlds[pick(g, worlds.size())];
      const auto recs = without_replacement(g, w->test.size(), 200);
      std::vector<double> all;
      std::vector<double> simple;
      for (std::size_t day = 0; day < 10; ++day) {
        const DayEffects e = draw_day(s, 3, g);
        if (day >= 2) {
          Transfer t;
          t.world = w;
          const std::size_t n = all.size();
          const auto rank = n + 1 - static_cast<std::size_t>(
            std::ceil((static_cast<double>(n) + 1.0) * 12.0 / 13.0 - 1e-9));
          t.stand = t.move = largest(all, std::max<std::size_t>(1, rank));
          t.simple = largest(simple, std::max<std::size_t>(1, rank));
          for (std::size_t i = 0; i < 20; ++i) {
            t.test[i] = static_cast<uint16_t>(recs[20 * day + i]);
            t.effect[i] = static_cast<float>(e.test(i) + s.shift);
          }
          out.gain.push_back(with_gain ? gain_of(t, g, &out.detection) : 0.0);
          out.transfers.push_back(t);
        }
        for (std::size_t i = 8; i < 20; ++i) {
          const Recording & r = w->test[recs[20 * day + i]];
          all.push_back(r.top + e.test(i));
          simple.push_back(r.simple + e.test(i));
        }
      }
      continue;
    }
    const std::size_t restarts = d == kQuantile ? 6 : 3;
    for (std::size_t pair = 0; pair < out.days / 2; ++pair) {
      const std::array<DayEffects, 2> day = {draw_day(s, restarts, g), draw_day(s, restarts, g)};
      double gain = 0.0;
      for (std::size_t k = 0; k < 2; ++k) {
        Transfer t;
        t.world = worlds[pick(g, worlds.size())];
        t.simple = d == kByMode ? -1e9 : 0.0;
        set_limits(&t, day[k], 4 * restarts, d == kQuantile ? 2 : 1, g);
        const auto recs = without_replacement(g, t.world->test.size(), 20);
        for (std::size_t i = 0; i < 20; ++i) {
          t.test[i] = static_cast<uint16_t>(recs[i]);
          t.effect[i] = static_cast<float>(day[1 - k].test(i) + s.shift);
        }
        gain += with_gain ? 0.5 * gain_of(t, g, &out.detection) : 0.0;
        out.transfers.push_back(t);
      }
      out.gain.push_back(gain);
    }
  }
  out.detection /= static_cast<double>(out.transfers.size());
  return out;
}

double rate(const Campaigns & c, double shift)
{
  double e = 0.0;
  for (std::size_t i = 0; i < c.transfers.size(); ++i) {
    e += split_events(c, i, shift, false);
  }
  return e / (static_cast<double>(c.transfers.size()) * kHoursPerTransfer);
}

std::vector<int> events_at_rate(const Campaigns & c, double lambda, uint64_t seed)
{
  return solve(c, lambda, false, seed);
}
std::vector<int> simple_at_rate(const Campaigns & c, double lambda, uint64_t seed)
{
  return solve(c, lambda, true, seed);
}

CriticalCounts critical_counts(Design d, const Worlds & worlds, std::size_t campaigns)
{
  CriticalCounts out;
  if (d == kRegistered || d == kPaired) {
    return out;
  }
  std::vector<std::vector<int>> events;
  for (std::size_t i = 0; i < assumed().size(); ++i) {
    const auto c = draw_campaigns(d, worlds, assumed()[i], campaigns, 9100 + i);
    events.push_back(events_at_rate(c, 12.0, 77 + i));
  }
  const std::size_t days = tested_days(d);
  if (d != kSequential) {
    // Largest count that is reached or undercut in at most 5 percent.
    out.rate = 1000;
    for (const auto & e : events) {
      std::vector<int> total;
      for (std::size_t c = 0; c < campaigns; ++c) {
        total.push_back(count_of(e, c * days, days));
      }
      std::sort(total.begin(), total.end());
      const auto k = static_cast<std::size_t>(0.05 * static_cast<double>(campaigns));
      out.rate = std::min(out.rate, total[k] - 1);  // at most k campaigns lie below total[k]
    }
    return out;
  }
  double level = 0.0;
  for (std::size_t look = 0; look < kLookPairs.size(); ++look) {
    level += kLookLevel[look];
    out.looks[look] = 1000;
    for (const auto & e : events) {
      // Campaigns still running, by their count at this look.
      std::vector<int> running;
      std::size_t accepted = 0;
      for (std::size_t c = 0; c < campaigns; ++c) {
        bool over = false;
        for (std::size_t before = 0; before < look && !over; ++before) {
          const int n = count_of(e, c * days, 2 * kLookPairs[before]);
          accepted += n <= out.looks[before] ? 1 : 0;
          over = n <= out.looks[before] || futile(n, kLookPairs[before]);
        }
        if (!over) {
          running.push_back(count_of(e, c * days, 2 * kLookPairs[look]));
        }
      }
      std::sort(running.begin(), running.end());
      const double room = level * static_cast<double>(campaigns) - static_cast<double>(accepted);
      const auto k = static_cast<std::size_t>(std::max(0.0, room));
      out.looks[look] = std::min(out.looks[look], k < running.size() ? running[k] - 1 : 1000);
    }
  }
  return out;
}

Verdicts judge(
  const Campaigns & c, const std::vector<int> & events, const std::vector<int> & simple,
  double delta, const CriticalCounts & critical,
  const std::map<const World *, double> * own_gain)
{
  double mean_gain = 0.0;
  for (double v : c.gain) {
    mean_gain += v / static_cast<double>(c.gain.size());
  }
  const std::size_t gains = one_detector(c.design) ? c.days : c.days / 2;
  const std::size_t campaigns = c.transfers.size() / c.days;
  const double w = 1.0 / static_cast<double>(campaigns);
  Verdicts v;
  for (std::size_t k = 0; k < campaigns; ++k) {
    const double centre = own_gain == nullptr ? mean_gain : own_gain->at(c.transfers[k * c.days].world);
    std::vector<double> gain;
    for (std::size_t p = 0; p < gains; ++p) {
      gain.push_back(c.gain[k * gains + p] - centre + delta);
    }
    const std::size_t first = k * c.days;
    bool events_ok = false;
    bool gain_ok = false;
    double days = static_cast<double>(c.days);
    if (c.design == kRegistered) {
      std::vector<phm_sample_size::PairResult> pairs(gains);
      for (std::size_t p = 0; p < gains; ++p) {
        pairs[p].gain = gain[p];
        for (std::size_t t = 0; t < 2; ++t) {
          pairs[p].candidate[t] = events[first + 2 * p + t];
          pairs[p].comparator[t] = simple[first + 2 * p + t];
        }
      }
      const auto o = phm_sample_size::decide(pairs);
      const auto f = phm_sample_size::failed_criteria(pairs);
      gain_ok = o.won_all && !f.small_gain;
      events_ok = !f.pooled && !f.transfers && !f.first_pair;
      v.accept += o.keep ? w : 0.0;
      days = o.stop1 ? 2.0 : o.stop2 ? 6.0 : days;
    } else if (c.design == kSequential) {
      bool done = false;
      for (std::size_t look = 0; look < kLookPairs.size() && !done; ++look) {
        const std::size_t p = kLookPairs[look];
        const int n = count_of(events, first, 2 * p);
        const bool low = n <= critical.looks[look];
        const bool better = mean_above({gain.begin(), gain.begin() + static_cast<std::ptrdiff_t>(p)}, 0.0, kLookLevel[look]);
        events_ok = events_ok || low;
        gain_ok = gain_ok || better;
        done = (low && better) || futile(n, p) || look + 1 == kLookPairs.size();
        days = 2.0 * static_cast<double>(p);
        v.accept += low && better ? w : 0.0;
      }
    } else {
      gain_ok = mean_above(gain, 0.0, 0.05);
      if (c.design == kPaired) {
        std::vector<double> room;  // margin minus the paired difference
        for (std::size_t p = 0; p < gains; ++p) {
          double diff = 0.0;
          for (std::size_t t = 0; t < 2; ++t) {
            diff += events[first + 2 * p + t] - simple[first + 2 * p + t];
          }
          room.push_back(3.0 - diff / (2.0 * kHoursPerTransfer));
        }
        events_ok = mean_above(room, 0.0, 0.05);
      } else {
        events_ok = count_of(events, first, c.days) <= critical.rate;
      }
      v.accept += events_ok && gain_ok ? w : 0.0;
    }
    v.events_ok += events_ok ? w : 0.0;
    v.gain_ok += gain_ok ? w : 0.0;
    v.tested_days += days * w;
  }
  return v;
}

Cost cost(Design d)
{
  Cost c;
  c.recordings_per_day = d == kQuantile ? 32 : 20;
  c.restarts_per_day = d == kQuantile ? 8 : 5;
  c.batteries_per_day = (c.recordings_per_day + 11) / 12 - 1;
  c.days = d == kSequential ? 16 : 10;
  c.hours_per_day = (4.9 * static_cast<double>(c.recordings_per_day) + 30.0 +
    5.0 * (static_cast<double>(c.restarts_per_day) - 3.0) +
    10.0 * static_cast<double>(c.batteries_per_day)) / 60.0;
  return c;
}

const char * design_name(Design d)
{
  static const std::array<const char *, kDesigns> n = {
    "R registered", "A rate test", "B quantile of 24", "C pooled days", "D by mode",
    "E sequential", "F paired", "G1 leave one day out", "G2 leave one day out, largest"};
  return n[d];
}

}  // namespace phm_redesign
