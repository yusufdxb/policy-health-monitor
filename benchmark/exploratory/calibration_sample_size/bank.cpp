// Copyright 2026 Yusuf Guenena. MIT License.
#include "bank.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "calibration_transfer.hpp"

namespace phm_sample_size
{

using phm_core::StreamRecording;
using phm_core::numpy_random::Generator;

namespace
{

double lg(double v) {return std::log2(std::max(v, 1e-6));}

double largest(const std::vector<double> & v, std::size_t begin, std::size_t end)
{
  return lg(
    *std::max_element(
      v.begin() + static_cast<std::ptrdiff_t>(begin), v.begin() + static_cast<std::ptrdiff_t>(end)));
}

std::size_t index_of(const std::string & n)
{
  const auto & names = phm_bench::DetectorBank::names();
  return static_cast<std::size_t>(std::find(names.begin(), names.end(), n) - names.begin());
}

std::vector<double> log_scores(const phm_bench::Trace & t)
{
  std::vector<double> v;
  for (double x : t.score) {
    v.push_back(lg(x));
  }
  return v;
}

int count_events(
  const std::vector<double> & score, const std::vector<uint8_t> * existing, double limit)
{
  std::vector<uint8_t> alarm(score.size());
  for (std::size_t t = 0; t < alarm.size(); ++t) {
    alarm[t] = score[t] > limit || (existing != nullptr && (*existing)[t] != 0) ? 1 : 0;
  }
  return static_cast<int>(phm_bench::alarm_events(alarm, kWarm).size());
}

}  // namespace

int exact_events(
  const std::vector<phm_bench::Trace> & clean, std::size_t d, double log2_limit, bool silent)
{
  return count_events(
    log_scores(clean[index_of(d == 0 ? "fusion_all" : "fusion_baselines")]),
    silent ? nullptr : &clean[index_of("existing_combined")].alarm, log2_limit);
}

Scored score_recording(
  const std::vector<phm_bench::Trace> & clean, const std::vector<uint8_t> & mode, bool grids)
{
  const auto & all = clean[index_of("fusion_all")].score;
  const auto & base = clean[index_of("fusion_baselines")].score;
  Scored s;
  for (std::size_t k = 0; k < kLengths.size(); ++k) {
    s.top[k] = largest(all, kWarm, k + 1 == kLengths.size() ? all.size() : std::min(all.size(), kLengths[k]));
  }
  s.base = largest(base, kWarm, base.size());
  s.existing = static_cast<int>(
    phm_bench::alarm_events(clean[index_of("existing_combined")].alarm, kWarm).size());
  s.standing = mode[static_cast<std::size_t>(
        std::max_element(all.begin() + kWarm, all.end()) - all.begin())] == 0;
  const std::array<std::vector<double>, 2> logs = {
    log_scores(clean[index_of("fusion_all")]), log_scores(clean[index_of("fusion_baselines")])};
  const std::array<double, 2> highest = {s.top[3], s.base};
  const auto & existing = clean[index_of("existing_combined")].alarm;
  for (int g = 0; grids && g < kGrid; ++g) {
    const double l = kLow + g * kStep;
    const auto n = [&](std::size_t d, bool silent) {
        if (highest[d] <= l) {
          return static_cast<uint8_t>(silent ? 0 : std::min(255, s.existing));
        }
        return static_cast<uint8_t>(
          std::min(255, count_events(logs[d], silent ? nullptr : &existing, l)));
      };
    s.events.push_back(n(0, false));
    s.events_alone.push_back(n(0, true));
    s.events_base.push_back(n(1, false));
    s.events_base_alone.push_back(n(1, true));
  }
  return s;
}

std::vector<std::size_t> fault_onsets(const phm_core::Matrix & cmd)
{
  std::vector<std::size_t> out;
  std::size_t begin = kWarm;
  for (std::size_t t = begin + 1; t <= cmd.rows; ++t) {
    if (t < cmd.rows && std::equal(cmd.row(t), cmd.row(t) + cmd.cols, cmd.row(t - 1))) {
      continue;
    }
    const std::size_t onset = (begin + t) / 2;
    if (t - begin >= 60 && cmd.rows - onset >= 40) {
      out.push_back(onset);
    }
    begin = t;
  }
  return out;
}

std::vector<Episode> fault_episodes(
  phm_bench::DetectorBank & bank, const phm_bench::PolicyMlp & policy,
  const phm_bench::RobotRecording & r, const phm_core::StreamRecording & stream,
  const std::vector<phm_bench::Trace> & clean, std::size_t onset,
  const std::function<uint64_t(std::size_t)> & seed_of_fault)
{
  phm_bench::DetectorBank::State state = bank.start();
  bank.advance(stream, &state, onset);
  const std::size_t all = index_of("fusion_all");
  const std::size_t base = index_of("fusion_baselines");
  const std::size_t existing = index_of("existing_combined");
  const std::size_t end = std::min(r.x.rows, onset + kHorizon);
  std::vector<Episode> eps;
  std::size_t cell = 0;
  const auto & specs = phm_bench::fault_specs();
  for (std::size_t f = 0; f < specs.size(); ++f) {
    if (specs[f].exact_hold || specs[f].synthetic_only) {
      continue;
    }
    for (double v : specs[f].severities) {
      phm_bench::RobotRecording bad;
      bad.session = r.session;
      bad.x = r.x.slice_rows(0, end);
      bad.gravity = r.gravity.slice_rows(0, end);
      bad.cmd = r.cmd.slice_rows(0, end);
      bad.action = r.action.slice_rows(0, end);
      if (phm_explore::inject(bad.x, {specs[f].name, v, onset, end, seed_of_fault(f)})) {
        const auto h =
          bank.resume(phm_bench::to_stream_after(bad, policy, stream, onset), state, clean);
        Episode e;
        e.cell = cell;
        e.peak[0] = largest(h[all].score, onset, end);
        e.peak[1] = largest(h[base].score, onset, end);
        e.twin[0] = largest(clean[all].score, onset - 1, end);
        e.twin[1] = largest(clean[base].score, onset - 1, end);
        for (std::size_t t = onset - 1; t < end; ++t) {
          e.existing = e.existing || (t >= onset && h[existing].alarm[t] != 0);
          e.existing_twin = e.existing_twin || clean[existing].alarm[t] != 0;
        }
        eps.push_back(e);
      }
      ++cell;
    }
  }
  return eps;
}

World make_world(uint64_t seed, bool matched)
{
  const uint64_t first = seed;
  const auto policy = phm_bench::synthetic_policy();
  std::vector<StreamRecording> fit;
  for (std::size_t i = 0; i < 8; ++i) {
    auto r = phm_bench::simulate_session(seed++, kTicks).recording;
    r.session = i < 4 ? "fit1" : "fit2";
    fit.push_back(phm_bench::to_stream(r, policy));
  }
  auto any = phm_bench::simulate_session(seed++, kTicks).recording;
  phm_bench::DetectorBank bank(fit, {phm_bench::to_stream(any, policy)}, phm_bench::EvalConfig());
  World w;
  for (std::size_t i = 0; i < kLimit + kTest; ++i) {
    const auto r = phm_bench::simulate_session(seed++, kTicks).recording;
    const auto stream = phm_bench::to_stream(r, policy);
    const auto clean = bank.run(stream);
    (i < kLimit ? w.limit : w.test).push_back(score_recording(clean, stream.mode, i >= kLimit));
    if (i >= kLimit && w.faults.size() < kFaulted) {
      Generator g(seed);
      const std::size_t onset = 500 + static_cast<std::size_t>(g.random() * 2000.0);
      w.faults.push_back(
        fault_episodes(
          bank, policy, r, stream, clean, onset, [seed](std::size_t f) {return 7919ull * (f + 1) + seed;}));
    }
  }
  // Added later; own seeds, so that everything above stays as it was.
  for (std::size_t i = 0; i < kCampaign + kLonger; ++i) {
    const bool is_long = i >= kCampaign;
    const auto r =
      phm_bench::simulate_session(first + 400 + i, is_long ? 2 * kTicks : kTicks).recording;
    const auto stream = phm_bench::to_stream(r, policy);
    const auto clean = bank.run(stream);
    if (matched && i < kMatched) {
      w.matched.emplace_back();
      for (const std::size_t onset : fault_onsets(r.cmd)) {
        const uint64_t own = first + 1000003ull * (i + 1);
        w.matched.back().add(
          fault_episodes(
            bank, policy, r, stream, clean, onset,
            [own](std::size_t f) {return own + 7919ull * (f + 1);}));
      }
      w.matched.back().accumulate();
    }
    (is_long ? w.longer : w.campaign).push_back(score_recording(clean, stream.mode, !is_long));
    for (std::size_t k = 0; !is_long && k < 5; ++k) {
      const double limit = w.limit[(7 * i + k) % kLimit].top[3];
      ++w.grid_checked;
      w.grid_differs += events_at(w.campaign.back(), limit, true) != exact_events(clean, 0, limit, true);
    }
  }
  return w;
}

void CellCounts::add(const std::vector<Episode> & episodes)
{
  for (const auto & e : episodes) {
    n[e.cell] += 1;
    for (std::size_t d = 0; d < 2; ++d) {
      // Detected for limits from the twin's peak (included) to the fault's (excluded).
      const auto at = [](double v) {
          return std::max(0, std::min(kSteps, static_cast<int>(std::ceil((v - kBottom) / kWidth - 1e-9))));
        };
      const int from = at(e.twin[d]);
      const int to = at(e.peak[d]);
      if (to > from) {
        hits[d][static_cast<std::size_t>(from) * kCells + e.cell] += 1;
        hits[d][static_cast<std::size_t>(to) * kCells + e.cell] -= 1;
      }
    }
  }
}

void CellCounts::accumulate()
{
  for (auto & h : hits) {
    for (std::size_t i = kCells; i < h.size(); ++i) {
      h[i] = static_cast<int16_t>(h[i] + h[i - kCells]);
    }
  }
}

double matched_detection(
  const World & w, std::size_t d, double limit, const std::array<std::size_t, 20> & recordings,
  const std::array<double, 20> & effect)
{
  std::array<int, CellCounts::kCells> hit{};
  std::array<int, CellCounts::kCells> n{};
  for (std::size_t i = 0; i < 20; ++i) {
    const CellCounts & c = w.matched[recordings[i]];
    const int g = static_cast<int>(
      std::floor((limit - effect[i] - CellCounts::kBottom) / CellCounts::kWidth + 0.5));
    const int16_t * h = c.hits[d].data() +
      static_cast<std::size_t>(std::max(0, std::min(CellCounts::kSteps - 1, g))) * CellCounts::kCells;
    for (std::size_t k = 0; k < CellCounts::kCells; ++k) {
      hit[k] += h[k];
      n[k] += c.n[k];
    }
  }
  double sum = 0.0;
  double cells = 0.0;
  for (std::size_t k = 0; k < CellCounts::kCells; ++k) {
    if (n[k] > 0) {
      sum += static_cast<double>(hit[k]) / n[k];
      cells += 1.0;
    }
  }
  return sum / cells;
}

int events_at(const Scored & s, double log2_limit, bool silent)
{
  const int g = static_cast<int>(std::lround((log2_limit - kLow) / kStep));
  return (silent ? s.events_alone : s.events)[static_cast<std::size_t>(
        std::max(0, std::min(kGrid - 1, g)))];
}

// Mean over fault cells, detector `d` or the existing ones; `effect` is the
// log2 score multiplier of each faulted recording.
double detection(
  const World & w, std::size_t d, double limit, const std::function<double(std::size_t)> & effect,
  bool silent)
{
  std::array<double, 60> hit{};
  std::array<double, 60> n{};
  for (std::size_t i = 0; i < w.faults.size(); ++i) {
    const double l = limit - effect(i);
    for (const auto & e : w.faults[i]) {
      n[e.cell] += 1.0;
      const bool by_existing = !silent && e.existing;
      const bool before = !silent && e.existing_twin;
      hit[e.cell] += (e.peak[d] > l || by_existing) && !(e.twin[d] > l || before) ? 1.0 : 0.0;
    }
  }
  double s = 0.0;
  double cells = 0.0;
  for (std::size_t c = 0; c < n.size(); ++c) {
    if (n[c] > 0.0) {
      s += hit[c] / n[c];
      cells += 1.0;
    }
  }
  return s / cells;
}

std::vector<std::size_t> sample(Generator & g, std::size_t from, std::size_t n)
{
  std::vector<std::size_t> v(from);
  for (std::size_t i = 0; i < from; ++i) {
    v[i] = i;
  }
  for (std::size_t i = 0; i < n; ++i) {
    std::swap(v[i], v[i + std::min(from - i - 1, static_cast<std::size_t>(g.random() * static_cast<double>(from - i)))]);
  }
  v.resize(n);
  return v;
}

}  // namespace phm_sample_size
