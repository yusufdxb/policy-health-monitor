// Copyright 2026 Yusuf Guenena. MIT License.
#include "worlds.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

#include "bank.hpp"
#include "calibration_transfer.hpp"
#include "phm_bench/fault_eval.hpp"
#include "phm_core/numpy_random.hpp"

namespace phm_redesign
{

using phm_core::numpy_random::Generator;

namespace
{

constexpr std::size_t kTicks = 3000;
constexpr std::size_t kWarm = 50;
constexpr uint32_t kVersion = 3;

double lg(double v) {return std::log2(std::max(v, 1e-6));}

std::size_t index_of(const std::string & n)
{
  const auto & names = phm_bench::DetectorBank::names();
  return static_cast<std::size_t>(std::find(names.begin(), names.end(), n) - names.begin());
}

struct Peaks
{
  double stand = lg(0.0);
  double move = lg(0.0);
  double simple = lg(0.0);
};
Peaks peaks(
  const std::vector<phm_bench::Trace> & t, const std::vector<uint8_t> & mode, std::size_t begin,
  std::size_t end)
{
  static const std::size_t all = index_of("fusion_all");
  static const std::size_t base = index_of("fusion_baselines");
  Peaks p;
  for (std::size_t k = begin; k < end; ++k) {
    double & m = mode[k] != 0 ? p.move : p.stand;
    m = std::max(m, lg(t[all].score[k]));
    p.simple = std::max(p.simple, lg(t[base].score[k]));
  }
  return p;
}

Recording keep(
  const std::vector<phm_bench::Trace> & t, const std::vector<uint8_t> & mode, bool curves)
{
  const std::size_t n = mode.size();
  const Peaks p = peaks(t, mode, kWarm, n);
  Recording r;
  r.top_stand = static_cast<float>(p.stand);
  r.top_move = static_cast<float>(p.move);
  r.top = std::max(r.top_stand, r.top_move);
  r.simple = static_cast<float>(p.simple);
  if (!curves) {
    return r;
  }
  r.events.assign(kCurves * kGrid, 0);
  const auto & existing = t[index_of("existing_combined")].alarm;
  const int standing_alarms = static_cast<int>(phm_bench::alarm_events(existing, kWarm).size());
  std::array<std::vector<double>, 2> score;
  for (std::size_t k = 0; k < n; ++k) {
    score[0].push_back(lg(t[index_of("fusion_all")].score[k]));
    score[1].push_back(lg(t[index_of("fusion_baselines")].score[k]));
  }
  std::vector<uint8_t> alarm(n);
  for (std::size_t c = 0; c < kCurves; ++c) {
    const bool simple = c == kSimple || c == kSimpleOr;
    const bool with = c == kCandidateOr || c == kSimpleOr;
    const double top = simple ? p.simple : c == kStand ? p.stand : c == kMove ? p.move : r.top;
    for (int g = 0; g < kGrid; ++g) {
      const double l = kLow + g * kStep;
      int events = with ? standing_alarms : 0;
      if (top > l) {
        for (std::size_t k = 0; k < n; ++k) {
          const bool counts = c == kStand ? mode[k] == 0 : c == kMove ? mode[k] != 0 : true;
          alarm[k] = (counts && score[simple ? 1 : 0][k] > l) || (with && existing[k] != 0) ? 1 : 0;
        }
        events = static_cast<int>(phm_bench::alarm_events(alarm, kWarm).size());
      }
      r.events[c * kGrid + static_cast<std::size_t>(g)] = static_cast<uint8_t>(std::min(255, events));
    }
  }
  return r;
}

template<typename T>
void put(std::ofstream & f, const T & v) {f.write(reinterpret_cast<const char *>(&v), sizeof(T));}
template<typename T>
void get(std::ifstream & f, T & v) {f.read(reinterpret_cast<char *>(&v), sizeof(T));}

}  // namespace

int Recording::at(Curve c, double log2_limit) const
{
  const int g = static_cast<int>(std::lround((log2_limit - kLow) / kStep));
  return events[c * kGrid + static_cast<std::size_t>(std::max(0, std::min(kGrid - 1, g)))];
}

namespace
{

struct Injected                // one fault from its onset to 2 s later
{
  std::size_t cell;            // of the non-exact faults, in the order of the list
  std::size_t fault;
  std::size_t severity;
  std::size_t onset;
  std::size_t end;
  const std::vector<phm_bench::Trace> & clean;
  const std::vector<uint8_t> & clean_mode;
  const std::vector<phm_bench::Trace> & faulted;
  const std::vector<uint8_t> & mode;
};

// All faults at all onsets of the next recording. Exact holds have no cell and
// are visited only on request.
void visit_faults(
  phm_bench::DetectorBank & bank, const phm_bench::PolicyMlp & policy, uint64_t * seed,
  bool exact_holds, const std::function<void(const Injected &)> & visit)
{
  const auto & specs = phm_bench::fault_specs();
  const uint64_t own = 1000003ull * (*seed + 1);
  const auto r = phm_bench::simulate_session((*seed)++, kTicks).recording;
  const auto s = phm_bench::to_stream(r, policy);
  const auto clean = bank.run(s);
  phm_bench::DetectorBank::State state = bank.start();
  for (const std::size_t onset : phm_sample_size::fault_onsets(r.cmd)) {
    bank.advance(s, &state, onset);
    const std::size_t end = std::min(r.x.rows, onset + 100);
    std::size_t cell = 0;
    for (std::size_t f = 0; f < specs.size(); ++f) {
      if (specs[f].synthetic_only || (specs[f].exact_hold && !exact_holds)) {
        continue;
      }
      for (std::size_t k = 0; k < specs[f].severities.size(); ++k) {
        phm_bench::RobotRecording bad = r;
        bad.x = r.x.slice_rows(0, end);
        bad.gravity = r.gravity.slice_rows(0, end);
        bad.cmd = r.cmd.slice_rows(0, end);
        bad.action = r.action.slice_rows(0, end);
        if (phm_explore::inject(
            bad.x, {specs[f].name, specs[f].severities[k], onset, end, own + 7919ull * (f + 1)}))
        {
          const auto b = phm_bench::to_stream_after(bad, policy, s, onset);
          visit({specs[f].exact_hold ? kCells : cell, f, k, onset, end, clean, s.mode, bank.resume(b, state, clean), b.mode});
        }
        cell += specs[f].exact_hold ? 0 : 1;
      }
    }
  }
}

phm_bench::DetectorBank fitted_bank(uint64_t * seed, const phm_bench::PolicyMlp & policy)
{
  std::vector<phm_core::StreamRecording> fit;
  for (std::size_t i = 0; i < 8; ++i) {
    auto r = phm_bench::simulate_session((*seed)++, kTicks).recording;
    r.session = i < 4 ? "fit1" : "fit2";
    fit.push_back(phm_bench::to_stream(r, policy));
  }
  const auto threshold = phm_bench::simulate_session((*seed)++, kTicks).recording;
  return phm_bench::DetectorBank(
    fit, {phm_bench::to_stream(threshold, policy)}, phm_bench::EvalConfig());
}

}  // namespace

std::vector<Timed> timed_faults(uint64_t seed, const World & w, const std::vector<double> & log2_limits)
{
  const auto policy = phm_bench::synthetic_policy();
  phm_bench::DetectorBank bank = fitted_bank(&seed, policy);
  seed += w.limit.size() + w.test.size();
  static const std::size_t all = index_of("fusion_all");
  std::vector<Timed> out;
  for (const auto & known : w.faults) {
    std::size_t next = 0;
    visit_faults(
      bank, policy, &seed, true, [&](const Injected & x) {
        Timed t;
        t.fault = x.fault;
        t.severity = x.severity;
        const Peaks before = peaks(x.clean, x.clean_mode, x.onset - 1, x.end);
        const double clean = std::max(before.stand, before.move);
        for (double limit : log2_limits) {
          double at = -1.0;
          for (std::size_t k = x.onset; k < x.end && at < 0.0 && !(clean > limit); ++k) {
            at = lg(x.faulted[all].score[k]) > limit ? static_cast<double>(k - x.onset) * 0.02 : -1.0;
          }
          t.seconds.push_back(at);
        }
        if (x.cell < kCells) {  // the same episode as in the first scoring
          const Episode & e = known.at(next++);
          const Peaks after = peaks(x.faulted, x.mode, x.onset, x.end);
          if (e.cell != x.cell || e.stand != static_cast<float>(after.stand) || e.move != static_cast<float>(after.move)) {
            throw std::runtime_error("a fault differs from the stored one");
          }
        }
        out.push_back(std::move(t));
      });
    if (next != known.size()) {
      throw std::runtime_error("faults are missing");
    }
  }
  return out;
}

World simulate_world(uint64_t seed, std::size_t test_pool, bool peaks_only)
{
  const auto policy = phm_bench::synthetic_policy();
  const auto draw = [&seed]() {return phm_bench::simulate_session(seed++, kTicks).recording;};
  phm_bench::DetectorBank bank = fitted_bank(&seed, policy);
  World w;
  for (std::size_t i = 0; i < kLimitPool + test_pool; ++i) {
    const auto s = phm_bench::to_stream(draw(), policy);
    (i < kLimitPool ? w.limit : w.test).push_back(keep(bank.run(s), s.mode, i >= kLimitPool && !peaks_only));
  }
  for (std::size_t i = 0; !peaks_only && i < kFaulted; ++i) {
    std::vector<Episode> eps;
    visit_faults(
      bank, policy, &seed, false, [&eps](const Injected & x) {
        const Peaks before = peaks(x.clean, x.clean_mode, x.onset - 1, x.end);
        const Peaks after = peaks(x.faulted, x.mode, x.onset, x.end);
        eps.push_back(
          {static_cast<uint8_t>(x.cell), static_cast<float>(after.stand),
            static_cast<float>(after.move), static_cast<float>(after.simple),
            static_cast<float>(before.stand), static_cast<float>(before.move),
            static_cast<float>(before.simple)});
      });
    w.faults.push_back(std::move(eps));
  }
  return w;
}

void write_world(const std::string & path, const World & w)
{
  const std::string part = path + ".part";
  {
    std::ofstream f(part, std::ios::binary);
    put(f, kVersion);
    for (const auto * set : {&w.limit, &w.test}) {
      put(f, static_cast<uint32_t>(set->size()));
      for (const auto & r : *set) {
        put(f, r.top);
        put(f, r.top_stand);
        put(f, r.top_move);
        put(f, r.simple);
        put(f, static_cast<uint32_t>(r.events.size()));
        f.write(reinterpret_cast<const char *>(r.events.data()), static_cast<std::streamsize>(r.events.size()));
      }
    }
    put(f, static_cast<uint32_t>(w.faults.size()));
    for (const auto & e : w.faults) {
      put(f, static_cast<uint32_t>(e.size()));
      for (const auto & x : e) {
        put(f, x);
      }
    }
    if (!f) {
      throw std::runtime_error("cannot write " + part);
    }
  }
  std::filesystem::rename(part, path);  // an interrupted run leaves no half file
}

World read_world(const std::string & path)
{
  std::ifstream f(path, std::ios::binary);
  uint32_t version = 0;
  get(f, version);
  if (!f || version != kVersion) {
    throw std::runtime_error(path + ": not a world of this version");
  }
  World w;
  for (auto * set : {&w.limit, &w.test}) {
    uint32_t n = 0;
    get(f, n);
    set->resize(n);
    for (auto & r : *set) {
      uint32_t size = 0;
      get(f, r.top);
      get(f, r.top_stand);
      get(f, r.top_move);
      get(f, r.simple);
      get(f, size);
      r.events.resize(size);
      f.read(reinterpret_cast<char *>(r.events.data()), size);
    }
  }
  uint32_t n = 0;
  get(f, n);
  w.faults.resize(n);
  for (auto & e : w.faults) {
    uint32_t size = 0;
    get(f, size);
    e.resize(size);
    for (auto & x : e) {
      get(f, x);
    }
  }
  if (!f) {
    throw std::runtime_error(path + ": truncated");
  }
  return w;
}

World cached_world(const std::string & dir, std::size_t index, std::size_t test_pool)
{
  const std::string path = dir + "/world_" + std::to_string(index) + ".bin";
  if (!std::filesystem::exists(path)) {
    write_world(path, simulate_world(world_seed(index), test_pool));
  }
  World w = read_world(path);
  if (w.test.size() != test_pool) {
    throw std::runtime_error(path + ": another number of test recordings");
  }
  return w;
}

World parametric_world(uint64_t seed, double sd, double tail, double events_per_alarm)
{
  Generator g(seed);
  const double g1 = tail > 0.0 ? std::tgamma(1.0 - tail) : 0.0;
  const double spread = tail > 0.0 ? std::sqrt(std::tgamma(1.0 - 2.0 * tail) - g1 * g1) : 1.0;
  const auto draw = [&]() {
      if (tail <= 0.0) {
        return static_cast<float>(sd * g.standard_normal());
      }
      const double u = std::max(1e-12, g.random());
      return static_cast<float>(sd * (std::pow(-std::log(u), -tail) - g1) / spread);
    };
  World w;
  for (std::size_t i = 0; i < kLimitPool + kTestPool; ++i) {
    Recording r;
    r.top = r.top_stand = r.top_move = draw();
    r.simple = draw();
    if (i >= kLimitPool) {
      const auto count = [&]() {
          int n = 1;
          while (g.random() < 1.0 - 1.0 / events_per_alarm) {
            ++n;
          }
          return static_cast<uint8_t>(std::min(255, n));
        };
      const uint8_t mine = count();
      const uint8_t other = count();
      r.events.assign(kCurves * kGrid, 0);
      for (std::size_t c = 0; c < kCurves; ++c) {
        const bool simple = c == kSimple || c == kSimpleOr;
        for (int k = 0; k < kGrid; ++k) {
          if ((simple ? r.simple : r.top) > kLow + k * kStep) {
            r.events[c * kGrid + static_cast<std::size_t>(k)] = simple ? other : mine;
          }
        }
      }
    }
    (i < kLimitPool ? w.limit : w.test).push_back(std::move(r));
  }
  return w;
}

}  // namespace phm_redesign
