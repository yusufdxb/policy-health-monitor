// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. What the fixed January rules do to a candidate that transfers
// perfectly: simulated day pairs with no day, session or power-cycle effect
// beyond the simulator's own spread between recordings. Also how often single
// worlds look like the published split sensitivity with and without a shift.
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "calibration_transfer.hpp"
#include "parallel.hpp"
#include "phm_core/format.hpp"
#include "phm_core/numerics.hpp"
#include "phm_core/numpy_random.hpp"

namespace phm_explore
{

using phm_core::fmt::fixed;
using phm_core::numpy_random::Generator;
using phm_core::quantile;

JanuaryDecision january_decision(const std::vector<JanuaryPair> & p)
{
  JanuaryDecision d;
  int events = 0;
  int other = 0;
  int loud = 0;       // transfers over 12 per hour
  int lost = 0;
  double gain = 0.0;
  for (std::size_t k = 0; k < p.size(); ++k) {
    for (int t = 0; t < 2; ++t) {
      events += p[k].candidate[t];
      other += p[k].comparator[t];
      loud += p[k].candidate[t] >= 4 ? 1 : 0;
    }
    lost += p[k].gain > 0.0 ? 0 : 1;
    gain += p[k].gain / static_cast<double>(p.size());
    if (k == 0) {
      d.stop1 = events >= 16 || lost > 0;
      d.stop1_alarms = events >= 16;
    } else if (k == 2) {
      d.stop2 = !d.stop1 && (events >= 20 || loud >= 3 || lost > 0);
    }
  }
  const double hours = kJanuaryHours * static_cast<double>(p.size()) / 5.0;
  d.pooled_alarms_ok = events <= 19;
  d.alarms_ok = d.pooled_alarms_ok && loud <= 2;
  d.detection_ok = lost == 0;
  // Steps 1 to 3 of the decision come first and can only take "keep" away.
  const bool earlier = events / hours > 12.0 || lost >= 2 || (events > 2 * other && gain < 0.05);
  d.keep = !d.stop1 && !d.stop2 && !earlier && d.alarms_ok && d.detection_ok;
  return d;
}

namespace
{

constexpr std::size_t kTicks = 3000;        // 60 s
constexpr std::size_t kHorizon = 100;
constexpr std::size_t kFaultRecordings = 3;  // per transfer; the campaign uses all 20

std::size_t name_index(const std::string & n)
{
  const auto & names = phm_bench::DetectorBank::names();
  return static_cast<std::size_t>(std::find(names.begin(), names.end(), n) - names.begin());
}

JanuaryPair simulate_pair(uint64_t seed)
{
  const auto policy = phm_bench::synthetic_policy();
  const std::size_t candidate = name_index("fusion_all_or_existing");
  const std::size_t comparator = name_index("fusion_baselines_or_existing");
  const std::size_t existing = name_index("existing_combined");
  const std::size_t candidate_alone = name_index("fusion_all");
  const std::size_t comparator_alone = name_index("fusion_baselines");
  std::array<std::vector<RobotRecording>, 2> day;
  for (std::size_t d = 0; d < 2; ++d) {
    for (std::size_t i = 0; i < 20; ++i) {
      day[d].push_back(phm_bench::simulate_session(seed++, kTicks).recording);
      day[d].back().session = std::string(d == 0 ? "A" : "B") + (i < 4 ? "1" : i < 8 ? "2" : "3");
    }
  }
  phm_bench::EvalConfig cfg;  // latent limit 0: derived for the simulator's policy
  cfg.alpha = 1.0 / 13.0;
  JanuaryPair out;
  double detection[2] = {0.0, 0.0};
  for (std::size_t d = 0; d < 2; ++d) {
    std::vector<StreamRecording> fit;
    std::vector<StreamRecording> limit;
    for (std::size_t i = 0; i < 20; ++i) {
      (i < 8 ? fit : limit).push_back(phm_bench::to_stream(day[d][i], policy));
    }
    phm_bench::DetectorBank bank(fit, limit, cfg);
    Generator g(seed + d);
    std::map<std::pair<std::size_t, std::size_t>, std::array<double, 3>> cells;
    for (std::size_t i = 0; i < 20; ++i) {
      const RobotRecording & r = day[1 - d][i];
      const auto clean = bank.run(phm_bench::to_stream(r, policy));
      const auto events = [&](std::size_t n) {
          return static_cast<int>(phm_bench::alarm_events(clean[n].alarm, cfg.warmup).size());
        };
      out.candidate[d] += events(candidate);
      out.comparator[d] += events(comparator);
      out.existing[d] += events(existing);
      out.candidate_alone[d] += events(candidate_alone);
      out.comparator_alone[d] += events(comparator_alone);
      out.alarmed[d] += events(candidate) > 0 ? 1 : 0;
      if (i >= kFaultRecordings) {
        continue;
      }
      const std::size_t onset = 500 + static_cast<std::size_t>(g.random() * 2000.0);
      const auto & specs = phm_bench::fault_specs();
      for (std::size_t f = 0; f < specs.size(); ++f) {
        for (std::size_t s = 0; !specs[f].exact_hold && !specs[f].synthetic_only &&
          s < specs[f].severities.size(); ++s)
        {
          RobotRecording bad;
          bad.session = r.session;
          bad.x = r.x.slice_rows(0, onset + kHorizon);
          bad.gravity = r.gravity.slice_rows(0, onset + kHorizon);
          bad.cmd = r.cmd.slice_rows(0, onset + kHorizon);
          bad.action = r.action.slice_rows(0, onset + kHorizon);
          if (!inject(
              bad.x, {specs[f].name, specs[f].severities[s], onset, onset + kHorizon,
                1000003ull * (i + 1) + 7919ull * (f + 1)}))
          {
            continue;
          }
          const auto faulted = bank.run(phm_bench::to_stream(bad, policy));
          auto & c = cells[{f, s}];
          c[2] += 1.0;
          c[0] += phm_bench::score_window(
            faulted[candidate], clean[candidate], onset, kHorizon).detected ? 1.0 : 0.0;
          c[1] += phm_bench::score_window(
            faulted[comparator], clean[comparator], onset, kHorizon).detected ? 1.0 : 0.0;
        }
      }
    }
    for (const auto & [key, c] : cells) {
      for (int k = 0; k < 2; ++k) {
        detection[k] += c[static_cast<std::size_t>(k)] / c[2] / static_cast<double>(cells.size()) / 2.0;
      }
    }
  }
  out.gain = detection[0] - detection[1];
  return out;
}

}  // namespace

Tables january_without_shift(std::size_t pairs, int threads)
{
  std::vector<JanuaryPair> p(pairs);
  parallel_for(
    pairs, threads, [&](std::size_t i) {p[i] = simulate_pair(500000000ull + 1000ull * i);});
  Tables out;
  std::ostringstream r;
  r << "pair,candidate_A_to_B,candidate_B_to_A,comparator_A_to_B,comparator_B_to_A,existing_A_to_B,"
    "existing_B_to_A,candidate_alone_A_to_B,candidate_alone_B_to_A,comparator_alone_A_to_B,"
    "comparator_alone_B_to_A,recordings_alarmed_A_to_B,recordings_alarmed_B_to_A,detection_gain\n";
  for (std::size_t i = 0; i < pairs; ++i) {
    r << i;
    for (const auto * v : {&p[i].candidate, &p[i].comparator, &p[i].existing,
        &p[i].candidate_alone, &p[i].comparator_alone, &p[i].alarmed}) {
      r << ',' << (*v)[0] << ',' << (*v)[1];
    }
    r << ',' << fixed(p[i].gain, 4) << '\n';
  }
  out["january_pairs.csv"] = r.str();

  std::ostringstream s;
  s << "existing_detectors,quantity,value,lo,hi\n";
  for (const bool silent : {false, true}) {
    if (silent) {  // as on the recorded data, where they raised no false alarm
      for (auto & x : p) {
        x.candidate = x.candidate_alone;
        x.comparator = x.comparator_alone;
      }
    }
    // Campaigns of five pairs drawn from the simulated pairs. The interval
    // resamples the simulated pairs first, so it covers their number.
    const auto campaigns = [&](Generator & g, const std::vector<std::size_t> & from, int rounds) {
        std::array<double, 9> n{};
        const auto draw = [&](std::size_t k) {
            return std::min(k - 1, static_cast<std::size_t>(g.random() * static_cast<double>(k)));
          };
        for (std::size_t i : from) {
          for (int t = 0; t < 2; ++t) {
            const double h = 0.5 * kJanuaryHours / 5.0 * 2.0 * static_cast<double>(from.size());
            n[0] += p[i].candidate[t] / h;
            n[1] += p[i].comparator[t] / h;
          }
          const auto d = january_decision({p[i]});
          n[2] += (d.stop1 ? 1.0 : 0.0) / static_cast<double>(from.size());
          n[3] += (d.stop1_alarms ? 1.0 : 0.0) / static_cast<double>(from.size());
        }
        for (int k = 0; k < rounds; ++k) {
          std::vector<JanuaryPair> five;
          for (int i = 0; i < 5; ++i) {
            five.push_back(p[from[draw(from.size())]]);
          }
          const auto d = january_decision(five);
          const bool flags[] = {d.stop1 || d.stop2, d.pooled_alarms_ok, d.alarms_ok, d.detection_ok, d.keep};
          for (std::size_t q = 0; q < 5; ++q) {
            n[4 + q] += (flags[q] ? 1.0 : 0.0) / rounds;
          }
        }
        return n;
      };
    Generator g(12);
    std::vector<std::size_t> all(pairs);
    for (std::size_t i = 0; i < pairs; ++i) {
      all[i] = i;
    }
    const auto value = campaigns(g, all, 200000);
    std::array<std::vector<double>, 9> boot;
    for (int b = 0; b < 1000; ++b) {
      std::vector<std::size_t> from(pairs);
      for (auto & i : from) {
        i = std::min(pairs - 1, static_cast<std::size_t>(g.random() * static_cast<double>(pairs)));
      }
      const auto v = campaigns(g, from, 1000);
      for (std::size_t q = 0; q < v.size(); ++q) {
        boot[q].push_back(v[q]);
      }
    }
    const std::array<const char *, 9> names = {
      "candidate_false_alarms_per_hour", "comparator_false_alarms_per_hour",
      "stage_1_stops", "stage_1_stops_on_false_alarms", "stopped_after_stage_1_or_2",
      "pooled_false_alarm_limit_met", "both_false_alarm_limits_met", "detection_higher_in_5_of_5",
      "keep"};
    for (std::size_t q = 0; q < names.size(); ++q) {
      s << (silent ? "silent" : "included") << ',' << names[q] << ',' << fixed(value[q], 3) << ',' << fixed(quantile(boot[q], 0.025), 3) << ',' <<
        fixed(quantile(boot[q], 0.975), 3) << '\n';
    }
  }
  out["january_no_shift.csv"] = s.str();
  return out;
}

// ---------------------------------------------------------------------------
namespace
{

// Walks and stands cut from one long session, so that no
// parameter differs between recordings.
std::vector<RobotRecording> cut_one_session(uint64_t seed, std::size_t walks, std::size_t stands)
{
  std::vector<RobotRecording> out;
  std::size_t have[2] = {0, 0};
  const RobotRecording r = phm_bench::simulate_session(seed, 900000).recording;
  std::vector<std::size_t> edge{0};
  for (std::size_t t = 1; t < r.cmd.rows; ++t) {
    if (!std::equal(r.cmd.row(t), r.cmd.row(t) + 3, r.cmd.row(t - 1))) {
      edge.push_back(t);
    }
  }
  const auto standing = [&](std::size_t t) {return r.cmd(t, 0) == 0.0 && r.cmd(t, 2) == 0.0;};
  for (std::size_t k = 0; k + 3 < edge.size() && have[0] + have[1] < walks + stands; ++k) {
    const std::size_t begin = edge[k] + 60;  // past the last stop
    const std::size_t a = edge[k + 1];
    const std::size_t b = edge[k + 2];
    if (!standing(edge[k]) || a < begin + 160) {
      continue;
    }
    std::size_t end = 0;
    const bool walk = !standing(a) && r.cmd(a, 0) > 0.0 && r.cmd(a, 2) == 0.0 && b - a >= 100 &&
      b - a <= 200 && standing(b) && edge[k + 3] - b >= 100;
    if (walk && have[1] < walks) {
      end = std::min(edge[k + 3], b + 200);
    } else if (have[0] < stands) {
      end = std::min(a, begin + 250);
    } else {
      continue;
    }
    ++have[end > a ? 1 : 0];
    RobotRecording c;
    c.session = "cut_" + std::to_string(begin);
    c.x = r.x.slice_rows(begin, end);
    c.cmd = r.cmd.slice_rows(begin, end);
    c.action = r.action.slice_rows(begin, end);
    c.gravity = r.gravity.slice_rows(begin, end);
    out.push_back(std::move(c));
  }
  if (have[0] < stands || have[1] < walks) {
    throw std::runtime_error("one session: too short for the cuts");
  }
  return out;
}

}  // namespace

Tables shift_worlds(std::size_t worlds, int threads)
{
  const std::array<const char *, 3> variants = {
    "sessions_differ", "one_session_for_all", "sessions_differ_and_joints_shifted_0.01_rad"};
  const std::vector<bool> moving = {false, true, false, true, false, true, false, true};
  const auto splits = valid_splits(moving);
  std::ostringstream o;
  o << "variant,worlds,splits,min,p10,median,p90,max,worlds_like_published,"
    "walk_alarm_rate_1_limit_walk,walk_alarm_rate_2_limit_walks\n";
  for (std::size_t v = 0; v < variants.size(); ++v) {
    std::vector<std::vector<double>> counts(worlds, std::vector<double>(splits.size()));
    std::vector<std::array<double, 6>> walks(worlds);
    parallel_for(
      worlds, threads, [&](std::size_t w) {
        std::vector<RobotRecording> cal(8);
        std::vector<RobotRecording> test(11);
        if (v == 1) {
          std::vector<RobotRecording> walk;
          std::vector<RobotRecording> stand;
          for (auto & r : cut_one_session(90000000ull + w, 8, 11)) {
            (std::any_of(r.cmd.data.begin(), r.cmd.data.end(), [](double c) {return c != 0.0;}) ?
            walk : stand).push_back(std::move(r));
          }
          for (std::size_t s = 0; s < 8; ++s) {
            cal[s] = s % 2 == 1 ? walk[s / 2] : stand[s / 2];
          }
          for (std::size_t s = 0; s < 11; ++s) {
            test[s] = s < 4 ? walk[4 + s] : stand[s];
          }
        } else {
          uint64_t seed = 70000000ull + 100000ull * w;
          for (std::size_t s = 0; s < 8; ++s) {
            cal[s] = shaped_session(&seed, s % 2 == 1);
          }
          for (std::size_t s = 0; s < 11; ++s) {
            test[s] = shaped_session(&seed, s < 4);
          }
        }
        if (v == 2) {  // the same shift in every test recording of a world
          Generator g(600 + w);
          for (std::size_t m = 0; m < phm_bench::kJoints; ++m) {
            const double d = g.random() < 0.5 ? -0.01 : 0.01;
            for (auto & r : test) {
              for (std::size_t t = 0; t < r.x.rows; ++t) {
                r.x(t, phm_bench::kQ + m) += d;
              }
            }
          }
        }
        std::vector<StreamRecording> c;
        std::vector<StreamRecording> e;
        for (const auto & r : cal) {
          c.push_back(judged_stream(r));
        }
        for (const auto & r : test) {
          e.push_back(judged_stream(r));
        }
        for (std::size_t n = 0; n < splits.size(); ++n) {
          Refs fit;
          Refs limit;
          std::size_t limit_walks = 0;
          for (std::size_t s = 0; s < 8; ++s) {
            const bool in_fit = (splits[n] >> s & 1) != 0;
            (in_fit ? fit : limit).push_back(&c[s]);
            limit_walks += !in_fit && moving[s] ? 1 : 0;
          }
          Components parts(fit, 4);
          const Rule rule = make_rule(kFrozen, parts, fit, limit);
          for (std::size_t s = 0; s < 11; ++s) {
            const auto r = rule.ratio(parts.score(e[s]), e[s].mode);
            const double hit = *std::max_element(r.begin(), r.end()) > 1.0 ? 1.0 : 0.0;
            counts[w][n] += hit;
            if (s < 4) {
              walks[w][2 * limit_walks] += hit;
              walks[w][2 * limit_walks + 1] += 1.0;
            }
          }
        }
      });
    std::vector<double> all;
    int like = 0;
    std::array<double, 6> sum{};
    for (std::size_t w = 0; w < worlds; ++w) {
      all.insert(all.end(), counts[w].begin(), counts[w].end());
      // Published: median 1, 90th percentile 5, largest 8.
      like += std::abs(quantile(counts[w], 0.5) - 1.0) <= 1.0 &&
        std::abs(quantile(counts[w], 0.9) - 5.0) <= 1.0 &&
        std::abs(quantile(counts[w], 1.0) - 8.0) <= 1.0 ? 1 : 0;
      for (std::size_t k = 0; k < 6; ++k) {
        sum[k] += walks[w][k];
      }
    }
    o << variants[v] << ',' << worlds << ',' << all.size();
    for (double q : {0.0, 0.1, 0.5, 0.9, 1.0}) {
      o << ',' << fixed(quantile(all, q), 1);
    }
    o << ',' << like << ',' << fixed(sum[2] / sum[3], 3) << ',' << fixed(sum[4] / sum[5], 3) << '\n';
  }
  Tables out;
  out["shift_worlds.csv"] = o.str();
  return out;
}

}  // namespace phm_explore
