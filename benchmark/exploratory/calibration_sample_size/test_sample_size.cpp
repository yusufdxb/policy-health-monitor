// Copyright 2026 Yusuf Guenena. MIT License.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "bank.hpp"
#include "designs.hpp"
#include "phm_core/npy.hpp"
#include "sample_size.hpp"
#include "stage1.hpp"

namespace
{

TEST(OrderStatistics, ConfidenceOfTheLargest)
{
  const double p6 = phm_sample_size::alarm_probability(6.0, 59.0);
  EXPECT_NEAR(p6, 0.0937, 1e-4);
  EXPECT_EQ(phm_sample_size::walks_for_confidence(p6, 0.95), 31u);
  EXPECT_NEAR(phm_sample_size::confidence_independent(12, p6), 1.0 - std::pow(1.0 - p6, 12), 1e-12);
}

TEST(OrderStatistics, CorrelationReducesToTheKnownCases)
{
  const double p = 0.1;
  EXPECT_NEAR(
    phm_sample_size::confidence_correlated(3, 4, 0.0, p),
    phm_sample_size::confidence_independent(12, p), 1e-9);
  // One recording per cycle is independent whatever rho is.
  EXPECT_NEAR(
    phm_sample_size::confidence_correlated(12, 1, 0.8, p),
    phm_sample_size::confidence_independent(12, p), 1e-4);
  // Twelve nearly identical recordings are worth about one.
  EXPECT_LT(phm_sample_size::confidence_correlated(1, 12, 0.98, p), 0.2);
  EXPECT_NEAR(phm_sample_size::mean_alarm_correlated(1, 12, 0.0), 1.0 / 13.0, 1e-4);
  EXPECT_GT(phm_sample_size::mean_alarm_correlated(1, 12, 0.5), 1.0 / 13.0);
}

TEST(OrderStatistics, NormalQuantileInvertsTheDistribution)
{
  for (double p : {0.01, 0.5, 0.9, 0.999}) {
    EXPECT_NEAR(phm_sample_size::normal_cdf(phm_sample_size::normal_quantile(p)), p, 1e-9);
  }
}

// One transfer of a campaign on disk through the simulator's own path.
phm_sample_size::PairResult simulator_path(
  const phm_stage1::Plan & plan, const std::string & root, const std::string & manifest,
  std::size_t side, double * detection)
{
  namespace ss = phm_sample_size;
  const auto data = phm_bench::load_dataset(root, manifest);
  std::vector<phm_core::StreamRecording> fit;
  std::vector<phm_core::StreamRecording> limit;
  std::vector<const phm_bench::RobotRecording *> test;
  for (const auto & r : data.recordings) {
    if (r.split == phm_bench::Split::kEval) {
      test.push_back(&r);
    } else {
      (r.split == phm_bench::Split::kFit ? fit : limit).push_back(
        phm_bench::to_stream(r, data.policy));
    }
  }
  phm_bench::EvalConfig cfg;
  cfg.ood_threshold = plan.latent_limit;
  phm_bench::DetectorBank bank(fit, {limit.front()}, cfg);  // its own threshold is not used
  double top[2] = {-1e9, -1e9};
  for (auto s : limit) {
    s.group += " scored";
    const auto x = ss::score_recording(bank.run(s), s.mode, false);
    top[0] = std::max(top[0], x.top[3]);
    top[1] = std::max(top[1], x.base);
  }
  ss::PairResult out;
  double hit[2][60] = {};
  double n[60] = {};
  for (std::size_t i = 0; i < test.size(); ++i) {
    const auto & r = *test[i];
    const auto clean = bank.run(phm_bench::to_stream(r, data.policy));
    out.candidate[side] += ss::exact_events(clean, 0, top[0], false);
    out.comparator[side] += ss::exact_events(clean, 1, top[1], false);
    std::size_t begin = ss::kWarm;  // the harness's onsets: the middle of each command phase
    for (std::size_t t = begin + 1; t <= r.cmd.rows; ++t) {
      if (t < r.cmd.rows && std::equal(r.cmd.row(t), r.cmd.row(t) + 3, r.cmd.row(t - 1))) {
        continue;
      }
      const std::size_t onset = (begin + t) / 2;
      if (t - begin >= 60 && r.cmd.rows - onset >= 40) {
        for (const auto & e : ss::fault_episodes(
            bank, data.policy, r, clean, onset,
            [i](std::size_t f) {return 1000003ull * (i + 1) + 7919ull * (f + 1);}))
        {
          n[e.cell] += 1.0;
          for (int d = 0; d < 2; ++d) {
            hit[d][e.cell] += (e.peak[d] > top[d] || e.existing) &&
              !(e.twin[d] > top[d] || e.existing_twin) ? 1.0 : 0.0;
          }
        }
      }
      begin = t;
    }
  }
  double cells = 0.0;
  detection[0] = detection[1] = 0.0;
  for (int c = 0; c < 60; ++c) {
    if (n[c] > 0.0) {
      cells += 1.0;
      detection[0] += hit[0][c] / n[c];
      detection[1] += hit[1][c] / n[c];
    }
  }
  detection[0] /= cells;
  detection[1] /= cells;
  return out;
}

TEST(Validation, SimulatorAndStage1AgreeOnIdenticalFiles)
{
  std::string root = (std::filesystem::temp_directory_path() / "phm_ss_XXXXXX").string();
  ASSERT_NE(mkdtemp(root.data()), nullptr);
  phm_stage1::Plan plan;
  plan.seconds = 24.0;
  plan.per_cycle = 1;
  phm_stage1::write_rehearsal(plan, root);
  plan = phm_stage1::read_plan(root);
  // A shifted gyro on the tested day, so that there is something to count.
  for (std::size_t i = 1; i <= plan.recordings(); ++i) {
    const std::string file = root + "/p1B/" + phm_stage1::recording_name(plan, "p1B", i);
    auto z = phm_core::npy::load_npz(file);
    const auto shape = z.at("gyro").shape;
    auto v = z.at("gyro").as_doubles();
    for (double & x : v) {
      x += 0.15 * static_cast<double>(i);
    }
    z["gyro"] = phm_core::npy::Array::from_doubles(v, shape);
    phm_core::npy::save_npz(
      file, std::vector<std::pair<std::string, phm_core::npy::Array>>(z.begin(), z.end()));
  }
  const auto stage =
    phm_stage1::read_transfer(phm_stage1::run_transfer(plan, root, "p1A", "p1B", 2));
  double found[2];
  auto pair = simulator_path(plan, root, "p1A_to_p1B.csv", 0, found);
  EXPECT_GT(stage.candidate_events, 0);  // not zero against zero
  EXPECT_GT(stage.comparator_events, 0);
  EXPECT_EQ(pair.candidate[0], stage.candidate_events);
  EXPECT_EQ(pair.comparator[0], stage.comparator_events);
  EXPECT_NEAR(found[0], stage.candidate_detection, 1e-12);
  EXPECT_NEAR(found[1], stage.comparator_detection, 1e-12);
  pair.candidate[1] = pair.candidate[0];
  pair.gain = found[0] - found[1];
  EXPECT_EQ(phm_sample_size::decide({pair}).stop1, phm_stage1::stage1_rule(stage, stage).stop);
  std::filesystem::remove_all(root);
}

TEST(Validation, DecisionIsTheRegisteredOne)
{
  // Against the implementation of the January rule reviewed with #14.
  phm_core::numpy_random::Generator g(3);
  int kept = 0;
  for (int k = 0; k < 20000; ++k) {
    std::vector<phm_sample_size::PairResult> a(5);
    std::vector<phm_explore::JanuaryPair> b(5);
    for (std::size_t p = 0; p < 5; ++p) {
      for (std::size_t t = 0; t < 2; ++t) {
        a[p].candidate[t] = b[p].candidate[t] = static_cast<int>(g.random() * g.random() * 7.0);
        a[p].comparator[t] = b[p].comparator[t] = static_cast<int>(g.random() * 5.0);
      }
      a[p].gain = b[p].gain = 0.3 * g.random() - 0.02;
    }
    const auto x = phm_sample_size::decide(a);
    const auto y = phm_explore::january_decision(b);
    ASSERT_EQ(x.stop1, y.stop1);
    ASSERT_EQ(x.stop2, y.stop2);
    ASSERT_EQ(x.keep, y.keep);
    ASSERT_EQ(x.keep, !phm_sample_size::failed_criteria(a).any());
    kept += x.keep ? 1 : 0;
  }
  EXPECT_GT(kept, 100);
}

}  // namespace
