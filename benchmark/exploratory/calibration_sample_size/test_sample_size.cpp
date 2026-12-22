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
  auto pair = phm_sample_size::simulator_path(plan.latent_limit, root, "p1A_to_p1B.csv", 0, found);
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

TEST(Validation, MatchedDetectionIsTheMeanOverCellsOfTheEpisodes)
{
  namespace ss = phm_sample_size;
  ss::World w;
  w.matched.resize(ss::kMatched);
  phm_core::numpy_random::Generator g(4);
  std::vector<std::vector<ss::Episode>> eps(ss::kMatched);
  for (std::size_t r = 0; r < ss::kMatched; ++r) {
    for (int k = 0; k < 300; ++k) {
      ss::Episode e;
      e.cell = static_cast<std::size_t>(g.random() * 60.0);
      for (int d = 0; d < 2; ++d) {
        e.peak[d] = 4.0 * g.random() - 2.0;
        e.twin[d] = 4.0 * g.random() - 3.0;
      }
      eps[r].push_back(e);
    }
    w.matched[r].add(eps[r]);
    w.matched[r].accumulate();
  }
  std::array<std::size_t, 20> recs;
  std::array<double, 20> effect;
  for (std::size_t i = 0; i < 20; ++i) {
    recs[i] = (5 * i) % ss::kMatched;
    effect[i] = 0.02 * static_cast<double>(i % 7);  // on the grid
  }
  const double limit = 0.42;
  for (std::size_t d = 0; d < 2; ++d) {
    double sum = 0.0;
    double cells = 0.0;
    for (std::size_t c = 0; c < 60; ++c) {
      double hit = 0.0;
      double n = 0.0;
      for (std::size_t i = 0; i < 20; ++i) {
        for (const auto & e : eps[recs[i]]) {
          if (e.cell == c) {
            const double l = limit - effect[i];
            n += 1.0;
            hit += e.peak[d] > l && !(e.twin[d] > l) ? 1.0 : 0.0;
          }
        }
      }
      sum += n > 0.0 ? hit / n : 0.0;
      cells += n > 0.0 ? 1.0 : 0.0;
    }
    EXPECT_NEAR(ss::matched_detection(w, d, limit, recs, effect), sum / cells, 1e-12);
  }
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
