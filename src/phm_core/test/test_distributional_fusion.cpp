// Copyright 2026 Yusuf Guenena. MIT License.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "phm_core/arbiter.hpp"
#include "phm_core/distributional_detectors.hpp"
#include "phm_core/fusion.hpp"
#include "phm_core/hysteresis.hpp"
#include "phm_core/matrix.hpp"
#include "phm_core/numpy_random.hpp"
#include "phm_core/severity.hpp"

namespace
{

phm_core::Matrix make_correlated_gaussian(std::size_t n, std::size_t d, uint64_t seed)
{
  phm_core::numpy_random::Generator rng(seed);
  phm_core::Matrix m(n, d, 0.0);
  for (std::size_t r = 0; r < n; ++r) {
    const double shared = rng.standard_normal();
    for (std::size_t c = 0; c < d; ++c) {
      m(r, c) = 0.7 * shared + 0.3 * rng.standard_normal();
    }
  }
  return m;
}

}  // namespace

TEST(DistributionalDetectorsTest, LedoitWolfShrinkageMahalanobisDetectsShiftAndCorrelationBreak)
{
  const auto cal = make_correlated_gaussian(400, 12, 100);
  const auto clean = make_correlated_gaussian(200, 12, 101);

  phm_core::ShrinkageMahalanobisDetector det;
  det.fit(cal);
  EXPECT_GE(det.fitted_shrinkage(), 0.0);
  EXPECT_LE(det.fitted_shrinkage(), 1.0);

  const auto clean_scores = det.score_stream(clean);
  double clean_max = 0.0;
  for (double s : clean_scores) {
    clean_max = std::max(clean_max, s);
  }

  // Mean-shifted sample (10-sigma along the dominant shared mode).
  std::vector<double> shifted(12, 7.0);
  EXPECT_GT(det.score_frame(shifted.data(), shifted.size()), clean_max * 2.0);

  // Correlation-broken sample: alternating signs (in-range marginally, off-manifold).
  std::vector<double> off_manifold(12, 0.0);
  for (std::size_t i = 0; i < 12; ++i) {
    off_manifold[i] = (i % 2 == 0) ? 1.5 : -1.5;
  }
  EXPECT_GT(det.score_frame(off_manifold.data(), off_manifold.size()), clean_max * 2.0);
}

TEST(DistributionalDetectorsTest, TwoSidedSpreadCatchesCollapseAndSurge)
{
  const auto cal = make_correlated_gaussian(300, 8, 200);
  const auto clean = make_correlated_gaussian(150, 8, 201);

  phm_core::TwoSidedSpreadConfig cfg;
  cfg.window = 20;
  phm_core::TwoSidedSpreadDetector det(cfg);
  det.fit(cal);

  const auto s_clean = det.score_stream(clean);
  double clean_max = 0.0;
  for (double v : s_clean) {
    if (std::isfinite(v)) {
      clean_max = std::max(clean_max, v);
    }
  }

  // Collapse: constant frame repeated.
  phm_core::Matrix collapsed(60, 8, 0.5);
  const auto s_col = det.score_stream(collapsed);
  EXPECT_GT(s_col.back(), clean_max * 2.0);

  // Surge: 5x variance inflation.
  auto surged = make_correlated_gaussian(60, 8, 202);
  for (double & v : surged.data) {
    v *= 5.0;
  }
  const auto s_surge = det.score_stream(surged);
  EXPECT_GT(s_surge.back(), clean_max * 2.0);
}

TEST(ConformalFusionTest, CalibratesFprAndIntegratesWithArbiter)
{
  phm_core::numpy_random::Generator rng(300);
  const std::size_t n_cal = 500;
  std::vector<std::vector<double>> cal_scores(3, std::vector<double>(n_cal, 0.0));
  for (std::size_t t = 0; t < n_cal; ++t) {
    cal_scores[0][t] = std::abs(rng.standard_normal());
    cal_scores[1][t] = 10.0 + 2.0 * std::abs(rng.standard_normal());
    cal_scores[2][t] = 0.01 * std::abs(rng.standard_normal());
  }

  phm_core::ConformalFusionConfig cfg;
  cfg.target_fpr = 0.01;
  cfg.source = "phm_fusion_test";
  phm_core::ConformalFusionDetector fusion({"d0", "d1", "d2"}, cfg);
  fusion.fit_calibration(cal_scores);

  // Held-out clean stream should have FPR near target_fpr (~1%).
  int alarms = 0;
  const int n_eval = 1000;
  for (int t = 0; t < n_eval; ++t) {
    const std::vector<double> row = {
      std::abs(rng.standard_normal()),
      10.0 + 2.0 * std::abs(rng.standard_normal()),
      0.01 * std::abs(rng.standard_normal()),
    };
    if (fusion.score_frame(row).alarm) {
      ++alarms;
    }
  }
  EXPECT_LT(static_cast<double>(alarms) / static_cast<double>(n_eval), 0.03);

  // Large anomaly on detector 2 only must be caught and attributed to "d2".
  const auto res = fusion.score_frame({0.5, 10.5, 0.5});
  EXPECT_TRUE(res.alarm);
  EXPECT_EQ(res.dominant_name, "d2");
  EXPECT_LT(res.min_p_value, 0.01);

  // Advisory VerdictData integrates cleanly with worst-wins arbiter.
  phm_core::Hysteresis hyst(2);
  const auto v1 = fusion.to_verdict(res, &hyst);
  EXPECT_FALSE(v1.violating);  // pre-hysteresis
  const auto v2 = fusion.to_verdict(res, &hyst);
  EXPECT_TRUE(v2.violating);
  EXPECT_GE(v2.score, phm_core::DEGRADED_THRESHOLD);

  phm_core::ArbiterInput ai;
  ai.source = v2.source;
  ai.score = v2.score;
  ai.violating = v2.violating;
  ai.reason = v2.reason;
  ai.suggested_action = v2.suggested_action;
  ai.timestamp = 10.0;
  const auto health = phm_core::arbitrate({ai}, 10.1);
  EXPECT_GE(health.state, phm_core::STATE_DEGRADED);
  EXPECT_EQ(health.source, "phm_fusion_test");
}
