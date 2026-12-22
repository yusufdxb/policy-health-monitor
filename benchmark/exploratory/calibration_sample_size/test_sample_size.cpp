// Copyright 2026 Yusuf Guenena. MIT License.
#include <gtest/gtest.h>

#include <cmath>

#include "sample_size.hpp"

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

}  // namespace
