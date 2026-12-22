// Copyright 2026 Yusuf Guenena. MIT License.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <numeric>
#include <string>
#include <vector>

#include "designs.hpp"

namespace
{

using namespace phm_redesign;  // NOLINT

std::vector<World> parametric(std::size_t n, double sd = 0.25, double events = 1.3)
{
  std::vector<World> w;
  for (std::size_t i = 0; i < n; ++i) {
    w.push_back(parametric_world(100 + i, sd, 0.0, events));
  }
  return w;
}
Worlds refs(const std::vector<World> & w)
{
  Worlds r;
  for (const auto & x : w) {
    r.push_back(&x);
  }
  return r;
}

TEST(Worlds, SurviveTheCache)
{
  std::string dir = (std::filesystem::temp_directory_path() / "phm_rd_XXXXXX").string();
  ASSERT_NE(mkdtemp(dir.data()), nullptr);
  auto w = parametric(1)[0];
  w.faults = {{{3, 1.0F, 2.0F, 3.0F, 4.0F, 5.0F, 6.0F}}, {}};
  write_world(dir + "/world_0.bin", w);
  const World r = cached_world(dir, 0);  // reads, does not simulate
  ASSERT_EQ(r.test.size(), w.test.size());
  EXPECT_EQ(r.test[17].events, w.test[17].events);
  EXPECT_EQ(r.limit[5].top, w.limit[5].top);
  ASSERT_EQ(r.faults.size(), 2u);
  EXPECT_EQ(r.faults[0][0].clean_simple, 6.0F);
  std::filesystem::resize_file(dir + "/world_0.bin", 1000);
  EXPECT_THROW(read_world(dir + "/world_0.bin"), std::runtime_error);
  std::filesystem::remove_all(dir);
}

TEST(Designs, ReachTheRateTheyAreAskedFor)
{
  const auto w = parametric(6);
  for (std::size_t d = 0; d < kDesigns; ++d) {
    if (d == kByMode) {
      continue;  // a parametric recording has no modes
    }
    const auto c = draw_campaigns(static_cast<Design>(d), refs(w), {0.25, 0.25, 0.0}, 400, 5);
    for (double lambda : {2.0, 12.0}) {
      const auto e = events_at_rate(c, lambda, 6);
      const double got = std::accumulate(e.begin(), e.end(), 0.0) /
        (static_cast<double>(e.size()) * kHoursPerTransfer);
      EXPECT_NEAR(got, lambda, 0.35) << design_name(static_cast<Design>(d));
    }
  }
}

TEST(Designs, CriticalCountsHoldTheErrorTheyAreSetFor)
{
  const auto w = parametric(12);
  const Scenario worst = {0.25, 0.25, 0.0};
  for (const Design d : {kRate, kQuantile, kPooledDays, kSequential}) {
    const auto critical = critical_counts(d, refs(w), 4000);
    const auto c = draw_campaigns(d, refs(w), worst, 4000, 12345);
    const auto v = judge(c, events_at_rate(c, 12.0, 7), events_at_rate(c, 6.0, 8), 0.5, critical);
    EXPECT_LE(v.accept, 0.065) << design_name(d);  // 0.05 and four standard errors
  }
}

TEST(Designs, AcceptanceFallsWithTheRateAndRisesWithTheGain)
{
  const auto w = parametric(12);
  const Scenario calm;
  for (const Design d : {kRegistered, kRate, kPaired, kSequential}) {
    const auto critical = critical_counts(d, refs(w), 2000);
    const auto c = draw_campaigns(d, refs(w), calm, 2000, 3);
    const auto simple = simple_at_rate(c, 6.0, 4);
    const auto accept = [&](double lambda, double delta) {
        return judge(c, events_at_rate(c, lambda, 9), simple, delta, critical).accept;
      };
    EXPECT_GE(accept(1.0, 0.1), accept(6.0, 0.1)) << design_name(d);
    EXPECT_GE(accept(6.0, 0.1), accept(24.0, 0.1)) << design_name(d);
    EXPECT_GT(accept(1.0, 0.2), accept(1.0, 0.0)) << design_name(d);
    EXPECT_LE(accept(1.0, 0.0), 0.08) << design_name(d);  // no gain
  }
}

TEST(LeaveOneDayOut, EveryDayIsTestAndThreshold)
{
  const auto w = parametric(1);
  const Scenario loud = {0.0, 3.0, 0.0};
  const auto c = draw_campaigns(kLeaveOutMax, refs(w), loud, 50, 4);
  ASSERT_EQ(c.transfers.size(), 500u);
  for (std::size_t k = 0; k < 50; ++k) {
    std::vector<int> used(w[0].test.size(), 0);
    for (std::size_t d = 0; d < 10; ++d) {
      const auto & t = c.transfers[10 * k + d];
      // Rebuild the limit from the other nine days: their recordings 8 to 19
      // with the effects those days have as test days.
      double most = -1e9;
      for (std::size_t o = 0; o < 10; ++o) {
        for (std::size_t i = 8; o != d && i < 20; ++i) {
          const auto & x = c.transfers[10 * k + o];
          most = std::max<double>(most, x.world->test[x.test[i]].top + x.effect[i]);
        }
      }
      EXPECT_NEAR(t.stand, most, 1e-5);
      for (const auto i : t.test) {
        ++used[i];
      }
    }
    EXPECT_EQ(*std::max_element(used.begin(), used.end()), 1);  // none is used twice
  }
}

TEST(LeaveOneDayOut, HasItsNominalLevelWithoutEffects)
{
  const auto w = parametric(24, 0.25, 1.0);  // one event per alarm, no ties
  const auto c = draw_campaigns(kLeaveOut, refs(w), Scenario(), 1000, 4, 0, false);
  EXPECT_NEAR(rate(c, 0.0) * kHoursPerTransfer / 20.0, 8.0 / 109.0, 0.008);
  const auto most = draw_campaigns(kLeaveOutMax, refs(w), Scenario(), 1000, 4, 0, false);
  EXPECT_NEAR(rate(most, 0.0) * kHoursPerTransfer / 20.0, 1.0 / 109.0, 0.004);
}

TEST(Tests, StudentTBound)
{
  // Mean 2, sd 1, n 5: the lower 95 percent bound is 2 - 2.1318 / sqrt(5) = 1.047.
  const double a = std::sqrt(2.0);
  const std::vector<double> x = {2.0 - a, 2.0, 2.0, 2.0, 2.0 + a};
  EXPECT_TRUE(mean_above(x, 1.04, 0.05));
  EXPECT_FALSE(mean_above(x, 1.05, 0.05));
  EXPECT_THROW(t_quantile(3, 0.05), std::invalid_argument);
}

}  // namespace
