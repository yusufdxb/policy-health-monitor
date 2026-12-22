// Copyright 2026 Yusuf Guenena. MIT License.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "calibration_transfer.hpp"

namespace
{

using phm_explore::Refs;

std::string message(const std::string & path)
{
  try {
    phm_explore::require_development_file(path);
  } catch (const std::exception & e) {
    return e.what();
  }
  return "";
}

struct TempDir
{
  TempDir()
  {
    std::string t = (std::filesystem::temp_directory_path() / "phm_ct_XXXXXX").string();
    path = mkdtemp(t.data());
  }
  ~TempDir() {std::filesystem::remove_all(path);}
  std::string path;
};

std::vector<phm_explore::StreamRecording> sessions(uint64_t first, int n)
{
  std::vector<phm_explore::StreamRecording> out;
  for (int i = 0; i < n; ++i) {
    out.push_back(phm_explore::judged_stream(phm_bench::simulate_session(first + i, 900).recording));
  }
  return out;
}

Refs refs(const std::vector<phm_explore::StreamRecording> & v)
{
  Refs r;
  for (const auto & s : v) {
    r.push_back(&s);
  }
  return r;
}

TEST(DataGuard, RefusesTestDayByNameWithoutOpeningIt)
{
  // The file does not exist: a "cannot read" message would mean it was opened.
  EXPECT_NE(message("/nowhere/d1020_G1_20261020T193603Z.npz").find("refused"), std::string::npos);
  EXPECT_NE(message("/nowhere/other.npz").find("cannot read"), std::string::npos);
}

TEST(DataGuard, RefusesUnknownContentUnderADevelopmentName)
{
  TempDir d;
  const std::string file = d.path + "/d1017_FF_walk_20261017T215037Z.npz";
  std::ofstream(file) << "a renamed test recording";
  EXPECT_NE(message(file).find("not one of the development"), std::string::npos);
  // And through the loader, before the dataset reader sees any file.
  std::ofstream(d.path + "/m.csv") << "file,session,split\n"
    "d1017_FF_walk_20261017T215037Z.npz,s,fit\n";
  EXPECT_THROW(phm_explore::load_development(d.path, "m.csv"), std::runtime_error);
}

TEST(FrozenFusion, ComponentsReproduceMaxFusionExactly)
{
  const auto fit = sessions(100, 6);
  const auto other = sessions(200, 2);
  phm_core::MaxFusion fusion(phm_explore::components());
  fusion.fit(refs(fit));
  phm_explore::Components c(refs(fit), 4);
  ASSERT_EQ(c.scale(), fusion.scales());
  const auto rule = phm_explore::make_rule(
    phm_explore::kFrozen, c, refs(fit), {&other[0]});
  const auto limit = fusion.score(other[0]);
  EXPECT_DOUBLE_EQ(rule.limit[0], *std::max_element(limit.begin(), limit.end()));
  const auto expected = fusion.score(other[1]);
  const auto got = rule.ratio(c.score(other[1]), other[1].mode);
  for (std::size_t t = 0; t < got.size(); ++t) {
    ASSERT_NEAR(got[t], expected[t] / rule.limit[0], 1e-12);
  }
}

TEST(FrozenFusion, ComponentsAreThoseOfThePublishedCandidate)
{
  // fusion_all of the evaluation bank, on a stream with the latent.
  const auto policy = phm_bench::synthetic_policy();
  std::vector<phm_core::StreamRecording> fit;
  std::vector<phm_core::StreamRecording> threshold;
  std::vector<phm_explore::StreamRecording> mine;
  for (uint64_t i = 0; i < 7; ++i) {
    const auto r = phm_bench::simulate_session(300 + i, 700).recording;
    (i < 5 ? fit : threshold).push_back(phm_bench::to_stream(r, policy));
    mine.push_back(phm_explore::judged_stream(r));
  }
  phm_bench::EvalConfig cfg;
  cfg.alpha = 0.1666;
  const phm_bench::DetectorBank bank(fit, threshold, cfg);
  const auto & names = phm_bench::DetectorBank::names();
  const auto at = static_cast<std::size_t>(
    std::find(names.begin(), names.end(), "fusion_all") - names.begin());
  const Refs f = {&mine[0], &mine[1], &mine[2], &mine[3], &mine[4]};
  phm_explore::Components c(f, 4);
  const auto rule = phm_explore::make_rule(phm_explore::kFrozen, c, f, {&mine[5], &mine[6]});
  EXPECT_DOUBLE_EQ(rule.limit[0], bank.threshold(at));
}

TEST(Rules, ThresholdRecordingsReachTheirLimitAndNoMore)
{
  const auto fit = sessions(100, 6);
  const auto thr = sessions(200, 3);
  phm_explore::Components c(refs(fit), 4);
  for (const auto m : {phm_explore::kFrozen, phm_explore::kRobust, phm_explore::kModeLimit}) {
    const auto rule = phm_explore::make_rule(m, c, refs(fit), refs(thr));
    double top = 0.0;
    for (const auto & s : thr) {
      const auto v = rule.ratio(c.score(s), s.mode);
      top = std::max(top, *std::max_element(v.begin(), v.end()));
    }
    EXPECT_NEAR(top, 1.0, 1e-12) << phm_explore::method_names()[m];
  }
}

TEST(Rules, BetweenSessionBoundNeedsTwoSessionsPerMode)
{
  auto s = sessions(100, 4);
  for (std::size_t i = 1; i < s.size(); ++i) {
    std::fill(s[i].mode.begin(), s[i].mode.end(), uint8_t{0});
  }
  phm_explore::Components c(refs(s), 4);
  EXPECT_THROW(phm_explore::between_session_rule(c, refs(s)), std::invalid_argument);
}

TEST(Injection, StaysInsideItsTicks)
{
  const auto r = phm_bench::simulate_session(5, 300).recording;
  for (const std::string f : {"gyro_bias", "joint_offset", "gyro_noise"}) {
    auto x = r.x;
    ASSERT_TRUE(phm_explore::inject(x, {f, 0.2, 50, 100, 3}));
    for (std::size_t t = 0; t < x.rows; ++t) {
      const bool same = std::equal(x.row(t), x.row(t) + x.cols, r.x.row(t));
      EXPECT_EQ(same, t < 50 || t >= 100) << f << " " << t;
    }
  }
}

TEST(Rezero, RemovesABiasThatWasThereFromTheStart)
{
  // The risk the study measures, in its simplest form.
  auto x = phm_bench::simulate_session(5, 300).recording.x;
  const auto healthy = phm_explore::window_median(x);
  ASSERT_TRUE(phm_explore::inject(x, {"gyro_bias", 0.5, 0, 300, 3}));
  const auto biased = phm_explore::window_median(x);
  double moved = 0.0;
  for (std::size_t j = 0; j < 3; ++j) {
    moved += std::abs(biased[j] - healthy[j]);
  }
  EXPECT_NEAR(moved, 0.5, 1e-9);
}

TEST(Splits, CountsMatchThePublishedSensitivity)
{
  // Four walking and four standing sessions: the 160 splits of recorded_splits.
  EXPECT_EQ(
    phm_explore::valid_splits({false, false, false, true, false, true, true, true}).size(), 160u);
  EXPECT_TRUE(phm_explore::valid_splits({true, true}).empty());
}

TEST(January, DecisionFollowsTheFixedRules)
{
  phm_explore::JanuaryPair good;
  good.candidate = {2, 1};
  good.comparator = {2, 2};
  good.gain = 0.1;
  const std::vector<phm_explore::JanuaryPair> five(5, good);  // 15 events
  EXPECT_TRUE(phm_explore::january_decision(five).keep);
  auto p = five;
  p[4].candidate = {4, 4};  // 20 events
  EXPECT_FALSE(phm_explore::january_decision(p).pooled_alarms_ok);
  EXPECT_FALSE(phm_explore::january_decision(p).keep);
  p = five;
  p[0].candidate = {8, 8};
  EXPECT_TRUE(phm_explore::january_decision(p).stop1_alarms);
  p = five;
  for (int i = 0; i < 3; ++i) {
    p[i].candidate = {4, 0};  // 3 of 6 transfers over 12 per hour
  }
  EXPECT_TRUE(phm_explore::january_decision(p).stop2);
  p = five;
  p[4].gain = 0.0;
  EXPECT_FALSE(phm_explore::january_decision(p).keep);
  p[0].gain = 0.0;
  EXPECT_TRUE(phm_explore::january_decision(p).stop1);
}

TEST(MatchedFactor, IsTheSmallestThatReachesTheRate)
{
  std::vector<std::pair<double, double>> v;
  for (int i = 1; i <= 10; ++i) {
    v.emplace_back(i, 1.0);
  }
  EXPECT_DOUBLE_EQ(phm_explore::matched_factor(v, 0.10), 9.0);  // only 10 is above 9
  EXPECT_DOUBLE_EQ(phm_explore::matched_factor(v, 0.05), 10.0);
  EXPECT_DOUBLE_EQ(phm_explore::matched_factor({{2.0, 1.0}, {2.0, 1.0}, {1.0, 8.0}}, 0.10), 2.0);
}

}  // namespace
