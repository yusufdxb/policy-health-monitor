// Copyright 2026 Yusuf Guenena. MIT License.
// The fault evaluation's own guarantees: no leakage, paired injection, honest
// attribution, exact intervals, and the existing detector scored as it runs.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <filesystem>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "phm_bench/fault_eval.hpp"

using phm_bench::RobotRecording;
using phm_bench::Split;
using phm_bench::Trace;

namespace
{

RobotRecording session(uint64_t seed, Split split, std::size_t ticks = 300)
{
  RobotRecording r = phm_bench::simulate_session(seed, ticks).recording;
  r.split = split;
  return r;
}

std::string leakage(const std::vector<RobotRecording> & r)
{
  try {
    phm_bench::check_no_leakage(r);
  } catch (const std::runtime_error & e) {
    return e.what();
  }
  return "";
}

Trace trace(std::size_t n, std::vector<std::size_t> alarms)
{
  Trace t;
  t.score.assign(n, 0.0);
  t.alarm.assign(n, 0);
  for (std::size_t a : alarms) {
    t.score[a] = 2.0;
    t.alarm[a] = 1;
  }
  return t;
}

}  // namespace

TEST(Leakage, IndependentSessionsPass)
{
  EXPECT_EQ(
    leakage({session(1, Split::kFit), session(2, Split::kThreshold), session(3, Split::kEval)}),
    "");
}

TEST(Leakage, SessionInTwoSplitsIsRejected)
{
  auto a = session(1, Split::kFit);
  auto b = session(2, Split::kEval);
  b.session = a.session;
  EXPECT_NE(leakage({a, b}).find("is in both fit and eval"), std::string::npos);
  b.split = Split::kFit;  // two recordings of one session in the same split are fine
  EXPECT_EQ(leakage({a, b}), "");
}

TEST(Leakage, CopiedDataUnderAnotherNameIsRejected)
{
  auto a = session(1, Split::kFit);
  auto b = session(2, Split::kEval);
  // Ten rows of the calibration data spliced into an eval recording.
  for (std::size_t t = 0; t < 10; ++t) {
    std::copy(a.x.row(100 + t), a.x.row(100 + t) + a.x.cols, b.x.row(200 + t));
  }
  EXPECT_NE(leakage({a, b}).find("repeats data from"), std::string::npos);
}

TEST(Leakage, DuplicateNameIsRejected)
{
  auto a = session(1, Split::kFit);
  EXPECT_NE(leakage({a, a}).find("listed twice"), std::string::npos);
}

TEST(Leakage, LoadingALeakyManifestFails)
{
  char dir[] = "/tmp/phm_fault_eval_XXXXXX";
  ASSERT_NE(mkdtemp(dir), nullptr);
  phm_bench::Dataset d;
  d.policy = phm_bench::synthetic_policy();
  d.recordings = {session(1, Split::kFit), session(2, Split::kEval)};
  phm_bench::save_dataset(dir, d);
  const auto back = phm_bench::load_dataset(dir);
  ASSERT_EQ(back.recordings.size(), 2u);
  EXPECT_EQ(back.recordings[1].x.data, d.recordings[1].x.data);
  EXPECT_EQ(back.recordings[1].split, Split::kEval);
  // The recomputed latent survives the round trip.
  EXPECT_EQ(
    phm_bench::to_stream(back.recordings[0], back.policy).z.data,
    phm_bench::to_stream(d.recordings[0], d.policy).z.data);
  std::filesystem::copy_file(
    std::string(dir) + "/" + d.recordings[0].name, std::string(dir) + "/renamed.npz");
  FILE * f = std::fopen((std::string(dir) + "/leaky.csv").c_str(), "w");
  std::fprintf(
    f, "file,session,split\n%s,a,fit\nrenamed.npz,b,eval\n", d.recordings[0].name.c_str());
  std::fclose(f);
  EXPECT_THROW(phm_bench::load_dataset(dir, "leaky.csv"), std::runtime_error);
  std::filesystem::remove_all(dir);
}

TEST(Faults, EveryFaultActsOnlyAfterItsOnset)
{
  for (const auto & spec : phm_bench::fault_specs()) {
    const auto clean = phm_bench::simulate_session(5, 900);
    phm_bench::FaultInjector f(spec.name, spec.severities.back(), 150, 3);
    const auto bad = phm_bench::simulate_session(5, 900, &f);
    for (std::size_t t = 0; t < 150; ++t) {
      for (std::size_t j = 0; j < phm_bench::kSensors; ++j) {
        ASSERT_EQ(clean.recording.x(t, j), bad.recording.x(t, j)) << spec.name << " tick " << t;
      }
    }
    EXPECT_TRUE(bad.fault_active) << spec.name;
    EXPECT_NE(clean.recording.x.data, bad.recording.x.data) << spec.name;
  }
  EXPECT_THROW(phm_bench::FaultInjector("nope", 1.0, 0, 0), std::invalid_argument);
}

TEST(Faults, ClippingThatNeverBindsIsReportedInactive)
{
  phm_bench::FaultInjector f("gyro_clip", 100.0, 10, 3);
  EXPECT_FALSE(phm_bench::simulate_session(5, 100, &f).fault_active);
}

TEST(Scoring, AnAlarmTheCleanTwinAlsoRaisesIsNotADetection)
{
  const auto hit = phm_bench::score_window(trace(200, {120}), trace(200, {}), 100, 50);
  EXPECT_TRUE(hit.detected);
  EXPECT_NEAR(hit.latency_s, 0.4, 1e-12);
  EXPECT_FALSE(phm_bench::score_window(trace(200, {120}), trace(200, {140}), 100, 50).detected);
  // Alarm before the onset, or after the horizon.
  EXPECT_FALSE(phm_bench::score_window(trace(200, {90}), trace(200, {}), 100, 50).detected);
  EXPECT_FALSE(phm_bench::score_window(trace(200, {151}), trace(200, {}), 100, 50).detected);
  // Already alarming when the fault starts.
  EXPECT_FALSE(phm_bench::score_window(trace(200, {99, 100}), trace(200, {99}), 100, 50).detected);
}

TEST(Scoring, AlarmsWithinOneSecondAreOneEvent)
{
  EXPECT_EQ(
    phm_bench::alarm_events(trace(400, {10, 60, 61, 100, 200}).alarm, 50),
    (std::vector<std::size_t>{60, 200}));
}

TEST(Scoring, ExactIntervals)
{
  // Zero events in 1 h: the upper 95 percent limit is -ln(0.025).
  const auto none = phm_bench::poisson_rate(0, 1.0);
  EXPECT_EQ(none.lo, 0.0);
  EXPECT_NEAR(none.hi, 3.6889, 1e-3);
  const auto five = phm_bench::poisson_rate(5, 2.0);
  EXPECT_NEAR(five.lo * 2.0, 1.6235, 1e-3);
  EXPECT_NEAR(five.hi * 2.0, 11.6683, 1e-3);
  const auto cp = phm_bench::clopper_pearson(0, 10);
  EXPECT_NEAR(cp.hi, 0.3085, 1e-3);
  const auto mid = phm_bench::clopper_pearson(5, 10);
  EXPECT_NEAR(mid.lo, 0.1871, 1e-3);
  EXPECT_NEAR(mid.hi, 0.8129, 1e-3);
}

namespace
{

// Detector, threshold and alpha of every healthy.csv row.
std::string thresholds(const phm_bench::Dataset & d)
{
  phm_bench::EvalConfig cfg;
  cfg.bootstrap = 10;
  std::istringstream in(phm_bench::evaluate_recordings(d, cfg).healthy_csv);
  std::string out;
  for (std::string line; std::getline(in, line); ) {
    out += line.substr(0, line.find(',', line.find(',', line.find(',') + 1) + 1)) + "\n";
  }
  return out;
}

phm_bench::Dataset small_dataset()
{
  phm_bench::Dataset d;
  d.policy = phm_bench::synthetic_policy();
  for (uint64_t s = 0; s < 6; ++s) {
    d.recordings.push_back(
      session(700 + s, s < 3 ? Split::kFit : s < 5 ? Split::kThreshold : Split::kEval, 400));
  }
  return d;
}

using phm_bench::DetectorBank;
using phm_bench::EvalConfig;
using phm_bench::FaultInjector;
using phm_bench::PolicyMlp;
using phm_bench::fault_specs;
using phm_bench::simulate_session;
using phm_bench::synthetic_policy;
using phm_bench::to_stream;

// Bit for bit, NaN and infinity included.
void expect_same(const std::vector<Trace> & a, const std::vector<Trace> & b)
{
  ASSERT_EQ(a.size(), b.size());
  for (std::size_t d = 0; d < a.size(); ++d) {
    ASSERT_EQ(a[d].score.size(), b[d].score.size());
    ASSERT_EQ(a[d].alarm, b[d].alarm) << DetectorBank::names()[d];
    ASSERT_EQ(
      std::memcmp(a[d].score.data(), b[d].score.data(), a[d].score.size() * sizeof(double)), 0)
      << DetectorBank::names()[d];
  }
}

TEST(FastScoring, RunAndResumeEqualTheReferenceBitForBit)
{
  const PolicyMlp policy = synthetic_policy();
  std::vector<phm_core::StreamRecording> fit;
  std::vector<phm_core::StreamRecording> threshold;
  for (uint64_t i = 0; i < 6; ++i) {
    (i < 4 ? fit : threshold).push_back(
      to_stream(simulate_session(700 + i, 700).recording, policy));
  }
  EvalConfig cfg;
  cfg.alpha = 0.3;
  DetectorBank bank(fit, threshold, cfg);
  const RobotRecording r = simulate_session(800, 900).recording;
  const auto stream = to_stream(r, policy);
  const auto clean = bank.run_reference(stream);
  expect_same(bank.run(stream), clean);
  for (const std::size_t onset : {std::size_t{20}, std::size_t{50}, std::size_t{433}}) {
    DetectorBank::State state = bank.start();
    bank.advance(stream, &state, onset);
    for (const auto & spec : fault_specs()) {
      if (spec.synthetic_only) {
        continue;
      }
      RobotRecording bad = r;
      FaultInjector fault(spec.name, spec.severities.back(), onset, 5);
      for (std::size_t t = 0; t < bad.x.rows; ++t) {
        fault.apply(t, bad.x.row(t));
      }
      const auto s = to_stream(bad, policy);
      const auto expected = bank.run_reference(s);
      expect_same(bank.resume(s, state, clean), expected);
      expect_same(bank.resume(s, state, clean), expected);  // the saved state is not used up
    }
  }
}

TEST(FastScoring, BrokenSamplesTakeTheSamePath)
{
  const PolicyMlp policy = synthetic_policy();
  std::vector<phm_core::StreamRecording> fit;
  for (uint64_t i = 0; i < 4; ++i) {
    fit.push_back(to_stream(simulate_session(700 + i, 700).recording, policy));
  }
  DetectorBank bank({fit[0], fit[1], fit[2]}, {fit[3]}, EvalConfig());
  const auto stream = to_stream(simulate_session(801, 400).recording, policy);
  const auto clean = bank.run(stream);
  DetectorBank::State state = bank.start();
  bank.advance(stream, &state, 200);
  for (const bool action : {false, true}) {
    auto s = stream;
    (action ? s.a : s.x)(250, 4) = std::nan("");
    const auto expected = bank.run_reference(s);
    expect_same(bank.run(s), expected);
    expect_same(bank.resume(s, state, clean), expected);
  }
}

TEST(FastScoring, LatentRunnerEqualsThePolicyBitForBit)
{
  PolicyMlp p = synthetic_policy();
  for (const bool head : {false, true}) {
    if (head) {  // an output layer that is not part of the latent
      p.w.push_back(phm_core::Matrix(phm_bench::kJoints, p.w.back().rows));
      p.b.push_back(std::vector<double>(phm_bench::kJoints, 0.1));
      p.action_head = true;
      p.latent_layers = {1};
    }
    phm_bench::LatentRunner fast(p);
    const auto r = simulate_session(5, 200).recording;
    std::vector<double> a(p.latent_dim());
    std::vector<double> b(p.latent_dim());
    std::vector<double> obs(p.scale.size());
    for (std::size_t t = 0; t < r.x.rows; ++t) {
      for (std::size_t i = 0; i < obs.size(); ++i) {
        obs[i] = r.x(t, i % r.x.cols) * (i % 5 == 0 ? -1.0 : 1.0);
      }
      p.run(obs.data(), a.data(), nullptr);
      fast.run(obs.data(), b.data());
      ASSERT_EQ(std::memcmp(a.data(), b.data(), a.size() * sizeof(double)), 0);
    }
  }
}

TEST(FastScoring, CopiedDetectorsContinueIndependently)
{
  const auto a = to_stream(simulate_session(710, 500).recording, synthetic_policy());
  const auto b = to_stream(simulate_session(711, 500).recording, synthetic_policy());
  const auto d = phm_core::make_mode_scaled(phm_core::make_roughness());
  d->fit({&a, &b});
  const auto expected = d->score(a);
  d->reset();
  for (std::size_t t = 0; t < 250; ++t) {
    d->update(a.x.row(t), a.a.row(t), a.z.row(t), a.mode[t]);
  }
  const auto copy = d->clone();
  for (std::size_t t = 0; t < 100; ++t) {
    d->update(b.x.row(t), b.a.row(t), b.z.row(t), b.mode[t]);  // must not reach the copy
  }
  for (std::size_t t = 250; t < 500; ++t) {
    ASSERT_EQ(copy->update(a.x.row(t), a.a.row(t), a.z.row(t), a.mode[t]), expected[t]);
  }
}

}  // namespace

TEST(Leakage, EvaluatorCalibrationIgnoresTheTestData)
{
  auto d = small_dataset();
  const std::string before = thresholds(d);
  // Ten times larger test data must leave every threshold alone...
  for (double & v : d.recordings.back().x.data) {
    v *= 10.0;
  }
  EXPECT_EQ(thresholds(d), before);
  // ...while the same change to a threshold recording must not.
  for (double & v : d.recordings[4].x.data) {
    v *= 10.0;
  }
  EXPECT_NE(thresholds(d), before);
}

TEST(Leakage, BankRefusesToScoreItsCalibrationSessions)
{
  const auto d = small_dataset();
  std::vector<phm_core::StreamRecording> s;
  for (const auto & r : d.recordings) {
    s.push_back(phm_bench::to_stream(r, d.policy));
  }
  const phm_bench::EvalConfig cfg;
  phm_bench::DetectorBank bank({s[0], s[1], s[2]}, {s[3], s[4]}, cfg);
  EXPECT_THROW(bank.run(s[0]), std::logic_error);
  EXPECT_THROW(bank.run(s[4]), std::logic_error);
  EXPECT_EQ(bank.run(s[5]).size(), phm_bench::DetectorBank::names().size());
}

TEST(SplitSensitivity, PrimarySplitMatchesTheMainEvaluation)
{
  const auto d = small_dataset();
  phm_bench::EvalConfig cfg;
  cfg.bootstrap = 10;
  std::string summary;
  std::istringstream splits(phm_bench::evaluate_calibration_splits(d, cfg, 0, &summary));
  std::string primary;
  int rows = 0;
  for (std::string line; std::getline(splits, line); ++rows) {
    if (line.rfind("11100,1,", 0) == 0) {
      primary = line;
    }
  }
  EXPECT_GT(rows, 10);
  ASSERT_FALSE(primary.empty());
  const auto field = [](const std::string & line, int n) {
      std::istringstream in(line);
      std::string f;
      for (int i = 0; i <= n; ++i) {
        std::getline(in, f, ',');
      }
      return f;
    };
  std::istringstream main_eval(phm_bench::evaluate_recordings(d, cfg).summary_csv);
  for (std::string line; std::getline(main_eval, line); ) {
    const std::string name = field(line, 0);
    const int column = name == "fusion_baselines" ? 3 : name == "fusion_all" ? 4 :
      name == "fusion_baselines_or_existing" ? 5 : name == "fusion_all_or_existing" ? 6 : -1;
    if (column > 0) {
      EXPECT_EQ(field(primary, column), field(line, 2)) << name;
    }
  }
}

TEST(DetectorBank, ExistingLatentDetectorKeepsItsSeverityFloor)
{
  const auto policy = phm_bench::synthetic_policy();
  std::vector<phm_core::StreamRecording> fit;
  std::vector<phm_core::StreamRecording> thr;
  for (uint64_t s = 0; s < 4; ++s) {
    fit.push_back(phm_bench::to_stream(session(10 + s, Split::kFit), policy));
    thr.push_back(phm_bench::to_stream(session(20 + s, Split::kThreshold), policy));
  }
  phm_bench::EvalConfig cfg;
  cfg.ood_threshold = 1.0;
  phm_bench::DetectorBank bank(fit, thr, cfg);
  // Latent with a rolling spread of exactly v: one channel alternating +-sqrt(v).
  const auto alarmed = [&](double v) {
      auto r = thr[0];
      r.group = "not a calibration session";
      for (std::size_t t = 0; t < r.z.rows; ++t) {
        for (std::size_t j = 0; j < r.z.cols; ++j) {
          r.z(t, j) = j == 0 ? (t % 2 == 0 ? 1.0 : -1.0) * std::sqrt(v) : 0.0;
        }
      }
      const auto a = bank.run(r)[0].alarm;
      return std::count(a.begin(), a.end(), 1) > 0;
    };
  EXPECT_FALSE(alarmed(1.10));
  EXPECT_FALSE(alarmed(0.80));  // below the threshold, severity 0.20 < 0.25
  EXPECT_TRUE(alarmed(0.70));
}
