// Copyright 2026 Yusuf Guenena. MIT License.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "phm_core/matrix.hpp"
#include "phm_core/numpy_random.hpp"
#include "phm_core/signal_detectors.hpp"

namespace
{

// Smooth oscillatory + AR(1) 4-channel signal: ch 0..1 gyro-like, ch 2 q, ch 3 dq.
phm_core::Matrix make_smooth_kinematic_stream(std::size_t n, uint64_t seed, double dt = 0.02)
{
  phm_core::numpy_random::Generator rng(seed);
  phm_core::Matrix m(n, 4, 0.0);
  double q = 0.0;
  double g0 = 0.0;
  double g1 = 0.0;
  for (std::size_t t = 0; t < n; ++t) {
    const double tt = static_cast<double>(t) * dt;
    const double dq = 0.8 * std::cos(2.0 * 3.14159265 * 0.7 * tt) + 0.02 * rng.standard_normal();
    if (t > 0) {
      q += 0.5 * (dq + m(t - 1, 3)) * dt;
    }
    g0 = 0.92 * g0 + 0.08 * std::sin(2.0 * 3.14159265 * 0.5 * tt) + 0.015 * rng.standard_normal();
    g1 = 0.92 * g1 + 0.08 * std::cos(2.0 * 3.14159265 * 0.5 * tt) + 0.015 * rng.standard_normal();
    m(t, 0) = g0;
    m(t, 1) = g1;
    m(t, 2) = q;
    m(t, 3) = dq;
  }
  return m;
}

double max_tail(const std::vector<double> & v, std::size_t start)
{
  double best = -std::numeric_limits<double>::infinity();
  for (std::size_t i = start; i < v.size(); ++i) {
    if (std::isfinite(v[i]) && v[i] > best) {
      best = v[i];
    }
  }
  return best;
}

}  // namespace

TEST(SignalDetectorsTest, FirstDiffCatchesOneTickSpike)
{
  const auto cal = make_smooth_kinematic_stream(400, 1);
  auto eval = make_smooth_kinematic_stream(200, 2);

  phm_core::FirstDiffJumpDetector det;
  det.fit(cal);
  const auto clean = det.score_stream(eval);
  const double clean_max = max_tail(clean, 10);

  eval(100, 0) += 2.0;  // 1-tick spike
  const auto faulted = det.score_stream(eval);
  EXPECT_GT(faulted[100], clean_max * 5.0);
}

TEST(SignalDetectorsTest, CusumAndEwmaCatchSlowDrift)
{
  const auto cal = make_smooth_kinematic_stream(400, 10);
  auto eval = make_smooth_kinematic_stream(300, 11);

  phm_core::CusumDriftDetector cusum;
  phm_core::EwmaDriftDetector ewma;
  cusum.fit(cal);
  ewma.fit(cal);

  const double clean_c = max_tail(cusum.score_stream(eval), 20);
  const double clean_e = max_tail(ewma.score_stream(eval), 20);

  for (std::size_t t = 100; t < eval.rows; ++t) {
    eval(t, 0) += 0.5 * static_cast<double>(t - 100) * 0.02;
  }
  const double fault_c = max_tail(cusum.score_stream(eval), 100);
  const double fault_e = max_tail(ewma.score_stream(eval), 100);

  EXPECT_GT(fault_c, clean_c * 3.0);
  EXPECT_GT(fault_e, clean_e * 2.5);
}

TEST(SignalDetectorsTest, WindowedRepeatCatchesIntermittentFreeze)
{
  const auto cal = make_smooth_kinematic_stream(400, 20);
  auto eval = make_smooth_kinematic_stream(300, 21);

  phm_core::WindowedRepeatConfig cfg;
  cfg.window = 50;
  cfg.groups = {{0, 1}, {2, 3}};
  phm_core::WindowedRepeatDetector det(cfg);
  det.fit(cal);

  const double clean_max = max_tail(det.score_stream(eval), 50);
  EXPECT_NEAR(clean_max, 0.0, 1e-9);

  // Intermittent freeze: 3 ticks held every 25 ticks (below exact-stale max=5).
  for (std::size_t s = 100; s < eval.rows; s += 25) {
    for (std::size_t k = 1; k < 3 && s + k < eval.rows; ++k) {
      for (std::size_t c = 0; c < eval.cols; ++c) {
        eval(s + k, c) = eval(s, c);
      }
    }
  }
  const double fault_max = max_tail(det.score_stream(eval), 100);
  EXPECT_GE(fault_max, 3.0);
}

TEST(SignalDetectorsTest, ClippingSaturationCatchesUnknownClip)
{
  const auto cal = make_smooth_kinematic_stream(400, 30);
  auto eval = make_smooth_kinematic_stream(300, 31);

  phm_core::ClippingSaturationDetector det;
  det.fit(cal);
  const double clean_max = max_tail(det.score_stream(eval), 30);

  // Clip channel 3 (dq) at +/- 0.35 without telling the detector the cap.
  for (std::size_t t = 100; t < eval.rows; ++t) {
    eval(t, 3) = std::max(-0.35, std::min(0.35, eval(t, 3)));
  }
  const double fault_max = max_tail(det.score_stream(eval), 100);
  EXPECT_GT(fault_max, clean_max + 5.0);
}

TEST(SignalDetectorsTest, RoughnessVarianceCatchesNoisyHold)
{
  const auto cal = make_smooth_kinematic_stream(400, 40);
  auto eval = make_smooth_kinematic_stream(300, 41);

  phm_core::RoughnessVarianceDetector det;
  det.fit(cal);
  const double clean_max = max_tail(det.score_stream(eval), 40);

  // Replace channel 0 with a noisy hold (white noise around frozen value).
  phm_core::numpy_random::Generator rng(42);
  const double held = eval(100, 0);
  for (std::size_t t = 100; t < eval.rows; ++t) {
    eval(t, 0) = held + 0.08 * rng.standard_normal();
  }
  const double fault_max = max_tail(det.score_stream(eval), 100);
  EXPECT_GT(fault_max, clean_max * 2.0);
}

TEST(SignalDetectorsTest, DynamicsConsistencyCatchesJointDriftAndClip)
{
  const auto cal = make_smooth_kinematic_stream(400, 50);
  auto eval_drift = make_smooth_kinematic_stream(300, 51);
  auto eval_clip = eval_drift;

  phm_core::DynamicsConsistencyConfig cfg;
  cfg.dt = 0.02;
  cfg.q_indices = {2};
  cfg.dq_indices = {3};
  phm_core::DynamicsConsistencyDetector det(cfg);
  det.fit(cal);

  const double clean_max = max_tail(det.score_stream(eval_drift), 25);

  // Slow joint position drift: 0.1 rad/s on q (ch 2), dq (ch 3) unchanged.
  for (std::size_t t = 100; t < eval_drift.rows; ++t) {
    eval_drift(t, 2) += 0.1 * static_cast<double>(t - 100) * 0.02;
  }
  EXPECT_GT(max_tail(det.score_stream(eval_drift), 100), clean_max * 3.0);

  // Joint velocity clip: +/-0.3 rad/s on dq (ch 3), q (ch 2) unchanged.
  for (std::size_t t = 100; t < eval_clip.rows; ++t) {
    eval_clip(t, 3) = std::max(-0.3, std::min(0.3, eval_clip(t, 3)));
  }
  EXPECT_GT(max_tail(det.score_stream(eval_clip), 100), clean_max * 3.0);
}

TEST(SignalDetectorsTest, NonFiniteInputPropagatesNanWithoutCorruptingState)
{
  const auto cal = make_smooth_kinematic_stream(100, 60);
  phm_core::CusumDriftDetector det;
  det.fit(cal);
  std::vector<double> bad = {0.0, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0};
  EXPECT_TRUE(std::isnan(det.score_frame(bad.data(), bad.size())));
  const double after = det.score_frame(cal.row(10), cal.cols);
  EXPECT_TRUE(std::isfinite(after));
}

TEST(SignalDetectorsTest, InvalidConfigsThrow)
{
  EXPECT_THROW(phm_core::ChannelBoundsDetector({0.0, true}), std::invalid_argument);
  EXPECT_THROW(phm_core::CusumDriftDetector({-1.0, 0.99, 1e-4}), std::invalid_argument);
  EXPECT_THROW(phm_core::EwmaDriftDetector({0.0, 1e-4}), std::invalid_argument);
  EXPECT_THROW(phm_core::WindowedRepeatDetector({1, {}}), std::invalid_argument);
  EXPECT_THROW(phm_core::ClippingSaturationDetector({2, 1e-6, 1e-4}), std::invalid_argument);
  EXPECT_THROW(phm_core::RoughnessVarianceDetector({2, 1e-8, 0.02}), std::invalid_argument);
}
