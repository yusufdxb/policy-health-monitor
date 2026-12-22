// Copyright 2026 Yusuf Guenena. MIT License.
// Stream detectors on a small two-joint toy robot: what each one catches and
// misses, broken input, recording boundaries, mode scaling, fusion and the
// recording-level threshold.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "phm_core/numpy_random.hpp"
#include "phm_core/stream_detectors.hpp"

using phm_core::DetectorPtr;
using phm_core::Matrix;
using phm_core::MaxFusion;
using phm_core::RecordingRefs;
using phm_core::SignalLayout;
using phm_core::StreamRecording;

namespace
{

SignalLayout layout()
{
  SignalLayout l;
  l.gyro = {0};
  l.q = {1, 2};
  l.dq = {3, 4};
  l.dt = 0.02;
  return l;
}

// Columns: gyro, q0, q1, dq0, dq1. Joints follow their action with a lag.
StreamRecording recording(uint64_t seed, std::size_t n = 600)
{
  phm_core::numpy_random::Generator g(seed);
  StreamRecording r;
  r.group = "g" + std::to_string(seed);
  r.x = Matrix(n, 5);
  r.a = Matrix(n, 2);
  double q[2] = {0.0, 0.0};
  double a[2] = {0.0, 0.0};
  const double phase = 6.28 * g.random();
  for (std::size_t t = 0; t < n; ++t) {
    r.x(t, 0) = 0.2 * std::sin(0.3 * static_cast<double>(t) + phase) + 0.02 * g.standard_normal();
    for (std::size_t m = 0; m < 2; ++m) {
      const double v = 10.0 * (a[m] - q[m]);
      q[m] += 0.02 * v;
      r.x(t, 1 + m) = q[m] + 1e-4 * g.standard_normal();
      r.x(t, 3 + m) = v + 0.02 * g.standard_normal();
      a[m] = 0.4 * std::sin(0.15 * static_cast<double>(t) + phase + static_cast<double>(m)) +
        0.02 * g.standard_normal();
      r.a(t, m) = a[m];
    }
  }
  return r;
}

double peak(const std::vector<double> & s, std::size_t from)
{
  return *std::max_element(s.begin() + static_cast<std::ptrdiff_t>(from), s.end());
}

class StreamDetectors : public ::testing::Test
{
protected:
  void SetUp() override
  {
    for (uint64_t s = 0; s < 6; ++s) {
      healthy_.push_back(recording(s));
    }
    for (const auto & r : healthy_) {
      refs_.push_back(&r);
    }
  }
  // Largest score from tick 300 on, relative to the healthy test recording.
  double ratio(DetectorPtr d, const std::function<void(StreamRecording &)> & corrupt)
  {
    d->fit(refs_);
    StreamRecording r = recording(99);
    const double before = peak(d->score(r), 60);
    corrupt(r);
    return peak(d->score(r), 300) / std::max(before, 1e-6);
  }
  std::vector<StreamRecording> healthy_;
  RecordingRefs refs_;
};

void drift(StreamRecording & r, double rate, bool consistent)
{
  for (std::size_t t = 300; t < r.x.rows; ++t) {
    r.x(t, 1) += rate * 0.02 * static_cast<double>(t - 300);
    r.x(t, 3) += consistent ? rate : 0.0;
  }
}

// Scores of the two Mahalanobis detectors on data made with integer arithmetic
// only, hashed bit by bit. The values are those of the first implementation,
// which solved the triangular system row by row; faster code must keep them.
TEST(Mahalanobis, ScoresAreBitForBitThoseOfTheFirstImplementation)
{
  uint64_t state = 12345;
  const auto next = [&state]() {
      state = state * 6364136223846793005ull + 1442695040888963407ull;
      return static_cast<double>(static_cast<int64_t>(state >> 40) - (1 << 23)) / 4194304.0;
    };
  std::vector<StreamRecording> recs(3);
  for (std::size_t k = 0; k < recs.size(); ++k) {
    recs[k].group = std::to_string(k);
    recs[k].x = Matrix(400, 27);
    recs[k].a = Matrix(400, 12);
    recs[k].z = Matrix(400, 96);
    double slow = 0.0;
    for (std::size_t t = 0; t < 400; ++t) {
      slow = 0.96875 * slow + 0.125 * next();
      for (std::size_t j = 0; j < 27; ++j) {
        recs[k].x(t, j) = next() + (j % 3 == 0 ? slow : 0.0);
      }
      for (std::size_t j = 0; j < 96; ++j) {
        recs[k].z(t, j) = 0.5 * next() + recs[k].x(t, j % 27);
      }
    }
  }
  const auto hash = [&](const phm_core::DetectorPtr & d) {
      d->fit({&recs[0], &recs[1]});
      uint64_t h = 1469598103934665603ull;
      for (double v : d->score(recs[2])) {
        uint64_t bits;
        std::memcpy(&bits, &v, sizeof(bits));
        h = (h ^ bits) * 1099511628211ull;
      }
      return h;
    };
  EXPECT_EQ(hash(phm_core::make_mahalanobis_sensor()), 2500727339547720890ull);
  EXPECT_EQ(hash(phm_core::make_mahalanobis_latent()), 1898037711868639784ull);
}

}  // namespace

TEST_F(StreamDetectors, EachCatchesTheFaultItIsFor)
{
  const auto spike = [](StreamRecording & r) {r.x(400, 0) += 5.0;};
  EXPECT_GT(ratio(phm_core::make_zscore(), spike), 3.0);
  EXPECT_GT(ratio(phm_core::make_rate_limit(), spike), 3.0);
  EXPECT_GT(ratio(phm_core::make_mahalanobis_sensor(), spike), 3.0);
  const auto bias = [](StreamRecording & r) {
      for (std::size_t t = 300; t < r.x.rows; ++t) {
        r.x(t, 0) += 0.6;
      }
    };
  EXPECT_GT(ratio(phm_core::make_cusum(), bias), 3.0);
  const auto clip = [](StreamRecording & r) {
      for (std::size_t t = 300; t < r.x.rows; ++t) {
        r.x(t, 0) = std::min(0.1, r.x(t, 0));
      }
    };
  EXPECT_GT(ratio(phm_core::make_saturation(), clip), 3.0);
  const auto intermittent = [](StreamRecording & r) {
      for (std::size_t t = 300; t < r.x.rows; ++t) {
        if (t % 25 != 0 && t % 25 <= 4) {
          r.x(t, 0) = r.x(t - 1, 0);
        }
      }
    };
  EXPECT_GT(ratio(phm_core::make_repeat_fraction(layout()), intermittent), 3.0);
  const auto noisy_hold = [](StreamRecording & r) {
      phm_core::numpy_random::Generator g(5);
      for (std::size_t t = 300; t < r.x.rows; ++t) {
        r.x(t, 0) = 0.05 + 0.001 * g.standard_normal();
      }
    };
  EXPECT_GT(ratio(phm_core::make_roughness(), noisy_hold), 2.0);
}

TEST_F(StreamDetectors, OnlyCommandTrackingSeesADriftThatIsConsistentAcrossSensors)
{
  const auto consistent = [](StreamRecording & r) {drift(r, 0.05, true);};
  const auto position_only = [](StreamRecording & r) {drift(r, 1.0, false);};
  EXPECT_GT(ratio(phm_core::make_command_tracking(layout()), consistent), 3.0);
  // An encoder whose velocity drifts along satisfies dq = d(q)/dt.
  EXPECT_LT(ratio(phm_core::make_kinematic_residual(layout()), consistent), 1.5);
  EXPECT_GT(ratio(phm_core::make_kinematic_residual(layout()), position_only), 3.0);
  EXPECT_GT(ratio(phm_core::make_state_action_residual(), position_only), 1.5);
}

TEST_F(StreamDetectors, NonFiniteInputAlarmsAndLeavesTheStateAlone)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (int k = 0; k < 9; ++k) {
    const std::vector<std::function<DetectorPtr()>> all = {
      []() {return phm_core::make_zscore();}, []() {return phm_core::make_rate_limit();},
      []() {return phm_core::make_cusum();},
      []() {return phm_core::make_repeat_fraction(layout());},
      []() {return phm_core::make_saturation();}, []() {return phm_core::make_roughness();},
      []() {return phm_core::make_mahalanobis_sensor();},
      []() {return phm_core::make_state_action_residual();},
      []() {return phm_core::make_command_tracking(layout());}};
    const DetectorPtr a = all[static_cast<std::size_t>(k)]();
    const DetectorPtr b = all[static_cast<std::size_t>(k)]();
    a->fit(refs_);
    b->fit(refs_);
    const StreamRecording r = recording(7);
    for (std::size_t t = 0; t < 200; ++t) {
      if (t == 100) {
        std::vector<double> bad(r.x.row(t), r.x.row(t) + 5);
        bad[2] = nan;
        EXPECT_TRUE(std::isinf(a->update(bad.data(), r.a.row(t), nullptr))) << k;
      }
      EXPECT_EQ(
        a->update(r.x.row(t), r.a.row(t), nullptr), b->update(r.x.row(t), r.a.row(t), nullptr))
        << "detector " << k << " tick " << t;
    }
  }
}

TEST_F(StreamDetectors, FittingFormsNoDifferenceAcrossRecordings)
{
  // The same data with a large offset per recording: only the joins jump.
  auto shifted = healthy_;
  RecordingRefs refs;
  for (std::size_t i = 0; i < shifted.size(); ++i) {
    for (std::size_t t = 0; t < shifted[i].x.rows; ++t) {
      shifted[i].x(t, 0) += 100.0 * static_cast<double>(i);
    }
    refs.push_back(&shifted[i]);
  }
  const auto a = phm_core::make_rate_limit();
  const auto b = phm_core::make_rate_limit();
  a->fit(refs_);
  b->fit(refs);
  const StreamRecording r = recording(3);
  EXPECT_NEAR(peak(a->score(r), 1), peak(b->score(r), 1), 1e-6);
}

TEST_F(StreamDetectors, ModeScalingKeepsAQuietModeSensitive)
{
  // Every sensor is ten times quieter in mode 0 than in mode 1.
  auto recs = healthy_;
  RecordingRefs refs;
  for (auto & r : recs) {
    for (std::size_t t = 0; t < r.x.rows; ++t) {
      r.mode.push_back(t < 300 ? 0 : 1);
      for (std::size_t j = 0; j < r.x.cols; ++j) {
        r.x(t, j) *= t < 300 ? 0.1 : 1.0;
      }
    }
    refs.push_back(&r);
  }
  const auto d = phm_core::make_mode_scaled(phm_core::make_rate_limit());
  d->fit(refs);
  const double base[5] = {0.0, 0.0, 0.0, 0.0, 0.0};
  const double step[5] = {0.1, 0.0, 0.0, 0.0, 0.0};
  const double a[2] = {0.0, 0.0};
  d->update(base, a, nullptr, 0);
  const double quiet = d->update(step, a, nullptr, 0);
  d->reset();
  d->update(base, a, nullptr, 1);
  const double busy = d->update(step, a, nullptr, 1);
  EXPECT_GT(quiet, 5.0 * busy);
  EXPECT_THROW(d->update(step, a, nullptr, 2), std::invalid_argument);
}

TEST_F(StreamDetectors, FusionReportsItsDominantMemberAndNeedsTwoGroups)
{
  MaxFusion f(
    {[]() {return phm_core::make_repeat_fraction(layout());},
      []() {return phm_core::make_rate_limit();}});
  f.fit(refs_);
  const StreamRecording r = recording(11);
  f.reset();
  for (std::size_t t = 0; t < 100; ++t) {
    f.update(r.x.row(t), r.a.row(t), nullptr);
  }
  std::vector<double> x(r.x.row(100), r.x.row(100) + 5);
  x[0] += 5.0;
  EXPECT_GT(f.update(x.data(), r.a.row(100), nullptr), 1.0);
  EXPECT_EQ(f.dominant(), 1u);

  auto same = healthy_;
  RecordingRefs one_group;
  for (auto & s : same) {
    s.group = "one session";
    one_group.push_back(&s);
  }
  EXPECT_THROW(f.fit(one_group), std::invalid_argument);
}

TEST_F(StreamDetectors, RejectsBadFits)
{
  const auto d = phm_core::make_zscore();
  EXPECT_THROW(d->fit({}), std::invalid_argument);
  EXPECT_THROW(d->update(healthy_[0].x.row(0), healthy_[0].a.row(0), nullptr), std::logic_error);
  StreamRecording bad = healthy_[0];
  bad.x(3, 1) = std::numeric_limits<double>::infinity();
  EXPECT_THROW(d->fit({&bad}), std::invalid_argument);
  EXPECT_THROW(phm_core::make_mahalanobis_latent()->fit(refs_), std::invalid_argument);
  SignalLayout wrong = layout();
  wrong.q.push_back(9);
  wrong.dq.push_back(9);
  EXPECT_THROW(phm_core::make_kinematic_residual(wrong)->fit(refs_), std::invalid_argument);
}

TEST_F(StreamDetectors, ConstantSensorChannelIsRefused)
{
  // Stuck at one value in all fitting data: a 1e-6 change must not become a
  // thousand-sigma alarm, so there is no fit at all.
  for (auto & r : healthy_) {
    for (std::size_t t = 0; t < r.x.rows; ++t) {
      r.x(t, 0) = 0.25;
    }
  }
  for (const auto & make : std::vector<std::function<DetectorPtr()>>{
      []() {return phm_core::make_zscore();}, []() {return phm_core::make_rate_limit();},
      []() {return phm_core::make_cusum();}, []() {return phm_core::make_roughness();},
      []() {return phm_core::make_mahalanobis_sensor();},
      []() {return phm_core::make_state_action_residual();}})
  {
    EXPECT_THROW(make()->fit(refs_), std::invalid_argument);
  }
}

TEST_F(StreamDetectors, DeadLatentUnitIsIgnored)
{
  RecordingRefs refs;
  for (auto & r : healthy_) {
    r.z = Matrix(r.x.rows, 3);
    for (std::size_t t = 0; t < r.x.rows; ++t) {
      r.z(t, 0) = r.x(t, 0);
      r.z(t, 1) = r.x(t, 3);
    }
    refs.push_back(&r);
  }
  const auto d = phm_core::make_mahalanobis_latent();
  d->fit(refs);
  StreamRecording r = healthy_[0];
  const auto before = d->score(r);
  for (std::size_t t = 0; t < r.z.rows; ++t) {
    r.z(t, 2) = 1e-6;
  }
  EXPECT_EQ(d->score(r), before);
}

TEST_F(StreamDetectors, ResolutionNeedsAFit)
{
  for (const auto & make : std::vector<std::function<DetectorPtr()>>{
      []() {return phm_core::make_zscore();},
      []() {return phm_core::make_repeat_fraction(layout(), 50);},
      []() {return phm_core::make_saturation();},
      []() {return phm_core::make_mode_scaled(phm_core::make_saturation());}})
  {
    EXPECT_THROW(make()->resolution(), std::logic_error);
  }
  const auto repeat = phm_core::make_repeat_fraction(layout(), 50);
  repeat->fit(refs_);
  EXPECT_DOUBLE_EQ(repeat->resolution(), 0.02);
  const auto saturation = phm_core::make_saturation();
  saturation->fit(refs_);
  EXPECT_GT(saturation->resolution(), 0.0);
}

TEST_F(StreamDetectors, FirstRepeatAfterARepeatFreeFitIsNotUnbounded)
{
  const auto d = phm_core::make_mode_scaled(phm_core::make_repeat_fraction(layout(), 50));
  d->fit(refs_);
  StreamRecording r = recording(42);
  r.x(100, 0) = r.x(99, 0);
  EXPECT_DOUBLE_EQ(peak(d->score(r), 0), 1.0);  // one repeat is one unit
}

TEST(RecordingThreshold, UsesTheConformalRankOverRecordings)
{
  std::vector<double> m;
  for (int i = 1; i <= 19; ++i) {
    m.push_back(i);
  }
  const auto a = phm_core::recording_threshold(m, 0.1);  // ceil(20 * 0.9) = 18
  EXPECT_DOUBLE_EQ(a.threshold, 18.0);
  EXPECT_NEAR(a.alpha, 0.1, 1e-12);
  // 19 recordings cannot support 1 percent: the maximum, at 1 / 20.
  const auto b = phm_core::recording_threshold(m, 0.01);
  EXPECT_DOUBLE_EQ(b.threshold, 19.0);
  EXPECT_NEAR(b.alpha, 0.05, 1e-12);
  EXPECT_THROW(phm_core::recording_threshold({}, 0.1), std::invalid_argument);
}

TEST(RecordingThreshold, HoldsItsLevelOnExchangeableRecordings)
{
  // 2000 draws of 19 calibration maxima plus one new recording.
  phm_core::numpy_random::Generator g(1);
  int exceed = 0;
  for (int k = 0; k < 2000; ++k) {
    std::vector<double> m(19);
    for (double & v : m) {
      v = std::exp(g.standard_normal());
    }
    exceed += std::exp(g.standard_normal()) >
      phm_core::recording_threshold(m, 0.1).threshold ? 1 : 0;
  }
  EXPECT_NEAR(exceed / 2000.0, 0.1, 0.02);
}
