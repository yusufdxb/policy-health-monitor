// Copyright 2026 Yusuf Guenena. MIT License.
// Per-tick fault detectors on a robot policy's input and output streams.
//
// Each detector is fitted on healthy recordings, then scores one control tick
// at a time: higher means less like the healthy data. A score has no fixed
// meaning across detectors; an alarm threshold comes from
// recording_threshold() on healthy recordings that were not used for fitting.
//
// Conventions shared by all of them:
//   * Fitting never forms a difference, lag or window across two recordings.
//   * A tick containing NaN or Inf scores +infinity and does not touch the
//     detector state, so broken input is never reported as healthy.
//   * There is no timestamp input. Successive samples are taken to be one
//     nominal tick (SignalLayout::dt) apart, as a fixed-rate policy loop makes
//     them. A late tick therefore looks like a faster motion; the jitter in the
//     fitting data sets how much of that is tolerated. After a gap or a restart
//     the caller must reset(), and a stalled stream is not seen here at all:
//     that is what the dead-topic and rate checks in phm_detectors are for.
//   * A sensor channel that is constant in the fitting data is refused.
//   * Scores are 0 until the detector's window or lag buffer has filled.
//
// The detectors only compute scores. Nothing here publishes or actuates.
#ifndef PHM_CORE__STREAM_DETECTORS_HPP_
#define PHM_CORE__STREAM_DETECTORS_HPP_

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "phm_core/matrix.hpp"

namespace phm_core
{

// Which columns of the sensor matrix hold what, and the nominal tick length.
struct SignalLayout
{
  std::vector<std::size_t> gyro;
  std::vector<std::size_t> q;    // joint positions, one per action element
  std::vector<std::size_t> dq;   // joint velocities, same order as q
  double dt = 0.02;
};

// One continuous recording. Row t of `x` is the sensor sample the policy read
// at tick t, row t of `a` is the action it answered with, row t of `z` its
// latent (0 columns when not recorded). `mode` is an optional per-tick operating
// mode known to the monitor (here: standing or moving, from the command); empty
// means a single mode. `group` names the independent unit the recording belongs
// to (session, robot power cycle).
struct StreamRecording
{
  std::string group;
  Matrix x;
  Matrix a;
  Matrix z;
  std::vector<uint8_t> mode;  // one value < kModes per tick, or empty
};
constexpr std::size_t kModes = 2;

using RecordingRefs = std::vector<const StreamRecording *>;

class StreamDetector
{
public:
  virtual ~StreamDetector() = default;

  // Fit on healthy recordings and reset. Throws std::invalid_argument on
  // empty input, inconsistent dimensions or a sensor channel without variation.
  void fit(const RecordingRefs & recordings);
  // Drop per-stream state; the fit is kept.
  virtual void reset() = 0;
  // Score tick t from rows of x, a and z (z may be null for detectors that do
  // not read the latent). Throws std::invalid_argument for mode >= kModes.
  double update(const double * x, const double * a, const double * z, std::size_t mode = 0);
  // Smallest nonzero score a counting detector can produce, 0 for the others.
  // Scales never go below it, so a count that was always zero while fitting
  // does not turn the first single event into an unbounded score. It depends on
  // the fit; throws std::logic_error before fit().
  double resolution() const;
  // reset(), then one score per tick.
  std::vector<double> score(const StreamRecording & r);
  // Independent copy, fit and per-stream state included: updating it from here
  // gives what updating the original would give.
  virtual std::unique_ptr<StreamDetector> clone() const = 0;

protected:
  StreamDetector() = default;
  StreamDetector(const StreamDetector &) = default;
  virtual double do_resolution() const {return 0.0;}
  virtual void do_fit(const RecordingRefs & recordings) = 0;
  virtual double do_update(const double * x, const double * a, const double * z) = 0;
  virtual bool uses_action() const {return false;}
  virtual bool uses_latent() const {return false;}

  std::size_t mode_ = 0;  // mode of the tick being scored
  std::size_t nx_ = 0;
  std::size_t na_ = 0;
  std::size_t nz_ = 0;
  bool fitted_ = false;
};

using DetectorPtr = std::unique_ptr<StreamDetector>;

// --- Simple per-channel baselines ------------------------------------------

// max over channels |x - mean| / std.
DetectorPtr make_zscore();
// max over channels |x[t] - x[t-1]| / std of that difference.
DetectorPtr make_rate_limit();
// Two-sided CUSUM per channel on z = (x - mean) / std with slack k.
DetectorPtr make_cusum(double slack = 1.0);

// --- Temporal ---------------------------------------------------------------

// Largest fraction of the last `window` ticks in which a sensor group (the
// gyro; each joint's q and dq) repeated its previous sample exactly. Counts
// intermittent holds that never reach a consecutive-run limit.
DetectorPtr make_repeat_fraction(const SignalLayout & layout, std::size_t window = 50);
// Fraction of the last `window` ticks a channel sat exactly on that window's
// minimum or maximum, relative to the most seen while fitting.
DetectorPtr make_saturation(std::size_t window = 50);
// Per channel over `window` ticks: log mean squared difference (both sides)
// and von Neumann ratio (upper side), scaled by their healthy range. A noisy
// hold is too quiet, too rough, or both.
DetectorPtr make_roughness(std::size_t window = 25);

// --- Distributional ---------------------------------------------------------

// Mahalanobis distance per dimension on standardized channels, with
// Ledoit-Wolf shrinkage toward the identity and exponential smoothing.
DetectorPtr make_mahalanobis_sensor(double smoothing = 0.2);
DetectorPtr make_mahalanobis_latent(double smoothing = 0.2);

// --- Cross-signal and command tracking --------------------------------------

// Joint position increment against the recorded joint velocity.
DetectorPtr make_kinematic_residual(const SignalLayout & layout);
// One-step ridge prediction of every sensor channel from the previous sample
// and the last two actions.
DetectorPtr make_state_action_residual();
// Joint position predicted from that joint's last `lags` actions only. The
// measured position is never an input, so a slow sensor drift is not absorbed
// by the prediction.
DetectorPtr make_command_tracking(const SignalLayout & layout, std::size_t lags = 6);

// --- Mode scaling -----------------------------------------------------------

// Divides another detector's score by the largest score it gave its own fitting
// data in the same mode. Without this, limits wide enough for walking hide
// faults while the robot stands. A mode absent from the fitting data uses the
// largest scale seen in any mode.
DetectorPtr make_mode_scaled(DetectorPtr inner);

// --- Fusion -----------------------------------------------------------------

// max_i score_i / scale_i. scale_i is the largest score detector i gives to a
// healthy recording that it was not fitted on, from cross-fitting over groups
// (at most `folds` folds, never splitting a group).
class MaxFusion : public StreamDetector
{
public:
  using Factory = std::function<DetectorPtr()>;
  explicit MaxFusion(std::vector<Factory> factories, std::size_t folds = 4);
  MaxFusion(const MaxFusion & other);
  MaxFusion & operator=(const MaxFusion &) = delete;
  std::unique_ptr<StreamDetector> clone() const override;
  void reset() override;
  const std::vector<double> & scales() const {return scale_;}
  // Member that set the last score.
  std::size_t dominant() const {return dominant_;}

protected:
  void do_fit(const RecordingRefs & recordings) override;
  double do_update(const double * x, const double * a, const double * z) override;
  bool uses_action() const override {return true;}

private:
  std::vector<Factory> factories_;
  std::size_t folds_;
  std::vector<DetectorPtr> members_;
  std::vector<double> scale_;
  std::size_t dominant_ = 0;
};

// --- Alarm threshold --------------------------------------------------------

struct RecordingThreshold
{
  double threshold = 0.0;
  // Bound on P(a new recording's maximum exceeds the threshold) if the new and
  // the calibration recordings are exchangeable. That assumption is about
  // whole recordings, not ticks, and is not testable from few sessions.
  double alpha = 1.0;
};

// Split-conformal threshold with the recording as the unit: the
// ceil((n + 1)(1 - alpha))-th smallest of the n per-recording maxima. When n is
// too small for the requested alpha, the largest maximum is used and `alpha`
// reports the level actually reached, 1 / (n + 1).
RecordingThreshold recording_threshold(std::vector<double> recording_maxima, double alpha);

}  // namespace phm_core

#endif  // PHM_CORE__STREAM_DETECTORS_HPP_
