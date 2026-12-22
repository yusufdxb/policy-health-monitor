// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. Why the calibration of fusion_all does not transfer between
// sessions, and what a few re-calibration methods would gain and lose. Uses the
// frozen detectors as they are; changes nothing they are evaluated with. See
// PROTOCOL.md in this directory. Offline only.
#ifndef CALIBRATION_TRANSFER__CALIBRATION_TRANSFER_HPP_
#define CALIBRATION_TRANSFER__CALIBRATION_TRANSFER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "phm_bench/fault_eval.hpp"
#include "phm_core/stream_detectors.hpp"

namespace phm_explore
{

using phm_bench::RobotRecording;
using phm_core::Matrix;
using phm_core::StreamRecording;

// --- Data guard -------------------------------------------------------------
// Throws std::runtime_error unless `path` is one of the 16 development
// recordings. A name that belongs to the 2026-10-20 test day is refused before
// the file is opened, anything else by its content, so a renamed copy of a
// test recording is refused as well.
void require_development_file(const std::string & path);
// Every file of the manifest passes the guard before any is loaded.
std::vector<RobotRecording> load_development(
  const std::string & dir, const std::string & manifest);

// --- Frozen fusion, taken apart ---------------------------------------------
constexpr std::size_t kWarmup = 50;   // ticks before anything is scored
constexpr std::size_t kWindow = 50;   // healthy window of the adaptive methods
const std::vector<phm_core::MaxFusion::Factory> & components();
const std::vector<std::string> & component_names();

// Sensors, action and mode from the end of the warm-up on, without the latent.
StreamRecording judged_stream(const RobotRecording & r);

using Refs = std::vector<const StreamRecording *>;

// The members and scales of phm_core::MaxFusion, with the per-component scores
// kept so that other limits can be tried on them.
class Components
{
public:
  Components(const Refs & fit, std::size_t folds);
  Matrix score(const StreamRecording & r);   // ticks x components
  const std::vector<double> & scale() const {return scale_;}
  const std::vector<double> & floor() const {return floor_;}
  // Cross-fitted scores of the fitting recordings, in their order.
  const std::vector<Matrix> & held_out() const {return held_out_;}

private:
  std::vector<phm_core::DetectorPtr> members_;
  std::vector<double> scale_;
  std::vector<double> floor_;
  std::vector<Matrix> held_out_;
};

enum Method : std::size_t
{
  kFrozen, kRobust, kRezero, kModeLimit, kBetween, kStartupGain, kMethods
};
const std::array<const char *, kMethods> & method_names();

// Turns component scores into score / limit per tick: above 1 is an alarm.
struct Rule
{
  std::array<std::vector<double>, phm_core::kModes> center;
  std::array<std::vector<double>, phm_core::kModes> width;
  std::array<double, phm_core::kModes> limit{1.0, 1.0};
  bool startup_gain = false;
  std::vector<double> ratio(const Matrix & scores, const std::vector<uint8_t> & mode) const;
};
Rule make_rule(
  Method m, Components & c, const Refs & fit, const Refs & threshold);
// The one rule without a fit/threshold split; `c` was fitted on `sessions`
// with one fold per session.
Rule between_session_rule(const Components & c, const Refs & sessions);
// Quantile 5/6 of Student's t.
double t_five_sixths(std::size_t degrees);

// --- Injection --------------------------------------------------------------
// A fault of phm_bench::fault_specs(), or "joint_offset" (step on one encoder)
// or "gyro_noise", present in ticks [begin, end).
struct Injection
{
  std::string fault;
  double severity = 0.0;
  std::size_t begin = 0;
  std::size_t end = 0;
  uint64_t seed = 0;
};
// Returns whether any sample changed.
bool inject(Matrix & x, const Injection & f);

// Median of each sensor channel over the healthy window (ticks kWarmup to
// kWarmup + kWindow of a raw recording).
std::vector<double> window_median(const Matrix & x);

// Fit masks over sessions: at least two moving sessions to fit on and one for
// the limit.
std::vector<uint64_t> valid_splits(const std::vector<bool> & moving);

// Smallest factor on the limit that brings the weighted share of ratios above
// it to `rate` or less.
double matched_factor(std::vector<std::pair<double, double>> ratio_weight, double rate);

// --- Studies: file name to CSV text -----------------------------------------
using Tables = std::map<std::string, std::string>;
Tables diagnose(const std::vector<RobotRecording> & recordings, int threads);
Tables compare_methods(const std::vector<RobotRecording> & recordings, int threads);
Tables synthetic_worlds(std::size_t worlds, std::size_t splits, int threads);
// A synthetic session shaped like the recorded ones; advances `seed`.
RobotRecording shaped_session(uint64_t * seed, bool walk);
// The split sensitivity without any difference between sessions, and with a
// joint shift between calibration and test.
Tables shift_worlds(std::size_t worlds, int threads);

// --- docs/JANUARY_VALIDATION.md on simulated data ----------------------------
constexpr double kJanuaryHours = 10 * 20 * 59.0 / 3600.0;  // judged in five pairs
struct JanuaryPair
{
  std::array<int, 2> candidate{};   // false alarm events per transfer
  std::array<int, 2> comparator{};
  std::array<int, 2> existing{};
  std::array<int, 2> candidate_alone{};   // fusion_all without the existing detectors
  std::array<int, 2> comparator_alone{};
  std::array<int, 2> alarmed{};     // recordings the candidate alarms on
  double gain = 0.0;                // detection, candidate minus comparator
};
struct JanuaryDecision
{
  bool stop1 = false;
  bool stop1_alarms = false;
  bool stop2 = false;
  bool pooled_alarms_ok = false;  // at most 19 events
  bool alarms_ok = false;         // and at most 3 in at least 8 of 10 transfers
  bool detection_ok = false;
  bool keep = false;
};
// The stop rules after pairs 1 and 3 and step 4 of the decision, for up to
// five pairs in order.
JanuaryDecision january_decision(const std::vector<JanuaryPair> & pairs);
// Day pairs with no shift of any kind, existing detectors included.
Tables january_without_shift(std::size_t pairs, int threads);

}  // namespace phm_explore

#endif  // CALIBRATION_TRANSFER__CALIBRATION_TRANSFER_HPP_
