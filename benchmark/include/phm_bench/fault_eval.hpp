// Copyright 2026 Yusuf Guenena. MIT License.
// Fault-detection evaluation on robot recordings: data loading with a leakage
// check, fault injection, a closed-loop synthetic robot, and recording-level
// scoring of the existing PHM detectors, simple baselines and the detectors in
// phm_core/stream_detectors.hpp. No ROS, no hardware access.
//
// The unit of independence is the recording. Splits, thresholds and
// confidence intervals are all formed over whole recordings, never ticks.
#ifndef PHM_BENCH__FAULT_EVAL_HPP_
#define PHM_BENCH__FAULT_EVAL_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include "phm_core/adapters.hpp"
#include "phm_core/matrix.hpp"
#include "phm_core/numpy_random.hpp"
#include "phm_core/ood_core.hpp"
#include "phm_core/stream_detectors.hpp"

namespace phm_bench
{

using phm_core::Matrix;

constexpr std::size_t kJoints = 12;
constexpr std::size_t kSensors = 27;  // gyro 3, q 12, dq 12
constexpr double kTick = 0.02;        // s, 50 Hz policy rate
constexpr std::size_t kQ = 3;         // first q column of the sensor vector
constexpr std::size_t kDq = 15;       // first dq column

phm_core::SignalLayout sensor_layout();

// ---------------------------------------------------------------------------
// Recordings
// ---------------------------------------------------------------------------
enum class Split {kFit, kThreshold, kEval};

// One continuous policy-in-control recording at 50 Hz, joints in policy order.
struct RobotRecording
{
  std::string name;
  std::string session;  // independent unit: never split across Split values
  Split split = Split::kEval;
  Matrix x;             // T x 27 sensors as the policy read them
  Matrix gravity;       // T x 3 projected gravity
  Matrix cmd;           // T x 3 velocity command
  Matrix action;        // T x 12 action the policy answered with
};

// Policy network (ELU MLP) used only to recompute the latent the existing
// detector watches. obs = [gyro, gravity, cmd, q - q0, dq, last action] * scale.
struct PolicyMlp
{
  std::vector<double> q0;
  std::vector<double> scale;
  std::vector<Matrix> w;              // w[i] is out x in
  std::vector<std::vector<double>> b;
  std::vector<std::size_t> latent_layers;  // hidden layers concatenated into the latent
  bool action_head = false;           // the last layer reproduces the logged action

  std::size_t latent_dim() const;
  // Latent for one observation; `action` (optional) receives the last layer.
  void run(const double * obs, double * latent, double * action) const;
};

// The latent of a PolicyMlp, same bits as PolicyMlp::run(): each unit adds its
// inputs in the same order, but all units of a layer advance together.
class LatentRunner
{
public:
  explicit LatentRunner(const PolicyMlp & p);
  void run(const double * obs, double * latent);

private:
  PolicyMlp by_input_;  // weights transposed
  std::size_t last_;    // last layer the latent needs
  std::vector<double> h_;
  std::vector<double> out_;
};

PolicyMlp load_policy(const std::string & npz_path);
void save_policy(const std::string & npz_path, const PolicyMlp & p);

// Reads `dir`/manifest.csv (file,session,split) and the .npz files it names
// (arrays gyro, gravity, cmd, q, dq, action), plus `dir`/policy_mlp.npz.
struct Dataset
{
  std::vector<RobotRecording> recordings;
  PolicyMlp policy;
};
Dataset load_dataset(const std::string & dir, const std::string & manifest = "manifest.csv");
void save_dataset(const std::string & dir, const Dataset & d);

// Throws std::runtime_error if a session appears in more than one split, if
// two recordings share a name, or if sensor rows are duplicated across splits.
void check_no_leakage(const std::vector<RobotRecording> & recordings);

// Detector input: sensors, action, the latent recomputed from `x`, and the mode:
// 1 (moving) while a velocity is commanded and for kSettle ticks after, else 0.
constexpr std::size_t kSettle = 50;
phm_core::StreamRecording to_stream(const RobotRecording & r, const PolicyMlp & p);
// The same for `bad`, a copy of a recording changed from tick `from` on, given the stream of the
// original: only the latent after that tick is computed.
phm_core::StreamRecording to_stream_after(
  const RobotRecording & bad, const PolicyMlp & policy, const phm_core::StreamRecording & clean,
  std::size_t from);

// ---------------------------------------------------------------------------
// Faults
// ---------------------------------------------------------------------------
struct FaultSpec
{
  std::string name;
  std::string unit;
  std::vector<double> severities;  // mildest first
  bool exact_hold;                 // the case the existing detectors were built for
  bool synthetic_only;             // needs the closed-loop robot
};
const std::vector<FaultSpec> & fault_specs();

// Corrupts the sensor vector tick by tick from `onset` on. Channel and event
// times come from the seed only, so all severities of one fault on one
// recording hit the same channel at the same times.
class FaultInjector
{
public:
  FaultInjector(const std::string & fault, double severity, std::size_t onset, uint64_t seed);
  // `x` is the healthy sample in, the sample the policy reads out.
  void apply(std::size_t t, double * x);
  // Actuator torque scale for joint m at tick t (motor_weak only).
  double torque_scale(std::size_t t, std::size_t m) const;
  // True once a returned sample differed from its input, or torque was scaled.
  bool active() const {return active_;}

private:
  std::string fault_;
  double severity_;
  std::size_t onset_;
  phm_core::numpy_random::Generator rng_;
  std::size_t axis_;
  std::size_t joint_;
  double sign_;
  std::array<double, kSensors> held_{};
  std::vector<std::array<double, kSensors>> history_;
  bool active_ = false;
};

// ---------------------------------------------------------------------------
// Synthetic robot
// ---------------------------------------------------------------------------
// Closed loop: 500 Hz joint dynamics with Coulomb friction, stance load and
// foot impacts, sampled by a jittery 50 Hz policy loop that reads the
// (possibly corrupted) sensors and acts on them. Gains, load, gait and biases
// are redrawn per session; the command alternates standing, walking and
// turning. `fault` may be null.
struct SyntheticSession
{
  RobotRecording recording;
  bool fault_active = false;
};
SyntheticSession simulate_session(
  uint64_t seed, std::size_t ticks, FaultInjector * fault = nullptr);
PolicyMlp synthetic_policy();

// ---------------------------------------------------------------------------
// Scoring
// ---------------------------------------------------------------------------
struct EvalConfig
{
  double alpha = 0.02;           // per-recording false-alarm level for thresholds
  double ood_threshold = 0.0;    // existing latent detector; 0 = its 1st-percentile rule
  std::size_t warmup = 50;       // ticks not judged after a recording starts (policy takeover)
  std::size_t horizon = 100;     // ticks after onset in which an alarm counts
  int bootstrap = 2000;
  int threads = 2;
};

struct Trace
{
  std::vector<double> score;
  std::vector<uint8_t> alarm;
};

// The existing detectors, three simple baselines, the stream detectors and the
// fusions, fitted on Split::kFit and thresholded on Split::kThreshold.
class DetectorBank
{
public:
  static const std::vector<std::string> & names();
  DetectorBank(
    const std::vector<phm_core::StreamRecording> & fit,
    const std::vector<phm_core::StreamRecording> & threshold, const EvalConfig & cfg);
  // One trace per name() for a recording scored from its start. Throws
  // std::logic_error if the recording's session was used for calibration.
  std::vector<Trace> run(const phm_core::StreamRecording & r);
  // run() written out the long way, every detector and fusion on its own. The
  // reference that run() and resume() are tested against, bit for bit.
  std::vector<Trace> run_reference(const phm_core::StreamRecording & r);
  // Same traces as run(), given that `r` equals a recording that was already run up to tick
  // `state.tick`: the earlier part is taken from `earlier`, the rest starts at the saved state.
  struct State
  {
    State() = default;
    State(const State & other);
    State & operator=(const State &) = delete;
    State(State &&) = default;
    State & operator=(State &&) = default;
    std::size_t tick = 0;
    std::unique_ptr<phm_core::OodCore> latent;
    std::unique_ptr<phm_core::StaleSignalAdapter> stale;
    std::vector<phm_core::DetectorPtr> stream;  // the single detectors
  };
  State start() const;
  // Updates `state` with the ticks of `r` up to `tick`.
  void advance(const phm_core::StreamRecording & r, State * state, std::size_t tick) const;
  std::vector<Trace> resume(
    const phm_core::StreamRecording & r, const State & state,
    const std::vector<Trace> & earlier);
  double threshold(std::size_t d) const {return thresholds_[d];}
  double alpha(std::size_t d) const {return alphas_[d];}
  double ood_threshold() const {return ood_threshold_;}
  // Per-tick cost of each detector on `r`, in microseconds.
  std::vector<std::vector<double>> time_ticks(const phm_core::StreamRecording & r);

private:
  void check_unseen(const phm_core::StreamRecording & r) const;
  void score_singles(
    const phm_core::StreamRecording & r, State * state, std::size_t end,
    std::vector<Trace> * traces) const;
  // Fusions and combinations from the single scores, from `begin` on.
  void combine(std::size_t begin, std::vector<Trace> * traces) const;
  std::vector<phm_core::DetectorPtr> stream_;
  std::unique_ptr<std::mutex> reference_mutex_ = std::make_unique<std::mutex>();
  std::vector<std::vector<double>> fusion_scales_;  // of the three fusions
  std::vector<double> thresholds_;
  std::vector<double> alphas_;
  std::set<std::string> calibration_;
  std::size_t warmup_ = 0;
  double ood_threshold_ = 0.0;
};

// One faulted window and its fault-free twin, for one detector.
struct EpisodeScore
{
  bool detected = false;     // alarm in the window, and none in the twin's window
  bool clean_alarm = false;  // the twin alarmed in the same window
  double latency_s = 0.0;    // onset to first alarm, when detected
  double peak = 0.0;         // largest score in the window
  double clean_peak = 0.0;
};
struct Episode
{
  std::size_t fault = 0;     // index into fault_specs()
  std::size_t severity = 0;
  std::size_t recording = 0;
  bool active = false;       // the fault changed at least one sample
  double min_spread_ratio = 0.0;  // smallest latent spread / its threshold
  double max_run_ratio = 0.0;     // longest exact repeat / its limit
  std::vector<EpisodeScore> score;
};
EpisodeScore score_window(
  const Trace & faulted, const Trace & clean, std::size_t onset, std::size_t horizon);

struct Interval
{
  double value = 0.0;
  double lo = 0.0;
  double hi = 0.0;
};
// Exact Poisson interval for `events` in `hours`, per hour.
Interval poisson_rate(int events, double hours, double confidence = 0.95);
// Exact binomial interval.
Interval clopper_pearson(int k, int n, double confidence = 0.95);
// Alarm onsets; alarms less than 1 s after the previous one ended are one event.
std::vector<std::size_t> alarm_events(const std::vector<uint8_t> & alarm, std::size_t warmup);

struct EvalOutput
{
  std::string healthy_csv;
  std::string faults_csv;
  std::string summary_csv;
  std::string diagnosis_csv;
  std::string breakdown_csv;  // fusion_all against fusion_baselines, by fault and severity
  std::string timing_csv;  // machine dependent, not checked in CI
};
// Data mode: faults are added to copies of the eval recordings, one onset per
// command phase. The robot's motion does not react to them.
EvalOutput evaluate_recordings(const Dataset & d, const EvalConfig & cfg);
// How much the comparison of the two fusions depends on which calibration
// sessions are fitted on and which set the thresholds. The eval recordings
// stay fixed. Every valid session-level split is run, or a seeded sample of
// `max_splits` (0 = no limit). Returns one CSV row per split; `summary`
// receives the distribution.
std::string evaluate_calibration_splits(
  const Dataset & d, const EvalConfig & cfg, std::size_t max_splits, std::string * summary);
// Synthetic mode: faults act inside the loop.
struct SyntheticConfig
{
  uint64_t seed = 0;
  int fit = 24;
  int threshold = 199;
  int healthy = 900;
  int fault = 40;
  std::size_t ticks = 2000;
};
EvalOutput evaluate_synthetic(const SyntheticConfig & sc, const EvalConfig & cfg);

}  // namespace phm_bench

#endif  // PHM_BENCH__FAULT_EVAL_HPP_
