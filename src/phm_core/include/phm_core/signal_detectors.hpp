// Copyright 2026 Yusuf Guenena. MIT License.
// Online temporal, statistical, and dynamics-consistency detectors for sensor,
// observation, action, and latent streams. Every detector fits its parameters
// strictly on a calibration matrix (zero leakage) and scores incoming frames
// online with higher = more anomalous.
//
// Detectors provided:
//   ChannelBoundsDetector       per-channel robust z-score baseline
//   FirstDiffJumpDetector       per-channel first-difference spike/jump baseline
//   CusumDriftDetector          two-sided leaky Page's CUSUM for persistent drift
//   EwmaDriftDetector           two-sided EWMA for gradual mean/bias drift
//   WindowedRepeatDetector      sliding-window exact-repeat fraction per group
//                               (catches both continuous and intermittent freezes)
//   ClippingSaturationDetector  sliding-window extremal-touch saturation rate
//                               (catches unknown-cap clipping on any channel)
//   RoughnessVarianceDetector   sliding-window Von Neumann roughness, high-freq
//                               difference energy, and variance collapse
//                               (catches noisy holds and variance collapse)
//   DynamicsConsistencyDetector kinematic position-velocity residual (dq vs
//                               Delta q / dt) + ridge-regularized 1-step linear
//                               state-action prediction residual + action jitter
#ifndef PHM_CORE__SIGNAL_DETECTORS_HPP_
#define PHM_CORE__SIGNAL_DETECTORS_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

#include "phm_core/matrix.hpp"

namespace phm_core
{

// ---------------------------------------------------------------------------
// ChannelBoundsDetector: per-channel z-score baseline.
// ---------------------------------------------------------------------------
struct ChannelBoundsConfig
{
  double min_scale = 1e-6;
  bool use_robust = true;
};

class ChannelBoundsDetector
{
public:
  explicit ChannelBoundsDetector(ChannelBoundsConfig cfg = {});

  void fit(const Matrix & cal);
  void reset() {}
  double score_frame(const double * x, std::size_t n) const;
  std::vector<double> score_stream(const Matrix & stream) const;

  bool fitted() const {return fitted_;}
  std::size_t dim() const {return center_.size();}

private:
  ChannelBoundsConfig cfg_;
  bool fitted_ = false;
  std::vector<double> center_;
  std::vector<double> scale_;
};

// ---------------------------------------------------------------------------
// FirstDiffJumpDetector: per-channel first-difference spike/jump detector.
// ---------------------------------------------------------------------------
struct FirstDiffJumpConfig
{
  double min_scale = 1e-6;
};

class FirstDiffJumpDetector
{
public:
  explicit FirstDiffJumpDetector(FirstDiffJumpConfig cfg = {});

  void fit(const Matrix & cal);
  void reset();
  double score_frame(const double * x, std::size_t n);
  std::vector<double> score_stream(const Matrix & stream);

  bool fitted() const {return fitted_;}
  std::size_t dim() const {return scale_.size();}

private:
  FirstDiffJumpConfig cfg_;
  bool fitted_ = false;
  std::vector<double> scale_;
  std::vector<double> prev_;
  bool has_prev_ = false;
};

// ---------------------------------------------------------------------------
// CusumDriftDetector: two-sided leaky Page's CUSUM on standardized channels.
// ---------------------------------------------------------------------------
struct CusumDriftConfig
{
  double allowance = 1.0;   // slack k in sigma units
  double decay = 0.985;     // leaky factor in (0, 1]; 1.0 = classic CUSUM
  double min_scale = 1e-4;
};

class CusumDriftDetector
{
public:
  explicit CusumDriftDetector(CusumDriftConfig cfg = {});

  void fit(const Matrix & cal);
  void reset();
  double score_frame(const double * x, std::size_t n);
  std::vector<double> score_stream(const Matrix & stream);

  bool fitted() const {return fitted_;}
  std::size_t dim() const {return mean_.size();}

private:
  CusumDriftConfig cfg_;
  bool fitted_ = false;
  std::vector<double> mean_;
  std::vector<double> scale_;
  std::vector<double> s_pos_;
  std::vector<double> s_neg_;
};

// ---------------------------------------------------------------------------
// EwmaDriftDetector: two-sided EWMA on standardized channels.
// ---------------------------------------------------------------------------
struct EwmaDriftConfig
{
  double alpha = 0.05;      // smoothing factor in (0, 1]
  double min_scale = 1e-4;
};

class EwmaDriftDetector
{
public:
  explicit EwmaDriftDetector(EwmaDriftConfig cfg = {});

  void fit(const Matrix & cal);
  void reset();
  double score_frame(const double * x, std::size_t n);
  std::vector<double> score_stream(const Matrix & stream);

  bool fitted() const {return fitted_;}
  std::size_t dim() const {return mean_.size();}

private:
  EwmaDriftConfig cfg_;
  bool fitted_ = false;
  std::vector<double> mean_;
  std::vector<double> scale_;
  std::vector<double> ewma_;
};

// ---------------------------------------------------------------------------
// WindowedRepeatDetector: sliding-window exact-repeat rate per channel group.
// Catches both continuous freezes and intermittent freezes (e.g., 3/25 ticks).
// ---------------------------------------------------------------------------
struct WindowedRepeatConfig
{
  std::size_t window = 50;
  // Channel index groups. If empty at fit(), defaults to one group per channel.
  std::vector<std::vector<std::size_t>> groups;
};

class WindowedRepeatDetector
{
public:
  explicit WindowedRepeatDetector(WindowedRepeatConfig cfg = {});

  void fit(const Matrix & cal);
  void reset();
  double score_frame(const double * x, std::size_t n);
  std::vector<double> score_stream(const Matrix & stream);

  bool fitted() const {return fitted_;}
  std::size_t dim() const {return dim_;}

private:
  WindowedRepeatConfig cfg_;
  bool fitted_ = false;
  std::size_t dim_ = 0;
  std::vector<std::vector<std::size_t>> groups_;
  std::vector<double> base_rate_;
  std::vector<double> scale_rate_;

  // Online ring buffer: ring_[g * window + slot] is 0 or 1.
  std::vector<uint8_t> ring_;
  std::vector<int> counts_;
  std::vector<double> prev_;
  bool has_prev_ = false;
  std::size_t filled_ = 0;
  std::size_t slot_ = 0;
};

// ---------------------------------------------------------------------------
// ClippingSaturationDetector: sliding-window extremal-touch & flat-cap rate.
// Detects saturation/clipping at any unknown threshold +/-C without knowing C.
// ---------------------------------------------------------------------------
struct ClippingSaturationConfig
{
  std::size_t window = 30;
  double flat_tol = 1e-6;
  double min_abs_flat = 1e-4;
};

class ClippingSaturationDetector
{
public:
  explicit ClippingSaturationDetector(ClippingSaturationConfig cfg = {});

  void fit(const Matrix & cal);
  void reset();
  double score_frame(const double * x, std::size_t n);
  std::vector<double> score_stream(const Matrix & stream);

  bool fitted() const {return fitted_;}
  std::size_t dim() const {return dim_;}

private:
  double channel_raw_score(std::size_t ch) const;

  ClippingSaturationConfig cfg_;
  bool fitted_ = false;
  std::size_t dim_ = 0;
  std::vector<double> base_;
  std::vector<double> scale_;

  // Ring buffer: window * dim, row-major by slot.
  std::vector<double> ring_;
  std::size_t filled_ = 0;
  std::size_t slot_ = 0;
};

// ---------------------------------------------------------------------------
// RoughnessVarianceDetector: sliding-window Von Neumann roughness ratio,
// high-frequency difference RMS, and log-variance collapse. Targets noisy
// holds (white noise on a frozen channel) as well as variance collapse.
// ---------------------------------------------------------------------------
struct RoughnessVarianceConfig
{
  std::size_t window = 30;
  double min_var = 1e-8;
  double floor_frac = 0.02;  // fraction of calibration variance added to VN denom
};

class RoughnessVarianceDetector
{
public:
  explicit RoughnessVarianceDetector(RoughnessVarianceConfig cfg = {});

  void fit(const Matrix & cal);
  void reset();
  double score_frame(const double * x, std::size_t n);
  std::vector<double> score_stream(const Matrix & stream);

  bool fitted() const {return fitted_;}
  std::size_t dim() const {return dim_;}

private:
  void compute_window_stats(std::size_t ch, double & vn, double & diff_rms, double & log_var) const;

  RoughnessVarianceConfig cfg_;
  bool fitted_ = false;
  std::size_t dim_ = 0;

  std::vector<double> var_floor_;
  std::vector<double> vn_med_;
  std::vector<double> vn_scale_;
  std::vector<double> drms_med_;
  std::vector<double> drms_scale_;
  std::vector<double> lvar_lo_;
  std::vector<double> lvar_scale_;

  std::vector<double> ring_;  // window * dim, row-major by slot
  std::size_t filled_ = 0;
  std::size_t slot_ = 0;
};

// ---------------------------------------------------------------------------
// DynamicsConsistencyDetector:
//   1. Kinematic residual: (q[t] - q[t-1]) / dt - 0.5 * (dq[t] + dq[t-1])
//      scored both instantaneously and via leaky CUSUM (catches joint drift,
//      joint dq clipping, noisy joint holds, encoder jumps).
//   2. Ridge-regularized 1-step linear state-action prediction residual:
//      r[t] = x[t] - (A x[t-1] + B a[t-1] + c), scored instantaneously and via
//      sliding-window RMS (catches spikes, noisy holds, drift, tracking faults).
//   3. Action-jitter residual: max_k |a[t,k] - a[t-1,k]| / scale_k.
// ---------------------------------------------------------------------------
struct DynamicsConsistencyConfig
{
  double dt = 0.02;
  std::vector<std::size_t> q_indices;
  std::vector<std::size_t> dq_indices;
  double ridge_reg = 1e-2;
  double kin_cusum_allowance = 0.75;
  double kin_cusum_decay = 0.985;
  std::size_t rms_window = 20;
  bool enable_kinematic = true;
  bool enable_ar_dynamics = true;
  bool enable_action_jitter = true;
  double min_scale = 1e-4;
};

class DynamicsConsistencyDetector
{
public:
  explicit DynamicsConsistencyDetector(DynamicsConsistencyConfig cfg = {});

  // Fit on calibration state stream (T x Dx) and optional action stream (T x Da).
  // Pass an empty action matrix (0 rows) when actions are unavailable.
  void fit(const Matrix & cal_state, const Matrix & cal_action = Matrix());
  void reset();

  // Score one (state, action) pair. action may be nullptr / n_action == 0 if
  // fitted without actions.
  double score_frame(
    const double * state, std::size_t n_state,
    const double * action = nullptr, std::size_t n_action = 0);

  std::vector<double> score_stream(
    const Matrix & state, const Matrix & action = Matrix());

  bool fitted() const {return fitted_;}
  std::size_t state_dim() const {return dx_;}
  std::size_t action_dim() const {return da_;}

private:
  DynamicsConsistencyConfig cfg_;
  bool fitted_ = false;
  std::size_t dx_ = 0;
  std::size_t da_ = 0;
  std::size_t n_joints_ = 0;

  // Kinematic consistency calibration
  std::vector<double> kin_mean_;
  std::vector<double> kin_scale_;
  double kin_inst_scale_ = 1.0;
  double kin_cusum_scale_ = 1.0;
  double kin_rms_scale_ = 1.0;

  // Linear AR weights W: (dx + da + 1) x dx, row-major
  Matrix ar_weights_;
  std::vector<double> ar_res_mean_;
  std::vector<double> ar_res_scale_;
  double ar_inst_scale_ = 1.0;
  double ar_rms_scale_ = 1.0;

  // Action jitter calibration
  std::vector<double> da_scale_;
  double jitter_scale_ = 1.0;

  // Online state (preallocated at fit(), zero allocations in score_frame)
  bool has_prev_ = false;
  std::vector<double> prev_state_;
  std::vector<double> prev_action_;
  std::vector<double> kin_pos_;
  std::vector<double> kin_neg_;
  std::vector<double> kin_ring_;  // rms_window * n_joints
  std::vector<double> kin_sq_sum_;
  std::size_t kin_filled_ = 0;
  std::size_t kin_slot_ = 0;
  std::vector<double> feat_buf_;
  std::vector<double> res_ring_;  // rms_window * dx
  std::vector<double> res_sq_sum_;
  std::size_t res_filled_ = 0;
  std::size_t res_slot_ = 0;
};

}  // namespace phm_core

#endif  // PHM_CORE__SIGNAL_DETECTORS_HPP_
