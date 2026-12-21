// Copyright 2026 Yusuf Guenena. MIT License.
// Calibrated multi-detector worst-wins fusion using split-conformal / empirical
// quantile calibration. Every detector's raw anomaly score is mapped to a common
// dimensionless scale using ONLY a held-out calibration split (disjoint from
// both detector fitting and final evaluation), then combined via worst-wins
// max fusion with finite-sample threshold calibration.
//
// Strictly advisory: outputs fused anomaly scores, empirical conformal p-values,
// and phm_core::VerdictData for arbitration; never commands actuators.
#ifndef PHM_CORE__FUSION_HPP_
#define PHM_CORE__FUSION_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "phm_core/detector.hpp"
#include "phm_core/hysteresis.hpp"

namespace phm_core
{

struct ConformalFusionConfig
{
  // Reference upper quantile for per-detector tail normalization, in (0.5, 1.0).
  double ref_quantile = 0.99;
  // Target per-frame false positive rate on the calibration split, in (0, 1).
  double target_fpr = 0.005;
  // Minimum scale floor (q_ref - median) to avoid division by zero on constant
  // calibration scores (e.g., exact-repeat detector with 0 repeats in cal).
  double scale_floor = 1e-6;
  // Pre-specified safety multiplier on the conformal threshold (>= 1.0).
  // 1.0 = exact split-conformal threshold; > 1.0 = conservative margin for
  // non-stationary cross-session shift.
  double threshold_margin = 1.0;
  // Margin multiplier applied to the conformal fused threshold for STOP band.
  double stop_multiplier = 2.0;
  std::string source = "phm_fusion";
};

struct FusionResult
{
  double fused_score = 0.0;      // max_m calibrated_score[m]
  double min_p_value = 1.0;      // min_m split-conformal empirical p-value
  std::size_t dominant_idx = 0;  // index of detector achieving fused_score
  std::string dominant_name;
  bool alarm = false;            // fused_score > calibrated_threshold
  std::vector<double> calibrated_scores;
};

class ConformalFusionDetector
{
public:
  explicit ConformalFusionDetector(
    std::vector<std::string> detector_names, ConformalFusionConfig cfg = {});

  // Fit per-detector calibration scales and the joint conformal alarm threshold
  // strictly on calibration scores: cal_scores[m][t] is detector m's raw score
  // on calibration frame t (all vectors must have equal length >= 10).
  void fit_calibration(const std::vector<std::vector<double>> & cal_scores);

  // Score one frame given raw scores from each detector (size == num_detectors).
  FusionResult score_frame(const std::vector<double> & raw_scores) const;

  // Score a sequence of frames: raw_streams[m][t] -> fused score per frame t.
  std::vector<double> score_streams(
    const std::vector<std::vector<double>> & raw_streams) const;

  // Convert a FusionResult into a standard advisory VerdictData (with optional
  // hysteresis). Never suggests actuation outside the advisory severity bands.
  VerdictData to_verdict(
    const FusionResult & res, Hysteresis * hysteresis = nullptr) const;

  bool fitted() const {return fitted_;}
  std::size_t num_detectors() const {return names_.size();}
  double alarm_threshold() const {return alarm_threshold_;}
  const std::vector<std::string> & detector_names() const {return names_;}

private:
  double conformal_p_value(std::size_t m, double raw) const;

  std::vector<std::string> names_;
  ConformalFusionConfig cfg_;
  bool fitted_ = false;

  std::vector<double> median_;
  std::vector<double> scale_;
  std::vector<std::vector<double>> sorted_cal_;
  double alarm_threshold_ = 1.0;
};

}  // namespace phm_core

#endif  // PHM_CORE__FUSION_HPP_
