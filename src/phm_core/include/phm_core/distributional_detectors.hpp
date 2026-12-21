// Copyright 2026 Yusuf Guenena. MIT License.
// Distributional OOD detectors (ROS-independent, plain C++17):
//   ShrinkageMahalanobisDetector  Ledoit-Wolf (2004) analytical shrinkage
//                                 covariance Mahalanobis distance with optional
//                                 EWMA temporal smoothing (zero allocations per
//                                 frame in steady state).
//   TwoSidedSpreadDetector        Two-sided rolling-spread detector catching
//                                 both variance collapse (as OodCore) and
//                                 variance inflation / spectral energy surges.
#ifndef PHM_CORE__DISTRIBUTIONAL_DETECTORS_HPP_
#define PHM_CORE__DISTRIBUTIONAL_DETECTORS_HPP_

#include <cstddef>
#include <vector>

#include "phm_core/matrix.hpp"

namespace phm_core
{

struct ShrinkageMahalanobisConfig
{
  // Shrinkage intensity in [0, 1]; negative (< 0) enables Ledoit-Wolf (2004)
  // analytical optimal shrinkage toward (trace(S)/D) * I.
  double shrinkage = -1.0;
  double reg_floor = 1e-6;  // minimum diagonal regularization floor
  double ewma_alpha = 1.0;  // 1.0 = instantaneous; (0, 1) = EWMA smoothing
};

class ShrinkageMahalanobisDetector
{
public:
  explicit ShrinkageMahalanobisDetector(ShrinkageMahalanobisConfig cfg = {});

  void fit(const Matrix & cal);
  void reset();
  double score_frame(const double * x, std::size_t n);
  std::vector<double> score_stream(const Matrix & stream);

  bool fitted() const {return fitted_;}
  std::size_t dim() const {return dim_;}
  double fitted_shrinkage() const {return fitted_shrinkage_;}

private:
  ShrinkageMahalanobisConfig cfg_;
  bool fitted_ = false;
  std::size_t dim_ = 0;
  double fitted_shrinkage_ = 0.0;

  std::vector<double> mean_;
  std::vector<double> chol_l_;  // D x D lower-triangular Cholesky factor
  std::vector<double> work_;    // D scratch buffer for forward substitution
  bool has_ewma_ = false;
  double ewma_val_ = 0.0;
};

struct TwoSidedSpreadConfig
{
  std::size_t window = 30;
  double min_spread = 1e-9;
};

class TwoSidedSpreadDetector
{
public:
  explicit TwoSidedSpreadDetector(TwoSidedSpreadConfig cfg = {});

  void fit(const Matrix & cal);
  void reset();
  double score_frame(const double * x, std::size_t n);
  std::vector<double> score_stream(const Matrix & stream);

  bool fitted() const {return fitted_;}
  std::size_t dim() const {return dim_;}

private:
  double current_spread() const;

  TwoSidedSpreadConfig cfg_;
  bool fitted_ = false;
  std::size_t dim_ = 0;

  double log_med_ = 0.0;
  double lo_scale_ = 1.0;
  double hi_scale_ = 1.0;

  std::vector<double> ring_;  // window * dim, row-major
  std::size_t filled_ = 0;
  std::size_t slot_ = 0;
};

}  // namespace phm_core

#endif  // PHM_CORE__DISTRIBUTIONAL_DETECTORS_HPP_
