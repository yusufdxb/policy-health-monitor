// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. How many walks must set the limit of the frozen fusion, and
// whether stage 1 of the January plan can show a day effect. See PROTOCOL.md.
#ifndef CALIBRATION_SAMPLE_SIZE__SAMPLE_SIZE_HPP_
#define CALIBRATION_SAMPLE_SIZE__SAMPLE_SIZE_HPP_

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "calibration_transfer.hpp"

namespace phm_sample_size
{

using phm_explore::Tables;

// Alarm probability of a 60 s recording (59 s judged) at a Poisson event rate.
double alarm_probability(double events_per_hour, double judged_s);
// Largest of n independent recordings as the limit: P(true alarm probability
// of a new recording is at most p).
double confidence_independent(std::size_t n, double p);
// Smallest n with that confidence.
std::size_t walks_for_confidence(double p, double confidence);
// The same with correlation rho (normal copula) between the m recordings of
// each of `cycles` power cycles, and a new recording from a new cycle.
double confidence_correlated(std::size_t cycles, std::size_t m, double rho, double p);
// Mean alarm probability of that new recording.
double mean_alarm_correlated(std::size_t cycles, std::size_t m, double rho);
double normal_cdf(double z);
double normal_quantile(double p);

Tables calculate();                                                      // no data
Tables recorded(const std::vector<phm_bench::RobotRecording> & r, int threads);
// Alarm shares and events per alarmed recording, leaving one session out with
// `splits` random splits each: {walks, stands, events per alarm}.
std::array<double, 3> leave_one_session_out(
  const std::vector<phm_bench::RobotRecording> & r, std::size_t splits);
Tables synthetic(std::size_t worlds, std::size_t stages, int threads);   // curve and stage 1

Tables recorded_commands(const std::vector<phm_bench::RobotRecording> & r);      // section 9
Tables synthetic_commands(std::size_t worlds, int threads);
Tables decompose(std::size_t worlds, std::size_t campaigns, int threads);   // section 8

}  // namespace phm_sample_size

#endif  // CALIBRATION_SAMPLE_SIZE__SAMPLE_SIZE_HPP_
