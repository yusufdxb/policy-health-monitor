// Copyright 2026 Yusuf Guenena. MIT License.
// Tooling for stage 1 of docs/JANUARY_VALIDATION.md: recording and day checks
// that never look at a detector, and the stage 1 stop rule. No ROS, no robot.
#ifndef STAGE1__STAGE1_HPP_
#define STAGE1__STAGE1_HPP_

#include <array>
#include <cstddef>
#include <map>
#include <string>
#include <vector>

#include "phm_bench/fault_eval.hpp"

namespace phm_stage1
{

// Campaign directory: plan.csv, policy_mlp.npz and one directory per day.
// The plan is written once and not changed after the first recording.
struct Plan
{
  double seconds = 60.0;
  std::array<std::size_t, 3> cycles{4, 4, 12};  // recordings per power cycle; the last sets the limits
  // Set from policy_mlp.npz when the plan is written, checked whenever it is read. A latent limit
  // is only valid for the policy it was derived on.
  uint64_t policy = 0;
  double latent_limit = 0.0;
  std::size_t recordings() const {return cycles[0] + cycles[1] + cycles[2];}
};
// Hash of the weights, not of the file bytes.
uint64_t policy_hash(const phm_bench::PolicyMlp & p);
// The latent limit derived for a policy: the deployed one for the policy in control in October
// 2026, 0 (the 1st percentile of the fitting data) for the simulator's. Throws for any other.
double latent_limit_for(uint64_t policy);
// Needs policy_mlp.npz in `root`; refuses an unknown policy and an existing plan.
void write_plan(const std::string & root, const Plan & p);
// Throws if policy_mlp.npz is not the planned one or the limit is not the one derived for it.
Plan read_plan(const std::string & root);

// "p1A_c1_r01.npz" for recording 1 of 20: pair, day, power cycle, running number.
std::string recording_name(const Plan & p, const std::string & day, std::size_t number);
std::string cycle_of(const Plan & p, std::size_t number);

// --- Commanded motion -------------------------------------------------------
struct Segment
{
  double seconds;
  double vx;
  double wz;
};
// One minute: standing, 0.2, 0.3 and 0.5 m/s, half turns, an arc.
const std::vector<Segment> & command_profile();
// Rows of vx, vy, wz at 50 Hz with 0.5 s ramps, `seconds` long.
phm_core::Matrix profile_commands(double seconds);
struct Footprint
{
  double length = 0.0;    // m, along the starting heading
  double width = 0.0;
  double path = 0.0;      // m walked
};
Footprint profile_footprint(const phm_core::Matrix & commands);

// --- Checks -----------------------------------------------------------------
// Problems of one recording; empty means it counts. Uses timestamps, shapes,
// commands, tilt and nothing any detector computes.
std::vector<std::string> check_recording(const Plan & p, const std::string & path);
// Empty if the policy file reproduces the logged actions, or has no action head to do it with.
std::string check_policy(const phm_bench::PolicyMlp & policy, const std::string & path);
// Name of another recording of the campaign, on any day, that shares sensor samples with `path`;
// empty if none does. Compares decoded samples, so a recompressed or trimmed copy is found.
std::string find_copy(const std::string & root, const std::string & path);
// Problems of a day: every recording, the names, repeated content, and day.csv
// (against `reference`, the first day's, when given).
std::vector<std::string> check_day(
  const Plan & p, const std::string & root, const std::string & day, const std::string & reference);
std::map<std::string, std::string> read_day_file(const std::string & path);
// Content hashes of a finished day. seal() refuses an incomplete day and an existing seal.
void seal_day(const Plan & p, const std::string & root, const std::string & day,
  const std::string & reference);
// Throws unless the day is sealed and unchanged since.
void require_sealed(const Plan & p, const std::string & root, const std::string & day);

// --- Stop rule --------------------------------------------------------------
struct Transfer
{
  int candidate_events = 0;
  double hours = 0.0;
  double candidate_detection = 0.0;   // mean over non-exact fault and severity cells
  double comparator_detection = 0.0;
  int comparator_events = 0;
  int existing_events = 0;            // of the existing detectors alone, part of both
};
// Reads the published CSVs of phm_bench::evaluate_recordings. Detection is
// recomputed from the counts, so a tie in the third decimal is not a tie here.
Transfer read_transfer(const phm_bench::EvalOutput & o);
struct Verdict
{
  bool stop = false;
  int events = 0;
  double events_per_hour = 0.0;
  double candidate_detection = 0.0;
  double comparator_detection = 0.0;
  bool too_many_alarms = false;     // 16 or more events
  bool detection_not_higher = false;
};
Verdict stage1_rule(const Transfer & a_to_b, const Transfer & b_to_a);

// One transfer: `from` calibrates, `to` is tested. Writes the manifest
// <from>_to_<to>.csv into the campaign directory.
phm_bench::EvalOutput run_transfer(
  const Plan & p, const std::string & root, const std::string & from, const std::string & to,
  int threads);

// Two synthetic days in the campaign format, for the rehearsal.
void write_rehearsal(const Plan & p, const std::string & root);

}  // namespace phm_stage1

#endif  // STAGE1__STAGE1_HPP_
