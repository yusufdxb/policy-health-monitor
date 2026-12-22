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

// The schedule of docs/JANUARY_VALIDATION.md as amended on 2026-12-21: per day
// two power cycles for fitting, then three that set the thresholds.
constexpr std::size_t kFitCycles = 2;
constexpr std::size_t kThresholdCycles = 3;
constexpr std::size_t kCycles = kFitCycles + kThresholdCycles;

// The only recording format this version reads (docs/RECORDING_FORMAT.md).
constexpr const char * kFormat = "phm-recording/1";

using Meta = std::map<std::string, std::string>;
Meta parse_meta(const std::string & text);     // key=value lines
Meta read_meta(const std::string & npz_path);  // throws without a readable `meta`

// Campaign directory: plan.csv, policy_mlp.npz and one directory per day.
// The plan is written once and not changed after the first recording.
struct Plan
{
  double seconds = 60.0;
  std::size_t per_cycle = 4;
  std::string sequence;       // sha256 of the command sequence file
  // A rehearsal may use another length and size and a given time. A campaign
  // may not: 60 s and 4 per power cycle, as registered.
  bool rehearsal = false;
  // Set from policy_mlp.npz when the plan is written, checked whenever it is
  // read. A latent limit is only valid for the policy it was derived on.
  uint64_t policy = 0;
  double latent_limit = 0.0;
  std::string onnx;           // sha256 of the files the robot loads for that policy
  std::string onnx_data;
  std::string format;
  std::size_t recordings() const {return kCycles * per_cycle;}
  double alpha() const {return 1.0 / static_cast<double>(kThresholdCycles * per_cycle + 1);}
};
// Hash of the weights, not of the file bytes.
uint64_t policy_hash(const phm_bench::PolicyMlp & p);
// Fills policy, latent_limit, onnx, onnx_data and format for a policy with a
// derived latent limit: the one in control in October 2026 (the deployed
// limit) and the simulator's (0: the 1st percentile of the fitting data).
// Throws for any other.
void bind_policy(const phm_bench::PolicyMlp & policy, Plan * plan);
// Needs policy_mlp.npz in `root`; refuses an unknown policy and an existing plan.
void write_plan(const std::string & root, Plan p);
// Throws if policy_mlp.npz is not the planned one, or if the limit, the policy
// files or the format are not the ones bound to it.
Plan read_plan(const std::string & root);

// "p1A_c1_r01.npz" for recording 1 of 20: pair, day, power cycle, running number.
std::string recording_name(const Plan & p, const std::string & day, std::size_t number);
std::string cycle_of(const Plan & p, std::size_t number);  // c1 to c5
bool sets_threshold(const std::string & cycle);

// --- Commanded motion -------------------------------------------------------
// A command sequence file: rows t_s,vx,vy,wz[,mode], linear in between, sampled
// at 50 Hz.
phm_core::Matrix sequence_commands(const std::string & path);
struct Footprint
{
  double length = 0.0;    // m, along the starting heading
  double width = 0.0;
  double path = 0.0;      // m walked
};
Footprint footprint(const phm_core::Matrix & commands);

// --- Checks -----------------------------------------------------------------
// Before any motion: the identity the robot side reports against the plan.
std::vector<std::string> check_identity(const Plan & p, const Meta & identity);
// Problems of one recording; empty means it counts. Uses metadata, timestamps,
// shapes, commands, tilt and nothing any detector computes.
std::vector<std::string> check_recording(const Plan & p, const std::string & path);
// Empty if the policy file reproduces the logged actions, or has no action head to do it with.
std::string check_policy(const phm_bench::PolicyMlp & policy, const std::string & path);

// What the comparisons between recordings need, read once.
struct Indexed
{
  std::string day;                // directory below the campaign, "p1A/stopped" included
  std::string name;
  Meta meta;
  std::vector<uint64_t> samples;  // one hash per sensor sample
};
std::vector<Indexed> index_campaign(const std::string & root);  // readable recordings only
// Name of another recording, on any day, that shares sensor samples with this
// one; empty if none does. A recompressed or trimmed copy is found.
std::string find_copy(
  const std::vector<Indexed> & all, const std::string & day, const std::string & name);
// Power cycles from the log: one boot per cycle, a new one for every cycle of
// every day, recordings of a cycle in order; same controller and configuration
// as every other recording.
std::vector<std::string> check_power_cycle(
  const Plan & p, const std::vector<Indexed> & all, const std::string & day,
  const std::string & name);
// Before recording `number`: check_identity(), and the boot against the
// recordings already there, so that a missing restart is found before the
// robot moves. So are another controller or configuration, a missing day.csv, and for day B
// another firmware, too early a date or an unsealed day A.
std::vector<std::string> preflight(
  const Plan & p, const std::string & root, const std::string & day, std::size_t number,
  const Meta & identity);
// All checks of one recording that has just been made.
std::vector<std::string> check_new(
  const Plan & p, const std::string & root, const std::string & day, std::size_t number);
// Problems of a day: every recording, the schedule, and day.csv (against
// `reference`, the first day's, when given).
std::vector<std::string> check_day(
  const Plan & p, const std::string & root, const std::string & day, const std::string & reference);
Meta read_day_file(const std::string & path);
std::string utc_now();  // YYYY-MM-DDTHH:MM:SSZ

// --- Trial ledger -----------------------------------------------------------
// trials.csv of a day: every preflight, accepted recording, stopped trial and
// natural event, appended with a UTC time and the hash of the line before, so
// that a changed or removed line is noticed. Written by the tool only.
struct Entry
{
  std::string utc;
  std::string event;      // preflight, check_failed, recorded, stopped, resolved, natural
  std::size_t number = 0;
  std::string reason;
  std::string note;
  std::string kept;       // directory with the original files, or content hash
};
std::vector<Entry> read_ledger(const std::string & root, const std::string & day);
// Reasons for which a stopped trial may be repeated, and kinds of natural
// event, which repeat the day. Both lists are fixed.
const std::vector<std::string> & stop_reasons();
const std::vector<std::string> & natural_kinds();
// Before a recording: preflight(), and the ledger allows it. Logged when fine.
// `now` is this computer's time, which every logged step carries. All
// recordings of a day start within 12 h by this clock, whatever the calendar says, and the
// robot's clock has to agree with it within an hour before the robot moves.
std::vector<std::string> start_trial(
  const Plan & p, const std::string & root, const std::string & day, std::size_t number,
  const Meta & identity, const std::string & now = utc_now());
// After it: check_new(), logged as accepted when fine. An accepted recording is final. A refused
// file is kept under <day>/refused. If it was of this trial, the same run may be exported again, not
// another one; a damaged file or one copied by mistake binds nothing.
std::vector<std::string> accept_trial(
  const Plan & p, const std::string & root, const std::string & day, std::size_t number,
  const std::string & now = utc_now());
// A trial that was stopped: `files` (its original log) are kept under
// <day>/stopped. One of them has to show that it was stopped. Refused for a reason that is not on the
// list, after it was accepted, once anything was scored, and if any file of the trial, the one
// in its place and refused ones included, says that it ran to its end.
void stop_trial(
  const Plan & p, const std::string & root, const std::string & day, std::size_t number,
  const std::string & reason, const std::string & note, const std::vector<std::string> & files,
  const std::string & now = utc_now());
// The cause is resolved; the next preflight of that number may pass again.
void resolve_stop(
  const Plan & p, const std::string & root, const std::string & day, std::size_t number,
  const std::string & note, const std::string & now = utc_now());
// Also after sealing, until the stage is scored: then the day has to be repeated.
void natural_event(
  const Plan & p, const std::string & root, const std::string & day, std::size_t number,
  const std::string & kind, const std::string & note, const std::string & now = utc_now());
// Moves the whole day to <root>/repeated/<day>_<n>. Only for a natural event,
// two stopped trials or an incomplete day, never for a complete one.
std::string repeat_day(
  const Plan & p, const std::string & root, const std::string & day, const std::string & note,
  const std::string & now = utc_now());
// Every exclusion with its time, next to the times of sealing and scoring.
// Throws unless all exclusions come before the seals and the seals before `scored_utc`.
std::string exclusion_order(
  const std::string & root, const std::vector<std::string> & days, const std::string & scored_utc);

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

// --- Restart variability ----------------------------------------------------
// Definition fixed in docs/JANUARY_VALIDATION.md, amendment of 2026-12-21.
struct RestartVariability
{
  double between_recordings = 0.0;  // sd, log2 of the score
  double between_restarts = 0.0;
  double lo = 0.0;                  // 95 percent interval of between_restarts
  double hi = 0.0;
  std::size_t df_restarts = 0;
  std::size_t df_recordings = 0;
};
// scores[day][cycle][recording], every cycle with the same number of recordings.
RestartVariability restart_variability(
  const std::vector<std::vector<std::vector<double>>> & scores);
// The table for both days: components for candidate and comparator, and leave
// one power cycle out. No decision reads it.
std::string restart_summary(
  const Plan & p, const std::string & root, const std::vector<std::string> & days);

// One transfer: `from` calibrates, `to` is tested. Writes the manifest
// <from>_to_<to>.csv into the campaign directory.
phm_bench::EvalOutput run_transfer(
  const Plan & p, const std::string & root, const std::string & from, const std::string & to,
  int threads);

// Two synthetic days in the campaign format, for the rehearsal.
void write_rehearsal(Plan p, const std::string & root);
// Breaks day p1B of a rehearsal: missing, policy, restart, warm-reboot,
// truncated, duplicate, sign, swap (needs a policy with an action head), format, schedule. Refuses a campaign with a real policy.
void break_rehearsal(const Plan & p, const std::string & root, const std::string & kind);

}  // namespace phm_stage1

#endif  // STAGE1__STAGE1_HPP_
