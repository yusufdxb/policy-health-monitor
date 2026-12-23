// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. Acceptance tests for the January question, simulated. See
// PROTOCOL.md. Nothing here is registered.
#ifndef ACCEPTANCE_REDESIGN__DESIGNS_HPP_
#define ACCEPTANCE_REDESIGN__DESIGNS_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "phm_core/numpy_random.hpp"
#include "worlds.hpp"

namespace phm_redesign
{

using Tables = std::map<std::string, std::string>;
using Worlds = std::vector<const World *>;

constexpr double kHoursPerTransfer = 20.0 * 59.0 / 3600.0;

enum Design : std::size_t
{
  kRegistered, kRate, kQuantile, kPooledDays, kByMode, kSequential, kPaired,
  kLeaveOut, kLeaveOutMax,  // second round: level 1/13 and largest of all other days
  kDesigns
};
constexpr std::size_t kFirstRound = kLeaveOut;
// One detector per campaign, every tested day a unit of the gain test.
inline bool one_detector(Design d) {return d == kPooledDays || d == kLeaveOut || d == kLeaveOutMax;}
struct Scenario
{
  double restart = 0.0;   // sd, log2 of the score
  double day = 0.0;
  double shift = 0.0;     // added on every test day
};

// Upper quantile of Student's t for the levels and degrees of freedom used.
double t_quantile(std::size_t df, double level);
// Whether a one-sided t test shows the mean of `x` to be above `null`.
bool mean_above(const std::vector<double> & x, double null, double level);

// One tested day: its thresholds and the recordings it is tested on.
struct Transfer
{
  const World * world = nullptr;
  double stand = 0.0;     // log2 limits of the candidate; equal unless set by mode
  double move = 0.0;
  double simple = 0.0;
  std::array<uint16_t, 20> test{};
  std::array<float, 20> effect{};
};
int candidate_events(const Transfer & t, double shift, bool by_mode, Curve curve = kCandidate);
int simple_events(const Transfer & t, double shift, Curve curve = kSimple);

struct Detection
{
  double candidate = 0.0;
  double simple = 0.0;
};

// All campaigns of one design and scenario, before a true state is imposed.
struct Campaigns
{
  Design design = kRate;
  std::size_t days = 0;                // tested days per campaign, a multiple of 2 for pairs
  std::vector<Transfer> transfers;     // campaign after campaign
  std::vector<double> gain;            // per pair, or per day if one detector is followed
  double detection = 0.0;              // mean of the candidate
};
Campaigns draw_campaigns(
  Design d, const Worlds & worlds, const Scenario & s, std::size_t campaigns, uint64_t seed,
  std::size_t days = 0,    // 0: as many as the design has
  bool with_gain = true);  // false: gains are 0, for rates only

// Events per hour of the candidate when `shift` is added to its scores.
double rate(const Campaigns & c, double shift);
// Events per tested day at a true rate: solves for the shift, and splits
// transfers between its two sides where the rate jumps.
std::vector<int> events_at_rate(const Campaigns & c, double lambda, uint64_t seed);
std::vector<int> simple_at_rate(const Campaigns & c, double lambda, uint64_t seed);

struct CriticalCounts
{
  int rate = -1;                       // designs with one look
  std::array<int, 3> looks{-1, -1, -1};
};
CriticalCounts critical_counts(Design d, const Worlds & worlds, std::size_t campaigns);

struct Verdicts
{
  double accept = 0.0;
  double events_ok = 0.0;              // the false-alarm criterion alone
  double gain_ok = 0.0;
  double tested_days = 0.0;            // mean, sequential designs stop earlier
};
Verdicts judge(
  const Campaigns & c, const std::vector<int> & events, const std::vector<int> & simple,
  double delta, const CriticalCounts & critical,
  const std::map<const World *, double> * own_gain = nullptr);  // centred per detector

struct Cost
{
  double hours_per_day = 0.0;
  std::size_t recordings_per_day = 0;
  std::size_t restarts_per_day = 0;
  std::size_t batteries_per_day = 0;
  std::size_t days = 0;
};
Cost cost(Design d);
const char * design_name(Design d);

// The first four scenarios, for which the critical counts are set.
const std::vector<Scenario> & assumed();
double gain_of(
  const Transfer & t, phm_core::numpy_random::Generator & g, double * detection = nullptr);

// Studies: file name to CSV text.
Tables why_rejected(const Worlds & worlds, int threads);
Tables compare(const Worlds & worlds, int threads);
Tables robustness(const Worlds & worlds, int threads);
Tables published_splits(int threads);
// Added after the first results, see PROTOCOL.md: no choice of the critical
// count and no realistic number of days separates the good from the bad rate.
Tables tradeoff(const Worlds & worlds, int threads);

// Second round, on worlds with kLargePool test recordings.
Tables second_round(const Worlds & worlds, int threads);
// Missed faults and time to detection by false-alarm level; `first` is the
// index of the first world.
Tables operational(const Worlds & worlds, std::size_t first, int threads);
std::string exceedance_header();
std::string exceedance(const std::string & bank, const Worlds & worlds, int threads);

}  // namespace phm_redesign

#endif  // ACCEPTANCE_REDESIGN__DESIGNS_HPP_
