// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. Simulated recordings scored once and kept on disk, so that
// acceptance tests can be tried on them. See PROTOCOL.md.
#ifndef ACCEPTANCE_REDESIGN__WORLDS_HPP_
#define ACCEPTANCE_REDESIGN__WORLDS_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace phm_redesign
{

constexpr int kGrid = 1400;        // log2 limits from kLow in steps of kStep
constexpr double kStep = 0.005;
constexpr double kLow = -3.0;
constexpr std::size_t kLimitPool = 80;
constexpr std::size_t kTestPool = 200;
constexpr std::size_t kLargePool = 1000;  // second round: a campaign of one detector uses 200
constexpr std::size_t kFaulted = 24;
constexpr std::size_t kCells = 60;

// Events per limit for: the candidate, the candidate or the existing
// detectors, the simple limits, those or the existing, and the candidate
// counted only while standing and only while moving.
enum Curve : std::size_t {kCandidate, kCandidateOr, kSimple, kSimpleOr, kStand, kMove, kCurves};

struct Recording
{
  float top = 0.0F;        // log2 of the largest candidate score
  float top_stand = 0.0F;  // while standing, and while moving
  float top_move = 0.0F;
  float simple = 0.0F;     // the simple limits
  std::vector<uint8_t> events;  // kCurves x kGrid, test recordings only
  int at(Curve c, double log2_limit) const;
};
struct Episode                 // one fault, severity and onset
{
  uint8_t cell = 0;
  float stand = 0.0F;          // peak scores after the onset
  float move = 0.0F;
  float simple = 0.0F;
  float clean_stand = 0.0F;    // the same without the fault
  float clean_move = 0.0F;
  float clean_simple = 0.0F;
};
struct World
{
  std::vector<Recording> limit;
  std::vector<Recording> test;
  std::vector<std::vector<Episode>> faults;  // of kFaulted other recordings
};

// `peaks_only` leaves out event counts and faults.
World simulate_world(
  uint64_t seed, std::size_t test_pool = kTestPool, bool peaks_only = false);
// The stored faults of a world once more, with the time to the first score above
// each limit in s, -1 if there is none within 2 s or without the fault too.
// Throws if an episode is not the stored one. Exact holds are added.
struct Timed
{
  std::size_t fault = 0;       // index in phm_bench::fault_specs()
  std::size_t severity = 0;
  std::vector<double> seconds;
};
std::vector<Timed> timed_faults(
  uint64_t seed, const World & w, const std::vector<double> & log2_limits);
constexpr uint64_t world_seed(std::size_t index) {return 700000000ull + 1000ull * index;}
// Reads `<dir>/world_<index>.bin`, or simulates and writes it.
World cached_world(
  const std::string & dir, std::size_t index, std::size_t test_pool = kTestPool);
void write_world(const std::string & path, const World & w);
World read_world(const std::string & path);

// A world without the simulator: log2 maxima from a normal (tail 0) or
// generalized extreme value distribution (tail > 0) with the given sd, and
// 1 + geometric events with the given mean in a recording that alarms. No
// faults: the gain is drawn with a fixed spread.
World parametric_world(uint64_t seed, double sd, double tail, double events_per_alarm);

}  // namespace phm_redesign

#endif  // ACCEPTANCE_REDESIGN__WORLDS_HPP_
