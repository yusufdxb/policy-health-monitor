// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. Synthetic recordings scored once, so that limits, power-cycle
// and day effects can be tried on them cheaply.
#ifndef CALIBRATION_SAMPLE_SIZE__BANK_HPP_
#define CALIBRATION_SAMPLE_SIZE__BANK_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

#include "phm_bench/fault_eval.hpp"
#include "phm_core/numpy_random.hpp"

namespace phm_sample_size
{

constexpr std::size_t kTicks = 3000;  // 60 s
constexpr std::size_t kWarm = 50;
constexpr std::size_t kHorizon = 100;
constexpr std::size_t kLimit = 80;    // recordings per world
constexpr std::size_t kTest = 40;
constexpr std::size_t kCampaign = 200;
constexpr std::size_t kLonger = 40;
constexpr std::size_t kFaulted = 10;  // of the test recordings
constexpr std::array<std::size_t, 4> kLengths = {500, 1000, 1500, 3000};
constexpr int kGrid = 1400;           // log2 limits from -3 to 4 in steps of 0.005
constexpr double kStep = 0.005;
constexpr double kLow = -3.0;

struct Scored
{
  std::array<double, 4> top{};   // log2 of the largest fusion_all score in the first ticks
  double base = 0.0;             // the same for fusion_baselines, whole recording
  std::vector<uint8_t> events;   // candidate events (or existing) per log2 limit of the grid
  std::vector<uint8_t> events_alone;  // the same with the existing detectors silent
  std::vector<uint8_t> events_base;        // comparator, existing detectors included
  std::vector<uint8_t> events_base_alone;
  int existing = 0;
  bool standing = false;         // the largest score fell in standing (campaign recordings)
};
struct Episode
{
  std::size_t cell = 0;
  double peak[2];                // log2, all and baselines
  double twin[2];
  bool existing = false;
  bool existing_twin = false;
};
// Detected episodes of one recording per limit and fault cell, existing
// detectors silent: enough for the registered mean over cells.
struct CellCounts
{
  static constexpr std::size_t kCells = 60;
  static constexpr int kSteps = 350;       // log2 limits from -3 to 4
  static constexpr double kBottom = -3.0;
  static constexpr double kWidth = 0.02;
  std::array<int, kCells> n{};
  std::array<std::vector<int16_t>, 2> hits{
    std::vector<int16_t>((kSteps + 1) * kCells), std::vector<int16_t>((kSteps + 1) * kCells)};
  void add(const std::vector<Episode> & episodes);
  void accumulate();
};
constexpr std::size_t kMatched = 24;  // recordings with every registered onset

struct World
{
  std::vector<Scored> limit;
  std::vector<Scored> test;
  std::vector<std::vector<Episode>> faults;  // of the first kFaulted test recordings
  std::vector<Scored> campaign;              // ten days of 20, for the pooled-day limits
  std::vector<Scored> longer;                // limit candidates of 120 s
  std::vector<CellCounts> matched;           // of the first kMatched campaign recordings
  int grid_checked = 0;                      // grid against exact limits, recordings
  int grid_differs = 0;
};

// Everything the Monte Carlo keeps of one recording.
Scored score_recording(
  const std::vector<phm_bench::Trace> & clean, const std::vector<uint8_t> & mode, bool grids);
// Events of fusion_all (d = 0) or the simple limits (1) at one exact log2
// limit, with or without the existing detectors.
int exact_events(
  const std::vector<phm_bench::Trace> & clean, std::size_t d, double log2_limit, bool silent);
// All fault cells at one onset of one recording.
std::vector<Episode> fault_episodes(
  phm_bench::DetectorBank & bank, const phm_bench::PolicyMlp & policy,
  const phm_bench::RobotRecording & r, const phm_core::StreamRecording & stream,
  const std::vector<phm_bench::Trace> & clean, std::size_t onset,
  const std::function<uint64_t(std::size_t)> & seed_of_fault);
World make_world(uint64_t seed, bool matched = false);
// The harness's onsets: the middle of every command phase long enough.
std::vector<std::size_t> fault_onsets(const phm_core::Matrix & cmd);
// Detection as registered, over 20 recordings drawn from the matched ones.
double matched_detection(
  const World & w, std::size_t d, double limit, const std::array<std::size_t, 20> & recordings,
  const std::array<double, 20> & effect);
// Candidate events of a recording at a limit; `silent` leaves the existing detectors out.
int events_at(const Scored & s, double log2_limit, bool silent = false);
// Mean over fault cells of detector d (0 candidate, 1 comparator); `effect`
// is the log2 score multiplier of each faulted recording.
double detection(
  const World & w, std::size_t d, double limit, const std::function<double(std::size_t)> & effect,
  bool silent = false);
// n of `from` indices without replacement.
std::vector<std::size_t> sample(phm_core::numpy_random::Generator & g, std::size_t from, std::size_t n);

}  // namespace phm_sample_size

#endif  // CALIBRATION_SAMPLE_SIZE__BANK_HPP_
