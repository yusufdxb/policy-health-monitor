// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. Section 7 of PROTOCOL.md: calibration designs under the
// registered January rule, for known true states.
#ifndef CALIBRATION_SAMPLE_SIZE__DESIGNS_HPP_
#define CALIBRATION_SAMPLE_SIZE__DESIGNS_HPP_

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "bank.hpp"
#include "sample_size.hpp"

namespace phm_sample_size
{

struct PairResult
{
  std::array<int, 2> candidate{};    // events per transfer
  std::array<int, 2> comparator{};
  double gain = 0.0;                 // detection, candidate minus comparator
};
struct Outcome
{
  bool stop1 = false;
  bool stop2 = false;
  bool keep = false;
  bool won_all = false;              // detection higher in every pair
  bool under_12 = false;             // one-sided 95 percent t bound over pairs
};
// The registered stops and decision for 5 pairs; for another number the same
// limits as rates. A campaign that stops is scored on the pairs it has.
Outcome decide(const std::vector<PairResult> & pairs);
// The conditions that keep five pairs from ending in "keep", each judged on
// all of them. "keep" fails exactly when one holds.
struct Failed
{
  bool pooled = false;         // P: more than 19 events
  bool transfers = false;      // T: over 3 events in more than 2 transfers
  bool detection = false;      // D: a pair without a gain
  bool first_pair = false;     // S: 16 or more events in the first pair
  bool small_gain = false;     // G: twice the comparator's events for under 0.05
  bool any() const {return pooled || transfers || detection || first_pair || small_gain;}
};
Failed failed_criteria(const std::vector<PairResult> & five_pairs);
// One transfer of files on disk through the simulator's own path, with exact
// limits, for comparison with phm_stage1. `detection` receives candidate and
// comparator.
PairResult simulator_path(
  double latent_limit, const std::string & root, const std::string & manifest, std::size_t side,
  double * detection);
Tables compare_designs(const std::vector<World> & worlds, std::size_t campaigns, int threads);

Tables decompose_rejection(const std::vector<World> & worlds, std::size_t campaigns, int threads);

}  // namespace phm_sample_size

#endif  // CALIBRATION_SAMPLE_SIZE__DESIGNS_HPP_
