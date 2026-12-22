// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY. Section 7 of PROTOCOL.md: calibration designs under the
// registered January rule, for known true states.
#ifndef CALIBRATION_SAMPLE_SIZE__DESIGNS_HPP_
#define CALIBRATION_SAMPLE_SIZE__DESIGNS_HPP_

#include <array>
#include <cstddef>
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
Tables compare_designs(const std::vector<World> & worlds, std::size_t campaigns, int threads);

}  // namespace phm_sample_size

#endif  // CALIBRATION_SAMPLE_SIZE__DESIGNS_HPP_
