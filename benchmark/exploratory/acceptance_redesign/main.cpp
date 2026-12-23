// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY: see PROTOCOL.md in this directory. Nothing here is registered.
//   phm_redesign worlds  --cache DIR [--worlds 60]     simulate, resumable
//   phm_redesign why|compare|robustness|tradeoff --cache DIR --out DIR [--worlds 60]
//   --first N starts at world N, for a second bank that shares none
//   phm_redesign splits  --out DIR
// Second round:
//   phm_redesign large   --cache DIR                   80 worlds, 1000 test recordings, resumable
//   phm_redesign second  --cache DIR --out DIR
//   phm_redesign operational --cache DIR --out DIR     faults missed by alarm level, third bank
//   phm_redesign exceed  --cache DIR --out DIR         all three banks, and 1200 new worlds
#include <cstdio>
#include <exception>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "../calibration_transfer/parallel.hpp"
#include "designs.hpp"

int main(int argc, char ** argv)
{
  const std::string mode = argc > 1 ? argv[1] : "";
  std::map<std::string, std::string> opt = {
    {"--cache", ""}, {"--out", ""}, {"--worlds", "60"}, {"--first", "0"}, {"--threads", "3"}};
  bool ok = mode == "worlds" || mode == "why" || mode == "compare" || mode == "robustness" ||
    mode == "tradeoff" || mode == "splits" || mode == "large" || mode == "second" || mode == "exceed" ||
    mode == "operational";
  for (int i = 2; ok && i < argc; i += 2) {
    ok = i + 1 < argc && opt.count(argv[i]) > 0;
    if (ok) {
      opt[argv[i]] = argv[i + 1];
    }
  }
  ok = ok && (mode == "splits" || !opt["--cache"].empty()) && (mode == "worlds" || mode == "large" || !opt["--out"].empty());
  if (!ok) {
    std::fprintf(
      stderr, "usage: phm_redesign worlds --cache DIR [--worlds 60] [--first 0] [--threads 3]\n"
      "       phm_redesign why|compare|robustness|tradeoff --cache DIR --out DIR [--worlds 60] [--first 0]\n"
      "                    [--threads 3]\n"
      "       phm_redesign splits --out DIR [--threads 3]\n"
      "       phm_redesign large|second|exceed|operational --cache DIR [--out DIR] [--threads 3]\n");
    return 2;
  }
  try {
    const int threads = std::stoi(opt["--threads"]);
    phm_redesign::Tables out;
    const auto load = [&](std::size_t first, std::size_t count, std::size_t pool) {
        std::vector<phm_redesign::World> w(count);
        phm_explore::parallel_for(
          count, threads, [&](std::size_t i) {
            w[i] = phm_redesign::cached_world(opt["--cache"], first + i, pool);
          });
        return w;
      };
    const auto refer = [](const std::vector<phm_redesign::World> & w) {
        phm_redesign::Worlds r;
        for (const auto & x : w) {
          r.push_back(&x);
        }
        return r;
      };
    constexpr std::size_t kLargeFirst = 2000;
    constexpr std::size_t kLargeWorlds = 80;
    if (mode == "splits") {
      out = phm_redesign::published_splits(threads);
    } else if (mode == "large") {  // simulated and written, not kept in memory
      phm_explore::parallel_for(
        kLargeWorlds, threads, [&](std::size_t i) {
          phm_redesign::cached_world(opt["--cache"], kLargeFirst + i, phm_redesign::kLargePool);
        });
      return 0;
    } else if (mode == "second") {
      const auto w = load(kLargeFirst, kLargeWorlds, phm_redesign::kLargePool);
      out = phm_redesign::second_round(refer(w), threads);
    } else if (mode == "operational") {
      const auto w = load(kLargeFirst, kLargeWorlds, phm_redesign::kLargePool);
      out = phm_redesign::operational(refer(w), kLargeFirst, threads);
    } else if (mode == "exceed") {
      std::string & s = out["exceedance.csv"];
      s = phm_redesign::exceedance_header();
      s += phm_redesign::exceedance("first", refer(load(0, 60, phm_redesign::kTestPool)), threads);
      s += phm_redesign::exceedance("second", refer(load(1000, 60, phm_redesign::kTestPool)), threads);
      s += phm_redesign::exceedance(
        "third", refer(load(kLargeFirst, kLargeWorlds, phm_redesign::kLargePool)), threads);
      // Decided after the first three rows, see PROTOCOL.md: peaks only.
      const auto fresh = [&](uint64_t seed, std::size_t count) {
          std::vector<phm_redesign::World> w(count);
          phm_explore::parallel_for(
            count, threads, [&](std::size_t i) {
              w[i] = phm_redesign::simulate_world(seed + 1000ull * i, phm_redesign::kTestPool, true);
            });
          return w;
        };
      s += phm_redesign::exceedance("fourth (this question only)", refer(fresh(703000000ull, 200)), threads);
      s += phm_redesign::exceedance("fifth (this question only)", refer(fresh(704000000ull, 1000)), threads);
    } else {
      std::vector<phm_redesign::World> worlds(std::stoul(opt["--worlds"]));
      const std::size_t first = std::stoul(opt["--first"]);
      phm_explore::parallel_for(
        worlds.size(), threads, [&](std::size_t i) {
          worlds[i] = phm_redesign::cached_world(opt["--cache"], first + i);
        });
      if (mode == "worlds") {
        return 0;
      }
      phm_redesign::Worlds use;
      for (const auto & w : worlds) {
        use.push_back(&w);
      }
      out = mode == "why" ? phm_redesign::why_rejected(use, threads) :
        mode == "compare" ? phm_redesign::compare(use, threads) :
        mode == "tradeoff" ? phm_redesign::tradeoff(use, threads) : phm_redesign::robustness(use, threads);
    }
    for (const auto & [name, text] : out) {
      std::ofstream f(opt["--out"] + "/" + name, std::ios::binary);
      f << text;
      if (!f) {
        throw std::runtime_error("cannot write " + opt["--out"] + "/" + name);
      }
      std::printf("%s\n", name.c_str());
    }
  } catch (const std::exception & e) {
    std::fprintf(stderr, "phm_redesign: %s\n", e.what());
    return 1;
  }
  return 0;
}
