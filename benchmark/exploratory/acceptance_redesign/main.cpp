// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY: see PROTOCOL.md in this directory. Nothing here is registered.
//   phm_redesign worlds  --cache DIR [--worlds 60]     simulate, resumable
//   phm_redesign why|compare|robustness|tradeoff --cache DIR --out DIR [--worlds 60]
//   --first N starts at world N, for a second bank that shares none
//   phm_redesign splits  --out DIR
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
    mode == "tradeoff" || mode == "splits";
  for (int i = 2; ok && i < argc; i += 2) {
    ok = i + 1 < argc && opt.count(argv[i]) > 0;
    if (ok) {
      opt[argv[i]] = argv[i + 1];
    }
  }
  ok = ok && (mode == "splits" || !opt["--cache"].empty()) && (mode == "worlds" || !opt["--out"].empty());
  if (!ok) {
    std::fprintf(
      stderr, "usage: phm_redesign worlds --cache DIR [--worlds 60] [--first 0] [--threads 3]\n"
      "       phm_redesign why|compare|robustness|tradeoff --cache DIR --out DIR [--worlds 60] [--first 0]\n"
      "                    [--threads 3]\n"
      "       phm_redesign splits --out DIR [--threads 3]\n");
    return 2;
  }
  try {
    const int threads = std::stoi(opt["--threads"]);
    phm_redesign::Tables out;
    if (mode == "splits") {
      out = phm_redesign::published_splits(threads);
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
