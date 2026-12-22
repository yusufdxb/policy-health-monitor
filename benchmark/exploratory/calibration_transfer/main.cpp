// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY: see PROTOCOL.md in this directory.
//   phm_calibration_transfer diagnose|compare --data DIR --manifest FILE --out DIR
//   phm_calibration_transfer synthetic --out DIR [--worlds 40] [--splits 8]
#include <cstdio>
#include <exception>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>

#include "calibration_transfer.hpp"

int main(int argc, char ** argv)
{
  const std::string mode = argc > 1 ? argv[1] : "";
  std::map<std::string, std::string> opt = {
    {"--data", ""}, {"--manifest", "manifest.csv"}, {"--out", ""}, {"--worlds", "40"},
    {"--splits", "8"}, {"--threads", "2"}};
  bool ok = mode == "diagnose" || mode == "compare" || mode == "synthetic";
  for (int i = 2; ok && i < argc; i += 2) {
    ok = i + 1 < argc && opt.count(argv[i]) > 0;
    if (ok) {
      opt[argv[i]] = argv[i + 1];
    }
  }
  if (!ok || opt["--out"].empty() || (mode != "synthetic" && opt["--data"].empty())) {
    std::fprintf(
      stderr, "usage: phm_calibration_transfer diagnose|compare --data DIR --out DIR"
      " [--manifest FILE] [--threads 2]\n"
      "       phm_calibration_transfer synthetic --out DIR [--worlds 40] [--splits 8]\n");
    return 2;
  }
  try {
    const int threads = std::stoi(opt["--threads"]);
    phm_explore::Tables out;
    if (mode == "synthetic") {
      out = phm_explore::synthetic_worlds(
        std::stoul(opt["--worlds"]), std::stoul(opt["--splits"]), threads);
    } else {
      const auto r = phm_explore::load_development(opt["--data"], opt["--manifest"]);
      out = mode == "diagnose" ? phm_explore::diagnose(r, threads) :
        phm_explore::compare_methods(r, threads);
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
    std::fprintf(stderr, "phm_calibration_transfer: %s\n", e.what());
    return 1;
  }
  return 0;
}
