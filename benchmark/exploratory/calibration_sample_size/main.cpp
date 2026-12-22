// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY: see PROTOCOL.md in this directory.
//   phm_sample_size calculate --out DIR
//   phm_sample_size recorded --data DIR --manifest FILE --out DIR
//   phm_sample_size synthetic --out DIR [--worlds 24] [--stages 10000]
//   phm_sample_size decompose --out DIR --worlds 60 --stages 20000   (campaigns per cell)
#include <cstdio>
#include <exception>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>

#include "sample_size.hpp"

int main(int argc, char ** argv)
{
  const std::string mode = argc > 1 ? argv[1] : "";
  std::map<std::string, std::string> opt = {
    {"--data", ""}, {"--manifest", "manifest.csv"}, {"--out", ""}, {"--worlds", "24"},
    {"--stages", "10000"}, {"--threads", "2"}};
  bool ok = mode == "calculate" || mode == "recorded" || mode == "synthetic" ||
    mode == "decompose";
  for (int i = 2; ok && i < argc; i += 2) {
    ok = i + 1 < argc && opt.count(argv[i]) > 0;
    if (ok) {
      opt[argv[i]] = argv[i + 1];
    }
  }
  if (!ok || opt["--out"].empty() || (mode == "recorded" && opt["--data"].empty())) {
    std::fprintf(
      stderr, "usage: phm_sample_size calculate|synthetic|recorded|decompose --out DIR [--data DIR]"
      " [--manifest FILE] [--worlds 24] [--stages 10000] [--threads 2]\n");
    return 2;
  }
  try {
    const int threads = std::stoi(opt["--threads"]);
    const auto out = mode == "decompose" ? phm_sample_size::decompose(
      std::stoul(opt["--worlds"]), std::stoul(opt["--stages"]), threads) :
      mode == "calculate" ? phm_sample_size::calculate() :
      mode == "synthetic" ? phm_sample_size::synthetic(
      std::stoul(opt["--worlds"]), std::stoul(opt["--stages"]), threads) :
      phm_sample_size::recorded(
      phm_explore::load_development(opt["--data"], opt["--manifest"]), threads);
    for (const auto & [name, text] : out) {
      std::ofstream f(opt["--out"] + "/" + name, std::ios::binary);
      f << text;
      if (!f) {
        throw std::runtime_error("cannot write " + opt["--out"] + "/" + name);
      }
      std::printf("%s\n", name.c_str());
    }
  } catch (const std::exception & e) {
    std::fprintf(stderr, "phm_sample_size: %s\n", e.what());
    return 1;
  }
  return 0;
}
