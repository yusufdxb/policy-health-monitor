// Copyright 2026 Yusuf Guenena. MIT License.
// EXPLORATORY: see PROTOCOL.md in this directory.
//   phm_sample_size calculate --out DIR
//   phm_sample_size recorded --data DIR --manifest FILE --out DIR
//   phm_sample_size synthetic --out DIR [--worlds 24] [--stages 10000]
//   phm_sample_size decompose --out DIR --worlds 48 --stages 20000   (campaigns per cell)
//   phm_sample_size commands --out DIR [--data DIR --manifest FILE]
//   phm_sample_size validate --data CAMPAIGN --latent-limit L --out DIR   (after stop-rule)
#include <cmath>
#include <cstdio>
#include <exception>
#include <fstream>
#include <iterator>
#include <map>
#include <stdexcept>
#include <string>

#include "designs.hpp"
#include "phm_core/format.hpp"
#include "sample_size.hpp"
#include "stage1.hpp"

int main(int argc, char ** argv)
{
  const std::string mode = argc > 1 ? argv[1] : "";
  std::map<std::string, std::string> opt = {
    {"--data", ""}, {"--manifest", "manifest.csv"}, {"--out", ""}, {"--worlds", "24"},
    {"--stages", "10000"}, {"--threads", "2"},
    {"--latent-limit", "0"}};
  bool ok = mode == "calculate" || mode == "recorded" || mode == "synthetic" ||
    mode == "decompose" || mode == "validate" || mode == "commands";
  for (int i = 2; ok && i < argc; i += 2) {
    ok = i + 1 < argc && opt.count(argv[i]) > 0;
    if (ok) {
      opt[argv[i]] = argv[i + 1];
    }
  }
  if (!ok || opt["--out"].empty() || ((mode == "recorded" || mode == "validate") && opt["--data"].empty())) {
    std::fprintf(
      stderr, "usage: phm_sample_size calculate|synthetic|recorded|decompose --out DIR [--data DIR]"
      " [--manifest FILE] [--worlds 24] [--stages 10000] [--threads 2]\n");
    return 2;
  }
  try {
    const int threads = std::stoi(opt["--threads"]);
    if (mode == "validate") {  // against the verdict phm_stage1 wrote for the same files
      const std::string root = opt["--data"];
      std::ofstream f(opt["--out"] + "/validation.csv");
      f << "transfer,quantity,phm_stage1,simulator,same\n";
      const char * days[2] = {"p1A", "p1B"};
      const double limit = std::stod(opt["--latent-limit"]);
      for (std::size_t k = 0; k < 2; ++k) {
        const std::string name = std::string(days[k]) + "_to_" + days[1 - k];
        phm_bench::EvalOutput o;
        const auto read = [&](const std::string & file) {
            std::ifstream in(root + "/stage1_results/" + name + "/" + file);
            return std::string((std::istreambuf_iterator<char>(in)), {});
          };
        o.healthy_csv = read("healthy.csv");
        o.faults_csv = read("faults.csv");
        const auto stage = phm_stage1::read_transfer(o);
        double found[2];
        const auto mine = phm_sample_size::simulator_path(limit, root, name + ".csv", k, found);
        const auto line = [&](const char * q, double a, double b) {
            f << name << ',' << q << ',' << phm_core::fmt::repr(a) << ',' << phm_core::fmt::repr(b) <<
              ',' << (std::abs(a - b) < 1e-12 ? "yes" : "NO") << '\n';
          };
        line("candidate events", stage.candidate_events, mine.candidate[k]);
        line("comparator events", stage.comparator_events, mine.comparator[k]);
        line("candidate detection", stage.candidate_detection, found[0]);
        line("comparator detection", stage.comparator_detection, found[1]);
      }
      return 0;
    }
    if (mode == "commands") {
      auto all = phm_sample_size::synthetic_commands(std::stoul(opt["--worlds"]), threads);
      if (!opt["--data"].empty()) {
        for (const auto & [name, text] : phm_sample_size::recorded_commands(
            phm_explore::load_development(opt["--data"], opt["--manifest"])))
        {
          all[name] = text;
        }
      }
      for (const auto & [name, text] : all) {
        std::ofstream f(opt["--out"] + "/" + name, std::ios::binary);
        f << text;
      }
      return 0;
    }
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
