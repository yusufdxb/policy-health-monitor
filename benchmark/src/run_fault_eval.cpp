// Copyright 2026 Yusuf Guenena. MIT License.
// phm_fault_eval: compare fault detectors on robot recordings.
//
//   phm_fault_eval synthetic --out DIR [--seed N] [--quick 1]
//   phm_fault_eval recordings --data DIR --out DIR [--manifest FILE]
//   phm_fault_eval split-sensitivity --data DIR --out DIR [--max-splits N]
//   phm_fault_eval write-synthetic --out DIR        (the committed example set)
//
// Writes healthy.csv, faults.csv, summary.csv, diagnosis.csv, breakdown.csv and
// timing.csv; split-sensitivity writes splits.csv and split_summary.csv.
// Offline only: nothing is published and no robot is contacted.
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>

#include "phm_bench/fault_eval.hpp"

namespace
{

void write(const std::string & path, const std::string & text)
{
  std::ofstream f(path, std::ios::binary);
  f << text;
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
}

// Fifteen 12 s sessions in the recording format, so data mode can be run
// without access to robot data.
void write_example(const std::string & dir)
{
  phm_bench::Dataset d;
  d.policy = phm_bench::synthetic_policy();
  for (std::size_t i = 0; i < 15; ++i) {
    auto r = phm_bench::simulate_session(900000 + i, 600).recording;
    r.split = i < 5 ? phm_bench::Split::kFit : i < 10 ? phm_bench::Split::kThreshold :
      phm_bench::Split::kEval;
    d.recordings.push_back(std::move(r));
  }
  phm_bench::save_dataset(dir, d);
}

}  // namespace

int main(int argc, char ** argv)
{
  const std::string mode = argc > 1 ? argv[1] : "";
  std::map<std::string, std::string> opt = {
    {"--out", ""}, {"--data", ""}, {"--manifest", "manifest.csv"}, {"--seed", "0"},
    {"--quick", "0"}, {"--alpha", ""}, {"--horizon", ""}, {"--ood-threshold", "0"},
    {"--threads", "2"}, {"--bootstrap", "2000"}, {"--max-splits", "0"}};
  bool ok = mode == "synthetic" || mode == "recordings" || mode == "write-synthetic" ||
    mode == "split-sensitivity";
  for (int i = 2; ok && i < argc; i += 2) {
    ok = i + 1 < argc && opt.count(argv[i]) > 0;
    if (ok) {
      opt[argv[i]] = argv[i + 1];
    }
  }
  if (!ok || opt["--out"].empty() || ((mode == "recordings" || mode == "split-sensitivity") && opt["--data"].empty())) {
    std::fprintf(
      stderr,
      "usage: phm_fault_eval synthetic|recordings|split-sensitivity|write-synthetic --out DIR\n"
      "  [--data DIR] [--max-splits 0]"
      "  [--manifest manifest.csv] [--seed 0] [--quick 0|1] [--alpha A] [--horizon TICKS]\n"
      "  [--ood-threshold T] [--threads 2] [--bootstrap 2000]\n");
    return 2;
  }
  try {
    if (mode == "write-synthetic") {
      write_example(opt["--out"]);
      return 0;
    }
    phm_bench::EvalConfig cfg;
    const bool synthetic = mode == "synthetic";
    cfg.horizon = synthetic ? 250 : 100;
    if (!opt["--alpha"].empty()) {
      cfg.alpha = std::stod(opt["--alpha"]);
    }
    if (!opt["--horizon"].empty()) {
      cfg.horizon = std::stoul(opt["--horizon"]);
    }
    cfg.ood_threshold = std::stod(opt["--ood-threshold"]);
    cfg.threads = std::stoi(opt["--threads"]);
    cfg.bootstrap = std::stoi(opt["--bootstrap"]);
    if (mode == "split-sensitivity") {
      std::string summary;
      const std::string rows = phm_bench::evaluate_calibration_splits(
        phm_bench::load_dataset(opt["--data"], opt["--manifest"]), cfg,
        std::stoul(opt["--max-splits"]), &summary);
      write(opt["--out"] + "/splits.csv", rows);
      write(opt["--out"] + "/split_summary.csv", summary);
      std::printf("%s", summary.c_str());
      return 0;
    }
    phm_bench::EvalOutput r;
    if (synthetic) {
      phm_bench::SyntheticConfig sc;
      sc.seed = std::stoull(opt["--seed"]);
      if (opt["--quick"] != "0") {
        sc.fit = 12;
        sc.threshold = 49;
        sc.healthy = 90;
        sc.fault = 10;
      }
      r = phm_bench::evaluate_synthetic(sc, cfg);
    } else {
      r = phm_bench::evaluate_recordings(
        phm_bench::load_dataset(opt["--data"], opt["--manifest"]), cfg);
    }
    const std::string out = opt["--out"] + "/";
    write(out + "healthy.csv", r.healthy_csv);
    write(out + "faults.csv", r.faults_csv);
    write(out + "summary.csv", r.summary_csv);
    write(out + "diagnosis.csv", r.diagnosis_csv);
    write(out + "breakdown.csv", r.breakdown_csv);
    write(out + "timing.csv", r.timing_csv);
    std::printf("%s\n%s", r.healthy_csv.c_str(), r.summary_csv.c_str());
  } catch (const std::exception & e) {
    std::fprintf(stderr, "phm_fault_eval: %s\n", e.what());
    return 1;
  }
  return 0;
}
