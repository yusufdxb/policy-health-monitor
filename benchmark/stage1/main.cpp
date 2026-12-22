// Copyright 2026 Yusuf Guenena. MIT License.
// phm_stage1: see docs/STAGE1_RUNBOOK.md. Reads and writes files only.
//
//   phm_stage1 plan --root DIR --sequence SHA256 [--seconds 60] [--per-cycle 4]
//   phm_stage1 footprint --sequence FILE
//   phm_stage1 preflight --root DIR --day p1A --number N --identity FILE
//   phm_stage1 check --root DIR --day p1A --number N
//   phm_stage1 seal --root DIR --day p1A [--reference p1A]
//   phm_stage1 stop-rule --root DIR [--threads 3]
//   phm_stage1 rehearse --root DIR [--seconds 60] [--per-cycle 4]
//   phm_stage1 break --root DIR --kind missing|policy|restart|warm-reboot|truncated|duplicate|format|schedule
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "phm_core/format.hpp"
#include "stage1.hpp"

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

phm_stage1::Plan plan_from(std::map<std::string, std::string> & opt)
{
  phm_stage1::Plan p;
  p.seconds = std::stod(opt["--seconds"]);
  p.per_cycle = std::stoul(opt["--per-cycle"]);
  return p;
}

int report(const std::string & what, const std::vector<std::string> & bad)
{
  for (const auto & b : bad) {
    std::printf("PROBLEM %s: %s\n", what.c_str(), b.c_str());
  }
  return bad.empty() ? 0 : 1;
}

int preflight(
  const std::string & root, const std::string & day, std::size_t number, const std::string & file)
{
  const auto p = phm_stage1::read_plan(root);
  std::ifstream f(file);
  if (!f) {
    throw std::runtime_error("cannot read " + file);
  }
  const std::string text((std::istreambuf_iterator<char>(f)), {});
  const std::string name = phm_stage1::recording_name(p, day, number);
  if (report(
      name, phm_stage1::preflight(p, root, day, number, phm_stage1::parse_meta(text))) != 0)
  {
    std::printf("Do not record.\n");
    return 1;
  }
  std::printf("OK to record %s: planned policy, latent limit, sequence and format, right power cycle\n",
    name.c_str());
  return 0;
}

int check(const std::string & root, const std::string & day, std::size_t number)
{
  const auto p = phm_stage1::read_plan(root);
  const std::string name = phm_stage1::recording_name(p, day, number);
  if (report(name, phm_stage1::check_new(p, root, day, number)) != 0) {
    return 1;
  }
  std::printf("OK %s, %zu of %zu", name.c_str(), number, p.recordings());
  if (number < p.recordings()) {
    const std::string next = phm_stage1::recording_name(p, day, number + 1);
    const bool same = phm_stage1::cycle_of(p, number) == phm_stage1::cycle_of(p, number + 1);
    std::printf(". Next: %s%s", next.c_str(), same ? "" : ", AFTER SWITCHING THE ROBOT OFF AND ON");
  }
  std::printf("\n");
  return 0;
}

int stop_rule(const std::string & root, int threads)
{
  const auto p = phm_stage1::read_plan(root);
  // Nothing is scored, let alone shown, before both days are complete.
  phm_stage1::require_sealed(p, root, "p1A");
  phm_stage1::require_sealed(p, root, "p1B");
  const std::string out = root + "/stage1_results";
  if (std::filesystem::exists(out)) {
    throw std::runtime_error("stage1_results exists: the stage was scored already");
  }
  const auto ab = phm_stage1::run_transfer(p, root, "p1A", "p1B", threads);
  const auto ba = phm_stage1::run_transfer(p, root, "p1B", "p1A", threads);
  const auto t1 = phm_stage1::read_transfer(ab);
  const auto t2 = phm_stage1::read_transfer(ba);
  const auto v = phm_stage1::stage1_rule(t1, t2);
  const auto fixed = [](double x, int digits) {return phm_core::fmt::fixed(x, digits);};
  std::string s = "quantity,A_calibrates_B,B_calibrates_A,pair\n";
  // 0: derived from the fitting data, simulator policy only.
  s += "existing_latent_limit,,," + phm_core::fmt::repr(p.latent_limit) + "\n";
  s += "policy,,," + std::to_string(p.policy) + "\n";
  s += "candidate_false_alarms," + std::to_string(t1.candidate_events) + "," +
    std::to_string(t2.candidate_events) + "," + std::to_string(v.events) + "\n";
  s += "comparator_false_alarms," + std::to_string(t1.comparator_events) + "," +
    std::to_string(t2.comparator_events) + "," +
    std::to_string(t1.comparator_events + t2.comparator_events) + "\n";
  s += "existing_detectors_false_alarms," + std::to_string(t1.existing_events) + "," +
    std::to_string(t2.existing_events) + "," +
    std::to_string(t1.existing_events + t2.existing_events) + "\n";
  s += "healthy_hours," + fixed(t1.hours, 4) + "," + fixed(t2.hours, 4) + "," +
    fixed(t1.hours + t2.hours, 4) + "\n";
  s += "candidate_detection," + fixed(t1.candidate_detection, 6) + "," +
    fixed(t2.candidate_detection, 6) + "," + fixed(v.candidate_detection, 6) + "\n";
  s += "comparator_detection," + fixed(t1.comparator_detection, 6) + "," +
    fixed(t2.comparator_detection, 6) + "," + fixed(v.comparator_detection, 6) + "\n";
  s += std::string("rule_16_or_more_false_alarms,,,") + (v.too_many_alarms ? "yes" : "no") + "\n";
  s += std::string("rule_detection_not_higher,,,") + (v.detection_not_higher ? "yes" : "no") + "\n";
  s += std::string("verdict,,,") + (v.stop ? "stop" : "continue") + "\n";
  // Definition fixed in the amendment of 2026-12-21; no decision reads it.
  const std::string restarts = phm_stage1::restart_summary(p, root, {"p1A", "p1B"});
  std::filesystem::create_directories(out + "/p1A_to_p1B");
  std::filesystem::create_directories(out + "/p1B_to_p1A");
  for (const auto & [name, o] : {std::make_pair("/p1A_to_p1B/", &ab), std::make_pair("/p1B_to_p1A/", &ba)}) {
    write(out + name + "healthy.csv", o->healthy_csv);
    write(out + name + "faults.csv", o->faults_csv);
    write(out + name + "summary.csv", o->summary_csv);
    write(out + name + "breakdown.csv", o->breakdown_csv);
    write(out + name + "diagnosis.csv", o->diagnosis_csv);
  }
  write(out + "/stop_rule.csv", s);
  write(out + "/restart_variability.csv", restarts);
  std::printf("%s\n", s.c_str());
  std::printf(
    v.stop ?
    "STOP: a futility rule was met on this pair. The stop is final; apply the decision steps, which\n"
    "cannot end in keep. It does not say whether restarts, chance or the day caused it.\n" :
    "CONTINUE is allowed: no futility rule was met on this pair. This is not a result, does not show that\n"
    "the calibration holds from day to day, and commits nobody to stage 2.\n");
  std::printf("Two days do not establish day-to-day effects.\n\n%s", restarts.c_str());
  return 0;
}

}  // namespace

int main(int argc, char ** argv)
{
  const std::string mode = argc > 1 ? argv[1] : "";
  std::map<std::string, std::string> opt = {
    {"--root", ""}, {"--day", ""}, {"--reference", ""}, {"--number", ""}, {"--seconds", "60"},
    {"--per-cycle", "4"}, {"--sequence", ""}, {"--identity", ""}, {"--kind", ""}, {"--threads", "3"}};
  bool ok = mode == "plan" || mode == "footprint" || mode == "check" || mode == "seal" ||
    mode == "stop-rule" || mode == "rehearse" || mode == "preflight" || mode == "break";
  for (int i = 2; ok && i < argc; i += 2) {
    ok = i + 1 < argc && opt.count(argv[i]) > 0;
    if (ok) {
      opt[argv[i]] = argv[i + 1];
    }
  }
  ok = ok && (mode == "footprint" || !opt["--root"].empty()) &&
    ((mode != "check" && mode != "seal" && mode != "preflight") || !opt["--day"].empty()) &&
    ((mode != "check" && mode != "preflight") || !opt["--number"].empty()) &&
    (mode != "preflight" || !opt["--identity"].empty()) &&
    ((mode != "plan" && mode != "footprint") || !opt["--sequence"].empty()) && (mode != "break" || !opt["--kind"].empty());
  if (!ok) {
    std::fprintf(
      stderr,
      "usage: phm_stage1 plan --root DIR --sequence SHA256 [--seconds 60] [--per-cycle 4]\n"
      "       phm_stage1 rehearse --root DIR [--seconds 60] [--per-cycle 4]\n"
      "       phm_stage1 break --root DIR --kind KIND      (a rehearsal only)\n"
      "       phm_stage1 preflight --root DIR --day p1A --number N --identity FILE\n"
      "       phm_stage1 footprint --sequence FILE\n"
      "       phm_stage1 check --root DIR --day p1A --number N\n"
      "       phm_stage1 seal --root DIR --day p1B [--reference p1A]\n"
      "       phm_stage1 stop-rule --root DIR [--threads 3]\n");
    return 2;
  }
  const std::string root = opt["--root"];
  try {
    if (mode == "plan") {
      auto p = plan_from(opt);
      p.sequence = opt["--sequence"];
      phm_stage1::write_plan(root, p);
      p = phm_stage1::read_plan(root);
      std::printf(
        "%zu recordings per day in %zu power cycles of %zu; policy %s, latent limit %s, %s\n",
        p.recordings(), phm_stage1::kCycles, p.per_cycle, p.onnx.substr(0, 12).c_str(),
        phm_core::fmt::repr(p.latent_limit).c_str(), p.format.c_str());
    } else if (mode == "break") {
      phm_stage1::break_rehearsal(phm_stage1::read_plan(root), root, opt["--kind"]);
    } else if (mode == "preflight") {
      return preflight(root, opt["--day"], std::stoul(opt["--number"]), opt["--identity"]);
    } else if (mode == "rehearse") {
      phm_stage1::write_rehearsal(plan_from(opt), root);
    } else if (mode == "check") {
      return check(root, opt["--day"], std::stoul(opt["--number"]));
    } else if (mode == "seal") {
      const auto p = phm_stage1::read_plan(root);
      if (opt["--day"] != "p1A" && opt["--reference"].empty()) {
        throw std::runtime_error("every day after the first needs --reference p1A");
      }
      for (const auto & b : phm_stage1::check_day(p, root, opt["--day"], opt["--reference"])) {
        std::printf("PROBLEM %s\n", b.c_str());
      }
      phm_stage1::seal_day(p, root, opt["--day"], opt["--reference"]);
      std::printf("SEALED %s: %zu recordings, nothing scored\n", opt["--day"].c_str(), p.recordings());
    } else if (mode == "stop-rule") {
      return stop_rule(root, std::stoi(opt["--threads"]));
    } else {
      const auto c = phm_stage1::sequence_commands(opt["--sequence"]);
      const auto f = phm_stage1::footprint(c);
      std::printf(
        "%.0f s, path %.1f m, box %.1f m x %.1f m for the body centre, if the robot follows exactly\n",
        static_cast<double>(c.rows) * phm_bench::kTick, f.path, f.length, f.width);
    }
  } catch (const std::exception & e) {
    std::fprintf(stderr, "phm_stage1: %s\n", e.what());
    return 1;
  }
  return 0;
}
