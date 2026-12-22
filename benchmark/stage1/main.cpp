// Copyright 2026 Yusuf Guenena. MIT License.
// phm_stage1: see docs/STAGE1_RUNBOOK.md. Reads and writes files only.
//
//   phm_stage1 plan --root DIR [--seconds 60] [--cycles 4,4,12]
//   phm_stage1 profile [--seconds 60] [--out FILE]
//   phm_stage1 check --root DIR --day p1A --number N
//   phm_stage1 seal --root DIR --day p1A [--reference p1A]
//   phm_stage1 stop-rule --root DIR [--threads 3]
//   phm_stage1 rehearse --root DIR [--seconds 60] [--cycles 4,4,12]
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>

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
  char tail = 0;
  if (std::sscanf(
      opt["--cycles"].c_str(), "%zu,%zu,%zu%c", &p.cycles[0], &p.cycles[1], &p.cycles[2],
      &tail) != 3)
  {
    throw std::runtime_error("--cycles wants three numbers, for example 4,4,12");
  }
  return p;
}

int check(const std::string & root, const std::string & day, std::size_t number)
{
  const auto p = phm_stage1::read_plan(root);
  const std::string name = phm_stage1::recording_name(p, day, number);
  const std::string path = root + "/" + day + "/" + name;
  auto bad = phm_stage1::check_recording(p, path);
  if (bad.empty()) {
    const auto wrong =
      phm_stage1::check_policy(phm_bench::load_policy(root + "/policy_mlp.npz"), path);
    const auto copy = phm_stage1::find_copy(root, path);
    if (!wrong.empty()) {
      bad.push_back(wrong);
    }
    if (!copy.empty()) {
      bad.push_back("repeats data of " + copy);
    }
  }
  for (const auto & b : bad) {
    std::printf("PROBLEM %s: %s\n", name.c_str(), b.c_str());
  }
  if (!bad.empty()) {
    return 1;
  }
  std::printf("OK %s, %zu of %zu", name.c_str(), number, p.recordings());
  if (number < p.recordings()) {
    const std::string next = phm_stage1::recording_name(p, day, number + 1);
    const bool same = phm_stage1::cycle_of(p, number) == phm_stage1::cycle_of(p, number + 1);
    std::printf(". Next: %s%s", next.c_str(), same ? "" : ", AFTER A POWER CYCLE");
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
  std::printf("%s\n", s.c_str());
  std::printf(
    v.stop ? "STOP: futility. The stop is final; apply the decision steps, which cannot end in keep.\n" :
    "CONTINUE to stage 2. This is not a result: no stage before the last can end in keep.\n");
  return 0;
}

}  // namespace

int main(int argc, char ** argv)
{
  const std::string mode = argc > 1 ? argv[1] : "";
  std::map<std::string, std::string> opt = {
    {"--root", ""}, {"--day", ""}, {"--reference", ""}, {"--number", ""}, {"--seconds", "60"},
    {"--cycles", "4,4,12"}, {"--threads", "3"}, {"--out", ""}};
  bool ok = mode == "plan" || mode == "profile" || mode == "check" || mode == "seal" ||
    mode == "stop-rule" || mode == "rehearse";
  for (int i = 2; ok && i < argc; i += 2) {
    ok = i + 1 < argc && opt.count(argv[i]) > 0;
    if (ok) {
      opt[argv[i]] = argv[i + 1];
    }
  }
  ok = ok && (mode == "profile" || !opt["--root"].empty()) &&
    ((mode != "check" && mode != "seal") || !opt["--day"].empty()) &&
    (mode != "check" || !opt["--number"].empty());
  if (!ok) {
    std::fprintf(
      stderr,
      "usage: phm_stage1 plan|rehearse --root DIR [--seconds 60] [--cycles 4,4,12]\n"
      "       phm_stage1 profile [--seconds 60] [--out FILE]\n"
      "       phm_stage1 check --root DIR --day p1A --number N\n"
      "       phm_stage1 seal --root DIR --day p1B [--reference p1A]\n"
      "       phm_stage1 stop-rule --root DIR [--threads 3]\n");
    return 2;
  }
  const std::string root = opt["--root"];
  try {
    if (mode == "plan") {
      phm_stage1::write_plan(root, plan_from(opt));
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
      const auto c = phm_stage1::profile_commands(std::stod(opt["--seconds"]));
      const auto f = phm_stage1::profile_footprint(c);
      std::printf(
        "path %.1f m, box %.1f m x %.1f m for the body centre, if the robot follows exactly\n",
        f.path, f.length, f.width);
      if (!opt["--out"].empty()) {
        std::string s = "t,vx,vy,wz\n";
        for (std::size_t t = 0; t < c.rows; ++t) {
          s += phm_core::fmt::fixed(static_cast<double>(t) * phm_bench::kTick, 2);
          for (std::size_t j = 0; j < 3; ++j) {
            s += "," + phm_core::fmt::fixed(c(t, j), 3);
          }
          s += "\n";
        }
        write(opt["--out"], s);
      }
    }
  } catch (const std::exception & e) {
    std::fprintf(stderr, "phm_stage1: %s\n", e.what());
    return 1;
  }
  return 0;
}
