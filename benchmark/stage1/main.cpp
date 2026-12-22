// Copyright 2026 Yusuf Guenena. MIT License.
// phm_stage1: see docs/STAGE1_RUNBOOK.md. Reads and writes files only.
//
//   phm_stage1 plan --root DIR --sequence SHA256
//   phm_stage1 footprint --sequence FILE
//   phm_stage1 preflight --root DIR --day p1A --number N --identity FILE
//   phm_stage1 check --root DIR --day p1A --number N
//   phm_stage1 stopped --root DIR --day p1A --number N --reason R --note TEXT --files A[,B...]
//   phm_stage1 resolved --root DIR --day p1A --number N --note TEXT
//   phm_stage1 natural --root DIR --day p1A --number N --reason KIND --note TEXT
//   phm_stage1 repeat-day --root DIR --day p1A --note TEXT
//   phm_stage1 seal --root DIR --day p1A [--reference p1A]
//   phm_stage1 stop-rule --root DIR [--threads 3]
//   phm_stage1 rehearse --root DIR [--seconds 60] [--per-cycle 4]
//   phm_stage1 break --root DIR --kind missing|policy|restart|warm-reboot|truncated|duplicate|sign|swap|format|schedule
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <sstream>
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
  const std::string & root, const std::string & day, std::size_t number, const std::string & file,
  const std::string & now)
{
  const auto p = phm_stage1::read_plan(root);
  std::ifstream f(file);
  if (!f) {
    throw std::runtime_error("cannot read " + file);
  }
  const std::string text((std::istreambuf_iterator<char>(f)), {});
  const std::string name = phm_stage1::recording_name(p, day, number);
  if (report(
      name, phm_stage1::start_trial(p, root, day, number, phm_stage1::parse_meta(text), now)) != 0)
  {
    std::printf("Do not record.\n");
    return 1;
  }
  std::printf("OK to record %s: planned policy, latent limit, sequence and format, right power cycle\n",
    name.c_str());
  return 0;
}

int check(
  const std::string & root, const std::string & day, std::size_t number, const std::string & now)
{
  const auto p = phm_stage1::read_plan(root);
  const std::string name = phm_stage1::recording_name(p, day, number);
  if (report(name, phm_stage1::accept_trial(p, root, day, number, now)) != 0) {
    return 1;
  }
  const auto ledger = phm_stage1::read_ledger(root, day);
  if (!ledger.empty() && ledger.back().event == "recorded" && !ledger.back().note.empty()) {
    std::printf("WARNING %s: %s; set the robot's clock\n", name.c_str(), ledger.back().note.c_str());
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
  // Which trials and days were left out, and when: all of it before this line.
  const std::string excluded =
    phm_stage1::exclusion_order(root, {"p1A", "p1B"}, phm_stage1::utc_now());
  // Written as it is produced. An interrupted run is simply started again: the
  // recordings are sealed, so it gives the same files.
  const std::string partial = out + ".partial";
  std::filesystem::remove_all(partial);
  std::filesystem::create_directories(partial);
  write(partial + "/exclusions.csv", excluded);
  const auto transfer = [&](const std::string & from, const std::string & to) {
      std::printf("scoring %s to %s\n", from.c_str(), to.c_str());
      std::fflush(stdout);
      const auto o = phm_stage1::run_transfer(p, root, from, to, threads);
      const std::string dir = partial + "/" + from + "_to_" + to;
      std::filesystem::create_directories(dir);
      write(dir + "/healthy.csv", o.healthy_csv);
      write(dir + "/faults.csv", o.faults_csv);
      write(dir + "/summary.csv", o.summary_csv);
      write(dir + "/breakdown.csv", o.breakdown_csv);
      write(dir + "/diagnosis.csv", o.diagnosis_csv);
      return o;
    };
  const auto ab = transfer("p1A", "p1B");
  const auto ba = transfer("p1B", "p1A");
  const auto t1 = phm_stage1::read_transfer(ab);
  const auto t2 = phm_stage1::read_transfer(ba);
  const auto v = phm_stage1::stage1_rule(t1, t2);
  const auto fixed = [](double x, int digits) {return phm_core::fmt::fixed(x, digits);};
  std::string s = "quantity,A_calibrates_B,B_calibrates_A,pair\n";
  // 0: derived from the fitting data, simulator policy only.
  s += "existing_latent_limit,,," + phm_core::fmt::repr(p.latent_limit) + "\n";
  s += std::string("purpose,,,") + (p.rehearsal ? "rehearsal" : "campaign") + "\n";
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
  write(partial + "/stop_rule.csv", s);
  write(partial + "/restart_variability.csv", restarts);
  std::filesystem::rename(partial, out);
  std::printf("%s\n", s.c_str());
  std::printf(
    v.stop ?
    "STOP: a futility rule was met on this pair. The stop is final; apply the decision steps, which\n"
    "cannot end in keep. It does not say whether restarts, chance or the day caused it.\n" :
    "CONTINUE is allowed: no futility rule was met on this pair. This is not a result, does not show that\n"
    "the calibration holds from day to day, and commits nobody to stage 2.\n");
  if (p.rehearsal) {
    std::printf("REHEARSAL: nothing above is about the robot.\n");
  }
  std::printf("Two days do not establish day-to-day effects.\n\n%s", restarts.c_str());
  return 0;
}

}  // namespace

int main(int argc, char ** argv)
{
  const std::string mode = argc > 1 ? argv[1] : "";
  std::map<std::string, std::string> opt = {
    {"--root", ""}, {"--day", ""}, {"--reference", ""}, {"--number", ""}, {"--seconds", "60"},
    {"--per-cycle", "4"}, {"--sequence", ""}, {"--identity", ""}, {"--kind", ""}, {"--reason", ""},
    {"--note", ""}, {"--files", ""}, {"--rehearsal", "0"}, {"--now", ""}, {"--threads", "3"}};
  bool ok = mode == "plan" || mode == "footprint" || mode == "check" || mode == "seal" ||
    mode == "stop-rule" || mode == "rehearse" || mode == "preflight" || mode == "break" ||
    mode == "stopped" || mode == "resolved" || mode == "natural" || mode == "repeat-day";
  for (int i = 2; ok && i < argc; i += 2) {
    ok = i + 1 < argc && opt.count(argv[i]) > 0;
    if (ok) {
      opt[argv[i]] = argv[i + 1];
    }
  }
  const bool trial = mode == "stopped" || mode == "resolved" || mode == "natural";
  ok = ok && (!trial || (!opt["--day"].empty() && !opt["--number"].empty())) &&
    (mode != "repeat-day" || !opt["--day"].empty()) && (mode == "footprint" || !opt["--root"].empty()) &&
    ((mode != "check" && mode != "seal" && mode != "preflight") || !opt["--day"].empty()) &&
    ((mode != "check" && mode != "preflight") || !opt["--number"].empty()) &&
    (mode != "preflight" || !opt["--identity"].empty()) &&
    ((mode != "plan" && mode != "footprint") || !opt["--sequence"].empty()) && (mode != "break" || !opt["--kind"].empty());
  if (!ok) {
    std::fprintf(
      stderr,
      "usage: phm_stage1 plan --root DIR --sequence SHA256 [--rehearsal 1]\n"
      "       phm_stage1 rehearse --root DIR [--seconds 60] [--per-cycle 4]\n"
      "       phm_stage1 break --root DIR --kind KIND      (a rehearsal only)\n"
      "       phm_stage1 preflight --root DIR --day p1A --number N --identity FILE\n"
      "       phm_stage1 footprint --sequence FILE\n"
      "       phm_stage1 check --root DIR --day p1A --number N\n"
      "       phm_stage1 stopped --root DIR --day p1A --number N --reason R --note TEXT --files A[,B]\n"
      "       phm_stage1 resolved --root DIR --day p1A --number N --note TEXT\n"
      "       phm_stage1 natural --root DIR --day p1A --number N --reason KIND --note TEXT\n"
      "       phm_stage1 repeat-day --root DIR --day p1A --note TEXT\n"
      "       phm_stage1 seal --root DIR --day p1B [--reference p1A]\n"
      "       phm_stage1 stop-rule --root DIR [--threads 3]\n");
    return 2;
  }
  const std::string root = opt["--root"];
  try {
    // Only a rehearsal may say what time it is.
    std::string now = phm_stage1::utc_now();
    if (!opt["--now"].empty()) {
      if (!phm_stage1::read_plan(root).rehearsal) {
        throw std::runtime_error("--now is for rehearsals; a campaign uses this computer's clock");
      }
      now = opt["--now"];
    }
    if (mode == "plan") {
      auto p = plan_from(opt);
      p.sequence = opt["--sequence"];
      p.rehearsal = opt["--rehearsal"] == "1";
      phm_stage1::write_plan(root, p);
      p = phm_stage1::read_plan(root);
      std::printf(
        "%zu recordings per day in %zu power cycles of %zu; policy %s, latent limit %s, %s\n",
        p.recordings(), phm_stage1::kCycles, p.per_cycle, p.onnx.substr(0, 12).c_str(),
        phm_core::fmt::repr(p.latent_limit).c_str(), p.format.c_str());
    } else if (mode == "break") {
      phm_stage1::break_rehearsal(phm_stage1::read_plan(root), root, opt["--kind"]);
    } else if (mode == "stopped") {
      std::vector<std::string> files;
      std::istringstream list(opt["--files"]);
      for (std::string f; std::getline(list, f, ','); ) {
        files.push_back(f);
      }
      phm_stage1::stop_trial(
        phm_stage1::read_plan(root), root, opt["--day"], std::stoul(opt["--number"]),
        opt["--reason"], opt["--note"], files, now);
      std::printf("Logged, original files kept. The second stopped trial ends the day.\n");
    } else if (mode == "resolved") {
      phm_stage1::resolve_stop(
        phm_stage1::read_plan(root), root, opt["--day"], std::stoul(opt["--number"]), opt["--note"],
        now);
      std::printf("Logged. Run the whole preflight again before the repeat.\n");
    } else if (mode == "natural") {
      phm_stage1::natural_event(
        phm_stage1::read_plan(root), root, opt["--day"], std::stoul(opt["--number"]),
        opt["--reason"], opt["--note"], now);
      std::printf("Logged. The day is over: repeat-day keeps it and starts it again.\n");
    } else if (mode == "repeat-day") {
      std::printf(
        "%s\n", phm_stage1::repeat_day(
          phm_stage1::read_plan(root), root, opt["--day"], opt["--note"], now).c_str());
    } else if (mode == "preflight") {
      return preflight(root, opt["--day"], std::stoul(opt["--number"]), opt["--identity"], now);
    } else if (mode == "rehearse") {
      phm_stage1::write_rehearsal(plan_from(opt), root);
    } else if (mode == "check") {
      return check(root, opt["--day"], std::stoul(opt["--number"]), now);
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
