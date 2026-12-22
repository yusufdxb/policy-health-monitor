// Copyright 2026 Yusuf Guenena. MIT License.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "phm_core/npy.hpp"
#include "phm_core/numpy_random.hpp"
#include "stage1.hpp"

namespace
{

namespace fs = std::filesystem;
using phm_core::npy::Array;

class Stage1 : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::string t = (fs::temp_directory_path() / "phm_s1_XXXXXX").string();
    root = mkdtemp(t.data());
    plan.seconds = 24.0;
    plan.per_cycle = 1;
    phm_stage1::write_rehearsal(plan, root);
    plan = phm_stage1::read_plan(root);
  }
  void TearDown() override {fs::remove_all(root);}
  std::string file(const std::string & day, std::size_t i) const
  {
    return root + "/" + day + "/" + phm_stage1::recording_name(plan, day, i);
  }
  // Rewrites one recording after `change` edited its arrays (as doubles).
  void edit(
    const std::string & path,
    const std::function<void(std::map<std::string, std::vector<double>> &, std::size_t &)> & change)
  {
    std::map<std::string, std::vector<double>> v;
    std::map<std::string, std::size_t> cols;
    std::size_t rows = 0;
    auto z = phm_core::npy::load_npz(path);
    const Array meta = z.at("meta");
    z.erase("meta");
    for (const auto & [name, a] : z) {
      v[name] = a.as_doubles();
      rows = a.shape[0];
      cols[name] = a.shape.size() == 2 ? a.shape[1] : 0;
    }
    change(v, rows);
    std::vector<std::pair<std::string, Array>> out;
    for (const auto & [name, x] : v) {
      out.emplace_back(
        name, cols[name] == 0 ? Array::from_doubles(x, {rows}) :
        Array::from_doubles(x, {rows, cols[name]}));
    }
    out.emplace_back("meta", meta);
    phm_core::npy::save_npz(path, out);
  }
  std::string first_problem(const std::string & path)
  {
    const auto bad = phm_stage1::check_recording(plan, path);
    return bad.empty() ? "" : bad.front();
  }
  phm_stage1::Plan plan;
  std::string root;
};

TEST_F(Stage1, NamesAndCyclesFollowThePlan)
{
  const phm_stage1::Plan full;
  EXPECT_EQ(full.recordings(), 20u);
  EXPECT_EQ(phm_stage1::recording_name(full, "p1A", 1), "p1A_c1_r01.npz");
  EXPECT_EQ(phm_stage1::recording_name(full, "p1A", 5), "p1A_c2_r05.npz");
  EXPECT_EQ(phm_stage1::recording_name(full, "p1B", 9), "p1B_c3_r09.npz");
  EXPECT_EQ(phm_stage1::recording_name(full, "p1B", 13), "p1B_c4_r13.npz");
  EXPECT_EQ(phm_stage1::recording_name(full, "p1B", 20), "p1B_c5_r20.npz");
  EXPECT_NEAR(full.alpha(), 1.0 / 13.0, 1e-15);
  EXPECT_FALSE(phm_stage1::sets_threshold("c2"));
  EXPECT_TRUE(phm_stage1::sets_threshold("c3"));
  EXPECT_THROW(phm_stage1::recording_name(full, "p1B", 21), std::invalid_argument);
  EXPECT_THROW(phm_stage1::write_plan(root, full), std::runtime_error);  // fixed once
}

TEST_F(Stage1, PlanIsBoundToThePolicyAndItsLimit)
{
  EXPECT_EQ(phm_stage1::read_plan(root).latent_limit, 0.0);  // simulator policy
  std::string text;
  {
    std::ifstream f(root + "/plan.csv");
    text.assign(std::istreambuf_iterator<char>(f), {});
  }
  auto edited = text;
  edited.replace(edited.find("latent_limit,0.0"), 16, "latent_limit,0.008572065182597335");
  std::ofstream(root + "/plan.csv") << edited;
  EXPECT_THROW(phm_stage1::read_plan(root), std::runtime_error);  // the limit of another policy
  std::ofstream(root + "/plan.csv") << text;
  EXPECT_NO_THROW(phm_stage1::read_plan(root));

  auto other = phm_bench::synthetic_policy();
  other.b[0][0] += 0.5;
  phm_bench::save_policy(root + "/policy_mlp.npz", other);
  EXPECT_THROW(phm_stage1::read_plan(root), std::runtime_error);  // file swapped
  fs::remove(root + "/plan.csv");
  EXPECT_THROW(phm_stage1::write_plan(root, plan), std::runtime_error);  // no limit derived for it
}

TEST_F(Stage1, PlanRefusesAnotherFormatOrSchedule)
{
  std::string text;
  {
    std::ifstream f(root + "/plan.csv");
    text.assign(std::istreambuf_iterator<char>(f), {});
  }
  const auto with = [&](const std::string & from, const std::string & to) {
      auto s = text;
      s.replace(s.find(from), from.size(), to);
      std::ofstream(root + "/plan.csv") << s;
    };
  with("phm-recording/1", "phm-recording/2");
  EXPECT_THROW(phm_stage1::read_plan(root), std::runtime_error);
  with("threshold_power_cycles,3", "threshold_power_cycles,1");
  EXPECT_THROW(phm_stage1::read_plan(root), std::runtime_error);
}

TEST_F(Stage1, PreflightRefusesBeforeTheRobotMoves)
{
  const auto first = phm_stage1::read_meta(file("p1A", 1));
  fs::remove(root + "/p1A/" + phm_stage1::recording_name(plan, "p1A", 5));
  auto next = phm_stage1::read_meta(file("p1A", 4));
  EXPECT_EQ(phm_stage1::preflight(plan, root, "p1A", 5, next).size(), 1u);  // no restart since r04
  next["boot_id"] = "another";
  EXPECT_TRUE(phm_stage1::preflight(plan, root, "p1A", 5, next).empty());
  auto wrong = next;
  wrong["policy_onnx_sha256"] = std::string(64, 'f');
  EXPECT_FALSE(phm_stage1::preflight(plan, root, "p1A", 5, wrong).empty());
  wrong = next;
  wrong["sequence_sha256"] = std::string(64, 'b');
  EXPECT_FALSE(phm_stage1::preflight(plan, root, "p1A", 5, wrong).empty());
  wrong = next;
  wrong["format"] = "phm-recording/2";
  EXPECT_FALSE(phm_stage1::preflight(plan, root, "p1A", 5, wrong).empty());
  wrong = next;
  wrong["robot_tick_start_ms"] = "5000000";  // the robot stayed on
  EXPECT_FALSE(phm_stage1::preflight(plan, root, "p1A", 5, wrong).empty());
  EXPECT_FALSE(phm_stage1::preflight(plan, root, "p1B", 1, next).empty());  // day A is not sealed
}

TEST_F(Stage1, EveryBrokenDayIsRefused)
{
  phm_stage1::seal_day(plan, root, "p1A", "");
  const std::map<std::string, std::string> expected = {
    {"missing", "missing"}, {"policy", "planned policy"}, {"restart", "no restart since"},
    {"warm-reboot", "not a power cycle"}, {"truncated", "length"}, {"duplicate", "repeats data of p1A"},
    {"sign", "dq is not the speed of q"}, {"format", "recording format"}, {"schedule", "no restart since"}};
  const std::string good = root + "/good";
  fs::copy(root + "/p1B", good);
  for (const auto & [kind, message] : expected) {
    fs::remove_all(root + "/p1B");
    fs::copy(good, root + "/p1B");
    fs::rename(good, root + "_good");  // out of the campaign while it is checked
    phm_stage1::break_rehearsal(plan, root, kind);
    std::string all;
    for (const auto & b : phm_stage1::check_day(plan, root, "p1B", "p1A")) {
      all += b + "\n";
    }
    EXPECT_NE(all.find(message), std::string::npos) << kind << ": " << all;
    EXPECT_THROW(phm_stage1::seal_day(plan, root, "p1B", "p1A"), std::runtime_error) << kind;
    EXPECT_THROW(phm_stage1::require_sealed(plan, root, "p1B"), std::runtime_error) << kind;
    fs::rename(root + "_good", good);
  }
  fs::remove_all(root + "/p1B");
  fs::rename(good, root + "/p1B");
  phm_stage1::seal_day(plan, root, "p1B", "p1A");  // the unbroken day passes
}

class Trials : public Stage1
{
protected:
  // A campaign that has been recorded up to r01 of day A.
  void SetUp() override
  {
    Stage1::SetUp();
    live = root + "_live";  // beside the source, not inside it
    fs::create_directories(live + "/p1A");
    for (const char * f : {"plan.csv", "policy_mlp.npz", "p1A/day.csv"}) {
      fs::copy_file(root + "/" + f, live + "/" + f);
    }
    record(1);
  }
  void TearDown() override
  {
    fs::remove_all(live);
    Stage1::TearDown();
  }
  std::vector<std::string> start(std::size_t i)
  {
    const auto meta = phm_stage1::read_meta(file("p1A", i));
    return phm_stage1::start_trial(plan, live, "p1A", i, meta, meta.at("utc_start"));
  }
  std::vector<std::string> accept(std::size_t i)
  {
    fs::copy_file(
      file("p1A", i), live + "/p1A/" + phm_stage1::recording_name(plan, "p1A", i),
      fs::copy_options::overwrite_existing);
    return phm_stage1::accept_trial(plan, live, "p1A", i);
  }
  void record(std::size_t i)
  {
    EXPECT_TRUE(start(i).empty());
    EXPECT_TRUE(accept(i).empty());
  }
  std::string partial(const std::string & text)
  {
    const std::string f = root + "/run.jsonl";
    std::ofstream(f) << text;
    return f;
  }
  void stop(std::size_t i)
  {
    phm_stage1::stop_trial(
      plan, live, "p1A", i, "battery_warning", "at 31 percent", {partial("{\"outcome\": \"stopped\"}")});
  }
  // The export of another run under this name.
  static void rename_inside(
    const std::string & path, const std::string & from, const std::string & to)
  {
    auto z = phm_core::npy::load_npz(path);
    auto & b = z["meta"].bytes;
    std::string s(b.begin(), b.end());
    s.replace(s.find("recording=" + from), 10 + from.size(), "recording=" + to);
    b.assign(s.begin(), s.end());
    phm_core::npy::save_npz(path, std::vector<std::pair<std::string, Array>>(z.begin(), z.end()));
  }
  std::string live;
};

TEST_F(Trials, StoppedTrialIsRepeatedOnlyAfterTheCauseAndAPreflight)
{
  ASSERT_TRUE(start(2).empty());
  stop(2);
  EXPECT_FALSE(accept(2).empty());               // not without going through it again
  EXPECT_FALSE(start(2).empty());                // cause not resolved
  phm_stage1::resolve_stop(plan, live, "p1A", 2, "battery changed");
  EXPECT_FALSE(accept(2).empty());               // no new preflight
  EXPECT_TRUE(start(2).empty());
  EXPECT_TRUE(accept(2).empty());
  EXPECT_TRUE(fs::exists(live + "/p1A/stopped/p1A_c2_r02_1/run.jsonl"));
  std::vector<std::string> events;
  for (const auto & e : phm_stage1::read_ledger(live, "p1A")) {
    events.push_back(e.event);
    EXPECT_EQ(e.utc.size(), 20u);
  }
  EXPECT_EQ(
    events, (std::vector<std::string>{"preflight", "recorded", "preflight", "stopped", "resolved",
      "preflight", "recorded"}));
}

TEST_F(Trials, ACompletedTrialIsNeverRepeated)
{
  EXPECT_FALSE(start(1).empty());                // accepted
  EXPECT_THROW(stop(1), std::runtime_error);
  fs::copy_file(
    file("p1A", 2), live + "/p1A/" + phm_stage1::recording_name(plan, "p1A", 1),
    fs::copy_options::overwrite_existing);
  EXPECT_FALSE(phm_stage1::accept_trial(plan, live, "p1A", 1).empty());  // nor replaced
  EXPECT_TRUE(accept(1).empty());                // the accepted file is back

  ASSERT_TRUE(start(2).empty());
  const auto stop_with = [&](const std::string & reason, const std::vector<std::string> & files) {
      phm_stage1::stop_trial(plan, live, "p1A", 2, reason, "note", files);
    };
  EXPECT_THROW(stop_with("bad_score", {partial("x")}), std::runtime_error);
  EXPECT_THROW(stop_with("stumble", {partial("x")}), std::runtime_error);  // a natural event
  EXPECT_THROW(stop_with("battery_warning", {}), std::runtime_error);      // original not given
  EXPECT_THROW(
    stop_with("battery_warning", {partial("{\"outcome\": \"complete\"}")}), std::runtime_error);
  EXPECT_THROW(stop_with("battery_warning", {file("p1A", 2)}), std::runtime_error);
  EXPECT_THROW(stop_with("battery_warning", {partial("only a note")}), std::runtime_error);
  fs::create_directories(live + "/stage1_results");
  EXPECT_THROW(stop(2), std::runtime_error);     // nothing changes once scored
}

TEST_F(Trials, AFinishedRecordingCannotBeSwappedOut)
{
  const std::string slot = live + "/p1A/" + phm_stage1::recording_name(plan, "p1A", 2);
  ASSERT_TRUE(start(2).empty());
  fs::copy_file(file("p1A", 2), slot);  // ran to its end, not checked yet
  // The record of another run does not speak for the file in place.
  EXPECT_THROW(stop(2), std::runtime_error);
  EXPECT_TRUE(fs::exists(slot));
  // Nor does a second clearance make room for another take.
  EXPECT_FALSE(start(2).empty());
  EXPECT_EQ(phm_stage1::read_ledger(live, "p1A").back().event, "preflight");
  EXPECT_EQ(phm_stage1::read_ledger(live, "p1A").size(), 3u);
  EXPECT_TRUE(accept(2).empty());
}

TEST_F(Trials, ARefusedFileIsKeptAndOnlyItsOwnTrialMayFollow)
{
  const std::string slot = live + "/p1A/" + phm_stage1::recording_name(plan, "p1A", 2);
  ASSERT_TRUE(start(2).empty());
  fs::copy_file(file("p1A", 2), slot);
  edit(slot, [](auto & v, std::size_t &) {v["gyro"][30] = std::nan("");});  // a bad export
  EXPECT_FALSE(phm_stage1::accept_trial(plan, live, "p1A", 2).empty());
  EXPECT_FALSE(phm_stage1::accept_trial(plan, live, "p1A", 2).empty());  // logged once
  EXPECT_EQ(phm_stage1::read_ledger(live, "p1A").back().event, "check_failed");
  EXPECT_EQ(phm_stage1::read_ledger(live, "p1A").size(), 4u);
  EXPECT_TRUE(fs::exists(live + "/p1A/refused/p1A_c2_r02_1.npz"));
  fs::remove(slot);
  EXPECT_THROW(stop(2), std::runtime_error);  // the kept file says it ran to its end
  EXPECT_FALSE(start(2).empty());
  fs::copy_file(file("p1A", 3), slot);        // another finished run, exported under this name
  rename_inside(slot, "p1A_c3_r03", "p1A_c2_r02");
  const auto other = phm_stage1::accept_trial(plan, live, "p1A", 2);
  ASSERT_FALSE(other.empty());
  EXPECT_NE(other.front().find("not replaced"), std::string::npos);
  EXPECT_EQ(phm_stage1::read_ledger(live, "p1A").back().event, "check_failed");  // on record
  EXPECT_TRUE(accept(2).empty());             // the same run, exported again
}

TEST_F(Trials, AWrongFileCopiedByMistakeCostsNothing)
{
  const std::string slot = live + "/p1A/" + phm_stage1::recording_name(plan, "p1A", 2);
  const auto put = [&slot](const std::string & from) {
      fs::copy_file(from, slot, fs::copy_options::overwrite_existing);
    };
  const std::map<std::string, std::function<void()>> slips = {
    {"the run before", [&]() {put(file("p1A", 1));}},
    {"a run of another cycle", [&]() {put(file("p1A", 5));}},
    {"a run of the other day", [&]() {put(file("p1B", 2));}},
    {"the run before, exported under this name", [&]() {
        put(file("p1A", 1));
        rename_inside(slot, "p1A_c1_r01", "p1A_c2_r02");
      }},
    {"an empty file", [&]() {std::ofstream(slot, std::ios::trunc);}},
    {"a partly copied file", [&]() {
        put(file("p1A", 2));
        fs::resize_file(slot, fs::file_size(slot) / 2);
      }}};
  ASSERT_TRUE(start(2).empty());
  std::size_t refused = 0;
  for (const auto & [what, slip] : slips) {
    slip();
    EXPECT_FALSE(phm_stage1::accept_trial(plan, live, "p1A", 2).empty()) << what;
    EXPECT_EQ(phm_stage1::read_ledger(live, "p1A").back().event, "check_failed") << what;
    EXPECT_TRUE(
      fs::exists(live + "/p1A/refused/p1A_c2_r02_" + std::to_string(++refused) + ".npz")) << what;
  }
  for (const auto & e : phm_stage1::read_ledger(live, "p1A")) {
    EXPECT_EQ(e.reason.find(live), std::string::npos) << e.reason;  // no local path
  }
  // The right file still goes in, and into a day that can be sealed.
  const auto right = accept(2);
  EXPECT_TRUE(right.empty()) << right.front();
  for (std::size_t i = 3; i <= plan.recordings(); ++i) {
    record(i);
  }
  phm_stage1::seal_day(plan, live, "p1A", "");
}

TEST_F(Trials, AWrongFileInPlaceDoesNotBlockLoggingAStop)
{
  const std::string slot = live + "/p1A/" + phm_stage1::recording_name(plan, "p1A", 2);
  ASSERT_TRUE(start(2).empty());
  fs::copy_file(file("p1A", 1), slot);  // the run before; the trial itself was stopped
  EXPECT_FALSE(phm_stage1::accept_trial(plan, live, "p1A", 2).empty());
  stop(2);
  EXPECT_FALSE(fs::exists(slot));
  phm_stage1::resolve_stop(plan, live, "p1A", 2, "battery changed");
  EXPECT_TRUE(start(2).empty());
  EXPECT_TRUE(accept(2).empty());
}

TEST_F(Trials, ANaturalEventFoundAfterSealingStillRepeatsTheDay)
{
  phm_stage1::seal_day(plan, root, "p1A", "");
  phm_stage1::natural_event(plan, root, "p1A", 3, "slip", "seen on the video");
  EXPECT_THROW(phm_stage1::require_sealed(plan, root, "p1A"), std::runtime_error);
  EXPECT_THROW(phm_stage1::exclusion_order(root, {"p1A"}, "2000-01-01T00:00:00Z"), std::runtime_error);
  EXPECT_NE(
    phm_stage1::repeat_day(plan, root, "p1A", "slip").find("after_sealing"), std::string::npos);
  EXPECT_TRUE(fs::exists(root + "/repeated/p1A_1/seal.csv"));
  EXPECT_THROW(phm_stage1::repeat_day(plan, root, "p1B", "x"), std::runtime_error);  // complete
  fs::create_directories(root + "/stage1_results");
  EXPECT_THROW(
    phm_stage1::natural_event(plan, root, "p1B", 1, "slip", "late"), std::runtime_error);
}

TEST_F(Trials, ARobotClockThatJumpsIsAWarning)
{
  ASSERT_TRUE(start(2).empty());
  const std::string slot = live + "/p1A/" + phm_stage1::recording_name(plan, "p1A", 2);
  phm_core::npy::save_npz(slot, [&]() {
      auto z = phm_core::npy::load_npz(file("p1A", 2));
      std::string s(z.at("meta").bytes.begin(), z.at("meta").bytes.end());
      const auto at = s.find("utc_start=2000-01-03") + 10;
      s.replace(at, 10, "1999-12-31");
      z["meta"].bytes.assign(s.begin(), s.end());
      return std::vector<std::pair<std::string, Array>>(z.begin(), z.end());
    }());
  EXPECT_TRUE(phm_stage1::accept_trial(plan, live, "p1A", 2).empty());
  EXPECT_NE(phm_stage1::read_ledger(live, "p1A").back().note.find("robot's clock"), std::string::npos);
}

TEST_F(Trials, SecondStopNaturalEventAndIncompleteDayRepeatTheWholeDay)
{
  EXPECT_THROW(phm_stage1::repeat_day(plan, root, "p1A", "x"), std::runtime_error);  // complete
  ASSERT_TRUE(start(2).empty());
  stop(2);
  phm_stage1::resolve_stop(plan, live, "p1A", 2, "battery changed");
  ASSERT_TRUE(start(2).empty());
  stop(2);
  EXPECT_THROW(phm_stage1::resolve_stop(plan, live, "p1A", 2, "again"), std::runtime_error);
  EXPECT_FALSE(start(2).empty());
  EXPECT_NE(
    phm_stage1::repeat_day(plan, live, "p1A", "battery").find("two_stopped_trials"),
    std::string::npos);
  EXPECT_TRUE(fs::exists(live + "/repeated/p1A_1/p1A_c1_r01.npz"));
  EXPECT_TRUE(fs::exists(live + "/repeated/p1A_1/stopped/p1A_c2_r02_2/run.jsonl"));
  EXPECT_FALSE(start(1).empty());                // same boot as the day that was set aside

  fs::copy_file(root + "/p1A/day.csv", live + "/p1A/day.csv");
  auto fresh = phm_stage1::read_meta(file("p1A", 1));
  fresh["boot_id"] = "after a restart";
  ASSERT_TRUE(phm_stage1::start_trial(plan, live, "p1A", 1, fresh, fresh["utc_start"]).empty());
  phm_stage1::natural_event(plan, live, "p1A", 1, "stumble", "left rear at 23 s");
  EXPECT_FALSE(phm_stage1::start_trial(plan, live, "p1A", 1, fresh, fresh["utc_start"]).empty());
  EXPECT_NE(
    phm_stage1::repeat_day(plan, live, "p1A", "stumble").find("natural_event"), std::string::npos);
  EXPECT_TRUE(fs::exists(live + "/repeated/p1A_2/trials.csv"));
}

TEST_F(Trials, NothingThatCostsADayWaitsForTheSeal)
{
  // Day B of a finished day A, before its first recording.
  phm_stage1::seal_day(plan, root, "p1A", "");
  for (std::size_t i = 1; i <= plan.recordings(); ++i) {
    fs::remove(file("p1B", i));
  }
  fs::remove(root + "/p1B/trials.csv");
  phm_stage1::Meta m = phm_stage1::read_meta(file("p1A", 1));
  m["boot_id"] = "day B";
  const auto start = [&](const std::string & utc) {
      auto x = m;
      x["utc_start"] = utc;
      std::string all;
      for (const auto & b : phm_stage1::start_trial(plan, root, "p1B", 1, x, utc)) {
        all += b + ";";
      }
      return all;
    };
  const auto day = [&](const std::string & date, const std::string & firmware) {
      std::ofstream(root + "/p1B/day.csv") << "date," << date << "\nfirmware," << firmware << "\n";
    };
  day("2000-01-05", "other");
  EXPECT_NE(start("2000-01-05T14:00:00Z").find("firmware"), std::string::npos);
  day("2000-01-04", "synthetic");
  EXPECT_NE(start("2000-01-04T14:00:00Z").find("two calendar days"), std::string::npos);
  day("2000-01-05", "synthetic");
  EXPECT_NE(start("2000-01-08T14:00:00Z").find("not the day"), std::string::npos);
  for (const char * key : {"controller", "config_sha256"}) {
    const std::string was = m[key];
    m[key] = "changed";
    EXPECT_NE(start("2000-01-05T14:00:00Z").find(key), std::string::npos);
    m[key] = was;
  }
  fs::remove(root + "/p1B/day.csv");
  EXPECT_NE(start("2000-01-05T14:00:00Z").find("day.csv"), std::string::npos);
  day("2000-01-05", "synthetic");
  EXPECT_EQ(start("2000-01-05T14:00:00Z"), "");
}

TEST_F(Trials, AShortDayIsNotToppedUpButMayCrossMidnight)
{
  const auto start_at = [&](const std::string & now, const std::string & robot) {
      auto m = phm_stage1::read_meta(file("p1A", 2));
      m["utc_start"] = robot;
      std::string all;
      for (const auto & b : phm_stage1::start_trial(plan, live, "p1A", 2, m, now)) {
        all += b + ";";
      }
      return all;
    };
  // r01 was made on 2000-01-03 at 14:00.
  EXPECT_NE(
    start_at("2000-01-04T09:00:00Z", "2000-01-04T09:00:00Z").find("not topped up"), std::string::npos);
  EXPECT_NE(
    start_at("2000-01-03T15:00:00Z", "1970-01-01T00:02:00Z").find("robot's clock"), std::string::npos);
  EXPECT_NE(
    start_at("2000-01-03T13:00:00Z", "2000-01-03T13:00:00Z").find("went back"), std::string::npos);
  EXPECT_EQ(start_at("2000-01-04T00:30:00Z", "2000-01-04T00:29:00Z"), "");  // over midnight
}

TEST_F(Stage1, ACampaignHasTheRegisteredScheduleOnly)
{
  const auto write = [&](double seconds, std::size_t per_cycle) {
      fs::remove(root + "/plan.csv");
      phm_stage1::Plan p;
      p.seconds = seconds;
      p.per_cycle = per_cycle;
      p.sequence = std::string(64, 'a');
      phm_stage1::write_plan(root, p);
    };
  EXPECT_THROW(write(60.0, 2), std::runtime_error);
  EXPECT_THROW(write(40.0, 6), std::runtime_error);
  write(60.0, 4);
  EXPECT_FALSE(phm_stage1::read_plan(root).rehearsal);
  EXPECT_THROW(
    phm_stage1::break_rehearsal(phm_stage1::read_plan(root), root, "missing"), std::runtime_error);
}

TEST_F(Trials, LedgerNoticesEditsAndExclusionsPrecedeScoring)
{
  const std::string ledger = live + "/p1A/trials.csv";
  std::string text;
  {
    std::ifstream f(ledger);
    text.assign(std::istreambuf_iterator<char>(f), {});
  }
  auto edited = text;
  edited.replace(edited.find("preflight"), 9, "Preflight");
  std::ofstream(ledger) << edited;
  EXPECT_THROW(phm_stage1::read_ledger(live, "p1A"), std::runtime_error);

  phm_stage1::seal_day(plan, root, "p1A", "");
  const std::string order = phm_stage1::exclusion_order(root, {"p1A"}, phm_stage1::utc_now());
  EXPECT_NE(order.find("scoring_started"), std::string::npos);
  EXPECT_THROW(
    phm_stage1::exclusion_order(root, {"p1A"}, "2000-01-01T00:00:00Z"), std::runtime_error);
  EXPECT_NE(order.find("preflight"), std::string::npos);  // every clearance is listed
}

TEST(RestartVariability, IsTheOneWayAnalysisOfVariance)
{
  // Two days, three cycles of two. Cycle means 0, 1, 2 and 5, 5, 5; within +-0.1.
  const auto pair = [](double m) {return std::vector<double>{m - 0.1, m + 0.1};};
  const auto r = phm_stage1::restart_variability(
    {{pair(0.0), pair(1.0), pair(2.0)}, {pair(5.0), pair(5.0), pair(5.0)}});
  EXPECT_EQ(r.df_restarts, 4u);
  EXPECT_EQ(r.df_recordings, 6u);
  EXPECT_NEAR(r.between_recordings, std::sqrt(0.02), 1e-12);
  EXPECT_NEAR(r.between_restarts, std::sqrt((4.0 / 4.0 - 0.02) / 2.0), 1e-12);
  EXPECT_LT(r.lo, r.between_restarts);
  EXPECT_GT(r.hi, r.between_restarts);
  // The difference between the days does not enter.
  const auto same = phm_stage1::restart_variability(
    {{pair(0.0), pair(1.0), pair(2.0)}, {pair(0.0), pair(0.0), pair(0.0)}});
  EXPECT_NEAR(same.between_restarts, r.between_restarts, 1e-12);
}

TEST_F(Stage1, LoggedActionsMustComeFromThePolicyFile)
{
  // A one-layer policy with an action head, and a log it did or did not write.
  auto p = phm_bench::synthetic_policy();
  EXPECT_EQ(phm_stage1::check_policy(p, file("p1A", 1)), "");  // no action head: cannot tell
  p.w.push_back(phm_core::Matrix(phm_bench::kJoints, p.w.back().rows));
  p.b.push_back(std::vector<double>(phm_bench::kJoints, 0.3));
  p.action_head = true;
  EXPECT_NE(phm_stage1::check_policy(p, file("p1A", 1)), "");
  edit(
    file("p1A", 1), [](auto & v, std::size_t &) {
      std::fill(v["action"].begin(), v["action"].end(), 0.3);
    });
  EXPECT_EQ(phm_stage1::check_policy(p, file("p1A", 1)), "");
}

TEST_F(Stage1, SwappedLegsAreFoundByThePolicyReplay)
{
  // Legs that are swapped in q and dq together keep every joint consistent.
  auto p = phm_bench::synthetic_policy();
  phm_core::numpy_random::Generator g(8);
  p.w.push_back(phm_core::Matrix(phm_bench::kJoints, p.w.back().rows));
  for (double & x : p.w.back().data) {
    x = 0.05 * g.standard_normal();  // small enough for the loop through the last action to settle
  }
  p.b.push_back(std::vector<double>(phm_bench::kJoints, 0.1));
  p.action_head = true;
  const std::string f = file("p1A", 1);
  edit(
    f, [&p](auto & v, std::size_t & rows) {  // the log this policy would have written
      std::vector<double> latent(p.latent_dim());
      std::vector<double> last(phm_bench::kJoints, 0.0);
      for (std::size_t t = 0; t < rows; ++t) {
        std::vector<double> obs;
        for (const char * name : {"gyro", "gravity", "cmd"}) {
          obs.insert(obs.end(), v[name].begin() + 3 * t, v[name].begin() + 3 * (t + 1));
        }
        for (std::size_t m = 0; m < phm_bench::kJoints; ++m) {
          obs.push_back(v["q"][12 * t + m] - p.q0[m]);
        }
        obs.insert(obs.end(), v["dq"].begin() + 12 * t, v["dq"].begin() + 12 * (t + 1));
        obs.insert(obs.end(), last.begin(), last.end());
        p.run(obs.data(), latent.data(), last.data());
        std::copy(last.begin(), last.end(), v["action"].begin() + 12 * t);
      }
    });
  EXPECT_EQ(phm_stage1::check_policy(p, f), "");
  const std::string good = root + "/good.npz";
  fs::copy_file(f, good);
  for (std::size_t kind = 0; kind < 12; kind += 4) {
    for (std::size_t a = kind; a < kind + 4; ++a) {
      for (std::size_t b = a + 1; b < kind + 4; ++b) {
        fs::copy_file(good, f, fs::copy_options::overwrite_existing);
        edit(
          f, [a, b](auto & v, std::size_t & rows) {
            for (const char * name : {"q", "dq"}) {
              for (std::size_t t = 0; t < rows; ++t) {
                std::swap(v[name][12 * t + a], v[name][12 * t + b]);
              }
            }
          });
        EXPECT_TRUE(phm_stage1::check_recording(plan, f).empty()) << a << " " << b;
        EXPECT_NE(phm_stage1::check_policy(p, f), "") << a << " " << b;
      }
    }
  }
}

TEST_F(Stage1, CopiesAreFoundByContentAcrossDays)
{
  const auto copy_of = [&]() {
      return phm_stage1::find_copy(
        phm_stage1::index_campaign(root), "p1B", phm_stage1::recording_name(plan, "p1B", 1));
    };
  EXPECT_EQ(copy_of(), "");
  fs::copy_file(file("p1A", 2), file("p1B", 1), fs::copy_options::overwrite_existing);
  // Same samples in different bytes: other precision, other times, first second cut.
  edit(
    file("p1B", 1), [](auto & v, std::size_t & rows) {
      for (auto & [name, x] : v) {
        x.erase(x.begin(), x.begin() + 50 * (x.size() / rows));
      }
      rows -= 50;
      for (double & t : v["t"]) {
        t += 5000.0;
      }
    });
  EXPECT_EQ(copy_of(), "p1A_c2_r02.npz");
}

TEST_F(Stage1, IntegrityCheckFindsWhatItShould)
{
  const std::string f = file("p1A", 1);
  EXPECT_EQ(first_problem(f), "");
  edit(f, [](auto & v, std::size_t &) {v["gyro"][100] = std::nan("");});
  EXPECT_NE(first_problem(f).find("NaN"), std::string::npos);
  edit(f, [](auto & v, std::size_t &) {v["gyro"][100] = 0.0; v["t"][50] = v["t"][49];});
  EXPECT_NE(first_problem(f).find("do not increase"), std::string::npos);
}

TEST_F(Stage1, MoreThanOnePercentMissingTicksIsRefused)
{
  const std::string f = file("p1A", 1);
  const auto drop = [&](std::size_t n) {
      edit(
        f, [n](auto & v, std::size_t & rows) {
          for (auto & [name, x] : v) {
            const std::size_t c = x.size() / rows;
            x.erase(x.begin() + 300 * c, x.begin() + (300 + n) * c);
          }
          rows -= n;
        });
    };
  drop(10);  // 10 of 1200
  EXPECT_EQ(first_problem(f), "");
  drop(5);
  EXPECT_NE(first_problem(f).find("missing"), std::string::npos);
}

TEST_F(Stage1, CommandsLengthAndTiltAreChecked)
{
  edit(file("p1A", 1), [](auto & v, std::size_t &) {std::fill(v["cmd"].begin(), v["cmd"].end(), 0.0);});
  EXPECT_NE(first_problem(file("p1A", 1)).find("commands"), std::string::npos);
  edit(file("p1A", 2), [](auto & v, std::size_t &) {v["gravity"][0] = 1.0; v["gravity"][2] = -1.0;});
  EXPECT_NE(first_problem(file("p1A", 2)).find("tilt"), std::string::npos);
  auto longer = plan;
  longer.seconds = 60.0;
  EXPECT_NE(
    phm_stage1::check_recording(longer, file("p1A", 3)).front().find("ticks_planned"), std::string::npos);
}

TEST_F(Stage1, WrongSignsUnitsAndColumnsAreRefused)
{
  const std::string f = file("p1A", 1);
  const std::string good = root + "/good.npz";
  fs::copy_file(f, good);
  struct Case
  {
    const char * array;
    std::size_t column;   // of `width`, or `width` for all of them
    std::size_t width;
    double factor;
    const char * words;
  };
  const std::vector<Case> cases = {
    {"dq", 12, 12, -1.0, "dq is not the speed of q"},
    {"dq", 12, 12, 57.3, "dq is not the speed of q"},
    {"dq", 7, 12, -1.0, "dq of joint 7"},
    {"q", 3, 12, -1.0, "dq of joint 3"},
    {"gravity", 0, 3, -1.0, "gravity does not turn with the gyro about y"},
    {"gravity", 1, 3, -1.0, "gravity does not turn with the gyro about x"},
    {"gravity", 3, 3, -1.0, "gravity does not point down"},
    {"gyro", 0, 3, -1.0, "gravity does not turn with the gyro about x"},
    {"gyro", 2, 3, -1.0, "against the command"}};
  for (const auto & c : cases) {
    fs::copy_file(good, f, fs::copy_options::overwrite_existing);
    edit(
      f, [&c](auto & v, std::size_t &) {
        auto & x = v[c.array];
        for (std::size_t i = 0; i < x.size(); ++i) {
          x[i] *= c.column == c.width || i % c.width == c.column ? c.factor : 1.0;
        }
      });
    std::string all;
    for (const auto & b : phm_stage1::check_recording(plan, f)) {
      all += b + "\n";
    }
    EXPECT_NE(all.find(c.words), std::string::npos) << c.array << " " << c.column << ": " << all;
  }
  fs::copy_file(good, f, fs::copy_options::overwrite_existing);
  EXPECT_TRUE(phm_stage1::check_recording(plan, f).empty());
}

TEST_F(Stage1, IncompleteOrChangedDaysAreNotSealedOrScored)
{
  EXPECT_THROW(phm_stage1::require_sealed(plan, root, "p1A"), std::runtime_error);
  phm_stage1::seal_day(plan, root, "p1A", "");
  phm_stage1::require_sealed(plan, root, "p1A");
  EXPECT_THROW(phm_stage1::seal_day(plan, root, "p1A", ""), std::runtime_error);  // once

  fs::copy_file(file("p1B", 1), file("p1B", 2), fs::copy_options::overwrite_existing);
  EXPECT_THROW(phm_stage1::seal_day(plan, root, "p1B", "p1A"), std::runtime_error);  // duplicate
  fs::remove(file("p1B", 2));
  EXPECT_THROW(phm_stage1::seal_day(plan, root, "p1B", "p1A"), std::runtime_error);  // missing

  edit(file("p1A", 1), [](auto & v, std::size_t &) {v["gyro"][3] += 0.01;});
  EXPECT_THROW(phm_stage1::require_sealed(plan, root, "p1A"), std::runtime_error);  // changed
}

TEST_F(Stage1, DayFileIsComparedWithTheFirstDay)
{
  const std::string f = root + "/p1B/day.csv";
  EXPECT_TRUE(phm_stage1::check_day(plan, root, "p1B", "p1A").empty());
  const auto with = [&](const std::string & date, const std::string & firmware) {
      std::ofstream(f) << "date," << date << "\nfirmware," <<
        firmware << "\n";
      return phm_stage1::check_day(plan, root, "p1B", "p1A").size();
    };
  EXPECT_EQ(with("2000-01-05", "synthetic"), 0u);
  EXPECT_EQ(with("2000-01-04", "synthetic"), 2u);  // one day apart, and not the day of the ledger
  EXPECT_EQ(with("2000-01-05", "other"), 1u);
  EXPECT_GE(with("tomorrow", "synthetic"), 1u);
}

TEST(StopRule, IsTheTableOfTheProtocol)
{
  phm_stage1::Transfer a;
  phm_stage1::Transfer b;
  a.hours = b.hours = 0.33;
  a.candidate_events = 8;
  b.candidate_events = 7;
  a.candidate_detection = 0.5;
  b.candidate_detection = 0.3;
  a.comparator_detection = b.comparator_detection = 0.39;
  EXPECT_FALSE(phm_stage1::stage1_rule(a, b).stop);  // 15 events, 0.40 against 0.39
  b.candidate_events = 8;
  EXPECT_TRUE(phm_stage1::stage1_rule(a, b).too_many_alarms);  // 16
  b.candidate_events = 0;
  a.comparator_detection = b.comparator_detection = 0.4;
  const auto v = phm_stage1::stage1_rule(a, b);  // equal is not higher
  EXPECT_TRUE(v.stop);
  EXPECT_FALSE(v.too_many_alarms);
  EXPECT_TRUE(v.detection_not_higher);
}

TEST_F(Stage1, FootprintReadsTheSequenceFile)
{
  const std::string f = root + "/sequence.csv";
  std::ofstream(f) << "# name: test\nt_s,vx,vy,wz,mode\n0,0,0,0,start\n1,0.4,0,0,walk\n"
    "3,0.4,0,0,stop\n4,0,0,0,stand\n10,0,0,0,stand\n";
  const auto c = phm_stage1::sequence_commands(f);
  ASSERT_EQ(c.rows, 500u);
  EXPECT_NEAR(c(25, 0), 0.2, 1e-12);
  EXPECT_NEAR(phm_stage1::footprint(c).length, 0.4 * 3.0, 1e-9);
  std::ofstream(f) << "t_s,vx,vy,wz\n0,0,0,0\n0,1,0,0\n";
  EXPECT_THROW(phm_stage1::sequence_commands(f), std::runtime_error);
}

TEST_F(Stage1, TransferCountsMatchThePublishedSummary)
{
  const auto o = phm_stage1::run_transfer(plan, root, "p1A", "p1B", 2);
  const auto t = phm_stage1::read_transfer(o);
  EXPECT_NEAR(t.hours, 5 * 23.0 / 3600.0, 1e-4);
  // summary.csv holds the same mean, rounded to three decimals.
  const auto at = o.summary_csv.find("\nfusion_all_or_existing,");
  ASSERT_NE(at, std::string::npos);
  const std::string row = o.summary_csv.substr(at + 1);
  const auto second = row.find(',', row.find(',') + 1);
  EXPECT_NEAR(t.candidate_detection, std::stod(row.substr(second + 1)), 5.1e-4);
}

}  // namespace
