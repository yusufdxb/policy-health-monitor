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
    plan.cycles = {1, 1, 2};
    phm_stage1::write_rehearsal(plan, root);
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
    for (const auto & [name, a] : phm_core::npy::load_npz(path)) {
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
  EXPECT_EQ(phm_stage1::recording_name(full, "p1B", 20), "p1B_c3_r20.npz");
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
  edited.replace(edited.find(",0.0,"), 5, ",0.008572065182597335,");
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

TEST_F(Stage1, CopiesAreFoundByContentAcrossDays)
{
  EXPECT_EQ(phm_stage1::find_copy(root, file("p1B", 1)), "");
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
  EXPECT_EQ(phm_stage1::find_copy(root, file("p1B", 1)), "p1A_c2_r02.npz");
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
    phm_stage1::check_recording(longer, file("p1A", 3)).front().find("length"), std::string::npos);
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
  const auto with = [&](const std::string & date, const std::string & firmware,
      const std::string & stopped) {
      std::ofstream(f) << "date," << date << "\npolicy,synthetic\ncontroller,synthetic\nfirmware," <<
        firmware << "\nstopped_trials," << stopped << "\nevents_noted,none\n";
      return phm_stage1::check_day(plan, root, "p1B", "p1A").size();
    };
  EXPECT_EQ(with("2000-01-05", "synthetic", "1"), 0u);
  EXPECT_EQ(with("2000-01-04", "synthetic", "0"), 1u);  // one day apart
  EXPECT_EQ(with("2000-01-05", "other", "0"), 1u);
  EXPECT_EQ(with("2000-01-05", "synthetic", "2"), 1u);
  EXPECT_EQ(with("tomorrow", "synthetic", "0"), 1u);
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

TEST(Profile, KeepsToThePlanAndClosesItsPath)
{
  const auto c = phm_stage1::profile_commands(60.0);
  ASSERT_EQ(c.rows, 3000u);
  double top = 0.0;
  for (std::size_t t = 0; t < c.rows; ++t) {
    top = std::max(top, c(t, 0));
  }
  EXPECT_DOUBLE_EQ(top, 0.5);
  EXPECT_EQ(c(0, 0), 0.0);
  EXPECT_EQ(c(2999, 0), 0.0);
  const auto f = phm_stage1::profile_footprint(c);
  EXPECT_LT(f.length, 3.0);
  EXPECT_LT(f.width, 1.5);
}

TEST_F(Stage1, TransferCountsMatchThePublishedSummary)
{
  const auto o = phm_stage1::run_transfer(plan, root, "p1A", "p1B", 2);
  const auto t = phm_stage1::read_transfer(o);
  EXPECT_NEAR(t.hours, 4 * 23.0 / 3600.0, 1e-4);
  // summary.csv holds the same mean, rounded to three decimals.
  const auto at = o.summary_csv.find("\nfusion_all_or_existing,");
  ASSERT_NE(at, std::string::npos);
  const std::string row = o.summary_csv.substr(at + 1);
  const auto second = row.find(',', row.find(',') + 1);
  EXPECT_NEAR(t.candidate_detection, std::stod(row.substr(second + 1)), 5.1e-4);
}

}  // namespace
