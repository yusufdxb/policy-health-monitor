// Copyright 2026 Yusuf Guenena. MIT License.
// The detectors node on a real rclcpp graph: generic (raw) subscriptions bind
// to topics present on the graph, absent topics stay unbound and read as dead,
// a stopped publisher trips the frequency detector, and the optional startup
// grace holds back dead verdicts for topics not seen yet.
//
// Message transport is real, time is not: the node reads a manual clock that
// only advance() moves, and use_sim_time without a /clock publisher keeps its
// own 1 Hz timer from adding ticks. Every wait is for an event (a match, a
// delivery) with a generous limit, never for a fixed duration, so host load
// cannot change a verdict.
#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "phm_detectors/detectors_node.hpp"
#include "phm_msgs/msg/detector_verdict.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;
using phm_msgs::msg::DetectorVerdict;

class DetectorsGraph : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    peer_ = std::make_shared<rclcpp::Node>("detectors_test_peer");
    pub_ = peer_->create_publisher<std_msgs::msg::String>("/phm_test/alive", 10);
    sub_ = peer_->create_subscription<DetectorVerdict>(
      "/phm/verdicts", rclcpp::QoS(200).reliable(),
      [this](DetectorVerdict::ConstSharedPtr m) {verdicts_.push_back(*m);});
    exec_.add_node(peer_);
    // The node looks the topic up in the graph once, at construction.
    ASSERT_TRUE(
      spin_until(
        [this]() {return peer_->get_topic_names_and_types().count("/phm_test/alive") > 0;}));
  }

  // Create the node under test with the given dead_startup_grace_sec and wait
  // until both directions are matched.
  void start_node(double grace)
  {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides(
    {
      {"use_sim_time", true},
      {"freq_topics", std::vector<std::string>{"/phm_test/alive"}},
      {"dead_topics", std::vector<std::string>{"/phm_test/alive", "/phm_test/absent"}},
      {"dead_timeout_sec", 0.3},
      {"dead_startup_grace_sec", grace},
      {"freq_min_consecutive", 2},
    });
    node_ = std::make_shared<phm_detectors::DetectorsNode>(opts, [this]() {return clock_;});
    node_->set_metrics_reader(phm_core::SystemMetricsReader("/nonexistent", "/nonexistent"));
    exec_.add_node(node_);
    ASSERT_TRUE(
      spin_until(
        [this]() {
          return pub_->get_subscription_count() > 0 && node_->verdict_subscribers() > 0 &&
          sub_->get_publisher_count() > 0;
        }));
  }

  void TearDown() override
  {
    if (node_) {
      exec_.remove_node(node_);
    }
    exec_.remove_node(peer_);
  }

  bool spin_until(const std::function<bool()> & done, std::chrono::seconds limit = 30s)
  {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (!done()) {
      if (std::chrono::steady_clock::now() > end) {
        return false;
      }
      exec_.spin_once(10ms);
    }
    return true;
  }

  // Let `sec` of manual time pass, with one delivered message every 5 ms
  // (200 Hz) when `publish`.
  void advance(double sec, bool publish)
  {
    if (!publish) {
      clock_ += sec;
      return;
    }
    const int n = static_cast<int>(sec * 200.0 + 0.5);
    for (int i = 0; i < n; ++i) {
      clock_ += 0.005;
      const uint64_t before = node_->messages_received();
      pub_->publish(std_msgs::msg::String());
      ASSERT_TRUE(spin_until([&]() {return node_->messages_received() > before;}));
    }
  }

  // Run one tick and wait until every verdict it published has arrived.
  void tick()
  {
    node_->tick();
    ASSERT_TRUE(spin_until([this]() {return verdicts_.size() >= node_->verdicts_published();}));
  }

  std::vector<DetectorVerdict> from(const std::string & source) const
  {
    std::vector<DetectorVerdict> out;
    for (const auto & v : verdicts_) {
      if (v.source == source) {
        out.push_back(v);
      }
    }
    return out;
  }

  double clock_ = 100.0;
  rclcpp::executors::SingleThreadedExecutor exec_;
  rclcpp::Node::SharedPtr peer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  rclcpp::Subscription<DetectorVerdict>::SharedPtr sub_;
  std::shared_ptr<phm_detectors::DetectorsNode> node_;
  std::vector<DetectorVerdict> verdicts_;
};

TEST_F(DetectorsGraph, BindsPresentTopicAndReportsAbsentTopicDead)
{
  start_node(0.0);
  EXPECT_EQ(node_->bound_topics(), 1u);  // /phm_test/absent is not on the graph
  advance(0.5, true);
  tick();
  const auto alive = from("dead:/phm_test/alive");
  const auto absent = from("dead:/phm_test/absent");
  ASSERT_FALSE(alive.empty());
  ASSERT_FALSE(absent.empty());
  EXPECT_FALSE(alive.back().violating) << alive.back().reason;
  EXPECT_TRUE(absent.back().violating) << absent.back().reason;
  EXPECT_EQ(absent.back().suggested_action, 3);
}

TEST_F(DetectorsGraph, StoppedPublisherTripsFrequencyDetector)
{
  start_node(0.0);
  // Learn the baseline over 10 short windows while the topic publishes.
  for (int i = 0; i < 12; ++i) {
    advance(0.1, true);
    tick();
  }
  const auto healthy = from("freq:/phm_test/alive");
  ASSERT_FALSE(healthy.empty());
  EXPECT_FALSE(healthy.back().violating) << healthy.back().reason;
  // Silence: two consecutive empty windows fire the detector.
  for (int i = 0; i < 3; ++i) {
    advance(0.1, false);
    tick();
  }
  const auto dropped = from("freq:/phm_test/alive");
  EXPECT_TRUE(dropped.back().violating) << dropped.back().reason;
  EXPECT_NE(dropped.back().reason.find("below floor"), std::string::npos);
}

TEST_F(DetectorsGraph, StartupGraceHoldsBackUnseenTopicThenReportsItDead)
{
  start_node(1.0);
  // Past the 0.3 s timeout but inside the 1 s grace: the absent topic gets no
  // dead verdict, the topic that is arriving is judged normally.
  advance(0.5, true);
  tick();
  EXPECT_TRUE(from("dead:/phm_test/absent").empty());
  const auto alive = from("dead:/phm_test/alive");
  ASSERT_FALSE(alive.empty());
  EXPECT_FALSE(alive.back().violating) << alive.back().reason;
  // After the grace the never-seen topic is dead, timed from startup.
  advance(0.6, true);
  tick();
  const auto absent = from("dead:/phm_test/absent");
  ASSERT_FALSE(absent.empty());
  EXPECT_TRUE(absent.back().violating) << absent.back().reason;
  EXPECT_EQ(absent.back().suggested_action, 3);
}

TEST_F(DetectorsGraph, StartupGraceDoesNotMaskATopicThatWentSilent)
{
  start_node(5.0);
  // Seen, then silent longer than the timeout: dead even inside the grace.
  advance(0.3, true);
  advance(0.5, false);
  tick();
  const auto alive = from("dead:/phm_test/alive");
  ASSERT_FALSE(alive.empty());
  EXPECT_TRUE(alive.back().violating) << alive.back().reason;
}
