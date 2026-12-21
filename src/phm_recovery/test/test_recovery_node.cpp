// Copyright 2026 Yusuf Guenena. MIT License.
// The recovery node on a real rclcpp graph: zero-velocity holds on
// /phm/cmd_vel only when enabled, release on recovery, cooldown damping of a
// new hold, the rewind hook, and the transient-local health subscription.
#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "phm_msgs/msg/policy_health_status.hpp"
#include "phm_recovery/recovery_node.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;
using geometry_msgs::msg::Twist;
using phm_msgs::msg::PolicyHealthStatus;

class RecoveryGraph : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void start(bool enabled, double cooldown = 5.0)
  {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides(
    {
      {"recovery.enabled", enabled},
      {"recovery.cooldown_seconds", cooldown},
      {"recovery.publish_hz", 50.0},
    });
    node_ = std::make_shared<phm_recovery::RecoveryNode>(opts);
    peer_ = std::make_shared<rclcpp::Node>("recovery_test_peer");
    pub_ = peer_->create_publisher<PolicyHealthStatus>(
      "/phm/health", rclcpp::QoS(1).reliable().transient_local());
    sub_ = peer_->create_subscription<Twist>(
      "/phm/cmd_vel", rclcpp::QoS(10).reliable(),
      [this](Twist::ConstSharedPtr m) {twists_.push_back(*m);});
    exec_.add_node(node_);
    exec_.add_node(peer_);
    ASSERT_TRUE(
      spin_until(
        [this]() {
          return pub_->get_subscription_count() > 0 && sub_->get_publisher_count() > 0;
        }));
  }

  void TearDown() override
  {
    if (node_) {
      exec_.remove_node(node_);
      exec_.remove_node(peer_);
    }
  }

  // Wait for an event, with a limit far above any scheduling delay.
  bool spin_until(const std::function<bool()> & done, std::chrono::seconds limit = 30s)
  {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (!done()) {
      if (std::chrono::steady_clock::now() > end) {
        return false;
      }
      exec_.spin_once(5ms);
    }
    return true;
  }

  // Let the node's publish timer fire n more times.
  void ticks(uint64_t n)
  {
    const uint64_t until = node_->publish_ticks() + n;
    ASSERT_TRUE(spin_until([&]() {return node_->publish_ticks() >= until;}));
  }

  // Publish one status and wait until the node has handled it.
  void health(uint8_t state, uint8_t action, const std::string & source = "phm_ood")
  {
    PolicyHealthStatus h;
    h.state = state;
    h.suggested_action = action;
    h.source = source;
    h.reason = "test";
    const uint64_t before = node_->health_received();
    pub_->publish(h);
    ASSERT_TRUE(spin_until([&]() {return node_->health_received() > before;}));
  }

  rclcpp::executors::SingleThreadedExecutor exec_;
  std::shared_ptr<phm_recovery::RecoveryNode> node_;
  rclcpp::Node::SharedPtr peer_;
  rclcpp::Publisher<PolicyHealthStatus>::SharedPtr pub_;
  rclcpp::Subscription<Twist>::SharedPtr sub_;
  std::vector<Twist> twists_;
};

TEST_F(RecoveryGraph, DisabledNeverPublishes)
{
  start(false);
  health(3, 3);
  ticks(10);
  EXPECT_FALSE(node_->hold_actuating());
  EXPECT_EQ(node_->holds_published(), 0u);
  EXPECT_TRUE(twists_.empty());
}

TEST_F(RecoveryGraph, StopHoldsWithZeroVelocityUntilOk)
{
  start(true);
  health(3, 3);
  ASSERT_TRUE(node_->hold_actuating());
  ASSERT_TRUE(spin_until([this]() {return twists_.size() >= 5u;}));  // re-published
  for (const auto & t : twists_) {
    EXPECT_EQ(t.linear.x, 0.0);
    EXPECT_EQ(t.angular.z, 0.0);
  }
  health(0, 0);
  EXPECT_FALSE(node_->hold_actuating());
  const uint64_t published = node_->holds_published();
  ticks(10);
  EXPECT_EQ(node_->holds_published(), published);
  // Everything published during the hold arrives, and nothing else.
  ASSERT_TRUE(spin_until([&]() {return twists_.size() >= published;}));
  EXPECT_EQ(twists_.size(), published);
}

TEST_F(RecoveryGraph, NewHoldWithinCooldownIsDampedButContinuationIsNot)
{
  start(true, 5.0);
  health(2, 2, "freq:/x");
  EXPECT_TRUE(node_->hold_actuating());
  health(2, 2, "freq:/x");  // continuation of the active hold
  EXPECT_TRUE(node_->hold_actuating());
  health(0, 0, "freq:/x");
  EXPECT_FALSE(node_->hold_actuating());
  health(2, 2, "freq:/x");  // a new hold within 5 s of the last one: damped
  EXPECT_FALSE(node_->hold_actuating());
}

TEST_F(RecoveryGraph, RewindInvokesHookAndHolds)
{
  start(true);
  int calls = 0;
  node_->rewind_hook().register_callback([&calls]() {++calls;});
  health(2, 4);
  EXPECT_EQ(calls, 1);
  EXPECT_TRUE(node_->hold_actuating());
}
