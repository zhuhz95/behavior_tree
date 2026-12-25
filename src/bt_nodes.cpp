// Copyright 2026. Patrol behavior-tree homework.

#include "patrol_bt/bt_nodes.hpp"

#include <algorithm>
#include <cmath>

namespace patrol_bt
{
namespace
{

double battery_percent(double battery)
{
  return std::round(battery * 1000.0) / 10.0;
}

/// Seconds elapsed since the previous call, measured with the node clock.
/// dt is clamped to [0, 0.5] s so that a paused simulator or a time jump
/// cannot drain/charge a huge amount of battery in one tick.
double elapsed_seconds(
  const rclcpp::Node::SharedPtr & node,
  int64_t & last_ns,
  bool & has_last)
{
  double dt = 0.0;
  const int64_t now_ns = node->now().nanoseconds();
  if (has_last && now_ns > last_ns) {
    dt = std::min(static_cast<double>(now_ns - last_ns) * 1e-9, 0.5);
  }
  last_ns = now_ns;
  has_last = true;
  return std::max(0.0, dt);
}

}  // namespace

// ---------------------------------------------------------------------------
// SimulateBattery
// ---------------------------------------------------------------------------

SimulateBattery::SimulateBattery(
  const std::string & name,
  const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");

  std::string odom_topic = "odom";
  getInput<std::string>("odom_topic", odom_topic);

  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    odom_topic,
    rclcpp::QoS(10),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      linear_velocity_ = msg->twist.twist.linear.x;
      angular_velocity_ = msg->twist.twist.angular.z;
      last_odom_wall_time_ = std::chrono::steady_clock::now();
      has_odom_ = true;
    });
}

BT::PortsList SimulateBattery::providedPorts()
{
  return {
    BT::BidirectionalPort<double>("battery", "Battery level, 0.0 .. 1.0"),
    BT::InputPort<double>("drain_per_second", "Battery fraction drained per second while moving"),
    BT::InputPort<std::string>("odom_topic", "odom", "Odometry topic (nav_msgs/msg/Odometry)")
  };
}

BT::NodeStatus SimulateBattery::tick()
{
  double battery = 0.0;
  double drain_rate = 0.0;
  if (!getInput<double>("battery", battery)) {
    throw BT::RuntimeError("SimulateBattery: missing input port [battery]");
  }
  getInput<double>("drain_per_second", drain_rate);

  const double dt = elapsed_seconds(node_, last_tick_ns_, has_last_tick_);

  // Do not drain while the robot is at the charger (state CHARGING) even if
  // the odometry twist still shows a tiny residual velocity.
  std::string state;
  config().blackboard->get(kStateKey, state);
  const bool charging = (state == "CHARGING");

  bool moving = false;
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    if (has_odom_) {
      const auto age = std::chrono::steady_clock::now() - last_odom_wall_time_;
      if (age < std::chrono::seconds(1)) {
        moving = (std::abs(linear_velocity_) > kLinearThreshold) ||
          (std::abs(angular_velocity_) > kAngularThreshold);
      }
    }
  }

  if (moving && !charging && dt > 0.0) {
    battery -= drain_rate * dt;
  }
  battery = std::clamp(battery, 0.0, 1.0);
  setOutput<double>("battery", battery);

  return BT::NodeStatus::SUCCESS;
}

// ---------------------------------------------------------------------------
// LowBattery
// ---------------------------------------------------------------------------

LowBattery::LowBattery(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
}

BT::PortsList LowBattery::providedPorts()
{
  return {
    BT::InputPort<double>("battery", "Battery level, 0.0 .. 1.0"),
    BT::InputPort<double>(
      "low_battery_threshold", "Below this value the robot must go charging")
  };
}

BT::NodeStatus LowBattery::tick()
{
  double battery = 1.0;
  double threshold = 0.3;
  if (!getInput<double>("battery", battery) ||
    !getInput<double>("low_battery_threshold", threshold))
  {
    throw BT::RuntimeError("LowBattery: missing [battery] or [low_battery_threshold] port");
  }

  const bool low = battery < threshold;
  if (low != was_low_) {
    if (low) {
      RCLCPP_WARN(
        node_->get_logger(),
        "[低电量判断] 电量 %.1f%% < %.1f%%，中断当前巡逻，转去充电点",
        battery_percent(battery), battery_percent(threshold));
    } else {
      RCLCPP_INFO(
        node_->get_logger(),
        "[低电量判断] 电量回到阈值以上: %.1f%%",
        battery_percent(battery));
    }
    was_low_ = low;
  }
  return low ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ---------------------------------------------------------------------------
// IsState
// ---------------------------------------------------------------------------

IsState::IsState(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList IsState::providedPorts()
{
  return {
    BT::InputPort<std::string>("state", "Current state from the blackboard"),
    BT::InputPort<std::string>("expected", "State that makes this condition SUCCESS")
  };
}

BT::NodeStatus IsState::tick()
{
  std::string current;
  std::string expected;
  if (!getInput<std::string>("state", current) ||
    !getInput<std::string>("expected", expected))
  {
    throw BT::RuntimeError("IsState: missing [state] or [expected] port");
  }
  return current == expected ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ---------------------------------------------------------------------------
// WriteState
// ---------------------------------------------------------------------------

WriteState::WriteState(const std::string & name, const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
}

BT::PortsList WriteState::providedPorts()
{
  return {
    BT::InputPort<std::string>("state", "New value of blackboard key [patrol_state]")
  };
}

BT::NodeStatus WriteState::tick()
{
  std::string new_state;
  if (!getInput<std::string>("state", new_state)) {
    throw BT::RuntimeError("WriteState: missing [state] port");
  }

  std::string old_state;
  const bool had_old = config().blackboard->get(kStateKey, old_state);
  if (!had_old || old_state != new_state) {
    RCLCPP_INFO(
      node_->get_logger(),
      "[状态写入] %s -> %s",
      had_old ? old_state.c_str() : "(unset)", new_state.c_str());
  }
  config().blackboard->set(kStateKey, new_state);
  return BT::NodeStatus::SUCCESS;
}

// ---------------------------------------------------------------------------
// RotatePatrolWindow
// ---------------------------------------------------------------------------

RotatePatrolWindow::RotatePatrolWindow(
  const std::string & name,
  const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
}

BT::PortsList RotatePatrolWindow::providedPorts()
{
  return {
    BT::BidirectionalPort<std::vector<geometry_msgs::msg::PoseStamped>>(
      "cycle", "Full cyclic patrol order [P1..Pn]"),
    BT::BidirectionalPort<std::vector<geometry_msgs::msg::PoseStamped>>(
      "window", "Current NavigateThroughPoses goals (first n-1 points of cycle)")
  };
}

BT::NodeStatus RotatePatrolWindow::tick()
{
  std::vector<geometry_msgs::msg::PoseStamped> cycle;
  if (!getInput("cycle", cycle) || cycle.size() < 2) {
    throw BT::RuntimeError("RotatePatrolWindow: missing [cycle] or needs at least 2 poses");
  }

  // Advance the cycle by (N-1) positions.  The current window ends at the
  // pose just before the new window's first pose, so the new final goal is
  // never the pose the robot already occupies.
  const size_t shift = cycle.size() - 1;
  std::rotate(cycle.begin(), cycle.begin() + shift, cycle.end());

  std::vector<geometry_msgs::msg::PoseStamped> window(cycle.begin(), cycle.end() - 1);
  setOutput("cycle", cycle);
  setOutput("window", window);

  RCLCPP_INFO(
    node_->get_logger(),
    "[巡逻窗口] 本轮巡逻完成，下一组目标: (%.2f, %.2f) -> (%.2f, %.2f)",
    window.front().pose.position.x, window.front().pose.position.y,
    window.back().pose.position.x, window.back().pose.position.y);
  return BT::NodeStatus::SUCCESS;
}

// ---------------------------------------------------------------------------
// ChargeWait
// ---------------------------------------------------------------------------

ChargeWait::ChargeWait(const std::string & name, const BT::NodeConfiguration & config)
: BT::StatefulActionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
}

BT::PortsList ChargeWait::providedPorts()
{
  return {
    BT::BidirectionalPort<double>("battery", "Battery level, 0.0 .. 1.0"),
    BT::InputPort<double>("charge_per_second", "Battery fraction gained per second")
  };
}

BT::NodeStatus ChargeWait::onStart()
{
  double battery = 0.0;
  if (!getInput<double>("battery", battery)) {
    throw BT::RuntimeError("ChargeWait: missing input port [battery]");
  }
  getInput<double>("charge_per_second", charge_rate_);
  if (charge_rate_ <= 0.0) {
    throw BT::RuntimeError("ChargeWait: charge_per_second must be > 0");
  }

  last_tick_ns_ = node_->now().nanoseconds();
  has_last_tick_ = true;
  announced_start_ = true;

  RCLCPP_INFO(
    node_->get_logger(),
    "[充电等待] 到达充电点，开始充电，当前电量 %.1f%%，充电速度 %.1f%%/s",
    battery_percent(battery), battery_percent(charge_rate_));

  if (battery >= 1.0 - 1e-9) {
    RCLCPP_INFO(node_->get_logger(), "[充电等待] 电量已满 (100.0%%)");
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ChargeWait::onRunning()
{
  double battery = 0.0;
  if (!getInput<double>("battery", battery)) {
    throw BT::RuntimeError("ChargeWait: missing input port [battery]");
  }

  const double dt = elapsed_seconds(node_, last_tick_ns_, has_last_tick_);
  battery = std::clamp(battery + charge_rate_ * dt, 0.0, 1.0);
  setOutput<double>("battery", battery);

  if (battery >= 1.0 - 1e-9) {
    RCLCPP_INFO(
      node_->get_logger(),
      "[充电等待] 充电完成，电量 100.0%%，继续巡逻");
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

void ChargeWait::onHalted()
{
  if (announced_start_) {
    RCLCPP_WARN(node_->get_logger(), "[充电等待] 充电过程被中止");
    announced_start_ = false;
  }
  has_last_tick_ = false;
}

}  // namespace patrol_bt
