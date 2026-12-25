// Copyright 2026. Patrol behavior-tree homework.
//
// Custom BehaviorTree.CPP v3 leaf nodes used by patrol_tree.xml.
// All mission state lives in the tree blackboard (no global variables):
//
//   battery                            double, 0.0..1.0
//   patrol_state                       std::string: PATROL / GO_CHARGE / CHARGING
//   low_battery_threshold              double
//   drain_per_second                   double
//   charge_per_second                  double
//   odom_topic                         std::string
//   patrol_poses                       std::vector<geometry_msgs::msg::PoseStamped>
//   charge_pose                        geometry_msgs::msg::PoseStamped
//   node                               rclcpp::Node::SharedPtr (Nav2 BT nodes need it)

#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/condition_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace patrol_bt
{

/// Blackboard key of the finite-state machine, see README.
inline constexpr const char * kStateKey = "patrol_state";

/// Simulates a battery that drains while the robot is moving.
///
/// The node subscribes to odometry and only subtracts charge when the measured
/// linear/angular velocity is non-zero.  It is a synchronous node returning
/// SUCCESS so that it can be the first child of the root ReactiveSequence and
/// therefore runs on every tick, even while a navigation action is RUNNING.
class SimulateBattery : public BT::SyncActionNode
{
public:
  SimulateBattery(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  std::mutex odom_mutex_;
  double linear_velocity_{0.0};
  double angular_velocity_{0.0};
  std::chrono::steady_clock::time_point last_odom_wall_time_{};
  bool has_odom_{false};

  int64_t last_tick_ns_{0};
  bool has_last_tick_{false};

  // Motion thresholds (m/s and rad/s) below which the robot is considered still.
  static constexpr double kLinearThreshold = 0.02;
  static constexpr double kAngularThreshold = 0.05;
};

/// SUCCESS while battery < low_battery_threshold, FAILURE otherwise.
class LowBattery : public BT::ConditionNode
{
public:
  LowBattery(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  rclcpp::Node::SharedPtr node_;
  bool was_low_{false};
};

/// SUCCESS if the current state equals the expected string.
class IsState : public BT::ConditionNode
{
public:
  IsState(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

/// Writes a new state string into the blackboard key "patrol_state".
class WriteState : public BT::SyncActionNode
{
public:
  WriteState(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  rclcpp::Node::SharedPtr node_;
};

/// Advances the sliding NavigateThroughPoses window after one window completes.
///
/// For N patrol points the blackboard holds:
///     patrol_cycle = [P1, P2, ..., PN]        (the cyclic order)
///     patrol_poses = first N-1 points of it   (the current goals)
///
/// Why not send all N points every time?  Nav2's controller goal checker only
/// tests the final pose of the path.  If the goal list ends at the pose where
/// the robot already stands (the last point of the previous cycle), the new
/// action succeeds immediately; if the goal list is a closed loop [P1,P2,P3,P1],
/// the robot passes P1 at the beginning and the checker also fires early.
/// Therefore each action uses an open window of N-1 points and the window is
/// advanced by N-1 positions of the cycle after completion:
///     [P1,P2] -> [P3,P1] -> [P2,P3] -> [P1,P2] ...
/// The visited sequence is still P1 -> P2 -> P3 -> P1 -> P2 -> P3 -> ...
class RotatePatrolWindow : public BT::SyncActionNode
{
public:
  RotatePatrolWindow(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  rclcpp::Node::SharedPtr node_;
};

/// Blocks (returns RUNNING) until the battery is charged back to 100 %.
///
/// Charging is simulated: the node raises the blackboard battery value at
/// charge_per_second per simulated second.  onStart/onRunning/onHalted make it
/// a stateful action so the tree keeps ticking while it is waiting.
class ChargeWait : public BT::StatefulActionNode
{
public:
  ChargeWait(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  rclcpp::Node::SharedPtr node_;
  int64_t last_tick_ns_{0};
  bool has_last_tick_{false};
  double charge_rate_{0.2};
  bool announced_start_{false};
};

}  // namespace patrol_bt
