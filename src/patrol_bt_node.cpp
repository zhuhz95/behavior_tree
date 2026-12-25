// Copyright 2026. Patrol behavior-tree homework.
//
// patrol_bt_node: a small BehaviorTree.CPP v3 executor dedicated to the patrol
// mission.  It loads patrol_tree.xml, registers the official Nav2 BT action
// nodes as plugins and ticks the tree with a timer.
//
// Tree (see behavior_trees/patrol_tree.xml):
//
//   Repeat(-1)
//   └─ ReactiveSequence
//      ├─ SimulateBattery                 (custom, drains battery while moving)
//      └─ WhileDoElse                     (reactive state machine)
//         ├─ Fallback
//         │  ├─ LowBattery                (custom, battery < threshold)
//         │  └─ Inverter(IsState PATROL)  (custom, keep charging if not PATROL)
//         ├─ Charge branch:
//         │    WriteState GO_CHARGE -> NavigateToPose(charger)
//         │    -> WriteState CHARGING -> ChargeWait -> WriteState PATROL
//         └─ Patrol branch:
//              NavigateThroughPoses(P1 -> P2 -> P3)
//
// WhileDoElse re-evaluates its condition on every tick and halts the running
// branch when the condition flips.  Therefore a low battery condition cancels
// an in-flight NavigateThroughPoses goal immediately, instead of being checked
// only after the patrol goal has finished.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_through_poses.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "patrol_bt/bt_nodes.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{

geometry_msgs::msg::PoseStamped make_pose(
  const rclcpp::Node::SharedPtr & node,
  const std::string & frame_id,
  double x, double y, double yaw)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = frame_id;
  pose.header.stamp = node->now();
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.position.z = 0.0;
  pose.pose.orientation.x = 0.0;
  pose.pose.orientation.y = 0.0;
  pose.pose.orientation.z = std::sin(yaw * 0.5);
  pose.pose.orientation.w = std::cos(yaw * 0.5);
  return pose;
}

double to_percent(double battery)
{
  return std::round(battery * 1000.0) / 10.0;
}

}  // namespace

class PatrolBtRunner
{
public:
  explicit PatrolBtRunner(const rclcpp::Node::SharedPtr & node)
  : node_(node)
  {
    load_parameters();
    create_publishers();
    register_bt_nodes();
    create_probe_clients();

    const auto tick_period = std::chrono::milliseconds(tick_period_ms_);
    tick_timer_ = node_->create_wall_timer(tick_period, [this]() {on_tick();});
    bootstrap_timer_ = node_->create_wall_timer(
      std::chrono::milliseconds(500), [this]() {try_load_tree();});

    RCLCPP_INFO(
      node_->get_logger(),
      "patrol_bt 已启动: %zu 个巡逻点, 低电量阈值 %.1f%%, 初始电量 %.1f%%, "
      "耗电 %.2f%%/s(移动时), 充电 %.1f%%/s, 树加载周期 %ld ms",
      patrol_poses_.size(), low_battery_threshold_ * 100.0, initial_battery_ * 100.0,
      drain_per_second_ * 100.0, charge_per_second_ * 100.0,
      static_cast<long>(tick_period_ms_));
  }

  ~PatrolBtRunner()
  {
    if (bootstrap_timer_) {
      bootstrap_timer_->cancel();
    }
    if (tick_timer_) {
      tick_timer_->cancel();
    }
  }

private:
  // ---------------------------------------------------------------------
  // parameters
  // ---------------------------------------------------------------------
  void load_parameters()
  {
    bt_xml_ = node_->declare_parameter<std::string>("bt_xml", "");
    tick_period_ms_ = node_->declare_parameter<int64_t>("tick_period_ms", 50);
    frame_id_ = node_->declare_parameter<std::string>("frame_id", "map");
    odom_topic_ = node_->declare_parameter<std::string>("odom_topic", "odom");
    low_battery_threshold_ =
      node_->declare_parameter<double>("low_battery_threshold", 0.3);
    initial_battery_ = node_->declare_parameter<double>("initial_battery", 1.0);
    drain_per_second_ = node_->declare_parameter<double>("drain_per_second", 0.005);
    charge_per_second_ = node_->declare_parameter<double>("charge_per_second", 0.2);

    // Flat array of triples [x, y, yaw, x, y, yaw, ...].  The map used by the
    // course demo is 20 m x 14 m (maps/my_map.yaml, 0.05 m/pixel).
    patrol_flat_ = node_->declare_parameter<std::vector<double>>(
      "patrol_poses",
      {8.0, 5.0, -0.3029,
        18.0, 2.5, 2.3800,
        8.0, 12.0, -1.5708});
    charge_flat_ = node_->declare_parameter<std::vector<double>>(
      "charge_pose", {7.0, 2.0, 0.0});

    if (tick_period_ms_ <= 0) {
      throw std::runtime_error("tick_period_ms must be > 0");
    }
    if (patrol_flat_.empty() || patrol_flat_.size() % 3 != 0) {
      throw std::runtime_error(
              "patrol_poses must be a flat array [x, y, yaw, ...] with 3 values per pose");
    }
    if (charge_flat_.size() != 3) {
      throw std::runtime_error("charge_pose must be [x, y, yaw]");
    }
    if (patrol_flat_.size() < 9) {
      throw std::runtime_error("patrol_poses needs at least 3 waypoints (9 numbers)");
    }
    if (frame_id_.empty()) {
      throw std::runtime_error("frame_id must not be empty");
    }
    if (drain_per_second_ < 0.0) {
      throw std::runtime_error("drain_per_second must be >= 0");
    }
    if (charge_per_second_ <= 0.0) {
      throw std::runtime_error("charge_per_second must be > 0");
    }
    if (low_battery_threshold_ <= 0.0 || low_battery_threshold_ >= 1.0) {
      throw std::runtime_error("low_battery_threshold must be in (0, 1)");
    }
    if (initial_battery_ < 0.0 || initial_battery_ > 1.0) {
      throw std::runtime_error("initial_battery must be in [0, 1]");
    }

    const size_t waypoint_count = patrol_flat_.size() / 3;
    patrol_poses_.reserve(waypoint_count);
    for (size_t i = 0; i < waypoint_count; ++i) {
      patrol_poses_.push_back(
        make_pose(
          node_, frame_id_,
          patrol_flat_[3 * i], patrol_flat_[3 * i + 1], patrol_flat_[3 * i + 2]));
    }
    charge_pose_ = make_pose(
      node_, frame_id_, charge_flat_[0], charge_flat_[1], charge_flat_[2]);
  }

  void create_publishers()
  {
    battery_pub_ = node_->create_publisher<std_msgs::msg::Float32>("patrol/battery", 10);
    state_pub_ = node_->create_publisher<std_msgs::msg::String>("patrol/state", 10);
  }

  // ---------------------------------------------------------------------
  // BehaviorTree factory setup
  // ---------------------------------------------------------------------
  void register_bt_nodes()
  {
    // Custom nodes written for this assignment.
    factory_.registerNodeType<patrol_bt::SimulateBattery>("SimulateBattery");
    factory_.registerNodeType<patrol_bt::LowBattery>("LowBattery");
    factory_.registerNodeType<patrol_bt::IsState>("IsState");
    factory_.registerNodeType<patrol_bt::WriteState>("WriteState");
    factory_.registerNodeType<patrol_bt::RotatePatrolWindow>("RotatePatrolWindow");
    factory_.registerNodeType<patrol_bt::ChargeWait>("ChargeWait");

    // Official Nav2 BT nodes.  They are not compiled into this package; they
    // are loaded from the libraries shipped with ros-humble-navigation2.
    const std::string nav2_prefix =
      ament_index_cpp::get_package_prefix("nav2_behavior_tree");
    try {
      factory_.registerFromPlugin(
        nav2_prefix + "/lib/libnav2_navigate_to_pose_action_bt_node.so");
      factory_.registerFromPlugin(
        nav2_prefix + "/lib/libnav2_navigate_through_poses_action_bt_node.so");
    } catch (const std::exception & e) {
      throw std::runtime_error(
              std::string("无法加载 Nav2 行为树插件 (请安装 ros-humble-navigation2): ") +
              e.what());
    }
  }

  void create_probe_clients()
  {
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using NavigateThroughPoses = nav2_msgs::action::NavigateThroughPoses;
    pose_client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");
    through_client_ =
      rclcpp_action::create_client<NavigateThroughPoses>(node_, "navigate_through_poses");
  }

  void try_load_tree()
  {
    if (tree_) {
      return;
    }

    const bool servers_ready =
      pose_client_->action_server_is_ready() && through_client_->action_server_is_ready();
    if (!servers_ready) {
      servers_ready_since_.reset();
      if (!warned_waiting_) {
        RCLCPP_INFO(
          node_->get_logger(),
          "等待 Nav2 action server [navigate_to_pose] 与 [navigate_through_poses] ...");
        warned_waiting_ = true;
      }
      return;
    }

    // Give the lifecycle manager a moment to finish activating bt_navigator
    // after its action servers have appeared.
    const auto now = std::chrono::steady_clock::now();
    if (!servers_ready_since_) {
      servers_ready_since_ = now;
      return;
    }
    if (now - *servers_ready_since_ < std::chrono::milliseconds(1500)) {
      return;
    }

    try {
      load_tree();
      bootstrap_timer_->cancel();
      warned_waiting_ = false;
      servers_ready_since_.reset();
    } catch (const std::exception & e) {
      servers_ready_since_ = now;
      RCLCPP_ERROR(
        node_->get_logger(),
        "创建行为树失败，1.5 秒后重试: %s", e.what());
    }
  }

  void load_tree()
  {
    std::string tree_file = bt_xml_;
    if (tree_file.empty()) {
      tree_file =
        ament_index_cpp::get_package_share_directory("patrol_bt") +
        "/behavior_trees/patrol_tree.xml";
    }

    auto blackboard = BT::Blackboard::create();
    // Nav2 BtActionNode requires these entries.
    blackboard->set("node", node_);
    blackboard->set("bt_loop_duration", std::chrono::milliseconds(10));
    blackboard->set("server_timeout", std::chrono::milliseconds(5000));
    blackboard->set("wait_for_service_timeout", std::chrono::milliseconds(3000));
    // Mission state, all on the blackboard (no global variables).
    blackboard->set("battery", initial_battery_);
    blackboard->set("patrol_state", std::string("PATROL"));
    blackboard->set("low_battery_threshold", low_battery_threshold_);
    blackboard->set("drain_per_second", drain_per_second_);
    blackboard->set("charge_per_second", charge_per_second_);
    blackboard->set("odom_topic", odom_topic_);
    // Sliding NavigateThroughPoses window.  Nav2's controller goal checker
    // only checks the last pose of the path, so a through-poses goal must not
    // end at the robot's current pose and must not revisit its final pose
    // earlier in the same action.  For N=3 patrol points each action therefore
    // navigates through N-1=2 points; RotatePatrolWindow advances
    //   window [P1,P2] -> cycle [P3,P1,P2] -> window [P3,P1]
    //   -> cycle [P2,P3,P1] -> window [P2,P3] -> ...
    // The robot's visited sequence is still P1 -> P2 -> P3 -> P1 -> ...
    auto patrol_cycle = patrol_poses_;
    std::vector<geometry_msgs::msg::PoseStamped> patrol_window(
      patrol_cycle.begin(), patrol_cycle.end() - 1);
    blackboard->set("patrol_cycle", patrol_cycle);
    blackboard->set("patrol_poses", patrol_window);
    blackboard->set("charge_pose", charge_pose_);

    // Optional behavior_tree port of NavigateThroughPoses.  The "plan-first"
    // inner tree avoids Nav2 reporting an immediate success when a patrol
    // cycle is restarted from the previous cycle's final pose (P3).
    blackboard->set(
      "through_bt_xml",
      ament_index_cpp::get_package_share_directory("patrol_bt") +
      "/behavior_trees/navigate_through_poses_plan_first.xml");

    blackboard_ = blackboard;
    tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromFile(tree_file, blackboard));
    last_battery_log_wall_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(
      node_->get_logger(),
      "行为树加载成功: %s (%zu 个节点), 开始巡航",
      tree_file.c_str(), tree_->nodes.size());
    for (size_t i = 0; i < patrol_poses_.size(); ++i) {
      RCLCPP_INFO(
        node_->get_logger(),
        "  巡逻点 %zu: (%.2f, %.2f), yaw=%.2f rad",
        i + 1, patrol_poses_[i].pose.position.x, patrol_poses_[i].pose.position.y,
        patrol_flat_[3 * i + 2]);
    }
    RCLCPP_INFO(
      node_->get_logger(),
      "  充电点: (%.2f, %.2f), yaw=%.2f rad",
      charge_pose_.pose.position.x, charge_pose_.pose.position.y, charge_flat_[2]);
  }

  // ---------------------------------------------------------------------
  // ticking / telemetry
  // ---------------------------------------------------------------------
  void on_tick()
  {
    if (!tree_) {
      return;
    }

    BT::NodeStatus status = BT::NodeStatus::IDLE;
    try {
      status = tree_->tickRoot();
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000,
        "行为树 tick 抛出异常（下一 tick 会继续）: %s", e.what());
      return;
    }

    if (status == BT::NodeStatus::FAILURE) {
      // With <Repeat num_cycles="-1"> the root only fails if a branch failed.
      // Keep ticking: Repeat re-enters the child on the next tick.
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000,
        "行为树返回 FAILURE（导航失败或配置错误），继续重试");
    }

    publish_status();

    const auto now = std::chrono::steady_clock::now();
    if (now - last_battery_log_wall_ >= std::chrono::seconds(5)) {
      last_battery_log_wall_ = now;
      try {
        const double battery = blackboard_->get<double>("battery");
        const std::string state = blackboard_->get<std::string>(patrol_bt::kStateKey);
        RCLCPP_INFO(
          node_->get_logger(),
          "当前状态: %s, 电量: %.1f%%",
          state.c_str(), to_percent(battery));
      } catch (const std::exception & e) {
        RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 5000,
          "读取黑板失败: %s", e.what());
      }
    }
  }

  void publish_status()
  {
    std_msgs::msg::Float32 battery_msg;
    battery_msg.data = static_cast<float>(blackboard_->get<double>("battery"));
    battery_pub_->publish(battery_msg);

    std_msgs::msg::String state_msg;
    state_msg.data = blackboard_->get<std::string>(patrol_bt::kStateKey);
    state_pub_->publish(state_msg);
  }

  // ---------------------------------------------------------------------
  // members (factory_ MUST outlive tree_)
  // ---------------------------------------------------------------------
  rclcpp::Node::SharedPtr node_;

  std::string bt_xml_;
  int64_t tick_period_ms_{50};
  std::string frame_id_;
  std::string odom_topic_;
  double low_battery_threshold_{0.3};
  double initial_battery_{1.0};
  double drain_per_second_{0.005};
  double charge_per_second_{0.2};
  std::vector<double> patrol_flat_;
  std::vector<double> charge_flat_;
  std::vector<geometry_msgs::msg::PoseStamped> patrol_poses_;
  geometry_msgs::msg::PoseStamped charge_pose_;

  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr blackboard_;
  std::unique_ptr<BT::Tree> tree_;

  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr pose_client_;
  rclcpp_action::Client<nav2_msgs::action::NavigateThroughPoses>::SharedPtr through_client_;

  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr battery_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;

  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr bootstrap_timer_;

  std::optional<std::chrono::steady_clock::time_point> servers_ready_since_;
  bool warned_waiting_{false};
  std::chrono::steady_clock::time_point last_battery_log_wall_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("patrol_bt");
  try {
    auto runner = std::make_shared<PatrolBtRunner>(node);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "patrol_bt 启动失败: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
}
