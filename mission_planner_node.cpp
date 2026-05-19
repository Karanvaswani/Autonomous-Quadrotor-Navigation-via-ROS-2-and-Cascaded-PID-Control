// mission_planner_node.cpp
// ========================
// ROS 2 Mission Planner Node — Waypoint sequencer + state machine
//
// Subscriptions:
//   /odom  (nav_msgs/Odometry) — drone position feedback
//
// Publications:
//   /waypoint_setpoint  (geometry_msgs/PoseStamped) — active target
//   /mission_state      (std_msgs/String)            — FSM state string
//
// Services:
//   /mission_cmd  (drone_interfaces/srv/MissionControl)
//     commands: "START" | "RETURN" | "EMERGENCY"
//
// Author : Karan Kumar
// Email  : karanvaswani16@gmail.com

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/string.hpp"
#include "drone_navigation/state_machine.hpp"

using namespace std::chrono_literals;
using drone_navigation::MissionStateMachine;
using drone_navigation::MissionState;
using drone_navigation::Waypoint;

class MissionPlannerNode : public rclcpp::Node {
public:
  MissionPlannerNode() : Node("mission_planner") {

    // ── Load waypoints from parameters ────────────────────────────
    this->declare_parameter("takeoff_altitude", 10.0);
    this->declare_parameter("waypoints.x", std::vector<double>{5, 5, 0, 0});
    this->declare_parameter("waypoints.y", std::vector<double>{0, 5, 5, 0});
    this->declare_parameter("waypoints.z", std::vector<double>{10,10,10,10});
    this->declare_parameter("waypoints.hold", std::vector<double>{3, 3, 3, 3});
    this->declare_parameter("waypoints.radius", 0.5);

    double alt    = this->get_parameter("takeoff_altitude").as_double();
    auto xs       = this->get_parameter("waypoints.x").as_double_array();
    auto ys       = this->get_parameter("waypoints.y").as_double_array();
    auto zs       = this->get_parameter("waypoints.z").as_double_array();
    auto holds    = this->get_parameter("waypoints.hold").as_double_array();
    double radius = this->get_parameter("waypoints.radius").as_double();

    std::vector<Waypoint> wps;
    for (size_t i = 0; i < xs.size(); ++i)
      wps.push_back({xs[i], ys[i], zs[i], holds[i], radius});

    fsm_ = std::make_unique<MissionStateMachine>(wps, alt);

    // Register state transition logging callback
    fsm_->setOnTransition([this](MissionState from, MissionState to) {
      RCLCPP_INFO(this->get_logger(), "[FSM] %s → %s",
        drone_navigation::stateToString(from).c_str(),
        drone_navigation::stateToString(to).c_str());
    });

    // ── Subscriptions ─────────────────────────────────────────────
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS(),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        drone_x_ = msg->pose.pose.position.x;
        drone_y_ = msg->pose.pose.position.y;
        drone_z_ = msg->pose.pose.position.z;
      });

    // ── Publishers ────────────────────────────────────────────────
    wp_pub_    = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/waypoint_setpoint", 10);
    state_pub_ = this->create_publisher<std_msgs::msg::String>(
      "/mission_state", 10);

    // ── Mission update timer: 20 Hz ───────────────────────────────
    timer_ = this->create_wall_timer(
      50ms, std::bind(&MissionPlannerNode::missionLoop, this));

    RCLCPP_INFO(this->get_logger(),
      "MissionPlanner ready. %d waypoints loaded. "
      "Call /mission_cmd with 'START' to begin.", fsm_->wpCount());
  }

private:
  std::unique_ptr<MissionStateMachine> fsm_;
  double drone_x_ = 0, drone_y_ = 0, drone_z_ = 0;
  static constexpr double DT = 0.05;   // 20 Hz

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr         odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr    wp_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr              state_pub_;
  rclcpp::TimerBase::SharedPtr                                     timer_;

  void missionLoop() {
    // Tick the state machine
    Waypoint target = fsm_->update(drone_x_, drone_y_, drone_z_, DT);

    // Publish current waypoint setpoint
    geometry_msgs::msg::PoseStamped sp;
    sp.header.stamp    = this->now();
    sp.header.frame_id = "map";
    sp.pose.position.x = target.x;
    sp.pose.position.y = target.y;
    sp.pose.position.z = target.z;
    wp_pub_->publish(sp);

    // Publish state string
    std_msgs::msg::String state_msg;
    state_msg.data = drone_navigation::stateToString(fsm_->state()) +
                     " [WP " + std::to_string(fsm_->wpIndex()) +
                     "/" + std::to_string(fsm_->wpCount()) + "]";
    state_pub_->publish(state_msg);
  }
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
