// drone_controller_node.cpp
// =========================
// ROS 2 Cascaded PID Flight Controller Node
//
// Subscriptions:
//   /drone_state        (drone_interfaces/msg/DroneState)  — from state estimator
//   /waypoint_setpoint  (geometry_msgs/msg/PoseStamped)    — from mission planner
//
// Publications:
//   /motor_commands     (drone_interfaces/msg/MotorCommand) — to Gazebo
//   /controller_debug   (geometry_msgs/msg/Vector3)         — PID errors (rqt_plot)
//
// Architecture: Outer loop (position→velocity, 50Hz)
//               Inner loop (attitude+rate, 500Hz)
//
// Author : Karan Kumar
// Email  : karanvaswani16@gmail.com

#include <chrono>
#include <memory>
#include <string>
#include <array>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "drone_controller/pid.hpp"

using namespace std::chrono_literals;
using drone_controller::PID;
using drone_controller::PIDConfig;

// ── Motor mixing helper ────────────────────────────────────────────────────────
struct MotorOutputs {
  double m1, m2, m3, m4;   // [0.0, 1.0] normalised PWM
};

MotorOutputs motorMixing(double throttle, double roll,
                          double pitch,   double yaw) {
  MotorOutputs out;
  out.m1 = std::clamp(throttle - roll + pitch - yaw, 0.0, 1.0);
  out.m2 = std::clamp(throttle + roll + pitch + yaw, 0.0, 1.0);
  out.m3 = std::clamp(throttle + roll - pitch - yaw, 0.0, 1.0);
  out.m4 = std::clamp(throttle - roll - pitch + yaw, 0.0, 1.0);
  return out;
}

// ── Controller node ────────────────────────────────────────────────────────────
class DroneControllerNode : public rclcpp::Node {
public:
  DroneControllerNode() : Node("drone_controller") {

    // ── Declare & load PID parameters ────────────────────────────
    this->declare_parameter("roll.kp",  4.5);
    this->declare_parameter("roll.ki",  0.05);
    this->declare_parameter("roll.kd",  0.08);
    this->declare_parameter("pitch.kp", 4.5);
    this->declare_parameter("pitch.ki", 0.05);
    this->declare_parameter("pitch.kd", 0.08);
    this->declare_parameter("yaw.kp",   3.0);
    this->declare_parameter("yaw.ki",   0.02);
    this->declare_parameter("yaw.kd",   0.05);
    this->declare_parameter("alt.kp",   6.0);
    this->declare_parameter("alt.ki",   0.1);
    this->declare_parameter("alt.kd",   1.2);
    this->declare_parameter("pos_xy.kp",3.5);
    this->declare_parameter("pos_xy.ki",0.05);
    this->declare_parameter("pos_xy.kd",0.4);
    this->declare_parameter("hover_throttle", 0.52);

    buildControllers();

    // ── Subscriptions ─────────────────────────────────────────────
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS(),
      std::bind(&DroneControllerNode::odomCallback, this, std::placeholders::_1));

    setpoint_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/waypoint_setpoint", 10,
      std::bind(&DroneControllerNode::setpointCallback, this, std::placeholders::_1));

    // ── Publishers ────────────────────────────────────────────────
    // Publishes individual motor throttle commands as Vector3 pairs
    motor_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(
      "/motor_commands", 10);

    debug_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(
      "/controller_debug", 10);

    // ── Timer: inner loop 500 Hz ──────────────────────────────────
    inner_timer_ = this->create_wall_timer(
      2ms, std::bind(&DroneControllerNode::innerLoop, this));

    // ── Timer: outer loop 50 Hz ───────────────────────────────────
    outer_timer_ = this->create_wall_timer(
      20ms, std::bind(&DroneControllerNode::outerLoop, this));

    RCLCPP_INFO(this->get_logger(),
      "DroneController node started. Inner: 500Hz | Outer: 50Hz");
  }

private:
  // ── PIDs ────────────────────────────────────────────────────────
  std::unique_ptr<PID> pid_roll_, pid_pitch_, pid_yaw_;
  std::unique_ptr<PID> pid_alt_;
  std::unique_ptr<PID> pid_x_, pid_y_;

  // ── State ────────────────────────────────────────────────────────
  double roll_ = 0, pitch_ = 0, yaw_ = 0;
  double roll_rate_ = 0, pitch_rate_ = 0, yaw_rate_ = 0;
  double x_ = 0, y_ = 0, z_ = 0;
  double vx_ = 0, vy_ = 0, vz_ = 0;

  // ── Setpoints ────────────────────────────────────────────────────
  double sp_x_ = 0, sp_y_ = 0, sp_z_ = 2.0;
  double sp_yaw_ = 0;
  double sp_roll_ = 0, sp_pitch_ = 0;    // set by outer loop

  double hover_throttle_ = 0.52;
  bool   armed_ = true;

  // ── ROS interfaces ───────────────────────────────────────────────
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr        odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr setpoint_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr        motor_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr        debug_pub_;
  rclcpp::TimerBase::SharedPtr inner_timer_, outer_timer_;

  void buildControllers() {
    hover_throttle_ = this->get_parameter("hover_throttle").as_double();

    auto makePID = [&](const std::string& ns,
                       double dt, double omin, double omax) {
      PIDConfig cfg;
      cfg.kp      = this->get_parameter(ns + ".kp").as_double();
      cfg.ki      = this->get_parameter(ns + ".ki").as_double();
      cfg.kd      = this->get_parameter(ns + ".kd").as_double();
      cfg.dt      = dt;
      cfg.out_min = omin;
      cfg.out_max = omax;
      return std::make_unique<PID>(cfg);
    };

    pid_roll_  = makePID("roll",   0.002, -0.3, 0.3);
    pid_pitch_ = makePID("pitch",  0.002, -0.3, 0.3);
    pid_yaw_   = makePID("yaw",    0.002, -0.2, 0.2);
    pid_alt_   = makePID("alt",    0.020, -0.3, 0.3);
    pid_x_     = makePID("pos_xy", 0.020, -20.0, 20.0);   // desired angle [deg]
    pid_y_     = makePID("pos_xy", 0.020, -20.0, 20.0);
  }

  // ── Callbacks ────────────────────────────────────────────────────
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    x_ = msg->pose.pose.position.x;
    y_ = msg->pose.pose.position.y;
    z_ = msg->pose.pose.position.z;
    vx_ = msg->twist.twist.linear.x;
    vy_ = msg->twist.twist.linear.y;
    vz_ = msg->twist.twist.linear.z;

    // Convert quaternion → Euler (simplified for small angles)
    const auto& q = msg->pose.pose.orientation;
    roll_  = std::atan2(2*(q.w*q.x + q.y*q.z), 1-2*(q.x*q.x + q.y*q.y));
    pitch_ = std::asin(2*(q.w*q.y - q.z*q.x));
    yaw_   = std::atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z));
    roll_  = roll_  * 180.0 / M_PI;
    pitch_ = pitch_ * 180.0 / M_PI;
    yaw_   = yaw_   * 180.0 / M_PI;

    roll_rate_  = msg->twist.twist.angular.x * 180.0 / M_PI;
    pitch_rate_ = msg->twist.twist.angular.y * 180.0 / M_PI;
    yaw_rate_   = msg->twist.twist.angular.z * 180.0 / M_PI;
  }

  void setpointCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    sp_x_ = msg->pose.position.x;
    sp_y_ = msg->pose.position.y;
    sp_z_ = msg->pose.position.z;
    RCLCPP_INFO(this->get_logger(),
      "New waypoint: (%.2f, %.2f, %.2f)", sp_x_, sp_y_, sp_z_);
  }

  // ── Outer loop: position → attitude setpoints (50 Hz) ────────────
  void outerLoop() {
    if (!armed_) return;
    sp_pitch_ = pid_x_->compute(sp_x_, x_);   // +pitch → forward
    sp_roll_  = pid_y_->compute(sp_y_, y_);   // +roll  → right (NED)
    sp_roll_  = -sp_roll_;                     // sign convention
  }

  // ── Inner loop: attitude control + motor mixing (500 Hz) ─────────
  void innerLoop() {
    if (!armed_) return;

    // Altitude PID → throttle correction
    const double throttle_corr = pid_alt_->compute(sp_z_, z_);
    const double throttle = hover_throttle_ + throttle_corr;

    // Attitude PIDs
    const double roll_cmd  = pid_roll_->compute(sp_roll_,  roll_);
    const double pitch_cmd = pid_pitch_->compute(sp_pitch_, pitch_);
    const double yaw_cmd   = pid_yaw_->compute(sp_yaw_,   yaw_);

    // Motor mixing
    const auto motors = motorMixing(throttle, roll_cmd, pitch_cmd, yaw_cmd);

    // Publish motor commands (packed into Vector3 pair for simplicity)
    geometry_msgs::msg::Vector3 mc;
    mc.x = motors.m1;
    mc.y = motors.m2;
    mc.z = motors.m3;
    motor_pub_->publish(mc);

    // Debug: publish attitude errors for rqt_plot
    geometry_msgs::msg::Vector3 dbg;
    dbg.x = sp_roll_  - roll_;
    dbg.y = sp_pitch_ - pitch_;
    dbg.z = sp_z_     - z_;
    debug_pub_->publish(dbg);
  }
};

// ── main ──────────────────────────────────────────────────────────────────────
int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DroneControllerNode>());
  rclcpp::shutdown();
  return 0;
}
