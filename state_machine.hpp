// state_machine.hpp
// =================
// Finite State Machine for autonomous drone mission execution.
//
// States:
//   IDLE        → waiting for mission start command
//   ARMING      → pre-flight checks, motor spin-up
//   TAKEOFF     → climb to mission altitude
//   NAVIGATING  → fly through waypoint list
//   HOLDING     → loiter at current waypoint
//   RETURNING   → fly back to home position
//   LANDING     → descend and disarm
//   EMERGENCY   → cut motors (obstacle / failsafe)
//
// Author : Karan Kumar
// Email  : karanvaswani16@gmail.com

#pragma once

#include <string>
#include <vector>
#include <functional>
#include <array>

namespace drone_navigation {

// ── Waypoint ──────────────────────────────────────────────────────────────────
struct Waypoint {
  double x, y, z;          // metres (ENU frame)
  double hold_time_s;       // seconds to loiter after arrival
  double acceptance_radius; // metres — "arrived" threshold
};

// ── Mission states ────────────────────────────────────────────────────────────
enum class MissionState {
  IDLE,
  ARMING,
  TAKEOFF,
  NAVIGATING,
  HOLDING,
  RETURNING,
  LANDING,
  EMERGENCY,
};

inline std::string stateToString(MissionState s) {
  switch (s) {
    case MissionState::IDLE:        return "IDLE";
    case MissionState::ARMING:      return "ARMING";
    case MissionState::TAKEOFF:     return "TAKEOFF";
    case MissionState::NAVIGATING:  return "NAVIGATING";
    case MissionState::HOLDING:     return "HOLDING";
    case MissionState::RETURNING:   return "RETURNING";
    case MissionState::LANDING:     return "LANDING";
    case MissionState::EMERGENCY:   return "EMERGENCY";
    default:                        return "UNKNOWN";
  }
}

// ── State machine ─────────────────────────────────────────────────────────────
class MissionStateMachine {
public:
  using StateCallback = std::function<void(MissionState, MissionState)>;

  explicit MissionStateMachine(std::vector<Waypoint> waypoints,
                                double takeoff_alt = 10.0)
    : waypoints_(std::move(waypoints)),
      takeoff_alt_(takeoff_alt),
      current_state_(MissionState::IDLE),
      wp_index_(0)
  {}

  // ── Transition ────────────────────────────────────────────────────
  bool transition(MissionState next) {
    if (!isTransitionValid(current_state_, next)) return false;
    if (on_transition_) on_transition_(current_state_, next);
    current_state_ = next;
    return true;
  }

  // ── Update (call at mission planner loop rate) ────────────────────
  /**
   * @param  drone_x, drone_y, drone_z  current position [m]
   * @param  dt                          loop period [s]
   * @return current waypoint to send as setpoint
   */
  Waypoint update(double drone_x, double drone_y, double drone_z, double dt) {
    switch (current_state_) {

      case MissionState::ARMING:
        arm_timer_ += dt;
        if (arm_timer_ > 2.0) {       // 2s arming delay
          arm_timer_ = 0.0;
          transition(MissionState::TAKEOFF);
        }
        return {0, 0, 0, 0, 0.5};

      case MissionState::TAKEOFF: {
        Waypoint home_up{0, 0, takeoff_alt_, 0, 0.5};
        if (std::abs(drone_z - takeoff_alt_) < 0.5) {
          transition(MissionState::NAVIGATING);
        }
        return home_up;
      }

      case MissionState::NAVIGATING: {
        const auto& wp = waypoints_[wp_index_];
        double dx = drone_x - wp.x;
        double dy = drone_y - wp.y;
        double dz = drone_z - wp.z;
        double dist = std::sqrt(dx*dx + dy*dy + dz*dz);
        if (dist < wp.acceptance_radius) {
          if (wp.hold_time_s > 0) {
            hold_timer_ = 0.0;
            transition(MissionState::HOLDING);
          } else {
            advanceWaypoint();
          }
        }
        return wp;
      }

      case MissionState::HOLDING: {
        hold_timer_ += dt;
        if (hold_timer_ >= waypoints_[wp_index_].hold_time_s) {
          hold_timer_ = 0.0;
          advanceWaypoint();
          transition(MissionState::NAVIGATING);
        }
        return waypoints_[wp_index_];
      }

      case MissionState::RETURNING:
        if (drone_x*drone_x + drone_y*drone_y < 1.0) {
          transition(MissionState::LANDING);
        }
        return {0, 0, takeoff_alt_, 0, 1.0};

      case MissionState::LANDING: {
        Waypoint land{0, 0, 0, 0, 0.3};
        if (drone_z < 0.15) {
          transition(MissionState::IDLE);
        }
        return land;
      }

      default:
        return {0, 0, 0, 0, 0};
    }
  }

  void setOnTransition(StateCallback cb) { on_transition_ = cb; }

  MissionState state()   const { return current_state_; }
  int          wpIndex() const { return wp_index_; }
  int          wpCount() const { return static_cast<int>(waypoints_.size()); }

  void triggerEmergency() { transition(MissionState::EMERGENCY); }
  void startMission()     { transition(MissionState::ARMING); }
  void returnHome()       { transition(MissionState::RETURNING); }

private:
  std::vector<Waypoint>  waypoints_;
  double                 takeoff_alt_;
  MissionState           current_state_;
  int                    wp_index_;
  double                 hold_timer_ = 0.0;
  double                 arm_timer_  = 0.0;
  StateCallback          on_transition_;

  void advanceWaypoint() {
    wp_index_++;
    if (wp_index_ >= static_cast<int>(waypoints_.size())) {
      wp_index_ = 0;
      transition(MissionState::RETURNING);
    }
  }

  static bool isTransitionValid(MissionState from, MissionState to) {
    // All states can go to EMERGENCY
    if (to == MissionState::EMERGENCY) return true;

    // Valid forward transitions
    switch (from) {
      case MissionState::IDLE:        return to == MissionState::ARMING;
      case MissionState::ARMING:      return to == MissionState::TAKEOFF;
      case MissionState::TAKEOFF:     return to == MissionState::NAVIGATING;
      case MissionState::NAVIGATING:  return to == MissionState::HOLDING
                                          || to == MissionState::RETURNING;
      case MissionState::HOLDING:     return to == MissionState::NAVIGATING
                                          || to == MissionState::RETURNING;
      case MissionState::RETURNING:   return to == MissionState::LANDING;
      case MissionState::LANDING:     return to == MissionState::IDLE;
      default:                        return false;
    }
  }
};

}  // namespace drone_navigation
