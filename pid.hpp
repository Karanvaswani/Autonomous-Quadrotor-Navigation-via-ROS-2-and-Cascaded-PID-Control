// pid.hpp
// =======
// Generic discrete-time PID controller with anti-windup,
// derivative low-pass filter, and output clamping.
//
// Author : Karan Kumar
// Email  : karanvaswani16@gmail.com

#pragma once

#include <algorithm>
#include <cmath>

namespace drone_controller {

struct PIDConfig {
  double kp         = 1.0;
  double ki         = 0.0;
  double kd         = 0.0;
  double dt         = 0.002;       // sample period [s]
  double out_min    = -1e9;
  double out_max    =  1e9;
  double int_limit  = 100.0;       // anti-windup clamp
  double tau        = 0.02;        // derivative LPF time constant [s]
};

class PID {
public:
  explicit PID(const PIDConfig& cfg) : cfg_(cfg) { reset(); }

  void reset() {
    integral_   = 0.0;
    prev_error_ = 0.0;
    d_filt_     = 0.0;
  }

  /**
   * @brief  Compute one PID step.
   * @param  setpoint    Desired value.
   * @param  measurement Current measured value.
   * @param  ff          Optional feed-forward term.
   * @return Control output clamped to [out_min, out_max].
   */
  double compute(double setpoint, double measurement, double ff = 0.0) {
    const double error = setpoint - measurement;

    // ── Proportional ──────────────────────────────────────────────
    const double P = cfg_.kp * error;

    // ── Integral with anti-windup ─────────────────────────────────
    integral_ += error * cfg_.dt;
    integral_  = std::clamp(integral_, -cfg_.int_limit, cfg_.int_limit);
    const double I = cfg_.ki * integral_;

    // ── Derivative with low-pass filter ──────────────────────────
    const double raw_d = (error - prev_error_) / cfg_.dt;
    if (cfg_.tau > 0.0) {
      const double alpha = cfg_.dt / (cfg_.tau + cfg_.dt);
      d_filt_ = alpha * raw_d + (1.0 - alpha) * d_filt_;
    } else {
      d_filt_ = raw_d;
    }
    const double D = cfg_.kd * d_filt_;

    prev_error_ = error;

    const double output = P + I + D + ff;
    return std::clamp(output, cfg_.out_min, cfg_.out_max);
  }

  // Accessors for telemetry / tuning
  double getIntegral()  const { return integral_; }
  double getPrevError() const { return prev_error_; }
  void   setGains(double kp, double ki, double kd) {
    cfg_.kp = kp; cfg_.ki = ki; cfg_.kd = kd;
  }

private:
  PIDConfig cfg_;
  double    integral_   = 0.0;
  double    prev_error_ = 0.0;
  double    d_filt_     = 0.0;
};

}  // namespace drone_controller
