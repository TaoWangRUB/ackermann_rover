// Copyright 2026, Tao Wang. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace px4_bringup
{

/// Allowance time of the limit [s]: two periods of the 20 Hz command. A command ramp arrives
/// as steps; a step the limit allows on average has to pass unchanged.
constexpr double kFallAllowanceS = 0.1;

/**
 * @brief Time step of the limit when it runs on a clock topic (plain C++, no ROS).
 *
 * The clock's step is used while the clock advances. A clock that never came, or stands, would
 * give a step of 0 for ever: the allowance would never refill and the setpoint would never reach
 * zero, the rover would not stop. So after kStallS of the node's own time without an advance
 * the node's own step is used, until the clock advances again. A clock that goes backwards
 * gives 0 once and is taken as the new origin.
 */
class LimitTimeBase
{
public:
  /// Node time without a clock advance after which the node's own step is used [s].
  static constexpr double kStallS = 0.5;

  /// clock_ns < 0: no clock message yet.
  double step(double dt_node, int64_t clock_ns)
  {
    dt_node = std::max(0.0, dt_node);
    if (clock_ns >= 0 && prev_ns_ >= 0 && clock_ns > prev_ns_) {
      const double dt = static_cast<double>(clock_ns - prev_ns_) * 1e-9;
      prev_ns_ = clock_ns;
      stalled_s_ = 0.0;
      fallback_ = false;
      return dt;
    }
    if (clock_ns >= 0 && (prev_ns_ < 0 || clock_ns < prev_ns_)) {
      // First value, or a clock that went backwards: a new origin, no step. In the fall-back
      // the node's own step goes on and the stall count is kept (one clock message must not
      // pause the ramp for kStallS).
      prev_ns_ = clock_ns;
      if (fallback_) {
        return dt_node;
      }
      stalled_s_ = 0.0;
      return 0.0;
    }
    // No clock yet, or the clock stands.
    stalled_s_ += dt_node;
    if (stalled_s_ > kStallS) {
      fallback_ = true;
      return dt_node;
    }
    return 0.0;
  }

  /// True while the node's own step is used because the clock does not advance.
  bool fallback() const {return fallback_;}

private:
  int64_t prev_ns_{-1};
  double stalled_s_{0.0};
  bool fallback_{false};
};

/// Result of one SpeedFallLimit::update.
struct SpeedFallResult
{
  double speed{0.0};
  double yaw_rate{0.0};
  bool limited{false};
};

/**
 * @brief Limit on how fast the speed setpoint falls (plain C++, no ROS).
 *
 * Why: a step to zero from race speed makes PX4 go to full reverse and spins the rover. A fall
 * the limit allows passes unchanged; a faster one reaches PX4 as a ramp of max_decel, with the
 * commanded curvature (yaw rate / speed) kept, so the rover brakes on its line. A rise is
 * never limited. "Fall" is the fall of the magnitude in the direction of the last setpoint:
 * a command of zero or of the other sign asks for magnitude 0 first.
 *
 * max_decel is the total the tyres are asked for, braking and cornering together (a friction
 * circle): the deceleration allowed in a call is sqrt(max_decel^2 - a_lat^2), a_lat = held
 * curvature x (last setpoint)^2, never less than max_decel / 2. 6.0 on a straight, 5.2 in a
 * bend driven at the race profile's 3.0 m/s^2 sideways (the grip runs followed ramps up to 5 on
 * the circle without sliding). The floor of one half (3.0, the profile's own braking) keeps a
 * stop going.
 *
 * The curvature that is held comes from two places: that of the previous command, taken while
 * the allowance is full (the command has not been falling faster than the limit), and that of
 * a command that raises the speed setpoint (|v| >= 0.05), so a stop after a rise does not use
 * the curvature from before the rise. Ordinary braking by the
 * profile (3 m/s^2 in 20 Hz steps) lets the allowance refill between steps, so the curvature
 * follows the commands a few updates late, also in a bend held at a steady speed after the
 * braking. A stop through Nav2's velocity smoother, or a step, drains the allowance, and the
 * curvature stays the one from just before the stop (the smoother ramps speed and yaw rate
 * independently, so the curvature of its commands decays to 0 on the way).
 */
class SpeedFallLimit
{
public:
  /// max_decel in m/s^2; <= 0 = off (every command passes unchanged).
  explicit SpeedFallLimit(double max_decel = 0.0)
  : max_decel_(max_decel)
  {
    reset();
  }

  void reset()
  {
    out_v_ = 0.0;
    kappa_ = 0.0;
    prev_cmd_v_ = 0.0;
    prev_cmd_w_ = 0.0;
    allow_ = cap();
  }

  bool enabled() const {return max_decel_ > 0.0;}
  double maxDecel() const {return max_decel_;}

  SpeedFallResult update(double v_cmd, double w_cmd, double dt)
  {
    if (!enabled()) {
      out_v_ = v_cmd;
      return {v_cmd, w_cmd, false};
    }
    // A command that is not finite is a stop (the ramp takes it down); a time step that is
    // not finite counts as 0.
    if (!std::isfinite(v_cmd) || !std::isfinite(w_cmd)) {
      v_cmd = 0.0;
      w_cmd = 0.0;
    }
    dt = std::isfinite(dt) ? std::clamp(dt, 0.0, 0.5) : 0.0;
    // Refill first, with the curvature held so far; "full" is measured against the same cap.
    allow_ = std::min(cap(), allow_ + decel() * dt);
    // The curvature of the previous command is held while the allowance is full. The cap
    // follows the new curvature, so the allowance never exceeds it.
    if (allow_ >= cap() - 1e-9 && std::fabs(prev_cmd_v_) >= 0.05) {
      kappa_ = prev_cmd_w_ / prev_cmd_v_;
      allow_ = std::min(allow_, cap());
    }
    prev_cmd_v_ = v_cmd;
    prev_cmd_w_ = w_cmd;
    const bool same_sign = (out_v_ == 0.0) || (v_cmd * out_v_ > 0.0);
    const double target = same_sign ? std::fabs(v_cmd) : 0.0;
    const double fall = std::fabs(out_v_) - target;
    constexpr double kEps = 1e-9;
    if (fall < -kEps && std::fabs(v_cmd) >= 0.05) {
      kappa_ = w_cmd / v_cmd;  // a rise: the curvature of this command
      allow_ = std::min(allow_, cap());
    }
    if (fall <= allow_ + kEps) {
      allow_ = std::max(0.0, allow_ - std::max(0.0, fall));
      out_v_ = v_cmd;
      return {v_cmd, w_cmd, false};
    }
    const double mag = std::fabs(out_v_) - allow_;
    allow_ = 0.0;
    out_v_ = (out_v_ > 0.0 ? 1.0 : -1.0) * mag;
    return {out_v_, kappa_ * out_v_, true};
  }

private:
  /// Deceleration allowed now: the friction circle with the held curvature and last setpoint.
  double decel() const
  {
    const double a_lat = std::fabs(kappa_) * out_v_ * out_v_;
    const double rest = max_decel_ * max_decel_ - a_lat * a_lat;
    return std::max(0.5 * max_decel_, rest > 0.0 ? std::sqrt(rest) : 0.0);
  }
  double cap() const {return decel() * kFallAllowanceS;}

  double max_decel_;
  double out_v_{0.0};
  double allow_{0.0};
  double kappa_{0.0};
  double prev_cmd_v_{0.0};
  double prev_cmd_w_{0.0};
};

}  // namespace px4_bringup
