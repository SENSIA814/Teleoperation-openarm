// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace openarm_hardware::hm {
// The URDF uses metres of travel for one finger. The motor reports radians.
// The endpoints include the sign of each hand's own linkage.
struct Gripper {
  enum class Profile { Standard, Pico };
  static constexpr double stroke = .044;
  static constexpr double kp = 3., kd = .10;
  static constexpr double lead = .10;  // Standard profile only [rad]
  static constexpr double position_lsb = 25. / 65535.;  // MIT position encoding [rad]
  static constexpr double pico_torque = .60, pico_open_assist_torque = .90;  // P term [Nm]
  double closed{}, span{}, reference{}, initial{}, reference_speed{};
  double command_kp{kp}, previous{}, start_command{}, start_time{};
  double progress_motor{}, progress_time{};
  bool holding{true}, right{}, start_armed{}, pico{}, assisting{};

  void configure(double shut, double open, bool is_right, Profile profile = Profile::Standard) {
    right = is_right;
    pico = profile == Profile::Pico;
    reference_speed = pico ? (right ? 4.0 : 6.4) : (right ? 1.0 : 1.6);  // rad/s
    closed = shut;
    span = open - shut;
    if (!(std::abs(shut) <= 2. && std::abs(open) <= 2. &&
          std::abs(span) >= .4 && std::abs(span) <= 1.6))
      throw std::runtime_error("invalid ID 8 travel calibration");
  }

  double position(double motor) const {
    const double offset = motor - closed;
    if (!(offset >= std::min(0., span) - .08727 && offset <= std::max(0., span) + .08727))
      throw std::runtime_error("ID 8 outside calibrated stroke, check gripper calibration");
    return stroke * std::clamp(offset / span, 0., 1.);
  }

  void hold(double motor) {
    reference = motor;
    previous = initial = position(motor);
    command_kp = kp;
    assisting = false;
    holding = true;
    arm_start(motor, initial);
  }

  double target(double metres, double measured, double dt) {
    if (!(std::isfinite(metres) && std::isfinite(measured) && std::isfinite(dt)))
      throw std::runtime_error("invalid ID 8 reference");
    if (std::abs(metres - initial) > 1e-8) holding = false;
    // The two hand-sampled working endpoints already include mechanical clearance.
    const double goal = holding ? reference : closed + span * std::clamp(metres / stroke, 0., 1.);
    const double step = reference_speed * std::clamp(dt, 0., .020);
    // Unload any obsolete error on reversal or pickup. Only the part of the
    // ramp still between feedback and the requested goal remains relevant.
    if (pico && !holding)
      reference = std::clamp(reference, std::min(measured, goal), std::max(measured, goal));
    reference += std::clamp(goal - reference, -step, step);
    if (!pico) reference = std::clamp(reference, measured - lead, measured + lead);

    // Only a fresh opening increment may receive assistance. A stationary
    // command (including a paused VR stream) immediately returns to normal Kp.
    command_kp = kp;
    if (holding || metres <= 1e-8 || metres < previous - 1e-8) {
      arm_start(measured, metres);
    } else if (start_armed && (start_time > 0. || metres > previous + 1e-8)) {
      start_time += dt;
      const double advance = (measured - progress_motor) * std::copysign(1., span);
      // Previously the first 0.020 rad of *cumulative* travel cancelled the
      // boost even while opening. Beyond the 150 ms start window, require
      // continued encoder progress, with a hard deadline for this stroke.
      if (dt <= 0. || dt > .025 || start_time > .50 || position(measured) > .20 * stroke ||
          advance < -.003 || advance >= .020 ||
          (start_time > .15 && start_time - progress_time > .08)) {
        start_armed = false;
      } else {
        if (advance >= .005) {
          progress_motor = measured;
          progress_time = start_time;
        }
        if (metres > previous + 1e-8 && metres - start_command > .05 * stroke &&
            metres - position(measured) >= .0008 && (reference - measured) * span > 0.) {
          // Only assist the opening direction.
          command_kp += 1.5 * std::clamp((std::abs(reference - measured) - .03) / .05, 0., 1.);
        }
      }
    }
    assisting = command_kp > kp;
    if (pico) {
      // Send the full rate-limited reference. Bound the proportional term
      // separately, allowing one position count for MIT truncation.
      const double limit = assisting ? pico_open_assist_torque : pico_torque;
      command_kp = std::min(command_kp, limit / (std::abs(reference - measured) + position_lsb));
    }
    previous = metres;
    return reference;
  }

 private:
  void arm_start(double measured, double metres) {
    start_armed = right && position(measured) <= .20 * stroke;
    start_command = metres;
    progress_motor = measured;
    start_time = progress_time = 0.;
  }
};
}  // namespace openarm_hardware::hm
