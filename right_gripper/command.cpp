// Single right gripper. Pure setpoint calculation and encoding, no CAN socket.
#include "hm_gripper.hpp"
#include <openarm/config/openarm_v10_config.hpp>
#include <openarm/damiao_motor/dm_motor_control.hpp>

namespace dm = openarm::damiao_motor;
using openarm_hardware::hm::Gripper;

extern "C" int right_step(bool reset, double closed, double open, double measured,
                          double goal_fraction, double dt, double* output, uint8_t* frame) noexcept {
  try {
    // Only one actuator and one test at a time. Reset from a fresh zero-gain
    // reply on every enable, never from a target in the previous test.
    static Gripper g;
    static const dm::Motor motor(openarm::OpenArmV10Config::hm_motor_type(8), 8, 0x18);
    static double command;
    if (!(goal_fraction >= 0. && goal_fraction <= 1. && dt > 0. && dt <= .035))
      return -1;
    if (reset) {
      g.configure(closed, open, true);
      g.hold(measured);
      command = g.initial;
    }
    const double actual = g.position(measured);
    if (!reset) {
      // Match the live right-trigger ramp and measured-position lead.
      const double lead = Gripper::stroke * Gripper::lead / std::abs(g.span);
      const bool easing = actual <= 1e-8 && command >= .05 * Gripper::stroke &&
                          goal_fraction * Gripper::stroke > command;
      const double step = (easing ? .020 : .040) * std::min(.025, dt);
      const double destination = std::clamp(goal_fraction * Gripper::stroke,
                                            actual - lead, actual + lead);
      command += std::clamp(destination - command, -step, step);
    }
    const double reference = g.target(command, measured, dt);
    auto packet = dm::CanPacketEncoder::create_mit_control_command(
        motor, {g.command_kp, Gripper::kd, reference, 0., 0.});
    if (packet.send_can_id != 8 || packet.data.size() != 8) return -2;
    std::copy(packet.data.begin(), packet.data.end(), frame);
    output[0] = command / Gripper::stroke;
    output[1] = reference;
    output[2] = g.command_kp;
    return 0;
  } catch (...) {
    return -3;
  }
}
