// SPDX-License-Identifier: Apache-2.0
#include "hm_bus.hpp"
#include "hm_gravity.hpp"
#include "hm_gripper.hpp"

#include <cmath>
#include <memory>
#include <thread>

#include <hardware_interface/system_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace openarm_hardware {
using namespace std::chrono_literals;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using State = rclcpp_lifecycle::State;

// Both CAN ports belong to one lifecycle so a partial activation, motor fault
// or missing reply on either side stops all drives that we tried to enable.
class OpenArmHM final : public hardware_interface::SystemInterface {
 public:
  ~OpenArmHM() override { stop(); }

  CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override {
    if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
    try {
      const auto& p = info_.hardware_parameters;
      mode_ = p.at("mode");
      fingers_ = p.count("pico_grippers") && p.at("pico_grippers") == "calibrated";
      if (fingers_ && mode_ != "execute")
        throw std::runtime_error("ID 8 control requires execute mode");
      if (mode_ != "read_only" && mode_ != "zero_torque" && !position_mode())
        throw std::runtime_error("unknown HM mode");
      if (mode_ != "read_only" && p.at("confirm") != "true")
        throw std::runtime_error("enabling HM motors requires explicit confirmation");
      if (p.at("left_can_interface") != "can1" || p.at("right_can_interface") != "can0" ||
          info_.joints.size() != 16)
        throw std::runtime_error("expected left can1, right can0 and 16 joints");
      reference_speed_ = std::stod(p.at("reference_speed"));
      if (!(reference_speed_ > 0. && reference_speed_ <= 1.))
        throw std::runtime_error("invalid HM reference speed");
      const auto scale = p.count("gravity_scale") ? p.at("gravity_scale") : "0";
      size_t parsed = 0;
      gravity_scale_ = std::stod(scale, &parsed);
      if (parsed != scale.size() || !(gravity_scale_ >= 0. && gravity_scale_ <= 1.) ||
          (gravity_scale_ != 0. && !position_mode()) || (mode_ == "teach" && gravity_scale_ == 0.))
        throw std::runtime_error("HM gravity_scale must be 0..1, positive in teach, zero in read_only/zero_torque");
      for (size_t j = 0; j < axes_.size(); ++j) {
        auto& a = axes_[j];
        const std::string side = j < 8 ? "left" : "right";
        const auto n = std::to_string(j % 8 + 1);
        const auto& joint = info_.joints[j];
        a.name = "openarm_" + side + (j % 8 == 7 ? "_finger_joint1" : "_joint" + n);
        const bool commandable = (j % 8 != 7 || fingers_) && mode_ != "teach";
        if (joint.name != a.name || joint.state_interfaces.size() != 3 ||
            joint.command_interfaces.size() != (commandable ? 1u : 0u))
          throw std::runtime_error("wrong HM interface or joint order at " + a.name);
        if (j % 8 == 7) {
          if (fingers_) {
            if (joint.command_interfaces.front().name != "position")
              throw std::runtime_error("invalid ID 8 interface");
            grippers_[j / 8].configure(std::stod(p.at(side + "_closed")),
                                      std::stod(p.at(side + "_open")), side == "right",
                                      hm::Gripper::Profile::Pico);
          }
          continue;
        }
        a.kp = std::stod(p.at("kp" + n));
        a.kd = std::stod(p.at("kd" + n));
        a.lower = std::stod(p.at(side + "_lower" + n));
        a.upper = std::stod(p.at(side + "_upper" + n));
        a.tmax = hm::dm::Motor::get_limit_param(hm::Config::hm_motor_type(j % 8 + 1)).tMax;
        if ((commandable && joint.command_interfaces.front().name != "position") ||
            !(a.lower >= -12.5 && a.lower < a.upper && a.upper <= 12.5 &&
              a.kp > 0 && a.kp <= 500 && a.kd > 0 && a.kd <= 5))
          throw std::runtime_error("invalid HM parameters for " + a.name);
      }
      gravity_.reset();
      if (gravity_scale_ > 0.) {
        std::array<std::string, 16> names;
        for (size_t j = 0; j < names.size(); ++j) names[j] = axes_[j].name;
        gravity_ = std::make_unique<hm::Gravity>(info_.original_xml, names);
      }
      return CallbackReturn::SUCCESS;
    } catch (const std::exception& e) {
      RCLCPP_ERROR(log_, "HM configuration rejected: %s", e.what());
      return CallbackReturn::ERROR;
    }
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
    std::vector<hardware_interface::StateInterface> out;
    for (auto& a : axes_) {
      out.emplace_back(a.name, "position", &a.q);
      out.emplace_back(a.name, "velocity", &a.dq);
      out.emplace_back(a.name, "effort", &a.effort);
    }
    return out;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> out;
    if (mode_ == "teach") return out;
    for (size_t j = 0; j < axes_.size(); ++j)
      if (j % 8 != 7 || fingers_) out.emplace_back(axes_[j].name, "position", &axes_[j].command);
    return out;
  }

  CallbackReturn on_configure(const State&) override {
    try {
      buses_[0].connect(info_.hardware_parameters.at("left_can_interface"));
      buses_[1].connect(info_.hardware_parameters.at("right_can_interface"));
      std::this_thread::sleep_for(300ms);
      for (auto& bus : buses_) bus.require_idle();
      for (auto& bus : buses_) bus.verify_profiles();
      exchange(false);
      RCLCPP_INFO(log_, "HM 16/16 profiles verified, standby. Left can1, right can0.");
      return CallbackReturn::SUCCESS;
    } catch (const std::exception& e) {
      fail(e);
      return CallbackReturn::ERROR;
    }
  }

  CallbackReturn on_activate(const State&) override {
    try {
      exchange(false);
      if (gravity_) gravity_->compute(measured_positions());  // validate before any enable
      if (mode_ != "read_only") {
        for (unsigned i = 0; i < (fingers_ ? 8u : 7u); ++i) {
          for (auto& bus : buses_) bus.start(i, fingers_);
          for (auto& bus : buses_) bus.wait_enabled(i);
        }
        std::this_thread::sleep_for(2ms);
        for (auto& bus : buses_) bus.drain_startup();
        exchange(true);  // Require a fresh zero-gain reply from every enabled motor.
        if (fingers_) {
          for (size_t b = 0; b < 2; ++b) {
            const double raw = buses_[b].state[7].position;
            grippers_[b].hold(raw);
            finger_stats_[b] = {raw, raw, raw, raw, raw, 0.};
          }
        }
      }
      for (auto& a : axes_) {
        a.origin = a.command = a.request = a.previous = a.q;
        a.offset = a.blend_time = a.peak_error = a.peak_ff = 0.;
      }
      teaching_ = {};
      gravity_start_ = hm::Clock::now();
      active_ = true;
      RCLCPP_INFO(log_, "HM mode=%s, enabled=%d/16. %s "
                  "Gravity scale=%.3f, ramp=%.1f s.",
                  mode_.c_str(), mode_ == "read_only" ? 0 : (fingers_ ? 16 : 14),
                  fingers_ ? "Calibrated grippers." : "Both grippers feedback only.",
                  gravity_scale_, gravity_ ? gravity_ramp_s : 0.);
      return CallbackReturn::SUCCESS;
    } catch (const std::exception& e) {
      fail(e);
      return CallbackReturn::ERROR;
    }
  }

  CallbackReturn on_deactivate(const State&) override { return stop(); }
  CallbackReturn on_cleanup(const State&) override { return close_all(); }
  CallbackReturn on_error(const State&) override { return close_all(); }
  CallbackReturn on_shutdown(const State&) override { return close_all(); }

  return_type read(const rclcpp::Time&, const rclcpp::Duration&) override {
    try {
      // Active MIT writes already collect a complete feedback cycle.
      if (mode_ == "read_only" || !active_) exchange(false);
      else check_time();
      return return_type::OK;
    } catch (const std::exception& e) {
      return fail(e);
    }
  }

  return_type write(const rclcpp::Time&, const rclcpp::Duration& period) override {
    if (!active_ || mode_ == "read_only") return return_type::OK;
    try {
      check_time();
      if (position_mode()) {
        hm::Gravity::Values feedforward{};
        if (gravity_) {
          feedforward = gravity_->compute(measured_positions());
          const double elapsed = std::chrono::duration<double>(hm::Clock::now() - gravity_start_).count();
          const double t = std::min(1., elapsed / gravity_ramp_s);
          const double scale = gravity_scale_ * t * t * (3. - 2. * t);
          for (auto& tau : feedforward) tau *= scale;
          if (mode_ == "teach" && t >= 1.) {
            for (size_t side = 0; side < teaching_.size(); ++side) update_teaching(side);
          }
        }
        // Validate the whole bimanual target before sending either arm.
        for (size_t j = 0; j < axes_.size(); ++j) {
          auto& a = axes_[j];
          if (j % 8 == 7) {
            if (fingers_) {
              const size_t b = j / 8;
              const double goal = grippers_[b].target(a.command, buses_[b].state[7].position,
                                                       period.seconds());
              targets_[j] = {grippers_[b].command_kp, hm::Gripper::kd, goal, 0., 0.};
            }
            continue;
          }
          const double tau = std::clamp(feedforward[j], -a.tmax, a.tmax);
          a.peak_ff = std::max(a.peak_ff, std::abs(tau));
          if (mode_ == "teach") {
            // No trajectory interpolation here. A release must never pull
            // the arm back towards the pose from before the drag.
            const bool drag = teaching_[j / 8].phase == TeachPhase::Dragging;
            if (!drag) a.peak_error = std::max(a.peak_error, std::abs(a.origin - a.q));
            targets_[j] = {drag ? 0. : a.kp, a.kd, drag ? a.q : a.origin, 0., tau};
            continue;
          }
          const double goal = mode_ == "hold" ? a.origin : a.command;
          if (!std::isfinite(goal))
            throw std::runtime_error(a.name + " non-finite position command");
          // Tracking error is diagnostic only. A discontinuous request is
          // approached at the configured rate instead of dropping both arms.
          a.peak_error = std::max(a.peak_error, std::abs(goal - a.q));
          const double target = handoff(a, goal, period.seconds());
          a.previous = target;
          targets_[j] = {a.kp, a.kd, target, 0., tau};
        }
      }
      exchange(true);
      return return_type::OK;
    } catch (const std::exception& e) {
      return fail(e);
    }
  }

 private:
  struct Axis {
    std::string name;
    double kp{}, kd{}, lower{}, upper{}, tmax{}, peak_ff{};
    double q{}, dq{}, effort{}, command{}, origin{}, request{}, previous{};
    double offset{}, blend_time{}, peak_error{};
  };
  std::array<Axis, 16> axes_{};
  std::array<hm::Bus, 2> buses_;
  std::array<hm::dm::MITParam, 16> targets_{};
  hm::Clock::time_point last_feedback_;
  rclcpp::Logger log_{rclcpp::get_logger("openarm_hm")};
  std::string mode_;
  bool active_{false};
  bool fingers_{false};
  std::array<hm::Gripper, 2> grippers_{};
  // Keep raw encoder extrema even outside the clamped 0..44 mm display range.
  // Only log after shutdown, never do diagnostic I/O in the servo loop.
  struct FingerStats {
    double start{}, q_min{}, q_max{}, ref_min{}, ref_max{}, peak_torque{};
    unsigned assisted_cycles{};
  };
  std::array<FingerStats, 2> finger_stats_{};
  double reference_speed_{};
  std::unique_ptr<hm::Gravity> gravity_;
  double gravity_scale_{};
  hm::Clock::time_point gravity_start_;
  static constexpr double gravity_ramp_s = 2.;
  // The extra five degrees apply to measured travel only, never to planning.
  static constexpr double feedback_margin = 5.0 * M_PI / 180.0;

  bool position_mode() const { return mode_ == "execute" || mode_ == "hold" || mode_ == "teach"; }

  enum class TeachPhase { Settling, Holding, Dragging };
  struct TeachArm {
    TeachPhase phase{TeachPhase::Settling};
    unsigned samples{};
  };
  std::array<TeachArm, 2> teaching_{};

  // The original DM implementation uses a separate hardware system per
  // arm. Keep that independence on HM's shared pair of buses. At 100 Hz,
  // require three moving samples or five quiet ones. HM J1/J2 can report
  // 0.055 rad/s at rest, above the old 0.05 rad/s release threshold.
  void update_teaching(size_t side) {
    auto& arm = teaching_[side];
    auto* joints = &axes_[side * 8];
    double speed = 0.;
    for (size_t i = 0; i < 7; ++i) {
      if (!std::isfinite(joints[i].dq))
        throw std::runtime_error(joints[i].name + " non-finite teaching velocity");
      speed = std::max(speed, std::abs(joints[i].dq));
    }
    const bool holding = arm.phase == TeachPhase::Holding;
    const bool transition = holding ? speed > 0.15 : speed < 0.07;
    arm.samples = transition ? arm.samples + 1 : 0;
    if (arm.samples < (holding ? 3u : 5u)) return;
    arm.samples = 0;
    const auto* name = side == 0 ? "left" : "right";
    if (holding) {
      arm.phase = TeachPhase::Dragging;
      RCLCPP_INFO(log_, "HM teach %s: DRAG", name);
    } else {
      // Keep the initial setpoint through the gravity ramp. On release,
      // sample all seven joints on this exact frame before restoring Kp.
      const bool released = arm.phase == TeachPhase::Dragging;
      if (released)
        for (size_t i = 0; i < 7; ++i) joints[i].origin = joints[i].q;
      arm.phase = TeachPhase::Holding;
      RCLCPP_INFO(log_, "HM teach %s: %s", name, released ? "HOLD" : "READY");
    }
  }

  hm::Gravity::Values measured_positions() const {
    hm::Gravity::Values q;
    for (size_t j = 0; j < q.size(); ++j) q[j] = axes_[j].q;
    return q;
  }

  // At rest, the next JTC trajectory starts at the measured position. Under
  // load it differs from the setpoint supplying holding torque. Blend out
  // that offset only for a reset to feedback, never for an arbitrary jump.
  double handoff(Axis& a, double goal, double dt) const {
    // If activated just past a nominal limit, hold the sampled angle until
    // commanded inwards. Never request more outward travel from there.
    const double lower = std::min(a.lower, a.previous);
    const double upper = std::max(a.upper, a.previous);
    goal = std::clamp(goal, lower, upper);
    const double elapsed = std::clamp(dt, 0., 0.02);
    const double max_step = reference_speed_ * elapsed;
    const double step = std::abs(goal - a.request);
    if (step > max_step + 0.001 && std::abs(goal - a.q) <= 0.001 && std::abs(a.dq) <= 0.15) {
      a.offset = a.previous - goal;
      a.blend_time = 0.;
    }
    a.request = goal;
    double ref = goal;
    if (a.offset != 0.) {
      const double t = std::min(1., a.blend_time / 0.8);
      ref += a.offset * (1. - t * t * (3. - 2. * t));
      a.blend_time += elapsed;
      if (t == 1.) a.offset = 0.;
    }
    return std::clamp(std::clamp(ref, lower, upper),
                      a.previous - max_step, a.previous + max_step);
  }

  void check_time() const {
    if (hm::Clock::now() - last_feedback_ > 100ms)
      throw std::runtime_error("HM control loop stalled for >100 ms");
  }

  void exchange(bool running) {
    for (auto& bus : buses_) bus.require_idle();
    for (unsigned i = 0; i < 8; ++i) {
      for (unsigned b = 0; b < 2; ++b) {
        if (running && (i < 7 || fingers_)) buses_[b].command(i, targets_[b * 8 + i]);
        else buses_[b].request(i);
      }
    }
    const auto deadline = hm::Clock::now() + 20ms;
    for (auto& bus : buses_) bus.collect(deadline);
    last_feedback_ = hm::Clock::now();
    for (size_t j = 0; j < axes_.size(); ++j) {
      auto& a = axes_[j];
      const auto& s = buses_[j / 8].state[j % 8];
      if (j % 8 == 7) {
        if (fingers_) {
          const auto& g = grippers_[j / 8];
          if (running && active_) {
            auto& stats = finger_stats_[j / 8];
            stats.q_min = std::min(stats.q_min, s.position);
            stats.q_max = std::max(stats.q_max, s.position);
            stats.ref_min = std::min(stats.ref_min, g.reference);
            stats.ref_max = std::max(stats.ref_max, g.reference);
            stats.peak_torque = std::max(stats.peak_torque, std::abs(s.torque));
            if (g.assisting) ++stats.assisted_cycles;
          }
          a.q = g.position(s.position);
          a.dq = s.velocity * hm::Gripper::stroke / g.span;
          a.effort = 0.;  // No calibrated conversion to fingertip force.
          continue;
        }
        // Phase 2 provisional single-finger conversion [m]. No calibrated
        // motor-torque to finger-force model is available.
        constexpr double scale = -0.044 / 1.0472;
        a.q = std::clamp(scale * s.position, 0., 0.044);
        a.dq = scale * s.velocity;
        a.effort = 0.;
      } else {
        a.q = s.position;
        a.dq = s.velocity;
        a.effort = s.torque;
        if (position_mode() && !(a.q >= a.lower - feedback_margin &&
                                 a.q <= a.upper + feedback_margin))
          throw std::runtime_error(a.name + " beyond 5 degree feedback margin: q=" +
            std::to_string(a.q) + ", nominal=[" + std::to_string(a.lower) +
            ", " + std::to_string(a.upper) + "]");
      }
    }
  }

  return_type fail(const std::exception& e) {
    stop();
    RCLCPP_ERROR(log_, "HM_DRIVER_STOPPED: %s", e.what());
    return return_type::ERROR;
  }

  CallbackReturn stop() {
    const bool report_fingers = active_ && fingers_;
    active_ = false;
    targets_.fill({});
    auto pending = [&]() { return buses_[0].attempted.any() || buses_[1].attempted.any(); };
    if (!pending()) return CallbackReturn::SUCCESS;
    for (int attempt = 0; attempt < 3 && pending(); ++attempt) {
      for (auto& bus : buses_) bus.disable_pending();
      std::this_thread::sleep_for(6ms);
      for (auto& bus : buses_) bus.verify_standby();
    }
    if (pending()) {
      for (const auto& bus : buses_)
        for (unsigned i = 0; i < 8; ++i)
          if (bus.attempted.test(i))
            RCLCPP_FATAL(log_, "%s ID %u standby UNCONFIRMED. Support arms and cut drive power!",
                         bus.name.c_str(), i + 1);
      return CallbackReturn::ERROR;
    }
    RCLCPP_INFO(log_, "HM standby confirmed on all attempted arm motors.");
    if (position_mode()) {
      for (unsigned side = 0; side < 2; ++side) {
        const auto* a = &axes_[side * 8];
        if (report_fingers) {
          const auto& f = finger_stats_[side];
          RCLCPP_INFO(log_, "%s ID 8 [rad] start=%.5f ref=[%.5f,%.5f] feedback=[%.5f,%.5f] "
                      "peak |motor torque feedback|=%.4f Nm assisted_open_cycles=%u",
                      buses_[side].name.c_str(), f.start, f.ref_min, f.ref_max, f.q_min, f.q_max,
                      f.peak_torque, f.assisted_cycles);
        }
        RCLCPP_INFO(log_, "%s peak tracking error [rad] J1..7: %.4f %.4f %.4f %.4f %.4f %.4f %.4f",
                    buses_[side].name.c_str(), a[0].peak_error, a[1].peak_error,
                    a[2].peak_error, a[3].peak_error, a[4].peak_error, a[5].peak_error, a[6].peak_error);
        if (gravity_)
          RCLCPP_INFO(log_, "%s peak |gravity Tff| [Nm] J1..7: %.3f %.3f %.3f %.3f %.3f %.3f %.3f",
                      buses_[side].name.c_str(), a[0].peak_ff, a[1].peak_ff, a[2].peak_ff,
                      a[3].peak_ff, a[4].peak_ff, a[5].peak_ff, a[6].peak_ff);
      }
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn close_all() {
    const auto result = stop();
    if (result == CallbackReturn::SUCCESS)
      for (auto& bus : buses_) bus.close_socket();
    return result;
  }
};
}  // namespace openarm_hardware

PLUGINLIB_EXPORT_CLASS(openarm_hardware::OpenArmHM, hardware_interface::SystemInterface)
