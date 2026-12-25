// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <bitset>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include <openarm/config/openarm_v10_config.hpp>
#include <openarm/damiao_motor/dm_motor_control.hpp>

namespace openarm_hardware::hm {
using Clock = std::chrono::steady_clock;
using Config = openarm::OpenArmV10Config;
namespace dm = openarm::damiao_motor;
using Encode = dm::CanPacketEncoder;
using Decode = dm::CanPacketDecoder;
using namespace std::chrono_literals;

// One socket per physical arm. The HM firmware uses the MIT codec but does
// not accept the DM gripper component's control-mode register write.
class Bus {
 public:
  Bus() {
    for (unsigned id = 1; id <= 8; ++id)
      motors.emplace_back(Config::hm_motor_type(id), id, 0x10 + id);
  }
  Bus(const Bus&) = delete;
  Bus& operator=(const Bus&) = delete;
  ~Bus() { close_socket(); }

  void connect(const std::string& device) {
    close_socket();
    name = device;
    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = if_nametoindex(name.c_str());
    if (!addr.can_ifindex) fail("unknown network interface");
    fd = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
    int enable = 1;
    if (fd < 0 || setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable, sizeof(enable)) ||
        bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr))) {
      fail(std::string("CAN-FD open failed: ") + std::strerror(errno));
    }
  }

  void close_socket() {
    if (fd >= 0) ::close(fd);
    fd = -1;
  }

  void require_idle() {
    if (ready(0)) fail("unexpected traffic, stop other bus users first");
  }

  void verify_profiles() {
    for (unsigned i = 0; i < 8; ++i) {
      const auto limits = dm::Motor::get_limit_param(motors[i].get_motor_type());
      const auto check = [&](int rid, double expected) {
        const auto req = Encode::create_query_param_command(motors[i], rid);
        send_packet(req);
        const auto reply = receive(Clock::now() + 25ms);
        const auto result = Decode::parse_motor_param_data(reply.data);
        if (reply.index != i || !std::equal(req.data.begin(), req.data.begin() + 4,
                                             reply.data.begin()) ||
            !result.valid || result.rid != rid || result.value != expected) {
          fail("HM profile mismatch at ID " + std::to_string(i + 1) +
               ", register " + std::to_string(rid));
        }
      };
      check(13, Config::hm_type_id(i + 1));
      check(20, Config::hm_ratio(i + 1));
      check(21, limits.pMax);
      check(22, limits.vMax);
      check(23, limits.tMax);
    }
  }

  void request(unsigned i) { send_packet(Encode::create_refresh_command(motors.at(i))); }

  void start(unsigned i, bool calibrated_fingers = false) {
    if (i >= 8 || (i == 7 && !calibrated_fingers)) fail("unconfigured HM motor");
    attempted.set(i);  // Even an unacknowledged FC must be cleaned up.
    send_packet(Encode::create_enable_command(motors[i]));
    command(i, {});
  }

  // Verify one left/right pair at a time. This also keeps a burst of 14
  // enable and MIT packets from overflowing a USB adapter's 10-frame queue.
  void wait_enabled(unsigned i) {
    const auto deadline = Clock::now() + 20ms;
    for (;;) {
      const auto reply = receive(deadline);
      const auto s = decode(reply);
      if (!attempted.test(reply.index) || s.error_code > 1)
        fail("fault during enable on ID " + std::to_string(reply.index + 1));
      if (reply.index == i && s.error_code == 1) return;
    }
  }

  void command(unsigned i, const dm::MITParam& target) {
    if (i >= 8 || !attempted.test(i)) fail("invalid HM command destination");
    send_packet(Encode::create_mit_control_command(motors[i], target));
  }

  // Optional FC replies can still show standby. Only a separate complete
  // MIT exchange after this transition is accepted as running feedback.
  void drain_startup() {
    for (int n = 0; ready(0); ++n) {
      if (n >= 32) fail("continuous traffic during enable");
      const auto reply = receive(Clock::now() + 5ms);
      const auto s = decode(reply);
      if (!attempted.test(reply.index) || s.error_code > 1)
        fail("fault during enable on ID " + std::to_string(reply.index + 1));
    }
  }

  void collect(Clock::time_point deadline) {
    std::bitset<8> seen;
    while (!seen.all()) {
      const auto reply = receive(deadline, &seen);
      const auto i = reply.index;
      const auto s = decode(reply);
      if (seen.test(i) || s.error_code != static_cast<unsigned>(attempted.test(i))) {
        fail("unexpected feedback on ID " + std::to_string(i + 1) +
             " (state " + std::to_string(s.error_code) + ")");
      }
      seen.set(i);
      state[i] = s;
    }
  }

  // Cleanup is best-effort per motor. Never let one missing drive or a
  // bus-off on one side prevent the disable requests on the other side.
  void disable_pending() noexcept {
    for (unsigned i = 0; i < 8; ++i) {
      if (!attempted.test(i)) continue;
      try { send_packet(Encode::create_disable_command(motors[i])); }
      catch (...) {}
    }
  }

  void verify_standby() noexcept {
    if (attempted.none()) return;
    try {
      for (unsigned n = 0; n < 64 && ready(0); ++n) {
        canfd_frame discard{};
        ::recv(fd, &discard, sizeof(discard), MSG_DONTWAIT);
      }
      for (unsigned i = 0; i < 8; ++i)
        if (attempted.test(i)) request(i);
      const auto deadline = Clock::now() + 25ms;
      while (attempted.any()) {
        const auto reply = receive(deadline);
        if (decode(reply).error_code == 0) attempted.reset(reply.index);
      }
    } catch (...) {}  // Unconfirmed IDs remain set for retry and reporting.
  }

  std::array<dm::StateResult, 8> state{};
  std::bitset<8> attempted;
  std::string name;

 private:
  struct Reply {
    unsigned index;
    std::vector<uint8_t> data;
  };
  std::vector<dm::Motor> motors;
  int fd{-1};

  [[noreturn]] void fail(const std::string& why) const {
    throw std::runtime_error(name + ": " + why);
  }

  void send_packet(const dm::CANPacket& packet) {
    canfd_frame frame{};
    frame.can_id = packet.send_can_id;
    frame.flags = CANFD_BRS;
    frame.len = 8;
    if (packet.data.size() != 8) fail("invalid CAN payload");
    std::copy(packet.data.begin(), packet.data.end(), frame.data);
    if (::send(fd, &frame, sizeof(frame), 0) != sizeof(frame))
      fail(std::string("CAN-FD send failed: ") + std::strerror(errno));
  }

  bool ready(int ms) {
    pollfd p{fd, POLLIN, 0};
    const int rc = ::poll(&p, 1, ms);
    if (rc < 0 || (p.revents & (POLLERR | POLLHUP | POLLNVAL))) fail("socket error");
    return rc > 0;
  }

  Reply receive(Clock::time_point deadline, const std::bitset<8>* seen = nullptr) {
    const auto ms = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now());
    if (ms.count() <= 0 || !ready(static_cast<int>(ms.count()))) {
      std::string missing;
      if (seen)
        for (unsigned i = 0; i < 8; ++i)
          if (!seen->test(i)) missing += " " + std::to_string(i + 1);
      fail(seen ? "feedback timeout on ID(s)" + missing : "feedback timeout");
    }
    canfd_frame frame{};
    iovec iov{&frame, sizeof(frame)};
    msghdr msg{};
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    if (::recvmsg(fd, &msg, 0) != sizeof(frame) || frame.len != 8 ||
        frame.can_id < 0x11 || frame.can_id > 0x18 ||
        (msg.msg_flags & (MSG_DONTROUTE | MSG_TRUNC))) {
      fail("unexpected CAN frame or second local transmitter");
    }
    return {frame.can_id - 0x11, {frame.data, frame.data + 8}};
  }

  dm::StateResult decode(const Reply& reply) {
    const auto s = Decode::parse_motor_state_data(motors[reply.index], reply.data);
    if (!s.valid || (reply.data[0] & 15u) != reply.index + 1)
      fail("invalid motor feedback ID");
    return s;
  }
};
}  // namespace openarm_hardware::hm
