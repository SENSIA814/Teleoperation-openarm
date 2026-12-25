// Standalone offline test. No ROS, CAN sockets or motor commands.
#include "hm_gripper.hpp"
#include <cassert>
#include <cmath>

using openarm_hardware::hm::Gripper;

static Gripper right_at_rest(double sign) {
  Gripper g;
  g.configure(sign * .07801, sign * 1.15263, true);
  g.hold(sign * .04788);  // recorded position beyond the closed working point
  return g;
}

int main() {
  for (double sign : {-1., 1.}) {
    const double rest = sign * .04788;
    auto g = right_at_rest(sign);
    for (int i = 0; i < 100; ++i) {
      assert(g.target(0., rest, .01) == rest);
      assert(g.command_kp == Gripper::kp);
    }
    double peak = 0.;
    for (int i = 1; i <= 100; ++i) {
      const double requested = std::min(i * .0004, .004094);
      const double err = g.target(requested, rest, .01) - rest;
      assert(sign * err >= 0. && std::abs(err) <= .10000001);
      peak = std::max(peak, std::abs(err) * g.command_kp);
      // No repeated assist on a stalled finger even if the trigger stays down.
      if (i <= 5 || i >= 12) assert(g.command_kp == Gripper::kp);
    }
    assert(peak > .40 && peak <= .45000001);
    for (int i = 10; i >= 0; --i) {
      g.target(i * .0004, rest, .01);
      assert(g.command_kp == Gripper::kp);
    }
    // Slow, still increasing command must not extend the start window.
    for (int i = 1; i <= 40; ++i) {
      g.target(i * .00016, rest, .01);
      if (i >= 16) assert(g.command_kp == Gripper::kp);
    }
    for (int cause = 0; cause < 4; ++cause) {
      auto r = right_at_rest(sign);
      for (int i = 1; i <= 9; ++i) r.target(i * .0004, rest, .01);
      assert(r.command_kp > Gripper::kp);
      if (cause == 0) r.target(.0036, rest, .01);  // no new command
      if (cause == 1) r.target(.0032, rest, .01);  // reverse
      if (cause == 2) r.target(.0040, rest + sign * .025, .01);  // moving
      if (cause == 3) r.target(.0040, rest, .05);  // late cycle
      assert(r.command_kp == Gripper::kp);
    }
    // Replaying a slow start must not drop assistance at 0.020 rad net
    // travel. Only fresh opening increments may use it, for at most 0.5 s.
    for (int cause = 0; cause < 5; ++cause) {
      auto r = right_at_rest(sign);
      double measured = rest;
      for (int i = 1; i <= 65; ++i) {
        if (i > 5 && (cause != 1 || i <= 20)) measured += sign * .003;
        double request = std::min(.0004 * i, r.position(measured) + .004);
        if (cause == 1 && i >= 20) request = r.previous + .00001;
        if (cause == 2 && i == 21) request = r.previous;
        if (cause == 3 && i == 21) request = r.previous - .0001;
        if (cause == 4 && i == 21) measured -= sign * .012;
        const double y = r.target(request, measured, .01);
        assert(std::abs(y - measured) <= .10000001);
        assert(r.command_kp <= 4.5 && std::abs(y - measured) * r.command_kp <= .45000001);
        if (i == 19 || (cause == 0 && i == 35)) assert(r.command_kp > Gripper::kp);
        if (cause >= 2 && i == 21) {
          assert(r.command_kp == Gripper::kp);
          break;
        }
        if ((cause == 1 && i > 30) || i > 50) assert(r.command_kp == Gripper::kp);
      }
    }
    // A fresh start near the measured 15.69% point is eligible. The
    // mid-stroke and above stay at normal gain in both directions.
    for (double fraction : {.1569, .50}) {
      auto r = right_at_rest(sign);
      const double start = r.closed + fraction * r.span;
      r.hold(start);
      for (int i = 1; i <= 10; ++i)
        r.target(fraction * Gripper::stroke + i * .0004, start, .01);
      assert((r.command_kp > Gripper::kp) == (fraction < .20));
      for (int i = 0; i < 140; ++i) {
        r.target(0., r.reference, .01);
        assert(r.command_kp == Gripper::kp);
      }
      assert(std::abs(r.reference - r.closed) < 1e-8);
    }
    // An initially open right gripper must never gain closing force.
    g.hold(sign * 1.15263);
    for (int i = 0; i < 130; ++i) {
      g.target(0., g.reference, .01);
      assert(g.command_kp == Gripper::kp);
    }
    Gripper left;
    left.configure(sign * .104, sign * 1.160, false);
    left.hold(left.closed);
    for (double end : {.044, 0.}) {
      for (int i = 0; i < 70; ++i) {
        const double start = left.reference;
        left.target(end, start, .01);
        assert(std::abs(left.reference - start) <= .01600001);
        assert(left.command_kp == Gripper::kp);
      }
      assert(std::abs(left.position(left.reference) - end) < 1e-8);
    }
  }
}
