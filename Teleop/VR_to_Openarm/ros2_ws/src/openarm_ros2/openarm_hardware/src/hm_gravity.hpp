// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

namespace openarm_hardware::hm {

// Fixed-base, two arms and their stock grippers. Use the robot_description
// loaded by ros2_control so the hand masses and mounting frames match MoveIt.
class Gravity {
 public:
  using Values = std::array<double, 16>;

  Gravity(const std::string& xml, const std::array<std::string, 16>& names) {
    pinocchio::urdf::buildModelFromXML(xml, model_, false, true);  // include mimic joints
    if (model_.nq != 16 || model_.nv != 16)
      throw std::runtime_error("expected two 7-axis arms and two independent finger positions");
    for (size_t j = 0; j < names.size(); ++j) {
      const auto& name = names[j];
      if (!model_.existJointName(name))
        throw std::runtime_error("missing gravity joint " + name);
      const auto& joint = model_.joints[model_.getJointId(name)];
      if (joint.nq() != 1 || joint.nv() != 1)
        throw std::runtime_error("invalid gravity joint " + name);
      iq_[j] = joint.idx_q();
      iv_[j] = joint.idx_v();
    }
    data_ = pinocchio::Data(model_);
    q_.setZero(model_.nq);
  }

  // Joint-side radians and single-finger metres. The URDF already contains
  // both mirrored axes. No motor ratio or extra sign conversion is needed.
  Values compute(const Values& measured) {
    for (size_t j = 0; j < measured.size(); ++j) q_[iq_[j]] = measured[j];
    if (!q_.allFinite()) throw std::runtime_error("non-finite HM gravity input");
    pinocchio::computeGeneralizedGravity(model_, data_, q_);
    if (!data_.g.allFinite()) throw std::runtime_error("non-finite HM gravity torque");
    Values result{};
    for (size_t j = 0; j < result.size(); ++j)
      if (j % 8 != 7) result[j] = data_.g[iv_[j]];
    return result;
  }

 private:
  pinocchio::Model model_;
  pinocchio::Data data_;
  Eigen::VectorXd q_;
  std::array<int, 16> iq_{}, iv_{};
};
}  // namespace openarm_hardware::hm
