// SPDX-License-Identifier: MIT
// Mapping between a MoveIt planning group and vegam's joint vector.
#pragma once

#include "common.hpp"

#include <string>
#include <vector>

namespace vegam_moveit::detail {
/// vegam solves over the group's active joints, one vector entry each. Mimic joints are not part
/// of the vector; their values are derived from their root active joint.
struct GroupLayout {
  struct ActiveJoint {
    const JointModel* joint = nullptr;
    std::string name;
    int var_index = -1;  ///< Index into RobotState variables.
  };
  /// q_mimic = factor * q[root_index] + offset, with chained mimics already flattened.
  struct MimicJoint {
    const JointModel* joint = nullptr;
    std::string name;
    int var_index = -1;
    std::size_t root_index = 0;  ///< Index into `active`.
    double factor = 1.0;
    double offset = 0.0;
  };
  std::vector<ActiveJoint> active;
  std::vector<MimicJoint> mimics;

  std::size_t dof() const { return active.size(); }

  /// Write active and mimic joint positions for the vegam joint vector `q`.
  void writeStatePositions(RobotState& state, const vegam::Vector& q) const;
  /// Write active and mimic joint velocities and accelerations.
  void writeStateDerivatives(RobotState& state, const vegam::Vector& qd,
                             const vegam::Vector& qdd) const;
};

/// Throws std::invalid_argument for multi-DOF, passive or out-of-group mimic joints.
GroupLayout buildLayout(const JointModelGroup& group);
}  // namespace vegam_moveit::detail
