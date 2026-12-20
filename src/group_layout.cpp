// SPDX-License-Identifier: MIT
#include "group_layout.hpp"

#include <cmath>
#include <unordered_map>

namespace vegam_moveit::detail {
namespace {
struct MimicRoot {
  const JointModel* joint = nullptr;
  double factor = 1.0;
  double offset = 0.0;
};

/// Follow a (possibly chained) mimic joint to its root, composing the affine relation.
MimicRoot resolveMimicRoot(const JointModel& mimic, std::size_t max_hops) {
  MimicRoot root{mimic.getMimic(), mimic.getMimicFactor(), mimic.getMimicOffset()};
  std::size_t hops = 0;
  while (root.joint && root.joint->getMimic()) {
    if (++hops > max_hops)
      throw std::invalid_argument("Cyclic mimic joint chain: " + mimic.getName());
    root.offset += root.factor * root.joint->getMimicOffset();
    root.factor *= root.joint->getMimicFactor();
    root.joint = root.joint->getMimic();
  }
  if (!std::isfinite(root.factor) || !std::isfinite(root.offset))
    throw std::invalid_argument("Non-finite mimic joint parameters: " + mimic.getName());
  return root;
}
}  // namespace

void GroupLayout::writeStatePositions(RobotState& state, const vegam::Vector& q) const {
  for (std::size_t i = 0; i < active.size(); ++i) {
    state.setVariablePosition(active[i].var_index, q[toIndex(i)]);
  }
  for (const auto& m : mimics) {
    state.setVariablePosition(m.var_index, m.factor * q[toIndex(m.root_index)] + m.offset);
  }
}

void GroupLayout::writeStateDerivatives(RobotState& state, const vegam::Vector& qd,
                                        const vegam::Vector& qdd) const {
  for (std::size_t i = 0; i < active.size(); ++i) {
    state.setVariableVelocity(active[i].var_index, qd[toIndex(i)]);
    state.setVariableAcceleration(active[i].var_index, qdd[toIndex(i)]);
  }
  for (const auto& m : mimics) {
    const auto root = toIndex(m.root_index);
    state.setVariableVelocity(m.var_index, m.factor * qd[root]);
    state.setVariableAcceleration(m.var_index, m.factor * qdd[root]);
  }
}

GroupLayout buildLayout(const JointModelGroup& group) {
  const auto& active_joints = group.getActiveJointModels();
  if (active_joints.empty())
    throw std::invalid_argument("Planning group has no active joints: " + group.getName());

  GroupLayout layout;
  std::unordered_map<const JointModel*, std::size_t> active_indices;
  active_indices.reserve(active_joints.size());
  layout.active.reserve(active_joints.size());
  for (const auto* joint : active_joints) {
    if (joint->getVariableCount() != 1)
      throw std::invalid_argument("Unsupported multi-DOF joint: " + joint->getName());
    active_indices.emplace(joint, layout.active.size());
    layout.active.push_back({joint, joint->getVariableNames().front(),
                             static_cast<int>(joint->getFirstVariableIndex())});
  }

  const auto& mimic_joints = group.getMimicJointModels();
  const std::size_t max_hops = group.getJointModels().size();
  layout.mimics.reserve(mimic_joints.size());
  for (const auto* mimic : mimic_joints) {
    if (mimic->getVariableCount() != 1)
      throw std::invalid_argument("Unsupported multi-DOF mimic joint: " + mimic->getName());
    const MimicRoot root = resolveMimicRoot(*mimic, max_hops);
    const auto it = active_indices.find(root.joint);
    if (it == active_indices.end())
      throw std::invalid_argument("Mimic joint references a joint outside the active group: " +
                                  mimic->getName());
    layout.mimics.push_back({mimic, mimic->getVariableNames().front(),
                             static_cast<int>(mimic->getFirstVariableIndex()), it->second,
                             root.factor, root.offset});
  }

  if (layout.active.size() + layout.mimics.size() != group.getVariableCount())
    throw std::invalid_argument("Unsupported passive or non-active variables in planning group: " +
                                group.getName());
  return layout;
}
}  // namespace vegam_moveit::detail
