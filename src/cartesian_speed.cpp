// SPDX-License-Identifier: MIT
#include "cartesian_speed.hpp"

#include <moveit/robot_model/prismatic_joint_model.hpp>
#include <moveit/robot_model/revolute_joint_model.hpp>

#include <memory>
#include <mutex>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vegam_moveit::detail {
namespace {
const LinkModel* speedLimitedLink(const RobotTrajectory& input, const MotionPlanRequest& req) {
  const auto* group = input.getGroup();
  if (req.cartesian_speed_limited_link.empty()) {
    const auto& links = group->getLinkModels();
    if (links.empty())
      throw std::invalid_argument("Planning group has no links for Cartesian speed limit: " +
                                  group->getName());
    return links.back();
  }
  const LinkModel* link = input.getRobotModel()->getLinkModel(req.cartesian_speed_limited_link);
  if (!link)
    throw std::invalid_argument("Unknown cartesian_speed_limited_link: " +
                                req.cartesian_speed_limited_link);
  const auto& updated = group->getUpdatedLinkModelsSet();
  if (updated.find(link) == updated.end())
    throw std::invalid_argument("cartesian_speed_limited_link is not updated by group '" +
                                group->getName() + "': " + link->getName());
  return link;
}

/// A revolute or prismatic group joint between the root and the speed-limited link.
struct ChainJoint {
  const JointModel* joint = nullptr;
  const LinkModel* child_link = nullptr;  ///< Its frame carries the joint axis.
  std::size_t root_index = 0;             ///< vegam joint index driving this joint.
  double factor = 1.0;                    ///< qd_joint = factor * qd[root_index].
};

std::vector<ChainJoint> kinematicChain(const LinkModel* link, const GroupLayout& layout) {
  std::unordered_map<const JointModel*, std::pair<std::size_t, double>> drivers;
  for (std::size_t i = 0; i < layout.active.size(); ++i) {
    drivers.emplace(layout.active[i].joint, std::make_pair(i, 1.0));
  }
  for (const auto& m : layout.mimics) {
    drivers.emplace(m.joint, std::make_pair(m.root_index, m.factor));
  }

  std::vector<ChainJoint> chain;
  for (const LinkModel* cur = link; cur;) {
    const JointModel* parent_joint = cur->getParentJointModel();
    if (!parent_joint) break;
    const auto it = drivers.find(parent_joint);
    const auto type = parent_joint->getType();
    if (it != drivers.end() && (type == JointModel::REVOLUTE || type == JointModel::PRISMATIC)) {
      chain.push_back({parent_joint, cur, it->second.first, it->second.second});
    }
    cur = parent_joint->getParentLinkModel();
  }
  return chain;
}
}  // namespace

ToolVelocityFn buildToolVelocityFn(const RobotTrajectory& input, const GroupLayout& layout,
                                   const MotionPlanRequest& req) {
  const LinkModel* link = speedLimitedLink(input, req);
  std::vector<ChainJoint> chain = kinematicChain(link, layout);

  // vegam may evaluate constraints concurrently; serialize access to the scratch state.
  struct StateCache {
    std::mutex mtx;
    RobotState state;
    explicit StateCache(const RobotState& s) : state(s) {}
  };
  auto cache = std::make_shared<StateCache>(input.getFirstWayPoint());

  return [cache, layout, link, chain = std::move(chain)](const vegam::Vector& q,
                                                         const vegam::Vector& qd) -> vegam::Vector {
    std::lock_guard<std::mutex> lock(cache->mtx);
    RobotState& state = cache->state;
    layout.writeStatePositions(state, q);
    state.updateLinkTransforms();
    const Eigen::Vector3d p_link = state.getGlobalLinkTransform(link).translation();
    Eigen::Vector3d v = Eigen::Vector3d::Zero();
    for (const auto& entry : chain) {
      const double qd_joint = entry.factor * qd[toIndex(entry.root_index)];
      const Eigen::Isometry3d& tf = state.getGlobalLinkTransform(entry.child_link);
      if (entry.joint->getType() == JointModel::REVOLUTE) {
        const auto* revolute = static_cast<const moveit::core::RevoluteJointModel*>(entry.joint);
        const Eigen::Vector3d axis = tf.linear() * revolute->getAxis();
        v += qd_joint * axis.cross(p_link - tf.translation());
      } else {
        const auto* prismatic = static_cast<const moveit::core::PrismaticJointModel*>(entry.joint);
        v += qd_joint * (tf.linear() * prismatic->getAxis());
      }
    }
    return v;
  };
}
}  // namespace vegam_moveit::detail
