// SPDX-License-Identifier: MIT
#include "waypoints.hpp"

#include <vegam/geometric_path/piecewise_poly_path.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

namespace vegam_moveit::detail {
namespace {
/// The output copies the first full state, so any motion outside the group would be discarded.
void rejectMotionOutsideGroup(const RobotTrajectory& input) {
  const auto* group = input.getGroup();
  for (const auto* joint : input.getRobotModel()->getActiveJointModels()) {
    if (group->hasJointModel(joint->getName())) continue;
    const auto* start = input.getFirstWayPoint().getJointPositions(joint);
    for (std::size_t i = 1; i < input.getWayPointCount(); ++i) {
      const double moved = joint->distance(start, input.getWayPoint(i).getJointPositions(joint));
      if (!(moved <= kPositionTolerance))
        throw std::invalid_argument("Motion outside the planning group: " + joint->getName());
    }
  }
}
}  // namespace

void checkEndpointsAtRest(const RobotTrajectory& input, const GroupLayout& layout,
                          const MotionPlanRequest* req, double rest_tol) {
  const sensor_msgs::msg::JointState* start = req ? &req->start_state.joint_state : nullptr;
  if (start && start->velocity.empty()) start = nullptr;
  if (start && start->name.size() != start->velocity.size())
    throw std::invalid_argument("Malformed start state velocities");

  auto atRest = [rest_tol](double speed) { return std::abs(speed) <= rest_tol; };
  auto checkVariable = [&](const std::string& name) {
    for (const auto* state : {&input.getFirstWayPoint(), &input.getLastWayPoint()}) {
      if (state->hasVelocities() && !atRest(state->getVariableVelocity(name)))
        throw std::invalid_argument("Only rest-to-rest motions are supported: " + name);
    }
    if (start) {
      const auto it = std::find(start->name.begin(), start->name.end(), name);
      if (it != start->name.end() && !atRest(start->velocity[it - start->name.begin()]))
        throw std::invalid_argument("Nonzero requested start velocity: " + name);
    }
  };
  for (const auto& a : layout.active) checkVariable(a.name);
  for (const auto& m : layout.mimics) checkVariable(m.name);
}

vegam::Vectors extractWaypoints(const RobotTrajectory& input, const GroupLayout& layout,
                                const EffectiveLimits& lim) {
  // unwind() mutates the underlying states, which a shallow trajectory copy would share.
  RobotTrajectory path(input, /*deepcopy=*/true);
  path.unwind(input.getFirstWayPoint());
  rejectMotionOutsideGroup(input);

  const auto* group = path.getGroup();
  vegam::Vectors points;
  points.reserve(path.getWayPointCount());
  for (std::size_t i = 0; i < path.getWayPointCount(); ++i) {
    const auto& state = path.getWayPoint(i);
    const std::string where = "waypoint " + std::to_string(i);
    if (!state.satisfiesBounds(group, kPositionTolerance))
      throw std::invalid_argument("Invalid joint positions at " + where);
    vegam::Vector q(toIndex(layout.dof()));
    for (std::size_t j = 0; j < layout.active.size(); ++j) {
      const auto idx = toIndex(j);
      const double value = state.getVariablePosition(layout.active[j].var_index);
      if (!std::isfinite(value)) throw std::invalid_argument("Invalid joint positions at " + where);
      if (value < lim.pos_lo[idx] - kPositionTolerance ||
          value > lim.pos_hi[idx] + kPositionTolerance)
        throw std::invalid_argument("Joint position violates effective limits at " + where + ": " +
                                    layout.active[j].name);
      q[idx] = std::clamp(value, lim.pos_lo[idx], lim.pos_hi[idx]);
    }
    points.push_back(std::move(q));
  }
  return vegam::removeDuplicateWaypoints(points);
}
}  // namespace vegam_moveit::detail
