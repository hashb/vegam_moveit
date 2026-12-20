// SPDX-License-Identifier: MIT
// Extraction and checking of the planner's geometric waypoints.
#pragma once

#include "group_layout.hpp"
#include "joint_limits.hpp"

namespace vegam_moveit::detail {
/// vegam produces rest-to-rest motions: throws std::invalid_argument if the trajectory endpoints
/// or the requested start state move faster than `rest_tol`.
void checkEndpointsAtRest(const RobotTrajectory& input, const GroupLayout& layout,
                          const MotionPlanRequest* req, double rest_tol);

/// Unwound, bound-checked active joint positions with consecutive duplicates removed.
/// The input is not modified. Throws std::invalid_argument for invalid positions or motion of
/// joints outside the planning group.
vegam::Vectors extractWaypoints(const RobotTrajectory& input, const GroupLayout& layout,
                                const EffectiveLimits& lim);
}  // namespace vegam_moveit::detail
