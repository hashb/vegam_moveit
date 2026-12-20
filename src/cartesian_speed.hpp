// SPDX-License-Identifier: MIT
// Cartesian link speed for MotionPlanRequest::max_cartesian_speed.
#pragma once

#include "group_layout.hpp"

#include <functional>

namespace vegam_moveit::detail {
/// Maps (q, qd) to the linear velocity of the speed-limited link in the model frame.
using ToolVelocityFn = std::function<vegam::Vector(const vegam::Vector&, const vegam::Vector&)>;

/// Velocity function for `req.cartesian_speed_limited_link`, or the group's last link if unset.
/// The returned function is thread-safe. Throws std::invalid_argument for an unknown link or one
/// the group does not move.
ToolVelocityFn buildToolVelocityFn(const RobotTrajectory& input, const GroupLayout& layout,
                                   const MotionPlanRequest& req);
}  // namespace vegam_moveit::detail
