// SPDX-License-Identifier: MIT
// Time parameterization of a geometric path with vegam, sampled on MoveIt's output grid.
#pragma once

#include "cartesian_speed.hpp"
#include "group_layout.hpp"
#include "joint_limits.hpp"

namespace vegam_moveit::detail {
/// Joint velocity, acceleration and (if any joint has one) jerk constraints, plus the Cartesian
/// speed constraint when `tool_velocity` is set.
vegam::LinearConstraintPtrs buildConstraints(const EffectiveLimits& lim,
                                             const ToolVelocityFn& tool_velocity,
                                             double max_cartesian_speed);

/// Everything needed to time a path. Holds references to the caller's objects, so it must not
/// outlive the parameterize() call that created it.
struct TimingProblem {
  const RobotTrajectory& input;
  const GroupLayout& layout;
  const EffectiveLimits& limits;
  const vegam::LinearConstraintPtrs& constraints;
  const ToolVelocityFn& tool_velocity;
  double max_cartesian_speed;
  double sample_period;
};

/// Time `path` with vegam and sample it every `sample_period` seconds. Every sample is checked
/// against the limits; throws std::runtime_error if vegam fails or a sample violates a limit.
/// `points` are the waypoints `path` was built from (used for stationary motions).
RobotTrajectoryPtr timePath(const TimingProblem& problem, const vegam::Vectors& points,
                            const vegam::PiecewisePolyPathPtr& path);
}  // namespace vegam_moveit::detail
