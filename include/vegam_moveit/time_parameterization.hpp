// SPDX-License-Identifier: MIT
#pragma once

#include <cstdint>

#include <moveit/planning_interface/planning_interface.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>

namespace vegam_moveit {
struct Options {
  double sample_period = 0.004;        ///< Output interval in seconds.
  double blend_tolerance = 0.01;       ///< Per-joint rounding tolerance in radians or metres.
  bool require_jerk_limits = false;    ///< Reject groups without jerk limits.
  std::int64_t max_blend_retries = 3;  ///< Extra attempts with halved blend tolerance.
};

/// Return a new timed trajectory. The input is unchanged, including on failure.
/// Throws std::exception on invalid input, planning failure or a failed scene check.
robot_trajectory::RobotTrajectoryPtr parameterize(
    const robot_trajectory::RobotTrajectory& input,
    const planning_interface::MotionPlanRequest& request,
    const planning_scene::PlanningScene& scene, const Options& options = {});
}  // namespace vegam_moveit
