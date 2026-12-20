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
  /// Per-joint tolerance for collapsing nearly collinear intermediate waypoints before corner
  /// blending (0 keeps all non-duplicate waypoints).
  double collinear_tolerance = 1e-6;
  /// Optional per-joint deviation tube (rad or m) for vegam::smoothPath() after blending
  /// (0 disables path smoothing).
  double smooth_tolerance = 0.0;
  bool require_jerk_limits = false;    ///< Reject groups without jerk limits.
  std::int64_t max_blend_retries = 3;  ///< Extra attempts with halved blend tolerance.
  /// Max joint-space step for pre-parameterization collision checking, as a fraction of the
  /// group's maximum extent (matches OMPL's longest_valid_segment_fraction).
  double longest_valid_segment_fraction = 0.01;
  /// Optional cap on the joint-space collision-checking step (0 = unset, matches MoveIt's
  /// max_solution_segment_length).
  double max_solution_segment_length = 0.0;
  /// Minimum states sampled along a non-stationary path for collision checking (matches
  /// MoveIt's minimum_waypoint_count).
  std::int64_t minimum_waypoint_count = 2;
};

/// Return a new timed trajectory. The input is unchanged, including on failure.
/// Throws std::exception on invalid input, planning failure or a failed scene check.
robot_trajectory::RobotTrajectoryPtr parameterize(
    const robot_trajectory::RobotTrajectory& input,
    const planning_interface::MotionPlanRequest& request,
    const planning_scene::PlanningScene& scene, const Options& options = {});
}  // namespace vegam_moveit
