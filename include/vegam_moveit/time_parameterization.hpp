// SPDX-License-Identifier: MIT
#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include <moveit/planning_interface/planning_interface.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_parameterization.hpp>

namespace vegam_moveit {
struct Options {
  double sample_period = 0.004;        ///< Output interval in seconds.
  double blend_tolerance = 0.01;       ///< Per-joint rounding tolerance in radians or metres.
  /// Per-joint tolerance for collapsing nearly collinear intermediate waypoints before corner
  /// blending (0 keeps all non-duplicate waypoints; clamped to blend_tolerance).
  double collinear_tolerance = 0.005;
  /// Optional per-joint deviation tube (rad or m) for vegam::smoothPath() after blending
  /// (0 disables path smoothing).
  double smooth_tolerance = 0.0;
  /// Max allowed absolute endpoint velocity (rad/s or m/s) treated as rest, absorbing typical
  /// joint_states encoder noise while rejecting moving starts or goals.
  double rest_velocity_tolerance = 1e-3;
  bool require_jerk_limits = false;    ///< Reject groups without jerk limits on every active joint.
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

/// Drop-in trajectory_processing::TimeParameterization implementation backed by vegam.
/// Matches TOTG's scene-free contract for direct callers such as computeCartesianPath and MTC.
class VegamTimeParameterization : public trajectory_processing::TimeParameterization {
 public:
  explicit VegamTimeParameterization(Options options = {});

  const Options& options() const { return options_; }

  bool computeTimeStamps(robot_trajectory::RobotTrajectory& trajectory,
                         double max_velocity_scaling_factor = 1.0,
                         double max_acceleration_scaling_factor = 1.0) const override;

  bool computeTimeStamps(robot_trajectory::RobotTrajectory& trajectory,
                         const std::unordered_map<std::string, double>& velocity_limits,
                         const std::unordered_map<std::string, double>& acceleration_limits,
                         double max_velocity_scaling_factor = 1.0,
                         double max_acceleration_scaling_factor = 1.0) const override;

  bool computeTimeStamps(robot_trajectory::RobotTrajectory& trajectory,
                         const std::vector<moveit_msgs::msg::JointLimits>& joint_limits,
                         double max_velocity_scaling_factor = 1.0,
                         double max_acceleration_scaling_factor = 1.0) const override;

 private:
  Options options_;
};
}  // namespace vegam_moveit
