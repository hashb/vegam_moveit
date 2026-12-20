// SPDX-License-Identifier: MIT
// Internal declarations shared by the vegam_moveit implementation files (not installed).
#pragma once

#include <vegam/vegam.hpp>

#include <moveit/planning_interface/planning_interface.hpp>
#include <moveit/robot_model/joint_model_group.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>

#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace vegam_moveit::detail {
using moveit::core::JointModel;
using moveit::core::JointModelGroup;
using moveit::core::LinkModel;
using moveit::core::RobotState;
using planning_interface::MotionPlanRequest;
using robot_trajectory::RobotTrajectory;
using robot_trajectory::RobotTrajectoryPtr;

/// Upper bound on the number of sampled intervals, for both scene validation and output.
inline constexpr std::size_t kMaxValidationIntervals = 100000;
inline constexpr double kInf = std::numeric_limits<double>::infinity();
/// Tolerance for joint positions (bounds, duplicate motion) in rad or m.
inline constexpr double kPositionTolerance = 1e-9;

inline Eigen::Index toIndex(std::size_t i) { return static_cast<Eigen::Index>(i); }

/// View of path parameters (or any doubles) as a vegam vector.
inline vegam::Vector toVector(const std::vector<double>& values) {
  return Eigen::Map<const vegam::Vector>(values.data(), toIndex(values.size()));
}

[[noreturn]] inline void throwValidationBudgetExceeded(const std::string& what) {
  throw std::invalid_argument(what + " exceeds the " + std::to_string(kMaxValidationIntervals) +
                              "-interval validation budget");
}

/// Copy of the first waypoint with zero velocities and accelerations.
inline RobotState restStateFrom(const RobotTrajectory& trajectory) {
  RobotState state(trajectory.getFirstWayPoint());
  state.zeroVelocities();
  state.zeroAccelerations();
  return state;
}
}  // namespace vegam_moveit::detail
