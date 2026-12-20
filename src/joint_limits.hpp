// SPDX-License-Identifier: MIT
// Effective per-joint limits: model bounds, caller overrides, mimic folding and scaling.
#pragma once

#include "group_layout.hpp"

#include <moveit_msgs/msg/joint_limits.hpp>

#include <cmath>
#include <string>
#include <unordered_map>
#include <vector>

namespace vegam_moveit::detail {
/// Caller-supplied limit overrides, matching the three computeTimeStamps() overloads.
struct LimitOverrides {
  const std::unordered_map<std::string, double>* velocity_map = nullptr;
  const std::unordered_map<std::string, double>* acceleration_map = nullptr;
  const std::vector<moveit_msgs::msg::JointLimits>* joint_limits = nullptr;
};

/// Limits per active joint (vegam vector order). Unbounded jerk/position entries are +-infinity.
struct EffectiveLimits {
  vegam::Vector vmin, vmax;
  vegam::Vector amin, amax;
  vegam::Vector jmin, jmax;
  vegam::Vector pos_lo, pos_hi;
  bool any_jerk = false;
  bool all_jerk = true;
  bool any_pos_bound = false;

  bool hasJerkLimit(Eigen::Index i) const {
    return std::isfinite(jmin[i]) && std::isfinite(jmax[i]);
  }
};

/// MoveIt treats a scaling factor of zero (the message default) as "no scaling".
/// Throws std::invalid_argument outside [0, 1].
double effectiveScaling(double value);

/// Throws std::invalid_argument for missing, invalid or incompatible limits, or when
/// `require_jerk` is set and an active joint has no jerk limit.
EffectiveLimits computeLimits(const JointModelGroup& group, const GroupLayout& layout,
                              double v_scale, double a_scale, bool require_jerk,
                              const LimitOverrides& overrides);
}  // namespace vegam_moveit::detail
