// SPDX-License-Identifier: MIT
// Dense sampling of blended geometric paths for planning-scene validation.
#pragma once

#include "group_layout.hpp"

#include <vegam_moveit/time_parameterization.hpp>

namespace vegam_moveit::detail {
/// Max weighted-L1 joint step between collision-checked states, matching OMPL's planning context
/// (longest_valid_segment_fraction, capped by max_solution_segment_length).
double longestValidSegment(const GroupLayout& layout, const Options& options);

/// Densely sample the geometric path so collision checking sees states at most `max_step` apart
/// in MoveIt's weighted L1 joint metric (matching
/// ModelBasedPlanningContext::interpolateSolution()), including every breakpoint, blend apex and
/// input waypoint, and at least options.minimum_waypoint_count states.
RobotTrajectory samplePathForValidation(const RobotTrajectory& input, const GroupLayout& layout,
                                        const vegam::PiecewisePolyPath& path,
                                        const Options& options, double max_step);
}  // namespace vegam_moveit::detail
