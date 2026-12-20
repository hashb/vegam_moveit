// SPDX-License-Identifier: MIT
//
// vegam-backed time parameterization for MoveIt 2.
//
// parameterizeImpl() runs the following pipeline:
//   1. Validate the request and options, and map the planning group onto vegam's joint vector
//      (group_layout): one entry per active joint, with mimic joints derived from their root.
//   2. Resolve effective limits (joint_limits): model bounds + caller overrides, mimic limits
//      folded onto their root joints, then velocity/acceleration scaling. Turn them, plus an
//      optional Cartesian speed limit (cartesian_speed), into vegam constraints (timing).
//   3. Extract the unwound geometric waypoints and require rest-to-rest endpoints (waypoints).
//   4. Blend corners into a C2 path (blending), densely validate it against the scene
//      (path_validation), time it with vegam and check every output sample (timing), then
//      validate the timed trajectory against the scene again.
//   5. If a blend introduced an interior collision, halve the blend tolerances and retry.
#include <vegam_moveit/time_parameterization.hpp>

#include "blending.hpp"
#include "cartesian_speed.hpp"
#include "common.hpp"
#include "group_layout.hpp"
#include "joint_limits.hpp"
#include "path_validation.hpp"
#include "timing.hpp"
#include "waypoints.hpp"

#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace vegam_moveit {
namespace {
using namespace detail;  // The detail modules are this file's building blocks.

constexpr char kSceneFailureAtFixedPoint[] =
    "Trajectory failed scene validation at a fixed endpoint or on an unblended path";

// ---------------------------------------------------------------------------------------------
// Options and request validation
// ---------------------------------------------------------------------------------------------

void requireFiniteNonnegative(double value, const char* name) {
  if (!std::isfinite(value) || value < 0.0)
    throw std::invalid_argument(std::string(name) + " must be finite and nonnegative");
}

void validateOptions(const Options& options) {
  if (options.max_blend_retries < 0)
    throw std::invalid_argument("max_blend_retries must be nonnegative");
  if (!std::isfinite(options.sample_period) || options.sample_period < 1e-9 ||
      !std::isfinite(options.blend_tolerance) || options.blend_tolerance <= 0.0)
    throw std::invalid_argument("Expected a sample period >= 1 ns and a positive blend tolerance");
  requireFiniteNonnegative(options.collinear_tolerance, "collinear_tolerance");
  requireFiniteNonnegative(options.smooth_tolerance, "smooth_tolerance");
  requireFiniteNonnegative(options.rest_velocity_tolerance, "rest_velocity_tolerance");
  const double fraction = options.longest_valid_segment_fraction;
  if (!std::isfinite(fraction) || fraction <= 0.0 || fraction > 1.0)
    throw std::invalid_argument("longest_valid_segment_fraction must be in (0, 1]");
  requireFiniteNonnegative(options.max_solution_segment_length, "max_solution_segment_length");
  if (options.minimum_waypoint_count < 0)
    throw std::invalid_argument("minimum_waypoint_count must be nonnegative");
}

void validateInputs(const RobotTrajectory& input, const MotionPlanRequest* req,
                    const planning_scene::PlanningScene* scene, const Options& options) {
  const auto* group = input.getGroup();
  if (!group || !input.getWayPointCount())
    throw std::invalid_argument("Missing planning group or empty trajectory");
  if (scene && input.getRobotModel() != scene->getRobotModel())
    throw std::invalid_argument("Inconsistent robot model between trajectory and planning scene");
  if (req && !req->group_name.empty() && req->group_name != group->getName())
    throw std::invalid_argument("Inconsistent planning group between request and trajectory");
  validateOptions(options);
  if (req) {
    requireFiniteNonnegative(req->max_cartesian_speed, "max_cartesian_speed");
    if (!req->trajectory_constraints.constraints.empty())
      throw std::invalid_argument("trajectory_constraints are unsupported");
  }
}

// ---------------------------------------------------------------------------------------------
// Scene validation and retries
// ---------------------------------------------------------------------------------------------

/// Checks trajectories against the planning scene and request constraints.
class SceneValidator {
 public:
  SceneValidator(const planning_scene::PlanningScene& scene, const MotionPlanRequest& req,
                 std::string group_name, std::int64_t max_retries)
      : scene_(scene), req_(req), group_name_(std::move(group_name)), max_retries_(max_retries) {}

  bool isPathValid(const RobotTrajectory& trajectory,
                   std::vector<std::size_t>* invalid = nullptr) const {
    return scene_.isPathValid(trajectory, req_.path_constraints, req_.goal_constraints, group_name_,
                              /*verbose=*/false, invalid);
  }

  /// Throws unless the failure is an interior collision that less blending could fix.
  /// MoveIt also reports feasibility and path/goal constraint violations as invalid waypoints.
  void requireRetryable(const RobotTrajectory& checked, const std::vector<std::size_t>& invalid,
                        bool deviates_from_input, std::int64_t retries, double blend) const {
    // Blending cannot move either endpoint or alter an unsimplified collinear path.
    const bool at_endpoint =
        invalid.empty() || invalid.front() == 0 || invalid.back() + 1 == checked.getWayPointCount();
    if (at_endpoint || !deviates_from_input) throw std::runtime_error(kSceneFailureAtFixedPoint);
    const bool collision = std::any_of(invalid.begin(), invalid.end(), [&](std::size_t i) {
      return scene_.isStateColliding(checked.getWayPoint(i), group_name_);
    });
    if (!collision)
      throw std::runtime_error("Blended trajectory failed feasibility or constraint checks");
    if (retries >= max_retries_ || blend * 0.5 == 0.0)
      throw std::runtime_error("Blended path still in collision after " + std::to_string(retries) +
                               " retries");
  }

 private:
  const planning_scene::PlanningScene& scene_;
  const MotionPlanRequest& req_;
  std::string group_name_;
  std::int64_t max_retries_;
};

/// Two copies of the start state, one sample period apart, for inputs that never move.
RobotTrajectoryPtr stationaryTrajectory(const RobotTrajectory& input, const Options& options,
                                        const SceneValidator* validator) {
  RobotState state = restStateFrom(input);
  state.update();
  if (validator) {
    RobotTrajectory check(input.getRobotModel(), input.getGroup());
    check.addSuffixWayPoint(state, 0.0);
    if (!validator->isPathValid(check)) throw std::runtime_error(kSceneFailureAtFixedPoint);
  }
  auto output = std::make_shared<RobotTrajectory>(input.getRobotModel(), input.getGroup());
  output->addSuffixWayPoint(state, 0.0).addSuffixWayPoint(state, options.sample_period);
  return output;
}

/// Shared implementation. `req` and `scene` are either both set (planning-pipeline adapter, with
/// scene validation and retries) or both null (scene-free TimeParameterization interface).
RobotTrajectoryPtr parameterizeImpl(const RobotTrajectory& input, const MotionPlanRequest* req,
                                    const planning_scene::PlanningScene* scene,
                                    const Options& options, double raw_v_scale, double raw_a_scale,
                                    const LimitOverrides& overrides) {
  if (scene && !req) throw std::logic_error("Scene validation requires a motion plan request");
  validateInputs(input, req, scene, options);

  const auto& group = *input.getGroup();
  const double v_scale = effectiveScaling(raw_v_scale);
  const double a_scale = effectiveScaling(raw_a_scale);
  const GroupLayout layout = buildLayout(group);
  const EffectiveLimits limits =
      computeLimits(group, layout, v_scale, a_scale, options.require_jerk_limits, overrides);

  const double max_cartesian_speed = req ? req->max_cartesian_speed : 0.0;
  const ToolVelocityFn tool_velocity =
      max_cartesian_speed > 0.0 ? buildToolVelocityFn(input, layout, *req) : ToolVelocityFn{};
  const vegam::LinearConstraintPtrs constraints =
      buildConstraints(limits, tool_velocity, max_cartesian_speed);

  checkEndpointsAtRest(input, layout, req, options.rest_velocity_tolerance);
  const vegam::Vectors points = extractWaypoints(input, layout, limits);

  std::optional<SceneValidator> validator;
  if (scene) validator.emplace(*scene, *req, group.getName(), options.max_blend_retries);
  const SceneValidator* scene_check = validator ? &*validator : nullptr;

  if (points.size() == 1) return stationaryTrajectory(input, options, scene_check);

  const TimingProblem problem{input,
                              layout,
                              limits,
                              constraints,
                              tool_velocity,
                              max_cartesian_speed,
                              options.sample_period};
  const double max_step = scene_check ? longestValidSegment(layout, options) : 0.0;
  BlendTolerances tol{options.blend_tolerance, options.collinear_tolerance,
                      options.smooth_tolerance};

  for (std::int64_t retries = 0;; ++retries) {
    const CandidatePath candidate = buildCandidatePath(points, limits, tol, retries);
    std::vector<std::size_t> invalid;

    // Validate the dense geometric path before spending time on parameterization.
    if (scene_check) {
      const RobotTrajectory samples =
          samplePathForValidation(input, layout, *candidate.path, options, max_step);
      if (!scene_check->isPathValid(samples, &invalid)) {
        scene_check->requireRetryable(samples, invalid, candidate.deviates_from_input, retries,
                                      tol.blend);
        tol.halve();
        continue;
      }
    }

    RobotTrajectoryPtr output = timePath(problem, points, candidate.path);
    if (!scene_check || scene_check->isPathValid(*output, &invalid)) return output;

    scene_check->requireRetryable(*output, invalid, candidate.deviates_from_input, retries,
                                  tol.blend);
    tol.halve();
  }
}

bool computeTimeStampsImpl(RobotTrajectory& trajectory, const Options& options, double v_scale,
                           double a_scale, const LimitOverrides& overrides) {
  if (trajectory.empty()) return true;
  try {
    trajectory =
        *parameterizeImpl(trajectory, nullptr, nullptr, options, v_scale, a_scale, overrides);
    return true;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("vegam_moveit"), "Vegam time parameterization failed: %s",
                 e.what());
    return false;
  }
}
}  // namespace

robot_trajectory::RobotTrajectoryPtr parameterize(const robot_trajectory::RobotTrajectory& input,
                                                  const planning_interface::MotionPlanRequest& req,
                                                  const planning_scene::PlanningScene& scene,
                                                  const Options& options) {
  return parameterizeImpl(input, &req, &scene, options, req.max_velocity_scaling_factor,
                          req.max_acceleration_scaling_factor, detail::LimitOverrides{});
}

VegamTimeParameterization::VegamTimeParameterization(Options options)
    : options_(std::move(options)) {}

bool VegamTimeParameterization::computeTimeStamps(robot_trajectory::RobotTrajectory& trajectory,
                                                  double max_velocity_scaling_factor,
                                                  double max_acceleration_scaling_factor) const {
  return computeTimeStampsImpl(trajectory, options_, max_velocity_scaling_factor,
                               max_acceleration_scaling_factor, detail::LimitOverrides{});
}

bool VegamTimeParameterization::computeTimeStamps(
    robot_trajectory::RobotTrajectory& trajectory,
    const std::unordered_map<std::string, double>& velocity_limits,
    const std::unordered_map<std::string, double>& acceleration_limits,
    double max_velocity_scaling_factor, double max_acceleration_scaling_factor) const {
  detail::LimitOverrides overrides;
  overrides.velocity_map = &velocity_limits;
  overrides.acceleration_map = &acceleration_limits;
  return computeTimeStampsImpl(trajectory, options_, max_velocity_scaling_factor,
                               max_acceleration_scaling_factor, overrides);
}

bool VegamTimeParameterization::computeTimeStamps(
    robot_trajectory::RobotTrajectory& trajectory,
    const std::vector<moveit_msgs::msg::JointLimits>& joint_limits,
    double max_velocity_scaling_factor, double max_acceleration_scaling_factor) const {
  detail::LimitOverrides overrides;
  overrides.joint_limits = &joint_limits;
  return computeTimeStampsImpl(trajectory, options_, max_velocity_scaling_factor,
                               max_acceleration_scaling_factor, overrides);
}
}  // namespace vegam_moveit
