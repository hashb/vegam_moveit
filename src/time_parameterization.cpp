// SPDX-License-Identifier: MIT
#include <vegam_moveit/time_parameterization.hpp>

#include <vegam/all.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace vegam_moveit {
namespace {
using moveit::core::JointModelGroup;
using moveit::core::RobotState;
using planning_interface::MotionPlanRequest;
using robot_trajectory::RobotTrajectory;

double scaling(double value) {
  // MoveIt interprets the default, zero, as no scaling.
  if (value == 0.0) return 1.0;
  if (!(value > 0.0 && value <= 1.0))
    throw std::invalid_argument("Scaling factors must be in [0, 1]");
  return value;
}

bool validBounds(double lower, double upper) {
  return std::isfinite(lower) && std::isfinite(upper) && lower < 0 && upper > 0;
}

vegam::LinearConstraintPtrs limits(const JointModelGroup& group, const MotionPlanRequest& req,
                                   bool require_jerk) {
  const auto& joints = group.getActiveJointModels();
  const auto n = joints.size();
  if (!n || !group.getMimicJointModels().empty())
    throw std::invalid_argument("Expected an active group without mimic joints");

  const double v = scaling(req.max_velocity_scaling_factor);
  const double a = scaling(req.max_acceleration_scaling_factor);
  vegam::Vector vmin(n), vmax(n), amin(n), amax(n), jmin(n), jmax(n);
  std::size_t jerk_count = 0;
  for (std::size_t i = 0; i < n; ++i) {
    const auto& joint = *joints[i];
    if (joint.getVariableCount() != 1)
      throw std::invalid_argument("Unsupported multi-DOF joint: " + joint.getName());
    const auto& b = joint.getVariableBounds().front();
    if (!b.velocity_bounded_ || !validBounds(b.min_velocity_, b.max_velocity_) ||
        !b.acceleration_bounded_ || !validBounds(b.min_acceleration_, b.max_acceleration_))
      throw std::invalid_argument("Missing or invalid velocity/acceleration limits: " +
                                  joint.getName());
    vmin[i] = v * b.min_velocity_;
    vmax[i] = v * b.max_velocity_;
    amin[i] = a * b.min_acceleration_;
    amax[i] = a * b.max_acceleration_;
    if (b.jerk_bounded_) {
      if (!validBounds(b.min_jerk_, b.max_jerk_))
        throw std::invalid_argument("Invalid jerk limits: " + joint.getName());
      jmin[i] = b.min_jerk_;
      jmax[i] = b.max_jerk_;
      ++jerk_count;
    }
  }
  if ((require_jerk || jerk_count != 0) && jerk_count != n)
    throw std::invalid_argument("Set jerk limits for every active joint in joint_limits.yaml");

  vegam::LinearConstraintPtrs constraints{
      std::make_shared<vegam::constraint::JointVelocity>(vmin, vmax),
      std::make_shared<vegam::constraint::JointAcceleration>(amin, amax)};
  if (jerk_count) constraints.push_back(std::make_shared<vegam::constraint::JointJerk>(jmin, jmax));
  return constraints;
}

// Vegam enforces limits on its own grid. Also check the samples used by MoveIt.
void checkSample(const JointModelGroup& group, const MotionPlanRequest& req,
                 const vegam::Vector& velocity, const vegam::Vector& acceleration,
                 const vegam::Vector& jerk) {
  const double v = scaling(req.max_velocity_scaling_factor);
  const double a = scaling(req.max_acceleration_scaling_factor);
  auto inside = [](double x, double lo, double hi) {
    constexpr double margin = 1e-6;
    return x >= lo * (1 + margin) && x <= hi * (1 + margin);
  };
  const auto& joints = group.getActiveJointModels();
  for (std::size_t j = 0; j < joints.size(); ++j) {
    const auto& b = joints[j]->getVariableBounds().front();
    if (!inside(velocity[j], v * b.min_velocity_, v * b.max_velocity_) ||
        !inside(acceleration[j], a * b.min_acceleration_, a * b.max_acceleration_) ||
        (b.jerk_bounded_ && !inside(jerk[j], b.min_jerk_, b.max_jerk_)))
      throw std::runtime_error("Sampled motion exceeds limits for " + joints[j]->getName());
  }
}

void checkEndpoints(const RobotTrajectory& input, const MotionPlanRequest& req) {
  const auto& start = req.start_state.joint_state;
  if (!start.velocity.empty() && start.name.size() != start.velocity.size())
    throw std::invalid_argument("Malformed start state velocities");
  auto atRest = [](double speed) { return std::abs(speed) <= 1e-6; };
  for (const auto& name : input.getGroup()->getVariableNames()) {
    for (const auto* state : {&input.getFirstWayPoint(), &input.getLastWayPoint()}) {
      if (state->hasVelocities() && !atRest(state->getVariableVelocity(name)))
        throw std::invalid_argument("Only rest-to-rest motions are supported: " + name);
    }
    if (!start.velocity.empty()) {
      const auto it = std::find(start.name.begin(), start.name.end(), name);
      if (it != start.name.end() && !atRest(start.velocity[it - start.name.begin()]))
        throw std::invalid_argument("Nonzero requested start velocity: " + name);
    }
  }
}

vegam::Vectors waypoints(const RobotTrajectory& input) {
  // unwind() mutates the underlying states, which a normal trajectory copy shares.
  RobotTrajectory path(input, true);
  path.unwind(input.getFirstWayPoint());
  const auto* group = path.getGroup();
  // The output copies the first full state. Reject any motion this would discard.
  for (const auto* joint : input.getRobotModel()->getActiveJointModels()) {
    if (group->hasJointModel(joint->getName())) continue;
    const auto* start = input.getFirstWayPoint().getJointPositions(joint);
    for (std::size_t i = 1; i < input.getWayPointCount(); ++i) {
      if (joint->distance(start, input.getWayPoint(i).getJointPositions(joint)) > 1e-9)
        throw std::invalid_argument("Motion outside the planning group: " + joint->getName());
    }
  }
  vegam::Vectors points;
  points.reserve(path.getWayPointCount());
  for (std::size_t i = 0; i < path.getWayPointCount(); ++i) {
    const auto& state = path.getWayPoint(i);
    vegam::Vector q(group->getVariableCount());
    state.copyJointGroupPositions(group, q);
    if (!q.allFinite() || !state.satisfiesBounds(group, 1e-9))
      throw std::invalid_argument("Invalid joint positions at waypoint " + std::to_string(i));
    points.push_back(std::move(q));
  }
  return vegam::removeDuplicateWaypoints(points);
}

void buildCandidate(const RobotTrajectory& input, const MotionPlanRequest& req,
                    const vegam::Vectors& points, const vegam::LinearConstraintPtrs& constraints,
                    double period, double tolerance, RobotTrajectory& output,
                    RobotTrajectory& validation) {
  const auto* group = input.getGroup();
  RobotState state(input.getFirstWayPoint());
  state.zeroVelocities();
  state.zeroAccelerations();

  if (points.size() == 1) {
    // A stationary request still needs a valid controller interval.
    output.addSuffixWayPoint(state, 0).addSuffixWayPoint(state, period);
    validation = output;
  } else {
    const auto path = vegam::PiecewisePolyPath::blendedWaypoints(points, tolerance);
    vegam::PlanOptions settings;
    settings.cycle_time = period;
    settings.enforcement.tolerance = 1e-9;
    const auto result = vegam::plan(path, constraints, settings);
    if (!result.ok()) throw std::runtime_error(result.message);

    // Check the actual polynomial between output samples too, even for slow controllers.
    // Use an integer subdivision to retain the original controller ticks.
    const double subdivisions = std::max(2.0, std::ceil(period / 0.005));
    const double dt = period / subdivisions;
    if (subdivisions > 100000 || result.trajectory->duration() / dt > 100000)
      throw std::invalid_argument("Motion exceeds the 100000-interval validation budget");
    vegam::Vector times;
    vegam::Vectors q, qd, qdd, qddd;
    result.trajectory->sampleAtCycle(dt, times, q, qd, qdd, qddd);
    double previous = 0;
    for (Eigen::Index i = 0; i < times.size(); ++i) {
      checkSample(*group, req, qd[i], qdd[i], qddd[i]);
      if (!q[i].allFinite()) throw std::runtime_error("Non-finite trajectory sample");
      state.setJointGroupPositions(group, q[i]);
      state.setJointGroupVelocities(group, qd[i]);
      state.setJointGroupAccelerations(group, qdd[i]);
      state.update();
      if (!state.satisfiesBounds(group, 1e-9))
        throw std::runtime_error("Joint bounds violated on the blended path");
      validation.addSuffixWayPoint(state, i ? times[i] - times[i - 1] : 0);
      if (i % static_cast<Eigen::Index>(subdivisions) == 0 || i + 1 == times.size()) {
        output.addSuffixWayPoint(validation.getLastWayPointPtr(), times[i] - previous);
        previous = times[i];
      }
    }
  }
}
}  // namespace

robot_trajectory::RobotTrajectoryPtr parameterize(const RobotTrajectory& input,
                                                  const MotionPlanRequest& req,
                                                  const planning_scene::PlanningScene& scene,
                                                  const Options& options) {
  const auto* group = input.getGroup();
  if (!group || !input.getWayPointCount() || input.getRobotModel() != scene.getRobotModel() ||
      (!req.group_name.empty() && req.group_name != group->getName()))
    throw std::invalid_argument("Missing trajectory or inconsistent robot model/planning group");
  if (options.max_blend_retries < 0)
    throw std::invalid_argument("max_blend_retries must be nonnegative");
  if (!std::isfinite(options.sample_period) || options.sample_period < 1e-9 ||
      !std::isfinite(options.blend_tolerance) || options.blend_tolerance <= 0)
    throw std::invalid_argument("Expected a sample period >= 1 ns and a positive blend tolerance");

  if (!std::isfinite(req.max_cartesian_speed) || req.max_cartesian_speed > 0 ||
      !req.trajectory_constraints.constraints.empty())
    throw std::invalid_argument("Cartesian speed and trajectory constraints are unsupported");

  const auto constraints = limits(*group, req, options.require_jerk_limits);
  checkEndpoints(input, req);
  const auto points = waypoints(input);
  double tolerance = options.blend_tolerance;
  for (std::int64_t retries = 0;; ++retries) {
    // Always start from the planner's waypoints, never from a preceding blend.
    auto output = std::make_shared<RobotTrajectory>(input.getRobotModel(), group);
    RobotTrajectory validation(input.getRobotModel(), group);
    buildCandidate(input, req, points, constraints, options.sample_period, tolerance, *output,
                   validation);

    std::vector<std::size_t> invalid;
    if (scene.isPathValid(validation, req.path_constraints, req.goal_constraints, group->getName(),
                          false, &invalid))
      return output;

    // MoveIt also reports feasibility and path/goal violations as invalid waypoints.
    // Blending cannot move either endpoint or alter a path without a corner.
    if (invalid.empty() || invalid.front() == 0 ||
        invalid.back() + 1 == validation.getWayPointCount() || points.size() < 3)
      throw std::runtime_error(
          "Trajectory failed scene validation at a fixed endpoint or on an unblended path");
    const bool collision = std::any_of(invalid.begin(), invalid.end(), [&](std::size_t i) {
      return scene.isStateColliding(validation.getWayPoint(i), group->getName());
    });
    if (!collision)
      throw std::runtime_error("Blended trajectory failed feasibility or constraint checks");
    if (retries >= options.max_blend_retries || tolerance * 0.5 == 0)
      throw std::runtime_error("Blended path still in collision after " + std::to_string(retries) +
                               " retries");
    tolerance *= 0.5;
  }
}
}  // namespace vegam_moveit
