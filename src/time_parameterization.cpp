// SPDX-License-Identifier: MIT
#include <vegam_moveit/time_parameterization.hpp>

#include <vegam/all.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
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

constexpr std::size_t kMaxValidationIntervals = 100000;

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
  if (group.getVariableCount() != n)
    throw std::invalid_argument("Unsupported passive or non-active variables in planning group: " +
                                group.getName());
  if ((require_jerk || jerk_count != 0) && jerk_count != n)
    throw std::invalid_argument("Set jerk limits for every active joint in joint_limits.yaml");

  using vegam::constraint::Limits;
  vegam::LinearConstraintPtrs constraints{
      std::make_shared<vegam::constraint::JointVelocity>(Limits(vmin, vmax)),
      std::make_shared<vegam::constraint::JointAcceleration>(Limits(amin, amax))};
  if (jerk_count)
    constraints.push_back(std::make_shared<vegam::constraint::JointJerk>(Limits(jmin, jmax)));
  return constraints;
}

// Vegam enforces limits on its own grid. Also check the samples used by MoveIt.
void checkSample(const JointModelGroup& group, double v_scale, double a_scale,
                 const vegam::Vector& velocity, const vegam::Vector& acceleration,
                 const vegam::Vector& jerk) {
  auto inside = [](double x, double lo, double hi) {
    constexpr double margin = 1e-6;
    return x >= lo * (1 + margin) && x <= hi * (1 + margin);
  };
  const auto& joints = group.getActiveJointModels();
  for (std::size_t j = 0; j < joints.size(); ++j) {
    const auto& b = joints[j]->getVariableBounds().front();
    if (!inside(velocity[j], v_scale * b.min_velocity_, v_scale * b.max_velocity_) ||
        !inside(acceleration[j], a_scale * b.min_acceleration_, a_scale * b.max_acceleration_) ||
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
      if (!(joint->distance(start, input.getWayPoint(i).getJointPositions(joint)) <= 1e-9))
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

bool isBlendPiece(const vegam::PiecewisePolyPath& path, std::size_t piece) {
  const int degree = path.degree();
  if (degree < 2) return false;
  return path.segmentCoefficients(piece).topRows(degree - 1).cwiseAbs().maxCoeff() > 0.0;
}

bool hasBlendedCorner(const vegam::PiecewisePolyPath& path) {
  for (std::size_t k = 0; k < path.numSegments(); ++k) {
    if (isBlendPiece(path, k)) return true;
  }
  return false;
}

double longestValidSegment(const JointModelGroup& group, const Options& options) {
  double extent = 0.0;
  for (const auto* joint : group.getActiveJointModels()) {
    const double factor = joint->getDistanceFactor();
    if (!std::isfinite(factor) || factor < 0.0)
      throw std::invalid_argument("Invalid joint distance factor: " + joint->getName());
    const double e = joint->getMaximumExtent() * factor;
    if (!std::isfinite(e)) {
      extent = std::numeric_limits<double>::infinity();
      break;
    }
    extent += e;
  }
  double step = std::isfinite(extent) && extent > 0.0
                    ? extent * options.longest_valid_segment_fraction
                    : std::numeric_limits<double>::infinity();
  if (options.max_solution_segment_length > 0.0) {
    step = std::min(step, options.max_solution_segment_length);
  }
  if (!std::isfinite(step) || step <= 0.0) {
    throw std::invalid_argument(
        "Cannot determine collision-checking step from unbounded joint limits; set "
        "max_solution_segment_length");
  }
  return step;
}

double weightedTangentNorm(const JointModelGroup& group, const vegam::Vector& v0,
                           const vegam::Vector& v1) {
  const auto& joints = group.getActiveJointModels();
  double sum = 0.0;
  for (std::size_t j = 0; j < joints.size(); ++j) {
    sum += joints[j]->getDistanceFactor() * std::max(std::abs(v0[j]), std::abs(v1[j]));
  }
  return sum;
}

// Densely sample the geometric path before time parameterization so collision checking evaluates
// states spaced at most `max_step` apart in MoveIt's weighted L1 joint metric (matching
// ModelBasedPlanningContext::interpolateSolution()), while also preserving every breakpoint,
// blend midpoint (corner apex), and input waypoint position.
void samplePathForValidation(const RobotTrajectory& input, const vegam::PiecewisePolyPath& path,
                             const Options& options, double max_step, RobotTrajectory& samples) {
  const auto* group = input.getGroup();
  const auto& breaks = path.breakpoints();
  const double s_start = breaks.front();
  const double s_end = breaks.back();
  const double s_span = s_end - s_start;

  std::vector<double> raw_anchors;
  raw_anchors.reserve(breaks.size() * 2 + static_cast<std::size_t>(path.waypointPositions().size()));
  for (std::size_t k = 0; k < path.numSegments(); ++k) {
    raw_anchors.push_back(breaks[k]);
    if (isBlendPiece(path, k)) {
      // Always include each C2 blend's midpoint (maximum corner deviation).
      raw_anchors.push_back(0.5 * (breaks[k] + breaks[k + 1]));
    }
  }
  raw_anchors.push_back(s_end);
  for (Eigen::Index i = 0; i < path.waypointPositions().size(); ++i) {
    raw_anchors.push_back(std::clamp(path.waypointPositions()[i], s_start, s_end));
  }
  std::sort(raw_anchors.begin(), raw_anchors.end());

  const double merge_tol = 1e-12 * s_span;
  std::vector<double> anchors;
  anchors.reserve(raw_anchors.size());
  anchors.push_back(s_start);
  for (double s : raw_anchors) {
    if (s - anchors.back() > merge_tol && s_end - s > merge_tol) anchors.push_back(s);
  }
  anchors.push_back(s_end);
  if (anchors.size() - 1 > kMaxValidationIntervals)
    throw std::invalid_argument("Path exceeds the 100000-interval validation budget");

  const auto anchor_count = static_cast<Eigen::Index>(anchors.size());
  const vegam::Vector anchor_s = Eigen::Map<const vegam::Vector>(anchors.data(), anchor_count);
  const vegam::Vectors anchor_v = path.eval(anchor_s, 1);

  struct SubSegment {
    double s0;
    double s1;
    double length;  // JointModelGroup weighted L1 length bound on [s0, s1]
    std::size_t count;
  };

  // Every [anchors[k], anchors[k+1]] lies inside a single polynomial piece where each joint's
  // tangent q'_j(s) is monotone (constant on straight pieces, monotone on degree-6 blends).
  std::vector<SubSegment> segments;
  segments.reserve(anchors.size() - 1);
  for (std::size_t k = 0; k + 1 < anchors.size(); ++k) {
    const double s0 = anchors[k];
    const double s1 = anchors[k + 1];
    const double length = (s1 - s0) * weightedTangentNorm(*group, anchor_v[k], anchor_v[k + 1]);
    segments.push_back({s0, s1, length, 0});
  }

  std::size_t total_intervals = 0;
  for (auto& seg : segments) {
    const double raw = seg.length / max_step;
    if (!std::isfinite(raw) || raw > static_cast<double>(kMaxValidationIntervals))
      throw std::invalid_argument("Path exceeds the 100000-interval validation budget");
    seg.count = std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(raw)));
    if (seg.count > kMaxValidationIntervals - total_intervals)
      throw std::invalid_argument("Path exceeds the 100000-interval validation budget");
    total_intervals += seg.count;
  }

  const std::size_t min_waypoints =
      options.minimum_waypoint_count > 1 ? static_cast<std::size_t>(options.minimum_waypoint_count)
                                         : 2;
  if (min_waypoints - 1 > kMaxValidationIntervals)
    throw std::invalid_argument("minimum_waypoint_count exceeds the 100000-interval budget");

  const std::size_t eventual_states = 1 + total_intervals;
  if (eventual_states < min_waypoints) {
    const std::size_t target_intervals = min_waypoints - 1;
    const std::size_t extra = target_intervals - total_intervals;
    double total_length = 0.0;
    for (const auto& seg : segments) total_length += seg.length;
    if (total_length > 0.0) {
      std::size_t assigned = 0;
      for (auto& seg : segments) {
        const std::size_t add = static_cast<std::size_t>(
            std::floor(static_cast<double>(extra) * (seg.length / total_length)));
        seg.count += add;
        assigned += add;
      }
      std::size_t remaining = extra - assigned;
      if (remaining > 0) {
        using Entry = std::pair<double, std::size_t>;
        std::priority_queue<Entry> heap;
        for (std::size_t k = 0; k < segments.size(); ++k) {
          heap.emplace(segments[k].length / static_cast<double>(segments[k].count), k);
        }
        while (remaining-- > 0) {
          const std::size_t k = heap.top().second;
          heap.pop();
          ++segments[k].count;
          heap.emplace(segments[k].length / static_cast<double>(segments[k].count), k);
        }
      }
    } else {
      const std::size_t base = extra / segments.size();
      std::size_t rem = extra % segments.size();
      for (auto& seg : segments) {
        seg.count += base + (rem > 0 ? 1 : 0);
        if (rem > 0) --rem;
      }
    }
    total_intervals = target_intervals;
  }

  vegam::Vector sample_s(static_cast<Eigen::Index>(total_intervals + 1));
  Eigen::Index idx = 0;
  sample_s[idx++] = segments.front().s0;
  for (const auto& seg : segments) {
    for (std::size_t j = 1; j <= seg.count; ++j) {
      const double t = static_cast<double>(j) / static_cast<double>(seg.count);
      sample_s[idx++] = (j == seg.count) ? seg.s1 : seg.s0 + t * (seg.s1 - seg.s0);
    }
  }

  const vegam::Vectors q = path.eval(sample_s, 0);
  RobotState state(input.getFirstWayPoint());
  state.zeroVelocities();
  state.zeroAccelerations();
  for (const auto& qi : q) {
    if (!qi.allFinite()) throw std::runtime_error("Non-finite blended path sample");
    state.setJointGroupPositions(group, qi);
    if (!state.satisfiesBounds(group, 1e-9))
      throw std::runtime_error("Joint bounds violated on the blended path");
    state.update();
    samples.addSuffixWayPoint(state, 0.0);
  }
}

void parameterizePath(const RobotTrajectory& input, const MotionPlanRequest& req,
                      const vegam::Vectors& points, const vegam::PiecewisePolyPathPtr& path,
                      const vegam::LinearConstraintPtrs& constraints, double period,
                      RobotTrajectory& output) {
  const auto* group = input.getGroup();
  const double v_scale = scaling(req.max_velocity_scaling_factor);
  const double a_scale = scaling(req.max_acceleration_scaling_factor);

  vegam::PlanOptions settings;
  settings.cycle_time = period;
  settings.enforcement.tolerance = 1e-9;
  const auto result = vegam::plan(path, constraints, settings);
  if (!result.ok()) throw std::runtime_error(result.data.message);

  RobotState state(input.getFirstWayPoint());
  state.zeroVelocities();
  state.zeroAccelerations();

  if (result.data.stationary || result.trajectory->duration() == 0.0) {
    state.setJointGroupPositions(group, points.front());
    state.update();
    output.addSuffixWayPoint(state, 0.0);
    state.setJointGroupPositions(group, points.back());
    state.update();
    output.addSuffixWayPoint(state, period);
    return;
  }

  if (result.trajectory->duration() / period > static_cast<double>(kMaxValidationIntervals))
    throw std::invalid_argument("Motion exceeds the 100000-interval validation budget");

  vegam::Vector times;
  vegam::Vectors q, qd, qdd, qddd;
  result.trajectory->sampleAtCycle(period, times, q, qd, qdd, qddd);
  for (Eigen::Index i = 0; i < times.size(); ++i) {
    checkSample(*group, v_scale, a_scale, qd[i], qdd[i], qddd[i]);
    if (!q[i].allFinite()) throw std::runtime_error("Non-finite trajectory sample");
    state.setJointGroupPositions(group, q[i]);
    state.setJointGroupVelocities(group, qd[i]);
    state.setJointGroupAccelerations(group, qdd[i]);
    if (!state.satisfiesBounds(group, 1e-9))
      throw std::runtime_error("Joint bounds violated on the blended path");
    state.update();
    output.addSuffixWayPoint(state, i ? times[i] - times[i - 1] : 0.0);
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
  if (!std::isfinite(options.collinear_tolerance) || options.collinear_tolerance < 0.0)
    throw std::invalid_argument("collinear_tolerance must be finite and nonnegative");
  if (!std::isfinite(options.smooth_tolerance) || options.smooth_tolerance < 0.0)
    throw std::invalid_argument("smooth_tolerance must be finite and nonnegative");
  if (!std::isfinite(options.longest_valid_segment_fraction) ||
      options.longest_valid_segment_fraction <= 0.0 ||
      options.longest_valid_segment_fraction > 1.0)
    throw std::invalid_argument("longest_valid_segment_fraction must be in (0, 1]");
  if (!std::isfinite(options.max_solution_segment_length) ||
      options.max_solution_segment_length < 0.0)
    throw std::invalid_argument("max_solution_segment_length must be finite and nonnegative");
  if (options.minimum_waypoint_count < 0)
    throw std::invalid_argument("minimum_waypoint_count must be nonnegative");

  if (!std::isfinite(req.max_cartesian_speed) || req.max_cartesian_speed > 0 ||
      !req.trajectory_constraints.constraints.empty())
    throw std::invalid_argument("Cartesian speed and trajectory constraints are unsupported");

  const auto constraints = limits(*group, req, options.require_jerk_limits);
  checkEndpoints(input, req);
  const auto points = waypoints(input);

  if (points.size() == 1) {
    RobotState state(input.getFirstWayPoint());
    state.zeroVelocities();
    state.zeroAccelerations();
    state.update();
    RobotTrajectory check(input.getRobotModel(), group);
    check.addSuffixWayPoint(state, 0.0);
    if (!scene.isPathValid(check, req.path_constraints, req.goal_constraints, group->getName()))
      throw std::runtime_error(
          "Trajectory failed scene validation at a fixed endpoint or on an unblended path");
    auto output = std::make_shared<RobotTrajectory>(input.getRobotModel(), group);
    output->addSuffixWayPoint(state, 0.0).addSuffixWayPoint(state, options.sample_period);
    return output;
  }

  const double max_step = longestValidSegment(*group, options);
  double tolerance = options.blend_tolerance;
  double collinear_tol = options.collinear_tolerance;
  double smooth_tol = options.smooth_tolerance;

  auto checkValidationFailure = [&](const RobotTrajectory& checked,
                                    const std::vector<std::size_t>& invalid, bool has_blend,
                                    std::int64_t retries) {
    // MoveIt also reports feasibility and path/goal violations as invalid waypoints.
    // Blending cannot move either endpoint or alter a path without a corner.
    if (invalid.empty() || invalid.front() == 0 ||
        invalid.back() + 1 == checked.getWayPointCount() || !has_blend)
      throw std::runtime_error(
          "Trajectory failed scene validation at a fixed endpoint or on an unblended path");
    const bool collision = std::any_of(invalid.begin(), invalid.end(), [&](std::size_t i) {
      return scene.isStateColliding(checked.getWayPoint(i), group->getName());
    });
    if (!collision)
      throw std::runtime_error("Blended trajectory failed feasibility or constraint checks");
    if (retries >= options.max_blend_retries || tolerance * 0.5 == 0)
      throw std::runtime_error("Blended path still in collision after " + std::to_string(retries) +
                               " retries");
  };

  for (std::int64_t retries = 0;; ++retries) {
    // Always start from the planner's waypoints, never from a preceding blend.
    vegam::PiecewisePolyPathPtr path;
    try {
      vegam::BlendedWaypointsOptions blend_opts;
      blend_opts.collinear_tolerance = std::min(collinear_tol, tolerance);
      path = vegam::PiecewisePolyPath::blendedWaypoints(points, tolerance, blend_opts);
    } catch (const std::invalid_argument& e) {
      if (retries > 0) {
        throw std::runtime_error("Blended path still in collision after " +
                                 std::to_string(retries) + " retries (" + e.what() + ")");
      }
      throw;
    }

    const bool blended_corner = hasBlendedCorner(*path);
    bool has_blend = blended_corner ||
                     (std::min(collinear_tol, tolerance) > 1e-6 &&
                      path->numSegments() + 1 < points.size());

    if (smooth_tol > 0.0 && blended_corner) {
      auto smoothed =
          std::dynamic_pointer_cast<vegam::PiecewisePolyPath>(vegam::smoothPath(path, smooth_tol));
      if (!smoothed)
        throw std::runtime_error("vegam::smoothPath did not return a PiecewisePolyPath");
      path = std::move(smoothed);
      has_blend = has_blend || hasBlendedCorner(*path);
    }

    // Densely sample and validate the interpolated geometric path before running Vegam.
    RobotTrajectory path_samples(input.getRobotModel(), group);
    samplePathForValidation(input, *path, options, max_step, path_samples);
    std::vector<std::size_t> invalid;
    if (!scene.isPathValid(path_samples, req.path_constraints, req.goal_constraints,
                           group->getName(), false, &invalid)) {
      checkValidationFailure(path_samples, invalid, has_blend, retries);
      tolerance *= 0.5;
      collinear_tol *= 0.5;
      smooth_tol *= 0.5;
      continue;
    }

    auto output = std::make_shared<RobotTrajectory>(input.getRobotModel(), group);
    parameterizePath(input, req, points, path, constraints, options.sample_period, *output);
    if (scene.isPathValid(*output, req.path_constraints, req.goal_constraints, group->getName(),
                          false, &invalid))
      return output;

    checkValidationFailure(*output, invalid, has_blend, retries);
    tolerance *= 0.5;
    collinear_tol *= 0.5;
    smooth_tol *= 0.5;
  }
}
}  // namespace vegam_moveit
