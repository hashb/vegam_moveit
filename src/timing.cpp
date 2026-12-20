// SPDX-License-Identifier: MIT
#include "timing.hpp"

#include <vegam/constraint/joint_acceleration.hpp>
#include <vegam/constraint/joint_jerk.hpp>
#include <vegam/constraint/joint_velocity.hpp>
#include <vegam/constraint/limit_functions.hpp>
#include <vegam/constraint/tool_velocity_norm.hpp>
#include <vegam/geometric_path/piecewise_poly_path.hpp>
#include <vegam/parameterizer.hpp>
#include <vegam/planner.hpp>

#include <cmath>
#include <memory>

namespace vegam_moveit::detail {
namespace {
/// Relative margin when checking sampled derivatives against their limits.
constexpr double kLimitMargin = 1e-6;
/// Limit enforcement tolerance passed to vegam's solver.
constexpr double kSolverTolerance = 1e-9;

/// vegam enforces limits on its own grid; also check the samples MoveIt will actually execute.
void checkSample(const TimingProblem& problem, const vegam::Vector& position,
                 const vegam::Vector& velocity, const vegam::Vector& acceleration,
                 const vegam::Vector& jerk) {
  const EffectiveLimits& lim = problem.limits;
  // Limits straddle zero, so scaling both ends outward widens the interval.
  auto within = [](double x, double lo, double hi) {
    return x >= lo * (1.0 + kLimitMargin) && x <= hi * (1.0 + kLimitMargin);
  };
  for (std::size_t j = 0; j < problem.layout.active.size(); ++j) {
    const auto i = toIndex(j);
    const bool jerk_ok = !lim.hasJerkLimit(i) || within(jerk[i], lim.jmin[i], lim.jmax[i]);
    if (!within(velocity[i], lim.vmin[i], lim.vmax[i]) ||
        !within(acceleration[i], lim.amin[i], lim.amax[i]) || !jerk_ok)
      throw std::runtime_error("Sampled motion exceeds limits for " +
                               problem.layout.active[j].name);
  }
  if (problem.tool_velocity && problem.max_cartesian_speed > 0.0) {
    const double speed = problem.tool_velocity(position, velocity).norm();
    if (!std::isfinite(speed) || speed > problem.max_cartesian_speed * (1.0 + kLimitMargin))
      throw std::runtime_error("Sampled motion exceeds max_cartesian_speed");
  }
}
}  // namespace

vegam::LinearConstraintPtrs buildConstraints(const EffectiveLimits& lim,
                                             const ToolVelocityFn& tool_velocity,
                                             double max_cartesian_speed) {
  using vegam::constraint::Limits;
  vegam::LinearConstraintPtrs constraints{
      std::make_shared<vegam::constraint::JointVelocity>(Limits(lim.vmin, lim.vmax)),
      std::make_shared<vegam::constraint::JointAcceleration>(Limits(lim.amin, lim.amax))};
  // Joints without a jerk limit are passed as (-inf, inf).
  if (lim.any_jerk) {
    constraints.push_back(
        std::make_shared<vegam::constraint::JointJerk>(Limits(lim.jmin, lim.jmax)));
  }
  if (tool_velocity) {
    constraints.push_back(
        std::make_shared<vegam::constraint::ToolVelocityNorm>(tool_velocity, max_cartesian_speed));
  }
  return constraints;
}

RobotTrajectoryPtr timePath(const TimingProblem& problem, const vegam::Vectors& points,
                            const vegam::PiecewisePolyPathPtr& path) {
  const auto* group = problem.input.getGroup();
  const double period = problem.sample_period;

  vegam::PlanOptions settings;
  settings.cycle_time = period;
  settings.enforcement.tolerance = kSolverTolerance;
  const auto result = vegam::plan(path, problem.constraints, settings);
  if (!result.ok()) throw std::runtime_error(result.data.message);

  auto output = std::make_shared<RobotTrajectory>(problem.input.getRobotModel(), group);
  RobotState state = restStateFrom(problem.input);

  if (result.data.stationary || result.trajectory->duration() == 0.0) {
    // Nothing to time: hold the start, then the goal, one period apart.
    problem.layout.writeStatePositions(state, points.front());
    state.update();
    output->addSuffixWayPoint(state, 0.0);
    problem.layout.writeStatePositions(state, points.back());
    state.update();
    output->addSuffixWayPoint(state, period);
    return output;
  }

  if (result.trajectory->duration() / period > static_cast<double>(kMaxValidationIntervals))
    throwValidationBudgetExceeded("Motion");

  vegam::Vector times;
  vegam::Vectors q, qd, qdd, qddd;
  result.trajectory->sampleAtCycle(period, times, q, qd, qdd, qddd);
  for (Eigen::Index i = 0; i < times.size(); ++i) {
    if (!q[i].allFinite()) throw std::runtime_error("Non-finite trajectory sample");
    checkSample(problem, q[i], qd[i], qdd[i], qddd[i]);
    problem.layout.writeStatePositions(state, q[i]);
    problem.layout.writeStateDerivatives(state, qd[i], qdd[i]);
    if (!state.satisfiesBounds(group, kPositionTolerance))
      throw std::runtime_error("Joint bounds violated on the timed trajectory");
    state.update();
    output->addSuffixWayPoint(state, i ? times[i] - times[i - 1] : 0.0);
  }
  return output;
}
}  // namespace vegam_moveit::detail
