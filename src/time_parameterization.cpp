// SPDX-License-Identifier: MIT
//
// vegam-backed time parameterization for MoveIt 2.
//
// parameterizeImpl() runs the following pipeline:
//   1. Validate the request and options, and map the planning group onto vegam's joint vector
//      (one entry per active joint; mimic joints are derived from their root joint).
//   2. Resolve effective limits: model bounds + caller overrides, mimic limits folded onto their
//      root joints, then velocity/acceleration scaling.
//   3. Extract the (unwound) geometric waypoints and require rest-to-rest endpoints.
//   4. Blend corners into a C2 path (optionally smoothed), densely validate it against the scene,
//      time it with vegam, sample it on a uniform grid and validate the samples again.
//   5. If a blend introduced an interior collision, halve the blend tolerances and retry.
#include <vegam_moveit/time_parameterization.hpp>

#include <vegam/all.hpp>

#include <moveit/robot_model/prismatic_joint_model.hpp>
#include <moveit/robot_model/revolute_joint_model.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vegam_moveit {
namespace {
using moveit::core::JointModel;
using moveit::core::JointModelGroup;
using moveit::core::LinkModel;
using moveit::core::RobotState;
using planning_interface::MotionPlanRequest;
using robot_trajectory::RobotTrajectory;
using robot_trajectory::RobotTrajectoryPtr;

constexpr std::size_t kMaxValidationIntervals = 100000;
constexpr double kInf = std::numeric_limits<double>::infinity();
/// Tolerance for joint positions (bounds, duplicate motion) in rad or m.
constexpr double kPositionTolerance = 1e-9;
/// Relative margin when checking sampled derivatives against their limits.
constexpr double kLimitMargin = 1e-6;
constexpr char kSceneFailureAtFixedPoint[] =
    "Trajectory failed scene validation at a fixed endpoint or on an unblended path";

Eigen::Index toIndex(std::size_t i) { return static_cast<Eigen::Index>(i); }

[[noreturn]] void throwValidationBudgetExceeded(const std::string& what) {
  throw std::invalid_argument(what + " exceeds the " + std::to_string(kMaxValidationIntervals) +
                              "-interval validation budget");
}

/// Copy of the first waypoint with zero velocities and accelerations.
RobotState restStateFrom(const RobotTrajectory& trajectory) {
  RobotState state(trajectory.getFirstWayPoint());
  state.zeroVelocities();
  state.zeroAccelerations();
  return state;
}

// ---------------------------------------------------------------------------------------------
// Options and request validation
// ---------------------------------------------------------------------------------------------

/// MoveIt treats a scaling factor of zero (the message default) as "no scaling".
double effectiveScaling(double value) {
  if (value == 0.0) return 1.0;
  if (!(value > 0.0 && value <= 1.0))
    throw std::invalid_argument("Scaling factors must be in [0, 1]");
  return value;
}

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
// Group layout: vegam solves over the active joints; mimic joints follow their root.
// ---------------------------------------------------------------------------------------------

struct GroupLayout {
  struct ActiveJoint {
    const JointModel* joint = nullptr;
    std::string name;
    int var_index = -1;
  };
  /// q_mimic = factor * q[root_index] + offset, with chained mimics already flattened.
  struct MimicJoint {
    const JointModel* joint = nullptr;
    std::string name;
    int var_index = -1;
    std::size_t root_index = 0;
    double factor = 1.0;
    double offset = 0.0;
  };
  std::vector<ActiveJoint> active;
  std::vector<MimicJoint> mimics;

  std::size_t dof() const { return active.size(); }

  void writeStatePositions(RobotState& state, const vegam::Vector& q) const {
    for (std::size_t i = 0; i < active.size(); ++i) {
      state.setVariablePosition(active[i].var_index, q[toIndex(i)]);
    }
    for (const auto& m : mimics) {
      state.setVariablePosition(m.var_index, m.factor * q[toIndex(m.root_index)] + m.offset);
    }
  }

  void writeStateDerivatives(RobotState& state, const vegam::Vector& qd,
                             const vegam::Vector& qdd) const {
    for (std::size_t i = 0; i < active.size(); ++i) {
      state.setVariableVelocity(active[i].var_index, qd[toIndex(i)]);
      state.setVariableAcceleration(active[i].var_index, qdd[toIndex(i)]);
    }
    for (const auto& m : mimics) {
      const auto root = toIndex(m.root_index);
      state.setVariableVelocity(m.var_index, m.factor * qd[root]);
      state.setVariableAcceleration(m.var_index, m.factor * qdd[root]);
    }
  }
};

struct MimicRoot {
  const JointModel* joint = nullptr;
  double factor = 1.0;
  double offset = 0.0;
};

/// Follow a (possibly chained) mimic joint to its root, composing the affine relation.
MimicRoot resolveMimicRoot(const JointModel& mimic, std::size_t max_hops) {
  MimicRoot root{mimic.getMimic(), mimic.getMimicFactor(), mimic.getMimicOffset()};
  std::size_t hops = 0;
  while (root.joint && root.joint->getMimic()) {
    if (++hops > max_hops)
      throw std::invalid_argument("Cyclic mimic joint chain: " + mimic.getName());
    root.offset += root.factor * root.joint->getMimicOffset();
    root.factor *= root.joint->getMimicFactor();
    root.joint = root.joint->getMimic();
  }
  if (!std::isfinite(root.factor) || !std::isfinite(root.offset))
    throw std::invalid_argument("Non-finite mimic joint parameters: " + mimic.getName());
  return root;
}

GroupLayout buildLayout(const JointModelGroup& group) {
  const auto& active_joints = group.getActiveJointModels();
  if (active_joints.empty())
    throw std::invalid_argument("Planning group has no active joints: " + group.getName());

  GroupLayout layout;
  std::unordered_map<const JointModel*, std::size_t> active_indices;
  active_indices.reserve(active_joints.size());
  layout.active.reserve(active_joints.size());
  for (const auto* joint : active_joints) {
    if (joint->getVariableCount() != 1)
      throw std::invalid_argument("Unsupported multi-DOF joint: " + joint->getName());
    active_indices.emplace(joint, layout.active.size());
    layout.active.push_back({joint, joint->getVariableNames().front(),
                             static_cast<int>(joint->getFirstVariableIndex())});
  }

  const auto& mimic_joints = group.getMimicJointModels();
  const std::size_t max_hops = group.getJointModels().size();
  layout.mimics.reserve(mimic_joints.size());
  for (const auto* mimic : mimic_joints) {
    if (mimic->getVariableCount() != 1)
      throw std::invalid_argument("Unsupported multi-DOF mimic joint: " + mimic->getName());
    const MimicRoot root = resolveMimicRoot(*mimic, max_hops);
    const auto it = active_indices.find(root.joint);
    if (it == active_indices.end())
      throw std::invalid_argument("Mimic joint references a joint outside the active group: " +
                                  mimic->getName());
    layout.mimics.push_back({mimic, mimic->getVariableNames().front(),
                             static_cast<int>(mimic->getFirstVariableIndex()), it->second,
                             root.factor, root.offset});
  }

  if (layout.active.size() + layout.mimics.size() != group.getVariableCount())
    throw std::invalid_argument("Unsupported passive or non-active variables in planning group: " +
                                group.getName());
  return layout;
}

// ---------------------------------------------------------------------------------------------
// Effective limits
// ---------------------------------------------------------------------------------------------

/// Caller-supplied limit overrides, matching the three computeTimeStamps() overloads.
struct LimitOverrides {
  const std::unordered_map<std::string, double>* velocity_map = nullptr;
  const std::unordered_map<std::string, double>* acceleration_map = nullptr;
  const std::vector<moveit_msgs::msg::JointLimits>* joint_limits = nullptr;
};

/// Per active joint limits; unbounded jerk/position entries are +-infinity.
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

/// Derivative limits must straddle zero.
bool validBounds(double lower, double upper) {
  return std::isfinite(lower) && std::isfinite(upper) && lower < 0.0 && upper > 0.0;
}

bool validPositionRange(double lower, double upper) {
  return std::isfinite(lower) && std::isfinite(upper) && lower <= upper;
}

void setSymmetric(bool& bounded, double& lower, double& upper, double limit) {
  bounded = true;
  lower = -limit;
  upper = limit;
}

/// Model bounds of a single-variable joint with caller overrides applied.
moveit::core::VariableBounds resolveBounds(const JointModel& joint, const std::string& name,
                                           const LimitOverrides& overrides) {
  auto b = joint.getVariableBounds().front();
  auto requirePositive = [&](double value, const char* kind) {
    if (!std::isfinite(value) || !(value > 0.0))
      throw std::invalid_argument(std::string("Invalid ") + kind + " override for " + name);
  };
  auto lookup = [&](const std::unordered_map<std::string, double>* map) -> const double* {
    if (!map) return nullptr;
    const auto it = map->find(name);
    return it == map->end() ? nullptr : &it->second;
  };

  if (const double* v = lookup(overrides.velocity_map)) {
    requirePositive(*v, "velocity");
    setSymmetric(b.velocity_bounded_, b.min_velocity_, b.max_velocity_, *v);
  }
  if (const double* a = lookup(overrides.acceleration_map)) {
    requirePositive(*a, "acceleration");
    setSymmetric(b.acceleration_bounded_, b.min_acceleration_, b.max_acceleration_, *a);
  }
  if (!overrides.joint_limits) return b;

  for (const auto& jl : *overrides.joint_limits) {
    if (jl.joint_name != name) continue;
    if (jl.has_position_limits) {
      if (!validPositionRange(jl.min_position, jl.max_position))
        throw std::invalid_argument("Invalid position limit override for " + name);
      b.position_bounded_ = true;
      b.min_position_ = jl.min_position;
      b.max_position_ = jl.max_position;
    }
    if (jl.has_velocity_limits) {
      requirePositive(jl.max_velocity, "velocity");
      setSymmetric(b.velocity_bounded_, b.min_velocity_, b.max_velocity_, jl.max_velocity);
    }
    if (jl.has_acceleration_limits) {
      requirePositive(jl.max_acceleration, "acceleration");
      setSymmetric(b.acceleration_bounded_, b.min_acceleration_, b.max_acceleration_,
                   jl.max_acceleration);
    }
    if (jl.has_jerk_limits) {
      requirePositive(jl.max_jerk, "jerk");
      setSymmetric(b.jerk_bounded_, b.min_jerk_, b.max_jerk_, jl.max_jerk);
    }
  }
  return b;
}

/// Intersect the root interval [lo, hi] with the root values that keep
/// factor * q_root + offset inside [m_lo, m_hi].
void foldInterval(double& lo, double& hi, double m_lo, double m_hi, double factor, double offset) {
  if (factor == 0.0) return;
  double a = (m_lo - offset) / factor;
  double b = (m_hi - offset) / factor;
  if (factor < 0.0) std::swap(a, b);
  lo = std::max(lo, a);
  hi = std::min(hi, b);
}

EffectiveLimits unboundedLimits(Eigen::Index n) {
  EffectiveLimits lim;
  lim.vmin.resize(n);
  lim.vmax.resize(n);
  lim.amin.resize(n);
  lim.amax.resize(n);
  lim.jmin = vegam::Vector::Constant(n, -kInf);
  lim.jmax = vegam::Vector::Constant(n, kInf);
  lim.pos_lo = vegam::Vector::Constant(n, -kInf);
  lim.pos_hi = vegam::Vector::Constant(n, kInf);
  return lim;
}

/// Active joints must have velocity and acceleration limits; jerk and position are optional.
void applyActiveJointBounds(const GroupLayout& layout, const LimitOverrides& overrides,
                            EffectiveLimits& lim) {
  for (std::size_t i = 0; i < layout.active.size(); ++i) {
    const auto idx = toIndex(i);
    const auto& active = layout.active[i];
    const auto b = resolveBounds(*active.joint, active.name, overrides);
    if (!b.velocity_bounded_ || !validBounds(b.min_velocity_, b.max_velocity_) ||
        !b.acceleration_bounded_ || !validBounds(b.min_acceleration_, b.max_acceleration_))
      throw std::invalid_argument("Missing or invalid velocity/acceleration limits: " +
                                  active.name);
    lim.vmin[idx] = b.min_velocity_;
    lim.vmax[idx] = b.max_velocity_;
    lim.amin[idx] = b.min_acceleration_;
    lim.amax[idx] = b.max_acceleration_;
    if (b.jerk_bounded_) {
      if (!validBounds(b.min_jerk_, b.max_jerk_))
        throw std::invalid_argument("Invalid jerk limits: " + active.name);
      lim.jmin[idx] = b.min_jerk_;
      lim.jmax[idx] = b.max_jerk_;
    }
    if (b.position_bounded_) {
      if (!validPositionRange(b.min_position_, b.max_position_))
        throw std::invalid_argument("Invalid position limits: " + active.name);
      lim.pos_lo[idx] = b.min_position_;
      lim.pos_hi[idx] = b.max_position_;
      lim.any_pos_bound = true;
    }
  }
}

/// Tighten each root joint's limits so that its mimic joints also stay within theirs.
void foldMimicJointBounds(const GroupLayout& layout, const LimitOverrides& overrides,
                          EffectiveLimits& lim) {
  for (const auto& m : layout.mimics) {
    const auto root = toIndex(m.root_index);
    const auto b = resolveBounds(*m.joint, m.name, overrides);
    if (m.factor == 0.0) continue;  // A constant mimic joint cannot constrain its root.
    if (b.velocity_bounded_) {
      if (!validBounds(b.min_velocity_, b.max_velocity_))
        throw std::invalid_argument("Invalid velocity limits for mimic joint: " + m.name);
      foldInterval(lim.vmin[root], lim.vmax[root], b.min_velocity_, b.max_velocity_, m.factor, 0.0);
    }
    if (b.acceleration_bounded_) {
      if (!validBounds(b.min_acceleration_, b.max_acceleration_))
        throw std::invalid_argument("Invalid acceleration limits for mimic joint: " + m.name);
      foldInterval(lim.amin[root], lim.amax[root], b.min_acceleration_, b.max_acceleration_,
                   m.factor, 0.0);
    }
    if (b.jerk_bounded_) {
      if (!validBounds(b.min_jerk_, b.max_jerk_))
        throw std::invalid_argument("Invalid jerk limits for mimic joint: " + m.name);
      foldInterval(lim.jmin[root], lim.jmax[root], b.min_jerk_, b.max_jerk_, m.factor, 0.0);
    }
    if (b.position_bounded_) {
      if (!validPositionRange(b.min_position_, b.max_position_))
        throw std::invalid_argument("Invalid position limits for mimic joint: " + m.name);
      foldInterval(lim.pos_lo[root], lim.pos_hi[root], b.min_position_, b.max_position_, m.factor,
                   m.offset);
      lim.any_pos_bound = true;
    }
  }
}

/// Apply velocity/acceleration scaling and check that folding left non-empty intervals.
void scaleAndCheckLimits(const GroupLayout& layout, double v_scale, double a_scale,
                         EffectiveLimits& lim) {
  for (std::size_t i = 0; i < layout.active.size(); ++i) {
    const auto idx = toIndex(i);
    const std::string& name = layout.active[i].name;
    lim.vmin[idx] *= v_scale;
    lim.vmax[idx] *= v_scale;
    lim.amin[idx] *= a_scale;
    lim.amax[idx] *= a_scale;
    if (!validBounds(lim.vmin[idx], lim.vmax[idx]) || !validBounds(lim.amin[idx], lim.amax[idx]))
      throw std::invalid_argument("Incompatible active/mimic velocity or acceleration limits: " +
                                  name);
    if (lim.pos_lo[idx] > lim.pos_hi[idx])
      throw std::invalid_argument("Incompatible active/mimic position limits: " + name);
    if (lim.hasJerkLimit(idx)) {
      if (!validBounds(lim.jmin[idx], lim.jmax[idx]))
        throw std::invalid_argument("Incompatible active/mimic jerk limits: " + name);
      lim.any_jerk = true;
    } else {
      lim.all_jerk = false;
    }
  }
}

EffectiveLimits computeLimits(const JointModelGroup& group, const GroupLayout& layout,
                              double v_scale, double a_scale, bool require_jerk,
                              const LimitOverrides& overrides) {
  EffectiveLimits lim = unboundedLimits(toIndex(layout.dof()));
  applyActiveJointBounds(layout, overrides, lim);
  foldMimicJointBounds(layout, overrides, lim);
  scaleAndCheckLimits(layout, v_scale, a_scale, lim);
  if (require_jerk && !lim.all_jerk)
    throw std::invalid_argument("Set jerk limits for every active joint in joint_limits.yaml (" +
                                group.getName() + ")");
  return lim;
}

// ---------------------------------------------------------------------------------------------
// Cartesian speed limit (MotionPlanRequest::max_cartesian_speed)
// ---------------------------------------------------------------------------------------------

/// Maps (q, qd) to the linear velocity of the speed-limited link in the model frame.
using ToolVelocityFn = std::function<vegam::Vector(const vegam::Vector&, const vegam::Vector&)>;

/// The requested cartesian_speed_limited_link, or the group's last link by default.
const LinkModel* speedLimitedLink(const RobotTrajectory& input, const MotionPlanRequest& req) {
  const auto* group = input.getGroup();
  if (req.cartesian_speed_limited_link.empty()) {
    const auto& links = group->getLinkModels();
    if (links.empty())
      throw std::invalid_argument("Planning group has no links for Cartesian speed limit: " +
                                  group->getName());
    return links.back();
  }
  const LinkModel* link = input.getRobotModel()->getLinkModel(req.cartesian_speed_limited_link);
  if (!link)
    throw std::invalid_argument("Unknown cartesian_speed_limited_link: " +
                                req.cartesian_speed_limited_link);
  const auto& updated = group->getUpdatedLinkModelsSet();
  if (updated.find(link) == updated.end())
    throw std::invalid_argument("cartesian_speed_limited_link is not updated by group '" +
                                group->getName() + "': " + link->getName());
  return link;
}

/// A revolute or prismatic group joint between the root and the speed-limited link.
struct ChainJoint {
  const JointModel* joint = nullptr;
  const LinkModel* child_link = nullptr;  // Its frame carries the joint axis.
  std::size_t root_index = 0;             // vegam joint index driving this joint.
  double factor = 1.0;                    // qd_joint = factor * qd[root_index].
};

std::vector<ChainJoint> kinematicChain(const LinkModel* link, const GroupLayout& layout) {
  std::unordered_map<const JointModel*, std::pair<std::size_t, double>> drivers;
  for (std::size_t i = 0; i < layout.active.size(); ++i) {
    drivers.emplace(layout.active[i].joint, std::make_pair(i, 1.0));
  }
  for (const auto& m : layout.mimics) {
    drivers.emplace(m.joint, std::make_pair(m.root_index, m.factor));
  }

  std::vector<ChainJoint> chain;
  for (const LinkModel* cur = link; cur;) {
    const JointModel* parent_joint = cur->getParentJointModel();
    if (!parent_joint) break;
    const auto it = drivers.find(parent_joint);
    const auto type = parent_joint->getType();
    if (it != drivers.end() && (type == JointModel::REVOLUTE || type == JointModel::PRISMATIC)) {
      chain.push_back({parent_joint, cur, it->second.first, it->second.second});
    }
    cur = parent_joint->getParentLinkModel();
  }
  return chain;
}

ToolVelocityFn buildToolVelocityFn(const RobotTrajectory& input, const GroupLayout& layout,
                                   const MotionPlanRequest& req) {
  const LinkModel* link = speedLimitedLink(input, req);
  std::vector<ChainJoint> chain = kinematicChain(link, layout);

  // vegam may evaluate constraints concurrently; serialize access to the scratch state.
  struct StateCache {
    std::mutex mtx;
    RobotState state;
    explicit StateCache(const RobotState& s) : state(s) {}
  };
  auto cache = std::make_shared<StateCache>(input.getFirstWayPoint());

  return [cache, layout, link, chain = std::move(chain)](const vegam::Vector& q,
                                                         const vegam::Vector& qd) -> vegam::Vector {
    std::lock_guard<std::mutex> lock(cache->mtx);
    RobotState& state = cache->state;
    layout.writeStatePositions(state, q);
    state.updateLinkTransforms();
    const Eigen::Vector3d p_link = state.getGlobalLinkTransform(link).translation();
    Eigen::Vector3d v = Eigen::Vector3d::Zero();
    for (const auto& entry : chain) {
      const double qd_joint = entry.factor * qd[toIndex(entry.root_index)];
      const Eigen::Isometry3d& tf = state.getGlobalLinkTransform(entry.child_link);
      if (entry.joint->getType() == JointModel::REVOLUTE) {
        const auto* revolute = static_cast<const moveit::core::RevoluteJointModel*>(entry.joint);
        const Eigen::Vector3d axis = tf.linear() * revolute->getAxis();
        v += qd_joint * axis.cross(p_link - tf.translation());
      } else {
        const auto* prismatic = static_cast<const moveit::core::PrismaticJointModel*>(entry.joint);
        v += qd_joint * (tf.linear() * prismatic->getAxis());
      }
    }
    return v;
  };
}

// ---------------------------------------------------------------------------------------------
// Input waypoints
// ---------------------------------------------------------------------------------------------

/// vegam produces rest-to-rest motions, so reject moving starts and goals.
void checkEndpointsAtRest(const RobotTrajectory& input, const GroupLayout& layout,
                          const MotionPlanRequest* req, double rest_tol) {
  const sensor_msgs::msg::JointState* start = req ? &req->start_state.joint_state : nullptr;
  if (start && start->velocity.empty()) start = nullptr;
  if (start && start->name.size() != start->velocity.size())
    throw std::invalid_argument("Malformed start state velocities");

  auto atRest = [rest_tol](double speed) { return std::abs(speed) <= rest_tol; };
  auto checkVariable = [&](const std::string& name) {
    for (const auto* state : {&input.getFirstWayPoint(), &input.getLastWayPoint()}) {
      if (state->hasVelocities() && !atRest(state->getVariableVelocity(name)))
        throw std::invalid_argument("Only rest-to-rest motions are supported: " + name);
    }
    if (start) {
      const auto it = std::find(start->name.begin(), start->name.end(), name);
      if (it != start->name.end() && !atRest(start->velocity[it - start->name.begin()]))
        throw std::invalid_argument("Nonzero requested start velocity: " + name);
    }
  };
  for (const auto& a : layout.active) checkVariable(a.name);
  for (const auto& m : layout.mimics) checkVariable(m.name);
}

/// The output copies the first full state, so any motion outside the group would be discarded.
void rejectMotionOutsideGroup(const RobotTrajectory& input) {
  const auto* group = input.getGroup();
  for (const auto* joint : input.getRobotModel()->getActiveJointModels()) {
    if (group->hasJointModel(joint->getName())) continue;
    const auto* start = input.getFirstWayPoint().getJointPositions(joint);
    for (std::size_t i = 1; i < input.getWayPointCount(); ++i) {
      const double moved = joint->distance(start, input.getWayPoint(i).getJointPositions(joint));
      if (!(moved <= kPositionTolerance))
        throw std::invalid_argument("Motion outside the planning group: " + joint->getName());
    }
  }
}

/// Unwound, bound-checked active joint positions with consecutive duplicates removed.
vegam::Vectors extractWaypoints(const RobotTrajectory& input, const GroupLayout& layout,
                                const EffectiveLimits& lim) {
  // unwind() mutates the underlying states, which a shallow trajectory copy would share.
  RobotTrajectory path(input, /*deepcopy=*/true);
  path.unwind(input.getFirstWayPoint());
  rejectMotionOutsideGroup(input);

  const auto* group = path.getGroup();
  vegam::Vectors points;
  points.reserve(path.getWayPointCount());
  for (std::size_t i = 0; i < path.getWayPointCount(); ++i) {
    const auto& state = path.getWayPoint(i);
    const std::string where = "waypoint " + std::to_string(i);
    if (!state.satisfiesBounds(group, kPositionTolerance))
      throw std::invalid_argument("Invalid joint positions at " + where);
    vegam::Vector q(toIndex(layout.dof()));
    for (std::size_t j = 0; j < layout.active.size(); ++j) {
      const auto idx = toIndex(j);
      const double value = state.getVariablePosition(layout.active[j].var_index);
      if (!std::isfinite(value)) throw std::invalid_argument("Invalid joint positions at " + where);
      if (value < lim.pos_lo[idx] - kPositionTolerance ||
          value > lim.pos_hi[idx] + kPositionTolerance)
        throw std::invalid_argument("Joint position violates effective limits at " + where + ": " +
                                    layout.active[j].name);
      q[idx] = std::clamp(value, lim.pos_lo[idx], lim.pos_hi[idx]);
    }
    points.push_back(std::move(q));
  }
  return vegam::removeDuplicateWaypoints(points);
}

// ---------------------------------------------------------------------------------------------
// Geometric path inspection
// ---------------------------------------------------------------------------------------------

/// Straight pieces are linear in s; a blend piece has nonzero higher-order coefficients.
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

double pointToSegmentLinf(const vegam::Vector& p, const vegam::Vector& a, const vegam::Vector& b) {
  const vegam::Vector d = b - a;
  const double len2 = d.squaredNorm();
  const double t = len2 > 0.0 ? std::clamp((p - a).dot(d) / len2, 0.0, 1.0) : 0.0;
  return (p - (a + t * d)).cwiseAbs().maxCoeff();
}

/// True if the path is not exactly the input polyline, i.e. blending or collinear simplification
/// may have moved it into collision. Only such paths can be fixed by retrying with less blending.
bool pathDeviatesFromPolyline(const vegam::PiecewisePolyPath& path, const vegam::Vectors& points) {
  if (hasBlendedCorner(path)) return true;

  // Every input waypoint kept: compare each one with the path at its own path parameter.
  const auto& wp_pos = path.waypointPositions();
  if (static_cast<std::size_t>(wp_pos.size()) == points.size()) {
    for (std::size_t i = 0; i < points.size(); ++i) {
      const vegam::Vector q = path.evalSingle(wp_pos[toIndex(i)], 0);
      if ((q - points[i]).cwiseAbs().maxCoeff() > kPositionTolerance) return true;
    }
    return false;
  }

  // Some waypoints were collapsed: each must still lie on the straight polyline between breaks.
  const auto& breaks = path.breakpoints();
  const vegam::Vector break_s =
      Eigen::Map<const vegam::Vector>(breaks.data(), toIndex(breaks.size()));
  const vegam::Vectors break_q = path.eval(break_s, 0);
  for (const auto& p : points) {
    double best = kInf;
    for (std::size_t k = 0; k + 1 < break_q.size() && best > kPositionTolerance; ++k) {
      best = std::min(best, pointToSegmentLinf(p, break_q[k], break_q[k + 1]));
    }
    if (best > kPositionTolerance) return true;
  }
  return false;
}

// ---------------------------------------------------------------------------------------------
// Dense sampling of the geometric path for collision checking
// ---------------------------------------------------------------------------------------------

/// Max weighted-L1 joint step between collision-checked states, as in OMPL's planning context.
double longestValidSegment(const GroupLayout& layout, const Options& options) {
  double extent = 0.0;
  auto addExtent = [&](const JointModel* joint) {
    const double factor = joint->getDistanceFactor();
    if (!std::isfinite(factor) || factor < 0.0)
      throw std::invalid_argument("Invalid joint distance factor: " + joint->getName());
    extent += joint->getMaximumExtent() * factor;
    return std::isfinite(extent);
  };
  bool bounded = true;
  for (const auto& a : layout.active) {
    if (!(bounded = addExtent(a.joint))) break;
  }
  for (std::size_t i = 0; bounded && i < layout.mimics.size(); ++i) {
    bounded = addExtent(layout.mimics[i].joint);
  }

  double step = bounded && extent > 0.0 ? extent * options.longest_valid_segment_fraction : kInf;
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

/// Upper bound on the weighted L1 norm of a monotone tangent between v0 and v1.
double weightedTangentNorm(const GroupLayout& layout, const vegam::Vector& v0,
                           const vegam::Vector& v1) {
  auto peak = [&](std::size_t i) {
    return std::max(std::abs(v0[toIndex(i)]), std::abs(v1[toIndex(i)]));
  };
  double sum = 0.0;
  for (std::size_t j = 0; j < layout.active.size(); ++j) {
    sum += layout.active[j].joint->getDistanceFactor() * peak(j);
  }
  for (const auto& m : layout.mimics) {
    sum += m.joint->getDistanceFactor() * std::abs(m.factor) * peak(m.root_index);
  }
  return sum;
}

/// Path parameters that must be sampled: breakpoints, blend midpoints (corner apexes) and input
/// waypoints. Sorted, with near-duplicates merged; always starts and ends at the path ends.
std::vector<double> validationAnchors(const vegam::PiecewisePolyPath& path) {
  const auto& breaks = path.breakpoints();
  const auto& wp_pos = path.waypointPositions();
  const double s_start = breaks.front();
  const double s_end = breaks.back();

  std::vector<double> raw;
  raw.reserve(breaks.size() * 2 + static_cast<std::size_t>(wp_pos.size()));
  for (std::size_t k = 0; k < path.numSegments(); ++k) {
    raw.push_back(breaks[k]);
    if (isBlendPiece(path, k)) raw.push_back(0.5 * (breaks[k] + breaks[k + 1]));
  }
  raw.push_back(s_end);
  for (Eigen::Index i = 0; i < wp_pos.size(); ++i) {
    raw.push_back(std::clamp(wp_pos[i], s_start, s_end));
  }
  std::sort(raw.begin(), raw.end());

  const double merge_tol = 1e-12 * (s_end - s_start);
  std::vector<double> anchors{s_start};
  anchors.reserve(raw.size());
  for (double s : raw) {
    if (s - anchors.back() > merge_tol && s_end - s > merge_tol) anchors.push_back(s);
  }
  anchors.push_back(s_end);
  if (anchors.size() - 1 > kMaxValidationIntervals) throwValidationBudgetExceeded("Path");
  return anchors;
}

/// [s0, s1] split into `count` equal intervals.
struct SubSegment {
  double s0;
  double s1;
  double length;  // Upper bound on the weighted L1 joint-space length of [s0, s1].
  std::size_t count;
};

/// Subdivide each anchor interval so that no step exceeds max_step. Each interval lies inside one
/// polynomial piece where every joint tangent is monotone (constant on straight pieces, monotone
/// on degree-6 blends), so the endpoint tangents bound its length.
std::vector<SubSegment> subdivideAnchors(const GroupLayout& layout,
                                         const vegam::PiecewisePolyPath& path,
                                         const std::vector<double>& anchors, double max_step) {
  const vegam::Vector anchor_s =
      Eigen::Map<const vegam::Vector>(anchors.data(), toIndex(anchors.size()));
  const vegam::Vectors tangents = path.eval(anchor_s, 1);

  std::vector<SubSegment> segments;
  segments.reserve(anchors.size() - 1);
  std::size_t total_intervals = 0;
  for (std::size_t k = 0; k + 1 < anchors.size(); ++k) {
    const double s0 = anchors[k];
    const double s1 = anchors[k + 1];
    const double length = (s1 - s0) * weightedTangentNorm(layout, tangents[k], tangents[k + 1]);
    const double raw_count = length / max_step;
    if (!std::isfinite(raw_count) || raw_count > static_cast<double>(kMaxValidationIntervals))
      throwValidationBudgetExceeded("Path");
    const auto count = std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(raw_count)));
    if (count > kMaxValidationIntervals - total_intervals) throwValidationBudgetExceeded("Path");
    total_intervals += count;
    segments.push_back({s0, s1, length, count});
  }
  return segments;
}

/// Add `extra` intervals: proportionally to length, then to the segments with the longest
/// remaining step. Zero-length paths are padded evenly.
void distributeExtraIntervals(std::vector<SubSegment>& segments, std::size_t extra) {
  double total_length = 0.0;
  for (const auto& seg : segments) total_length += seg.length;

  if (!(total_length > 0.0)) {
    const std::size_t base = extra / segments.size();
    std::size_t remainder = extra % segments.size();
    for (auto& seg : segments) {
      seg.count += base + (remainder > 0 ? 1 : 0);
      if (remainder > 0) --remainder;
    }
    return;
  }

  std::size_t assigned = 0;
  for (auto& seg : segments) {
    const auto add = static_cast<std::size_t>(
        std::floor(static_cast<double>(extra) * (seg.length / total_length)));
    seg.count += add;
    assigned += add;
  }

  using Entry = std::pair<double, std::size_t>;  // (step length, segment index)
  auto stepOf = [&](std::size_t k) {
    return segments[k].length / static_cast<double>(segments[k].count);
  };
  std::priority_queue<Entry> longest_step;
  for (std::size_t k = 0; k < segments.size(); ++k) longest_step.emplace(stepOf(k), k);
  for (std::size_t remaining = extra - assigned; remaining > 0; --remaining) {
    const std::size_t k = longest_step.top().second;
    longest_step.pop();
    ++segments[k].count;
    longest_step.emplace(stepOf(k), k);
  }
}

/// Honour MoveIt's minimum_waypoint_count by adding intervals where needed.
void ensureMinimumWaypoints(std::vector<SubSegment>& segments, const Options& options) {
  const std::size_t min_waypoints = options.minimum_waypoint_count > 1
                                        ? static_cast<std::size_t>(options.minimum_waypoint_count)
                                        : 2;
  if (min_waypoints - 1 > kMaxValidationIntervals)
    throw std::invalid_argument("minimum_waypoint_count exceeds the " +
                                std::to_string(kMaxValidationIntervals) + "-interval budget");
  std::size_t total_intervals = 0;
  for (const auto& seg : segments) total_intervals += seg.count;
  if (total_intervals + 1 < min_waypoints) {
    distributeExtraIntervals(segments, min_waypoints - 1 - total_intervals);
  }
}

vegam::Vector sampleParameters(const std::vector<SubSegment>& segments) {
  std::size_t total_intervals = 0;
  for (const auto& seg : segments) total_intervals += seg.count;

  vegam::Vector s(toIndex(total_intervals + 1));
  Eigen::Index idx = 0;
  s[idx++] = segments.front().s0;
  for (const auto& seg : segments) {
    for (std::size_t j = 1; j < seg.count; ++j) {
      const double t = static_cast<double>(j) / static_cast<double>(seg.count);
      s[idx++] = seg.s0 + t * (seg.s1 - seg.s0);
    }
    s[idx++] = seg.s1;  // Exact anchor, free of rounding.
  }
  return s;
}

/// Densely sample the geometric path before time parameterization so collision checking sees
/// states at most `max_step` apart in MoveIt's weighted L1 joint metric (matching
/// ModelBasedPlanningContext::interpolateSolution()), including every breakpoint, blend apex and
/// input waypoint.
RobotTrajectory samplePathForValidation(const RobotTrajectory& input, const GroupLayout& layout,
                                        const vegam::PiecewisePolyPath& path,
                                        const Options& options, double max_step) {
  std::vector<SubSegment> segments =
      subdivideAnchors(layout, path, validationAnchors(path), max_step);
  ensureMinimumWaypoints(segments, options);

  const auto* group = input.getGroup();
  RobotTrajectory samples(input.getRobotModel(), group);
  RobotState state = restStateFrom(input);
  for (const auto& q : path.eval(sampleParameters(segments), 0)) {
    if (!q.allFinite()) throw std::runtime_error("Non-finite blended path sample");
    layout.writeStatePositions(state, q);
    if (!state.satisfiesBounds(group, kPositionTolerance))
      throw std::runtime_error("Joint bounds violated on the blended path");
    state.update();
    samples.addSuffixWayPoint(state, 0.0);
  }
  return samples;
}

// ---------------------------------------------------------------------------------------------
// Time parameterization
// ---------------------------------------------------------------------------------------------

vegam::LinearConstraintPtrs buildConstraints(const EffectiveLimits& lim,
                                             const ToolVelocityFn& tool_vel,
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
  if (tool_vel) {
    constraints.push_back(
        std::make_shared<vegam::constraint::ToolVelocityNorm>(tool_vel, max_cartesian_speed));
  }
  return constraints;
}

/// vegam enforces limits on its own grid; also check the samples MoveIt will actually execute.
void checkSample(const GroupLayout& layout, const EffectiveLimits& lim,
                 const vegam::Vector& position, const vegam::Vector& velocity,
                 const vegam::Vector& acceleration, const vegam::Vector& jerk,
                 const ToolVelocityFn& tool_vel, double max_cartesian_speed) {
  // Limits straddle zero, so scaling both ends outward widens the interval.
  auto within = [](double x, double lo, double hi) {
    return x >= lo * (1.0 + kLimitMargin) && x <= hi * (1.0 + kLimitMargin);
  };
  for (std::size_t j = 0; j < layout.active.size(); ++j) {
    const auto i = toIndex(j);
    const bool jerk_ok = !lim.hasJerkLimit(i) || within(jerk[i], lim.jmin[i], lim.jmax[i]);
    if (!within(velocity[i], lim.vmin[i], lim.vmax[i]) ||
        !within(acceleration[i], lim.amin[i], lim.amax[i]) || !jerk_ok)
      throw std::runtime_error("Sampled motion exceeds limits for " + layout.active[j].name);
  }
  if (tool_vel && max_cartesian_speed > 0.0) {
    const double speed = tool_vel(position, velocity).norm();
    if (!std::isfinite(speed) || speed > max_cartesian_speed * (1.0 + kLimitMargin))
      throw std::runtime_error("Sampled motion exceeds max_cartesian_speed");
  }
}

/// Everything needed to time a path, fixed for the duration of one parameterize() call.
struct TimingProblem {
  const RobotTrajectory& input;
  const GroupLayout& layout;
  const EffectiveLimits& limits;
  const vegam::LinearConstraintPtrs& constraints;
  const ToolVelocityFn& tool_velocity;
  double max_cartesian_speed;
  double sample_period;
};

/// Time `path` with vegam and sample it on a uniform `sample_period` grid.
RobotTrajectoryPtr timePath(const TimingProblem& problem, const vegam::Vectors& points,
                            const vegam::PiecewisePolyPathPtr& path) {
  const auto* group = problem.input.getGroup();
  const double period = problem.sample_period;

  vegam::PlanOptions settings;
  settings.cycle_time = period;
  settings.enforcement.tolerance = 1e-9;
  const auto result = vegam::plan(path, problem.constraints, settings);
  if (!result.ok()) throw std::runtime_error(result.data.message);

  auto output = std::make_shared<RobotTrajectory>(problem.input.getRobotModel(), group);
  RobotState state = restStateFrom(problem.input);

  if (result.data.stationary || result.trajectory->duration() == 0.0) {
    for (const auto* q : {&points.front(), &points.back()}) {
      problem.layout.writeStatePositions(state, *q);
      state.update();
      output->addSuffixWayPoint(state, output->empty() ? 0.0 : period);
    }
    return output;
  }

  if (result.trajectory->duration() / period > static_cast<double>(kMaxValidationIntervals))
    throwValidationBudgetExceeded("Motion");

  vegam::Vector times;
  vegam::Vectors q, qd, qdd, qddd;
  result.trajectory->sampleAtCycle(period, times, q, qd, qdd, qddd);
  for (Eigen::Index i = 0; i < times.size(); ++i) {
    if (!q[i].allFinite()) throw std::runtime_error("Non-finite trajectory sample");
    checkSample(problem.layout, problem.limits, q[i], qd[i], qdd[i], qddd[i], problem.tool_velocity,
                problem.max_cartesian_speed);
    problem.layout.writeStatePositions(state, q[i]);
    problem.layout.writeStateDerivatives(state, qd[i], qdd[i]);
    if (!state.satisfiesBounds(group, kPositionTolerance))
      throw std::runtime_error("Joint bounds violated on the timed trajectory");
    state.update();
    output->addSuffixWayPoint(state, i ? times[i] - times[i - 1] : 0.0);
  }
  return output;
}

// ---------------------------------------------------------------------------------------------
// Blending, scene validation and retries
// ---------------------------------------------------------------------------------------------

/// Blend, collinear and smoothing tolerances; all are halved on each collision retry.
struct BlendTolerances {
  double blend;
  double collinear;
  double smooth;

  void halve() {
    blend *= 0.5;
    collinear *= 0.5;
    smooth *= 0.5;
  }
};

struct CandidatePath {
  vegam::PiecewisePolyPathPtr path;
  bool deviates_from_input = false;  // See pathDeviatesFromPolyline().
};

template <typename BoundedOptions>
void setPositionBounds(BoundedOptions& opts, const EffectiveLimits& lim) {
  if (!lim.any_pos_bound) return;
  opts.lower_bound = lim.pos_lo;
  opts.upper_bound = lim.pos_hi;
}

/// Build a C2 path through the planner's waypoints (never from a previous attempt's blend).
CandidatePath buildCandidatePath(const vegam::Vectors& points, const EffectiveLimits& lim,
                                 const BlendTolerances& tol, std::int64_t retries) {
  CandidatePath candidate;
  try {
    vegam::BlendedWaypointsOptions blend_opts;
    blend_opts.collinear_tolerance = std::min(tol.collinear, tol.blend);
    setPositionBounds(blend_opts, lim);
    candidate.path = vegam::PiecewisePolyPath::blendedWaypoints(points, tol.blend, blend_opts);
  } catch (const std::invalid_argument& e) {
    if (retries == 0) throw;
    throw std::runtime_error("Blended path still in collision after " + std::to_string(retries) +
                             " retries (" + e.what() + ")");
  }

  const bool blended_corner = hasBlendedCorner(*candidate.path);
  candidate.deviates_from_input = pathDeviatesFromPolyline(*candidate.path, points);

  if (tol.smooth > 0.0 && blended_corner) {
    vegam::PathSmoothingOptions smooth_opts;
    setPositionBounds(smooth_opts, lim);
    auto smoothed = std::dynamic_pointer_cast<vegam::PiecewisePolyPath>(
        vegam::smoothPath(candidate.path, tol.smooth, vegam::Vector(), smooth_opts));
    if (!smoothed) throw std::runtime_error("vegam::smoothPath did not return a PiecewisePolyPath");
    candidate.path = std::move(smoothed);
    candidate.deviates_from_input =
        candidate.deviates_from_input || pathDeviatesFromPolyline(*candidate.path, points);
  }
  return candidate;
}

/// Checks trajectories against the planning scene and request constraints.
class SceneValidator {
 public:
  SceneValidator(const planning_scene::PlanningScene& scene, const MotionPlanRequest& req,
                 const std::string& group_name, std::int64_t max_retries)
      : scene_(scene), req_(req), group_name_(group_name), max_retries_(max_retries) {}

  bool isPathValid(const RobotTrajectory& trajectory,
                   std::vector<std::size_t>* invalid = nullptr) const {
    return scene_.isPathValid(trajectory, req_.path_constraints, req_.goal_constraints, group_name_,
                              false, invalid);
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
  const std::string& group_name_;
  std::int64_t max_retries_;
};

/// A two-point, zero-duration-motion trajectory for inputs that never move.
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
  const GroupLayout layout = buildLayout(group);
  const EffectiveLimits limits =
      computeLimits(group, layout, effectiveScaling(raw_v_scale), effectiveScaling(raw_a_scale),
                    options.require_jerk_limits, overrides);

  const double max_cartesian_speed = req ? req->max_cartesian_speed : 0.0;
  const ToolVelocityFn tool_velocity =
      max_cartesian_speed > 0.0 ? buildToolVelocityFn(input, layout, *req) : ToolVelocityFn{};
  const vegam::LinearConstraintPtrs constraints =
      buildConstraints(limits, tool_velocity, max_cartesian_speed);

  checkEndpointsAtRest(input, layout, req, options.rest_velocity_tolerance);
  const vegam::Vectors points = extractWaypoints(input, layout, limits);

  std::optional<SceneValidator> validator;
  if (scene) validator.emplace(*scene, *req, group.getName(), options.max_blend_retries);

  if (points.size() == 1)
    return stationaryTrajectory(input, options, validator ? &*validator : nullptr);

  const TimingProblem problem{input,
                              layout,
                              limits,
                              constraints,
                              tool_velocity,
                              max_cartesian_speed,
                              options.sample_period};
  const double max_step = validator ? longestValidSegment(layout, options) : 0.0;
  BlendTolerances tol{options.blend_tolerance, options.collinear_tolerance,
                      options.smooth_tolerance};

  for (std::int64_t retries = 0;; ++retries) {
    const CandidatePath candidate = buildCandidatePath(points, limits, tol, retries);
    std::vector<std::size_t> invalid;

    // Validate the dense geometric path before spending time on parameterization.
    if (validator) {
      const RobotTrajectory samples =
          samplePathForValidation(input, layout, *candidate.path, options, max_step);
      if (!validator->isPathValid(samples, &invalid)) {
        validator->requireRetryable(samples, invalid, candidate.deviates_from_input, retries,
                                    tol.blend);
        tol.halve();
        continue;
      }
    }

    RobotTrajectoryPtr output = timePath(problem, points, candidate.path);
    if (!validator || validator->isPathValid(*output, &invalid)) return output;

    validator->requireRetryable(*output, invalid, candidate.deviates_from_input, retries,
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

RobotTrajectoryPtr parameterize(const RobotTrajectory& input, const MotionPlanRequest& req,
                                const planning_scene::PlanningScene& scene,
                                const Options& options) {
  return parameterizeImpl(input, &req, &scene, options, req.max_velocity_scaling_factor,
                          req.max_acceleration_scaling_factor, LimitOverrides{});
}

VegamTimeParameterization::VegamTimeParameterization(Options options)
    : options_(std::move(options)) {}

bool VegamTimeParameterization::computeTimeStamps(RobotTrajectory& trajectory,
                                                  double max_velocity_scaling_factor,
                                                  double max_acceleration_scaling_factor) const {
  return computeTimeStampsImpl(trajectory, options_, max_velocity_scaling_factor,
                               max_acceleration_scaling_factor, LimitOverrides{});
}

bool VegamTimeParameterization::computeTimeStamps(
    RobotTrajectory& trajectory, const std::unordered_map<std::string, double>& velocity_limits,
    const std::unordered_map<std::string, double>& acceleration_limits,
    double max_velocity_scaling_factor, double max_acceleration_scaling_factor) const {
  LimitOverrides overrides;
  overrides.velocity_map = &velocity_limits;
  overrides.acceleration_map = &acceleration_limits;
  return computeTimeStampsImpl(trajectory, options_, max_velocity_scaling_factor,
                               max_acceleration_scaling_factor, overrides);
}

bool VegamTimeParameterization::computeTimeStamps(
    RobotTrajectory& trajectory, const std::vector<moveit_msgs::msg::JointLimits>& joint_limits,
    double max_velocity_scaling_factor, double max_acceleration_scaling_factor) const {
  LimitOverrides overrides;
  overrides.joint_limits = &joint_limits;
  return computeTimeStampsImpl(trajectory, options_, max_velocity_scaling_factor,
                               max_acceleration_scaling_factor, overrides);
}
}  // namespace vegam_moveit
