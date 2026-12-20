// SPDX-License-Identifier: MIT
#include <vegam_moveit/time_parameterization.hpp>

#include <vegam/all.hpp>

#include <moveit/robot_model/prismatic_joint_model.hpp>
#include <moveit/robot_model/revolute_joint_model.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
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

constexpr std::size_t kMaxValidationIntervals = 100000;
constexpr double kInf = std::numeric_limits<double>::infinity();

struct GroupLayout {
  struct ActiveJoint {
    const JointModel* joint = nullptr;
    std::string name;
    int var_index = -1;
  };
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
      state.setVariablePosition(active[i].var_index, q[static_cast<Eigen::Index>(i)]);
    }
    for (const auto& m : mimics) {
      const double q_root = q[static_cast<Eigen::Index>(m.root_index)];
      state.setVariablePosition(m.var_index, m.factor * q_root + m.offset);
    }
  }

  void writeStateDerivatives(RobotState& state, const vegam::Vector& qd,
                             const vegam::Vector& qdd) const {
    for (std::size_t i = 0; i < active.size(); ++i) {
      const auto idx = static_cast<Eigen::Index>(i);
      state.setVariableVelocity(active[i].var_index, qd[idx]);
      state.setVariableAcceleration(active[i].var_index, qdd[idx]);
    }
    for (const auto& m : mimics) {
      const auto root = static_cast<Eigen::Index>(m.root_index);
      state.setVariableVelocity(m.var_index, m.factor * qd[root]);
      state.setVariableAcceleration(m.var_index, m.factor * qdd[root]);
    }
  }
};

struct LimitOverrides {
  const std::unordered_map<std::string, double>* velocity_map = nullptr;
  const std::unordered_map<std::string, double>* acceleration_map = nullptr;
  const std::vector<moveit_msgs::msg::JointLimits>* joint_limits = nullptr;
};

struct EffectiveLimits {
  vegam::Vector vmin, vmax;
  vegam::Vector amin, amax;
  vegam::Vector jmin, jmax;
  vegam::Vector pos_lo, pos_hi;
  bool any_jerk = false;
  bool all_jerk = true;
  bool any_pos_bound = false;
};

double scaling(double value) {
  // MoveIt interprets the default, zero, as no scaling.
  if (value == 0.0) return 1.0;
  if (!(value > 0.0 && value <= 1.0))
    throw std::invalid_argument("Scaling factors must be in [0, 1]");
  return value;
}

bool validBounds(double lower, double upper) {
  return std::isfinite(lower) && std::isfinite(upper) && lower < 0.0 && upper > 0.0;
}

void validateOptions(const Options& options) {
  if (options.max_blend_retries < 0)
    throw std::invalid_argument("max_blend_retries must be nonnegative");
  if (!std::isfinite(options.sample_period) || options.sample_period < 1e-9 ||
      !std::isfinite(options.blend_tolerance) || options.blend_tolerance <= 0.0)
    throw std::invalid_argument("Expected a sample period >= 1 ns and a positive blend tolerance");
  if (!std::isfinite(options.collinear_tolerance) || options.collinear_tolerance < 0.0)
    throw std::invalid_argument("collinear_tolerance must be finite and nonnegative");
  if (!std::isfinite(options.smooth_tolerance) || options.smooth_tolerance < 0.0)
    throw std::invalid_argument("smooth_tolerance must be finite and nonnegative");
  if (!std::isfinite(options.rest_velocity_tolerance) || options.rest_velocity_tolerance < 0.0)
    throw std::invalid_argument("rest_velocity_tolerance must be finite and nonnegative");
  if (!std::isfinite(options.longest_valid_segment_fraction) ||
      options.longest_valid_segment_fraction <= 0.0 ||
      options.longest_valid_segment_fraction > 1.0)
    throw std::invalid_argument("longest_valid_segment_fraction must be in (0, 1]");
  if (!std::isfinite(options.max_solution_segment_length) ||
      options.max_solution_segment_length < 0.0)
    throw std::invalid_argument("max_solution_segment_length must be finite and nonnegative");
  if (options.minimum_waypoint_count < 0)
    throw std::invalid_argument("minimum_waypoint_count must be nonnegative");
}

GroupLayout buildLayout(const JointModelGroup& group) {
  GroupLayout layout;
  const auto& active_joints = group.getActiveJointModels();
  if (active_joints.empty())
    throw std::invalid_argument("Planning group has no active joints: " + group.getName());

  std::unordered_map<const JointModel*, std::size_t> active_indices;
  active_indices.reserve(active_joints.size());
  layout.active.reserve(active_joints.size());
  for (const auto* joint : active_joints) {
    if (joint->getVariableCount() != 1)
      throw std::invalid_argument("Unsupported multi-DOF joint: " + joint->getName());
    active_indices.emplace(joint, layout.active.size());
    layout.active.push_back(
        {joint, joint->getVariableNames().front(), static_cast<int>(joint->getFirstVariableIndex())});
  }

  const auto& mimic_joints = group.getMimicJointModels();
  const std::size_t max_hops = group.getJointModels().size();
  layout.mimics.reserve(mimic_joints.size());
  for (const auto* mimic : mimic_joints) {
    if (mimic->getVariableCount() != 1)
      throw std::invalid_argument("Unsupported multi-DOF mimic joint: " + mimic->getName());
    const JointModel* root = mimic->getMimic();
    double factor = mimic->getMimicFactor();
    double offset = mimic->getMimicOffset();
    std::size_t hops = 0;
    while (root && root->getMimic()) {
      if (++hops > max_hops)
        throw std::invalid_argument("Cyclic mimic joint chain: " + mimic->getName());
      offset += factor * root->getMimicOffset();
      factor *= root->getMimicFactor();
      root = root->getMimic();
    }
    if (!std::isfinite(factor) || !std::isfinite(offset))
      throw std::invalid_argument("Non-finite mimic joint parameters: " + mimic->getName());
    const auto it = active_indices.find(root);
    if (it == active_indices.end())
      throw std::invalid_argument("Mimic joint references a joint outside the active group: " +
                                  mimic->getName());
    layout.mimics.push_back({mimic, mimic->getVariableNames().front(),
                             static_cast<int>(mimic->getFirstVariableIndex()), it->second, factor,
                             offset});
  }

  if (layout.active.size() + layout.mimics.size() != group.getVariableCount())
    throw std::invalid_argument("Unsupported passive or non-active variables in planning group: " +
                                group.getName());
  return layout;
}

moveit::core::VariableBounds resolveBounds(const JointModel& joint, const std::string& name,
                                           const LimitOverrides& overrides) {
  auto b = joint.getVariableBounds().front();
  auto requirePositive = [&](double value, const char* kind) {
    if (!std::isfinite(value) || !(value > 0.0))
      throw std::invalid_argument(std::string("Invalid ") + kind + " override for " + name);
  };

  if (overrides.velocity_map) {
    const auto it = overrides.velocity_map->find(name);
    if (it != overrides.velocity_map->end()) {
      requirePositive(it->second, "velocity");
      b.velocity_bounded_ = true;
      b.min_velocity_ = -it->second;
      b.max_velocity_ = it->second;
    }
  }
  if (overrides.acceleration_map) {
    const auto it = overrides.acceleration_map->find(name);
    if (it != overrides.acceleration_map->end()) {
      requirePositive(it->second, "acceleration");
      b.acceleration_bounded_ = true;
      b.min_acceleration_ = -it->second;
      b.max_acceleration_ = it->second;
    }
  }
  if (overrides.joint_limits) {
    for (const auto& jl : *overrides.joint_limits) {
      if (jl.joint_name != name) continue;
      if (jl.has_position_limits) {
        if (!std::isfinite(jl.min_position) || !std::isfinite(jl.max_position) ||
            jl.min_position > jl.max_position)
          throw std::invalid_argument("Invalid position limit override for " + name);
        b.position_bounded_ = true;
        b.min_position_ = jl.min_position;
        b.max_position_ = jl.max_position;
      }
      if (jl.has_velocity_limits) {
        requirePositive(jl.max_velocity, "velocity");
        b.velocity_bounded_ = true;
        b.min_velocity_ = -jl.max_velocity;
        b.max_velocity_ = jl.max_velocity;
      }
      if (jl.has_acceleration_limits) {
        requirePositive(jl.max_acceleration, "acceleration");
        b.acceleration_bounded_ = true;
        b.min_acceleration_ = -jl.max_acceleration;
        b.max_acceleration_ = jl.max_acceleration;
      }
      if (jl.has_jerk_limits) {
        requirePositive(jl.max_jerk, "jerk");
        b.jerk_bounded_ = true;
        b.min_jerk_ = -jl.max_jerk;
        b.max_jerk_ = jl.max_jerk;
      }
    }
  }
  return b;
}

void foldInterval(double& lo, double& hi, double m_lo, double m_hi, double factor, double offset) {
  if (factor == 0.0) return;
  double a = (m_lo - offset) / factor;
  double b = (m_hi - offset) / factor;
  if (factor < 0.0) std::swap(a, b);
  lo = std::max(lo, a);
  hi = std::min(hi, b);
}

EffectiveLimits computeLimits(const JointModelGroup& group, const GroupLayout& layout,
                              double v_scale, double a_scale, bool require_jerk,
                              const LimitOverrides& overrides) {
  const auto n = static_cast<Eigen::Index>(layout.dof());
  EffectiveLimits lim;
  lim.vmin.resize(n);
  lim.vmax.resize(n);
  lim.amin.resize(n);
  lim.amax.resize(n);
  lim.jmin = vegam::Vector::Constant(n, -kInf);
  lim.jmax = vegam::Vector::Constant(n, kInf);
  lim.pos_lo = vegam::Vector::Constant(n, -kInf);
  lim.pos_hi = vegam::Vector::Constant(n, kInf);

  for (std::size_t i = 0; i < layout.active.size(); ++i) {
    const auto idx = static_cast<Eigen::Index>(i);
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
      if (!std::isfinite(b.min_position_) || !std::isfinite(b.max_position_) ||
          b.min_position_ > b.max_position_)
        throw std::invalid_argument("Invalid position limits: " + active.name);
      lim.pos_lo[idx] = b.min_position_;
      lim.pos_hi[idx] = b.max_position_;
      lim.any_pos_bound = true;
    }
  }

  for (const auto& m : layout.mimics) {
    const auto root = static_cast<Eigen::Index>(m.root_index);
    const auto b = resolveBounds(*m.joint, m.name, overrides);
    if (m.factor == 0.0) continue;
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
      if (!std::isfinite(b.min_position_) || !std::isfinite(b.max_position_) ||
          b.min_position_ > b.max_position_)
        throw std::invalid_argument("Invalid position limits for mimic joint: " + m.name);
      foldInterval(lim.pos_lo[root], lim.pos_hi[root], b.min_position_, b.max_position_, m.factor,
                   m.offset);
      lim.any_pos_bound = true;
    }
  }

  for (std::size_t i = 0; i < layout.active.size(); ++i) {
    const auto idx = static_cast<Eigen::Index>(i);
    lim.vmin[idx] *= v_scale;
    lim.vmax[idx] *= v_scale;
    lim.amin[idx] *= a_scale;
    lim.amax[idx] *= a_scale;
    if (!validBounds(lim.vmin[idx], lim.vmax[idx]) || !validBounds(lim.amin[idx], lim.amax[idx]))
      throw std::invalid_argument("Incompatible active/mimic velocity or acceleration limits: " +
                                  layout.active[i].name);
    if (lim.pos_lo[idx] > lim.pos_hi[idx])
      throw std::invalid_argument("Incompatible active/mimic position limits: " +
                                  layout.active[i].name);
    const bool has_jerk = std::isfinite(lim.jmin[idx]) && std::isfinite(lim.jmax[idx]);
    if (has_jerk) {
      if (!validBounds(lim.jmin[idx], lim.jmax[idx]))
        throw std::invalid_argument("Incompatible active/mimic jerk limits: " +
                                    layout.active[i].name);
      lim.any_jerk = true;
    } else {
      lim.all_jerk = false;
    }
  }

  if (require_jerk && !lim.all_jerk)
    throw std::invalid_argument("Set jerk limits for every active joint in joint_limits.yaml (" +
                                group.getName() + ")");
  return lim;
}

using ToolVelocityFn = std::function<vegam::Vector(const vegam::Vector&, const vegam::Vector&)>;

ToolVelocityFn buildToolVelocityFn(const RobotTrajectory& input, const GroupLayout& layout,
                                   const MotionPlanRequest& req) {
  const auto* group = input.getGroup();
  const LinkModel* link = nullptr;
  if (!req.cartesian_speed_limited_link.empty()) {
    link = input.getRobotModel()->getLinkModel(req.cartesian_speed_limited_link);
    if (!link)
      throw std::invalid_argument("Unknown cartesian_speed_limited_link: " +
                                  req.cartesian_speed_limited_link);
    const auto& updated = group->getUpdatedLinkModelsSet();
    if (updated.find(link) == updated.end())
      throw std::invalid_argument("cartesian_speed_limited_link is not updated by group '" +
                                  group->getName() + "': " + link->getName());
  } else {
    const auto& links = group->getLinkModels();
    if (links.empty())
      throw std::invalid_argument("Planning group has no links for Cartesian speed limit: " +
                                  group->getName());
    link = links.back();
  }

  std::unordered_map<const JointModel*, std::pair<std::size_t, double>> joint_map;
  for (std::size_t i = 0; i < layout.active.size(); ++i) {
    joint_map.emplace(layout.active[i].joint, std::make_pair(i, 1.0));
  }
  for (const auto& m : layout.mimics) {
    joint_map.emplace(m.joint, std::make_pair(m.root_index, m.factor));
  }

  struct AncestorEntry {
    const JointModel* joint = nullptr;
    const LinkModel* child_link = nullptr;
    std::size_t root_index = 0;
    double factor = 1.0;
  };
  std::vector<AncestorEntry> chain;
  const LinkModel* cur = link;
  while (cur) {
    const JointModel* parent_joint = cur->getParentJointModel();
    if (!parent_joint) break;
    const auto it = joint_map.find(parent_joint);
    if (it != joint_map.end() &&
        (parent_joint->getType() == JointModel::REVOLUTE ||
         parent_joint->getType() == JointModel::PRISMATIC)) {
      chain.push_back({parent_joint, cur, it->second.first, it->second.second});
    }
    cur = parent_joint->getParentLinkModel();
  }

  struct StateCache {
    std::mutex mtx;
    RobotState state;
    explicit StateCache(const RobotState& s) : state(s) {}
  };
  auto cache = std::make_shared<StateCache>(input.getFirstWayPoint());

  return [cache, layout, link, chain = std::move(chain)](const vegam::Vector& q,
                                                         const vegam::Vector& qd) -> vegam::Vector {
    std::lock_guard<std::mutex> lock(cache->mtx);
    layout.writeStatePositions(cache->state, q);
    cache->state.updateLinkTransforms();
    const Eigen::Vector3d p_link = cache->state.getGlobalLinkTransform(link).translation();
    Eigen::Vector3d v = Eigen::Vector3d::Zero();
    for (const auto& entry : chain) {
      const double qd_joint = entry.factor * qd[static_cast<Eigen::Index>(entry.root_index)];
      const Eigen::Isometry3d& tf = cache->state.getGlobalLinkTransform(entry.child_link);
      if (entry.joint->getType() == JointModel::REVOLUTE) {
        const Eigen::Vector3d axis =
            tf.linear() * static_cast<const moveit::core::RevoluteJointModel*>(entry.joint)->getAxis();
        v += qd_joint * axis.cross(p_link - tf.translation());
      } else {
        const Eigen::Vector3d axis =
            tf.linear() *
            static_cast<const moveit::core::PrismaticJointModel*>(entry.joint)->getAxis();
        v += qd_joint * axis;
      }
    }
    return v;
  };
}

// Vegam enforces limits on its own grid. Also check the samples used by MoveIt.
void checkSample(const GroupLayout& layout, const EffectiveLimits& lim,
                 const vegam::Vector& position, const vegam::Vector& velocity,
                 const vegam::Vector& acceleration, const vegam::Vector& jerk,
                 const ToolVelocityFn& tool_vel, double max_cartesian_speed) {
  auto inside = [](double x, double lo, double hi) {
    constexpr double margin = 1e-6;
    return x >= lo * (1.0 + margin) && x <= hi * (1.0 + margin);
  };
  for (std::size_t j = 0; j < layout.active.size(); ++j) {
    const auto idx = static_cast<Eigen::Index>(j);
    const bool jerk_ok = !(std::isfinite(lim.jmin[idx]) && std::isfinite(lim.jmax[idx])) ||
                         inside(jerk[idx], lim.jmin[idx], lim.jmax[idx]);
    if (!inside(velocity[idx], lim.vmin[idx], lim.vmax[idx]) ||
        !inside(acceleration[idx], lim.amin[idx], lim.amax[idx]) || !jerk_ok)
      throw std::runtime_error("Sampled motion exceeds limits for " + layout.active[j].name);
  }
  if (tool_vel && max_cartesian_speed > 0.0) {
    const double speed = tool_vel(position, velocity).norm();
    if (!std::isfinite(speed) || speed > max_cartesian_speed * (1.0 + 1e-6))
      throw std::runtime_error("Sampled motion exceeds max_cartesian_speed");
  }
}

void checkEndpoints(const RobotTrajectory& input, const GroupLayout& layout,
                    const MotionPlanRequest* req, double rest_tol) {
  auto atRest = [rest_tol](double speed) { return std::abs(speed) <= rest_tol; };
  auto checkVar = [&](const std::string& name) {
    for (const auto* state : {&input.getFirstWayPoint(), &input.getLastWayPoint()}) {
      if (state->hasVelocities() && !atRest(state->getVariableVelocity(name)))
        throw std::invalid_argument("Only rest-to-rest motions are supported: " + name);
    }
    if (req && !req->start_state.joint_state.velocity.empty()) {
      const auto& start = req->start_state.joint_state;
      const auto it = std::find(start.name.begin(), start.name.end(), name);
      if (it != start.name.end() && !atRest(start.velocity[it - start.name.begin()]))
        throw std::invalid_argument("Nonzero requested start velocity: " + name);
    }
  };
  if (req && !req->start_state.joint_state.velocity.empty() &&
      req->start_state.joint_state.name.size() != req->start_state.joint_state.velocity.size())
    throw std::invalid_argument("Malformed start state velocities");
  for (const auto& a : layout.active) checkVar(a.name);
  for (const auto& m : layout.mimics) checkVar(m.name);
}

vegam::Vectors waypoints(const RobotTrajectory& input, const GroupLayout& layout,
                         const EffectiveLimits& lim) {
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
  const auto n = static_cast<Eigen::Index>(layout.dof());
  vegam::Vectors points;
  points.reserve(path.getWayPointCount());
  for (std::size_t i = 0; i < path.getWayPointCount(); ++i) {
    const auto& state = path.getWayPoint(i);
    if (!state.satisfiesBounds(group, 1e-9))
      throw std::invalid_argument("Invalid joint positions at waypoint " + std::to_string(i));
    vegam::Vector q(n);
    for (std::size_t j = 0; j < layout.active.size(); ++j) {
      const auto idx = static_cast<Eigen::Index>(j);
      double v = state.getVariablePosition(layout.active[j].var_index);
      if (!std::isfinite(v))
        throw std::invalid_argument("Invalid joint positions at waypoint " + std::to_string(i));
      if (v < lim.pos_lo[idx] - 1e-9 || v > lim.pos_hi[idx] + 1e-9)
        throw std::invalid_argument("Joint position violates effective limits at waypoint " +
                                    std::to_string(i) + ": " + layout.active[j].name);
      q[idx] = std::clamp(v, lim.pos_lo[idx], lim.pos_hi[idx]);
    }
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

double pointToSegmentLinf(const vegam::Vector& p, const vegam::Vector& a, const vegam::Vector& b) {
  const vegam::Vector d = b - a;
  const double len2 = d.squaredNorm();
  const double t = len2 > 0.0 ? std::clamp((p - a).dot(d) / len2, 0.0, 1.0) : 0.0;
  return (p - (a + t * d)).cwiseAbs().maxCoeff();
}

bool pathDeviatesFromPolyline(const vegam::PiecewisePolyPath& path, const vegam::Vectors& points) {
  if (hasBlendedCorner(path)) return true;
  const auto& wp_pos = path.waypointPositions();
  if (static_cast<std::size_t>(wp_pos.size()) == points.size()) {
    for (std::size_t i = 0; i < points.size(); ++i) {
      const double dev =
          (path.evalSingle(wp_pos[static_cast<Eigen::Index>(i)], 0) - points[i]).cwiseAbs().maxCoeff();
      if (dev > 1e-9) return true;
    }
    return false;
  }
  const auto& breaks = path.breakpoints();
  const vegam::Vector break_s =
      Eigen::Map<const vegam::Vector>(breaks.data(), static_cast<Eigen::Index>(breaks.size()));
  const vegam::Vectors break_q = path.eval(break_s, 0);
  for (const auto& p : points) {
    double best = kInf;
    for (std::size_t k = 0; k + 1 < break_q.size(); ++k) {
      best = std::min(best, pointToSegmentLinf(p, break_q[k], break_q[k + 1]));
      if (best <= 1e-9) break;
    }
    if (best > 1e-9) return true;
  }
  return false;
}

double longestValidSegment(const GroupLayout& layout, const Options& options) {
  double extent = 0.0;
  auto addExtent = [&](const JointModel* joint) {
    const double factor = joint->getDistanceFactor();
    if (!std::isfinite(factor) || factor < 0.0)
      throw std::invalid_argument("Invalid joint distance factor: " + joint->getName());
    const double e = joint->getMaximumExtent() * factor;
    if (!std::isfinite(e)) {
      extent = kInf;
      return false;
    }
    extent += e;
    return true;
  };
  for (const auto& a : layout.active) {
    if (!addExtent(a.joint)) break;
  }
  if (std::isfinite(extent)) {
    for (const auto& m : layout.mimics) {
      if (!addExtent(m.joint)) break;
    }
  }
  double step = std::isfinite(extent) && extent > 0.0
                    ? extent * options.longest_valid_segment_fraction
                    : kInf;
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

double weightedTangentNorm(const GroupLayout& layout, const vegam::Vector& v0,
                           const vegam::Vector& v1) {
  double sum = 0.0;
  for (std::size_t j = 0; j < layout.active.size(); ++j) {
    const auto idx = static_cast<Eigen::Index>(j);
    sum += layout.active[j].joint->getDistanceFactor() *
           std::max(std::abs(v0[idx]), std::abs(v1[idx]));
  }
  for (const auto& m : layout.mimics) {
    const auto root = static_cast<Eigen::Index>(m.root_index);
    sum += m.joint->getDistanceFactor() * std::abs(m.factor) *
           std::max(std::abs(v0[root]), std::abs(v1[root]));
  }
  return sum;
}

// Densely sample the geometric path before time parameterization so collision checking evaluates
// states spaced at most `max_step` apart in MoveIt's weighted L1 joint metric (matching
// ModelBasedPlanningContext::interpolateSolution()), while also preserving every breakpoint,
// blend midpoint (corner apex), and input waypoint position.
void samplePathForValidation(const RobotTrajectory& input, const GroupLayout& layout,
                             const vegam::PiecewisePolyPath& path, const Options& options,
                             double max_step, RobotTrajectory& samples) {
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
    const double length = (s1 - s0) * weightedTangentNorm(layout, anchor_v[k], anchor_v[k + 1]);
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
    layout.writeStatePositions(state, qi);
    if (!state.satisfiesBounds(group, 1e-9))
      throw std::runtime_error("Joint bounds violated on the blended path");
    state.update();
    samples.addSuffixWayPoint(state, 0.0);
  }
}

void parameterizePath(const RobotTrajectory& input, const GroupLayout& layout,
                      const EffectiveLimits& lim, const vegam::Vectors& points,
                      const vegam::PiecewisePolyPathPtr& path,
                      const vegam::LinearConstraintPtrs& constraints,
                      const ToolVelocityFn& tool_vel, double max_cartesian_speed, double period,
                      RobotTrajectory& output) {
  const auto* group = input.getGroup();

  vegam::PlanOptions settings;
  settings.cycle_time = period;
  settings.enforcement.tolerance = 1e-9;
  const auto result = vegam::plan(path, constraints, settings);
  if (!result.ok()) throw std::runtime_error(result.data.message);

  RobotState state(input.getFirstWayPoint());
  state.zeroVelocities();
  state.zeroAccelerations();

  if (result.data.stationary || result.trajectory->duration() == 0.0) {
    layout.writeStatePositions(state, points.front());
    state.update();
    output.addSuffixWayPoint(state, 0.0);
    layout.writeStatePositions(state, points.back());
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
    if (!q[i].allFinite()) throw std::runtime_error("Non-finite trajectory sample");
    checkSample(layout, lim, q[i], qd[i], qdd[i], qddd[i], tool_vel, max_cartesian_speed);
    layout.writeStatePositions(state, q[i]);
    layout.writeStateDerivatives(state, qd[i], qdd[i]);
    if (!state.satisfiesBounds(group, 1e-9))
      throw std::runtime_error("Joint bounds violated on the blended path");
    state.update();
    output.addSuffixWayPoint(state, i ? times[i] - times[i - 1] : 0.0);
  }
}

robot_trajectory::RobotTrajectoryPtr parameterizeImpl(
    const RobotTrajectory& input, const MotionPlanRequest* req,
    const planning_scene::PlanningScene* scene, const Options& options, double raw_v_scale,
    double raw_a_scale, const LimitOverrides& overrides) {
  const auto* group = input.getGroup();
  if (!group || !input.getWayPointCount())
    throw std::invalid_argument("Missing planning group or empty trajectory");
  if (scene && input.getRobotModel() != scene->getRobotModel())
    throw std::invalid_argument("Inconsistent robot model between trajectory and planning scene");
  if (req && !req->group_name.empty() && req->group_name != group->getName())
    throw std::invalid_argument("Inconsistent planning group between request and trajectory");
  validateOptions(options);

  if (req) {
    if (!std::isfinite(req->max_cartesian_speed) || req->max_cartesian_speed < 0.0)
      throw std::invalid_argument("max_cartesian_speed must be finite and nonnegative");
    if (!req->trajectory_constraints.constraints.empty())
      throw std::invalid_argument("trajectory_constraints are unsupported");
  }

  const double v_scale = scaling(raw_v_scale);
  const double a_scale = scaling(raw_a_scale);
  const GroupLayout layout = buildLayout(*group);
  const EffectiveLimits lim =
      computeLimits(*group, layout, v_scale, a_scale, options.require_jerk_limits, overrides);

  vegam::LinearConstraintPtrs constraints{
      std::make_shared<vegam::constraint::JointVelocity>(
          vegam::constraint::Limits(lim.vmin, lim.vmax)),
      std::make_shared<vegam::constraint::JointAcceleration>(
          vegam::constraint::Limits(lim.amin, lim.amax))};
  if (lim.any_jerk) {
    constraints.push_back(std::make_shared<vegam::constraint::JointJerk>(
        vegam::constraint::Limits(lim.jmin, lim.jmax)));
  }

  const double max_cartesian_speed = req ? req->max_cartesian_speed : 0.0;
  ToolVelocityFn tool_vel;
  if (max_cartesian_speed > 0.0) {
    tool_vel = buildToolVelocityFn(input, layout, *req);
    constraints.push_back(
        std::make_shared<vegam::constraint::ToolVelocityNorm>(tool_vel, max_cartesian_speed));
  }

  checkEndpoints(input, layout, req, options.rest_velocity_tolerance);
  const auto points = waypoints(input, layout, lim);

  if (points.size() == 1) {
    RobotState state(input.getFirstWayPoint());
    state.zeroVelocities();
    state.zeroAccelerations();
    state.update();
    if (scene) {
      RobotTrajectory check(input.getRobotModel(), group);
      check.addSuffixWayPoint(state, 0.0);
      if (!scene->isPathValid(check, req->path_constraints, req->goal_constraints,
                              group->getName()))
        throw std::runtime_error(
            "Trajectory failed scene validation at a fixed endpoint or on an unblended path");
    }
    auto output = std::make_shared<RobotTrajectory>(input.getRobotModel(), group);
    output->addSuffixWayPoint(state, 0.0).addSuffixWayPoint(state, options.sample_period);
    return output;
  }

  const double max_step = scene ? longestValidSegment(layout, options) : 0.0;
  double tolerance = options.blend_tolerance;
  double collinear_tol = options.collinear_tolerance;
  double smooth_tol = options.smooth_tolerance;

  auto checkValidationFailure = [&](const RobotTrajectory& checked,
                                    const std::vector<std::size_t>& invalid, bool has_blend,
                                    std::int64_t retries) {
    // MoveIt also reports feasibility and path/goal violations as invalid waypoints.
    // Blending cannot move either endpoint or alter an unsimplified collinear path.
    if (invalid.empty() || invalid.front() == 0 ||
        invalid.back() + 1 == checked.getWayPointCount() || !has_blend)
      throw std::runtime_error(
          "Trajectory failed scene validation at a fixed endpoint or on an unblended path");
    const bool collision = std::any_of(invalid.begin(), invalid.end(), [&](std::size_t i) {
      return scene->isStateColliding(checked.getWayPoint(i), group->getName());
    });
    if (!collision)
      throw std::runtime_error("Blended trajectory failed feasibility or constraint checks");
    if (retries >= options.max_blend_retries || tolerance * 0.5 == 0.0)
      throw std::runtime_error("Blended path still in collision after " + std::to_string(retries) +
                               " retries");
  };

  for (std::int64_t retries = 0;; ++retries) {
    // Always start from the planner's waypoints, never from a preceding blend.
    vegam::PiecewisePolyPathPtr path;
    try {
      vegam::BlendedWaypointsOptions blend_opts;
      blend_opts.collinear_tolerance = std::min(collinear_tol, tolerance);
      if (lim.any_pos_bound) {
        blend_opts.lower_bound = lim.pos_lo;
        blend_opts.upper_bound = lim.pos_hi;
      }
      path = vegam::PiecewisePolyPath::blendedWaypoints(points, tolerance, blend_opts);
    } catch (const std::invalid_argument& e) {
      if (retries > 0) {
        throw std::runtime_error("Blended path still in collision after " +
                                 std::to_string(retries) + " retries (" + e.what() + ")");
      }
      throw;
    }

    const bool blended_corner = hasBlendedCorner(*path);
    bool has_blend = blended_corner || pathDeviatesFromPolyline(*path, points);

    if (smooth_tol > 0.0 && blended_corner) {
      vegam::PathSmoothingOptions smooth_opts;
      if (lim.any_pos_bound) {
        smooth_opts.lower_bound = lim.pos_lo;
        smooth_opts.upper_bound = lim.pos_hi;
      }
      auto smoothed = std::dynamic_pointer_cast<vegam::PiecewisePolyPath>(
          vegam::smoothPath(path, smooth_tol, vegam::Vector(), smooth_opts));
      if (!smoothed)
        throw std::runtime_error("vegam::smoothPath did not return a PiecewisePolyPath");
      path = std::move(smoothed);
      has_blend = has_blend || pathDeviatesFromPolyline(*path, points);
    }

    if (scene) {
      // Densely sample and validate the interpolated geometric path before running vegam.
      RobotTrajectory path_samples(input.getRobotModel(), group);
      samplePathForValidation(input, layout, *path, options, max_step, path_samples);
      std::vector<std::size_t> invalid;
      if (!scene->isPathValid(path_samples, req->path_constraints, req->goal_constraints,
                              group->getName(), false, &invalid)) {
        checkValidationFailure(path_samples, invalid, has_blend, retries);
        tolerance *= 0.5;
        collinear_tol *= 0.5;
        smooth_tol *= 0.5;
        continue;
      }
    }

    auto output = std::make_shared<RobotTrajectory>(input.getRobotModel(), group);
    parameterizePath(input, layout, lim, points, path, constraints, tool_vel, max_cartesian_speed,
                     options.sample_period, *output);
    if (!scene) return output;

    std::vector<std::size_t> invalid;
    if (scene->isPathValid(*output, req->path_constraints, req->goal_constraints, group->getName(),
                           false, &invalid))
      return output;

    checkValidationFailure(*output, invalid, has_blend, retries);
    tolerance *= 0.5;
    collinear_tol *= 0.5;
    smooth_tol *= 0.5;
  }
}

bool computeTimeStampsImpl(RobotTrajectory& trajectory, const Options& options, double v_scale,
                           double a_scale, const LimitOverrides& overrides) {
  if (trajectory.empty()) return true;
  try {
    auto out = parameterizeImpl(trajectory, nullptr, nullptr, options, v_scale, a_scale, overrides);
    trajectory = *out;
    return true;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("vegam_moveit"), "Vegam time parameterization failed: %s",
                 e.what());
    return false;
  }
}
}  // namespace

robot_trajectory::RobotTrajectoryPtr parameterize(const RobotTrajectory& input,
                                                  const MotionPlanRequest& req,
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
