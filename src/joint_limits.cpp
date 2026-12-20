// SPDX-License-Identifier: MIT
#include "joint_limits.hpp"

#include <algorithm>
#include <utility>

namespace vegam_moveit::detail {
namespace {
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
}  // namespace

double effectiveScaling(double value) {
  if (value == 0.0) return 1.0;
  if (!(value > 0.0 && value <= 1.0))
    throw std::invalid_argument("Scaling factors must be in [0, 1]");
  return value;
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
}  // namespace vegam_moveit::detail
