// SPDX-License-Identifier: MIT
// Benchmark comparing MoveIt 2 TOTG, TOTG+Ruckig, and vegam_moveit (TOPPRA & TOPPRA3)
// on identical raw geometric paths from official MoveIt 2 examples and issue reports.

#include <geometric_shapes/shapes.h>
#include <moveit/kinematic_constraints/utils.hpp>
#include <moveit/planning_pipeline/planning_pipeline.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/ruckig_traj_smoothing.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <ompl/util/RandomNumbers.h>
#include <rclcpp/rclcpp.hpp>
#include <vegam_moveit/time_parameterization.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using moveit::core::JointModelGroup;
using moveit::core::RobotModelPtr;
using moveit::core::RobotState;
using planning_interface::MotionPlanRequest;
using planning_interface::MotionPlanResponse;
using planning_scene::PlanningScene;
using planning_scene::PlanningScenePtr;
using robot_trajectory::RobotTrajectory;
using robot_trajectory::RobotTrajectoryPtr;

constexpr char kGroupName[] = "panda_arm";
constexpr char kTipLink[] = "panda_link8";
constexpr int kWarmupRuns = 1;
constexpr int kTimedRuns = 5;

struct ScopedJerkToggle {
  RobotModelPtr model;
  std::vector<std::string> names;
  std::vector<moveit::core::VariableBounds> saved;

  ScopedJerkToggle(const RobotModelPtr& m, const JointModelGroup* group, bool enable) : model(m) {
    for (const auto* joint : group->getActiveJointModels()) {
      const std::string& name = joint->getName();
      auto b = model->getVariableBounds(name);
      names.push_back(name);
      saved.push_back(b);
      b.jerk_bounded_ = enable;
      model->getJointModel(name)->setVariableBounds(name, b);
    }
  }
  ~ScopedJerkToggle() {
    for (std::size_t i = 0; i < names.size(); ++i) {
      model->getJointModel(names[i])->setVariableBounds(names[i], saved[i]);
    }
  }
};

struct MethodMetrics {
  std::string name;
  std::string label;
  bool success = false;
  std::string error;
  double solve_time_ms = 0.0;
  double duration_s = 0.0;
  std::size_t num_points = 0;

  double dt_min = 0.0;
  double dt_max = 0.0;
  double dt_last = 0.0;
  bool dt_uniform_interior = false;
  bool dt_uniform_all = false;

  double start_max_vel = 0.0;
  double start_max_acc = 0.0;
  double end_max_vel = 0.0;
  double end_max_acc = 0.0;

  double max_vel_ratio_reported = 0.0;
  double max_vel_ratio_fd = 0.0;
  double max_acc_ratio_reported = 0.0;
  std::string worst_acc_joint_reported;
  double worst_acc_val_reported = 0.0;
  double max_acc_ratio_fd = 0.0;
  std::string worst_acc_joint_fd;
  double worst_acc_val_fd = 0.0;

  double max_jerk_fd = 0.0;
  double max_jerk_ratio_fd = 0.0;
  std::string worst_jerk_joint_fd;
  double rms_jerk_fd = 0.0;

  double max_joint_path_dev_rad = 0.0;
  double max_eef_path_dev_mm = 0.0;

  bool scene_valid_waypoints = false;
  bool scene_valid_dense = false;
  bool scene_valid_collision_dense = false;

  std::vector<double> t;
  std::vector<std::vector<double>> q;
  std::vector<std::vector<double>> qd;
  std::vector<std::vector<double>> qdd;
  std::vector<std::vector<double>> qddd_fd;
};

struct Scenario {
  std::string id;
  std::string title;
  std::string source;
  std::string description;
  double vel_scale = 1.0;
  double acc_scale = 1.0;
  double cartesian_fraction = -1.0;
  double max_raw_chord_dev_rad = 0.0;
  PlanningScenePtr scene;
  MotionPlanRequest req;
  RobotTrajectoryPtr raw_path;
  std::vector<MethodMetrics> results;
};

std::string jsonEscape(const std::string& s) {
  std::ostringstream oss;
  for (char c : s) {
    switch (c) {
      case '"':
        oss << "\\\"";
        break;
      case '\\':
        oss << "\\\\";
        break;
      case '\b':
        oss << "\\b";
        break;
      case '\f':
        oss << "\\f";
        break;
      case '\n':
        oss << "\\n";
        break;
      case '\r':
        oss << "\\r";
        break;
      case '\t':
        oss << "\\t";
        break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          oss << "\\u" << std::hex << std::setw(4) << std::setfill('0')
              << static_cast<int>(static_cast<unsigned char>(c)) << std::dec;
        } else {
          oss << c;
        }
    }
  }
  return oss.str();
}

void writeDouble(std::ostream& os, double v) {
  if (!std::isfinite(v)) {
    os << "null";
    return;
  }
  os << std::setprecision(10) << v;
}

void writeVector(std::ostream& os, const std::vector<double>& vec) {
  os << "[";
  for (std::size_t i = 0; i < vec.size(); ++i) {
    if (i) os << ",";
    writeDouble(os, vec[i]);
  }
  os << "]";
}

void writeMatrix(std::ostream& os, const std::vector<std::vector<double>>& mat) {
  os << "[";
  for (std::size_t i = 0; i < mat.size(); ++i) {
    if (i) os << ",";
    writeVector(os, mat[i]);
  }
  os << "]";
}

double pointToSegmentDistLinf(const Eigen::VectorXd& p, const Eigen::VectorXd& a,
                              const Eigen::VectorXd& b) {
  const Eigen::VectorXd d = b - a;
  const double denom = d.squaredNorm();
  if (denom <= 1e-24) {
    return (p - a).cwiseAbs().maxCoeff();
  }
  const double alpha = std::clamp((p - a).dot(d) / denom, 0.0, 1.0);
  const Eigen::VectorXd proj = a + alpha * d;
  return (p - proj).cwiseAbs().maxCoeff();
}

double pointToSegmentDist3d(const Eigen::Vector3d& p, const Eigen::Vector3d& a,
                            const Eigen::Vector3d& b) {
  const Eigen::Vector3d d = b - a;
  const double denom = d.squaredNorm();
  if (denom <= 1e-24) {
    return (p - a).norm();
  }
  const double alpha = std::clamp((p - a).dot(d) / denom, 0.0, 1.0);
  return (p - (a + alpha * d)).norm();
}

std::vector<Eigen::VectorXd> extractJointWaypoints(const RobotTrajectory& traj,
                                                   const JointModelGroup* group) {
  std::vector<Eigen::VectorXd> pts;
  pts.reserve(traj.getWayPointCount());
  for (std::size_t i = 0; i < traj.getWayPointCount(); ++i) {
    Eigen::VectorXd q(group->getActiveVariableCount());
    traj.getWayPoint(i).copyJointGroupPositions(group, q);
    pts.push_back(q);
  }
  return pts;
}

std::vector<Eigen::Vector3d> sampleRawEefPolyline(const RobotTrajectory& raw,
                                                  const JointModelGroup* group,
                                                  const std::string& tip_link,
                                                  double max_joint_step = 0.002) {
  std::vector<Eigen::Vector3d> eef_pts;
  const auto n = raw.getWayPointCount();
  if (n == 0) return eef_pts;

  RobotState state(raw.getRobotModel());
  const Eigen::VectorXd first_q = [&]() {
    Eigen::VectorXd q(group->getActiveVariableCount());
    raw.getWayPoint(0).copyJointGroupPositions(group, q);
    return q;
  }();
  state = raw.getWayPoint(0);
  state.updateLinkTransforms();
  eef_pts.push_back(state.getGlobalLinkTransform(tip_link).translation());

  Eigen::VectorXd prev_q = first_q;
  for (std::size_t i = 1; i < n; ++i) {
    Eigen::VectorXd cur_q(group->getActiveVariableCount());
    raw.getWayPoint(i).copyJointGroupPositions(group, cur_q);
    const double max_delta = (cur_q - prev_q).cwiseAbs().maxCoeff();
    const std::size_t steps =
        std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(max_delta / max_joint_step)));
    for (std::size_t s = 1; s <= steps; ++s) {
      const double alpha = static_cast<double>(s) / static_cast<double>(steps);
      Eigen::VectorXd qi = prev_q + alpha * (cur_q - prev_q);
      state.setJointGroupActivePositions(group, qi);
      state.updateLinkTransforms();
      eef_pts.push_back(state.getGlobalLinkTransform(tip_link).translation());
    }
    prev_q = cur_q;
  }
  return eef_pts;
}

RobotTrajectoryPtr densifyTrajectory(const RobotTrajectory& traj, const JointModelGroup* group,
                                     double max_joint_step = 0.005) {
  auto dense = std::make_shared<RobotTrajectory>(traj.getRobotModel(), group);
  const auto n = traj.getWayPointCount();
  if (n == 0) return dense;

  dense->addSuffixWayPoint(traj.getWayPoint(0), 0.0);
  RobotState state(traj.getWayPoint(0));
  Eigen::VectorXd prev_q(group->getActiveVariableCount());
  traj.getWayPoint(0).copyJointGroupPositions(group, prev_q);

  for (std::size_t i = 1; i < n; ++i) {
    Eigen::VectorXd cur_q(group->getActiveVariableCount());
    traj.getWayPoint(i).copyJointGroupPositions(group, cur_q);
    const double dt_seg = traj.getWayPointDurationFromPrevious(i);
    const double max_delta = (cur_q - prev_q).cwiseAbs().maxCoeff();
    const std::size_t steps =
        std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(max_delta / max_joint_step)));
    for (std::size_t s = 1; s <= steps; ++s) {
      const double alpha = static_cast<double>(s) / static_cast<double>(steps);
      Eigen::VectorXd qi = prev_q + alpha * (cur_q - prev_q);
      state.setJointGroupActivePositions(group, qi);
      state.zeroVelocities();
      state.zeroAccelerations();
      state.update();
      dense->addSuffixWayPoint(state, dt_seg / static_cast<double>(steps));
    }
    prev_q = cur_q;
  }
  return dense;
}

double median(std::vector<double> vals) {
  if (vals.empty()) return 0.0;
  std::sort(vals.begin(), vals.end());
  const std::size_t mid = vals.size() / 2;
  if (vals.size() % 2 == 1) return vals[mid];
  return 0.5 * (vals[mid - 1] + vals[mid]);
}

MethodMetrics evaluateTrajectory(const std::string& name, const std::string& label,
                                 const RobotTrajectory& traj, const Scenario& scenario,
                                 const JointModelGroup* group,
                                 const std::vector<Eigen::VectorXd>& raw_q,
                                 const std::vector<Eigen::Vector3d>& raw_eef,
                                 double solve_time_ms) {
  MethodMetrics m;
  m.name = name;
  m.label = label;
  m.success = true;
  m.solve_time_ms = solve_time_ms;
  m.num_points = traj.getWayPointCount();
  m.duration_s = traj.getDuration();

  const auto& joints = group->getActiveJointModels();
  const std::size_t dof = joints.size();
  const auto& names = group->getActiveJointModelNames();

  m.t.resize(m.num_points);
  m.q.resize(m.num_points, std::vector<double>(dof, 0.0));
  m.qd.resize(m.num_points, std::vector<double>(dof, 0.0));
  m.qdd.resize(m.num_points, std::vector<double>(dof, 0.0));
  m.qddd_fd.resize(m.num_points, std::vector<double>(dof, 0.0));

  double t_cum = 0.0;
  for (std::size_t i = 0; i < m.num_points; ++i) {
    const double dt = (i == 0) ? 0.0 : traj.getWayPointDurationFromPrevious(i);
    t_cum += dt;
    m.t[i] = t_cum;
    const auto& s = traj.getWayPoint(i);
    for (std::size_t j = 0; j < dof; ++j) {
      m.q[i][j] = s.getVariablePosition(names[j]);
      m.qd[i][j] = s.hasVelocities() ? s.getVariableVelocity(names[j]) : 0.0;
      m.qdd[i][j] = s.hasAccelerations() ? s.getVariableAcceleration(names[j]) : 0.0;
    }
  }

  // Timestep uniformity
  if (m.num_points >= 2) {
    m.dt_min = std::numeric_limits<double>::infinity();
    m.dt_max = 0.0;
    m.dt_last = m.t.back() - m.t[m.t.size() - 2];
    const double ref_dt = m.t[1] - m.t[0];
    m.dt_uniform_interior = true;
    m.dt_uniform_all = true;
    for (std::size_t i = 1; i < m.num_points; ++i) {
      const double dt = m.t[i] - m.t[i - 1];
      m.dt_min = std::min(m.dt_min, dt);
      m.dt_max = std::max(m.dt_max, dt);
      const bool match = std::abs(dt - ref_dt) <= 1e-6;
      if (!match) {
        m.dt_uniform_all = false;
        if (i + 1 < m.num_points) m.dt_uniform_interior = false;
      }
    }
  }

  // Endpoint rest values
  if (m.num_points >= 1) {
    for (std::size_t j = 0; j < dof; ++j) {
      m.start_max_vel = std::max(m.start_max_vel, std::abs(m.qd.front()[j]));
      m.start_max_acc = std::max(m.start_max_acc, std::abs(m.qdd.front()[j]));
      m.end_max_vel = std::max(m.end_max_vel, std::abs(m.qd.back()[j]));
      m.end_max_acc = std::max(m.end_max_acc, std::abs(m.qdd.back()[j]));
    }
  }

  // Limits (scaled for vel/acc, unscaled for jerk matching MoveIt/vegam)
  std::vector<double> vmax(dof), amax(dof), jmax(dof);
  for (std::size_t j = 0; j < dof; ++j) {
    const auto& b = joints[j]->getVariableBounds().front();
    vmax[j] = scenario.vel_scale * b.max_velocity_;
    amax[j] = scenario.acc_scale * b.max_acceleration_;
    jmax[j] = b.jerk_bounded_ ? b.max_jerk_ : 300.0;
  }

  // Reported limits + finite differences
  double jerk_sq_integral = 0.0;
  double total_dt_jerk = 0.0;
  for (std::size_t i = 0; i < m.num_points; ++i) {
    for (std::size_t j = 0; j < dof; ++j) {
      const double vr = std::abs(m.qd[i][j]) / vmax[j];
      const double ar = std::abs(m.qdd[i][j]) / amax[j];
      if (vr > m.max_vel_ratio_reported) m.max_vel_ratio_reported = vr;
      if (ar > m.max_acc_ratio_reported) {
        m.max_acc_ratio_reported = ar;
        m.worst_acc_joint_reported = names[j];
        m.worst_acc_val_reported = std::abs(m.qdd[i][j]);
      }
    }
    if (i >= 1) {
      const double dt = m.t[i] - m.t[i - 1];
      if (dt > 1e-12) {
        total_dt_jerk += dt;
        for (std::size_t j = 0; j < dof; ++j) {
          const double v_fd = (m.q[i][j] - m.q[i - 1][j]) / dt;
          const double a_fd = (m.qd[i][j] - m.qd[i - 1][j]) / dt;
          const double j_fd = (m.qdd[i][j] - m.qdd[i - 1][j]) / dt;
          m.qddd_fd[i][j] = j_fd;

          const double vr = std::abs(v_fd) / vmax[j];
          const double ar = std::abs(a_fd) / amax[j];
          const double jr = std::abs(j_fd) / jmax[j];
          if (vr > m.max_vel_ratio_fd) m.max_vel_ratio_fd = vr;
          if (ar > m.max_acc_ratio_fd) {
            m.max_acc_ratio_fd = ar;
            m.worst_acc_joint_fd = names[j];
            m.worst_acc_val_fd = std::abs(a_fd);
          }
          if (std::abs(j_fd) > m.max_jerk_fd) {
            m.max_jerk_fd = std::abs(j_fd);
            m.max_jerk_ratio_fd = jr;
            m.worst_jerk_joint_fd = names[j];
          }
          jerk_sq_integral += dt * (j_fd * j_fd);
        }
      }
    }
  }
  if (total_dt_jerk > 0.0 && dof > 0) {
    m.rms_jerk_fd = std::sqrt(jerk_sq_integral / (total_dt_jerk * static_cast<double>(dof)));
  }

  // Geometric path deviation (joint-space L-inf and Cartesian EEF Euclidean)
  RobotState fk_state(traj.getRobotModel());
  for (std::size_t i = 0; i < m.num_points; ++i) {
    Eigen::VectorXd qi(dof);
    for (std::size_t j = 0; j < dof; ++j) qi[j] = m.q[i][j];
    double best_j = std::numeric_limits<double>::infinity();
    if (raw_q.size() == 1) {
      best_j = (qi - raw_q.front()).cwiseAbs().maxCoeff();
    } else {
      for (std::size_t k = 0; k + 1 < raw_q.size(); ++k) {
        best_j = std::min(best_j, pointToSegmentDistLinf(qi, raw_q[k], raw_q[k + 1]));
      }
    }
    m.max_joint_path_dev_rad = std::max(m.max_joint_path_dev_rad, best_j);

    fk_state = traj.getWayPoint(i);
    fk_state.updateLinkTransforms();
    const Eigen::Vector3d eef = fk_state.getGlobalLinkTransform(kTipLink).translation();
    double best_eef = std::numeric_limits<double>::infinity();
    if (raw_eef.size() == 1) {
      best_eef = (eef - raw_eef.front()).norm();
    } else {
      for (std::size_t k = 0; k + 1 < raw_eef.size(); ++k) {
        best_eef = std::min(best_eef, pointToSegmentDist3d(eef, raw_eef[k], raw_eef[k + 1]));
      }
    }
    m.max_eef_path_dev_mm = std::max(m.max_eef_path_dev_mm, best_eef * 1000.0);
  }

  // Scene validity checks
  m.scene_valid_waypoints = scenario.scene->isPathValid(
      traj, scenario.req.path_constraints, scenario.req.goal_constraints, kGroupName);
  auto dense = densifyTrajectory(traj, group, 0.005);
  m.scene_valid_dense = scenario.scene->isPathValid(
      *dense, scenario.req.path_constraints, scenario.req.goal_constraints, kGroupName);
  m.scene_valid_collision_dense = true;
  for (std::size_t i = 0; i < dense->getWayPointCount(); ++i) {
    if (scenario.scene->isStateColliding(dense->getWayPoint(i), kGroupName)) {
      m.scene_valid_collision_dense = false;
      break;
    }
  }

  return m;
}

MethodMetrics runMethod(const std::string& name, const std::string& label,
                        const Scenario& scenario, const JointModelGroup* group,
                        const std::vector<Eigen::VectorXd>& raw_q,
                        const std::vector<Eigen::Vector3d>& raw_eef,
                        const std::function<RobotTrajectoryPtr(const RobotTrajectory&)>& fn) {
  try {
    // Warmup
    for (int i = 0; i < kWarmupRuns; ++i) {
      auto copy = std::make_shared<RobotTrajectory>(*scenario.raw_path, true);
      auto out = fn(*copy);
      if (!out || out->getWayPointCount() == 0) {
        throw std::runtime_error("Parameterizer returned empty trajectory");
      }
    }
    std::vector<double> times_ms;
    times_ms.reserve(kTimedRuns);
    RobotTrajectoryPtr kept;
    for (int i = 0; i < kTimedRuns; ++i) {
      auto copy = std::make_shared<RobotTrajectory>(*scenario.raw_path, true);
      const auto t0 = std::chrono::steady_clock::now();
      auto out = fn(*copy);
      const auto t1 = std::chrono::steady_clock::now();
      if (!out || out->getWayPointCount() == 0) {
        throw std::runtime_error("Parameterizer returned empty trajectory");
      }
      times_ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
      if (i == 0) kept = out;
    }
    return evaluateTrajectory(name, label, *kept, scenario, group, raw_q, raw_eef,
                              median(times_ms));
  } catch (const std::exception& e) {
    MethodMetrics m;
    m.name = name;
    m.label = label;
    m.success = false;
    m.error = e.what();
    return m;
  }
}

double maxRawDeviationFromChord(const RobotTrajectory& traj, const JointModelGroup* group) {
  const auto pts = extractJointWaypoints(traj, group);
  if (pts.size() < 3) return 0.0;
  const Eigen::VectorXd chord = pts.back() - pts.front();
  const double len = chord.norm();
  double max_dev = 0.0;
  if (len <= 1e-12) {
    // Closed loop / exact reversal where start == end: deviation is max excursion from start.
    for (const auto& p : pts) {
      max_dev = std::max(max_dev, (p - pts.front()).cwiseAbs().maxCoeff());
    }
    return max_dev;
  }
  const Eigen::VectorXd dir = chord / len;
  for (const auto& p : pts) {
    const Eigen::VectorXd rel = p - pts.front();
    const double dev = (rel - rel.dot(dir) * dir).cwiseAbs().maxCoeff();
    max_dev = std::max(max_dev, dev);
  }
  return max_dev;
}

Scenario buildPlan6Scenario(planning_pipeline::PlanningPipeline& pipeline,
                            const RobotModelPtr& model, const JointModelGroup* group,
                            std::uint_fast32_t ompl_seed, double vel_scale, double acc_scale,
                            const std::string& id, const std::string& title,
                            RobotTrajectoryPtr reuse_raw = nullptr) {
  Scenario sc;
  sc.id = id;
  sc.title = title;
  sc.source = "moveit2_tutorials/doc/examples/move_group_interface/src/"
              "move_group_interface_tutorial.cpp (Plan 6)";
  sc.description =
      "Panda arm starting at 'ready', avoiding cuboid box1 (0.1 x 1.5 x 0.5 m at "
      "(0.48, 0.0, 0.25)) to reach pose (0.7, 0.0, 0.59), quat (x=-1, y=0, z=0, w=0).";
  sc.vel_scale = vel_scale;
  sc.acc_scale = acc_scale;
  sc.scene = std::make_shared<PlanningScene>(model);

  RobotState start(model);
  start.setToDefaultValues();
  if (!start.setToDefaultValues(group, "ready")) {
    throw std::runtime_error("Failed to set Panda 'ready' state");
  }
  start.update();
  sc.scene->setCurrentState(start);

  Eigen::Isometry3d box_pose = Eigen::Isometry3d::Identity();
  box_pose.translation() = Eigen::Vector3d(0.48, 0.0, 0.25);
  sc.scene->getWorldNonConst()->addToObject(
      "box1", std::make_shared<shapes::Box>(0.1, 1.5, 0.5), box_pose);

  geometry_msgs::msg::PoseStamped target;
  target.header.frame_id = "panda_link0";
  target.pose.orientation.w = 0.0;
  target.pose.orientation.x = -1.0;
  target.pose.orientation.y = 0.0;
  target.pose.orientation.z = 0.0;
  target.pose.position.x = 0.7;
  target.pose.position.y = 0.0;
  target.pose.position.z = 0.59;

  sc.req.group_name = kGroupName;
  sc.req.pipeline_id = "ompl";
  sc.req.planner_id = "RRTConnectkConfigDefault";
  sc.req.num_planning_attempts = 1;
  sc.req.allowed_planning_time = 5.0;
  sc.req.max_velocity_scaling_factor = vel_scale;
  sc.req.max_acceleration_scaling_factor = acc_scale;
  moveit::core::robotStateToRobotStateMsg(start, sc.req.start_state);
  sc.req.goal_constraints.push_back(
      kinematic_constraints::constructGoalConstraints(kTipLink, target, 1e-3, 1e-3));

  if (reuse_raw) {
    sc.raw_path = std::make_shared<RobotTrajectory>(*reuse_raw, true);
  } else {
    ompl::RNG::setSeed(ompl_seed);
    MotionPlanResponse res;
    if (!pipeline.generatePlan(sc.scene, sc.req, res) || !res.trajectory ||
        res.trajectory->getWayPointCount() < 2) {
      throw std::runtime_error("OMPL failed to generate Plan 6 geometric path");
    }
    auto copied = std::make_shared<RobotTrajectory>(*res.trajectory, true);
    // Ensure zero timestamps on the raw geometric path.
    for (std::size_t i = 0; i < copied->getWayPointCount(); ++i) {
      copied->setWayPointDurationFromPrevious(i, 0.0);
      copied->getWayPointPtr(i)->zeroVelocities();
      copied->getWayPointPtr(i)->zeroAccelerations();
    }
    sc.raw_path = copied;
  }
  sc.max_raw_chord_dev_rad = maxRawDeviationFromChord(*sc.raw_path, group);
  return sc;
}

Scenario buildPillarScenario(planning_pipeline::PlanningPipeline& pipeline,
                             const RobotModelPtr& model, const JointModelGroup* group,
                             std::uint_fast32_t ompl_seed) {
  Scenario sc;
  sc.id = "ompl_pillar_avoidance";
  sc.title = "OMPL RRTConnect Around Central Pillar (vegam_moveit Demo)";
  sc.source = "vegam_moveit/demo/plan_demo.py (left -> right around pillar)";
  sc.description =
      "Panda arm swinging from LEFT [1.35, 0.35, 0, -1.75, 0, 2.1, 0.785] to RIGHT "
      "[-1.35, 0.35, 0, -1.75, 0, 2.1, 0.785] around a central pillar (0.12 x 0.12 x 0.9 m at "
      "(0.55, 0.0, 0.45)).";
  sc.vel_scale = 1.0;
  sc.acc_scale = 1.0;
  sc.scene = std::make_shared<PlanningScene>(model);

  const std::vector<double> left_q = {1.35, 0.35, 0.0, -1.75, 0.0, 2.1, 0.785};
  const std::vector<double> right_q = {-1.35, 0.35, 0.0, -1.75, 0.0, 2.1, 0.785};
  RobotState start(model);
  start.setToDefaultValues();
  start.setJointGroupPositions(group, left_q);
  start.update();
  sc.scene->setCurrentState(start);

  RobotState goal(start);
  goal.setJointGroupPositions(group, right_q);
  goal.update();

  Eigen::Isometry3d box_pose = Eigen::Isometry3d::Identity();
  box_pose.translation() = Eigen::Vector3d(0.55, 0.0, 0.45);
  sc.scene->getWorldNonConst()->addToObject(
      "pillar", std::make_shared<shapes::Box>(0.12, 0.12, 0.9), box_pose);

  sc.req.group_name = kGroupName;
  sc.req.pipeline_id = "ompl";
  sc.req.planner_id = "RRTConnectkConfigDefault";
  sc.req.num_planning_attempts = 1;
  sc.req.allowed_planning_time = 5.0;
  sc.req.max_velocity_scaling_factor = 1.0;
  sc.req.max_acceleration_scaling_factor = 1.0;
  moveit::core::robotStateToRobotStateMsg(start, sc.req.start_state);
  sc.req.goal_constraints.push_back(
      kinematic_constraints::constructGoalConstraints(goal, group, 1e-3));

  // Filter out OMPL paths that graze or clip the real pillar (0.12 x 0.12 x 0.9 m) using an
  // inflated clearance scene solely for raw-path selection. All parameterizers and evaluators
  // still run against the real scene sc.scene.
  auto clearance_scene = std::make_shared<PlanningScene>(model);
  clearance_scene->setCurrentState(start);
  clearance_scene->getWorldNonConst()->addToObject(
      "pillar", std::make_shared<shapes::Box>(0.14, 0.14, 0.92), box_pose);

  for (std::uint_fast32_t attempt = 0; attempt < 15; ++attempt) {
    ompl::RNG::setSeed(ompl_seed + attempt);
    MotionPlanResponse res;
    if (!pipeline.generatePlan(sc.scene, sc.req, res) || !res.trajectory ||
        res.trajectory->getWayPointCount() < 3) {
      continue;
    }
    auto copied = std::make_shared<RobotTrajectory>(*res.trajectory, true);
    for (std::size_t i = 0; i < copied->getWayPointCount(); ++i) {
      copied->setWayPointDurationFromPrevious(i, 0.0);
      copied->getWayPointPtr(i)->zeroVelocities();
      copied->getWayPointPtr(i)->zeroAccelerations();
    }
    const double dev = maxRawDeviationFromChord(*copied, group);
    if (dev <= 0.05) continue;
    auto dense = densifyTrajectory(*copied, group, 0.005);
    bool clear = true;
    for (std::size_t i = 0; i < dense->getWayPointCount(); ++i) {
      if (clearance_scene->isStateColliding(dense->getWayPoint(i), kGroupName)) {
        clear = false;
        break;
      }
    }
    if (clear) {
      sc.raw_path = copied;
      sc.max_raw_chord_dev_rad = dev;
      return sc;
    }
  }
  throw std::runtime_error(
      "OMPL failed to generate a multi-corner clearance pillar-avoidance path within 15 seeds");
}

Scenario buildPlan4Scenario(const RobotModelPtr& model, const JointModelGroup* group) {
  Scenario sc;
  sc.id = "plan4_cartesian_triangle";
  sc.title = "MoveIt 2 Tutorial Plan 4: Cartesian Triangle Path";
  sc.source = "moveit2_tutorials/doc/examples/move_group_interface/src/"
              "move_group_interface_tutorial.cpp (Plan 4)";
  sc.description =
      "Cartesian triangle starting at (0.55, -0.05, 0.8), quat (w=1.0), stepping down 0.2 m, "
      "right 0.2 m, and diagonally back up/left/back with eef_step=0.01 m.";
  sc.vel_scale = 1.0;
  sc.acc_scale = 1.0;
  sc.scene = std::make_shared<PlanningScene>(model);

  RobotState start(model);
  start.setToDefaultValues();
  // Seed KDL IK from a fixed valid configuration so Plan 4 is deterministic across runs.
  const std::vector<double> ik_seed = {
      -1.060286687, 1.370794894, 2.233449945, -1.586433376,
      1.833855901, 2.214006692, -0.6832476761};
  start.setJointGroupPositions(group, ik_seed);
  start.update();
  geometry_msgs::msg::Pose start_pose2;
  start_pose2.orientation.w = 1.0;
  start_pose2.position.x = 0.55;
  start_pose2.position.y = -0.05;
  start_pose2.position.z = 0.8;
  if (!start.setFromIK(group, start_pose2, 1.0)) {
    throw std::runtime_error("IK failed for Plan 4 start_pose2");
  }
  start.update();
  const Eigen::Vector3d start_pos_err =
      start.getGlobalLinkTransform(kTipLink).translation() - Eigen::Vector3d(0.55, -0.05, 0.8);
  if (start_pos_err.norm() >= 1e-4) {
    throw std::runtime_error("Plan 4 start IK position error >= 1e-4 m");
  }
  sc.scene->setCurrentState(start);

  EigenSTL::vector_Isometry3d waypoints;
  Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
  p.translation() = Eigen::Vector3d(0.55, -0.05, 0.8);
  waypoints.push_back(p);
  p.translation().z() -= 0.2;
  waypoints.push_back(p);
  p.translation().y() -= 0.2;
  waypoints.push_back(p);
  p.translation().z() += 0.2;
  p.translation().y() += 0.2;
  p.translation().x() -= 0.2;
  waypoints.push_back(p);

  std::vector<std::shared_ptr<RobotState>> traj_states;
  const auto* link = model->getLinkModel(kTipLink);
  auto fraction = moveit::core::CartesianInterpolator::computeCartesianPath(
      &start, group, traj_states, link, waypoints, true, moveit::core::MaxEEFStep(0.01),
      moveit::core::CartesianPrecision{});
  sc.cartesian_fraction = fraction.value;
  if (traj_states.size() < 2) {
    throw std::runtime_error("CartesianInterpolator produced fewer than 2 waypoints");
  }

  sc.raw_path = std::make_shared<RobotTrajectory>(model, group);
  for (const auto& s : traj_states) {
    s->zeroVelocities();
    s->zeroAccelerations();
    s->update();
    sc.raw_path->addSuffixWayPoint(*s, 0.0);
  }
  sc.req.group_name = kGroupName;
  sc.req.max_velocity_scaling_factor = 1.0;
  sc.req.max_acceleration_scaling_factor = 1.0;
  moveit::core::robotStateToRobotStateMsg(start, sc.req.start_state);
  sc.max_raw_chord_dev_rad = maxRawDeviationFromChord(*sc.raw_path, group);
  return sc;
}

Scenario buildIssue2600Scenario(const RobotModelPtr& model, const JointModelGroup* group) {
  Scenario sc;
  sc.id = "issue2600_reversal";
  sc.title = "180-deg Joint Reversal (cf. MoveIt 2 #2600)";
  sc.source = "Inspired by moveit/moveit2#2600";
  sc.description =
      "11-waypoint U-turn path on panda_joint1 (0.0 -> +0.5 -> 0.0 rad) with other joints held "
      "at 'ready'. Tests corner/reversal handling and acceleration limits.";
  sc.vel_scale = 1.0;
  sc.acc_scale = 1.0;
  sc.scene = std::make_shared<PlanningScene>(model);

  RobotState state(model);
  state.setToDefaultValues();
  if (!state.setToDefaultValues(group, "ready")) {
    throw std::runtime_error("Failed to set Panda 'ready' state");
  }
  state.update();
  sc.scene->setCurrentState(state);

  sc.raw_path = std::make_shared<RobotTrajectory>(model, group);
  const std::vector<double> vals = {0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.4, 0.3, 0.2, 0.1, 0.0};
  for (double q0 : vals) {
    state.setVariablePosition("panda_joint1", q0);
    state.zeroVelocities();
    state.zeroAccelerations();
    state.update();
    sc.raw_path->addSuffixWayPoint(state, 0.0);
  }
  sc.req.group_name = kGroupName;
  sc.req.max_velocity_scaling_factor = 1.0;
  sc.req.max_acceleration_scaling_factor = 1.0;
  moveit::core::robotStateToRobotStateMsg(sc.raw_path->getFirstWayPoint(), sc.req.start_state);
  sc.max_raw_chord_dev_rad = maxRawDeviationFromChord(*sc.raw_path, group);
  return sc;
}

void writeJson(const std::string& path, const RobotModelPtr& model, const JointModelGroup* group,
               std::uint_fast32_t ompl_seed, double sample_period, double blend_tolerance,
               const std::vector<Scenario>& scenarios) {
  std::filesystem::create_directories(std::filesystem::path(path).parent_path());
  std::ofstream os(path);
  if (!os) throw std::runtime_error("Failed to open output JSON: " + path);

  const auto& names = group->getActiveJointModelNames();
  const auto& joints = group->getActiveJointModels();

  os << "{\n";
  os << "  \"metadata\": {\n";
  os << "    \"robot\": \"" << jsonEscape(model->getName()) << "\",\n";
  os << "    \"group\": \"" << kGroupName << "\",\n";
  os << "    \"tip_link\": \"" << kTipLink << "\",\n";
  os << "    \"ompl_seed\": " << ompl_seed << ",\n";
  os << "    \"sample_period\": ";
  writeDouble(os, sample_period);
  os << ",\n    \"blend_tolerance\": ";
  writeDouble(os, blend_tolerance);
  os << ",\n    \"timed_runs\": " << kTimedRuns << ",\n";
  os << "    \"joints\": [";
  for (std::size_t i = 0; i < names.size(); ++i) {
    if (i) os << ",";
    os << "\"" << jsonEscape(names[i]) << "\"";
  }
  os << "],\n    \"joint_limits\": {\n";
  for (std::size_t i = 0; i < joints.size(); ++i) {
    const auto& b = joints[i]->getVariableBounds().front();
    os << "      \"" << jsonEscape(names[i]) << "\": {"
       << "\"max_velocity\": ";
    writeDouble(os, b.max_velocity_);
    os << ", \"max_acceleration\": ";
    writeDouble(os, b.max_acceleration_);
    os << ", \"has_jerk_limits\": " << (b.jerk_bounded_ ? "true" : "false")
       << ", \"max_jerk\": ";
    writeDouble(os, b.jerk_bounded_ ? b.max_jerk_ : 0.0);
    os << "}" << (i + 1 < joints.size() ? "," : "") << "\n";
  }
  os << "    }\n  },\n";

  os << "  \"scenarios\": [\n";
  for (std::size_t si = 0; si < scenarios.size(); ++si) {
    const auto& sc = scenarios[si];
    const auto raw_q = extractJointWaypoints(*sc.raw_path, group);
    std::vector<std::vector<double>> raw_q_vec;
    raw_q_vec.reserve(raw_q.size());
    for (const auto& v : raw_q) {
      raw_q_vec.emplace_back(v.data(), v.data() + v.size());
    }

    os << "    {\n";
    os << "      \"id\": \"" << jsonEscape(sc.id) << "\",\n";
    os << "      \"title\": \"" << jsonEscape(sc.title) << "\",\n";
    os << "      \"source\": \"" << jsonEscape(sc.source) << "\",\n";
    os << "      \"description\": \"" << jsonEscape(sc.description) << "\",\n";
    os << "      \"vel_scale\": ";
    writeDouble(os, sc.vel_scale);
    os << ",\n      \"acc_scale\": ";
    writeDouble(os, sc.acc_scale);
    os << ",\n      \"cartesian_fraction\": ";
    writeDouble(os, sc.cartesian_fraction);
    os << ",\n      \"max_raw_chord_dev_rad\": ";
    writeDouble(os, sc.max_raw_chord_dev_rad);
    os << ",\n      \"raw_waypoints_count\": " << sc.raw_path->getWayPointCount() << ",\n";
    os << "      \"raw_waypoints\": ";
    writeMatrix(os, raw_q_vec);
    os << ",\n      \"methods\": [\n";

    for (std::size_t mi = 0; mi < sc.results.size(); ++mi) {
      const auto& m = sc.results[mi];
      os << "        {\n";
      os << "          \"name\": \"" << jsonEscape(m.name) << "\",\n";
      os << "          \"label\": \"" << jsonEscape(m.label) << "\",\n";
      os << "          \"success\": " << (m.success ? "true" : "false") << ",\n";
      os << "          \"error\": \"" << jsonEscape(m.error) << "\",\n";
      os << "          \"solve_time_ms\": ";
      writeDouble(os, m.solve_time_ms);
      os << ",\n          \"duration_s\": ";
      writeDouble(os, m.duration_s);
      os << ",\n          \"num_points\": " << m.num_points << ",\n";
      os << "          \"dt_min\": ";
      writeDouble(os, m.dt_min);
      os << ",\n          \"dt_max\": ";
      writeDouble(os, m.dt_max);
      os << ",\n          \"dt_last\": ";
      writeDouble(os, m.dt_last);
      os << ",\n          \"dt_uniform_interior\": "
         << (m.dt_uniform_interior ? "true" : "false") << ",\n";
      os << "          \"dt_uniform_all\": " << (m.dt_uniform_all ? "true" : "false") << ",\n";
      os << "          \"start_max_vel\": ";
      writeDouble(os, m.start_max_vel);
      os << ",\n          \"start_max_acc\": ";
      writeDouble(os, m.start_max_acc);
      os << ",\n          \"end_max_vel\": ";
      writeDouble(os, m.end_max_vel);
      os << ",\n          \"end_max_acc\": ";
      writeDouble(os, m.end_max_acc);
      os << ",\n          \"max_vel_ratio_reported\": ";
      writeDouble(os, m.max_vel_ratio_reported);
      os << ",\n          \"max_vel_ratio_fd\": ";
      writeDouble(os, m.max_vel_ratio_fd);
      os << ",\n          \"max_acc_ratio_reported\": ";
      writeDouble(os, m.max_acc_ratio_reported);
      os << ",\n          \"worst_acc_joint_reported\": \""
         << jsonEscape(m.worst_acc_joint_reported) << "\",\n";
      os << "          \"worst_acc_val_reported\": ";
      writeDouble(os, m.worst_acc_val_reported);
      os << ",\n          \"max_acc_ratio_fd\": ";
      writeDouble(os, m.max_acc_ratio_fd);
      os << ",\n          \"worst_acc_joint_fd\": \"" << jsonEscape(m.worst_acc_joint_fd) << "\",\n";
      os << "          \"worst_acc_val_fd\": ";
      writeDouble(os, m.worst_acc_val_fd);
      os << ",\n          \"max_jerk_fd\": ";
      writeDouble(os, m.max_jerk_fd);
      os << ",\n          \"max_jerk_ratio_fd\": ";
      writeDouble(os, m.max_jerk_ratio_fd);
      os << ",\n          \"worst_jerk_joint_fd\": \"" << jsonEscape(m.worst_jerk_joint_fd)
         << "\",\n";
      os << "          \"rms_jerk_fd\": ";
      writeDouble(os, m.rms_jerk_fd);
      os << ",\n          \"max_joint_path_dev_rad\": ";
      writeDouble(os, m.max_joint_path_dev_rad);
      os << ",\n          \"max_eef_path_dev_mm\": ";
      writeDouble(os, m.max_eef_path_dev_mm);
      os << ",\n          \"scene_valid_waypoints\": "
         << (m.scene_valid_waypoints ? "true" : "false") << ",\n";
      os << "          \"scene_valid_dense\": " << (m.scene_valid_dense ? "true" : "false")
         << ",\n";
      os << "          \"scene_valid_collision_dense\": "
         << (m.scene_valid_collision_dense ? "true" : "false") << ",\n";
      os << "          \"t\": ";
      writeVector(os, m.t);
      os << ",\n          \"q\": ";
      writeMatrix(os, m.q);
      os << ",\n          \"qd\": ";
      writeMatrix(os, m.qd);
      os << ",\n          \"qdd\": ";
      writeMatrix(os, m.qdd);
      os << ",\n          \"qddd_fd\": ";
      writeMatrix(os, m.qddd_fd);
      os << "\n        }" << (mi + 1 < sc.results.size() ? "," : "") << "\n";
    }
    os << "      ]\n    }" << (si + 1 < scenarios.size() ? "," : "") << "\n";
  }
  os << "  ]\n}\n";
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    {
      rclcpp::NodeOptions node_options;
      node_options.automatically_declare_parameters_from_overrides(true);
      auto node = rclcpp::Node::make_shared("compare_parameterizers", node_options);

    auto getOr = [&](const std::string& key, auto def) {
      if (!node->has_parameter(key)) node->declare_parameter(key, def);
      auto val = def;
      node->get_parameter(key, val);
      return val;
    };

    const std::string output_json = getOr("output_json", std::string("/out/results.json"));
    const std::int64_t ompl_seed_i = getOr("ompl_seed", static_cast<std::int64_t>(42));
    const double sample_period = getOr("sample_period", 0.004);
    const double blend_tolerance = getOr("blend_tolerance", 0.01);
    const auto ompl_seed = static_cast<std::uint_fast32_t>(ompl_seed_i);

    robot_model_loader::RobotModelLoader loader(node, "robot_description", true);
    const auto model = loader.getModel();
    if (!model) throw std::runtime_error("Failed to load robot model from robot_description");
    const auto* group = model->getJointModelGroup(kGroupName);
    if (!group) throw std::runtime_error("Missing planning group panda_arm");

    std::cout << "Loaded robot model '" << model->getName() << "' with group '" << kGroupName
              << "' (" << group->getActiveVariableCount() << " active joints).\n";
    for (const auto* j : group->getActiveJointModels()) {
      const auto& b = j->getVariableBounds().front();
      std::cout << "  " << j->getName() << ": vmax=" << b.max_velocity_
                << " amax=" << b.max_acceleration_
                << " jerk_bounded=" << (b.jerk_bounded_ ? "true" : "false")
                << " jmax=" << b.max_jerk_ << "\n";
    }

    // Keep PlanningPipeline alive longer than all OMPL-produced trajectories so pluginlib
    // does not unload the plugin .so before RobotTrajectory shared_ptr deleters run.
    planning_pipeline::PlanningPipeline pipeline(
        model, node, "ompl", {"ompl_interface/OMPLPlanner"}, {}, {});

    std::vector<Scenario> scenarios;
    auto plan6 = buildPlan6Scenario(
        pipeline, model, group, ompl_seed, 1.0, 1.0, "plan6_ompl_obstacle",
        "MoveIt 2 Tutorial Plan 6: OMPL Around Box Obstacle");
    auto plan6_scaled = buildPlan6Scenario(
        pipeline, model, group, ompl_seed, 0.5, 0.5, "plan6_ompl_scaled_05",
        "MoveIt 2 Tutorial Plan 6: Scaled (vel=0.5, acc=0.5)", plan6.raw_path);
    scenarios.push_back(std::move(plan6));
    scenarios.push_back(std::move(plan6_scaled));
    scenarios.push_back(buildPlan4Scenario(model, group));
    scenarios.push_back(buildPillarScenario(pipeline, model, group, ompl_seed));
    scenarios.push_back(buildIssue2600Scenario(model, group));

    for (auto& sc : scenarios) {
      std::cout << "\n=== Scenario: " << sc.id << " (" << sc.raw_path->getWayPointCount()
                << " raw waypoints, chord_dev=" << std::fixed << std::setprecision(4)
                << sc.max_raw_chord_dev_rad << " rad";
      if (sc.cartesian_fraction >= 0.0) {
        std::cout << ", cartesian_fraction=" << sc.cartesian_fraction;
      }
      std::cout << ") ===\n";

      const auto raw_q = extractJointWaypoints(*sc.raw_path, group);
      const auto raw_eef = sampleRawEefPolyline(*sc.raw_path, group, kTipLink, 0.002);

      // ================= Tier 1: MoveIt 2 default tolerance (0.1 rad) =================

      // 1. TOTG default (path_tolerance=0.1, resample_dt=0.1)
      sc.results.push_back(runMethod(
          "totg_default", "TOTG (tol=0.1, dt=0.1)", sc, group, raw_q, raw_eef,
          [&](const RobotTrajectory& in) -> RobotTrajectoryPtr {
            auto out = std::make_shared<RobotTrajectory>(in, true);
            trajectory_processing::TimeOptimalTrajectoryGeneration totg(0.1, 0.1);
            if (!totg.computeTimeStamps(*out, sc.vel_scale, sc.acc_scale)) {
              throw std::runtime_error("TOTG computeTimeStamps returned false");
            }
            return out;
          }));

      // 2. TOTG default tolerance at 250 Hz controller rate (tol=0.1, dt=0.004)
      sc.results.push_back(runMethod(
          "totg_01_250hz", "TOTG (tol=0.1, dt=0.004)", sc, group, raw_q, raw_eef,
          [&](const RobotTrajectory& in) -> RobotTrajectoryPtr {
            auto out = std::make_shared<RobotTrajectory>(in, true);
            trajectory_processing::TimeOptimalTrajectoryGeneration totg(0.1, sample_period);
            if (!totg.computeTimeStamps(*out, sc.vel_scale, sc.acc_scale)) {
              throw std::runtime_error("TOTG computeTimeStamps returned false");
            }
            return out;
          }));

      // 3. TOTG default + Ruckig smoothing (exact AddRuckigTrajectorySmoothing default:
      //    mitigate_overshoot = false)
      sc.results.push_back(runMethod(
          "totg_default_ruckig", "TOTG (tol=0.1, dt=0.1) + Ruckig", sc, group, raw_q, raw_eef,
          [&](const RobotTrajectory& in) -> RobotTrajectoryPtr {
            auto out = std::make_shared<RobotTrajectory>(in, true);
            trajectory_processing::TimeOptimalTrajectoryGeneration totg(0.1, 0.1);
            if (!totg.computeTimeStamps(*out, sc.vel_scale, sc.acc_scale)) {
              throw std::runtime_error("TOTG computeTimeStamps returned false");
            }
            if (!trajectory_processing::RuckigSmoothing::applySmoothing(
                    *out, sc.vel_scale, sc.acc_scale)) {
              throw std::runtime_error("RuckigSmoothing::applySmoothing returned false");
            }
            return out;
          }));

      // 4. TOTG (tol=0.1, 250 Hz) + Ruckig smoothing
      sc.results.push_back(runMethod(
          "totg_01_ruckig", "TOTG (tol=0.1, dt=0.004) + Ruckig", sc, group, raw_q, raw_eef,
          [&](const RobotTrajectory& in) -> RobotTrajectoryPtr {
            auto out = std::make_shared<RobotTrajectory>(in, true);
            trajectory_processing::TimeOptimalTrajectoryGeneration totg(0.1, sample_period);
            if (!totg.computeTimeStamps(*out, sc.vel_scale, sc.acc_scale)) {
              throw std::runtime_error("TOTG computeTimeStamps returned false");
            }
            if (!trajectory_processing::RuckigSmoothing::applySmoothing(
                    *out, sc.vel_scale, sc.acc_scale)) {
              throw std::runtime_error("RuckigSmoothing::applySmoothing returned false");
            }
            return out;
          }));

      // 5. vegam TOPPRA (2nd-order, tol=0.1: blend=0.1, col=0.05)
      sc.results.push_back(runMethod(
          "vegam_toppra_01", "vegam TOPPRA (tol=0.1, col=0.05)", sc, group, raw_q, raw_eef,
          [&](const RobotTrajectory& in) -> RobotTrajectoryPtr {
            ScopedJerkToggle guard(model, group, false);
            vegam_moveit::Options opts;
            opts.sample_period = sample_period;
            opts.blend_tolerance = 0.1;
            opts.collinear_tolerance = 0.05;
            opts.require_jerk_limits = false;
            return vegam_moveit::parameterize(in, sc.req, *sc.scene, opts);
          }));

      // 6. vegam TOPPRA3 (3rd-order, tol=0.1: blend=0.1, col=0.05)
      sc.results.push_back(runMethod(
          "vegam_toppra3_01", "vegam TOPPRA3 (tol=0.1, col=0.05)", sc, group, raw_q, raw_eef,
          [&](const RobotTrajectory& in) -> RobotTrajectoryPtr {
            vegam_moveit::Options opts;
            opts.sample_period = sample_period;
            opts.blend_tolerance = 0.1;
            opts.collinear_tolerance = 0.05;
            opts.require_jerk_limits = true;
            return vegam_moveit::parameterize(in, sc.req, *sc.scene, opts);
          }));

      // 7. vegam TOPPRA3 (3rd-order, tol=0.1 smooth: blend=0.05, col=0.05, smooth=0.05)
      sc.results.push_back(runMethod(
          "vegam_toppra3_01_smooth", "vegam TOPPRA3 (tol=0.1, smooth=0.05)", sc, group, raw_q,
          raw_eef, [&](const RobotTrajectory& in) -> RobotTrajectoryPtr {
            vegam_moveit::Options opts;
            opts.sample_period = sample_period;
            opts.blend_tolerance = 0.05;
            opts.collinear_tolerance = 0.05;
            opts.smooth_tolerance = 0.05;
            opts.require_jerk_limits = true;
            return vegam_moveit::parameterize(in, sc.req, *sc.scene, opts);
          }));

      // ================= Tier 2: Tight path tolerance (0.01 rad) =================

      // 8. TOTG tight (path_tolerance=0.01, resample_dt=0.004)
      sc.results.push_back(runMethod(
          "totg_tight", "TOTG (tol=0.01, dt=0.004)", sc, group, raw_q, raw_eef,
          [&](const RobotTrajectory& in) -> RobotTrajectoryPtr {
            auto out = std::make_shared<RobotTrajectory>(in, true);
            trajectory_processing::TimeOptimalTrajectoryGeneration totg(blend_tolerance,
                                                                        sample_period);
            if (!totg.computeTimeStamps(*out, sc.vel_scale, sc.acc_scale)) {
              throw std::runtime_error("TOTG computeTimeStamps returned false");
            }
            return out;
          }));

      // 9. TOTG tight + Ruckig smoothing
      sc.results.push_back(runMethod(
          "totg_tight_ruckig", "TOTG (tol=0.01, dt=0.004) + Ruckig", sc, group, raw_q, raw_eef,
          [&](const RobotTrajectory& in) -> RobotTrajectoryPtr {
            auto out = std::make_shared<RobotTrajectory>(in, true);
            trajectory_processing::TimeOptimalTrajectoryGeneration totg(blend_tolerance,
                                                                        sample_period);
            if (!totg.computeTimeStamps(*out, sc.vel_scale, sc.acc_scale)) {
              throw std::runtime_error("TOTG computeTimeStamps returned false");
            }
            if (!trajectory_processing::RuckigSmoothing::applySmoothing(
                    *out, sc.vel_scale, sc.acc_scale)) {
              throw std::runtime_error("RuckigSmoothing::applySmoothing returned false");
            }
            return out;
          }));

      // 10. vegam TOPPRA (2nd-order, tight raw baseline: blend=0.01, col=1e-6)
      sc.results.push_back(runMethod(
          "vegam_toppra_tight_raw", "vegam TOPPRA (tol=0.01, col=1e-6)", sc, group, raw_q, raw_eef,
          [&](const RobotTrajectory& in) -> RobotTrajectoryPtr {
            ScopedJerkToggle guard(model, group, false);
            vegam_moveit::Options opts;
            opts.sample_period = sample_period;
            opts.blend_tolerance = blend_tolerance;
            // Explicit: the Options default is now 0.005, which would duplicate method 12.
            opts.collinear_tolerance = 1e-6;
            opts.require_jerk_limits = false;
            return vegam_moveit::parameterize(in, sc.req, *sc.scene, opts);
          }));

      // 11. vegam TOPPRA3 (3rd-order, tight raw baseline: blend=0.01, col=1e-6)
      sc.results.push_back(runMethod(
          "vegam_toppra3_tight_raw", "vegam TOPPRA3 (tol=0.01, col=1e-6)", sc, group, raw_q,
          raw_eef, [&](const RobotTrajectory& in) -> RobotTrajectoryPtr {
            vegam_moveit::Options opts;
            opts.sample_period = sample_period;
            opts.blend_tolerance = blend_tolerance;
            // Explicit: the Options default is now 0.005, which would duplicate method 13.
            opts.collinear_tolerance = 1e-6;
            opts.require_jerk_limits = true;
            return vegam_moveit::parameterize(in, sc.req, *sc.scene, opts);
          }));

      // 12. vegam TOPPRA (2nd-order, tight col: blend=0.01, col=0.005)
      sc.results.push_back(runMethod(
          "vegam_toppra_tight_col", "vegam TOPPRA (tol=0.01, col=0.005)", sc, group, raw_q,
          raw_eef, [&](const RobotTrajectory& in) -> RobotTrajectoryPtr {
            ScopedJerkToggle guard(model, group, false);
            vegam_moveit::Options opts;
            opts.sample_period = sample_period;
            opts.blend_tolerance = blend_tolerance;
            opts.collinear_tolerance = 0.005;
            opts.require_jerk_limits = false;
            return vegam_moveit::parameterize(in, sc.req, *sc.scene, opts);
          }));

      // 13. vegam TOPPRA3 (3rd-order, tight col: blend=0.01, col=0.005)
      sc.results.push_back(runMethod(
          "vegam_toppra3_tight_col", "vegam TOPPRA3 (tol=0.01, col=0.005)", sc, group, raw_q,
          raw_eef, [&](const RobotTrajectory& in) -> RobotTrajectoryPtr {
            vegam_moveit::Options opts;
            opts.sample_period = sample_period;
            opts.blend_tolerance = blend_tolerance;
            opts.collinear_tolerance = 0.005;
            opts.require_jerk_limits = true;
            return vegam_moveit::parameterize(in, sc.req, *sc.scene, opts);
          }));

      // 14. vegam TOPPRA (2nd-order, tight smooth: blend=0.005, col=0.005, smooth=0.005)
      sc.results.push_back(runMethod(
          "vegam_toppra_tight_smooth", "vegam TOPPRA (tol=0.01, smooth=0.005)", sc, group, raw_q,
          raw_eef, [&](const RobotTrajectory& in) -> RobotTrajectoryPtr {
            ScopedJerkToggle guard(model, group, false);
            vegam_moveit::Options opts;
            opts.sample_period = sample_period;
            opts.blend_tolerance = 0.005;
            opts.collinear_tolerance = 0.005;
            opts.smooth_tolerance = 0.005;
            opts.require_jerk_limits = false;
            return vegam_moveit::parameterize(in, sc.req, *sc.scene, opts);
          }));

      // 15. vegam TOPPRA3 (3rd-order, tight smooth: blend=0.005, col=0.005, smooth=0.005)
      sc.results.push_back(runMethod(
          "vegam_toppra3_tight_smooth", "vegam TOPPRA3 (tol=0.01, smooth=0.005)", sc, group, raw_q,
          raw_eef, [&](const RobotTrajectory& in) -> RobotTrajectoryPtr {
            vegam_moveit::Options opts;
            opts.sample_period = sample_period;
            opts.blend_tolerance = 0.005;
            opts.collinear_tolerance = 0.005;
            opts.smooth_tolerance = 0.005;
            opts.require_jerk_limits = true;
            return vegam_moveit::parameterize(in, sc.req, *sc.scene, opts);
          }));

      for (const auto& m : sc.results) {
        if (!m.success) {
          std::cout << "  [" << m.name << "] FAILED: " << m.error << "\n";
        } else {
          std::cout << "  [" << m.name << "] T=" << std::fixed << std::setprecision(3)
                    << m.duration_s << "s pts=" << m.num_points
                    << " solve=" << m.solve_time_ms << "ms"
                    << " acc_rep=" << (m.max_acc_ratio_reported * 100.0) << "%"
                    << " acc_fd=" << (m.max_acc_ratio_fd * 100.0) << "%"
                    << " jerk_fd=" << std::setprecision(1) << m.max_jerk_fd
                    << " (" << (m.max_jerk_ratio_fd * 100.0) << "%)"
                    << " dev=" << std::setprecision(4) << m.max_joint_path_dev_rad << "rad"
                    << " eef=" << std::setprecision(2) << m.max_eef_path_dev_mm << "mm"
                    << " valid_wp=" << m.scene_valid_waypoints
                    << " valid_dense=" << m.scene_valid_dense
                    << " col_dense=" << m.scene_valid_collision_dense << "\n";
        }
      }
    }

    writeJson(output_json, model, group, ompl_seed, sample_period, blend_tolerance, scenarios);
    std::cout << "\nWrote results to " << output_json << "\n" << std::flush;
    }
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "Benchmark failed: " << e.what() << "\n";
    rclcpp::shutdown();
    return 1;
  }
}
