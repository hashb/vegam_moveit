// SPDX-License-Identifier: MIT
#include <vegam_moveit/time_parameterization.hpp>

#include <gtest/gtest.h>
#include <geometric_shapes/shapes.h>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/kinematic_constraints/utils.hpp>
#include <moveit/planning_interface/planning_response_adapter.hpp>
#include <moveit/planning_pipeline/planning_pipeline.hpp>
#include <moveit/robot_model/prismatic_joint_model.hpp>
#include <moveit/robot_model/revolute_joint_model.hpp>
#include <moveit/utils/robot_model_test_utils.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>

#include <cmath>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

namespace {
using moveit::core::RobotState;
using robot_trajectory::RobotTrajectory;
using vegam_moveit::parameterize;
using Adapter = planning_interface::PlanningResponseAdapter;
constexpr auto kPlugin = "vegam_moveit/AddVegamTimeParameterization";

void setLimits(const moveit::core::RobotModelPtr& model, const std::string& name, bool jerk,
               double vel = 1.0, double acc = 2.0, double max_jerk = 20.0) {
  auto b = model->getVariableBounds(name);
  b.velocity_bounded_ = true;
  b.min_velocity_ = -vel;
  b.max_velocity_ = vel;
  b.acceleration_bounded_ = true;
  b.min_acceleration_ = -acc;
  b.max_acceleration_ = acc;
  b.jerk_bounded_ = jerk;
  b.min_jerk_ = -max_jerk;
  b.max_jerk_ = max_jerk;
  model->getJointModel(name)->setVariableBounds(name, b);
}

Eigen::Vector3d computeLinkLinearVelocity(const RobotState& state,
                                          const moveit::core::JointModelGroup* group,
                                          const std::string& link_name) {
  RobotState copy(state);
  copy.updateLinkTransforms();
  const auto* link = copy.getRobotModel()->getLinkModel(link_name);
  const Eigen::Vector3d p_link = copy.getGlobalLinkTransform(link).translation();
  Eigen::Vector3d v = Eigen::Vector3d::Zero();
  const auto* cur = link;
  while (cur) {
    const auto* joint = cur->getParentJointModel();
    if (!joint) break;
    if (group->hasJointModel(joint->getName()) &&
        (joint->getType() == moveit::core::JointModel::REVOLUTE ||
         joint->getType() == moveit::core::JointModel::PRISMATIC)) {
      const double qd = copy.getVariableVelocity(joint->getName());
      const Eigen::Isometry3d& tf = copy.getGlobalLinkTransform(cur);
      if (joint->getType() == moveit::core::JointModel::REVOLUTE) {
        const Eigen::Vector3d axis =
            tf.linear() * static_cast<const moveit::core::RevoluteJointModel*>(joint)->getAxis();
        v += qd * axis.cross(p_link - tf.translation());
      } else {
        const Eigen::Vector3d axis =
            tf.linear() * static_cast<const moveit::core::PrismaticJointModel*>(joint)->getAxis();
        v += qd * axis;
      }
    }
    cur = joint->getParentLinkModel();
  }
  return v;
}

moveit::core::RobotModelPtr buildMimicRobot() {
  static constexpr const char* kUrdf = R"(
    <robot name="mimic_bot">
      <link name="base"/>
      <link name="lead_link"/>
      <link name="follower_link"/>
      <joint name="lead_joint" type="prismatic">
        <parent link="base"/>
        <child link="lead_link"/>
        <axis xyz="1 0 0"/>
        <limit lower="-0.5" upper="0.5" effort="10" velocity="2.0"/>
      </joint>
      <joint name="follower_joint" type="prismatic">
        <parent link="lead_link"/>
        <child link="follower_link"/>
        <axis xyz="0 1 0"/>
        <limit lower="-0.4" upper="0.4" effort="10" velocity="1.0"/>
        <mimic joint="lead_joint" multiplier="-2.0" offset="0.0"/>
      </joint>
    </robot>
  )";
  static constexpr const char* kSrdf = R"(
    <robot name="mimic_bot">
      <group name="gripper">
        <joint name="lead_joint"/>
        <joint name="follower_joint"/>
      </group>
    </robot>
  )";
  auto urdf_model = std::make_shared<urdf::Model>();
  if (!urdf_model->initString(kUrdf)) return nullptr;
  auto srdf_model = std::make_shared<srdf::Model>();
  if (!srdf_model->initString(*urdf_model, kSrdf)) return nullptr;
  return std::make_shared<moveit::core::RobotModel>(urdf_model, srdf_model);
}

// Keep one ROS context across test iterations, including --gtest_repeat.
class RosEnvironment : public testing::Environment {
 public:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};
[[maybe_unused]] auto* const ros_environment =
    testing::AddGlobalTestEnvironment(new RosEnvironment);

class Panda : public testing::Test {
 protected:
  void SetUp() override {
    model = moveit::core::loadTestingRobotModel("panda");
    ASSERT_TRUE(model);
    group = model->getJointModelGroup("panda_arm");
    ASSERT_TRUE(group);
    for (const auto& name : group->getVariableNames()) setLimits(model, name, true);
    scene = std::make_shared<planning_scene::PlanningScene>(model);
    RobotState state(model);
    state.setToDefaultValues();
    ASSERT_TRUE(state.setToDefaultValues(group, "ready"));
    state.setVariablePosition("panda_finger_joint1", 0.02);
    state.update();
    scene->setCurrentState(state);
    path = std::make_shared<RobotTrajectory>(model, group);
    path->addSuffixWayPoint(state, 0);
    state.setVariablePosition("panda_joint1", 0.2);
    path->addSuffixWayPoint(state, 0);
    state.setVariablePosition("panda_joint1", 0.45);
    state.setVariablePosition("panda_joint2", -0.6);
    path->addSuffixWayPoint(state, 0);
    req.group_name = group->getName();
    req.max_velocity_scaling_factor = 1;
    req.max_acceleration_scaling_factor = 1;
  }

  moveit::core::RobotModelPtr model;
  const moveit::core::JointModelGroup* group = nullptr;
  planning_scene::PlanningScenePtr scene;
  robot_trajectory::RobotTrajectoryPtr path;
  planning_interface::MotionPlanRequest req;
};

TEST_F(Panda, RestToRestRespectsScaledLimitsAndPreservesGripper) {
  auto fast = parameterize(*path, req, *scene);
  req.max_velocity_scaling_factor = 0.2;
  req.max_acceleration_scaling_factor = 0.4;
  auto out = parameterize(*path, req, *scene);
  ASSERT_GT(out->getDuration(), fast->getDuration());
  EXPECT_NEAR(out->getFirstWayPoint().distance(path->getFirstWayPoint(), group), 0, 1e-9);
  EXPECT_NEAR(out->getLastWayPoint().distance(path->getLastWayPoint(), group), 0, 1e-9);
  ASSERT_GT(out->getWayPointCount(), 2u);
  EXPECT_EQ(out->getWayPointDurationFromPrevious(0), 0);
  for (std::size_t i = 0; i < out->getWayPointCount(); ++i) {
    const auto& state = out->getWayPoint(i);
    EXPECT_DOUBLE_EQ(state.getVariablePosition("panda_finger_joint1"), 0.02);
    if (i) {
      EXPECT_NEAR(out->getWayPointDurationFromPrevious(i), 0.004, 1e-10);
    }
    for (const auto& name : group->getVariableNames()) {
      EXPECT_LE(std::abs(state.getVariableVelocity(name)), 0.2001);
      EXPECT_LE(std::abs(state.getVariableAcceleration(name)), 0.8001);
      if (!i || i + 1 == out->getWayPointCount()) {
        EXPECT_NEAR(state.getVariableVelocity(name), 0.0, 1e-8);
      }
      if (i) {
        double delta = state.getVariableAcceleration(name) -
                       out->getWayPoint(i - 1).getVariableAcceleration(name);
        EXPECT_LE(std::abs(delta) / 0.004, 20.01);
      }
    }
  }
  EXPECT_EQ(path->getWayPointCount(), 3u);
  EXPECT_EQ(path->getDuration(), 0);
}

TEST_F(Panda, HandlesDuplicateAndStationaryStates) {
  path->addSuffixWayPoint(path->getLastWayPoint(), 0);
  EXPECT_GT(parameterize(*path, req, *scene)->getDuration(), 0);
  RobotTrajectory hold(model, group);
  hold.addSuffixWayPoint(path->getFirstWayPoint(), 0);
  hold.addSuffixWayPoint(path->getFirstWayPoint(), 0);
  auto out = parameterize(hold, req, *scene);
  EXPECT_EQ(out->getWayPointCount(), 2u);
  EXPECT_DOUBLE_EQ(out->getDuration(), 0.004);
  EXPECT_DOUBLE_EQ(out->getFirstWayPoint().distance(out->getLastWayPoint(), group), 0);
}

TEST_F(Panda, SupportsPartialJerkLimitsAndHonorsRequireFlag) {
  setLimits(model, "panda_joint1", false);
  // Default require_jerk_limits=false runs TOPPRA3 with joint1 unbounded in jerk.
  auto out = parameterize(*path, req, *scene);
  ASSERT_GT(out->getWayPointCount(), 2u);
  for (std::size_t i = 0; i < out->getWayPointCount(); ++i) {
    const auto& s = out->getWayPoint(i);
    for (const auto& name : group->getVariableNames()) {
      EXPECT_LE(std::abs(s.getVariableVelocity(name)), 1.0001);
      EXPECT_LE(std::abs(s.getVariableAcceleration(name)), 2.0001);
      if (i && name != "panda_joint1") {
        double delta = s.getVariableAcceleration(name) -
                       out->getWayPoint(i - 1).getVariableAcceleration(name);
        EXPECT_LE(std::abs(delta) / 0.004, 20.01);
      }
    }
  }
  vegam_moveit::Options opts;
  opts.require_jerk_limits = true;
  EXPECT_THROW(parameterize(*path, req, *scene, opts), std::invalid_argument);
  for (const auto& name : group->getVariableNames()) setLimits(model, name, false);
  EXPECT_THROW(parameterize(*path, req, *scene, opts), std::invalid_argument);
  req.max_velocity_scaling_factor = 0;
  req.max_acceleration_scaling_factor = 0;
  EXPECT_GT(parameterize(*path, req, *scene)->getDuration(), 0);
}

TEST_F(Panda, RejectsInvalidInputs) {
  RobotTrajectory empty(model, group);
  EXPECT_THROW(parameterize(empty, req, *scene), std::invalid_argument);
  vegam_moveit::Options opts;
  opts.max_blend_retries = -1;
  EXPECT_THROW(parameterize(*path, req, *scene, opts), std::invalid_argument);
  opts.max_blend_retries = 0;
  opts.sample_period = 0;
  EXPECT_THROW(parameterize(*path, req, *scene, opts), std::invalid_argument);
  opts.sample_period = 0.004;
  opts.rest_velocity_tolerance = -1e-4;
  EXPECT_THROW(parameterize(*path, req, *scene, opts), std::invalid_argument);
  opts.rest_velocity_tolerance = std::numeric_limits<double>::infinity();
  EXPECT_THROW(parameterize(*path, req, *scene, opts), std::invalid_argument);
  opts.rest_velocity_tolerance = 1e-3;
  opts.longest_valid_segment_fraction = 0;
  EXPECT_THROW(parameterize(*path, req, *scene, opts), std::invalid_argument);
  opts.longest_valid_segment_fraction = 1.5;
  EXPECT_THROW(parameterize(*path, req, *scene, opts), std::invalid_argument);
  opts.longest_valid_segment_fraction = 0.01;
  opts.max_solution_segment_length = -0.1;
  EXPECT_THROW(parameterize(*path, req, *scene, opts), std::invalid_argument);
  opts.max_solution_segment_length = std::numeric_limits<double>::infinity();
  EXPECT_THROW(parameterize(*path, req, *scene, opts), std::invalid_argument);
  opts.max_solution_segment_length = 0;
  opts.minimum_waypoint_count = -1;
  EXPECT_THROW(parameterize(*path, req, *scene, opts), std::invalid_argument);
  opts.minimum_waypoint_count = 2;
  req.max_velocity_scaling_factor = 1.1;
  EXPECT_THROW(parameterize(*path, req, *scene), std::invalid_argument);
  req.max_velocity_scaling_factor = 1;
  req.start_state.joint_state.name = {"panda_joint1"};
  req.start_state.joint_state.velocity = {0.2};
  EXPECT_THROW(parameterize(*path, req, *scene), std::invalid_argument);
  req.start_state.joint_state.velocity.clear();
  path->getLastWayPointPtr()->setVariableVelocity("panda_joint1", -0.2);
  EXPECT_THROW(parameterize(*path, req, *scene), std::invalid_argument);
}

TEST_F(Panda, ToleratesRestVelocityNoiseWithinConfiguredThreshold) {
  req.start_state.joint_state.name = {"panda_joint1"};
  req.start_state.joint_state.velocity = {5e-4};
  // Default rest_velocity_tolerance = 1e-3 absorbs typical encoder noise.
  EXPECT_GT(parameterize(*path, req, *scene)->getDuration(), 0);
  vegam_moveit::Options strict;
  strict.rest_velocity_tolerance = 1e-4;
  EXPECT_THROW(parameterize(*path, req, *scene, strict), std::invalid_argument);
  req.start_state.joint_state.velocity = {0.05};
  EXPECT_THROW(parameterize(*path, req, *scene), std::invalid_argument);
}

TEST_F(Panda, RejectsMissingAccelerationAndOutOfBoundsPositions) {
  auto* joint = model->getJointModel("panda_joint1");
  auto bounds = joint->getVariableBounds().front();
  bounds.acceleration_bounded_ = false;
  joint->setVariableBounds(joint->getName(), bounds);
  EXPECT_THROW(parameterize(*path, req, *scene), std::invalid_argument);
  setLimits(model, joint->getName(), true);
  path->getLastWayPointPtr()->setVariablePosition(joint->getName(), 8);
  EXPECT_THROW(parameterize(*path, req, *scene), std::invalid_argument);
}

TEST_F(Panda, RejectsMotionOutsideGroupAndUnsupportedTimingConstraints) {
  moveit_msgs::msg::Constraints c;
  req.trajectory_constraints.constraints.push_back(c);
  EXPECT_THROW(parameterize(*path, req, *scene), std::invalid_argument);
  req.trajectory_constraints.constraints.clear();
  req.max_cartesian_speed = -0.1;
  EXPECT_THROW(parameterize(*path, req, *scene), std::invalid_argument);
  req.max_cartesian_speed = 0.0;
  path->getLastWayPointPtr()->setVariablePosition("panda_finger_joint1", 0.03);
  EXPECT_THROW(parameterize(*path, req, *scene), std::invalid_argument);
}

TEST_F(Panda, EnforcesMaxCartesianSpeed) {
  auto unconstrained = parameterize(*path, req, *scene);
  req.max_cartesian_speed = 0.15;
  for (const std::string link_name : {std::string(""), std::string("panda_link8")}) {
    req.cartesian_speed_limited_link = link_name;
    auto out = parameterize(*path, req, *scene);
    ASSERT_GT(out->getDuration(), unconstrained->getDuration());
    const std::string checked_link = link_name.empty() ? "panda_link8" : link_name;
    for (std::size_t i = 0; i < out->getWayPointCount(); ++i) {
      const double speed =
          computeLinkLinearVelocity(out->getWayPoint(i), group, checked_link).norm();
      EXPECT_LE(speed, 0.1501);
    }
  }
  req.cartesian_speed_limited_link = "no_such_link";
  EXPECT_THROW(parameterize(*path, req, *scene), std::invalid_argument);
}

TEST_F(Panda, SupportsMimicJointsAndFoldsMimicLimits) {
  // 1) Real Panda hand group (panda_finger_joint2 mimics panda_finger_joint1).
  const auto* hand = model->getJointModelGroup("hand");
  ASSERT_TRUE(hand);
  setLimits(model, "panda_finger_joint1", true, 0.1, 0.5, 5.0);
  setLimits(model, "panda_finger_joint2", true, 0.1, 0.5, 5.0);
  RobotState hand_state(model);
  hand_state.setToDefaultValues();
  ASSERT_TRUE(hand_state.setToDefaultValues(group, "ready"));
  hand_state.setVariablePosition("panda_finger_joint1", 0.01);
  hand_state.update();
  RobotTrajectory hand_path(model, hand);
  hand_path.addSuffixWayPoint(hand_state, 0.0);
  hand_state.setVariablePosition("panda_finger_joint1", 0.035);
  hand_state.update();
  hand_path.addSuffixWayPoint(hand_state, 0.0);
  planning_interface::MotionPlanRequest hand_req;
  hand_req.group_name = "hand";
  auto hand_out = parameterize(hand_path, hand_req, *scene);
  ASSERT_GT(hand_out->getWayPointCount(), 2u);
  for (std::size_t i = 0; i < hand_out->getWayPointCount(); ++i) {
    const auto& s = hand_out->getWayPoint(i);
    EXPECT_NEAR(s.getVariablePosition("panda_finger_joint2"),
                s.getVariablePosition("panda_finger_joint1"), 1e-9);
    EXPECT_NEAR(s.getVariableVelocity("panda_finger_joint2"),
                s.getVariableVelocity("panda_finger_joint1"), 1e-9);
    EXPECT_NEAR(s.getVariableAcceleration("panda_finger_joint2"),
                s.getVariableAcceleration("panda_finger_joint1"), 1e-9);
  }

  // 2) Synthetic mimic joint with multiplier = -2.0 and tighter velocity/accel/jerk limits.
  auto mimic_model = buildMimicRobot();
  ASSERT_TRUE(mimic_model);
  setLimits(mimic_model, "lead_joint", true, 2.0, 4.0, 40.0);
  setLimits(mimic_model, "follower_joint", true, 1.0, 2.0, 16.0);
  auto mimic_scene = std::make_shared<planning_scene::PlanningScene>(mimic_model);
  const auto* gripper = mimic_model->getJointModelGroup("gripper");
  ASSERT_TRUE(gripper);
  RobotState s(mimic_model);
  s.setToDefaultValues();
  RobotTrajectory input(mimic_model, gripper);
  s.setVariablePosition("lead_joint", -0.15);
  s.update();
  input.addSuffixWayPoint(s, 0.0);
  s.setVariablePosition("lead_joint", 0.15);
  s.update();
  input.addSuffixWayPoint(s, 0.0);
  planning_interface::MotionPlanRequest mreq;
  mreq.group_name = "gripper";
  auto out = parameterize(input, mreq, *mimic_scene);
  ASSERT_GT(out->getWayPointCount(), 2u);
  for (std::size_t i = 0; i < out->getWayPointCount(); ++i) {
    const auto& wp = out->getWayPoint(i);
    // Tighter follower limits (v=1, a=2, j=16) with factor -2 fold to lead (v=0.5, a=1, j=8).
    EXPECT_LE(std::abs(wp.getVariableVelocity("lead_joint")), 0.5001);
    EXPECT_LE(std::abs(wp.getVariableAcceleration("lead_joint")), 1.0001);
    EXPECT_NEAR(wp.getVariablePosition("follower_joint"),
                -2.0 * wp.getVariablePosition("lead_joint"), 1e-9);
    EXPECT_NEAR(wp.getVariableVelocity("follower_joint"),
                -2.0 * wp.getVariableVelocity("lead_joint"), 1e-9);
    EXPECT_NEAR(wp.getVariableAcceleration("follower_joint"),
                -2.0 * wp.getVariableAcceleration("lead_joint"), 1e-9);
    EXPECT_LE(std::abs(wp.getVariableVelocity("follower_joint")), 1.0001);
    EXPECT_LE(std::abs(wp.getVariableAcceleration("follower_joint")), 2.0001);
    if (i > 0) {
      const double dj = wp.getVariableAcceleration("follower_joint") -
                        out->getWayPoint(i - 1).getVariableAcceleration("follower_joint");
      EXPECT_LE(std::abs(dj) / 0.004, 16.01);
    }
  }
}

TEST_F(Panda, VegamTimeParameterizationComputeTimeStampsOverloads) {
  vegam_moveit::Options opts;
  opts.sample_period = 0.005;
  vegam_moveit::VegamTimeParameterization param(opts);
  trajectory_processing::TimeParameterization& iface = param;

  // Empty trajectory succeeds without modification.
  RobotTrajectory empty(model, group);
  EXPECT_TRUE(iface.computeTimeStamps(empty));
  EXPECT_TRUE(empty.empty());

  // 1) Model bounds overload.
  RobotTrajectory t1(*path, true);
  ASSERT_TRUE(iface.computeTimeStamps(t1, 0.5, 0.5));
  ASSERT_GT(t1.getWayPointCount(), 2u);
  EXPECT_NEAR(t1.getWayPointDurationFromPrevious(1), 0.005, 1e-10);
  for (std::size_t i = 0; i < t1.getWayPointCount(); ++i) {
    for (const auto& name : group->getVariableNames()) {
      EXPECT_LE(std::abs(t1.getWayPoint(i).getVariableVelocity(name)), 0.5001);
      EXPECT_LE(std::abs(t1.getWayPoint(i).getVariableAcceleration(name)), 1.0001);
    }
  }

  // 2) Velocity/acceleration map override overload.
  std::unordered_map<std::string, double> vmap{{"panda_joint1", 0.3}};
  std::unordered_map<std::string, double> amap{{"panda_joint1", 0.6}};
  RobotTrajectory t2(*path, true);
  ASSERT_TRUE(iface.computeTimeStamps(t2, vmap, amap, 1.0, 1.0));
  for (std::size_t i = 0; i < t2.getWayPointCount(); ++i) {
    EXPECT_LE(std::abs(t2.getWayPoint(i).getVariableVelocity("panda_joint1")), 0.3001);
    EXPECT_LE(std::abs(t2.getWayPoint(i).getVariableAcceleration("panda_joint1")), 0.6001);
  }

  // 3) moveit_msgs::msg::JointLimits overload (including has_jerk_limits override).
  for (const auto& name : group->getVariableNames()) setLimits(model, name, false);
  std::vector<moveit_msgs::msg::JointLimits> jlimits;
  for (const auto& name : group->getVariableNames()) {
    moveit_msgs::msg::JointLimits jl;
    jl.joint_name = name;
    jl.has_velocity_limits = true;
    jl.max_velocity = 0.4;
    jl.has_acceleration_limits = true;
    jl.max_acceleration = 0.8;
    jl.has_jerk_limits = true;
    jl.max_jerk = 6.0;
    jlimits.push_back(jl);
  }
  RobotTrajectory t3(*path, true);
  ASSERT_TRUE(iface.computeTimeStamps(t3, jlimits, 1.0, 1.0));
  for (std::size_t i = 0; i < t3.getWayPointCount(); ++i) {
    for (const auto& name : group->getVariableNames()) {
      EXPECT_LE(std::abs(t3.getWayPoint(i).getVariableVelocity(name)), 0.4001);
      EXPECT_LE(std::abs(t3.getWayPoint(i).getVariableAcceleration(name)), 0.8001);
      if (i > 0) {
        const double dj = t3.getWayPoint(i).getVariableAcceleration(name) -
                          t3.getWayPoint(i - 1).getVariableAcceleration(name);
        EXPECT_LE(std::abs(dj) / 0.005, 6.01);
      }
    }
  }

  // Failure returns false and leaves input unchanged.
  RobotTrajectory unchanged(*path, true);
  EXPECT_FALSE(iface.computeTimeStamps(unchanged, 2.0, 1.0));
  EXPECT_EQ(unchanged.getWayPointCount(), path->getWayPointCount());
  EXPECT_EQ(unchanged.getDuration(), 0.0);
}

TEST_F(Panda, HandlesMixedRevoluteAndPrismaticGroup) {
  moveit::core::RobotModelBuilder builder("mixed", "base");
  builder.addChain("base->turret", "revolute", {}, urdf::Vector3(0, 0, 1));
  builder.addChain("turret->arm", "prismatic", {}, urdf::Vector3(1, 0, 0));
  builder.addGroupChain("base", "arm", "mixed_arm");
  auto robot = builder.build();
  ASSERT_TRUE(robot);
  setLimits(robot, "base-turret-joint", true, 1.0, 2.0, 15.0);
  setLimits(robot, "turret-arm-joint", true, 0.5, 1.0, 10.0);
  auto world = std::make_shared<planning_scene::PlanningScene>(robot);
  const auto* grp = robot->getJointModelGroup("mixed_arm");
  RobotState s(robot);
  s.setToDefaultValues();
  RobotTrajectory input(robot, grp);
  input.addSuffixWayPoint(s, 0.0);
  s.setVariablePosition("base-turret-joint", 0.6);
  s.setVariablePosition("turret-arm-joint", 0.3);
  input.addSuffixWayPoint(s, 0.0);
  planning_interface::MotionPlanRequest mreq;
  mreq.group_name = "mixed_arm";
  mreq.max_cartesian_speed = 0.25;
  auto out = parameterize(input, mreq, *world);
  ASSERT_GT(out->getWayPointCount(), 2u);
  for (std::size_t i = 0; i < out->getWayPointCount(); ++i) {
    EXPECT_LE(computeLinkLinearVelocity(out->getWayPoint(i), grp, "arm").norm(), 0.2501);
  }
}

TEST_F(Panda, RetriesBlendsAgainstWorldObstaclesUpToConfiguredLimit) {
  // An XY stage follows an L. Small boxes block the 4 cm and 2 cm blends but
  // leave the 1 cm blend and both original segments clear.
  moveit::core::RobotModelBuilder builder("stage", "base");
  builder.addChain("base->slide", "prismatic");
  builder.addChain("slide->tool", "prismatic", {}, urdf::Vector3(0, 1, 0));
  geometry_msgs::msg::Pose origin;
  origin.orientation.w = 1;
  builder.addCollisionBox("tool", {0.002, 0.002, 0.002}, origin);
  builder.addGroupChain("base", "tool", "xy");
  auto robot = builder.build();
  ASSERT_TRUE(robot);
  for (const auto& name : robot->getVariableNames()) setLimits(robot, name, true);
  auto world = std::make_shared<planning_scene::PlanningScene>(robot);
  auto input = std::make_shared<RobotTrajectory>(robot, "xy");
  req.group_name = "xy";
  RobotState state(robot);
  state.setToDefaultValues();
  input->addSuffixWayPoint(state, 0);
  state.setVariablePosition("base-slide-joint", 0.4);
  input->addSuffixWayPoint(state, 0);
  state.setVariablePosition("slide-tool-joint", 0.4);
  input->addSuffixWayPoint(state, 0);

  for (double offset : {0.04, 0.02}) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(0.4 - offset, offset, 0);
    world->getWorldNonConst()->addToObject(
        "obstacles", std::make_shared<shapes::Box>(0.006, 0.006, 0.006), pose);
  }
  ASSERT_TRUE(world->isPathValid(*input, "xy"));
  vegam_moveit::Options options;
  options.max_blend_retries = 0;
  const auto expected = parameterize(*input, req, *world, options);
  options.blend_tolerance = 0.04;
  EXPECT_THROW(parameterize(*input, req, *world, options), std::runtime_error);

  // Exercise parameter loading via the actual response adapter.
  pluginlib::ClassLoader<Adapter> loader("moveit_core",
                                         "planning_interface::PlanningResponseAdapter");
  auto adapter = loader.createSharedInstance(kPlugin);
  auto node = std::make_shared<rclcpp::Node>("vegam_retry_test");
  node->declare_parameter("ompl.vegam.blend_tolerance", 0.04);
  node->declare_parameter("ompl.vegam.max_blend_retries", 1);
  adapter->initialize(node, "ompl");
  planning_interface::MotionPlanResponse response;
  response.trajectory = input;
  adapter->adapt(world, req, response);
  EXPECT_EQ(response.error_code.val, moveit::core::MoveItErrorCode::INVALID_MOTION_PLAN);
  EXPECT_EQ(response.trajectory, input);
  EXPECT_EQ(input->getWayPointCount(), 3u);
  EXPECT_EQ(input->getDuration(), 0);

  node->set_parameter(rclcpp::Parameter("ompl.vegam.max_blend_retries", 2));
  adapter->initialize(node, "ompl");
  adapter->adapt(world, req, response);
  ASSERT_EQ(response.error_code.val, moveit::core::MoveItErrorCode::SUCCESS);
  const auto& out = *response.trajectory;
  EXPECT_TRUE(world->isPathValid(out, "xy"));
  ASSERT_EQ(out.getWayPointCount(), expected->getWayPointCount());
  EXPECT_DOUBLE_EQ(out.getDuration(), expected->getDuration());
  for (std::size_t i = 0; i < out.getWayPointCount(); ++i) {
    EXPECT_NEAR(out.getWayPoint(i).distance(expected->getWayPoint(i)), 0, 1e-10);
  }
}

TEST_F(Panda, DoesNotRetryAnInteriorFeasibilityFailure) {
  int starts = 0;
  scene->setStateFeasibilityPredicate([&](const RobotState& state, bool) {
    const double x = state.getVariablePosition("panda_joint1");
    if (std::abs(x) < 1e-12) ++starts;
    return x < 0.1 || x > 0.3;
  });
  EXPECT_THROW(parameterize(*path, req, *scene), std::runtime_error);
  EXPECT_EQ(starts, 1);
}

TEST_F(Panda, EnforcesPathConstraints) {
  req.path_constraints =
      kinematic_constraints::constructGoalConstraints(path->getFirstWayPoint(), group);
  EXPECT_THROW(parameterize(*path, req, *scene), std::runtime_error);
}

TEST_F(Panda, RejectsInvalidGoalsAndIntermediateStates) {
  req.goal_constraints.push_back(
      kinematic_constraints::constructGoalConstraints(path->getFirstWayPoint(), group));
  EXPECT_THROW(parameterize(*path, req, *scene), std::runtime_error);
  req.goal_constraints.clear();
  vegam_moveit::Options options;
  options.sample_period = 0.1;
  options.max_solution_segment_length = 0.01;
  auto sparse = parameterize(*path, req, *scene, options);
  const double lower = sparse->getWayPoint(2).getVariablePosition("panda_joint1");
  const double upper = sparse->getWayPoint(3).getVariablePosition("panda_joint1");
  ASSERT_GT(upper, lower);
  scene->setStateFeasibilityPredicate([=](const RobotState& state, bool) {
    double x = state.getVariablePosition("panda_joint1");
    return x <= lower + 1e-6 || x >= upper - 1e-6;
  });
  ASSERT_TRUE(scene->isPathValid(*sparse, "panda_arm"));
  EXPECT_THROW(parameterize(*path, req, *scene, options), std::runtime_error);
}

TEST_F(Panda, SamplesPathAtCollisionResolutionBeforeParameterization) {
  // Fast 1D stage with a coarse output period so output ticks skip across a small box
  // on a straight segment, while pre-parameterization spatial sampling catches it.
  moveit::core::RobotModelBuilder builder("rail", "base");
  builder.addChain("base->cart", "prismatic");
  geometry_msgs::msg::Pose origin;
  origin.orientation.w = 1;
  builder.addCollisionBox("cart", {0.002, 0.002, 0.002}, origin);
  builder.addGroupChain("base", "cart", "rail");
  auto robot = builder.build();
  ASSERT_TRUE(robot);
  const auto name = robot->getVariableNames().at(0);
  auto bounds = robot->getVariableBounds(name);
  bounds.position_bounded_ = true;
  bounds.min_position_ = -1.0;
  bounds.max_position_ = 1.0;
  bounds.velocity_bounded_ = true;
  bounds.min_velocity_ = -5.0;
  bounds.max_velocity_ = 5.0;
  bounds.acceleration_bounded_ = true;
  bounds.min_acceleration_ = -20.0;
  bounds.max_acceleration_ = 20.0;
  bounds.jerk_bounded_ = true;
  bounds.min_jerk_ = -200.0;
  bounds.max_jerk_ = 200.0;
  robot->getJointModel(name)->setVariableBounds(name, bounds);

  auto world = std::make_shared<planning_scene::PlanningScene>(robot);
  RobotTrajectory input(robot, "rail");
  RobotState state(robot);
  state.setToDefaultValues();
  input.addSuffixWayPoint(state, 0);
  state.setVariablePosition(name, 0.8);
  input.addSuffixWayPoint(state, 0);
  req.group_name = "rail";

  vegam_moveit::Options options;
  options.sample_period = 0.1;
  options.longest_valid_segment_fraction = 0.01;  // 0.02 m on [-1, 1] extent

  // Record the pre-parameterization samples and verify spacing matches longest_valid_segment.
  std::vector<double> checked;
  world->setStateFeasibilityPredicate([&](const RobotState& s, bool) {
    checked.push_back(s.getVariablePosition(name));
    return true;
  });
  auto sparse = parameterize(input, req, *world, options);
  world->setStateFeasibilityPredicate({});

  // Pre-parameterization checked 41 states (0.8 / 0.02 + 1) followed by sparse output ticks.
  ASSERT_GE(checked.size(), 41u + sparse->getWayPointCount());
  for (std::size_t i = 1; i < 41; ++i) {
    EXPECT_LE(std::abs(checked[i] - checked[i - 1]), 0.02 + 1e-12);
  }

  // Place a box strictly between the first two large sparse output ticks.
  std::size_t widest = 0;
  double max_gap = 0;
  for (std::size_t i = 1; i < sparse->getWayPointCount(); ++i) {
    const double gap = std::abs(sparse->getWayPoint(i).getVariablePosition(name) -
                                sparse->getWayPoint(i - 1).getVariablePosition(name));
    if (gap > max_gap) {
      max_gap = gap;
      widest = i;
    }
  }
  ASSERT_GT(max_gap, 0.1);
  const double mid = 0.5 * (sparse->getWayPoint(widest - 1).getVariablePosition(name) +
                            sparse->getWayPoint(widest).getVariablePosition(name));
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(mid, 0, 0);
  world->getWorldNonConst()->addToObject(
      "blocker", std::make_shared<shapes::Box>(0.024, 0.024, 0.024), pose);
  ASSERT_TRUE(world->isPathValid(*sparse, "rail"));
  EXPECT_THROW(parameterize(input, req, *world, options), std::runtime_error);

  // minimum_waypoint_count forces dense sampling even with a coarse fraction.
  world->getWorldNonConst()->removeObject("blocker");
  options.longest_valid_segment_fraction = 1.0;
  options.minimum_waypoint_count = 25;
  checked.clear();
  world->setStateFeasibilityPredicate([&](const RobotState& s, bool) {
    checked.push_back(s.getVariablePosition(name));
    return true;
  });
  auto out = parameterize(input, req, *world, options);
  ASSERT_EQ(checked.size(), 25u + out->getWayPointCount());
  for (std::size_t i = 1; i < 25; ++i) {
    EXPECT_NEAR(checked[i] - checked[i - 1], 0.8 / 24.0, 1e-12);
  }
}

TEST_F(Panda, AdapterInheritsGroupLongestValidSegmentFraction) {
  moveit::core::RobotModelBuilder builder("rail", "base");
  builder.addChain("base->cart", "prismatic");
  geometry_msgs::msg::Pose origin;
  origin.orientation.w = 1;
  builder.addCollisionBox("cart", {0.002, 0.002, 0.002}, origin);
  builder.addGroupChain("base", "cart", "rail");
  auto robot = builder.build();
  ASSERT_TRUE(robot);
  const auto name = robot->getVariableNames().at(0);
  setLimits(robot, name, true);
  auto rail_bounds = robot->getVariableBounds(name);
  rail_bounds.position_bounded_ = true;
  rail_bounds.min_position_ = -1.0;
  rail_bounds.max_position_ = 1.0;
  robot->getJointModel(name)->setVariableBounds(name, rail_bounds);

  auto world = std::make_shared<planning_scene::PlanningScene>(robot);
  auto input = std::make_shared<RobotTrajectory>(robot, "rail");
  RobotState state(robot);
  state.setToDefaultValues();
  input->addSuffixWayPoint(state, 0);
  state.setVariablePosition(name, 0.4);
  input->addSuffixWayPoint(state, 0);
  req.group_name = "rail";

  // 4 mm box at x = 0.05: group fraction 0.005 gives 0.01 m steps (hits x = 0.05 exactly),
  // whereas an explicit vegam override of 0.5 gives 1.0 m steps and skips it.
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(0.05, 0, 0);
  world->getWorldNonConst()->addToObject(
      "pin", std::make_shared<shapes::Box>(0.004, 0.004, 0.004), pose);

  pluginlib::ClassLoader<Adapter> loader("moveit_core",
                                         "planning_interface::PlanningResponseAdapter");
  auto adapter = loader.createSharedInstance(kPlugin);
  auto node = std::make_shared<rclcpp::Node>("vegam_seg_fraction_test");
  node->declare_parameter("ompl.vegam.sample_period", 0.2);
  node->declare_parameter("ompl.rail.longest_valid_segment_fraction", 0.005);
  adapter->initialize(node, "ompl");

  planning_interface::MotionPlanResponse res;
  res.trajectory = input;
  adapter->adapt(world, req, res);
  EXPECT_EQ(res.error_code.val, moveit::core::MoveItErrorCode::INVALID_MOTION_PLAN);

  // Explicit vegam.longest_valid_segment_fraction overrides the group parameter.
  node->set_parameter(rclcpp::Parameter("ompl.vegam.longest_valid_segment_fraction", 0.5));
  adapter->initialize(node, "ompl");
  res.trajectory = input;
  adapter->adapt(world, req, res);
  EXPECT_EQ(res.error_code.val, moveit::core::MoveItErrorCode::SUCCESS);
}

TEST_F(Panda, HandlesNearStationaryUnupdatedStateAndReversalBlend) {
  // Near-stationary input (1e-15 apart) returns a valid 1-period hold.
  RobotTrajectory tiny(model, group);
  RobotState state = path->getFirstWayPoint();
  tiny.addSuffixWayPoint(state, 0);
  state.setVariablePosition("panda_joint1", state.getVariablePosition("panda_joint1") + 1e-15);
  tiny.addSuffixWayPoint(state, 0);
  auto hold = parameterize(tiny, req, *scene);
  EXPECT_EQ(hold->getWayPointCount(), 2u);
  EXPECT_DOUBLE_EQ(hold->getDuration(), 0.004);

  // Stationary path whose input state was mutated without calling update() still checks collision.
  const auto& valid_start = path->getFirstWayPoint();
  RobotState moved = valid_start;
  moved.setVariablePosition("panda_joint1", 0.4);
  moved.update();
  scene->getWorldNonConst()->addToObject("target_box",
                                         std::make_shared<shapes::Box>(0.15, 0.15, 0.15),
                                         moved.getGlobalLinkTransform("panda_link7"));
  RobotState unupdated = valid_start;
  unupdated.setVariablePosition("panda_joint1", 0.4);  // intentionally no update()
  RobotTrajectory stationary_colliding(model, group);
  stationary_colliding.addSuffixWayPoint(unupdated, 0);
  EXPECT_THROW(parameterize(stationary_colliding, req, *scene), std::runtime_error);
  scene->getWorldNonConst()->removeObject("target_box");

  // 180-degree reversal blend where entry and exit positions coincide still samples the apex.
  moveit::core::RobotModelBuilder builder("rail", "base");
  builder.addChain("base->cart", "prismatic");
  geometry_msgs::msg::Pose origin;
  origin.orientation.w = 1;
  builder.addCollisionBox("cart", {0.002, 0.002, 0.002}, origin);
  builder.addGroupChain("base", "cart", "rail");
  auto robot = builder.build();
  ASSERT_TRUE(robot);
  const auto name = robot->getVariableNames().at(0);
  setLimits(robot, name, true);
  auto world = std::make_shared<planning_scene::PlanningScene>(robot);
  RobotTrajectory foldback(robot, "rail");
  RobotState s(robot);
  s.setToDefaultValues();
  foldback.addSuffixWayPoint(s, 0);
  s.setVariablePosition(name, 0.4);
  foldback.addSuffixWayPoint(s, 0);
  s.setVariablePosition(name, 0.0);
  foldback.addSuffixWayPoint(s, 0);
  req.group_name = "rail";

  // Place a box at x = 0.39 (the exact blend apex for blend_tolerance = 0.01) to verify the
  // reversal midpoint is sampled even when longest_valid_segment_fraction = 1.0.
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(0.39, 0, 0);
  world->getWorldNonConst()->addToObject(
      "endstop", std::make_shared<shapes::Box>(0.01, 0.01, 0.01), pose);
  vegam_moveit::Options opts;
  opts.sample_period = 0.2;
  opts.longest_valid_segment_fraction = 1.0;  // coarse: only endpoints + blend midpoint sampled
  opts.max_blend_retries = 0;
  opts.blend_tolerance = 0.01;  // reversal apex is at 0.4 - 0.01 = 0.39!
  EXPECT_THROW(parameterize(foldback, req, *world, opts), std::runtime_error);
}

TEST_F(Panda, RejectsUnboundedPrismaticWithoutSegmentCap) {
  moveit::core::RobotModelBuilder builder("unbounded", "base");
  builder.addChain("base->cart", "prismatic");
  builder.addGroupChain("base", "cart", "rail");
  auto robot = builder.build();
  ASSERT_TRUE(robot);
  const auto name = robot->getVariableNames().at(0);
  setLimits(robot, name, true);
  auto b = robot->getVariableBounds(name);
  b.position_bounded_ = false;
  b.min_position_ = -std::numeric_limits<double>::max();
  b.max_position_ = std::numeric_limits<double>::max();
  robot->getJointModel(name)->setVariableBounds(name, b);

  planning_scene::PlanningScene world(robot);
  RobotTrajectory input(robot, "rail");
  RobotState s(robot);
  s.setToDefaultValues();
  input.addSuffixWayPoint(s, 0);
  s.setVariablePosition(name, 0.5);
  input.addSuffixWayPoint(s, 0);
  req.group_name = "rail";

  vegam_moveit::Options opts;
  EXPECT_THROW(parameterize(input, req, world, opts), std::invalid_argument);
  opts.max_solution_segment_length = 0.05;
  EXPECT_GT(parameterize(input, req, world, opts)->getDuration(), 0.0);
}

TEST_F(Panda, ValidatesDistanceFactorsAfterAnUnboundedJoint) {
  moveit::core::RobotModelBuilder builder("unbounded2", "base");
  builder.addChain("base->cart->slider", "prismatic");
  builder.addGroupChain("base", "slider", "rail");
  auto robot = builder.build();
  ASSERT_TRUE(robot);
  const auto first = robot->getVariableNames().at(0);
  const auto second = robot->getVariableNames().at(1);
  setLimits(robot, first, true);
  setLimits(robot, second, true);
  auto b = robot->getVariableBounds(first);
  b.position_bounded_ = false;
  b.min_position_ = -std::numeric_limits<double>::max();
  b.max_position_ = std::numeric_limits<double>::max();
  robot->getJointModel(first)->setVariableBounds(first, b);

  planning_scene::PlanningScene world(robot);
  RobotTrajectory input(robot, "rail");
  RobotState s(robot);
  s.setToDefaultValues();
  input.addSuffixWayPoint(s, 0);
  s.setVariablePosition(second, 0.3);
  input.addSuffixWayPoint(s, 0);
  req.group_name = "rail";

  // A zero-weight unbounded joint adds no distance, so the bounded joint sets the step.
  robot->getJointModel(first)->setDistanceFactor(0.0);
  vegam_moveit::Options opts;
  EXPECT_GT(parameterize(input, req, world, opts)->getDuration(), 0.0);

  // A bad factor after an unbounded joint must still be rejected, even with a segment cap.
  robot->getJointModel(first)->setDistanceFactor(1.0);
  robot->getJointModel(second)->setDistanceFactor(-1.0);
  opts.max_solution_segment_length = 0.05;
  EXPECT_THROW(parameterize(input, req, world, opts), std::invalid_argument);
}

TEST_F(Panda, DoesNotRetryCollinearCollidingPath) {
  moveit::core::RobotModelBuilder builder("rail", "base");
  builder.addChain("base->cart", "prismatic");
  geometry_msgs::msg::Pose origin;
  origin.orientation.w = 1;
  builder.addCollisionBox("cart", {0.01, 0.01, 0.01}, origin);
  builder.addGroupChain("base", "cart", "rail");
  auto robot = builder.build();
  ASSERT_TRUE(robot);
  const auto name = robot->getVariableNames().at(0);
  setLimits(robot, name, true);
  auto world = std::make_shared<planning_scene::PlanningScene>(robot);

  // Three collinear waypoints: no corner blend exists, so collisions must not retry.
  RobotTrajectory input(robot, "rail");
  RobotState s(robot);
  s.setToDefaultValues();
  input.addSuffixWayPoint(s, 0);
  s.setVariablePosition(name, 0.2);
  input.addSuffixWayPoint(s, 0);
  s.setVariablePosition(name, 0.4);
  input.addSuffixWayPoint(s, 0);
  req.group_name = "rail";

  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(0.2, 0, 0);
  world->getWorldNonConst()->addToObject(
      "wall", std::make_shared<shapes::Box>(0.02, 0.02, 0.02), pose);
  int starts = 0;
  world->setStateFeasibilityPredicate([&](const RobotState& st, bool) {
    if (std::abs(st.getVariablePosition(name)) < 1e-12) ++starts;
    return true;
  });
  EXPECT_THROW(parameterize(input, req, *world), std::runtime_error);
  EXPECT_EQ(starts, 1);
}

TEST_F(Panda, PluginLoadsAndFailsWithoutMutatingTheResponsePath) {
  pluginlib::ClassLoader<Adapter> loader("moveit_core",
                                         "planning_interface::PlanningResponseAdapter");
  auto adapter = loader.createSharedInstance(kPlugin);
  auto node = std::make_shared<rclcpp::Node>("vegam_test");
  node->declare_parameter("ompl.vegam.sample_period", 0.01);
  node->declare_parameter("ompl.vegam.collinear_tolerance", 0.004);
  node->declare_parameter("ompl.vegam.smooth_tolerance", 0.0);
  node->declare_parameter("ompl.vegam.rest_velocity_tolerance", 5e-4);
  adapter->initialize(node, "ompl");
  planning_interface::MotionPlanResponse res;
  adapter->adapt(scene, req, res);
  EXPECT_EQ(res.error_code.val, moveit::core::MoveItErrorCode::INVALID_MOTION_PLAN);
  res.trajectory = path;
  scene->setStateFeasibilityPredicate([](const RobotState&, bool) { return false; });
  adapter->adapt(scene, req, res);
  EXPECT_EQ(res.error_code.val, moveit::core::MoveItErrorCode::INVALID_MOTION_PLAN);
  EXPECT_EQ(res.trajectory, path);
  EXPECT_EQ(path->getDuration(), 0);

  // Verify the adapter actually applied rest_velocity_tolerance from ROS parameters.
  scene->setStateFeasibilityPredicate({});
  req.start_state.joint_state.name = {"panda_joint1"};
  req.start_state.joint_state.velocity = {8e-4};
  adapter->adapt(scene, req, res);
  EXPECT_EQ(res.error_code.val, moveit::core::MoveItErrorCode::INVALID_MOTION_PLAN);
  node->set_parameter(rclcpp::Parameter("ompl.vegam.rest_velocity_tolerance", 2e-3));
  adapter->initialize(node, "ompl");
  adapter->adapt(scene, req, res);
  EXPECT_EQ(res.error_code.val, moveit::core::MoveItErrorCode::SUCCESS);
}

TEST_F(Panda, PlansWithOmplAndValidatesSolution) {
  auto node = std::make_shared<rclcpp::Node>("vegam_pipeline_test");
  node->declare_parameter("ompl.vegam.sample_period", 0.01);
  planning_pipeline::PlanningPipeline pipeline(
      model, node, "ompl", {"ompl_interface/OMPLPlanner"}, {},
      {kPlugin, "default_planning_response_adapters/ValidateSolution"});
  req.goal_constraints.push_back(
      kinematic_constraints::constructGoalConstraints(path->getLastWayPoint(), group));
  moveit::core::robotStateToRobotStateMsg(scene->getCurrentState(), req.start_state);
  req.allowed_planning_time = 3;
  req.num_planning_attempts = 1;
  planning_interface::MotionPlanResponse res;
  ASSERT_TRUE(pipeline.generatePlan(scene, req, res));
  ASSERT_TRUE(res.trajectory);
  ASSERT_GT(res.trajectory->getWayPointCount(), 2u);
  EXPECT_NEAR(res.trajectory->getWayPointDurationFromPrevious(1), 0.01, 1e-10);
  EXPECT_TRUE(scene->isPathValid(*res.trajectory, req.path_constraints, req.goal_constraints,
                                 req.group_name));
}

TEST_F(Panda, UnwrapsContinuousJointsWithoutChangingTheInput) {
  moveit::core::RobotModelBuilder builder("rotor", "base");
  builder.addChain("base->tip", "continuous");
  builder.addGroupChain("base", "tip", "rotor");
  auto robot = builder.build();
  ASSERT_TRUE(robot);
  const auto name = robot->getVariableNames().at(0);
  setLimits(robot, name, true);
  planning_scene::PlanningScene rotor_scene(robot);
  RobotState state(robot);
  state.setToDefaultValues();
  RobotTrajectory input(robot, "rotor");
  state.setVariablePosition(name, 3.1);
  input.addSuffixWayPoint(state, 0);
  state.setVariablePosition(name, -3.1);
  input.addSuffixWayPoint(state, 0);
  req.group_name = "rotor";
  auto out = parameterize(input, req, rotor_scene);
  EXPECT_NEAR(out->getLastWayPoint().getVariablePosition(name), 2 * std::acos(-1.) - 3.1, 1e-9);
  EXPECT_EQ(input.getLastWayPoint().getVariablePosition(name), -3.1);
}

TEST_F(Panda, ValidatesAndAppliesCollinearAndSmoothTolerances) {
  vegam_moveit::Options opts;
  opts.collinear_tolerance = -1e-3;
  EXPECT_THROW(parameterize(*path, req, *scene, opts), std::invalid_argument);
  opts.collinear_tolerance = std::numeric_limits<double>::infinity();
  EXPECT_THROW(parameterize(*path, req, *scene, opts), std::invalid_argument);
  opts.collinear_tolerance = 0.005;
  opts.smooth_tolerance = -1e-3;
  EXPECT_THROW(parameterize(*path, req, *scene, opts), std::invalid_argument);
  opts.smooth_tolerance = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(parameterize(*path, req, *scene, opts), std::invalid_argument);

  // Build a dense gently curved Panda path simulating computeCartesianPath output.
  RobotTrajectory curved(model, group);
  RobotState state = path->getFirstWayPoint();
  for (int i = 0; i <= 20; ++i) {
    const double u = static_cast<double>(i) / 20.0;
    state.setVariablePosition("panda_joint1", 0.6 * u);
    state.setVariablePosition("panda_joint2", -0.785 + 0.15 * std::sin(3.141592653589793 * u));
    state.setVariablePosition("panda_joint4", -2.356 + 0.25 * u);
    state.update();
    curved.addSuffixWayPoint(state, 0.0);
  }

  for (const auto& cfg : std::vector<std::tuple<double, double, double>>{
           {0.01, 0.0, 0.0}, {0.01, 0.005, 0.0}, {0.005, 0.005, 0.005}}) {
    vegam_moveit::Options run_opts;
    run_opts.blend_tolerance = std::get<0>(cfg);
    run_opts.collinear_tolerance = std::get<1>(cfg);
    run_opts.smooth_tolerance = std::get<2>(cfg);
    auto out = parameterize(curved, req, *scene, run_opts);
    ASSERT_GT(out->getWayPointCount(), 2u);
    EXPECT_TRUE(scene->isPathValid(*out, "panda_arm"));
    for (std::size_t i = 0; i < out->getWayPointCount(); ++i) {
      const auto& s = out->getWayPoint(i);
      for (const auto& name : group->getVariableNames()) {
        EXPECT_LE(std::abs(s.getVariableVelocity(name)), 1.0001);
        EXPECT_LE(std::abs(s.getVariableAcceleration(name)), 2.0001);
        if (i > 0) {
          const double da = s.getVariableAcceleration(name) -
                            out->getWayPoint(i - 1).getVariableAcceleration(name);
          EXPECT_LE(std::abs(da) / 0.004, 20.01);
        }
      }
    }
  }

  // Verify position bounds are respected when a corner sits right next to a joint limit.
  auto* j1 = model->getJointModel("panda_joint1");
  const auto orig = j1->getVariableBounds().front();
  RobotTrajectory bounded(model, group);
  state = path->getFirstWayPoint();
  state.setVariablePosition("panda_joint1", 0.0);
  state.update();
  bounded.addSuffixWayPoint(state, 0.0);
  state.setVariablePosition("panda_joint1", orig.max_position_);
  state.setVariablePosition("panda_joint2", -0.5);
  state.update();
  bounded.addSuffixWayPoint(state, 0.0);
  state.setVariablePosition("panda_joint1", 0.2);
  state.setVariablePosition("panda_joint2", -0.2);
  state.update();
  bounded.addSuffixWayPoint(state, 0.0);
  vegam_moveit::Options smooth_opts;
  smooth_opts.blend_tolerance = 0.05;
  smooth_opts.collinear_tolerance = 0.005;
  smooth_opts.smooth_tolerance = 0.05;
  auto bounded_out = parameterize(bounded, req, *scene, smooth_opts);
  for (std::size_t i = 0; i < bounded_out->getWayPointCount(); ++i) {
    const double q1 = bounded_out->getWayPoint(i).getVariablePosition("panda_joint1");
    EXPECT_LE(q1, orig.max_position_ + 1e-9);
    EXPECT_GE(q1, orig.min_position_ - 1e-9);
  }
}
}  // namespace
