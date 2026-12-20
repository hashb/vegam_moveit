// SPDX-License-Identifier: MIT
#include <vegam_moveit/time_parameterization.hpp>

#include <gtest/gtest.h>
#include <geometric_shapes/shapes.h>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/kinematic_constraints/utils.hpp>
#include <moveit/planning_interface/planning_response_adapter.hpp>
#include <moveit/planning_pipeline/planning_pipeline.hpp>
#include <moveit/utils/robot_model_test_utils.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>

#include <cmath>
#include <limits>
#include <vector>

namespace {
using moveit::core::RobotState;
using robot_trajectory::RobotTrajectory;
using vegam_moveit::parameterize;
using Adapter = planning_interface::PlanningResponseAdapter;
constexpr auto kPlugin = "vegam_moveit/AddVegamTimeParameterization";

void setLimits(const moveit::core::RobotModelPtr& model, const std::string& name, bool jerk) {
  auto b = model->getVariableBounds(name);
  b.velocity_bounded_ = true;
  b.min_velocity_ = -1.0;
  b.max_velocity_ = 1.0;
  b.acceleration_bounded_ = true;
  b.min_acceleration_ = -2.0;
  b.max_acceleration_ = 2.0;
  b.jerk_bounded_ = jerk;
  b.min_jerk_ = -20.0;
  b.max_jerk_ = 20.0;
  model->getJointModel(name)->setVariableBounds(name, b);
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

TEST_F(Panda, RejectsPartialOrRequiredMissingJerkLimits) {
  setLimits(model, "panda_joint1", false);
  EXPECT_THROW(parameterize(*path, req, *scene), std::invalid_argument);
  for (const auto& name : group->getVariableNames()) setLimits(model, name, false);
  vegam_moveit::Options opts;
  opts.require_jerk_limits = true;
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
  req.max_cartesian_speed = 0.2;
  EXPECT_THROW(parameterize(*path, req, *scene), std::invalid_argument);
  req.max_cartesian_speed = 0;
  path->getLastWayPointPtr()->setVariablePosition("panda_finger_joint1", 0.03);
  EXPECT_THROW(parameterize(*path, req, *scene), std::invalid_argument);
}

TEST_F(Panda, RejectsCollidingTrajectory) {
  const auto& start = path->getFirstWayPoint();
  ASSERT_FALSE(scene->isStateColliding(start, req.group_name));
  scene->getWorldNonConst()->addToObject("obstacle",
                                         std::make_shared<shapes::Box>(0.15, 0.15, 0.15),
                                         start.getGlobalLinkTransform("panda_link7"));
  ASSERT_TRUE(scene->isStateColliding(start, req.group_name));
  EXPECT_THROW(parameterize(*path, req, *scene), std::runtime_error);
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
  opts.collinear_tolerance = 1e-6;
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

  for (bool use_smooth : {false, true}) {
    vegam_moveit::Options run_opts;
    run_opts.blend_tolerance = use_smooth ? 0.005 : 0.01;
    run_opts.collinear_tolerance = 0.005;
    run_opts.smooth_tolerance = use_smooth ? 0.005 : 0.0;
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
}
}  // namespace
