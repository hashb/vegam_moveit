// SPDX-License-Identifier: MIT
#include <vegam_moveit/time_parameterization.hpp>

#include <moveit/planning_interface/planning_response_adapter.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace vegam_moveit {
class AddVegamTimeParameterization final : public planning_interface::PlanningResponseAdapter {
 public:
  std::string getDescription() const override { return "Vegam time parameterization"; }

  void initialize(const rclcpp::Node::SharedPtr& node, const std::string& ns) override {
    const std::string prefix = ns.empty() ? "vegam." : ns + ".vegam.";
    // move_group can already have declared the parameters from launch overrides.
    auto read = [&](const std::string& key, auto& value) {
      const auto name = prefix + key;
      if (!node->has_parameter(name)) node->declare_parameter(name, value);
      node->get_parameter(name, value);
    };
    read("sample_period", options_.sample_period);
    read("blend_tolerance", options_.blend_tolerance);
    read("max_blend_retries", options_.max_blend_retries);
    read("require_jerk_limits", options_.require_jerk_limits);
  }

  void adapt(const planning_scene::PlanningSceneConstPtr& scene,
             const planning_interface::MotionPlanRequest& req,
             planning_interface::MotionPlanResponse& res) const override {
    using Code = moveit::core::MoveItErrorCode;
    if (!scene || !res.trajectory) {
      res.error_code = Code::INVALID_MOTION_PLAN;
      RCLCPP_ERROR(logger_, "Missing planning scene or trajectory");
      return;
    }
    try {
      res.trajectory = parameterize(*res.trajectory, req, *scene, options_);
      res.error_code = Code::SUCCESS;
    } catch (const std::exception& e) {
      RCLCPP_ERROR(logger_, "Vegam time parameterization failed: %s", e.what());
      res.error_code = Code::INVALID_MOTION_PLAN;
    }
  }

 private:
  Options options_;
  const rclcpp::Logger logger_ = rclcpp::get_logger("vegam_moveit");
};
}  // namespace vegam_moveit

PLUGINLIB_EXPORT_CLASS(vegam_moveit::AddVegamTimeParameterization,
                       planning_interface::PlanningResponseAdapter)
