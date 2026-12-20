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
    const bool same_node = (node == node_ && ns == ns_);
    node_ = node;
    ns_ = ns;
    if (!same_node) {
      options_ = Options{};
      declared_default_segment_fraction_ = false;
      inherit_group_segment_fraction_ = false;
    }
    if (!node) return;
    const std::string prefix = ns.empty() ? "vegam." : ns + ".vegam.";
    // move_group can already have declared the parameters from launch overrides.
    auto read = [&](const std::string& key, auto& value) {
      const auto name = prefix + key;
      if (!node->has_parameter(name)) node->declare_parameter(name, value);
      node->get_parameter(name, value);
    };
    read("sample_period", options_.sample_period);
    read("blend_tolerance", options_.blend_tolerance);
    read("collinear_tolerance", options_.collinear_tolerance);
    read("smooth_tolerance", options_.smooth_tolerance);
    read("rest_velocity_tolerance", options_.rest_velocity_tolerance);
    read("max_blend_retries", options_.max_blend_retries);
    read("require_jerk_limits", options_.require_jerk_limits);
    read("max_solution_segment_length", options_.max_solution_segment_length);
    read("minimum_waypoint_count", options_.minimum_waypoint_count);

    const auto seg_param = prefix + "longest_valid_segment_fraction";
    const bool already_present = node->has_parameter(seg_param);
    if (!already_present) {
      node->declare_parameter(seg_param, options_.longest_valid_segment_fraction);
      declared_default_segment_fraction_ = true;
    }
    node->get_parameter(seg_param, options_.longest_valid_segment_fraction);
    // Inherit <ns>.<group>.longest_valid_segment_fraction from OMPL config unless vegam's
    // own parameter was explicitly set.
    inherit_group_segment_fraction_ =
        !already_present || (declared_default_segment_fraction_ &&
                             options_.longest_valid_segment_fraction ==
                                 Options{}.longest_valid_segment_fraction);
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
      Options options = options_;
      if (inherit_group_segment_fraction_ && node_) {
        const auto* group = res.trajectory->getGroup();
        const std::string group_name =
            !req.group_name.empty() ? req.group_name : (group ? group->getName() : "");
        if (!group_name.empty()) {
          const std::string group_param =
              (ns_.empty() ? "" : ns_ + ".") + group_name + ".longest_valid_segment_fraction";
          if (node_->has_parameter(group_param)) {
            const auto param = node_->get_parameter(group_param);
            if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
              options.longest_valid_segment_fraction = param.as_double();
            }
          }
        }
      }
      res.trajectory = parameterize(*res.trajectory, req, *scene, options);
      res.error_code = Code::SUCCESS;
    } catch (const std::exception& e) {
      RCLCPP_ERROR(logger_, "Vegam time parameterization failed: %s", e.what());
      res.error_code = Code::INVALID_MOTION_PLAN;
    }
  }

 private:
  rclcpp::Node::SharedPtr node_;
  std::string ns_;
  Options options_;
  bool declared_default_segment_fraction_ = false;
  bool inherit_group_segment_fraction_ = false;
  const rclcpp::Logger logger_ = rclcpp::get_logger("vegam_moveit");
};
}  // namespace vegam_moveit

PLUGINLIB_EXPORT_CLASS(vegam_moveit::AddVegamTimeParameterization,
                       planning_interface::PlanningResponseAdapter)
