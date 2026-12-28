#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <hardware_interface/system_interface.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace training_local {
// A single robot and controller manager share the simulation thread.
static gz::sim::EntityComponentManager *ecm;
static gz::sim::Entity robot;
void connect(gz::sim::EntityComponentManager &manager, gz::sim::Entity model) {
  ecm = &manager;
  robot = model;
}

class GazeboSystem final : public hardware_interface::SystemInterface {
  std::vector<gz::sim::Joint> joints;
public:
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override {
    if (!ecm) return CallbackReturn::ERROR;
    for (const auto &spec : info_.joints) {
      auto id = gz::sim::Model(robot).JointByName(*ecm, spec.name);
      if (!id) return CallbackReturn::ERROR;
      auto &joint = joints.emplace_back(id);
      joint.EnablePositionCheck(*ecm);
      joint.EnableVelocityCheck(*ecm);
      set_command(spec.name + "/" + spec.command_interfaces.front().name, 0.);
      set_state(spec.name + "/position", 0.);
      set_state(spec.name + "/velocity", 0.);
    }
    return CallbackReturn::SUCCESS;
  }

  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override {
    for (size_t i = 0; i < joints.size(); ++i) {
      auto pos = joints[i].Position(*ecm);
      auto vel = joints[i].Velocity(*ecm);
      const auto &name = info_.joints[i].name;
      if (pos && !pos->empty()) set_state(name + "/position", pos->front());
      if (vel && !vel->empty()) set_state(name + "/velocity", vel->front());
    }
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override {
    for (size_t i = 0; i < joints.size(); ++i) {
      const auto &spec = info_.joints[i];
      const auto &mode = spec.command_interfaces.front().name;
      double command = get_command(spec.name + "/" + mode);
      if (mode == "position") {
        double error = command - get_state(spec.name + "/position");
        command = std::clamp(30. * error, -2., 2.);
      }
      joints[i].SetVelocity(*ecm, {std::isfinite(command) ? command : 0.});
    }
    return hardware_interface::return_type::OK;
  }
};
}
PLUGINLIB_EXPORT_CLASS(training_local::GazeboSystem, hardware_interface::SystemInterface)
