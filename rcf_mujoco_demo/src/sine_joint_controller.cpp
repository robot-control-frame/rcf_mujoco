// Copyright (c) 2026, Liao Lunjia.
// SPDX-License-Identifier: Apache-2.0

#include <cmath>

#include "controller_interface/controller_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rcf_hardware_interface/control_modes.hpp"
#include "rcf_hardware_interface/joint_command_handle.hpp"
#include "rclcpp/logging.hpp"

namespace rcf_mujoco_demo {

/// 让 joint1_joint（±0.5 rad）和 joint2_joint（±1 rad）以 0.25 Hz 做正弦运动。
///
/// 幅值和频率都写死在代码里：这个控制器的目的是演示怎么用 rcf_ros2 的
/// JointCommandHandle 给关节下发位置指令，不需要做成可配置的。
class SineJointController : public controller_interface::ControllerInterface {
 public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    config.names = joint1_handle_.get_command_interface_names();
    const auto joint2_names = joint2_handle_.get_command_interface_names();
    config.names.insert(config.names.end(), joint2_names.begin(), joint2_names.end());
    return config;
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::NONE;
    return config;
  }

  controller_interface::CallbackReturn on_init() override { return controller_interface::CallbackReturn::SUCCESS; }

  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override {
    if (!joint1_handle_.assign_loaned_command_interfaces(command_interfaces_) ||
        !joint2_handle_.assign_loaned_command_interfaces(command_interfaces_)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Cannot assign the command interfaces of joint1_joint/joint2_joint");
      return controller_interface::CallbackReturn::ERROR;
    }
    elapsed_ = 0.0;
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {
    joint1_handle_.release_interfaces();
    joint2_handle_.release_interfaces();
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &period) override {
    elapsed_ += period.seconds();
    commandSine(joint1_handle_, kAmplitude1);
    commandSine(joint2_handle_, kAmplitude2);
    return controller_interface::return_type::OK;
  }

 private:
  // 下发一个正弦位置指令；setCommand 的参数依次是：模式、位置、速度、力矩、v1、v2、v3。
  void commandSine(rcf_hardware_interface::JointCommandHandle &handle, double amplitude) {
    const double position = amplitude * std::sin(2.0 * kPi * kFrequency * elapsed_);
    handle.setCommand(rcf_hardware_interface::ControlMode::MODE_POSITION, position, 0.0, 0.0, 0.0, 0.0, 0.0);
  }

  static constexpr double kPi = 3.14159265358979323846;
  static constexpr double kAmplitude1 = 0.5;  // rad，joint1_joint
  static constexpr double kAmplitude2 = 1.0;  // rad，joint2_joint
  static constexpr double kFrequency = 0.25;  // Hz，4 s 一个来回

  rcf_hardware_interface::JointCommandHandle joint1_handle_{"joint1_joint"};
  rcf_hardware_interface::JointCommandHandle joint2_handle_{"joint2_joint"};
  double elapsed_ = 0.0;  // 激活后经过的时间（s），用来计算正弦相位
};

}  // namespace rcf_mujoco_demo

PLUGINLIB_EXPORT_CLASS(rcf_mujoco_demo::SineJointController, controller_interface::ControllerInterface)
