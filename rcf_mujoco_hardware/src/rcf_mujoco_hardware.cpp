/*******************************************************************************
 * Copyright (c) 2026/04/27, Liao Lunjia.
 * All rights reserved.
 *******************************************************************************/
#include "rcf_mujoco_hardware/rcf_mujoco_hardware.hpp"

#include <cmath>
#include <hardware_interface/hardware_info.hpp>
#include <memory>
#include <string>
#include <vector>

#include "rcf_transmission_interface/rcf_simple_transmission_loader.hpp"

namespace rcf_mujoco_hardware {
hardware_interface::CallbackReturn RcfMujocoHardware::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
  logger_ = std::make_shared<rclcpp::Logger>(rclcpp::get_logger("RcfMujocoHardware"));
  clock_ = std::make_shared<rclcpp::Clock>(rclcpp::Clock());

  RCLCPP_INFO(get_logger(), "RcfMujocoHardware::on_init");
  if (hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RcfMujocoHardware::on_configure(const rclcpp_lifecycle::State& /*previous_state*/) {
  RCLCPP_INFO(get_logger(), "RcfMujocoHardware::on_configure");

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RcfMujocoHardware::export_state_interfaces() {
  RCLCPP_INFO(get_logger(), "RcfMujocoHardware::export_state_interfaces");
  std::vector<hardware_interface::StateInterface> state_interfaces;
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> RcfMujocoHardware::export_command_interfaces() {
  RCLCPP_INFO(get_logger(), "RcfMujocoHardware::export_command_interfaces");
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  return command_interfaces;
}

hardware_interface::CallbackReturn RcfMujocoHardware::on_activate(const rclcpp_lifecycle::State& /*previous_state*/) {
  // BEGIN: This part here is for exemplary purposes - Please do not copy to your production code
  RCLCPP_INFO(get_logger(), "RcfMujocoHardware::on_activate.");
  // init_dynamic_actuator_state_msg();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RcfMujocoHardware::on_deactivate(const rclcpp_lifecycle::State& /*previous_state*/) {
  // BEGIN: This part here is for exemplary purposes - Please do not copy to your production code
  RCLCPP_INFO(get_logger(), "RcfMujocoHardware::on_deactivate.");
  // END: This part here is for exemplary purposes - Please do not copy to your production code

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type RcfMujocoHardware::read(const rclcpp::Time& time, const rclcpp::Duration& /*period*/) {
  // RCLCPP_INFO(get_logger(), "RcfMujocoHardware::read");
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RcfMujocoHardware::write(const rclcpp::Time& /*time*/, const rclcpp::Duration& period) {
  return hardware_interface::return_type::OK;
}

}  // namespace rcf_mujoco_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(rcf_mujoco_hardware::RcfMujocoHardware, hardware_interface::SystemInterface)
