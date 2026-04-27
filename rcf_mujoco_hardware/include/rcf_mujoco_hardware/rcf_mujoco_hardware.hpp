/*******************************************************************************
 * Copyright (c) 2026/04/23, Liao Lunjia.
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include <yaml-cpp/yaml.h>

#include <memory>
#include <string>
#include <vector>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "realtime_tools/realtime_publisher.hpp"
// rcf
#include <rcf_hardware_interface/control_modes.hpp>
#include <rcf_joint_limits_interface/rcf_joint_limits.hpp>
#include <rcf_standard_driver_interface/rcf_standard_driver_base.hpp>

// ros
#include "rclcpp/clock.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"
// ros2_control
#include <pluginlib/class_loader.hpp>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "transmission_interface/transmission.hpp"

namespace rcf_mujoco_hardware {
class RcfMujocoHardware : public hardware_interface::SystemInterface {
 public:
  hardware_interface::CallbackReturn on_init(
      const hardware_interface::HardwareComponentInterfaceParams& params) override;

  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;

  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

  /// Get the logger of the SystemInterface.
  /**
   * \return logger of the SystemInterface.
   */
  rclcpp::Logger get_logger() const override { return *logger_; }

  /// Get the clock of the SystemInterface.
  /**
   * \return clock of the SystemInterface.
   */
  rclcpp::Clock::SharedPtr get_clock() const override { return clock_; }

 private:
  // set hardware interface
  bool setup_motors(YAML::Node& hw_config);
  bool setup_imus(YAML::Node& hw_config);
  bool setup_transmission(YAML::Node& transmissions_config);
  bool setup_joint_limits(YAML::Node& transmissions_config);
  bool setup_ft_sensors(YAML::Node& hw_config);
  bool setup_check_timeout(YAML::Node& hw_config);

  void init_dynamic_actuator_state_msg();

  // Objects for logging
  std::shared_ptr<rclcpp::Logger> logger_;
  rclcpp::Clock::SharedPtr clock_;
};

}  // namespace rcf_mujoco_hardware
