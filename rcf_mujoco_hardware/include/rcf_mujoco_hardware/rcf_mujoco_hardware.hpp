/*******************************************************************************
 * Copyright (c) 2026/04/23, Liao Lunjia.
 * SPDX-License-Identifier: Apache-2.0
 *******************************************************************************/

#pragma once

#include <yaml-cpp/yaml.h>

#include <atomic>
#include <memory>
#include <rosgraph_msgs/msg/clock.hpp>
#include <string>
#include <vector>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "realtime_tools/realtime_publisher.hpp"
// rcf
#include <rcf_common/transmission_parse.hpp>
#include <rcf_hardware_interface/control_modes.hpp>
#include <rcf_joint_limits_interface/rcf_joint_limits.hpp>
#include <rcf_standard_driver_interface/rcf_standard_driver_base.hpp>

#include "rcf_mujoco_hardware/type.hpp"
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

// mujoco
#include <mujoco/mujoco.h>

#include "simulate.h"                   // must be on your include path, handled by CMake
const double syncMisalign = 0.1;        // maximum mis-alignment before re-sync (simulation seconds)
const double simRefreshFraction = 0.7;  // fraction of refresh available for simulation
const int kErrorLength = 1024;          // load error string length

namespace rcf_mujoco_hardware {
class RcfMujocoHardware : public hardware_interface::SystemInterface {
 public:
  ~RcfMujocoHardware() override;
  hardware_interface::CallbackReturn on_init(
      const hardware_interface::HardwareComponentInterfaceParams& params) override;

  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state) override;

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
  void print_device_info();
  void print_joint_info();
  void print_imu_info();
  void print_force_torque_info();
  void print_gps_info();

  mjModel* load_model(const char* file);
  const char* diverged(int disableflags, const mjData* d);
  void mujoco_init(const char* filename);
  void physics_update();

  // set hardware interface
  bool setup_motors();
  bool setup_joints_pid(YAML::Node& mujoco_setup_config);
  bool setup_imus(YAML::Node& sensors_config);
  bool setup_ft_sensors(YAML::Node& sensors_config);
  bool setup_rendering(YAML::Node& mujoco_setup_config);
  void stop_ui_thread();

  // Objects for logging
  std::shared_ptr<rclcpp::Logger> logger_;
  rclcpp::Clock::SharedPtr clock_;
  unsigned int n_joint_, n_position_sensor_, n_imu_, n_gps_, n_force_torque_, n_camera_, n_depth_camera_;
  std::vector<std::unique_ptr<JointData>> joints_;
  std::vector<std::unique_ptr<ImuData>> imus_;
  std::vector<std::unique_ptr<ForceTorqueData>> fts_;
  std::vector<std::unique_ptr<GpsData>> gpss_;
  std::vector<std::shared_ptr<rcf_joint_limits_interface::RcfJointLimits>> joint_limits_;
  // mujoco
  std::chrono::time_point<mujoco::Simulate::Clock> syncCPU_;
  mjtNum syncSim_ = 0;
  std::unique_ptr<mujoco::Simulate> sim_;
  mjvCamera cam;
  mjvOption opt;
  mjvPerturb pert;
  mjvScene scn;
  mjModel* m = nullptr;
  mjData* d = nullptr;
  std::string model_file_;

  // Physics stepping is enabled between on_activate() and on_deactivate(). The MuJoCo viewer
  // thread itself is kept alive for the whole lifetime of the component so that a deactivate /
  // activate cycle does not destroy and recreate the GLFW window.
  std::atomic<bool> physics_running_{false};
  std::thread ui_thread_;
  double time_step_{0.0};
  double control_period_;  // theoretical control period: 1 / rw_rate, must be > 0
  bool is_pause_{false};

  control_msgs::msg::DynamicJointState dynamic_actuator_state_msg_;
  std::shared_ptr<rclcpp::Publisher<control_msgs::msg::DynamicJointState>> dynamic_actuator_state_publisher_;
  std::shared_ptr<realtime_tools::RealtimePublisher<control_msgs::msg::DynamicJointState>>
      realtime_dynamic_actuator_state_publisher_;
  std::shared_ptr<rclcpp::Publisher<rosgraph_msgs::msg::Clock>> clock_publisher_;
  rcf_common::TransmissionParse transmission_parse_;
};

}  // namespace rcf_mujoco_hardware
