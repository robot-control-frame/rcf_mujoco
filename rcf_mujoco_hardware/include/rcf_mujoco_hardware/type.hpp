/*******************************************************************************
 * Copyright (c) 2025/08/02, Liao LunJia.
 * All rights reserved.
 *******************************************************************************/
#pragma once
#include <control_toolbox/pid.hpp>
#include <rcf_hardware_interface/control_modes.hpp>
#include <string>
namespace rcf_mujoco_hardware {

struct JointData {
  std::string name;
  double position;
  double velocity;
  double effort;
  double last_position;
  double position_command;
  double velocity_command;
  double effort_command;
  double v1;
  double v2;
  double v3;
  double control_mode_command{rcf_hardware_interface::to_interface_value(rcf_hardware_interface::ControlMode::BEGIN)};
  rcf_hardware_interface::ControlMode control_mode{rcf_hardware_interface::ControlMode::BEGIN};
  rcf_hardware_interface::ControlMode last_control_mode{rcf_hardware_interface::ControlMode::NOMODE};
  double keep_position_command;
  double limit_lower{}, limit_upper{}, limit_velocity{}, limit_effort{};
  int joint_id{-1};
  int actuator_id{-1};

  int jnt_qposadr{-1};
  int jnt_dofadr{-1};
  std::unique_ptr<control_toolbox::Pid> pos_control_pid_;
  std::unique_ptr<control_toolbox::Pid> vel_control_pid_;

  double pos_error{0.0};
  double vel_error{0.0};
};

struct ImuData {
  std::string name;
  double orientation[4];
  double ori_cov[9];
  double angular_vel[3];
  double angular_vel_cov[9];
  double linear_accel[3];
  double linear_accel_cov[9];
  int quat_id{-1};
  int gyro_id{-1};
  int accel_id{-1};
  int quat_adr{-1};
  int gyro_adr{-1};
  int accel_adr{-1};
  std::string framequat_name;
  std::string gyro_name;
  std::string accele_name;
};

struct ForceTorqueData {
  std::string name;

  double force[3];
  double torque[3];
  int force_id{-1};
  int torque_id{-1};
  int force_adr{-1};
  int torque_adr{-1};
  std::string force_name;
  std::string torque_name;
};

struct PidData {
  double pos_p_gain{0.0};
  double pos_i_gain{0.0};
  double pos_d_gain{0.0};
  double pos_i_max{0.0};
  double pos_i_min{0.0};
  bool pos_antiwindup{false};

  double vel_p_gain{0.0};
  double vel_i_gain{0.0};
  double vel_d_gain{0.0};
  double vel_i_max{0.0};
  double vel_i_min{0.0};
  bool vel_antiwindup{false};
};

struct GpsData {
  std::string name;
  std::string coordinate_system;

  std::string pos_sensor_name;
  std::string quat_sensor_name;
  std::string linvel_sensor_name;
  std::string angvel_sensor_name;
  double pose[7];
  double twist[6];
  int pos_adr{-1};
  int quat_adr{-1};
  int linvel_adr{-1};
  int angvel_adr{-1};
};
}  // namespace rcf_mujoco_hardware
