/*******************************************************************************
 * Copyright (c) 2026/04/27, Liao Lunjia.
 * SPDX-License-Identifier: Apache-2.0
 *
 * This file contains code derived from the MuJoCo `simulate` viewer, which is
 * Copyright 2021 DeepMind Technologies Limited and licensed under the Apache
 * License, Version 2.0: `load_model()`, `diverged()` and `physics_update()`
 * follow the corresponding code in `simulate/main.cc` / `simulate/simulate.cc`.
 * See the NOTICE file distributed with this package.
 *******************************************************************************/
#include "rcf_mujoco_hardware/rcf_mujoco_hardware.hpp"

#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <future>
#include <hardware_interface/hardware_info.hpp>
#include <iomanip>
#include <iostream>
#include <memory>
#include <rclcpp/logging.hpp>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "array_safety.h"
#include "glfw_adapter.h"
namespace rcf_mujoco_hardware {
hardware_interface::CallbackReturn RcfMujocoHardware::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
  if (mjVERSION_HEADER != mj_version()) {
    mju_error("Headers and library have different versions");
  }
  logger_ = std::make_shared<rclcpp::Logger>(rclcpp::get_logger("RcfMujocoHardware"));
  clock_ = std::make_shared<rclcpp::Clock>(rclcpp::Clock());

  RCLCPP_INFO(get_logger(), "RcfMujocoHardware::on_init");
  if (hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (info_.rw_rate == 0) {
    RCLCPP_ERROR(get_logger(), "rw_rate is 0, cannot compute control_period");
    return hardware_interface::CallbackReturn::ERROR;
  }
  control_period_ = 1.0 / static_cast<double>(info_.rw_rate);
  if (control_period_ <= 0.0) {
    RCLCPP_ERROR(get_logger(), "Invalid control_period: %.6f (rw_rate=%u)", control_period_, info_.rw_rate);
    return hardware_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(get_logger(), "control_period: %.6f s (rw_rate=%u)", control_period_, info_.rw_rate);

  mjv_defaultCamera(&cam);
  mjv_defaultOption(&opt);
  mjv_defaultPerturb(&pert);

  YAML::Node mujoco_setup_config, transmissions_config, sensors_config;
  try {
    std::string mujoco_setup_config_path_ = info_.hardware_parameters["mujoco_setup_config_path"];
    RCLCPP_INFO(get_logger(), "mujoco_setup_config_path: %s", mujoco_setup_config_path_.c_str());
    std::string transmissions_config_path_ = info_.hardware_parameters["transmissions_config_path"];
    RCLCPP_INFO(get_logger(), "transmissions_config_path: %s", transmissions_config_path_.c_str());
    std::string sensors_config_path_ = info_.hardware_parameters["sensors_config_path"];
    RCLCPP_INFO(get_logger(), "sensors_config_path: %s", sensors_config_path_.c_str());
    mujoco_setup_config = YAML::LoadFile(mujoco_setup_config_path_);
    transmissions_config = YAML::LoadFile(transmissions_config_path_);
    sensors_config = YAML::LoadFile(sensors_config_path_);
    std::string pkg = mujoco_setup_config["model"]["pkg"].as<std::string>();
    std::string file = mujoco_setup_config["model"]["file"].as<std::string>();
    model_file_ = ament_index_cpp::get_package_share_directory(pkg) + "/" + file;

    RCLCPP_INFO(get_logger(), "model_file: %s", model_file_.c_str());
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "Exception while reading the YAML file: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  auto sim_ready = std::make_shared<std::promise<void>>();
  std::future<void> sim_ready_future = sim_ready->get_future();

  ui_thread_ = std::thread([this, sim_ready]() {
    sim_ = std::make_unique<mujoco::Simulate>(std::make_unique<mujoco::GlfwAdapter>(), &cam, &opt, &pert,
                                              /* is_passive = */ false);
    sim_ready->set_value();
    sim_->RenderLoop();
  });

  if (sim_ready_future.wait_for(std::chrono::seconds(10)) == std::future_status::timeout) {
    RCLCPP_FATAL(get_logger(), "Timed out waiting to start simulation rendering!");
    return hardware_interface::CallbackReturn::ERROR;
  }

  auto fail_after_ui_started = [this](const char* message) {
    RCLCPP_ERROR(get_logger(), "%s", message);
    stop_ui_thread();
    return hardware_interface::CallbackReturn::ERROR;
  };

  mujoco_init(model_file_.c_str());
  if (!setup_rendering(mujoco_setup_config)) {
    return fail_after_ui_started("setup_rendering failed.");
  }

  if (m) {
    time_step_ = m->opt.timestep;  // 单位为秒
  } else {
    return fail_after_ui_started("mujocoInit failed.");
  }

  if (!transmission_parse_.parse(transmissions_config)) {
    return fail_after_ui_started("Parse transmissions config FAILURE");
  }

  if (!setup_motors()) {
    return fail_after_ui_started("setup_motors failed.");
  }

  if (!setup_joints_pid(mujoco_setup_config)) {
    return fail_after_ui_started("setup_joints_pid failed.");
  }

  if (!setup_imus(sensors_config)) {
    return fail_after_ui_started("setup_imus failed.");
  }

  if (!setup_ft_sensors(sensors_config)) {
    return fail_after_ui_started("setup_ft_sensors failed.");
  }
  print_device_info();
  dynamic_actuator_state_publisher_ =
      get_node()->create_publisher<control_msgs::msg::DynamicJointState>(get_name() + "/actuator_states", 100);
  realtime_dynamic_actuator_state_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<control_msgs::msg::DynamicJointState>>(
          dynamic_actuator_state_publisher_);

  clock_publisher_ = get_node()->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 1);

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RcfMujocoHardware::on_configure(const rclcpp_lifecycle::State& /*previous_state*/) {
  RCLCPP_INFO(get_logger(), "RcfMujocoHardware::on_configure");

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RcfMujocoHardware::export_state_interfaces() {
  RCLCPP_INFO(get_logger(), "RcfMujocoHardware::export_state_interfaces");
  std::vector<hardware_interface::StateInterface> state_interfaces;

  for (const auto& joint : joints_) {
    state_interfaces.emplace_back(hardware_interface::StateInterface(joint->name, "position", &joint->position));
    state_interfaces.emplace_back(hardware_interface::StateInterface(joint->name, "velocity", &joint->velocity));
    state_interfaces.emplace_back(hardware_interface::StateInterface(joint->name, "effort", &joint->effort));
  }

  for (const auto& imu : imus_) {
    state_interfaces.emplace_back(hardware_interface::StateInterface(imu->name, "orientation.x", &imu->orientation[0]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(imu->name, "orientation.y", &imu->orientation[1]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(imu->name, "orientation.z", &imu->orientation[2]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(imu->name, "orientation.w", &imu->orientation[3]));
    state_interfaces.emplace_back(
        hardware_interface::StateInterface(imu->name, "angular_velocity.x", &imu->angular_vel[0]));
    state_interfaces.emplace_back(
        hardware_interface::StateInterface(imu->name, "angular_velocity.y", &imu->angular_vel[1]));
    state_interfaces.emplace_back(
        hardware_interface::StateInterface(imu->name, "angular_velocity.z", &imu->angular_vel[2]));
    state_interfaces.emplace_back(
        hardware_interface::StateInterface(imu->name, "linear_acceleration.x", &imu->linear_accel[0]));
    state_interfaces.emplace_back(
        hardware_interface::StateInterface(imu->name, "linear_acceleration.y", &imu->linear_accel[1]));
    state_interfaces.emplace_back(
        hardware_interface::StateInterface(imu->name, "linear_acceleration.z", &imu->linear_accel[2]));
  }

  for (const auto& ft : fts_) {
    state_interfaces.emplace_back(hardware_interface::StateInterface(ft->name, "force.x", &ft->force[0]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(ft->name, "force.y", &ft->force[1]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(ft->name, "force.z", &ft->force[2]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(ft->name, "torque.x", &ft->torque[0]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(ft->name, "torque.y", &ft->torque[1]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(ft->name, "torque.z", &ft->torque[2]));
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> RcfMujocoHardware::export_command_interfaces() {
  RCLCPP_INFO(get_logger(), "RcfMujocoHardware::export_command_interfaces");
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (const auto& joint : joints_) {
    command_interfaces.emplace_back(
        hardware_interface::CommandInterface(joint->name, "control_mode", &joint->control_mode));
    command_interfaces.emplace_back(
        hardware_interface::CommandInterface(joint->name, "cmd_position", &joint->position_command));
    command_interfaces.emplace_back(
        hardware_interface::CommandInterface(joint->name, "cmd_velocity", &joint->velocity_command));
    command_interfaces.emplace_back(
        hardware_interface::CommandInterface(joint->name, "cmd_effort", &joint->effort_command));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(joint->name, "cmd_v1", &joint->v1));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(joint->name, "cmd_v2", &joint->v2));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(joint->name, "cmd_v3", &joint->v3));
  }
  return command_interfaces;
}

hardware_interface::CallbackReturn RcfMujocoHardware::on_activate(const rclcpp_lifecycle::State& /*previous_state*/) {
  RCLCPP_INFO(get_logger(), "RcfMujocoHardware::on_activate.");
  physics_running_.store(true);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RcfMujocoHardware::on_deactivate(const rclcpp_lifecycle::State& /*previous_state*/) {
  RCLCPP_INFO(get_logger(), "RcfMujocoHardware::on_deactivate.");
  // Only pause physics: the viewer thread (and with it the GLFW window) stays alive, so the
  // component can be activated again without restarting the simulation from scratch.
  physics_running_.store(false);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RcfMujocoHardware::on_cleanup(const rclcpp_lifecycle::State& /*previous_state*/) {
  RCLCPP_INFO(get_logger(), "RcfMujocoHardware::on_cleanup.");
  stop_ui_thread();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RcfMujocoHardware::on_shutdown(const rclcpp_lifecycle::State& /*previous_state*/) {
  RCLCPP_INFO(get_logger(), "RcfMujocoHardware::on_shutdown.");
  stop_ui_thread();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type RcfMujocoHardware::read(const rclcpp::Time& time, const rclcpp::Duration& /*period*/) {
  physics_update();

  {
    const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
    for (auto& joint : joints_) {
      joint->control_mode = rcf_hardware_interface::to_interface_value(rcf_hardware_interface::ControlMode::BEGIN);
      joint->position = d->qpos[joint->jnt_qposadr];
      joint->velocity = d->qvel[joint->jnt_dofadr];
      joint->effort = d->qfrc_actuator[joint->jnt_dofadr];
    }

    for (size_t i = 0; i < joints_.size(); i++) {
      dynamic_actuator_state_msg_.interface_values[i].values[0] = joints_[i]->position;
      dynamic_actuator_state_msg_.interface_values[i].values[1] = joints_[i]->velocity;
      dynamic_actuator_state_msg_.interface_values[i].values[2] = joints_[i]->effort;
      dynamic_actuator_state_msg_.interface_values[i].values[3] = joints_[i]->control_mode;
      dynamic_actuator_state_msg_.interface_values[i].values[4] = joints_[i]->position_command;
      dynamic_actuator_state_msg_.interface_values[i].values[5] = joints_[i]->velocity_command;
      dynamic_actuator_state_msg_.interface_values[i].values[6] = joints_[i]->effort_command;
      dynamic_actuator_state_msg_.interface_values[i].values[7] = joints_[i]->v1;
      dynamic_actuator_state_msg_.interface_values[i].values[8] = joints_[i]->v2;
      dynamic_actuator_state_msg_.interface_values[i].values[9] = joints_[i]->v3;
    }
    dynamic_actuator_state_msg_.header.stamp = time;
    realtime_dynamic_actuator_state_publisher_->try_publish(dynamic_actuator_state_msg_);

    // 调整IMU quat 顺序，handle 是xyzw, mujoco 是 wxyz
    for (auto& imu : imus_) {
      imu->orientation[0] = d->sensordata[imu->quat_adr + 1];
      imu->orientation[1] = d->sensordata[imu->quat_adr + 2];
      imu->orientation[2] = d->sensordata[imu->quat_adr + 3];
      imu->orientation[3] = d->sensordata[imu->quat_adr];

      imu->angular_vel[0] = d->sensordata[imu->gyro_adr];
      imu->angular_vel[1] = d->sensordata[imu->gyro_adr + 1];
      imu->angular_vel[2] = d->sensordata[imu->gyro_adr + 2];

      imu->linear_accel[0] = d->sensordata[imu->accel_adr];
      imu->linear_accel[1] = d->sensordata[imu->accel_adr + 1];
      imu->linear_accel[2] = d->sensordata[imu->accel_adr + 2];
    }

    for (auto& ft : fts_) {
      ft->force[0] = -d->sensordata[ft->force_adr];
      ft->force[1] = -d->sensordata[ft->force_adr + 1];
      ft->force[2] = -d->sensordata[ft->force_adr + 2];
      ft->torque[0] = -d->sensordata[ft->torque_adr];
      ft->torque[1] = -d->sensordata[ft->torque_adr + 1];
      ft->torque[2] = -d->sensordata[ft->torque_adr + 2];
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RcfMujocoHardware::write(const rclcpp::Time& /*time*/, const rclcpp::Duration& period) {
  const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
  for (auto& joint_limits : joint_limits_) {
    joint_limits->enforce(control_period_);
  }
  for (auto& joint : joints_) {
    if (rcf_hardware_interface::is_control_mode_value(joint->control_mode,
                                                      rcf_hardware_interface::ControlMode::UNKNOWN)) {
      RCLCPP_ERROR(get_logger(), "Unsupported control mode: %f, joint: %s", joint->control_mode, joint->name.c_str());
      joint->last_control_mode = rcf_hardware_interface::ControlMode::ERROR;
      d->ctrl[joint->actuator_id] = 0;
      continue;
    }

    if (rcf_hardware_interface::is_control_mode_value(joint->control_mode,
                                                      rcf_hardware_interface::ControlMode::BEGIN)) {
      if (joint->last_control_mode != rcf_hardware_interface::ControlMode::BEGIN) {
        joint->keep_position_command = joint->position;
      }
      joint->last_control_mode = rcf_hardware_interface::ControlMode::BEGIN;
      joint->pos_error = joint->keep_position_command - joint->position;
      double commanded_effort = joint->pos_control_pid_->compute_command(joint->pos_error, period.seconds());
      d->ctrl[joint->actuator_id] = commanded_effort;
    } else if (rcf_hardware_interface::is_control_mode_value(joint->control_mode,
                                                             rcf_hardware_interface::ControlMode::MODE_POSITION)) {
      joint->last_control_mode = rcf_hardware_interface::ControlMode::MODE_POSITION;
      joint->pos_error = joint->position_command - joint->position;
      double commanded_effort = joint->pos_control_pid_->compute_command(joint->pos_error, period.seconds());
      d->ctrl[joint->actuator_id] = commanded_effort;
    } else if (rcf_hardware_interface::is_control_mode_value(joint->control_mode,
                                                             rcf_hardware_interface::ControlMode::MODE_VELOCITY)) {
      joint->last_control_mode = rcf_hardware_interface::ControlMode::MODE_VELOCITY;
      joint->vel_error = joint->velocity_command - joint->velocity;
      double commanded_effort = joint->vel_control_pid_->compute_command(joint->vel_error, period.seconds());
      d->ctrl[joint->actuator_id] = commanded_effort;
    } else if (rcf_hardware_interface::is_control_mode_value(joint->control_mode,
                                                             rcf_hardware_interface::ControlMode::MODE_EFFORT)) {
      joint->last_control_mode = rcf_hardware_interface::ControlMode::MODE_EFFORT;
      d->ctrl[joint->actuator_id] = joint->effort_command;
    } else if (rcf_hardware_interface::is_control_mode_value(joint->control_mode,
                                                             rcf_hardware_interface::ControlMode::MODE_PVT)) {
      joint->last_control_mode = rcf_hardware_interface::ControlMode::MODE_PVT;
      joint->pos_error = joint->position_command - joint->position;
      joint->vel_error = joint->velocity_command - joint->velocity;
      d->ctrl[joint->actuator_id] = joint->pos_error * joint->v1 + joint->vel_error * joint->v2 + joint->effort_command;
    } else {
      RCLCPP_ERROR(get_logger(), "Unsupported control mode: %f, joint: %s", joint->control_mode, joint->name.c_str());
      joint->last_control_mode = rcf_hardware_interface::to_control_mode(joint->control_mode);
      d->ctrl[joint->actuator_id] = 0;
    }
  }
  return hardware_interface::return_type::OK;
}

mjModel* RcfMujocoHardware::load_model(const char* file) {
  char filename[mujoco::Simulate::kMaxFilenameLength];
  mujoco::sample_util::strcpy_arr(filename, file);
  // make sure filename is not empty
  if (!filename[0]) {
    return nullptr;
  }

  // load and compile
  char loadError[kErrorLength] = "";
  mjModel* mnew = 0;
  auto load_start = mujoco::Simulate::Clock::now();
  if (mujoco::sample_util::strlen_arr(filename) > 4 &&
      !std::strncmp(filename + mujoco::sample_util::strlen_arr(filename) - 4, ".mjb",
                    mujoco::sample_util::sizeof_arr(filename) - mujoco::sample_util::strlen_arr(filename) + 4)) {
    mnew = mj_loadModel(filename, nullptr);
    if (!mnew) {
      mujoco::sample_util::strcpy_arr(loadError, "could not load binary model");
    }
  } else {
    mnew = mj_loadXML(filename, nullptr, loadError, kErrorLength);

    // remove trailing newline character from loadError
    if (loadError[0]) {
      int error_length = mujoco::sample_util::strlen_arr(loadError);
      if (loadError[error_length - 1] == '\n') {
        loadError[error_length - 1] = '\0';
      }
    }
  }

  auto load_interval = mujoco::Simulate::Clock::now() - load_start;
  double load_seconds = std::chrono::duration<double>(load_interval).count();

  if (!mnew) {
    std::printf("%s\n", loadError);
    mujoco::sample_util::strcpy_arr(sim_->load_error, loadError);
    return nullptr;
  }

  // compiler warning: print and pause
  if (loadError[0]) {
    // mj_forward() below will print the warning message
    std::printf("Model compiled, but simulation warning (paused):\n  %s\n", loadError);
    sim_->run = 0;
  }

  // if no error and load took more than 1/4 seconds, report load time
  else if (load_seconds > 0.25) {
    mujoco::sample_util::sprintf_arr(loadError, "Model loaded in %.2g seconds", load_seconds);
  }

  mujoco::sample_util::strcpy_arr(sim_->load_error, loadError);

  return mnew;
}

void RcfMujocoHardware::mujoco_init(const char* filename) {
  sim_->LoadMessage(filename);
  m = load_model(filename);
  if (m) {
    // lock the sim mutex
    const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
    d = mj_makeData(m);
  }

  if (d) {
    sim_->Load(m, d, filename);
    // lock the sim mutex
    const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
    mj_forward(m, d);
  } else {
    sim_->LoadMessageClear();
  }
}

const char* RcfMujocoHardware::diverged(int disableflags, const mjData* d) {
  if (disableflags & mjDSBL_AUTORESET) {
    for (mjtWarning w : {mjWARN_BADQACC, mjWARN_BADQVEL, mjWARN_BADQPOS}) {
      if (d->warning[w].number > 0) {
        return mju_warningText(w, d->warning[w].lastinfo);
      }
    }
  }
  return nullptr;
}

bool RcfMujocoHardware::setup_rendering(YAML::Node& mujoco_setup_config) {
  try {
    auto rendering_config = mujoco_setup_config["rendering"];
    std::string track_link;
    if (!rendering_config["track_link"].IsDefined()) {
      track_link = "base_link";
    } else {
      track_link = rendering_config["track_link"].as<std::string>("base_link");
    }

    int track_body_id = mj_name2id(m, mjOBJ_BODY, track_link.c_str());
    if (track_body_id == -1) {
      RCLCPP_ERROR(get_logger(), "Track link %s not found, use free camera.", track_link.c_str());
      cam.type = mjCAMERA_FREE;
    } else {
      RCLCPP_INFO(get_logger(), "Track link %s.", track_link.c_str());
      cam.type = mjCAMERA_TRACKING;
      cam.trackbodyid = track_body_id;
    }
    cam.distance = rendering_config["distance"].as<double>(4.0);
  } catch (const YAML::Exception& e) {
    RCLCPP_ERROR(get_logger(), "setup_rendering error: %s", e.what());
    return false;
  }
  return true;
}

void RcfMujocoHardware::physics_update() {
  // lock the sim mutex
  const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
  // While the component is inactive, the time step is not advanced: the MuJoCo viewer can still be
  // used for inspection, but the simulation clock (and therefore /clock) is frozen.
  if (!physics_running_.load()) {
    return;
  }
  // running
  if (sim_->run) {
    is_pause_ = false;
    // cur_time_.writeFromNonRT(d->time);
    bool stepped = false;

    double elapsedSim = d->time - syncSim_;

    // requested slow-down factor
    [[maybe_unused]] double slowdown = 100 / sim_->percentRealTime[sim_->real_time_index];

    // out-of-sync (for any reason): reset sync times, step
    if (elapsedSim < 0 || sim_->speed_changed) {
      // re-sync
      syncSim_ = d->time;
      sim_->speed_changed = false;

      // run single step, let next iteration deal with timing
      mj_step(m, d);
      const char* message = diverged(m->opt.disableflags, d);
      if (message) {
        sim_->run = 0;
        mujoco::sample_util::strcpy_arr(sim_->load_error, message);
      } else {
        stepped = true;
      }
    } else {  // in-sync: step until ahead of cpu

      // inject noise
      sim_->InjectNoise(-1);

      // call mj_step
      mj_step(m, d);
      const char* message = diverged(m->opt.disableflags, d);
      if (message) {
        sim_->run = 0;
        mujoco::sample_util::strcpy_arr(sim_->load_error, message);
      } else {
        stepped = true;
      }
    }

    // save current state to history buffer
    if (stepped) {
      sim_->AddToHistory();
    }

    auto sim_time = d->time;
    int32_t sim_time_sec = static_cast<int32_t>(std::floor(sim_time));
    uint32_t sim_time_nanosec = static_cast<uint32_t>((sim_time - sim_time_sec) * 1e9);
    rclcpp::Time sim_time_ros(sim_time_sec, sim_time_nanosec, RCL_ROS_TIME);

    rosgraph_msgs::msg::Clock sim_time_msg;
    sim_time_msg.clock = sim_time_ros;

    clock_publisher_->publish(sim_time_msg);
  } else {  // paused
    // run mj_forward, to update rendering and joint sliders
    is_pause_ = true;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "Pause, sim time: %f.", d->time);
    mj_forward(m, d);
    sim_->speed_changed = true;
  }
}

bool RcfMujocoHardware::setup_motors() {
  try {
    auto all_transmissions_info = transmission_parse_.get_transmissions();

    for (auto transmission_info : all_transmissions_info) {
      if (transmission_info.type != "rcf_transmission_interface/RcfSimpleTransmission") {
        RCLCPP_ERROR(get_logger(), "Unsupported transmission type: %s, only RcfSimpleTransmission is supported.",
                     transmission_info.type.c_str());
        return false;
      }

      auto data = std::make_unique<JointData>();
      data->name = transmission_info.joints[0].name;

      data->actuator_id = mj_name2id(m, mjOBJ_ACTUATOR, transmission_info.actuators[0].name.c_str());

      if (data->actuator_id == -1) {
        RCLCPP_ERROR(get_logger(), "Actuator %s not found.", transmission_info.actuators[0].name.c_str());
        return false;
      }

      data->joint_id = mj_name2id(m, mjOBJ_JOINT, transmission_info.joints[0].name.c_str());
      if (data->joint_id == -1) {
        RCLCPP_ERROR(get_logger(), "Joint %s not found.", transmission_info.joints[0].name.c_str());
        return false;
      }
      data->jnt_qposadr = m->jnt_qposadr[data->joint_id];
      data->jnt_dofadr = m->jnt_dofadr[data->joint_id];

      joint_limits::JointLimits limit = transmission_parse_.get_joint_limits(transmission_info.joints[0].name);
      auto joint_limits = std::make_shared<rcf_joint_limits_interface::RcfJointLimits>(
          limit, &(data->position), &(data->velocity), &(data->effort), &(data->control_mode),
          &(data->position_command), &(data->velocity_command), &(data->effort_command));

      data->limit_lower = limit.min_position;
      data->limit_upper = limit.max_position;
      data->limit_velocity = limit.max_velocity;
      data->limit_effort = limit.max_effort;
      joint_limits_.push_back(joint_limits);

      joints_.push_back(std::move(data));
    }

    for (auto& joint : joints_) {
      control_msgs::msg::InterfaceValue interface_value;
      interface_value.interface_names.push_back("position");
      interface_value.values.push_back(joint->position);
      interface_value.interface_names.push_back("velocity");
      interface_value.values.push_back(joint->velocity);
      interface_value.interface_names.push_back("effort");
      interface_value.values.push_back(joint->effort);
      interface_value.interface_names.push_back("control_mode");
      interface_value.values.push_back(joint->control_mode);
      interface_value.interface_names.push_back("position_command");
      interface_value.values.push_back(joint->position_command);
      interface_value.interface_names.push_back("velocity_command");
      interface_value.values.push_back(joint->velocity_command);
      interface_value.interface_names.push_back("effort_command");
      interface_value.values.push_back(joint->effort_command);
      interface_value.interface_names.push_back("v1");
      interface_value.values.push_back(joint->v1);
      interface_value.interface_names.push_back("v2");
      interface_value.values.push_back(joint->v2);
      interface_value.interface_names.push_back("v3");
      interface_value.values.push_back(joint->v3);

      dynamic_actuator_state_msg_.joint_names.push_back(joint->name);
      dynamic_actuator_state_msg_.interface_values.push_back(interface_value);
    }

  } catch (const YAML::Exception& e) {
    RCLCPP_ERROR(get_logger(), "setup_motors error: %s", e.what());
    return false;
  }
  return true;
}

bool RcfMujocoHardware::setup_joints_pid(YAML::Node& mujoco_setup_config) {
  try {
    auto joints_setup = mujoco_setup_config["joints_setup"];

    std::unordered_map<std::string, PidData> pid_data_map;
    for (auto joint : joints_setup) {
      std::pair<std::string, PidData> pid_data;
      YAML::Node joint_config = joint.second;
      pid_data.first = joint.first.as<std::string>();
      pid_data.second.pos_p_gain = joint_config["pos_pid"]["p"].as<double>(0.0);
      pid_data.second.pos_i_gain = joint_config["pos_pid"]["i"].as<double>(0.0);
      pid_data.second.pos_d_gain = joint_config["pos_pid"]["d"].as<double>(0.0);
      pid_data.second.pos_i_max = joint_config["pos_pid"]["i_max"].as<double>(0.0);
      pid_data.second.pos_i_min = joint_config["pos_pid"]["i_min"].as<double>(0.0);
      pid_data.second.pos_antiwindup = joint_config["pos_pid"]["antiwindup"].as<bool>(false);

      pid_data.second.vel_p_gain = joint_config["vel_pid"]["p"].as<double>(0.0);
      pid_data.second.vel_i_gain = joint_config["vel_pid"]["i"].as<double>(0.0);
      pid_data.second.vel_d_gain = joint_config["vel_pid"]["d"].as<double>(0.0);
      pid_data.second.vel_i_max = joint_config["vel_pid"]["i_max"].as<double>(0.0);
      pid_data.second.vel_i_min = joint_config["vel_pid"]["i_min"].as<double>(0.0);
      pid_data.second.vel_antiwindup = joint_config["vel_pid"]["antiwindup"].as<bool>(false);
      pid_data_map.insert(pid_data);
    }

    for (auto& joint : joints_) {
      if (pid_data_map.find(joint->name) != pid_data_map.end()) {
        joint->pos_control_pid_ = std::make_unique<control_toolbox::Pid>(
            pid_data_map[joint->name].pos_p_gain, pid_data_map[joint->name].pos_i_gain,
            pid_data_map[joint->name].pos_d_gain, pid_data_map[joint->name].pos_i_max,
            pid_data_map[joint->name].pos_i_min, pid_data_map[joint->name].pos_antiwindup);
        joint->vel_control_pid_ = std::make_unique<control_toolbox::Pid>(
            pid_data_map[joint->name].vel_p_gain, pid_data_map[joint->name].vel_i_gain,
            pid_data_map[joint->name].vel_d_gain, pid_data_map[joint->name].vel_i_max,
            pid_data_map[joint->name].vel_i_min, pid_data_map[joint->name].vel_antiwindup);
      } else {
        RCLCPP_WARN(get_logger(), "joint %s pid data not found, use default value.", joint->name.c_str());
        joint->pos_control_pid_ = std::make_unique<control_toolbox::Pid>(0, 0, 0, 0, 0, false);
        joint->vel_control_pid_ = std::make_unique<control_toolbox::Pid>(0, 0, 0, 0, 0, false);
      }
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "setup_joints_pid error: %s", e.what());
    return false;
  }
  return true;
}
bool RcfMujocoHardware::setup_imus(YAML::Node& sensors_config) {
  try {
    auto imus_data = sensors_config["sensors"]["imus"];
    n_imu_ = imus_data.size();

    for (auto imu : imus_data) {
      std::string name = imu.first.as<std::string>();
      YAML::Node imu_config = imu.second;

      auto data = std::make_unique<ImuData>();
      data->name = name;

      if (imu_config["framequat"].IsNull() or !imu_config["framequat"].IsDefined()) {
        RCLCPP_ERROR(get_logger(), "Imu %s framequat is null or not defined.", data->name.c_str());
        return false;
      }

      if (imu_config["gyro"].IsNull() or !imu_config["gyro"].IsDefined()) {
        RCLCPP_ERROR(get_logger(), "Imu %s gyro is null or not defined.", data->name.c_str());
        return false;
      }

      if (imu_config["accelerometer"].IsNull() or !imu_config["accelerometer"].IsDefined()) {
        RCLCPP_ERROR(get_logger(), "Imu %s accelerometer is null or not defined.", data->name.c_str());
        return false;
      }
      data->framequat_name = imu_config["framequat"].as<std::string>();
      data->gyro_name = imu_config["gyro"].as<std::string>();
      data->accele_name = imu_config["accelerometer"].as<std::string>();

      data->quat_id = mj_name2id(m, mjOBJ_SENSOR, data->framequat_name.c_str());
      data->gyro_id = mj_name2id(m, mjOBJ_SENSOR, data->gyro_name.c_str());
      data->accel_id = mj_name2id(m, mjOBJ_SENSOR, data->accele_name.c_str());

      // Check the ids before dereferencing m->sensor_adr[]: mj_name2id() returns -1 for unknown
      // names and indexing with -1 would read out of bounds (and crash or silently corrupt data).
      if (data->quat_id < 0) {
        RCLCPP_ERROR(get_logger(), "Imu %s sensor quat_id is negative.", data->name.c_str());
        return false;
      }
      if (data->gyro_id < 0) {
        RCLCPP_ERROR(get_logger(), "Imu %s sensor gyro_id is negative.", data->name.c_str());
        return false;
      }
      if (data->accel_id < 0) {
        RCLCPP_ERROR(get_logger(), "Imu %s sensor accel_id is negative.", data->name.c_str());
        return false;
      }

      data->quat_adr = m->sensor_adr[data->quat_id];
      data->gyro_adr = m->sensor_adr[data->gyro_id];
      data->accel_adr = m->sensor_adr[data->accel_id];

      imus_.push_back(std::move(data));
    }

    return true;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "setup_imus error: %s", e.what());
    return false;
  }
  return true;
}

bool RcfMujocoHardware::setup_ft_sensors(YAML::Node& sensors_config) {
  try {
    YAML::Node force_torque_data = sensors_config["sensors"]["force_torque_sensors"];
    if (force_torque_data.IsNull() || !force_torque_data.IsDefined() || !force_torque_data.IsMap()) {
      n_force_torque_ = 0;
      return true;
    }
    n_force_torque_ = force_torque_data.size();

    for (auto force_torque : force_torque_data) {
      std::string name = force_torque.first.as<std::string>();
      YAML::Node force_torque_config = force_torque.second;
      auto data = std::make_unique<ForceTorqueData>();
      data->name = name;

      if (force_torque_config["force"].IsNull() or !force_torque_config["force"].IsDefined()) {
        RCLCPP_ERROR(get_logger(), "ForceTorque %s force is null or not defined.", data->name.c_str());
        return false;
      }

      if (force_torque_config["torque"].IsNull() or !force_torque_config["torque"].IsDefined()) {
        RCLCPP_ERROR(get_logger(), "ForceTorque %s torque is null or not defined.", data->name.c_str());
        return false;
      }

      data->force_name = force_torque_config["force"].as<std::string>();
      data->torque_name = force_torque_config["torque"].as<std::string>();

      data->force_id = mj_name2id(m, mjOBJ_SENSOR, data->force_name.c_str());
      data->torque_id = mj_name2id(m, mjOBJ_SENSOR, data->torque_name.c_str());

      // Validate the ids before indexing m->sensor_adr[] (mj_name2id() returns -1 for unknown names).
      if (data->force_id < 0) {
        RCLCPP_ERROR(get_logger(), "ForceTorque %s sensor %s not found in the MuJoCo model.", data->name.c_str(),
                     data->force_name.c_str());
        return false;
      }
      if (data->torque_id < 0) {
        RCLCPP_ERROR(get_logger(), "ForceTorque %s sensor %s not found in the MuJoCo model.", data->name.c_str(),
                     data->torque_name.c_str());
        return false;
      }

      data->force_adr = m->sensor_adr[data->force_id];
      data->torque_adr = m->sensor_adr[data->torque_id];

      fts_.push_back(std::move(data));
    }

    return true;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "setup_ft_sensors error: %s", e.what());
    return false;
  }
  return true;
}

void RcfMujocoHardware::print_device_info() {
  std::cout << std::setw(60) << std::left
            << "================================= Mujoco Device Info "
               "================================="
            << std::endl;
  std::cout << "MuJoCo version " << mj_versionString() << std::endl;
  std::cout << "TIME STEP: " << time_step_ << "s" << std::endl;

  print_joint_info();
  print_imu_info();
  print_force_torque_info();
  print_gps_info();
  std::cout << std::setw(60) << std::left
            << "==============================================================="
               "======================="
            << std::endl;
  return;
}

void RcfMujocoHardware::print_joint_info() {
  std::cout << "------------------------------- JOINTS size:: " << joints_.size() << "-------------------------------"
            << std::endl;
  transmission_parse_.print_joint_limits();
}
void RcfMujocoHardware::print_imu_info() {
  std::cout << std::left << "------------------------------------- IMUs size:: " << imus_.size()
            << "-------------------------------------" << std::endl;
  for (auto& item : imus_) {
    std::cout << item->name << ", framequat: " << item->framequat_name << ", gyro: " << item->gyro_name
              << ", accele: " << item->accele_name << std::endl;
  }
  return;
}
void RcfMujocoHardware::print_force_torque_info() {
  std::cout << std::left << "------------------------------ Force Torque Sensors size: " << fts_.size()
            << "------------------------------" << std::endl;
  for (auto& item : fts_) {
    std::cout << item->name << ", force: " << item->force_name << ", torque: " << item->torque_name << std::endl;
  }
  return;
}
void RcfMujocoHardware::print_gps_info() {}

void RcfMujocoHardware::stop_ui_thread() {
  physics_running_.store(false);
  if (sim_) {
    // Use the atomic exit flag to ask MuJoCo UI loop to stop.
    sim_->exitrequest.store(1);
  }
  if (ui_thread_.joinable()) {
    ui_thread_.join();
  }
}

RcfMujocoHardware::~RcfMujocoHardware() { stop_ui_thread(); }
}  // namespace rcf_mujoco_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(rcf_mujoco_hardware::RcfMujocoHardware, hardware_interface::SystemInterface)
