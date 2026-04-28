/*******************************************************************************
 * Copyright (c) 2026/04/27, Liao Lunjia.
 * All rights reserved.
 *******************************************************************************/
#include "rcf_mujoco_hardware/rcf_mujoco_hardware.hpp"

#include <chrono>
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

  mjv_defaultCamera(&cam);
  mjv_defaultOption(&opt);
  mjv_defaultPerturb(&pert);

  YAML::Node mujoco_setup_config;
  try {
    std::string mujoco_setup_config_path_ = info_.hardware_parameters["mujoco_setup_config_path"];
    RCLCPP_INFO(get_logger(), "mujoco_setup_config_path: %s", mujoco_setup_config_path_.c_str());
    mujoco_setup_config = YAML::LoadFile(mujoco_setup_config_path_);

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

  mujoco_init(model_file_.c_str());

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
  RCLCPP_INFO(get_logger(), "RcfMujocoHardware::mujoco_init");

  sim_->LoadMessage(filename);
  m = load_model(filename);
  if (m) {
    // lock the sim mutex
    const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
    d = mj_makeData(m);
  }

  if (d) {
    RCLCPP_INFO(get_logger(), "RcfMujocoHardware::mujoco_init2.1");
    sim_->Load(m, d, filename);
    RCLCPP_INFO(get_logger(), "RcfMujocoHardware::mujoco_init2.1.1");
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

RcfMujocoHardware::~RcfMujocoHardware() {
  if (ui_thread_.joinable()) {
    ui_thread_.join();
  }
}
}  // namespace rcf_mujoco_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(rcf_mujoco_hardware::RcfMujocoHardware, hardware_interface::SystemInterface)
