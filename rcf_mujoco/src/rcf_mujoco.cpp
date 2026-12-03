/*******************************************************************************
 * Copyright (c) 2026/04/27, Liao LunJia.
 * Copyright 2020 ROS2-Control Development Team.
 * SPDX-License-Identifier: Apache-2.0
 *
 * This file is derived from `ros2_control_node.cpp` of the ros2_control project
 * (https://github.com/ros-controls/ros2_control). It is reduced to the parts that
 * are needed for a MuJoCo-only setup, see the comments in the update loop.
 *******************************************************************************/

#include <algorithm>
#include <chrono>
#include <cmath>
#include <controller_manager/controller_manager.hpp>
#include <memory>
#include <rclcpp/executors.hpp>
#include <rclcpp/utilities.hpp>
#include <realtime_tools/realtime_helpers.hpp>
#include <string>
#include <thread>
#include <vector>

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);

  std::shared_ptr<rclcpp::Executor> executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  std::string manager_node_name = "controller_manager";
  rclcpp::NodeOptions cm_node_options = controller_manager::get_cm_node_options();
  std::vector<std::string> node_arguments = cm_node_options.arguments();
  for (int i = 1; i < argc; ++i) {
    if (node_arguments.empty() && std::string(argv[i]) != "--ros-args") {
      // A simple way to reject non ros args
      continue;
    }
    node_arguments.push_back(argv[i]);
  }
  cm_node_options.arguments(node_arguments);

  auto cm = std::make_shared<controller_manager::ControllerManager>(executor, manager_node_name, "", cm_node_options);

  RCLCPP_INFO(cm->get_logger(), "update rate is %d Hz", cm->get_update_rate());
  const bool manage_overruns = cm->get_parameter_or<bool>("overruns.manage", true);
  RCLCPP_INFO(cm->get_logger(), "Overruns handling is : %s", manage_overruns ? "enabled" : "disabled");

  std::thread cm_thread([cm, manage_overruns]() {
    rclcpp::Parameter cpu_affinity_param;
    if (cm->get_parameter("cpu_affinity", cpu_affinity_param)) {
      std::vector<int> cpus = {};
      if (cpu_affinity_param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        cpus = {static_cast<int>(cpu_affinity_param.as_int())};
      } else if (cpu_affinity_param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
        const auto cpu_affinity_param_array = cpu_affinity_param.as_integer_array();
        std::for_each(cpu_affinity_param_array.begin(), cpu_affinity_param_array.end(),
                      [&cpus](int cpu) { cpus.push_back(static_cast<int>(cpu)); });
      }
      const auto affinity_result = realtime_tools::set_current_thread_affinity(cpus);
      if (!affinity_result.first) {
        RCLCPP_WARN(cm->get_logger(), "Unable to set the CPU affinity : '%s'", affinity_result.second.c_str());
      }
    }

    double loop_hz = 1.0 / cm->get_update_rate();
    // for calculating sleep time
    auto const period = std::chrono::nanoseconds(1'000'000'000 / cm->get_update_rate());

    std::this_thread::sleep_for(period);

    std::chrono::steady_clock::time_point next_iteration_time{std::chrono::steady_clock::now()};
    rclcpp::Duration measured_period = rclcpp::Duration::from_seconds(loop_hz);

    while (rclcpp::ok()) {
      // execute update loop
      const auto current_time = cm->get_trigger_clock()->now();
      cm->read(current_time, measured_period);

      // The MuJoCo hardware component publishes /clock from within its read() callback, i.e. the
      // simulation is the only source of time. Waiting for the clock to start (as the upstream
      // ros2_control_node does) would deadlock here, therefore update()/write() are skipped until
      // the first clock message has been received.
      if (cm->get_clock()->started()) {
        cm->update(cm->get_trigger_clock()->now(), measured_period);
        cm->write(cm->get_trigger_clock()->now(), measured_period);
      }
      next_iteration_time += period;
      const auto time_now = std::chrono::steady_clock::now();
      if (manage_overruns && next_iteration_time < time_now) {
        const double time_diff =
            static_cast<double>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(time_now - next_iteration_time).count()) /
            1.e6;
        const double cm_period = 1.e3 / static_cast<double>(cm->get_update_rate());
        const int overrun_count = static_cast<int>(std::ceil(time_diff / cm_period));
        next_iteration_time += (overrun_count * period);
      }
      std::this_thread::sleep_until(next_iteration_time);
    }
  });

  executor->add_node(cm);
  executor->spin();
  cm_thread.join();
  rclcpp::shutdown();
  return 0;
}
