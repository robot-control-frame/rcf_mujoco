// Copyright 2020 ROS2-Control Development Team
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/*******************************************************************************
 * Copyright (c) 2026/04/27, Liao LunJia.
 * All rights reserved.
 *******************************************************************************/

#include <controller_manager/controller_manager.hpp>
#include <string>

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

  const bool use_sim_time = cm->get_parameter_or("use_sim_time", false);
  RCLCPP_INFO(cm->get_logger(), "use_sim_time is %s", use_sim_time ? "true" : "false");
  RCLCPP_INFO(cm->get_logger(), "update rate is %d Hz", cm->get_update_rate());
  const bool manage_overruns = cm->get_parameter_or<bool>("overruns.manage", true);
  RCLCPP_INFO(cm->get_logger(), "Overruns handling is : %s", manage_overruns ? "enabled" : "disabled");

  std::thread cm_thread([cm, use_sim_time, manage_overruns]() {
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

    // CHANGED FROM UPSTREAM
    // We must wait for the clock to be running, which requires the simulation to have started so that the
    // physics loop will publish to the clock topic. To account for that, we must spin the executor
    // and the controller manager node to ensure the MuJoCo hardware interface is constructed and launched.
    // So instead, we just wait in the control loop so that the hardware interface can still start and run.
    //
    // TODO: Potentially remove this node depending on what comes out of the upstream PR:
    // https://github.com/ros-controls/ros2_control/pull/2654
    cm->get_clock()->wait_until_started();
    cm->get_clock()->sleep_for(rclcpp::Duration::from_seconds(1.0 / cm->get_update_rate()));

    // for calculating sleep time
    auto const period = std::chrono::nanoseconds(1'000'000'000 / cm->get_update_rate());

    // for calculating the measured period of the loop
    rclcpp::Time previous_time = cm->get_trigger_clock()->now();
    std::this_thread::sleep_for(period);

    std::chrono::steady_clock::time_point next_iteration_time{std::chrono::steady_clock::now()};

    while (rclcpp::ok()) {
      // calculate measured period
      auto const current_time = cm->get_trigger_clock()->now();
      auto const measured_period = current_time - previous_time;
      previous_time = current_time;

      // execute update loop
      cm->read(cm->get_trigger_clock()->now(), measured_period);
      cm->update(cm->get_trigger_clock()->now(), measured_period);
      cm->write(cm->get_trigger_clock()->now(), measured_period);

      // wait until we hit the end of the period
      if (use_sim_time) {
        try {
          // `sleep_until` may throw if sim time stops (e.g., simulation shutdown).
          cm->get_clock()->sleep_until(current_time + period);
        } catch (const std::runtime_error& e) {
          RCLCPP_ERROR(cm->get_logger(), "Sleep_until failed with error: %s. Exiting control loop and aborting....",
                       e.what());
          break;
        }
      } else {
        next_iteration_time += period;
        const auto time_now = std::chrono::steady_clock::now();
        if (manage_overruns && next_iteration_time < time_now) {
          const double time_diff =
              static_cast<double>(
                  std::chrono::duration_cast<std::chrono::nanoseconds>(time_now - next_iteration_time).count()) /
              1.e6;
          const double cm_period = 1.e3 / static_cast<double>(cm->get_update_rate());
          const int overrun_count = static_cast<int>(std::ceil(time_diff / cm_period));
          RCLCPP_WARN_THROTTLE(cm->get_logger(), *cm->get_clock(), 1000,
                               "Overrun detected! The controller manager missed its desired rate of %d Hz. The loop "
                               "took %f ms (missed cycles : %d).",
                               cm->get_update_rate(), time_diff + cm_period, overrun_count + 1);
          next_iteration_time += (overrun_count * period);
        }
        std::this_thread::sleep_until(next_iteration_time);
      }
    }
  });

  executor->add_node(cm);
  executor->spin();
  cm_thread.join();
  rclcpp::shutdown();
  return 0;
}
