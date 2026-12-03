cmake_minimum_required(VERSION 3.16)
project(rcf_mujoco_demo LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_CXX_EXTENSIONS)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# The hardware package uses the same warning set; -Werror is left out on purpose.
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rcf_hardware_interface REQUIRED)

# Demo controller: sine wave position command for one joint.
add_library(${PROJECT_NAME}_controllers SHARED src/sine_joint_controller.cpp)
ament_target_dependencies(${PROJECT_NAME}_controllers controller_interface pluginlib rclcpp rclcpp_lifecycle
                          rcf_hardware_interface)
pluginlib_export_plugin_description_file(controller_interface plugins.xml)

install(TARGETS ${PROJECT_NAME}_controllers DESTINATION lib)
install(DIRECTORY config launch model urdf DESTINATION share/${PROJECT_NAME})

ament_package()
