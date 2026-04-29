cmake_minimum_required(VERSION 3.16)
project(rcf_mujoco_hardware LANGUAGES CXX)

# Default to C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_definitions(-Wall -Werror -Wno-enum-compare)

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
    hardware_interface
    pluginlib
    rclcpp
    rclcpp_lifecycle
    rcf_hardware_interface
    rcf_standard_driver_interface
    rcf_joint_limits_interface
    transmission_interface
    rcf_transmission_interface
    yaml-cpp
    realtime_tools
    control_msgs
    control_toolbox
    mujoco_ros2_control)

find_package(mujoco_vendor REQUIRED)
find_package(glfw3 REQUIRED)
# find dependencies
find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

get_filename_component(MUJOCO_PREFIX "${mujoco_vendor_DIR}/../../.." ABSOLUTE)
set(MUJOCO_ROOT "${MUJOCO_PREFIX}/opt/mujoco_vendor")
if(NOT EXISTS "${MUJOCO_ROOT}/include/mujoco/mujoco.h")
  set(MUJOCO_ROOT "${MUJOCO_PREFIX}")
endif()

set(MUJOCO_INCLUDE_DIR "${MUJOCO_ROOT}/include")
set(MUJOCO_SIMULATE_DIR "${MUJOCO_ROOT}/simulate")
if(NOT EXISTS "${MUJOCO_SIMULATE_DIR}/simulate.h")
  set(MUJOCO_SIMULATE_DIR "${MUJOCO_ROOT}/include/simulate")
endif()
# So downstream packages that include our headers can find glfw_adapter.h etc.
set(MUJOCO_INSTALL_INCLUDE_DIR "${MUJOCO_INCLUDE_DIR}")
set(MUJOCO_INSTALL_SIMULATE_DIR "${MUJOCO_SIMULATE_DIR}")

add_library(rcf_mujoco_hardware SHARED src/rcf_mujoco_hardware.cpp)
target_link_libraries(
  ${PROJECT_NAME}
  PUBLIC rclcpp::rclcpp
         yaml-cpp::yaml-cpp
         realtime_tools::realtime_tools
         rcf_joint_limits_interface::rcf_joint_limits_interface
         mujoco::mujoco
         glfw
         control_toolbox::control_toolbox
         mujoco_ros2_control::mujoco_ros2_control)
target_include_directories(
  rcf_mujoco_hardware PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
                             $<INSTALL_INTERFACE:include/rcf_mujoco_hardware>)

target_include_directories(
  rcf_mujoco_hardware SYSTEM PUBLIC $<BUILD_INTERFACE:${MUJOCO_INCLUDE_DIR}>
                                    $<BUILD_INTERFACE:${MUJOCO_SIMULATE_DIR}>)
ament_target_dependencies(rcf_mujoco_hardware PUBLIC
                          ${THIS_PACKAGE_INCLUDE_DEPENDS})

# Export hardware plugins
pluginlib_export_plugin_description_file(hardware_interface plugins.xml)

# INSTALL
install(DIRECTORY include/ DESTINATION include/rcf_mujoco_hardware)
install(
  TARGETS rcf_mujoco_hardware
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# EXPORTS
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
