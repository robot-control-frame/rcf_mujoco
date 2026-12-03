cmake_minimum_required(VERSION 3.16)
project(rcf_mujoco_hardware LANGUAGES CXX)

# Default to C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra -Wno-enum-compare)

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
    ament_index_cpp
    control_msgs
    control_toolbox
    hardware_interface
    pluginlib
    rclcpp
    rclcpp_lifecycle
    realtime_tools
    rosgraph_msgs
    transmission_interface
    yaml-cpp
    rcf_common
    rcf_hardware_interface
    rcf_joint_limits_interface
    rcf_standard_driver_interface
    rcf_transmission_interface)

find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

find_package(mujoco_vendor REQUIRED)
find_package(glfw3 REQUIRED)

# mujoco_vendor >= 0.1.2 exports the prebuilt MuJoCo `simulate` sources as the imported target
# `mujoco::libmujoco_simulate`. Building them again here would duplicate the MuJoCo/GLFW code and
# - more importantly - lose the `lodepng` dependency that the vendor target already carries
# (`lodepng::encode` is used by the "Save image" feature of the viewer).
if(NOT TARGET mujoco::libmujoco_simulate)
  message(
    FATAL_ERROR
      "mujoco_vendor >= 0.1.2 is required (it provides the imported target "
      "'mujoco::libmujoco_simulate'). Found mujoco_vendor at: ${mujoco_vendor_DIR}")
endif()

add_library(rcf_mujoco_hardware SHARED src/rcf_mujoco_hardware.cpp)
target_link_libraries(
  rcf_mujoco_hardware
  PUBLIC rclcpp::rclcpp yaml-cpp::yaml-cpp realtime_tools::realtime_tools
         rcf_joint_limits_interface::rcf_joint_limits_interface
  PRIVATE mujoco::libmujoco_simulate glfw)

target_include_directories(
  rcf_mujoco_hardware PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
                             $<INSTALL_INTERFACE:include/rcf_mujoco_hardware>)

# MuJoCo headers (mujoco/mujoco.h) and the viewer headers (simulate.h, glfw_adapter.h, ...) are
# provided by mujoco_vendor; the imported targets already carry those include directories, but we
# add them explicitly so that the public header keeps compiling if the link interface changes.
if(DEFINED MUJOCO_INCLUDE_DIR)
  target_include_directories(rcf_mujoco_hardware SYSTEM PUBLIC $<BUILD_INTERFACE:${MUJOCO_INCLUDE_DIR}>)
endif()
if(DEFINED MUJOCO_SIMULATE_DIR)
  target_include_directories(rcf_mujoco_hardware SYSTEM PUBLIC $<BUILD_INTERFACE:${MUJOCO_SIMULATE_DIR}>)
endif()

ament_target_dependencies(rcf_mujoco_hardware PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})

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
