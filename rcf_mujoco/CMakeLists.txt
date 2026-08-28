cmake_minimum_required(VERSION 3.5)
project(rcf_mujoco)

# Default to C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_definitions(-Wall -Werror -Wno-enum-compare)

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
    rclcpp std_msgs hardware_interface controller_manager
    rcf_transmission_interface rcf_common)

# find dependencies
find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

add_executable(rcf_mujoco src/rcf_mujoco.cpp)
ament_target_dependencies(rcf_mujoco PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})

# 安装可执行文件
install(TARGETS rcf_mujoco DESTINATION lib/${PROJECT_NAME})

ament_package()
