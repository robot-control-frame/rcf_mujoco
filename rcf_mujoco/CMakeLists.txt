cmake_minimum_required(VERSION 3.16)
project(rcf_mujoco LANGUAGES CXX)

# Default to C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra -Wno-enum-compare)

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS rclcpp controller_manager realtime_tools)

find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

add_executable(rcf_mujoco src/rcf_mujoco.cpp)
target_link_libraries(rcf_mujoco rclcpp::rclcpp controller_manager::controller_manager realtime_tools::realtime_tools)
target_include_directories(rcf_mujoco PRIVATE $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src>)

install(TARGETS rcf_mujoco DESTINATION lib/${PROJECT_NAME})

ament_package()
