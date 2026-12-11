cmake_minimum_required(VERSION 3.8)
project(dedalus_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Path-tracking controller (Pure Pursuit / Stanley / LQR / MPC).
# src/lqr_ctrl/ and src/mpc_ctrl/ are generated with Embedded Coder from lqr_ctrl.slx and mpc_ctrl.slx: do not edit by hand.
add_executable(pp_controller
  src/pp_controller.cpp
  src/lqr_ctrl/lqr_ctrl.cpp
  src/lqr_ctrl/lqr_ctrl_data.cpp
  src/mpc_ctrl/mpc_ctrl.cpp
  src/mpc_ctrl/mpc_ctrl_data.cpp
  src/mpc_ctrl/rt_nonfinite.cpp
  src/mpc_ctrl/rtGetInf.cpp
  src/mpc_ctrl/rtGetNaN.cpp
  src/mpc_ctrl/coder_posix_time.c)
target_include_directories(pp_controller PRIVATE src/lqr_ctrl src/mpc_ctrl)
ament_target_dependencies(pp_controller rclcpp nav_msgs geometry_msgs std_msgs ackermann_msgs)

install(TARGETS pp_controller DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
