cmake_minimum_required(VERSION 3.8)
project(mpc)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OsqpEigen REQUIRED)

include_directories(include)

# --------------------------------------------------
# Core library: mpc_core
# --------------------------------------------------
add_library(mpc_core
  src/unicycle_model.cpp
  src/trajectory_generator.cpp
  src/mpc_solver.cpp
  src/pid_controller.cpp
)

target_include_directories(mpc_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(mpc_core PUBLIC
  Eigen3::Eigen
  OsqpEigen::OsqpEigen
)

target_compile_features(mpc_core PUBLIC cxx_std_17)

# --------------------------------------------------
# ROS2 executables
# --------------------------------------------------
add_executable(mpc_node src/mpc_node.cpp)
add_executable(trajectory_node src/trajectory_node.cpp)
add_executable(simulator_node src/simulator_node.cpp)
add_executable(results_logger_node src/results_logger_node.cpp)
add_executable(pid_node src/pid_node.cpp)

install(TARGETS
  pid_node
  DESTINATION lib/${PROJECT_NAME}
  )
  
  ament_target_dependencies(mpc_node
  rclcpp
  geometry_msgs
  nav_msgs
  visualization_msgs
  )
  ament_target_dependencies(trajectory_node
  rclcpp
  geometry_msgs
  nav_msgs
  visualization_msgs
  )
  ament_target_dependencies(simulator_node
  rclcpp
  geometry_msgs
  nav_msgs
  visualization_msgs
  )
  ament_target_dependencies(results_logger_node
  rclcpp
  nav_msgs
  )
  ament_target_dependencies(pid_node
    rclcpp
    geometry_msgs
    nav_msgs
  )

target_link_libraries(mpc_node mpc_core)
target_link_libraries(trajectory_node mpc_core)
target_link_libraries(simulator_node mpc_core)
target_link_libraries(results_logger_node mpc_core)
target_link_libraries(pid_node mpc_core)

# --------------------------------------------------
# Installation
# --------------------------------------------------

install(TARGETS
  mpc_core
  mpc_node
  trajectory_node
  simulator_node
  results_logger_node
  pid_node
  EXPORT export_mpc_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY
  launch
  rviz
  config
  DESTINATION share/${PROJECT_NAME}
)

enable_testing()

add_test(
  NAME mpc_solver_test
  COMMAND test_mpc_solver
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

if(BUILD_TESTING)
    add_executable(test_mpc_solver test/test_mpc_solver.cpp)
    add_executable(test_trajectory test/test_trajectory.cpp)
    add_executable(test_pid_controller test/test_pid_controller.cpp)

    target_link_libraries(test_mpc_solver
        mpc_core
    )
    target_link_libraries(test_trajectory mpc_core)
    target_link_libraries(test_pid_controller mpc_core)

    ament_target_dependencies(test_mpc_solver Eigen3)

    install(TARGETS test_mpc_solver
        DESTINATION lib/${PROJECT_NAME}
    )
    install(TARGETS test_trajectory test_pid_controller
        DESTINATION lib/${PROJECT_NAME}
    )

    add_test(NAME trajectory_test COMMAND test_trajectory)
    add_test(NAME pid_controller_test COMMAND test_pid_controller)
endif()

ament_package()
