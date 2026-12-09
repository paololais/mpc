cmake_minimum_required(VERSION 3.8)
project(mpc)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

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

add_executable(mpc_node src/mpc_node.cpp)
add_executable(trajectory_node src/trajectory_node.cpp)
add_executable(simulator_node src/simulator_node.cpp)

target_include_directories(mpc_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(mpc_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17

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

target_link_libraries(mpc_node
  Eigen3::Eigen
  OsqpEigen::OsqpEigen
)
target_link_libraries(trajectory_node
  Eigen3::Eigen
  OsqpEigen::OsqpEigen
)
target_link_libraries(simulator_node
  Eigen3::Eigen
  OsqpEigen::OsqpEigen
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS 
  mpc_node trajectory_node simulator_node
  DESTINATION lib/${PROJECT_NAME})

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
