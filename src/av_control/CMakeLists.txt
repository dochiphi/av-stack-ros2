cmake_minimum_required(VERSION 3.8)
project(av_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(drive_node src/drive_node.cpp)
target_include_directories(drive_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(drive_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  drive_node
  "rclcpp"
  "geometry_msgs"
  "nav_msgs"
)

install(TARGETS drive_node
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


add_executable(obstacle_stop_node src/obstacle_stop_node.cpp)
target_compile_features(obstacle_stop_node PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(obstacle_stop_node rclcpp geometry_msgs sensor_msgs)
install(TARGETS obstacle_stop_node DESTINATION lib/${PROJECT_NAME})


install(DIRECTORY launch worlds
  DESTINATION share/${PROJECT_NAME})


add_executable(avoid_node src/avoid_node.cpp)
target_compile_features(avoid_node PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(avoid_node rclcpp geometry_msgs nav_msgs sensor_msgs)
install(TARGETS avoid_node DESTINATION lib/${PROJECT_NAME})

ament_package()
