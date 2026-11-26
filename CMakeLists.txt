cmake_minimum_required(VERSION 3.8)
project(neo_docking2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(laser_geometry REQUIRED)
find_package(neo_msgs2 REQUIRED)
find_package(neo_srvs2 REQUIRED)
find_package(neo_perception2 REQUIRED)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

add_executable(neo_docking2 src/neo_docking.cpp)
add_executable(safety_mode_test_server src/safety_mode_test_server.cpp)
add_executable(contour_matching_example examples/contour_matching_example.cpp)

target_compile_features(contour_matching_example PRIVATE cxx_std_17)
target_link_libraries(contour_matching_example PRIVATE
  rclcpp::rclcpp
  geometry_msgs::geometry_msgs__rosidl_typesupport_cpp
  tf2::tf2
  tf2_ros::tf2_ros
  neo_perception2::neo_perception2
)

ament_target_dependencies(neo_docking2
  rclcpp
  tf2_ros
  sensor_msgs
  geometry_msgs
  nav2_msgs
  std_srvs
  neo_perception2
  pcl_ros
  tf2_geometry_msgs
  tf2_eigen
  laser_geometry
  neo_msgs2
  neo_srvs2
  )

ament_target_dependencies(safety_mode_test_server
  rclcpp
  neo_msgs2
  neo_srvs2
  )

target_include_directories(neo_docking2 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(neo_docking2 PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_compile_features(safety_mode_test_server PUBLIC cxx_std_17)

install(TARGETS
  neo_docking2
  safety_mode_test_server
  contour_matching_example
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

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
