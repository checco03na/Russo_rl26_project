cmake_minimum_required(VERSION 3.8)
project(wire_loop_bringup)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(wire_loop_interfaces REQUIRED)

add_executable(iiwa_wire_effort_node src/iiwa_wire_effort_node.cpp)
ament_target_dependencies(iiwa_wire_effort_node
  rclcpp rclcpp_action sensor_msgs geometry_msgs nav_msgs std_msgs
  ros_gz_interfaces kdl_parser wire_loop_interfaces
)
target_include_directories(iiwa_wire_effort_node PRIVATE ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(iiwa_wire_effort_node orocos-kdl)

install(TARGETS iiwa_wire_effort_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS
  scripts/odom_tf_broadcaster.py
  scripts/wire_vision_node.py
  scripts/base_wire_driver_node.py
  scripts/mission_orchestrator_node.py
  scripts/visual_docking_node.py
  scripts/plot_bag.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY urdf worlds launch config maps scripts DESTINATION share/${PROJECT_NAME})

ament_package()
