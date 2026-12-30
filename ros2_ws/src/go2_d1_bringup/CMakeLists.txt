cmake_minimum_required(VERSION 3.8)
project(go2_d1_bringup)

find_package(ament_cmake REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(trajectory_msgs REQUIRED)

find_package(gazebo REQUIRED)
include_directories(${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})

add_library(go2_d1_joint_position_control SHARED src/joint_position_control.cpp)
ament_target_dependencies(go2_d1_joint_position_control gazebo_ros rclcpp trajectory_msgs)
target_link_libraries(go2_d1_joint_position_control ${GAZEBO_LIBRARIES})

install(TARGETS go2_d1_joint_position_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY
  config
  launch
  models
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/build_combined_urdf.py
  scripts/demo_sequence.py
  scripts/kinematics.py
  scripts/act_recorder.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
