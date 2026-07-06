cmake_minimum_required(VERSION 3.8)
project(eagle_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ObjectPose.msg"
  "msg/ObjectPoseArray.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

ament_package()
