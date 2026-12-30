cmake_minimum_required(VERSION 3.8)
project(xhumanoid_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BodyCtrl.msg"
  "msg/BodyStatus.msg"
  "msg/Euler.msg"
  "msg/ImuStatus.msg"
  "msg/MotorCtrl.msg"
  "msg/MotorStatus.msg"
  "msg/PowerCtrl.msg"
  "msg/PowerStatus.msg"
  "msg/RemoteControl.msg"
  "msg/RemoteCtrl.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_package()
