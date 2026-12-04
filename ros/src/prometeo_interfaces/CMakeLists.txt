cmake_minimum_required(VERSION 3.8)
project(prometeo_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Lugar.msg"
  "msg/Modo.msg"
  "msg/Bandeja.msg"
  "action/Mover.action"
  "action/Volver.action"
  "action/Brazo.action"
  DEPENDENCIES std_msgs
)

ament_package()