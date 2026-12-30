cmake_minimum_required(VERSION 3.8)
project(detecting_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

# CCTV와 Task에서 동일한 메시지 및 서비스 타입을 생성한다.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ThreatTrack.msg"
  "msg/ThreatTrackArray.msg"
  "srv/EndSituation.srv"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
