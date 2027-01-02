cmake_minimum_required(VERSION 3.8)
project(swat_interfaces)
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TacticalTask.msg" "msg/TacticalStatus.msg" "msg/Detection.msg" "msg/Target.msg" "msg/MissionState.msg"
  "msg/MapObject.msg" "msg/MapObjects.msg"
  "srv/DeclareEmergency.srv" DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
