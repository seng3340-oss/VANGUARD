cmake_minimum_required(VERSION 3.8)
project(vanguard_msgs)

# 기존 vanguard_interface는 ament_python 패키지다. 서비스 코드를 생성하는 빌드는
# 별도 패키지에서 담당하고, 기존 파이썬 구독기와 클라이언트는 그 결과를 불러온다.
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/StartSituation.srv"
  DEPENDENCIES geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
