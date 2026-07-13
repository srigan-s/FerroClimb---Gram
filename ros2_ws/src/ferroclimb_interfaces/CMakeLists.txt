cmake_minimum_required(VERSION 3.16)
project(ferroclimb_interfaces)
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FootAdhesionState.msg"
  "msg/FootAdhesionStateArray.msg"
  "msg/StabilityState.msg"
  "msg/MissionState.msg"
  "msg/SafetyState.msg"
  "srv/SetFootAdhesion.srv"
  "srv/MissionCommand.srv"
  "srv/InjectFault.srv"
  "srv/RequestGait.srv"
  "srv/ResetEmergencyStop.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
