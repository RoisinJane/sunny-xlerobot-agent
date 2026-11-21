cmake_minimum_required(VERSION 3.8)
project(xlerobot_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/MoveJoints.srv"
  "srv/MoveBase.srv"
  "srv/LocateObject.srv"
  "action/Navigate.action"
  "action/Grasp.action"
  "action/ArmTrajectory.action"
  "action/FetchDeliver.action"
  DEPENDENCIES geometry_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
