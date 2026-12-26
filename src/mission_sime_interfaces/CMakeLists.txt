cmake_minimum_required(VERSION 3.8)
project(mission_sime_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/EnemyStatus.msg"
  "msg/RobotPose.msg"
  "srv/RemoveRobot.srv"
  "srv/SpawnRobot.srv"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
