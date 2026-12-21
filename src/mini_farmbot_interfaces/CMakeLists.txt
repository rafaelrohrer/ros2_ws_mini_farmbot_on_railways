cmake_minimum_required(VERSION 3.8)
project(mini_farmbot_interfaces)

# Eigene Nachrichtentypen des Mini Farmbot. Laut ROS-2-Dokumentation gehoeren Interfaces in ein
# eigenes, CMake-basiertes Paket, damit sie von C++- und Python-Paketen genutzt werden koennen.
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FarmbotState.msg"
  "msg/Calibration.msg"
  "action/MoveTo.action"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
