cmake_minimum_required(VERSION 3.8)
project(mini_farmbot_web)

find_package(ament_cmake REQUIRED)

# Webseite (HTML/JS/Icons) und Launch-Datei nach share/mini_farmbot_web installieren
install(
  DIRECTORY web launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
