cmake_minimum_required(VERSION 3.8)
project(mapping_bot_hardware)
find_package(ament_cmake REQUIRED)

# Install the same transport and configuration types used by the desktop app.
install(FILES ../../../robot_serial.py ../../../robot_config.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/serial_drive DESTINATION lib/${PROJECT_NAME})
ament_package()
