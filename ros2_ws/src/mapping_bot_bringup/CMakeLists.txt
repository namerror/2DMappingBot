cmake_minimum_required(VERSION 3.8)
project(mapping_bot_bringup)
find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz_ros2_control REQUIRED)
find_package(pluginlib REQUIRED)

add_library(mapping_bot_wheel_encoders SHARED src/wheel_encoders.cpp)
target_compile_features(mapping_bot_wheel_encoders PRIVATE cxx_std_17)
target_link_libraries(mapping_bot_wheel_encoders PRIVATE
  gz_ros2_control::gz_ros2_control-system pluginlib::pluginlib)
pluginlib_export_plugin_description_file(gz_ros2_control wheel_encoders.xml)
install(TARGETS mapping_bot_wheel_encoders LIBRARY DESTINATION lib)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_custom_command(OUTPUT workshop.sdf
  COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/scripts/workshop.py
          ${CMAKE_CURRENT_BINARY_DIR}/workshop.sdf
  DEPENDS scripts/workshop.py worlds/flat.sdf VERBATIM)
add_custom_target(workshop ALL DEPENDS workshop.sdf)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/workshop.sdf DESTINATION share/${PROJECT_NAME}/worlds)
install(DIRECTORY config launch worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/imu_slip_monitor scripts/visual_motion_monitor DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/motion_samples.py DESTINATION lib/${PROJECT_NAME})
ament_package()
