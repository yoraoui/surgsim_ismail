cmake_minimum_required(VERSION 3.8)
project(surgsim_gazebo)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# ---- Plugin de commande du bras esclave ----------------------------------------
add_library(surgsim_arm_plugin SHARED src/surgsim_arm_plugin.cpp)
ament_target_dependencies(surgsim_arm_plugin
  gazebo_dev gazebo_ros rclcpp sensor_msgs geometry_msgs)

install(TARGETS surgsim_arm_plugin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY worlds launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/generate_world.py DESTINATION lib/${PROJECT_NAME})

# Ajoute automatiquement install/lib au GAZEBO_PLUGIN_PATH lors du "source setup.bash"
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

ament_package()
