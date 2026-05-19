cmake_minimum_required(VERSION 3.8)
project(gazebo_motor_bridge_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(PkgConfig REQUIRED)

pkg_check_modules(GZ_TRANSPORT REQUIRED gz-transport13)
pkg_check_modules(GZ_MSGS REQUIRED gz-msgs10)

add_executable(gazebo_motor_bridge src/gazebo_motor_bridge.cpp)

target_include_directories(gazebo_motor_bridge PRIVATE
  ${GZ_TRANSPORT_INCLUDE_DIRS}
  ${GZ_MSGS_INCLUDE_DIRS}
)

target_link_directories(gazebo_motor_bridge PRIVATE
  ${GZ_TRANSPORT_LIBRARY_DIRS}
  ${GZ_MSGS_LIBRARY_DIRS}
)

target_link_libraries(gazebo_motor_bridge
  ${GZ_TRANSPORT_LIBRARIES}
  ${GZ_MSGS_LIBRARIES}
)

target_compile_options(gazebo_motor_bridge PRIVATE
  ${GZ_TRANSPORT_CFLAGS_OTHER}
  ${GZ_MSGS_CFLAGS_OTHER}
)

ament_target_dependencies(gazebo_motor_bridge
  rclcpp
  std_msgs
)

install(TARGETS gazebo_motor_bridge
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()