cmake_minimum_required(VERSION 3.8)
project(robocup_team)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# the player: one robot of the team (keeper, striker or defender), tuned for the real robots
add_executable(player
  src/player_main.cpp
  src/player_node.cpp
  src/roles.cpp
  src/striker.cpp
  src/keeper.cpp
  src/defender.cpp
  src/ball_pusher.cpp
  src/motion.cpp
  src/geometry.cpp
  src/velocity_kinematics.cpp
)
target_include_directories(player PRIVATE include src)
target_compile_features(player PRIVATE cxx_std_17)
ament_target_dependencies(player rclcpp std_msgs geometry_msgs)

install(TARGETS player DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/bridge.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_package()
