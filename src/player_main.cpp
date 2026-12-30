/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: Program entry point of the player executable.
*/

#include "player_main.hpp"

#include <cstdlib>
#include <memory>

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Starts ROS, runs one player node until Ctrl+C, then shuts ROS down.
Input: argc, argv - command line arguments (passed on to ROS)
Output: EXIT_SUCCESS
Additional info: none
*/
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<team::PlayerNode>());
  rclcpp::shutdown();

  return EXIT_SUCCESS;
}
