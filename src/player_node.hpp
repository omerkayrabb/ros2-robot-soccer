/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: The player node. One copy runs on every robot of the team; its parameters say which
         robot it drives, which role (A keeper, B striker, C defender) and which team.
         It reads the poses of all robots and of the ball (field frame, from the bridge), asks its
         role for (v, omega), keeps the wheels inside their limit and sends (v, omega) to the
         bridge, which drives the real robot. The goals and penalty areas are read from
         config/field.yaml.
*/

#pragma once

#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "roles.hpp"
#include "velocity_kinematics.hpp"

namespace team
{

class PlayerNode : public rclcpp::Node
{
public:
  PlayerNode();

private:
  // Reads the speeds and the ball from the parameters.
  Settings readSettings();
  // Reads the goals and penalty areas of both teams from the parameters (field.yaml).
  void readField();
  // Creates one pose subscription for every robot on the field.
  void subscribeToRobots();
  // Stores the pose of robot number index.
  void onRobotPose(const geometry_msgs::msg::Pose & message, size_t index);
  // Stores the ball position.
  void onBallPose(const geometry_msgs::msg::Pose & message);
  // Called every CONTROL_PERIOD: role -> (v, omega) -> wheel limit -> command.
  void onControlTimer();
  // Sends (v, omega) to the bridge.
  void publishCommand(const RobotVelocity & command);
  // Prints the state once every PRINT_PERIOD.
  void reportStatus(const RobotVelocity & command);

  std::string robot_name_;                          // name of my rigid body, e.g. robot6
  std::string team_name_;                           // red or blue
  Player player_;                                   // the role
  GameView view_;                                   // what the role sees (goals, areas filled once)
  std::vector<std::string> robot_names_;            // all robots on the field
  std::vector<Pose> robot_poses_;                   // their poses, same order
  std::vector<bool> robot_pose_received_;          // true once a robot's first pose arrived
  std::vector<double> robot_pose_age_;              // [s] time since the last pose of every robot
  size_t own_index_;                                // my robot in robot_names_
  size_t own_team_size_;                            // the first own_team_size_ names are my team
  bool ball_received_;                              // true once the first ball pose arrived
  double time_since_print_;                         // [s] time since the last status print

  // one pose subscription for each robot, same order as robot_names_
  std::vector<rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr> robot_subscriptions_;
  // pose subscription for the ball
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr ball_subscription_;
  // other tracked rigid bodies (robots with an unknown name, ...) from the bridge, avoided like robots
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr obstacle_subscription_;
  std::vector<Vec2> obstacles_;                     // their positions [m]
  double obstacle_age_;                             // [s] time since the last obstacle message
  // publishes (v, omega) of my robot to the bridge
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_publisher_;
  // publishes the state of the player; the bridge allows the shot speed only in SHOT
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_publisher_;
  // calls onControlTimer every CONTROL_PERIOD
  rclcpp::TimerBase::SharedPtr control_timer_;
}; // class PlayerNode

// Role from its letter: A keeper, B striker, anything else defender.
Role readRole(const std::string & letter);

// Rectangle from the four numbers of field.yaml.
Rect readRect(const std::vector<double> & values);

// Centre of a goal line from the four numbers of field.yaml.
Vec2 readGoalCentre(const std::vector<double> & values);

}  // namespace team
