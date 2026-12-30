/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: What a role sees in one control step (no ROS inside): my robot, the ball, the other robots,
         the goals and the penalty areas, all in the field frame.
*/

#pragma once

#include <vector>

#include "geometry.hpp"
#include "velocity_kinematics.hpp"

namespace team
{

// everything a role needs to know in one step, in the world frame
struct GameView
{
  Pose me;                    // my robot
  RobotVelocity my_velocity;  // the command my robot got in the last step
  Vec2 ball;                  // the ball
  std::vector<Vec2> others;   // the other five robots (team-mates and opponents)
  std::vector<Vec2> teammates;   // the other two robots of my team
  std::vector<Vec2> opponents;   // the three robots of the other team
  Vec2 own_goal;              // centre of the goal my team defends
  Vec2 other_goal;            // centre of the goal my team attacks
  Rect own_area;              // my penalty area
  Rect other_area;            // the penalty area of the other team
  double attack_sign = ONE;   // +1 if my team attacks towards +x, -1 towards -x
}; // struct GameView

}  // namespace team
