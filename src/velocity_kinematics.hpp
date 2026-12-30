/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: Velocity kinematics of the differential drive robot, the same as in the third project
         (no ROS inside). phi_dot_1 = right wheel, phi_dot_2 = left wheel.
*/

#pragma once

#include "team_parameters.hpp"

namespace team
{

// Velocity of the robot in its own frame: forward speed v and turning rate omega.
struct RobotVelocity
{
  double v = ZERO;        // [m/s]
  double omega = ZERO;    // [rad/s]
}; // struct RobotVelocity

// Wheel angular velocities [rad/s], in the order the controller expects them: [left, right].
struct WheelVelocities
{
  double left = ZERO;
  double right = ZERO;
}; // struct WheelVelocities

// Inverse velocity kinematics: (v, omega) -> wheel angular velocities.
WheelVelocities computeInverseVelocityKinematics(const RobotVelocity & robot);

// Forward velocity kinematics: wheel angular velocities -> (v, omega).
RobotVelocity computeForwardVelocityKinematics(const WheelVelocities & wheels);

// Slows both wheels down by the same factor if one of them is above the joint limit.
WheelVelocities limitWheelVelocities(const WheelVelocities & wheels);

}  // namespace team
