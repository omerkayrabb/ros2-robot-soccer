/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: Implementation of the velocity kinematics (see velocity_kinematics.hpp).
*/

#include "velocity_kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace team
{

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Inverse velocity kinematics of the differential drive.
Input: robot - wanted forward speed v [m/s] and turning rate omega [rad/s]
Output: left and right wheel angular velocities [rad/s]
Additional info: From the rolling constraints of the two wheels (third project):
                   phi_dot_1 (right) = (v + l omega) / r,   phi_dot_2 (left) = (v - l omega) / r
*/
WheelVelocities computeInverseVelocityKinematics(const RobotVelocity & robot)
{
  WheelVelocities wheels;

  wheels.right = (robot.v + HALF_WHEEL_SEPARATION * robot.omega) / ROBOT_WHEEL_RADIUS;
  wheels.left = (robot.v - HALF_WHEEL_SEPARATION * robot.omega) / ROBOT_WHEEL_RADIUS;

  return wheels;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Keeps both wheel commands inside the joint limit.
Input: wheels - wheel angular velocities [rad/s]
Output: the same velocities, both scaled down by one factor if one of them is too large
Additional info: The same factor for both wheels keeps omega / v, so the path keeps its curve.
*/
WheelVelocities limitWheelVelocities(const WheelVelocities & wheels)
{
  WheelVelocities limited = wheels;
  const double largest = std::max(std::fabs(wheels.left), std::fabs(wheels.right));

  // scale only when the faster wheel is above the limit
  if (largest > ROBOT_MAX_WHEEL_VELOCITY)
  {
    const double scale = ROBOT_MAX_WHEEL_VELOCITY / largest;
    limited.left = wheels.left * scale;
    limited.right = wheels.right * scale;
  } // if

  return limited;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Forward velocity kinematics of the differential drive.
Input: wheels - left and right wheel angular velocities [rad/s]
Output: forward speed v [m/s] and turning rate omega [rad/s]
Additional info: The inverse of computeInverseVelocityKinematics:
                   v = r (phi_dot_1 + phi_dot_2) / 2,   omega = r (phi_dot_1 - phi_dot_2) / (2 l)
*/
RobotVelocity computeForwardVelocityKinematics(const WheelVelocities & wheels)
{
  RobotVelocity robot;

  robot.v = ROBOT_WHEEL_RADIUS * (wheels.right + wheels.left) / TWO;
  robot.omega = ROBOT_WHEEL_RADIUS * (wheels.right - wheels.left) / (TWO * HALF_WHEEL_SEPARATION);

  return robot;
}

}  // namespace team
