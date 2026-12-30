/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: The ball-pushing state machine of the third project (no ROS inside):
           APPROACH -> ALIGN -> PUSH, back to APPROACH when the ball is lost.
         A robot that comes in already lined up behind the ball goes from APPROACH straight to PUSH,
         without stopping to turn on the spot.
         Every role that plays the ball uses it, with the goal of the other team as the aim.
*/

#pragma once

#include <string>
#include <vector>

#include "geometry.hpp"
#include "motion.hpp"
#include "settings.hpp"
#include "velocity_kinematics.hpp"

namespace team
{

// the phases of pushing the ball
enum class PushPhase { APPROACH, ALIGN, PUSH };

class BallPusher
{
public:
  BallPusher();

  // One control step: (v, omega) that takes the ball towards the aim point at push_speed, steering at
  // the point push_aim_distance beyond the ball.
  RobotVelocity step(
    const Pose & robot, const RobotVelocity & current, const Vec2 & ball, const Vec2 & aim, double push_speed,
    double push_aim_distance, const std::vector<Vec2> & others, const std::vector<Rect> & forbidden,
    const Settings & settings);

  // The aim has changed: a push that already points at the new aim goes on, anything else starts again.
  void retarget(const Pose & robot, const Vec2 & ball, const Vec2 & aim);

  // true while the ball is being pushed
  bool isPushing() const;

  // Starts again from APPROACH (used when the role stops playing the ball).
  void reset();

  // Name of the current phase, for the log.
  std::string getPhaseName() const;

private:
  // The point the robot drives to before pushing: a point on the line behind the ball, or the side point S first.
  Vec2 computeApproachTarget(
    const Pose & robot, const Vec2 & ball, const Vec2 & aim, double approach_distance,
    const std::vector<Rect> & forbidden) const;

  PushPhase phase_;    // the phase the pusher is in
}; // class BallPusher

// Pa = ball - approach_distance u, u = unit vector ball -> aim.
Vec2 computeApproachPoint(const Vec2 & ball, const Vec2 & aim, double approach_distance);

// Where the robot stands compared with the line from the ball to the aim.
struct LinePlace
{
  double along = ZERO;     // [m] (robot - ball) . u, negative behind the ball
  double across = ZERO;    // [m] (robot - ball) . n, n = u turned 90 degrees to the left
  double heading_error = ZERO;   // [rad] wrap(heading of ball -> aim - robot heading)
}; // struct LinePlace

// The place of the robot compared with the line from the ball to the aim.
LinePlace computeLinePlace(const Pose & robot, const Vec2 & ball, const Vec2 & aim);

// Moves a target inside the field and out of every forbidden area.
Vec2 makeReachable(
  const Vec2 & target, const std::vector<Rect> & forbidden, double margin = TARGET_MARGIN);

}  // namespace team
