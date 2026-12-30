/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Modified: 23.12.2026 - stays strictly inside the (new) penalty area; stable incoming-ball point
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: The keeper (no ROS inside): a line keeper. It only moves forwards and backwards along its line,
         0.35 m in front of my goal, facing along the line (no turning towards the ball, no chasing):
           SETUP - once at the start (or after being pushed off the line): drive to the line and turn to
                   face along it
           GUARD - slide along the line to the guard point: between the ball and my goal (on the
                   bisector of the angle from the ball to my posts), or, for a ball rolling towards my
                   goal, where the ball will cross the line
         Being round, the robot stops a ball with its side; it never touches a ball on purpose, so it
         can never push the ball into my goal and never drives into the goal.
*/

#pragma once

#include <string>
#include <vector>

#include "game_view.hpp"
#include "settings.hpp"
#include "striker.hpp"

namespace team
{

class Keeper
{
public:
  explicit Keeper(const Settings & settings);

  // One control step: (v, omega) of my robot.
  RobotVelocity step(const GameView & view);

  // What the keeper is doing, for the log: SETUP or GUARD.
  std::string getStateName() const;

  // true if the safety rules stopped the robot in the last step
  bool wasStopped() const;

private:
  // The guard point on the keeper line: in the way of an incoming ball, else on the bisector.
  Vec2 computeGuardPoint(const GameView & view, const Vec2 & ball_velocity);
  // Smooths the guard point and measures how fast it moves along the line.
  void smoothGuard(const Vec2 & guard);
  // Slides along the keeper line towards the guard point (forwards / backwards only).
  RobotVelocity slideTo(const GameView & view) const;
  // The box the keeper centre must stay in: my penalty area, less the robot radius and KEEPER_BOX_MARGIN.
  Rect computeBox(const GameView & view) const;
  // Stops a motion (forwards or backwards) that would take the keeper further out of its box.
  RobotVelocity keepInBox(const GameView & view, RobotVelocity command, const Rect & box) const;

  Settings settings_;   // the speeds and the ball, tuned at the field
  Striker engine_;      // the striker's movement and safety rules
  bool on_line_;        // true once the keeper stands on its line facing along it
  bool incoming_;       // true while the ball rolls towards my goal
  bool has_guard_;      // false until the first guard point
  Vec2 guard_;          // [m] the smoothed guard point
  double guard_rate_;   // [m/s] how fast the guard point moves along the line (smoothed)
  bool latched_;        // true while the crossing point of an incoming ball is kept
  double latch_y_;      // [m] that crossing point
}; // class Keeper

}  // namespace team
