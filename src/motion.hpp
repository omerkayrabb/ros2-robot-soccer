/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: The motion rules every role uses (no ROS inside):
           driveToPoint     - drives to a point around the other robots, with one of two planners:
                                the dynamic window approach (DWA): tries many (v, omega) pairs the
                                robot can reach in the next step, predicts each arc for a short
                                time and takes the best one (fast, plans with the robot limits);
                                the artificial potential function of chapter 5 (U = gamma^k / beta)
           steerToPoint     - drives at a fixed speed and only steers (used while pushing the ball)
           routeAroundAreas - go around a penalty area through its nearer corner (a small
                              roadmap, chapter 5) instead of driving into it
           turnToHeading    - turn on the spot
           applySafetyRules - stop moving forward when a robot is right in front (rule 2) or the
                              robot is about to enter a forbidden penalty area (rules 4 and 5)
*/

#pragma once

#include <vector>

#include "geometry.hpp"
#include "settings.hpp"
#include "velocity_kinematics.hpp"

namespace team
{

// Drives to a target around the other robots with the planner chosen in the settings.
RobotVelocity driveToPoint(
  const Pose & robot, const RobotVelocity & current, const Vec2 & target, double max_speed,
  const Settings & settings, const std::vector<Vec2> & others, const std::vector<Rect> & forbidden);

// The dynamic window approach: the best reachable (v, omega) towards the target.
RobotVelocity planDynamicWindow(
  const Pose & robot, const RobotVelocity & current, const Vec2 & target, double max_speed,
  double max_turn, const std::vector<Vec2> & others, const std::vector<Rect> & forbidden);

// Gradient of the potential function of chapter 5, followed with the rule of the third project.
RobotVelocity followPotentialField(
  const Pose & robot, const Vec2 & target, double max_speed, double max_turn, const std::vector<Vec2> & others);

// Drives at the given speed and turns towards the target (no planning, no slowing down).
RobotVelocity steerToPoint(const Pose & robot, const Vec2 & target, double speed, double max_turn);

// The highest speed from which the robot still stops at a point this far away [m/s].
double computeArrivalSpeed(double distance, double max_speed);

// The first point to drive to so that the way does not cross a forbidden area.
Vec2 routeAroundAreas(const Vec2 & position, const Vec2 & target, const std::vector<Rect> & forbidden);

// Turns on the spot towards a heading.
RobotVelocity turnToHeading(const Pose & robot, double heading, double max_turn);

// true if another robot is in the zone of rule 2 in front of my robot; side = its sideways position [m].
bool findRobotAhead(const Pose & robot, const std::vector<Vec2> & others, double & side);

// Turning on the spot away from a robot whose sideways position in my robot frame is side [m].
RobotVelocity turnAwayFrom(double side, double max_turn);

// Rules 2, 4 and 5: sets the forward speed to zero if needed; true if it did.
// Rule 2, strictly: cuts v so that the predicted motion never comes closer than COLLISION_CLEARANCE to
// another robot (forwards and backwards). With sidestep, a blocked robot first tries to bend round the
// other robot on an arc that stays out of the forbidden areas. True if it changed the command.
bool guardAgainstCollisions(const Pose & robot, const std::vector<Vec2> & others, RobotVelocity & command,
                            bool sidestep = false, const std::vector<Rect> & forbidden = {});

bool applySafetyRules(
  const Pose & robot, const std::vector<Vec2> & others, const std::vector<Rect> & forbidden,
  RobotVelocity & command);

}  // namespace team
