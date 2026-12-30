/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: The three roles (no ROS inside). Every 20 ms the role decides what the robot does:
           A keeper   - guards the goal line, clears the ball out of my penalty area
           B striker  - plays the ball in the half of the other team, waits otherwise
           C defender - plays the ball in my half, guards the way to my goal otherwise
         Playing the ball = the BallPusher, aimed at the goal of the other team.
         The roles share the field by zones, so no messages between the robots are needed.
*/

#pragma once

#include <string>
#include <vector>

#include "ball_pusher.hpp"
#include "game_view.hpp"
#include "defender.hpp"
#include "keeper.hpp"
#include "striker.hpp"
#include "geometry.hpp"
#include "motion.hpp"
#include "settings.hpp"
#include "velocity_kinematics.hpp"

namespace team
{



enum class Role { KEEPER, STRIKER, DEFENDER };

class Player
{
public:
  Player(Role role, const Settings & settings);

  // One control step: (v, omega) of my robot.
  RobotVelocity step(const GameView & view);

  // What the robot is doing, for the log.
  std::string getStateName() const;

  // true if the last step was stopped by the safety rules
  bool wasStopped() const;
  // A note for the log about the aim of the striker (empty for the other roles).
  std::string getAimNote() const;

private:
  RobotVelocity stepStriker(const GameView & view);
  // Drive to a point and, once there, turn to face the ball.
  RobotVelocity holdAt(const GameView & view, const Vec2 & point, const std::vector<Rect> & forbidden);
  // The safety rules, with a turn away from a robot in the way kept up for ESCAPE_TIME.
  bool applyRules(
    const GameView & view, const std::vector<Rect> & forbidden, bool allow_escape, RobotVelocity & command);
  // Plays the ball towards the goal of the other team (or waits for it if my robots may not touch it).
  RobotVelocity playBall(const GameView & view, const std::vector<Rect> & forbidden);
  // Chooses where the ball goes next (shot or dribble), how fast it is pushed and how far
  // beyond the ball the robot steers.
  Vec2 chooseAim(const GameView & view, double & push_speed, double & push_aim_distance);
  // Finds the aim point on the goal mouth of the other team whose ball path has the most room.
  Vec2 findOpenAim(const GameView & view) const;
  // true if a shot from where the ball lies can be played and reaches the goal
  bool canShoot(const GameView & view, const Vec2 & aim) const;
  // Finds an aim on the goal mouth that can be shot now (open, in range, reachable); false if none.
  bool findShootableAim(const GameView & view, Vec2 & aim) const;
  // true if a shot from in front of their area can reach the goal with the measured ball_roll
  bool canShootFromFront() const;
  // Chooses the dribble direction around opponents, towards a base target.
  Vec2 chooseDribbleTarget(const GameView & view, const Vec2 & base_target);
  // The way out for a ball next to a wall; sets blocked_ if there is none.
  Vec2 chooseEscapeTarget(const GameView & view, const Vec2 & base_target);

  Role role_;             // A, B or C
  Striker striker_;       // the striker (role B)
  Keeper keeper_;         // the keeper (role A), built on the striker's movement
  Defender defender_;     // the defender (role C), built on the striker's movement
  Settings settings_;     // the speeds and the ball, tuned at the field
  BallPusher pusher_;     // APPROACH -> ALIGN -> PUSH
  bool playing_;          // true while the role plays the ball, false while it holds a point
  bool blocked_;          // true if the ball cannot be played from where it lies
  double stall_time_;     // [s] how long the safety rules have stopped the push
  double escape_time_;    // [s] how much longer the robot keeps turning away from a robot in its way
  double escape_turn_;    // [rad/s] the turning rate of that escape
  bool stopped_;          // true if the safety rules stopped the robot in the last step
  bool guard_stopped_;    // true if the collision guard cut the speed in the last step
  int stage_;             // STAGE_DRIBBLE, STAGE_SHOT or STAGE_CLEAR: where the ball is played now
  Vec2 shot_aim_;         // the aim point of the shot that has started [m]
  double spot_side_;      // the side (+1 / -1) of the wide shooting spot, 0 before the first choice
  int dribble_index_;     // the dribble direction taken last time (NO_INDEX: none)
}; // class Player

// true if the ball is in my half
bool isBallInOwnHalf(const GameView & view);

// Room of a ball path: the smallest gap between the path from the ball to the aim and another robot.
double computePathRoom(const Vec2 & ball, const Vec2 & aim, const std::vector<Vec2> & others);

// How far the ball rolls alone when it is shot from where it lies to the aim: from the point where the robot
// has to stop in front of their area. Negative if the robot has to stop before it touches the ball.
double computeFreeRoll(const GameView & view, const Vec2 & aim, double shoot_speed);

// true if the robot can stand behind the ball (Pa in the field, outside both areas) to push it to the aim
bool canStandBehindBall(const GameView & view, const Vec2 & aim);

// Where the keeper guards: on its line, on the bisector of the angle from the ball to my two posts.
Vec2 computeKeeperGuard(const GameView & view, double line_offset);



// The follow-up spot in front of their area, on the far side from the ball.
Vec2 computeFollowUpSpot(const GameView & view);

// true if the ball is close to their goal (closer than FOLLOW_UP_ZONE to their goal line), outside their area
bool isBallInFollowUpZone(const GameView & view);

// true if a team-mate is closer to the ball than my robot by more than FOLLOW_UP_MARGIN
bool isTeammateClearlyCloser(const GameView & view);

// true if my robot is closer to the ball than every team-mate by more than FOLLOW_UP_MARGIN
bool amIClearlyCloser(const GameView & view);

// true if a team-mate is closer than tolerance to the point
bool isTeammateNear(const GameView & view, const Vec2 & point, double tolerance);

}  // namespace team
