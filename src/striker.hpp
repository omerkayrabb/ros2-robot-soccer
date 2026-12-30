/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: The striker (no ROS inside). A simple, fast player that is always moving:
           BEHIND  - get behind the ball on the line ball -> aim: go round the ball on a circle,
                     always on the same side, aiming at where the rolling ball will be, then join
                     the line at a shallow angle so it arrives already facing the aim
           DRIBBLE - push the ball towards the aim, touching it softly
           SHOT    - lined up and a shot can score: push the ball at the top speed, straight at the
                     goal, until the robot has to stop in front of their area; the ball rolls on
           WAIT    - the ball is in a penalty area the striker may not enter: wait just outside,
                     facing the ball
           BACK    - no progress for a while (ball against a wall, robot stuck): drive backwards and
                     turn, then try again
         The aim is the goal of the other team; for a ball at a wall or in a corner, where the robot
         cannot stand behind it, the aim is turned towards the middle of the field.
*/

#pragma once

#include <string>
#include <vector>

#include "game_view.hpp"
#include "geometry.hpp"
#include "motion.hpp"
#include "settings.hpp"
#include "velocity_kinematics.hpp"

namespace team
{

// what the striker is doing
enum class StrikerMode { BEHIND, DRIBBLE, SHOT, WAIT, BACK };

class Striker
{
public:
  explicit Striker(const Settings & settings);

  // One control step: (v, omega) of my robot.
  RobotVelocity step(const GameView & view);

  // What the striker is doing, for the log (the bridge allows the shot speed only in SHOT).
  std::string getStateName() const;

  // true if the safety rules stopped the robot in the last step
  bool wasStopped() const;
  // A note for the log about the aim (cutback or open corner, while a tactic is in use).
  std::string getAimNote() const;

  // The striker's movement for the keeper and the defender:
  // move the ball to an aim (get behind it, then push it), no shots or tactics.
  RobotVelocity carryBall(
    const GameView & view, const Vec2 & aim, double speed, const std::vector<Rect> & forbidden, bool along_wall);
  // drive to a point and wait there facing the ball
  RobotVelocity holdPoint(const GameView & view, const Vec2 & point, const std::vector<Rect> & forbidden);
  // apply the striker's safety rules to a command of another role (no ball handling)
  RobotVelocity driveSafely(const GameView & view, RobotVelocity command, const std::vector<Rect> & forbidden);
  // true while backing off after getting stuck
  bool isBackingOff() const;
  // the measured (filtered) velocity of the ball [m/s]
  Vec2 getBallVelocity() const;

private:
  // Plays the ball: get behind it, dribble and shoot.
  RobotVelocity playBall(const GameView & view, const std::vector<Rect> & forbidden);
  // The aim of a shot that can score from here (can_score false if none).
  Vec2 findScoringAim(const GameView & view, const Vec2 & base_aim, bool & can_score);
  // Tactic (switch keeper_aim): the goalkeeper of the other team, the opponent closest to their goal.
  Vec2 findKeeper(const GameView & view, bool & found) const;
  // Tactic (switch cutback): the cutback point in front of their area, for a ball in the corner beside it.
  Vec2 computeCutbackPoint(const GameView & view, bool & in_corner) const;
  // Measures the velocity of the ball from its positions (low-pass filtered).
  void trackBall(const GameView & view);
  // Where the ball will be when my robot gets there (the ball keeps rolling).
  Vec2 predictBall(const GameView & view) const;
  // Where the ball should go: their goal, turned towards the middle if the robot cannot stand behind the ball.
  Vec2 computeAim(const GameView & view, bool & turned) const;
  // Drive to the point behind the ball (BEHIND).
  RobotVelocity getBehindBall(const GameView & view, const Vec2 & aim, const std::vector<Rect> & forbidden);
  // Push the ball towards the aim (DRIBBLE / SHOT).
  RobotVelocity pushBall(const GameView & view, const Vec2 & aim, double speed, bool along_wall) const;
  // Wait at a point, facing the ball (WAIT).
  RobotVelocity waitAt(const GameView & view, const Vec2 & point, const std::vector<Rect> & forbidden) const;
  // The safety rules, with a turn away from a robot in the way that is kept up for a while.
  RobotVelocity applyRules(const GameView & view, const std::vector<Rect> & forbidden, RobotVelocity command);
  // Watches whether the robot gets anywhere; starts BACK when it does not.
  void watchProgress(const GameView & view, const RobotVelocity & command);

  Settings settings_;        // the speeds and the ball, tuned at the field
  StrikerMode mode_;         // what the striker is doing
  bool shooting_;            // true while the push is a shot
  bool stopped_;             // true if the safety rules stopped the robot in the last step
  Vec2 progress_point_;      // where the robot was when something last moved [m]
  Vec2 progress_ball_;       // where the ball was then [m]
  double progress_time_;     // [s] time since then
  double back_time_;         // [s] how much longer the robot backs off
  Vec2 ball_last_;           // the ball in the last step [m]
  Vec2 ball_velocity_;       // [m/s] the filtered velocity of the ball
  bool ball_seen_;           // true once ball_last_ holds a position
  double side_;              // LEFT_SIDE or RIGHT_SIDE: the side the robot goes round the ball (0 = not chosen)
  double run_time_;          // [s] time since the player started
  bool cutback_;             // true while the ball is pulled back out of the corner (tactic cutback)
  bool open_corner_;         // true while the aim is the corner away from their keeper (tactic keeper_aim)
  Vec2 shot_aim_;            // the aim of the shot that has started [m]
  double escape_time_;       // [s] how much longer the robot turns away from a robot in its way
  double escape_turn_;       // [rad/s] the turning rate of that escape
}; // class Striker

// Drives towards a point as fast as allowed: turns at up to max_turn and drives at max_speed cos(e)
// (no forward speed while the point is more than 90 degrees to the side).
RobotVelocity steerFast(const Pose & robot, const Vec2 & target, double max_speed, double max_turn);

// Like steerFast, but towards the direction of the potential function, so it bends round other robots.
RobotVelocity steerAround(
  const Pose & robot, const Vec2 & target, const std::vector<Vec2> & others, double max_speed, double max_turn);

// true if the ball is in a penalty area or past their goal line, where the striker may not play it
bool isBallOutOfPlay(const GameView & view, bool penalty_rule);

}  // namespace team
