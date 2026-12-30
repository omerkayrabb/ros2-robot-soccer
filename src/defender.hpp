/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Modified: 22.12.2026 - defender strategy rewritten (post / intercept / block / clear, no attacking)
Modified: 23.12.2026 - new goal (2.8 m) and penalty area (0.495 x 3.52 m); no backing into an area;
          goes towards the ball (short lead) instead of a far prediction; short moves backwards
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: The defender (no ROS inside), built on the striker's movement and safety rules. It never
         attacks: the striker is the only attacker. It only reacts to a ball in my half:
           POST      - the ball is in their half: stand at the defender's post, about 1.5 m in front of
                       my goal, shifted a little towards the side of the ball, facing the ball
           INTERCEPT - the ball is in my half and rolling towards my side: go towards the ball, goal-side
                       of where it will be in 0.4 s, facing it (no long prediction: it jumped around and
                       turned the robot back and forth)
           BLOCK     - the ball is in my half and (nearly) still, or rolling away from my goal: stand
                       between the ball and my goal on the line ball -> my goal, close to the ball
           COVER     - a team-mate (the striker coming back) is on the ball: do not touch it, stand
                       DEFENDER_COVER_GAP behind the ball towards my goal, away from that team-mate
           CLEAR     - (SHOT while the way to their goal is open: the clear is then a full-speed shot at
                       their goal and the ball rolls on towards it)
                       the defender stands between the ball and my goal, close to it, no team-mate is on
                       the ball and the ball is not against a wall: push the ball out of my half,
                       towards the wing on its side, until it is a little inside their half; then POST
           BACK      - no progress for a while: drive backwards and turn, then try again
         The defender stays out of both penalty areas and never goes more than DEFENDER_PRESS_DEPTH
         into the half of the other team (a forbidden area just beyond the halfway line).
*/

#pragma once

#include <string>
#include <vector>

#include "game_view.hpp"
#include "settings.hpp"
#include "striker.hpp"

namespace team
{

// what the defender is doing
enum class DefenderMode { POST, INTERCEPT, BLOCK, COVER, CLEAR };

class Defender
{
public:
  explicit Defender(const Settings & settings);

  // One control step: (v, omega) of my robot.
  RobotVelocity step(const GameView & view);

  // What the defender is doing, for the log: POST, INTERCEPT, BLOCK, COVER, CLEAR, SHOT or BACK.
  std::string getStateName() const;

  // true if the safety rules stopped the robot in the last step
  bool wasStopped() const;

private:
  // The areas the defender must not enter: both penalty areas and their half beyond the press limit.
  std::vector<Rect> makeForbidden(const GameView & view) const;
  // The post: in front of my goal, a little towards the side of the ball.
  Vec2 computePost(const GameView & view) const;
  // Towards a rolling ball: goal-side of where it will be in DEFENDER_LEAD_TIME.
  Vec2 computeChasePoint(const GameView & view, const Vec2 & velocity) const;
  // The blocking point: between the ball and my goal, close to the ball.
  Vec2 computeBlockPoint(const GameView & view) const;
  // Where a clear sends the ball: into their half, towards the wing on the side of the ball.
  Vec2 computeClearAim(const GameView & view) const;
  // The most open aim on their goal (centre or SCORE_AIM_Y to a side) and the room of its ball path [m].
  double findOpenShot(const GameView & view, Vec2 & aim) const;
  // Keeps a target in my half (up to the press limit), out of my area and inside the field.
  Vec2 makeAllowed(const GameView & view, const Vec2 & point) const;
  // true if a team-mate outside my area (not the keeper) is on the ball: near it or closer than my robot
  bool isTeammateOnBall(const GameView & view) const;
  // The cover point: behind the ball towards my goal, away from the team-mates on the ball.
  Vec2 computeCoverPoint(const GameView & view) const;
  // true if my robot stands between the ball and my goal, close to the ball
  bool isGoalSideOfBall(const GameView & view) const;
  // Drives to a point and, once there, faces the ball (through the striker's safety rules).
  RobotVelocity goTo(const GameView & view, const Vec2 & point, const std::vector<Rect> & forbidden);
  // Smooths the target point (camera noise), but follows a big jump at once.
  Vec2 smoothTarget(const Vec2 & target);
  // Remembers where the team-mates were, to tell an idle one from one that plays.
  void rememberTeammates(const GameView & view);
  // true if the team-mate at this position has moved in the last DEFENDER_MATE_IDLE_TIME.
  bool isTeammateActive(const Vec2 & mate) const;

  Settings settings_;     // the speeds and the ball, tuned at the field
  Striker engine_;        // the striker's movement and safety rules
  DefenderMode mode_;     // what the defender is doing
  bool active_;           // true while the ball counts as being in my half (with hysteresis)
  bool arrived_;          // true while the defender stands at its target (with hysteresis)
  bool shooting_;         // true while a clear is a shot at their goal (the way is open)
  Vec2 shot_aim_;         // [m] the aim of that shot
  std::vector<std::vector<Vec2>> mate_history_;   // the team-mates of the last DEFENDER_MATE_IDLE_TIME, oldest first
  bool has_target_;       // false until the first target
  Vec2 target_;           // [m] the smoothed target point
}; // class Defender

}  // namespace team
