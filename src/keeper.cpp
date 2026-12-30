/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Modified: 23.12.2026 - stays strictly inside the (new) penalty area; stable incoming-ball point
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: Implementation of the keeper (see keeper.hpp).
*/

#include "keeper.hpp"

#include <algorithm>
#include <cmath>

#include "roles.hpp"

namespace team
{

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: Constructor.
Input: settings - speeds and ball, tuned at the field
Output: none
Additional info: none
*/
Keeper::Keeper(const Settings & settings)
: settings_(settings),
  engine_(settings),
  on_line_(false),
  incoming_(false),
  has_guard_(false),
  guard_rate_(ZERO),
  latched_(false),
  latch_y_(ZERO)
{
}

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: One control step of the keeper.
Input: view - the game as seen in this step
Output: (v, omega) of my robot
Additional info: The guard point is always on the keeper line (computeGuardPoint).
                 SETUP (not on the line yet): farther than KEEPER_NEAR_LINE from the guard point, drive
                 there like the striker (holdPoint, which bends round robots); closer, drive straight
                 onto the line (steerFast, slowing down on arrival) until it is within KEEPER_ON_LINE
                 of it; then turn on the spot to face along the line (+90 or -90 degrees, whichever
                 is closer). The keeper counts as on the line once it is
                 within KEEPER_ON_LINE of the line and faces along it within KEEPER_ALIGN; it only goes
                 back to SETUP if it gets pushed more than KEEPER_LEAVE_LINE off the line.
                 GUARD (on the line): slideTo, forwards / backwards only.
                 The keeper never leaves its box (computeBox: the whole robot inside my penalty area):
                 the guard point is kept in the box and every command goes through keepInBox. Coming
                 from outside (the kick-off), any motion that brings it closer to the box is allowed.
*/
RobotVelocity Keeper::step(const GameView & view)
{
  const std::vector<Rect> forbidden = {view.other_area};
  const Rect box = computeBox(view);
  Vec2 wanted = computeGuardPoint(view, engine_.getBallVelocity());
  wanted.x = std::max(box.x_min, std::min(wanted.x, box.x_max));
  wanted.y = std::max(box.y_min, std::min(wanted.y, box.y_max));
  smoothGuard(wanted);
  const Vec2 guard = guard_;
  const double off_line = std::fabs(view.me.x - guard.x);
  const double facing = (std::sin(view.me.theta) >= ZERO) ? LEFT_SIDE : RIGHT_SIDE;
  const double align_error = std::fabs(wrapAngle(facing * PI / TWO - view.me.theta));
  RobotVelocity command;

  // on the line, facing along it: stay on it until pushed clearly off
  if (on_line_)
  {
    on_line_ = off_line < KEEPER_LEAVE_LINE;
  }
  else
  {
    on_line_ = off_line < KEEPER_ON_LINE && align_error < KEEPER_ALIGN;
  } // if-else

  // slide along the line, or get onto it: from far away like the striker, close by straight onto the line
  const double distance = computeDistance(getPosition(view.me), guard);
  if (on_line_)
  {
    command = engine_.driveSafely(view, slideTo(view), forbidden);
  }
  else if (distance > KEEPER_NEAR_LINE)
  {
    command = engine_.holdPoint(view, guard, forbidden);
  }
  else if (off_line > KEEPER_ON_LINE)
  {
    command = engine_.driveSafely(view,
      steerFast(view.me, guard, computeArrivalSpeed(distance, settings_.approach_speed), settings_.turn_speed),
      forbidden);
  }
  else
  {
    RobotVelocity turn;
    turn.v = ZERO;
    turn.omega = std::max(-settings_.turn_speed,
      std::min(ANGULAR_GAIN * wrapAngle(facing * PI / TWO - view.me.theta), settings_.turn_speed));
    command = engine_.driveSafely(view, turn, forbidden);
  } // if-else

  return keepInBox(view, command, box);
}

/*
Date: 23.12.2026
Summary: The box the keeper centre must stay in.
Input: view - the game
Output: my penalty area (view.own_area, only from config/field.yaml), shrunk by the robot radius
        and KEEPER_BOX_MARGIN on the sides and the front, and starting KEEPER_BOX_BACK in front of my goal
        line: the whole robot stays inside the area lines
Additional info: With the new areas (0.495 m deep, 1.76 m to each side) and the 0.18 m robot: x from 0.20 to
                 0.295 m in front of my goal line, y within 1.56 m of the middle. An area too small for the
                 robot gives a box of the keeper line only.
*/
Rect Keeper::computeBox(const GameView & view) const
{
  const double inset = ROBOT_RADIUS + KEEPER_BOX_MARGIN;
  const double front = (view.attack_sign > ZERO) ? view.own_area.x_max : view.own_area.x_min;
  const double near = view.own_goal.x + view.attack_sign * KEEPER_BOX_BACK;
  double far = front - view.attack_sign * inset;
  if (view.attack_sign * (far - near) < ZERO)
  {
    far = view.own_goal.x + view.attack_sign * settings_.keeper_line;
  } // if
  Rect box;
  box.x_min = std::min(near, far);
  box.x_max = std::max(near, far);
  box.y_min = std::min(view.own_area.y_min + inset, ZERO);
  box.y_max = std::max(view.own_area.y_max - inset, ZERO);
  return box;
}

/*
Date: 23.12.2026
Summary: Keeps the keeper in its box.
Input: view - the game; command - (v, omega); box - computeBox
Output: the command, with v = 0 if the motion would take the robot further out of the box
Additional info: The point LOOK_AHEAD + |v| STOPPING_TIME ahead of the robot in the direction it drives
                 (behind it when v < 0) is compared with the robot centre: driving further out of the box
                 is stopped, driving back in is allowed. Turning is never stopped.
*/
RobotVelocity Keeper::keepInBox(const GameView & view, RobotVelocity command, const Rect & box) const
{
  if (std::fabs(command.v) < 1e-6)
  {
    return command;
  } // if
  const double direction = (command.v > ZERO) ? ONE : -ONE;
  const double look = LOOK_AHEAD + std::fabs(command.v) * STOPPING_TIME;
  Vec2 ahead;
  ahead.x = view.me.x + direction * look * std::cos(view.me.theta);
  ahead.y = view.me.y + direction * look * std::sin(view.me.theta);
  const auto outside = [&box](const Vec2 & point) {
      const double dx = std::max(box.x_min - point.x, std::max(ZERO, point.x - box.x_max));
      const double dy = std::max(box.y_min - point.y, std::max(ZERO, point.y - box.y_max));
      return std::hypot(dx, dy);
    };
  const double out_ahead = outside(ahead);
  if (out_ahead > 1e-4 && out_ahead > outside(getPosition(view.me)))
  {
    command.v = ZERO;
  } // if
  return command;
}

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: Slides along the keeper line towards the (smoothed) guard point.
Input: view - the game
Output: (v, omega)
Additional info: The robot faces along the line, +90 or -90 degrees, whichever is closer, and only drives
                 forwards or backwards:
                   along = s (guard.y - y),  s = +1 facing +y, -1 facing -y
                   v = s guard_rate + sign(along) min(KEEPER_SLIDE_GAIN |along|,
                                                      sqrt(2 KEEPER_SLIDE_BRAKE |along|))
                 at most the approach speed. The first part follows a moving guard point at its own
                 speed, so the keeper glides along with the ball instead of stopping and starting
                 again; the second part closes the distance and brakes smoothly on arrival. A guard
                 point that stands still and is closer than KEEPER_SLIDE_TOLERANCE: v = 0.
                 A ball behind the keeper (between the keeper and my goal: more than -KEEPER_BALL_FRONT
                 behind its centre), less than KEEPER_BALL_CLEARANCE ahead in the direction of the slide,
                 stops the slide: driving into it could knock it into my goal. A ball beside the keeper
                 does not stop it: the side of the robot pushes it along the line, not goalwards.
                 omega only keeps the heading along the line, with a small correction back onto the
                 line if the robot has drifted off it:
                   heading wanted = h0 - s d KEEPER_LINE_GAIN (guard.x - x),  limited to KEEPER_LINE_TURN,
                   d = v / KEEPER_TURN_FADE limited to [-1, 1] (fades out when v is about 0, so the
                   heading does not jump when v changes sign);  omega = 3 (heading wanted - heading)
*/
RobotVelocity Keeper::slideTo(const GameView & view) const
{
  const double facing = (std::sin(view.me.theta) >= ZERO) ? LEFT_SIDE : RIGHT_SIDE;
  const double line_heading = facing * PI / TWO;
  const double along = facing * (guard_.y - view.me.y);
  const double follow = facing * guard_rate_;
  const double distance = std::fabs(along);
  const double close_in = std::min(KEEPER_SLIDE_GAIN * distance, std::sqrt(TWO * KEEPER_SLIDE_BRAKE * distance));
  const double side = (along >= ZERO) ? LEFT_SIDE : RIGHT_SIDE;
  double speed = std::max(-settings_.approach_speed, std::min(follow + side * close_in, settings_.approach_speed));
  const bool guard_still = std::fabs(guard_rate_) * KEEPER_RATE_TAU < KEEPER_SLIDE_TOLERANCE;
  if (distance < KEEPER_SLIDE_TOLERANCE && guard_still)
  {
    speed = ZERO;
  } // if
  const double direction = (speed >= ZERO) ? LEFT_SIDE : RIGHT_SIDE;

  // a ball beside or behind the keeper (towards my goal) is never driven into: that would knock it in
  const double ball_ahead_along = facing * direction * (view.ball.y - view.me.y);
  const double ball_in_front = view.attack_sign * (view.ball.x - view.me.x);
  const bool ball_in_the_way = ball_ahead_along > ZERO && ball_ahead_along < KEEPER_BALL_CLEARANCE &&
    std::fabs(view.ball.x - view.me.x) < ROBOT_RADIUS + BALL_RADIUS && ball_in_front < KEEPER_BALL_FRONT;
  if (ball_in_the_way)
  {
    speed = ZERO;
  } // if

  const double correction = std::max(-KEEPER_LINE_TURN,
    std::min(KEEPER_LINE_GAIN * (guard_.x - view.me.x), KEEPER_LINE_TURN));
  const double fade = std::max(-ONE, std::min(speed / KEEPER_TURN_FADE, ONE));
  const double wanted = line_heading - facing * fade * correction;
  RobotVelocity command;

  command.v = speed;
  command.omega = std::max(-settings_.turn_speed,
    std::min(ANGULAR_GAIN * wrapAngle(wanted - view.me.theta), settings_.turn_speed));
  return command;
}

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: Smooths the guard point and measures how fast it moves along the line.
Input: guard - the guard point of this step [m]
Output: none (guard_ and guard_rate_)
Additional info: First order low-pass filters (gain = T / (tau + T), T = CONTROL_PERIOD):
                   guard_ += gain_guard (guard - guard_)            tau = KEEPER_GUARD_TAU
                   guard_rate_ += gain_rate (dy / T - guard_rate_)  tau = KEEPER_RATE_TAU
                 dy: how far the smoothed guard point moved along the line in this step. The first
                 guard point is taken as it is.
*/
void Keeper::smoothGuard(const Vec2 & guard)
{
  if (!has_guard_)
  {
    guard_ = guard;
    guard_rate_ = ZERO;
    has_guard_ = true;
  }
  else
  {
    const double guard_gain = CONTROL_PERIOD / (KEEPER_GUARD_TAU + CONTROL_PERIOD);
    const double rate_gain = CONTROL_PERIOD / (KEEPER_RATE_TAU + CONTROL_PERIOD);
    const double last_y = guard_.y;
    guard_.x = guard.x;
    guard_.y += guard_gain * (guard.y - guard_.y);
    guard_rate_ += rate_gain * ((guard_.y - last_y) / CONTROL_PERIOD - guard_rate_);
  } // if-else
}

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: Where the keeper guards.
Input: view - the game; ball_velocity - measured velocity of the ball [m/s]
Output: the guard point [m] on the keeper line
Additional info: A ball at rest or rolling away: computeKeeperGuard (on the bisector of the angle from
                 the ball to my posts). A ball rolling towards my goal faster than KEEPER_INCOMING_SPEED
                 (until it is slower than KEEPER_INCOMING_OFF): where its straight path meets the
                 keeper line,
                   y = ball.y + v_y t,  t = (line x - ball.x) / v_x,
                 so the keeper stands in the way of the ball - but only if that crossing is on target
                 (within KEEPER_WIDE_MARGIN of a post): a ball that will miss is not chased, which caused
                 a lunge to the side and back for balls from the wings. Once an incoming ball is closer
                 than KEEPER_LATCH_DISTANCE to the line its crossing point is kept until it stops coming
                 (the direction of a close ball is noisy). Always between -KEEPER_MAX_Y and +KEEPER_MAX_Y
                 (the robot then still covers the posts with its radius). The guard point never moves
                 forwards out of the line (that took the keeper out of the new, 0.495 m deep area); a
                 ball behind the keeper is not driven into (slideTo).
*/
Vec2 Keeper::computeGuardPoint(const GameView & view, const Vec2 & ball_velocity)
{
  Vec2 guard = computeKeeperGuard(view, settings_.keeper_line);
  const double towards_goal = -view.attack_sign * ball_velocity.x;
  const double ball_to_line = view.attack_sign * (view.ball.x - guard.x);   // > 0: the ball is in front of the line

  // where the ball would cross the keeper line going straight on, and whether that is on target
  bool on_target = false;
  double cross_y = guard.y;
  if (towards_goal > 1e-3 && ball_to_line > ZERO)
  {
    const double time = (guard.x - view.ball.x) / ball_velocity.x;
    cross_y = view.ball.y + ball_velocity.y * time;
    on_target = std::fabs(cross_y - view.own_goal.y) < GOAL_HALF_WIDTH + KEEPER_WIDE_MARGIN;
  } // if

  // incoming: rolling at my goal and on target (hysteresis on the speed)
  const double threshold = incoming_ ? KEEPER_INCOMING_OFF : KEEPER_INCOMING_SPEED;
  incoming_ = towards_goal > threshold && (on_target || latched_) && ball_to_line > -BALL_RADIUS;

  // close to the line the crossing point is kept: the last moment is not the time to change one's mind
  if (!incoming_)
  {
    latched_ = false;
  }
  else if (!latched_ && ball_to_line < KEEPER_LATCH_DISTANCE)
  {
    latched_ = true;
    latch_y_ = cross_y;
  } // if-else if

  // stand in the way of the incoming ball
  if (incoming_)
  {
    guard.y = latched_ ? latch_y_ : cross_y;
  } // if

  guard.y = std::max(-KEEPER_MAX_Y, std::min(guard.y, KEEPER_MAX_Y));
  return guard;
}

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: What the keeper is doing.
Input: none
Output: GUARD on the line, SETUP while getting onto it
Additional info: none
*/
std::string Keeper::getStateName() const
{
  return on_line_ ? NAME_GUARD : NAME_SETUP;
}

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: Whether the safety rules stopped the robot in the last step.
Input: none
Output: true if they did
Additional info: none
*/
bool Keeper::wasStopped() const
{
  return engine_.wasStopped();
}

}  // namespace team
