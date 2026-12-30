/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Modified: 22.12.2026 - defender strategy rewritten (post / intercept / block / clear, no attacking)
Modified: 23.12.2026 - new goal (2.8 m) and penalty area (0.495 x 3.52 m); no backing into an area;
          goes towards the ball (short lead) instead of a far prediction; short moves backwards
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: Implementation of the defender (see defender.hpp).
*/

#include "defender.hpp"

#include <algorithm>
#include <cmath>

#include "ball_pusher.hpp"
#include "motion.hpp"
#include "roles.hpp"

namespace team
{

namespace
{
/*
Date: 23.12.2026
Summary: Stops a backward motion into a forbidden area.
Input: robot - my pose; command - (v, omega); forbidden - areas the robot must not enter
Output: the command, with v = 0 if it drives backwards into a forbidden area
Additional info: The safety rules only look ahead of the robot. Backing off after getting stuck (BACK)
                 could take the defender into my penalty area while the keeper is in it (rule 5). The
                 point REVERSE_CHECK behind the centre is compared with the centre, with the margin
                 AREA_MARGIN of the safety rules: driving backwards out of an area is still allowed.
*/
RobotVelocity stopReverseIntoAreas(const Pose & robot, RobotVelocity command, const std::vector<Rect> & forbidden)
{
  if (command.v >= ZERO)
  {
    return command;
  } // if
  const Vec2 position = getPosition(robot);
  Vec2 behind;
  behind.x = robot.x - REVERSE_CHECK * std::cos(robot.theta);
  behind.y = robot.y - REVERSE_CHECK * std::sin(robot.theta);
  for (const Rect & area : forbidden)
  {
    const double depth_behind = computeDepthInRect(behind, area, AREA_MARGIN);
    if (depth_behind > ZERO && depth_behind > computeDepthInRect(position, area, AREA_MARGIN))
    {
      command.v = ZERO;
    } // if
  } // for
  return command;
}
}  // namespace

/*
Date: 22.12.2026
Summary: Constructor.
Input: settings - speeds and ball, tuned at the field
Output: none
Additional info: The defender starts at its post.
*/
Defender::Defender(const Settings & settings)
: settings_(settings),
  engine_(settings),
  mode_(DefenderMode::POST),
  active_(false),
  arrived_(false),
  shooting_(false),
  shot_aim_(),
  has_target_(false)
{
}

/*
Date: 22.12.2026
Summary: One control step of the defender.
Input: view - the game as seen in this step
Output: (v, omega) of my robot
Additional info: depth = how far the ball is into their half (negative in my half). The defender becomes
                 active when depth < DEFENDER_ENTER_DEPTH and stays active until depth >
                 DEFENDER_LEAVE_DEPTH (hysteresis, so it does not switch at the halfway line).
                 Inactive: POST. Active:
                   - a ball in my penalty area is the keeper's: BLOCK in front of the area (never played)
                   - COVER if a team-mate (the striker) is on the ball: no two robots of my team on it
                   - CLEAR if the robot is goal-side of the ball, close to it, and the ball is not rolling
                     hard at my goal (closer than DEFENDER_TACKLE_RANGE it is played anyway: a dribble at my
                     goal is tackled, not waited for); not in a scrum at a wall (an opponent at a ball
                     against a wall: only blocked there, a free ball at a wall is played); a clear
                     that has started goes on until the ball leaves my half, gets to a wall or the striker
                     takes over
                   - INTERCEPT a ball rolling towards my goal: towards the ball, goal-side of where it will
                     be in DEFENDER_LEAD_TIME (computeChasePoint), BLOCK otherwise
*/
RobotVelocity Defender::step(const GameView & view)
{
  const std::vector<Rect> forbidden = makeForbidden(view);
  rememberTeammates(view);
  const double depth = view.attack_sign * (view.ball.x - HALFWAY_X);
  const Vec2 velocity = engine_.getBallVelocity();   // filtered in the last step of the engine
  const double speed = std::hypot(velocity.x, velocity.y);
  const Vec2 to_goal = computeUnitVector(view.ball, view.own_goal);
  const double incoming = velocity.x * to_goal.x + velocity.y * to_goal.y;   // [m/s] towards my goal
  const bool keeper_ball = isInsideRect(view.ball, view.own_area, ZERO);
  const bool striker_ball = isTeammateOnBall(view);
  bool opponent_at_ball = false;
  for (const Vec2 & opponent : view.opponents)
  {
    opponent_at_ball = opponent_at_ball || computeDistance(opponent, view.ball) < DEFENDER_SCRUM_RANGE;
  } // for
  // a scrum at a wall is not joined; a free ball at a wall is played
  const bool wall_ball = opponent_at_ball &&
    computeDistance(clampToField(view.ball, DEFENDER_WALL_BALL), view.ball) > 1e-3;
  const bool close = computeDistance(getPosition(view.me), view.ball) < DEFENDER_TACKLE_RANGE;
  RobotVelocity command;

  // in my half or not (hysteresis)
  if (active_ && depth > DEFENDER_LEAVE_DEPTH)
  {
    active_ = false;
  }
  else if (!active_ && depth < DEFENDER_ENTER_DEPTH)
  {
    active_ = true;
  } // if-else if

  // choose the mode
  if (!active_)
  {
    mode_ = DefenderMode::POST;
  }
  else if (keeper_ball)
  {
    mode_ = DefenderMode::BLOCK;
  }
  else if (striker_ball)
  {
    mode_ = DefenderMode::COVER;
  }
  else if (mode_ == DefenderMode::CLEAR && !wall_ball)
  {
    mode_ = DefenderMode::CLEAR;
  }
  else if (isGoalSideOfBall(view) && (incoming < DEFENDER_CLEAR_SPEED || close) && !wall_ball)
  {
    mode_ = DefenderMode::CLEAR;
  }
  else if (speed > DEFENDER_PATH_SPEED && incoming > DEFENDER_INCOMING_SPEED)
  {
    mode_ = DefenderMode::INTERCEPT;
  }
  else
  {
    mode_ = DefenderMode::BLOCK;
  } // if-else

  // act
  if (mode_ != DefenderMode::CLEAR)
  {
    shooting_ = false;
  } // if
  if (mode_ == DefenderMode::CLEAR)
  {
    // the way to their goal open: a full-speed shot at it, else the clear to the wing
    has_target_ = false;
    Vec2 open_aim;
    const double room = findOpenShot(view, open_aim);
    if (!shooting_ && room > DEFENDER_SHOT_ROOM)
    {
      shooting_ = true;
      shot_aim_ = open_aim;
    }
    else if (shooting_ && computePathRoom(view.ball, shot_aim_, view.others) < DEFENDER_SHOT_ROOM_KEEP)
    {
      shooting_ = false;
    } // if-else if
    const Vec2 aim = shooting_ ? shot_aim_ : computeClearAim(view);
    const double speed = shooting_ ? settings_.shoot_speed : settings_.approach_speed;
    command = stopReverseIntoAreas(view.me, engine_.carryBall(view, aim, speed, forbidden, false), forbidden);
  }
  else
  {
    Vec2 target;
    if (mode_ == DefenderMode::POST)
    {
      target = computePost(view);
    }
    else if (mode_ == DefenderMode::INTERCEPT)
    {
      target = computeChasePoint(view, velocity);
    }
    else if (mode_ == DefenderMode::COVER)
    {
      target = computeCoverPoint(view);
    }
    else
    {
      target = computeBlockPoint(view);
    } // if-else
    command = goTo(view, smoothTarget(makeAllowed(view, target)), forbidden);
  } // if-else

  return command;
}

/*
Date: 22.12.2026
Summary: The areas the defender must not enter.
Input: view - the game
Output: my penalty area (the keeper's, rule 5), their penalty area (rule 4) and their half beyond
        DEFENDER_PRESS_DEPTH
Additional info: The safety rules stop the robot before its centre comes within AREA_MARGIN of a
                 forbidden area, so the half area starts AREA_MARGIN beyond the press limit: the robot
                 centre gets at most DEFENDER_PRESS_DEPTH into their half.
*/
std::vector<Rect> Defender::makeForbidden(const GameView & view) const
{
  const double start = HALFWAY_X + view.attack_sign * (DEFENDER_PRESS_DEPTH + AREA_MARGIN);
  const double far_end = view.attack_sign * (HALF_FIELD_LENGTH + ONE);
  Rect their_half;
  their_half.x_min = std::min(start, far_end);
  their_half.x_max = std::max(start, far_end);
  their_half.y_min = -(HALF_FIELD_WIDTH + ONE);
  their_half.y_max = HALF_FIELD_WIDTH + ONE;
  return {view.own_area, view.other_area, their_half};
}

/*
Date: 22.12.2026
Summary: The defender's post, while the ball is in their half.
Input: view - the game
Output: the post [m]
Additional info: DEFENDER_POST_DISTANCE in front of my goal line, y = DEFENDER_POST_Y_GAIN * ball y,
                 at most DEFENDER_POST_MAX_Y from the middle: the defender stays on its post but leans
                 towards the side the ball would come from.
*/
Vec2 Defender::computePost(const GameView & view) const
{
  Vec2 post;
  post.x = view.own_goal.x + view.attack_sign * DEFENDER_POST_DISTANCE;
  post.y = std::max(-DEFENDER_POST_MAX_Y, std::min(DEFENDER_POST_Y_GAIN * view.ball.y, DEFENDER_POST_MAX_Y));
  return post;
}

/*
Date: 23.12.2026
Summary: Where the defender goes for a ball rolling towards my goal.
Input: view - the game; velocity - the filtered ball velocity [m/s]
Output: the point [m] where the robot centre should stand
Additional info: Towards the ball, not to a far prediction of it: the ball is taken where it will be in
                 t = min(DEFENDER_LEAD_TIME, distance / approach speed), P = B + V t, and the robot goes to
                 DEFENDER_CHASE_GAP from P towards my goal, so it meets the ball goal-side and facing it.
                 The old long prediction (3 s) jumped around with every small change of the ball's
                 direction and turned the robot back and forth, sometimes with its back to the ball.
*/
Vec2 Defender::computeChasePoint(const GameView & view, const Vec2 & velocity) const
{
  const double reach = computeDistance(getPosition(view.me), view.ball) / std::max(settings_.approach_speed, 0.1);
  const double lead = std::min(DEFENDER_LEAD_TIME, reach);
  Vec2 ahead;
  ahead.x = view.ball.x + velocity.x * lead;
  ahead.y = view.ball.y + velocity.y * lead;
  const Vec2 u = computeUnitVector(ahead, view.own_goal);
  Vec2 stand;
  stand.x = ahead.x + DEFENDER_CHASE_GAP * u.x;
  stand.y = ahead.y + DEFENDER_CHASE_GAP * u.y;
  return stand;
}

/*
Date: 22.12.2026
Summary: The blocking point for a (nearly) still ball, or a ball rolling away from my goal.
Input: view - the game
Output: the point [m]
Additional info: On the line from the ball to the centre of my goal, DEFENDER_BLOCK_GAP from the ball (the
                 way an opponent would dribble it to my goal). A ball very close to my goal: the point
                 is pushed out of my area by makeAllowed, in front of the keeper.
*/
Vec2 Defender::computeBlockPoint(const GameView & view) const
{
  const Vec2 u = computeUnitVector(view.ball, view.own_goal);
  const double gap = std::min(DEFENDER_BLOCK_GAP, computeDistance(view.ball, view.own_goal));
  Vec2 block;
  block.x = view.ball.x + gap * u.x;
  block.y = view.ball.y + gap * u.y;
  return block;
}

/*
Date: 22.12.2026
Summary: Where a clear sends the ball.
Input: view - the game
Output: the aim [m]: DEFENDER_CLEAR_X into their half, DEFENDER_CLEAR_Y to the side of the ball
Additional info: To the wing, away from the middle of my goal; the striker takes over from there.
*/
Vec2 Defender::computeClearAim(const GameView & view) const
{
  const double side = (view.ball.y >= ZERO) ? ONE : -ONE;
  Vec2 aim;
  aim.x = HALFWAY_X + view.attack_sign * DEFENDER_CLEAR_X;
  aim.y = side * DEFENDER_CLEAR_Y;
  return aim;
}

/*
Date: 23.12.2026
Summary: The most open shot at their goal.
Input: view - the game; aim - set to the most open aim [m]
Output: the room of its ball path [m]: the smallest gap between the path ball -> aim and another robot
        (computePathRoom; team-mates count too, the striker is never shot at)
Additional info: The aims are the centre of their goal and SCORE_AIM_Y to each side (inside the posts).
*/
double Defender::findOpenShot(const GameView & view, Vec2 & aim) const
{
  double best = -1e9;
  const double offsets[] = {ZERO, SCORE_AIM_Y, -SCORE_AIM_Y};
  for (const double offset : offsets)
  {
    Vec2 candidate = view.other_goal;
    candidate.y += offset;
    const double room = computePathRoom(view.ball, candidate, view.others);
    if (room > best)
    {
      best = room;
      aim = candidate;
    } // if
  } // for
  return best;
}

/*
Date: 23.12.2026
Summary: Remembers the team-mates of every step for DEFENDER_MATE_IDLE_TIME.
Input: view - the game
Output: none (mate_history_)
Additional info: none
*/
void Defender::rememberTeammates(const GameView & view)
{
  mate_history_.push_back(view.teammates);
  const size_t keep = static_cast<size_t>(DEFENDER_MATE_IDLE_TIME / CONTROL_PERIOD) + 1;
  if (mate_history_.size() > keep)
  {
    mate_history_.erase(mate_history_.begin());
  } // if
}

/*
Date: 23.12.2026
Summary: Whether a team-mate plays (has moved lately).
Input: mate - its position now [m]
Output: true if, DEFENDER_MATE_IDLE_TIME ago, no team-mate stood within DEFENDER_MATE_IDLE_MOVE of this
        position (it has moved), or if there is not that much history yet
Additional info: The team-mates have no names in the view: the closest one of the old list is taken as the
                 same robot.
*/
bool Defender::isTeammateActive(const Vec2 & mate) const
{
  const size_t full = static_cast<size_t>(DEFENDER_MATE_IDLE_TIME / CONTROL_PERIOD) + 1;
  if (mate_history_.size() < full)
  {
    return true;
  } // if
  for (const Vec2 & old : mate_history_.front())
  {
    if (computeDistance(old, mate) < DEFENDER_MATE_IDLE_MOVE)
    {
      return false;
    } // if
  } // for
  return true;
}

/*
Date: 22.12.2026
Summary: Keeps a target where the defender may stand.
Input: view - the game; point - the wanted target [m]
Output: the target, at most DEFENDER_PRESS_DEPTH into their half, out of both penalty areas, in the field
Additional info: none
*/
Vec2 Defender::makeAllowed(const GameView & view, const Vec2 & point) const
{
  Vec2 allowed = point;
  const double depth = view.attack_sign * (allowed.x - HALFWAY_X);
  if (depth > DEFENDER_PRESS_DEPTH)
  {
    allowed.x = HALFWAY_X + view.attack_sign * DEFENDER_PRESS_DEPTH;
  } // if
  return makeReachable(allowed, {view.own_area, view.other_area});
}

/*
Date: 22.12.2026
Summary: Whether a team-mate other than the keeper is on the ball.
Input: view - the game
Output: true if a team-mate farther than DEFENDER_KEEPER_ZONE from my area is closer than
        DEFENDER_MATE_ON_BALL to the ball, or closer to the ball than my robot
Additional info: Only a team-mate that moves counts (isTeammateActive): an idle one (switched off, taken off
                 for 30 s and standing in a corner) is not playing the ball, and the defender plays it.
                 That is the striker coming back for the ball: the defender then does not touch the ball
                 (no two robots of my team on the ball, no collision between them), it covers behind.
*/
bool Defender::isTeammateOnBall(const GameView & view) const
{
  const double mine = computeDistance(getPosition(view.me), view.ball);
  for (const Vec2 & mate : view.teammates)
  {
    const bool keeper = isInsideRect(mate, view.own_area, DEFENDER_KEEPER_ZONE);
    const double theirs = computeDistance(mate, view.ball);
    if (!keeper && isTeammateActive(mate) && (theirs < DEFENDER_MATE_ON_BALL || theirs < mine))
    {
      return true;
    } // if
  } // for
  return false;
}

/*
Date: 22.12.2026
Summary: Where the defender covers while a team-mate is on the ball.
Input: view - the game
Output: the cover point [m]
Additional info: On the line from the ball to my goal, DEFENDER_COVER_GAP from the ball: if the striker
                 loses the ball, the defender is already in the way. A point closer than
                 DEFENDER_MATE_ROOM to a team-mate (not the keeper) is moved sideways, across the line, away
                 from it.
*/
Vec2 Defender::computeCoverPoint(const GameView & view) const
{
  const Vec2 u = computeUnitVector(view.ball, view.own_goal);
  const double gap = std::min(DEFENDER_COVER_GAP, computeDistance(view.ball, view.own_goal));
  Vec2 cover;
  cover.x = view.ball.x + gap * u.x;
  cover.y = view.ball.y + gap * u.y;

  for (const Vec2 & mate : view.teammates)
  {
    const bool keeper = isInsideRect(mate, view.own_area, DEFENDER_KEEPER_ZONE);
    const double distance = computeDistance(mate, cover);
    if (!keeper && distance < DEFENDER_MATE_ROOM)
    {
      // across the line, on the side away from the team-mate
      Vec2 across;
      across.x = -u.y;
      across.y = u.x;
      const double side = ((mate.x - cover.x) * across.x + (mate.y - cover.y) * across.y > ZERO) ? -ONE : ONE;
      cover.x += side * (DEFENDER_MATE_ROOM - distance) * across.x;
      cover.y += side * (DEFENDER_MATE_ROOM - distance) * across.y;
    } // if
  } // for
  return cover;
}

/*
Date: 22.12.2026
Summary: Whether my robot stands between the ball and my goal, close to the ball.
Input: view - the game
Output: true if closer than DEFENDER_CLEAR_RANGE to the ball and within 60 degrees of the line from the
        ball to my goal (seen from the ball)
Additional info: From there a push towards their half does not go round the ball first, and it cannot send
                 the ball towards my goal.
*/
bool Defender::isGoalSideOfBall(const GameView & view) const
{
  const Vec2 me = getPosition(view.me);
  const double distance = computeDistance(me, view.ball);
  if (distance > DEFENDER_CLEAR_RANGE || distance < 1e-6)
  {
    return false;
  } // if
  const Vec2 to_me = computeUnitVector(view.ball, me);
  const Vec2 to_goal = computeUnitVector(view.ball, view.own_goal);
  return to_me.x * to_goal.x + to_me.y * to_goal.y > DEFENDER_CLEAR_COS;
}

/*
Date: 22.12.2026
Summary: Drives to a point and waits there facing the ball.
Input: view - the game; point - the target [m]; forbidden - areas the robot must not enter
Output: (v, omega) after the striker's safety rules
Additional info: Like Striker::holdPoint, but it stops within DEFENDER_ARRIVE (6 cm, not 20 cm): standing
                 on the path of the ball needs a precise place. Around the penalty areas through their
                 corners, around other robots with the potential function, braking smoothly on arrival.
                 Once arrived it drives again only when ARRIVE_LEAVE off (no wiggle at the edge of the
                 arrival circle). A target closer than DEFENDER_REVERSE_RANGE and more than
                 DEFENDER_REVERSE_ANGLE off the heading is reached backwards (no half turn, it keeps facing
                 the play); backwards it never goes into a forbidden area (stopReverseIntoAreas) and never
                 towards a robot (the collision guard of Player::step).
*/
RobotVelocity Defender::goTo(const GameView & view, const Vec2 & point, const std::vector<Rect> & forbidden)
{
  const Vec2 me = getPosition(view.me);
  const double distance = computeDistance(me, point);
  RobotVelocity command;

  arrived_ = arrived_ ? distance < ARRIVE_LEAVE : distance <= DEFENDER_ARRIVE;
  const double error = wrapAngle(std::atan2(point.y - me.y, point.x - me.x) - view.me.theta);
  if (!arrived_ && distance < DEFENDER_REVERSE_RANGE && std::fabs(error) > DEFENDER_REVERSE_ANGLE)
  {
    // close behind: backwards, steering the back of the robot at the point (no half turn)
    const double back_error = wrapAngle(error - PI);
    command.v = -computeArrivalSpeed(distance, settings_.approach_speed) * std::cos(back_error);
    command.omega = std::max(-settings_.turn_speed, std::min(ANGULAR_GAIN * back_error, settings_.turn_speed));
  }
  else if (!arrived_)
  {
    const Vec2 next = routeAroundAreas(me, point, forbidden);
    command = steerAround(
      view.me, next, view.others, computeArrivalSpeed(distance, settings_.approach_speed), settings_.turn_speed);
  }
  else
  {
    command = turnToHeading(
      view.me, std::atan2(view.ball.y - view.me.y, view.ball.x - view.me.x), settings_.turn_speed);
  } // if-else

  return stopReverseIntoAreas(view.me, engine_.driveSafely(view, command, forbidden), forbidden);
}

/*
Date: 22.12.2026
Summary: Smooths the target point.
Input: target - the new target [m]
Output: the smoothed target [m]
Additional info: First order low-pass filter with time constant DEFENDER_TARGET_TAU, so camera noise on the
                 ball does not make the robot wiggle; a jump bigger than DEFENDER_TARGET_JUMP (a new
                 mode, the ball put back) is followed at once.
*/
Vec2 Defender::smoothTarget(const Vec2 & target)
{
  if (!has_target_ || computeDistance(target, target_) > DEFENDER_TARGET_JUMP)
  {
    target_ = target;
    has_target_ = true;
  }
  else
  {
    const double gain = CONTROL_PERIOD / (DEFENDER_TARGET_TAU + CONTROL_PERIOD);
    target_.x += gain * (target.x - target_.x);
    target_.y += gain * (target.y - target_.y);
  } // if-else
  return target_;
}

/*
Date: 22.12.2026
Summary: What the defender is doing.
Input: none
Output: BACK while backing off, else POST, INTERCEPT, BLOCK, COVER, CLEAR or SHOT (an open clear)
Additional info: none
*/
std::string Defender::getStateName() const
{
  std::string name = NAME_POST;
  if (engine_.isBackingOff())
  {
    name = NAME_BACK;
  }
  else if (mode_ == DefenderMode::INTERCEPT)
  {
    name = NAME_INTERCEPT;
  }
  else if (mode_ == DefenderMode::BLOCK)
  {
    name = NAME_BLOCK;
  }
  else if (mode_ == DefenderMode::COVER)
  {
    name = NAME_COVER;
  }
  else if (mode_ == DefenderMode::CLEAR)
  {
    name = shooting_ ? NAME_SHOT : NAME_CLEAR;   // the bridge allows the shot speed only in SHOT
  } // if-else
  return name;
}

/*
Date: 22.12.2026
Summary: Whether the safety rules stopped the robot in the last step.
Input: none
Output: true if they did
Additional info: none
*/
bool Defender::wasStopped() const
{
  return engine_.wasStopped();
}

}  // namespace team
