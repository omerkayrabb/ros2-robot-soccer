/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: Implementation of the three roles (see roles.hpp).
*/

#include "roles.hpp"

#include <algorithm>
#include <cmath>

namespace team
{

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Checks whether the ball is in my half of the field.
Input: view - the game as seen in this step
Output: true if the ball is between the halfway line and my goal
Additional info: Red attacks towards +x (attack_sign = +1), so its half is x < 0.
*/
bool isBallInOwnHalf(const GameView & view)
{
  return (view.ball.x - HALFWAY_X) * view.attack_sign < ZERO;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Constructor.
Input: role - KEEPER (A), STRIKER (B) or DEFENDER (C); settings - speeds and ball, tuned at the field
Output: none
Additional info: none
*/
Player::Player(Role role, const Settings & settings)
: role_(role),
  striker_(settings),
  keeper_(settings),
  defender_(settings),
  settings_(settings),
  pusher_(),
  playing_(false),
  blocked_(false),
  stall_time_(ZERO),
  escape_time_(ZERO),
  escape_turn_(ZERO),
  stopped_(false),
  guard_stopped_(false),
  stage_(STAGE_DRIBBLE),
  shot_aim_(),
  spot_side_(NO_SIDE),
  dribble_index_(NO_INDEX)
{
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: One control step of the role.
Input: view - the game as seen in this step
Output: (v, omega) of my robot
Additional info: Calls the step of the role. Each role has its own class: striker.cpp, keeper.cpp and
                 defender.cpp (the keeper and the defender use the striker's movement).
*/
RobotVelocity Player::step(const GameView & view)
{
  RobotVelocity command;
  blocked_ = false;

  // run the role of this robot
  if (role_ == Role::KEEPER)
  {
    command = keeper_.step(view);
  }
  else if (role_ == Role::STRIKER)
  {
    command = striker_.step(view);
  }
  else
  {
    command = defender_.step(view);
  } // if-else

  // rule 2, strictly, for every role: never drive towards another robot that is close. The defender and
  // the striker bend round a robot in the way (never into a penalty area); the keeper only stops (it must
  // stay in its box)
  const bool sidestep = role_ != Role::KEEPER;
  const std::vector<Rect> areas = {view.own_area, view.other_area};
  guard_stopped_ = guardAgainstCollisions(view.me, view.others, command, sidestep, areas);
  return command;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: What the robot is doing.
Input: none
Output: the phase of the pusher while playing the ball (SHOT when it pushes the ball at the goal), HOLD
        otherwise
Additional info: The bridge allows the shot speed only in SHOT.
*/
std::string Player::getStateName() const
{
  std::string name = playing_ ? pusher_.getPhaseName() : NAME_HOLD;

  if (role_ == Role::STRIKER)
  {
    name = striker_.getStateName();
  }
  else if (role_ == Role::KEEPER)
  {
    name = keeper_.getStateName();
  }
  else if (role_ == Role::DEFENDER)
  {
    name = defender_.getStateName();
  }
  else if (blocked_)
  {
    name = NAME_BLOCKED;
  }
  else if (playing_ && stage_ == STAGE_SHOT && pusher_.isPushing())
  {
    name = NAME_SHOT;
  } // if-else if

  return name;
}

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: A note for the log about the aim of the striker.
Input: none
Output: the note of the striker (cutback or open corner), empty for the keeper and the defender
Additional info: none
*/
std::string Player::getAimNote() const
{
  return (role_ == Role::STRIKER) ? striker_.getAimNote() : std::string();
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Whether the safety rules stopped the robot in the last step.
Input: none
Output: true if stopped
Additional info: none
*/
bool Player::wasStopped() const
{
  bool stopped = striker_.wasStopped();
  if (role_ == Role::KEEPER)
  {
    stopped = keeper_.wasStopped();
  }
  else if (role_ == Role::DEFENDER)
  {
    stopped = defender_.wasStopped();
  } // if-else if
  return stopped || guard_stopped_;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: The safety rules, with a turn away from a robot in the way that is kept up for a while.
Input: view - the game; forbidden - areas this robot must not enter;
       allow_escape - false while the robot holds its point (a keeper does not leave its place);
       command - (v, omega), changed here
Output: true if the safety rules set a forward speed to zero
Additional info: When another robot is in the zone of rule 2 in front of my robot while it drives
                 somewhere, my robot turns away from that robot (turnAwayFrom). That turn is kept for ESCAPE_TIME while driving forward at
                 ESCAPE_FORWARD_SPEED (the safety rules still apply), so the robot gets round the other
                 one instead of turning away and back again (the left-right wiggle).
*/
bool Player::applyRules(
  const GameView & view, const std::vector<Rect> & forbidden, bool allow_escape, RobotVelocity & command)
{
  // an escape that has started goes on
  if (escape_time_ > ZERO)
  {
    escape_time_ -= CONTROL_PERIOD;
    command.v = ESCAPE_FORWARD_SPEED;
    command.omega = escape_turn_;
  } // if

  double side = ZERO;
  const bool robot_in_way = findRobotAhead(view.me, view.others, side);
  const bool stopped = applySafetyRules(view.me, view.others, forbidden, command);

  // a new escape
  if (allow_escape && robot_in_way && escape_time_ <= ZERO)
  {
    escape_time_ = ESCAPE_TIME;
    escape_turn_ = turnAwayFrom(side, settings_.turn_speed).omega;
    command.omega = escape_turn_;
  } // if

  return stopped;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Plays the ball towards the goal of the other team.
Input: view - the game; forbidden - areas this robot must not enter
Output: (v, omega)
Additional info: The pusher of the third project, then the safety rules. A ball inside the
                 penalty area of the other team (or in their goal, past the goal line) cannot be
                 touched without entering the area (rule 4), so then the robot waits
                 REBOUND_DISTANCE in front of that area instead.
*/
RobotVelocity Player::playBall(const GameView & view, const std::vector<Rect> & forbidden)
{
  RobotVelocity command;

  // wait for a ball my robots may not touch (in their area, or past their goal line in the goal), push
  // any other ball
  const double goal_margin = settings_.penalty_rule ? ZERO : BALL_SIZE;
  const bool ball_past_goal_line = view.attack_sign * (view.ball.x - view.other_goal.x) > goal_margin;
  const bool ball_for_my_keeper = role_ != Role::KEEPER && isInsideRect(view.ball, view.own_area, ZERO);
  if (ball_for_my_keeper)
  {
    // rule 5: wait in front of my own area
    Vec2 wait;
    wait.x = view.attack_sign > ZERO ?
      view.own_area.x_max + REBOUND_DISTANCE : view.own_area.x_min - REBOUND_DISTANCE;
    wait.y = std::max(-REBOUND_MAX_Y, std::min(view.ball.y, REBOUND_MAX_Y));
    command = holdAt(view, wait, forbidden);
  }
  else if (isInsideRect(view.ball, view.other_area, ZERO) || ball_past_goal_line)
  {
    const bool area_on_positive_side = view.other_area.x_min > ZERO;
    Vec2 rebound;
    rebound.x = area_on_positive_side ?
      view.other_area.x_min - REBOUND_DISTANCE : view.other_area.x_max + REBOUND_DISTANCE;
    rebound.y = std::max(-REBOUND_MAX_Y, std::min(view.ball.y, REBOUND_MAX_Y));
    command = holdAt(view, rebound, forbidden);
  }
  else
  {
    playing_ = true;
    double push_speed = settings_.dribble_speed;
    double push_aim_distance = PUSH_AIM_DISTANCE;
    const int previous_stage = stage_;
    const Vec2 aim = chooseAim(view, push_speed, push_aim_distance);

    // a new stage has a new direction: start again behind the ball, unless the push already points there
    if (stage_ != previous_stage)
    {
      pusher_.retarget(view.me, view.ball, aim);
    } // if
    if (blocked_)
    {
      command = holdAt(view, getPosition(view.me), forbidden);
    }
    else
    {
      command = pusher_.step(
        view.me, view.my_velocity, view.ball, aim, push_speed, push_aim_distance, view.others, forbidden, settings_);
      stopped_ = applyRules(view, forbidden, true, command);

      // a push that the safety rules keep stopping does not move the ball any more: go behind it again
      stall_time_ = (stopped_ && pusher_.isPushing()) ? stall_time_ + CONTROL_PERIOD : ZERO;
      if (stall_time_ > STALL_TIME)
      {
        pusher_.reset();
        stage_ = STAGE_DRIBBLE;
        stall_time_ = ZERO;
      } // if
    } // if-else
  } // if-else

  return command;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Chooses where the ball should go next and how fast it is pushed there.
Input: view - the game; push_speed [m/s] and push_aim_distance [m] - set here (stage_ and
       shot_aim_ are updated)
Output: the aim point [m]
Additional info: In phase two the ball rolls much farther, so the ball can be shot at the goal
                 from anywhere within SHOT_MAX_DISTANCE, from any angle. A started shot keeps its
                 aim while that path stays open; a new shot starts at the most open aim point when
                 it is in range and the robot can stand behind the ball for it; otherwise the ball
                 is dribbled gently, around the opponents (chooseDribbleTarget), towards the wide
                 shooting spot on the side of the ball, just outside the zone where a keeper like
                 mine comes out (straight back out in front of their area first if the way would
                 cross it). If the measured ball_roll is too short for any shot from in front of
                 their area, the ball is dribbled to the corner spot beside their area instead and
                 shot from there at the nearest open part of the goal. All x
                 positions are measured from the goal line of the other team, so the same code
                 works for both teams.
*/
Vec2 Player::chooseAim(const GameView & view, double & push_speed, double & push_aim_distance)
{
  const double goal_x = view.other_goal.x;
  const double towards_goal = view.attack_sign;
  Vec2 aim;

  // the most open aim point on the goal mouth, and whether a shot can start or go on
  const Vec2 open_aim = findOpenAim(view);
  Vec2 shootable_aim = open_aim;
  const bool start_shot = findShootableAim(view, shootable_aim);
  const bool keep_shot =
    stage_ == STAGE_SHOT &&
    computePathRoom(view.ball, shot_aim_, view.others) > SHOT_ROOM_KEEP &&
    computeDistance(view.ball, shot_aim_) < SHOT_MAX_DISTANCE + SHOT_DISTANCE_KEEP &&
    (pusher_.isPushing() || (canStandBehindBall(view, shot_aim_) && canShoot(view, shot_aim_)));

  // the wide shooting spot, on the side of the ball (the side changes only when the ball is clearly on
  // the other side; at the start it follows the attack direction, so two teams running this code do
  // not go to the same side); a ball already closer to their goal line than the spot is pushed
  // sideways, not back (the robot could not get behind it without entering their area)
  if (std::fabs(view.ball.y) > SIDE_SWITCH_Y)
  {
    spot_side_ = (view.ball.y < ZERO) ? NEGATIVE_SIDE : POSITIVE_SIDE;
  }
  else if (spot_side_ == NO_SIDE)
  {
    spot_side_ = view.attack_sign;
  } // if-else if
  const double distance_to_goal_line = towards_goal * (goal_x - view.ball.x);
  Vec2 shooting_spot;
  shooting_spot.x = goal_x - towards_goal * SHOT_SPOT_BACK;
  shooting_spot.y = view.other_goal.y + spot_side_ * WIDE_SPOT_Y;
  if (distance_to_goal_line < SHOT_SPOT_BACK)
  {
    shooting_spot.x = view.ball.x;
  } // if
  // nobody in the way: dribble straight along the line of the coming shot, so the shot starts out of the
  // dribble without going around the ball again
  const bool way_to_goal_is_open = canShootFromFront() &&
    distance_to_goal_line > SHOT_SPOT_BACK && computePathRoom(view.ball, open_aim, view.others) > DRIBBLE_ROOM;
  if (way_to_goal_is_open)
  {
    shooting_spot = open_aim;
  } // if
  // corner shot: with a short measured roll, no shot from in front of their area reaches the goal, so the
  // ball is taken to the corner spot beside their area instead (out wide first if the way crosses it)
  const bool corner_mode = settings_.penalty_rule && !canShootFromFront();
  if (corner_mode)
  {
    Vec2 corner_spot;
    corner_spot.x = goal_x - towards_goal * CORNER_SPOT_BACK;
    corner_spot.y = view.other_goal.y + spot_side_ * CORNER_SPOT_Y;
    Vec2 corner_entry;
    corner_entry.x = goal_x - towards_goal * CORNER_ENTRY_BACK;
    corner_entry.y = corner_spot.y;
    const bool way_to_corner_crosses_area =
      doesSegmentCrossRect(view.ball, corner_spot, view.other_area, BALL_PATH_MARGIN);
    shooting_spot = way_to_corner_crosses_area ? corner_entry : corner_spot;
  } // if
  const bool way_to_spot_crosses_area = !way_to_goal_is_open && !corner_mode &&
    doesSegmentCrossRect(view.ball, shooting_spot, view.other_area, BALL_PATH_MARGIN);

  if (keep_shot)
  {
    // shot already started: the same aim, at the top speed
    aim = shot_aim_;
    push_speed = settings_.shoot_speed;
    push_aim_distance = PUSH_AIM_DISTANCE;
    stage_ = STAGE_SHOT;
  }
  else if (start_shot)
  {
    // new shot: at the most open aim point that can be shot now, at the top speed
    shot_aim_ = shootable_aim;
    aim = shot_aim_;
    push_speed = settings_.shoot_speed;
    push_aim_distance = PUSH_AIM_DISTANCE;
    stage_ = STAGE_SHOT;
  }
  else if (way_to_spot_crosses_area)
  {
    // dribble: a ball beside their area is first taken straight back out in front of the area
    Vec2 out_in_front;
    out_in_front.x = goal_x - towards_goal * SHOT_SPOT_BACK;
    out_in_front.y = view.ball.y;
    aim = chooseDribbleTarget(view, out_in_front);
    push_speed = settings_.dribble_speed;
    push_aim_distance = FAR_PUSH_AIM_DISTANCE;
    stage_ = STAGE_DRIBBLE;
  }
  else
  {
    // dribble: gently towards the shooting spot, where a shot opens, around the opponents
    aim = chooseDribbleTarget(view, shooting_spot);
    push_speed = settings_.dribble_speed;
    push_aim_distance = FAR_PUSH_AIM_DISTANCE;
    stage_ = STAGE_DRIBBLE;
  } // if-else if-else if-else if-else

  return aim;
}

/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Summary: Chooses the dribble direction around the opponents, towards a base target.
Input: view - the game; base_target - where the ball should go if nobody were in the way [m]
Output: the aim point for the dribble [m] (dribble_index_ is updated)
Additional info: DRIBBLE_DIRECTION_COUNT directions, DRIBBLE_ANGLE_STEP apart and centred on the
                 way to the base target, each checked DRIBBLE_LENGTH ahead. Only directions that stay
                 in the field, do not cross their area and let the robot stand behind the ball are
                 tried. The straightest open one is taken (room above DRIBBLE_ROOM, or above
                 DRIBBLE_ROOM_KEEP for the one taken last time); between two equally straight ones,
                 the one taken last time, then the one with more room. If none is open, the one with
                 the most room; if none can be tried, the base target itself.
*/
Vec2 Player::chooseDribbleTarget(const GameView & view, const Vec2 & base_target)
{
  const Vec2 base_direction = computeUnitVector(view.ball, base_target);
  const double base_angle = std::atan2(base_direction.y, base_direction.x);
  const double middle_index = (DRIBBLE_DIRECTION_COUNT - ONE_STEP) / TWO;

  const int last_index = dribble_index_;
  int best_open_index = NO_INDEX;
  double best_open_turn = NO_ROBOT_ROOM;
  double best_open_room = -NO_ROBOT_ROOM;
  int best_any_index = NO_INDEX;
  double best_any_room = -NO_ROBOT_ROOM;
  Vec2 best_open_target = base_target;
  Vec2 best_any_target = base_target;

  for (int index = FIRST_INDEX; index < DRIBBLE_DIRECTION_COUNT; ++index)
  {
    const double turn = (index - middle_index) * DRIBBLE_ANGLE_STEP;
    Vec2 candidate;
    candidate.x = view.ball.x + DRIBBLE_LENGTH * std::cos(base_angle + turn);
    candidate.y = view.ball.y + DRIBBLE_LENGTH * std::sin(base_angle + turn);

    // can this direction be tried at all?
    const bool inside_field =
      computeDistance(candidate, clampToField(candidate, BALL_SIZE)) < TINY_DISTANCE;
    const bool crosses_area = doesSegmentCrossRect(view.ball, candidate, view.other_area, BALL_PATH_MARGIN);
    const bool can_try = inside_field && !crosses_area && canStandBehindBall(view, candidate);

    const double room = computePathRoom(view.ball, candidate, view.opponents);
    const bool taken_last_time = index == dribble_index_;
    const double room_needed = taken_last_time ? DRIBBLE_ROOM_KEEP : DRIBBLE_ROOM;
    const bool open = can_try && room > room_needed;

    // the straightest open direction (ties: the one taken last time, then more room)
    const double turn_size = std::fabs(turn);
    const bool straighter = turn_size < best_open_turn - TINY_DISTANCE;
    const bool as_straight = std::fabs(turn_size - best_open_turn) <= TINY_DISTANCE;
    const bool best_was_last_time = best_open_index == dribble_index_ && best_open_index != NO_INDEX;
    const bool wins_tie = as_straight && !best_was_last_time && (taken_last_time || room > best_open_room);
    if (open && (straighter || wins_tie))
    {
      best_open_index = index;
      best_open_turn = turn_size;
      best_open_room = room;
      best_open_target = candidate;
    } // if

    // the direction with the most room, if none is open
    if (can_try && room > best_any_room)
    {
      best_any_index = index;
      best_any_room = room;
      best_any_target = candidate;
    } // if
  } // for

  Vec2 target = base_target;
  dribble_index_ = last_index;
  if (best_open_index != NO_INDEX)
  {
    target = best_open_target;
    dribble_index_ = best_open_index;
  }
  else if (best_any_index != NO_INDEX)
  {
    target = best_any_target;
    dribble_index_ = best_any_index;
  }
  else
  {
    target = chooseEscapeTarget(view, base_target);
  } // if-else if-else

  return target;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: The way out for a ball the robot cannot stand straight behind (next to a wall).
Input: view - the game; base_target - where the ball should go [m]
Output: the aim point [m] (dribble_index_ is updated; blocked_ is set if there is no way out)
Additional info: For every direction the robot stands as far behind the ball as the wall and the areas
                 let it; the push then goes from there through the ball, and the ball follows the wall.
                 A direction is possible if the wall turns the push by less than ESCAPE_BEND and the ball
                 does not go into an area. The one closest to the way to the base target is taken.
*/
Vec2 Player::chooseEscapeTarget(const GameView & view, const Vec2 & base_target)
{
  const std::vector<Rect> areas = {view.other_area, view.own_area};
  const Vec2 base = computeUnitVector(view.ball, base_target);
  const double base_angle = std::atan2(base.y, base.x);
  double best_turn = NO_ROBOT_ROOM;
  int best_index = NO_INDEX;
  Vec2 best_target = base_target;

  for (int index = FIRST_INDEX; index < ESCAPE_DIRECTION_COUNT; ++index)
  {
    // the directions are fixed in the field, so an index means the same direction in every step
    const double angle = index * FULL_TURN / ESCAPE_DIRECTION_COUNT;
    Vec2 end;
    end.x = view.ball.x + ESCAPE_LENGTH * std::cos(angle);
    end.y = view.ball.y + ESCAPE_LENGTH * std::sin(angle);
    const Vec2 stand = makeReachable(computeApproachPoint(view.ball, end, APPROACH_DISTANCE), areas, STAND_MARGIN);
    const Vec2 push = computeUnitVector(stand, view.ball);
    const double bend = std::fabs(wrapAngle(std::atan2(push.y, push.x) - angle));

    const bool ball_stays_in = computeDistance(end, clampToField(end, BALL_WALL_MARGIN)) < TINY_DISTANCE;
    const bool into_area = isInsideRect(end, view.other_area, BALL_SIZE) ||
      isInsideRect(end, view.own_area, BALL_SIZE);
    const bool possible = ball_stays_in && !into_area && bend < ESCAPE_BEND &&
      computeDistance(stand, view.ball) > STAND_CLEARANCE;

    const int name = DRIBBLE_DIRECTION_COUNT + index;
    const double turn = std::fabs(wrapAngle(angle - base_angle)) - (name == dribble_index_ ? ESCAPE_KEEP : ZERO);
    if (possible && turn < best_turn)
    {
      best_turn = turn;
      best_index = name;
      best_target.x = view.ball.x + ESCAPE_LENGTH * push.x;
      best_target.y = view.ball.y + ESCAPE_LENGTH * push.y;
    } // if
  } // for

  dribble_index_ = best_index;
  blocked_ = best_index == NO_INDEX;

  return best_target;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Finds an aim on the goal mouth that can be shot now.
Input: view - the game; aim - set to the chosen aim [m]
Output: true if one was found
Additional info: Each of the SHOT_AIM_COUNT aim points is checked like a shot: its path is open
                 (SHOT_ROOM), it is in range, the robot can stand behind the ball, and the measured
                 roll carries the ball over the goal line (canShoot). Of those, the one with the most
                 room is taken. With equal room: normally the one closer to the goal centre (as
                 findOpenAim, more room to the posts); in corner mode the closest one (the shortest
                 roll, the near side of the goal: the only part the ball can reach from there).
*/
bool Player::findShootableAim(const GameView & view, Vec2 & aim) const
{
  const double aim_step = TWO * SHOT_AIM_SPREAD / (SHOT_AIM_COUNT - ONE_STEP);
  const bool shortest_roll_first = settings_.penalty_rule && !canShootFromFront();
  bool found = false;
  double best_room = -NO_ROBOT_ROOM;
  double best_tie_value = NO_ROBOT_ROOM;

  for (int index = FIRST_INDEX; index < SHOT_AIM_COUNT; ++index)
  {
    Vec2 candidate;
    candidate.x = view.other_goal.x + (settings_.penalty_rule ? ZERO : view.attack_sign * AIM_INSIDE_GOAL);
    candidate.y = view.other_goal.y - SHOT_AIM_SPREAD + index * aim_step;
    const double room = computePathRoom(view.ball, candidate, view.others);
    const double distance = computeDistance(view.ball, candidate);
    const bool shootable = room > SHOT_ROOM && distance < SHOT_MAX_DISTANCE &&
      canStandBehindBall(view, candidate) && canShoot(view, candidate);

    // more room, or the same room and closer to the centre (corner mode: a shorter roll)
    const double tie_value = shortest_roll_first ? distance : std::fabs(candidate.y - view.other_goal.y);
    const bool more_room = room > best_room + TINY_DISTANCE;
    const bool same_room = std::fabs(room - best_room) <= TINY_DISTANCE;
    if (shootable && (more_room || (same_room && tie_value < best_tie_value)))
    {
      aim = candidate;
      best_room = room;
      best_tie_value = tie_value;
      found = true;
    } // if
  } // for

  return found;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Checks whether a shot from in front of their area can reach the goal.
Input: none
Output: true if ball_roll x shoot_speed carries the ball the SHORTEST_FREE_ROLL (plus GOAL_OVER)
Additional info: In front of their area the robot has to let the ball go about SHORTEST_FREE_ROLL
                 before the goal line (rule 4). If the measured roll is shorter, only the corner spot
                 beside the area is close enough. Without rule 4 (penalty_rule false) the robot
                 pushes the ball in, so this does not matter there.
*/
bool Player::canShootFromFront() const
{
  const double reach = settings_.ball_roll * settings_.shoot_speed - GOAL_OVER;
  return !settings_.penalty_rule || reach >= SHORTEST_FREE_ROLL;
}

/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Summary: Finds the most open aim point on the goal mouth of the other team.
Input: view - the game
Output: the aim point [m]
Additional info: SHOT_AIM_COUNT points from -SHOT_AIM_SPREAD to +SHOT_AIM_SPREAD around the goal
                 centre are tried; the one whose ball path has the most room is taken. When two
                 paths have the same room (for example no robot near either), the one closer to the
                 goal centre is taken, because it has more room to the posts.
*/
Vec2 Player::findOpenAim(const GameView & view) const
{
  const double aim_step = TWO * SHOT_AIM_SPREAD / (SHOT_AIM_COUNT - ONE_STEP);
  Vec2 best_aim = view.other_goal;
  double best_room = -NO_ROBOT_ROOM;

  for (int index = FIRST_INDEX; index < SHOT_AIM_COUNT; ++index)
  {
    Vec2 candidate;
    candidate.x = view.other_goal.x + (settings_.penalty_rule ? ZERO : view.attack_sign * AIM_INSIDE_GOAL);
    candidate.y = view.other_goal.y - SHOT_AIM_SPREAD + index * aim_step;
    const double room = computePathRoom(view.ball, candidate, view.others);

    // more room, or the same room closer to the goal centre
    const bool more_room = room > best_room + TINY_DISTANCE;
    const bool same_room = std::fabs(room - best_room) <= TINY_DISTANCE;
    const bool more_central =
      std::fabs(candidate.y - view.other_goal.y) < std::fabs(best_aim.y - view.other_goal.y);
    if (more_room || (same_room && more_central))
    {
      best_aim = candidate;
      best_room = room;
    } // if
  } // for

  return best_aim;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Goes to a point and waits there facing the ball.
Input: view - the game; point - where to wait [m]; forbidden - areas this robot must not enter
Output: (v, omega)
Additional info: The point is first made reachable. Far from it: driveToPoint (DWA or the
                 potential function), around a forbidden area if the way crosses one. At it: turn
                 on the spot to face the ball, ready to play it.
*/
RobotVelocity Player::holdAt(const GameView & view, const Vec2 & point, const std::vector<Rect> & forbidden)
{
  playing_ = false;
  pusher_.reset();
  const Vec2 target = makeReachable(point, forbidden);
  RobotVelocity command;

  // drive to the point, or face the ball when already there
  const bool at_point = computeDistance(getPosition(view.me), target) <= AT_POINT_TOLERANCE;
  if (!at_point)
  {
    const Vec2 next = routeAroundAreas(getPosition(view.me), target, forbidden);
    command = driveToPoint(
      view.me, view.my_velocity, next, settings_.approach_speed, settings_, view.others, forbidden);
  }
  else
  {
    command = turnToHeading(
      view.me, std::atan2(view.ball.y - view.me.y, view.ball.x - view.me.x), settings_.turn_speed);
  } // if-else

  stopped_ = applyRules(view, forbidden, !at_point, command);

  return command;
}

/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Summary: Role B, the striker.
Input: view - the game
Output: (v, omega)
Additional info: Must stay out of both penalty areas (rules 4 and 5).
                 Ball in the half of the other team: play it towards their goal; close to their
                 goal, if the defender is clearly closer to the ball, wait at the follow-up spot
                 and let the defender play it. Otherwise wait just inside my half, on the side away from the ball, so that it
                 is behind the ball when the ball comes over the halfway line.
*/
RobotVelocity Player::stepStriker(const GameView & view)
{
  const std::vector<Rect> forbidden = {view.other_area, view.own_area};
  RobotVelocity command;

  // play the ball in their half (close to their goal: only if the defender is not clearly closer,
  // then wait at the follow-up spot), wait in my half
  // solo: this robot is alone, so it plays the ball in both halves
  const bool my_ball = settings_.solo || !isBallInOwnHalf(view);
  const bool defender_takes_it = !settings_.solo && isBallInFollowUpZone(view) && isTeammateClearlyCloser(view);
  if (my_ball && defender_takes_it)
  {
    command = holdAt(view, computeFollowUpSpot(view), forbidden);
  }
  else if (my_ball)
  {
    command = playBall(view, forbidden);
  }
  else
  {
    Vec2 wait;
    wait.x = view.attack_sign * STRIKER_WAIT_X;
    wait.y = (view.ball.y < ZERO) ? STRIKER_WAIT_Y : -STRIKER_WAIT_Y;
    command = holdAt(view, wait, forbidden);
  } // if-else if-else

  return command;
}

/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Summary: Room of a ball path: the smallest gap between the path and another robot.
Input: ball - the ball [m]; aim - where the ball should go [m]; others - the other robots [m]
Output: the gap [m]; NO_ROBOT_ROOM if there is no other robot
Additional info: The gap is the distance from the robot centre to the segment ball - aim, minus
                 the robot radius and the ball radius, so 0 means the ball would just touch the
                 robot. A robot behind the ball (beyond an end of the segment) is measured to that
                 end, so it hardly limits the room.
*/
double computePathRoom(const Vec2 & ball, const Vec2 & aim, const std::vector<Vec2> & others)
{
  double room = NO_ROBOT_ROOM;

  for (const Vec2 & other : others)
  {
    const double gap = computeDistanceToSegment(other, ball, aim) - ROBOT_RADIUS - BALL_SIZE;
    room = std::min(room, gap);
  } // for

  return room;
}

/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Summary: Checks that the robot can stand behind the ball to push it towards an aim.
Input: view - the game; aim - where the ball should go [m]
Output: true if Pa = ball - 0.45 u is inside the field and outside both penalty areas
Additional info: For a steep shot from beside their area, close to their goal line, Pa would be
                 behind the goal line or inside their area (rule 4), so that shot is not possible.
*/
bool canStandBehindBall(const GameView & view, const Vec2 & aim)
{
  const Vec2 approach_point = computeApproachPoint(view.ball, aim, APPROACH_DISTANCE);
  const bool inside_field = computeDistance(approach_point, clampToField(approach_point)) < TINY_DISTANCE;
  const bool outside_their_area = !isInsideRect(approach_point, view.other_area, STAND_MARGIN);
  const bool outside_my_area = !isInsideRect(approach_point, view.own_area, STAND_MARGIN);
  return inside_field && outside_their_area && outside_my_area;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: How far the ball has to roll alone when it is shot from where it lies.
Input: view - the game; aim - where the ball should go [m]; shoot_speed - speed of the shot [m/s]
Output: the way from the point where the robot lets the ball go to the aim [m]; -1 if the safety rule
        stops the robot before it touches the ball
Additional info: The robot follows the ball on the line ball - aim, ROBOT_BALL_CONTACT behind it, until
                 the point checked ahead of it (applySafetyRules) reaches their area (rule 4).
*/
double computeFreeRoll(const GameView & view, const Vec2 & aim, double shoot_speed)
{
  const Vec2 u = computeUnitVector(view.ball, aim);
  const double distance = computeDistance(view.ball, aim);
  const double look_ahead = LOOK_AHEAD + shoot_speed * STOPPING_TIME;
  double pushed = ZERO;
  bool stopped = false;

  // walk along the line until the robot has to stop
  while (!stopped && pushed < distance)
  {
    Vec2 ahead;
    ahead.x = view.ball.x + (pushed - ROBOT_BALL_CONTACT + look_ahead) * u.x;
    ahead.y = view.ball.y + (pushed - ROBOT_BALL_CONTACT + look_ahead) * u.y;
    stopped = isInsideRect(ahead, view.other_area, AREA_MARGIN);
    pushed += RELEASE_STEP;
  } // while

  return (stopped && pushed < MIN_PUSH_LENGTH) ? -ONE : distance - pushed;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Checks that a shot from where the ball lies can be played and reaches the goal.
Input: view - the game; aim - the aim on the goal mouth [m]
Output: true if the robot touches the ball and the ball can roll the rest of the way
Additional info: The ball rolls about ball_roll metres for 1 m/s of push speed (measured at the field).
                 The shot has to reach: a shot the measured roll cannot carry over the goal line is
                 not tried (the robot goes to the corner spot instead, see chooseAim). If the
                 measured roll is too short even for the corner shot (SHORTEST_CORNER_ROLL), the
                 shot is still taken once the ball lies at the corner spot, so the robot never only
                 waits (and the bridge prints the real roll of that shot).
*/
bool Player::canShoot(const GameView & view, const Vec2 & aim) const
{
  const double free_roll = computeFreeRoll(view, aim, settings_.shoot_speed);
  const double reach = settings_.ball_roll * settings_.shoot_speed - GOAL_OVER;
  const double roll_after_push = std::max(free_roll, computeDistance(view.ball, aim) - LONGEST_PUSH);

  // best effort: even the corner shot is too long for the measured roll, so shoot from the corner spot anyway
  Vec2 corner_spot;
  corner_spot.x = view.other_goal.x - view.attack_sign * CORNER_SPOT_BACK;
  corner_spot.y = view.other_goal.y + ((view.ball.y >= view.other_goal.y) ? ONE : -ONE) * CORNER_SPOT_Y;
  const bool best_effort = settings_.penalty_rule && reach < SHORTEST_CORNER_ROLL &&
    computeDistance(view.ball, corner_spot) < CORNER_SPOT_TOLERANCE;

  return free_roll >= ZERO && (roll_after_push < reach || best_effort);
}

/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Summary: Where the keeper guards: on its line, on the bisector of the angle from the ball to my posts.
Input: view - the game; line_offset - distance of the keeper line from my goal line [m]
Output: the guard point [m]
Additional info: Seen from the ball, the open goal is the angle between the lines to my two posts.
                 Standing on the line that splits this angle in half, the keeper leaves equal and
                 smallest gaps on both sides (copying the height of the ball would leave the far
                 corner open for a ball out to the side). The bisector points along the sum of the
                 unit vectors from the ball to the two posts; the guard point is where it meets the
                 keeper line. A ball not in front of the keeper line (beside my goal) has no useful
                 bisector, then the keeper stands at the height of the ball. Always between
                 -KEEPER_MAX_Y and +KEEPER_MAX_Y.
*/
Vec2 computeKeeperGuard(const GameView & view, double line_offset)
{
  Vec2 guard;
  guard.x = view.own_goal.x + view.attack_sign * line_offset;
  guard.y = view.ball.y;

  // the bisector of the angle from the ball to my two posts
  Vec2 upper_post;
  upper_post.x = view.own_goal.x;
  upper_post.y = view.own_goal.y + GOAL_HALF_WIDTH;
  Vec2 lower_post;
  lower_post.x = view.own_goal.x;
  lower_post.y = view.own_goal.y - GOAL_HALF_WIDTH;
  const Vec2 to_upper = computeUnitVector(view.ball, upper_post);
  const Vec2 to_lower = computeUnitVector(view.ball, lower_post);
  const double bisector_x = to_upper.x + to_lower.x;
  const double bisector_y = to_upper.y + to_lower.y;

  // where the bisector meets the keeper line (only for a ball in front of that line)
  const bool ball_in_front = view.attack_sign * (view.ball.x - guard.x) > TINY_DISTANCE;
  if (ball_in_front && std::fabs(bisector_x) > TINY_DISTANCE)
  {
    const double t = (guard.x - view.ball.x) / bisector_x;
    guard.y = view.ball.y + t * bisector_y;
  } // if

  guard.y = std::max(-KEEPER_MAX_Y, std::min(guard.y, KEEPER_MAX_Y));
  return guard;
}

/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Summary: Checks whether a team-mate is close to a point.
Input: view - the game; point - the point [m]; tolerance - how close [m]
Output: true if a team-mate is closer than tolerance to the point
Additional info: none
*/
bool isTeammateNear(const GameView & view, const Vec2 & point, double tolerance)
{
  bool near = false;

  for (const Vec2 & teammate : view.teammates)
  {
    near = near || computeDistance(teammate, point) < tolerance;
  } // for

  return near;
}

/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Summary: The follow-up spot in front of their area, on the far side from the ball.
Input: view - the game
Output: the spot [m]
Additional info: FOLLOW_UP_BACK in front of their goal line, FOLLOW_UP_Y to the side away from the
                 ball: a shot blocked by the keeper or deflected usually goes there.
*/
Vec2 computeFollowUpSpot(const GameView & view)
{
  const double far_side = (view.ball.y < ZERO) ? POSITIVE_SIDE : NEGATIVE_SIDE;
  Vec2 spot;
  spot.x = view.other_goal.x - view.attack_sign * FOLLOW_UP_BACK;
  spot.y = view.other_goal.y + far_side * FOLLOW_UP_Y;
  return spot;
}

/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Summary: Checks whether the ball is close to their goal, where the defender follows up.
Input: view - the game
Output: true if the ball is closer than FOLLOW_UP_ZONE to their goal line and outside their area
Additional info: A ball inside their area may not be touched (rule 4): the striker waits for it at
                 the rebound point, so this is
                 false there and neither plays it.
*/
bool isBallInFollowUpZone(const GameView & view)
{
  const double distance_to_goal_line = view.attack_sign * (view.other_goal.x - view.ball.x);
  const bool close_to_goal = distance_to_goal_line < FOLLOW_UP_ZONE;
  return close_to_goal && !isInsideRect(view.ball, view.other_area, ZERO);
}

/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Summary: Checks whether a team-mate is clearly closer to the ball than my robot.
Input: view - the game
Output: true if a team-mate is closer to the ball than my robot by more than FOLLOW_UP_MARGIN
Additional info: The same test seen from the other robot is amIClearlyCloser, so the striker and
                 the defender always agree on which of them plays the ball.
*/
bool isTeammateClearlyCloser(const GameView & view)
{
  const double my_distance = computeDistance(getPosition(view.me), view.ball);
  bool closer = false;

  for (const Vec2 & teammate : view.teammates)
  {
    closer = closer || computeDistance(teammate, view.ball) + FOLLOW_UP_MARGIN < my_distance;
  } // for

  return closer;
}

/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Summary: Checks whether my robot is clearly closer to the ball than every team-mate.
Input: view - the game
Output: true if my robot is closer to the ball than every team-mate by more than FOLLOW_UP_MARGIN
Additional info: none
*/
bool amIClearlyCloser(const GameView & view)
{
  const double my_distance = computeDistance(getPosition(view.me), view.ball);
  bool closer = true;

  for (const Vec2 & teammate : view.teammates)
  {
    closer = closer && my_distance + FOLLOW_UP_MARGIN < computeDistance(teammate, view.ball);
  } // for

  return closer;
}

}  // namespace team
