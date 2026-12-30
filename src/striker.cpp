/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: Implementation of the striker (see striker.hpp).
*/

#include "striker.hpp"

#include <algorithm>
#include <cmath>

#include "ball_pusher.hpp"
#include "roles.hpp"

namespace team
{

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Drives towards a point as fast as allowed.
Input: robot - my pose; target - the point [m]; max_speed - speed cap [m/s]; max_turn - turning cap [rad/s]
Output: omega = 3 e (limited to +-max_turn), v = max_speed max(0, cos e), e = heading error to the point
Additional info: The robot is never stopped to turn: with a small error it drives a curve at almost
                 full speed, with a large one it turns quickly while slowing down.
*/
RobotVelocity steerFast(const Pose & robot, const Vec2 & target, double max_speed, double max_turn)
{
  const double error = wrapAngle(std::atan2(target.y - robot.y, target.x - robot.x) - robot.theta);
  RobotVelocity command;

  command.omega = std::max(-max_turn, std::min(ANGULAR_GAIN * error, max_turn));
  command.v = max_speed * std::max(ZERO, std::cos(error));

  return command;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Drives towards a point as fast as allowed, bending round the other robots.
Input: robot - my pose; target - the point [m]; others - the other robots [m];
       max_speed - speed cap [m/s]; max_turn - turning cap [rad/s]
Output: (v, omega) as in steerFast, towards the direction of the potential function
Additional info: The direction is tau = -grad U of the potential function of chapter 5,
                 U = gamma^k / beta (see followPotentialField):
                   tau ~ k (G - X) / gamma + sum over the robots closer than INFLUENCE_DISTANCE of
                         (X - O_i) / beta_i
                 The robot follows that direction at full speed instead of slowing down near the point.
*/
RobotVelocity steerAround(
  const Pose & robot, const Vec2 & target, const std::vector<Vec2> & others, double max_speed, double max_turn)
{
  const Vec2 position = getPosition(robot);
  const double distance = computeDistance(position, target);
  const double gamma = std::max(distance * distance, SMALLEST_BETA);
  Vec2 direction;

  // the goal: k (G - X) / gamma
  direction.x = NAVIGATION_EXPONENT * (target.x - position.x) / gamma;
  direction.y = NAVIGATION_EXPONENT * (target.y - position.y) / gamma;

  // every other robot closer than INFLUENCE_DISTANCE: (X - O_i) / beta_i
  for (const Vec2 & other : others)
  {
    const double rho = computeDistance(position, other);
    if (rho < INFLUENCE_DISTANCE)
    {
      const double beta = std::max(rho * rho - ENCIRCLING_DISTANCE * ENCIRCLING_DISTANCE, SMALLEST_BETA);
      direction.x += (position.x - other.x) / beta;
      direction.y += (position.y - other.y) / beta;
    } // if
  } // for

  Vec2 heading_point;
  heading_point.x = position.x + direction.x;
  heading_point.y = position.y + direction.y;
  return steerFast(robot, heading_point, max_speed, max_turn);
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Checks whether the striker may play the ball where it lies.
Input: view - the game; penalty_rule - true if the striker may not enter their penalty area (rule 4)
Output: true if the ball is in my penalty area (rule 5), in theirs (rule 4) or past their goal line
Additional info: none
*/
bool isBallOutOfPlay(const GameView & view, bool penalty_rule)
{
  const bool in_their_area = penalty_rule && isInsideRect(view.ball, view.other_area, ZERO);
  const bool in_my_area = isInsideRect(view.ball, view.own_area, ZERO);
  const bool past_their_line = view.attack_sign * (view.ball.x - view.other_goal.x) > ZERO;
  return in_their_area || in_my_area || past_their_line;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Constructor.
Input: settings - the speeds, tuned at the field
Output: none
Additional info: The striker starts in BEHIND.
*/
Striker::Striker(const Settings & settings)
: settings_(settings),
  mode_(StrikerMode::BEHIND),
  shooting_(false),
  stopped_(false),
  progress_point_(),
  progress_ball_(),
  progress_time_(ZERO),
  back_time_(ZERO),
  ball_last_(),
  ball_velocity_(),
  ball_seen_(false),
  side_(ZERO),
  run_time_(ZERO),
  cutback_(false),
  open_corner_(false),
  shot_aim_(),
  escape_time_(ZERO),
  escape_turn_(ZERO)
{
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: What the striker is doing.
Input: none
Output: BEHIND, DRIBBLE, SHOT, WAIT or BACK
Additional info: The bridge allows the shot speed only in SHOT.
*/
std::string Striker::getStateName() const
{
  std::string name = NAME_BEHIND;

  // the name of the mode
  if (mode_ == StrikerMode::DRIBBLE)
  {
    name = NAME_DRIBBLE;
  }
  else if (mode_ == StrikerMode::WAIT)
  {
    name = NAME_WAIT;
  }
  else if (mode_ == StrikerMode::BACK)
  {
    name = NAME_BACK;
  }
  else if (mode_ == StrikerMode::SHOT)
  {
    name = NAME_SHOT;
  } // if-else

  return name;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Whether the safety rules stopped the robot in the last step.
Input: none
Output: true if they did
Additional info: none
*/
bool Striker::wasStopped() const
{
  return stopped_;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: One control step of the striker.
Input: view - the game as seen in this step
Output: (v, omega) of my robot
Additional info: 1. Ball in a penalty area or past their goal line: WAIT outside the area in front of it.
                 2. BACK still running: drive backwards and turn.
                 3. Otherwise play the ball (playBall): dribble, or shoot when a shot can score.
                 Then the safety rules, and the check that the robot makes progress.
*/
RobotVelocity Striker::step(const GameView & view)
{
  std::vector<Rect> forbidden = {view.own_area};
  RobotVelocity command;

  trackBall(view);
  if (settings_.penalty_rule)
  {
    forbidden.push_back(view.other_area);
  } // if

  // choose what to do
  if (isBallOutOfPlay(view, settings_.penalty_rule))
  {
    mode_ = StrikerMode::WAIT;
    back_time_ = ZERO;
    const bool in_my_area = isInsideRect(view.ball, view.own_area, ZERO);
    Vec2 point;
    if (in_my_area)
    {
      point.x = (view.attack_sign > ZERO) ? view.own_area.x_max + WAIT_GAP : view.own_area.x_min - WAIT_GAP;
    }
    else
    {
      point.x = (view.attack_sign > ZERO) ? view.other_area.x_min - WAIT_GAP : view.other_area.x_max + WAIT_GAP;
    } // if-else
    point.y = std::max(-WAIT_MAX_Y, std::min(view.ball.y, WAIT_MAX_Y));
    command = waitAt(view, point, forbidden);
  }
  else if (back_time_ > ZERO)
  {
    mode_ = StrikerMode::BACK;
    back_time_ -= CONTROL_PERIOD;
    command.v = -BACK_SPEED;
    command.omega = BACK_TURN;
  }
  else
  {
    command = playBall(view, forbidden);
  } // if-else

  command = applyRules(view, forbidden, command);
  watchProgress(view, command);

  return command;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Plays the ball: get behind it, dribble and shoot.
Input: view - the game; forbidden - areas the robot must not enter
Output: (v, omega)
Additional info: aim = computeAim. Tactic cutback (switch): a ball in the corner beside their area is
                 aimed at the cutback point in front of the area instead (no shot from the corner).
                 If the aim is not turned (no wall in the way, no cutback), findScoringAim checks
                 whether a shot can score from here and gives the open aim for it.
                 SHOT (started): keep driving at the shot speed through the ball while it is in front.
                 Lined up (or dribbling with the ball in front):
                   a shot can score and the robot faces the shot within shot_angle_deg: SHOT at
                   once, from where the robot is (no backing off); facing further off, the dribble
                   goes on and turns the robot onto the shot line first (no stopping);
                   otherwise: DRIBBLE, with a soft touch.
                 Otherwise: BEHIND.
*/
RobotVelocity Striker::playBall(const GameView & view, const std::vector<Rect> & forbidden)
{
  bool turned = false;
  Vec2 aim = computeAim(view, turned);
  bool can_score = false;
  // tactic cutback: a ball in the corner beside their area is first dribbled back out in front of it
  bool in_corner = false;
  const Vec2 cutback_point = computeCutbackPoint(view, in_corner);
  cutback_ = settings_.cutback && in_corner;
  if (cutback_)
  {
    aim = cutback_point;
    turned = true;
  } // if
  if (!turned)
  {
    aim = findScoringAim(view, aim, can_score);
  } // if

  const LinePlace place = computeLinePlace(view.me, view.ball, aim);
  const Vec2 ball_in_robot = convertToRobotFrame(view.me, view.ball);
  const double distance = computeDistance(getPosition(view.me), view.ball);
  const bool ball_in_front = ball_in_robot.x > ZERO && ball_in_robot.x < FRONT_AHEAD &&
    std::fabs(ball_in_robot.y) < FRONT_SIDE && std::fabs(place.heading_error) < FRONT_HEADING;
  const bool ball_ahead_of_shot = ball_in_robot.x > ZERO && ball_in_robot.x < SHOT_FRONT_AHEAD &&
    std::fabs(ball_in_robot.y) < SHOT_FRONT_SIDE;
  const double line_across = turned ? WALL_LINE_ACROSS : LINE_ACROSS;
  const bool lined_up = place.along < -BEHIND_MIN && std::fabs(place.across) < line_across &&
    std::fabs(place.heading_error) < LINE_HEADING && distance < LINE_RANGE;
  const bool ready = lined_up || (mode_ == StrikerMode::DRIBBLE && ball_in_front);
  RobotVelocity command;

  shooting_ = false;
  // what to do with the ball
  if (mode_ == StrikerMode::SHOT && ball_ahead_of_shot)
  {
    shooting_ = true;
    command = pushBall(view, shot_aim_, settings_.shoot_speed, false);
  }
  else if (can_score && ready && std::fabs(place.heading_error) < settings_.shot_start_heading)
  {
    mode_ = StrikerMode::SHOT;
    shooting_ = true;
    shot_aim_ = aim;
    command = pushBall(view, shot_aim_, settings_.shoot_speed, false);
  }
  else if (ready)
  {
    mode_ = StrikerMode::DRIBBLE;
    command = pushBall(view, aim, settings_.dribble_speed, turned);
  }
  else
  {
    mode_ = StrikerMode::BEHIND;
    command = getBehindBall(view, aim, forbidden);
  } // if-else

  return command;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Checks whether a shot from where the ball lies can score, and at which aim.
Input: view - the game; base_aim - the aim of computeAim [m]; can_score - set here
Output: the aim for the shot (base_aim if no shot can score)
Additional info: Three aims are tried on their goal line: base_aim, then SCORE_AIM_Y to each side of the
                 goal centre (inside the posts). An aim can score if
                   - no robot is closer than SHOT_ROOM to the ball path (computePathRoom), and
                   - the ball rolls far enough: the robot has to stop in front of their area (rule 4),
                     so the ball rolls the rest alone; that roll, at least the distance to the aim minus
                     LONGEST_PUSH, has to be less than ball_roll * shot speed - GOAL_OVER
                     (computeFreeRoll; ball_roll is measured at the field, SHOT RESULT line).
                 The first aim that can score is taken. Within LAST_CHANCE_ZONE of their goal line
                 (just in front of their area) the roll is not checked: a dribble would only push the
                 ball into their area, where the robot may not follow, so it shoots anyway.
                 Tactic keeper_aim (switch): with an opponent in front of their goal (findKeeper),
                 the corner KEEPER_AIM_Y away from it is tried first, then the base aim, then the
                 keeper's side.
*/
Vec2 Striker::findScoringAim(const GameView & view, const Vec2 & base_aim, bool & can_score)
{
  const double reach = settings_.ball_roll * settings_.shoot_speed - GOAL_OVER;
  std::vector<Vec2> aims = {base_aim, view.other_goal, view.other_goal};
  aims[1].y = view.other_goal.y + SCORE_AIM_Y;
  aims[2].y = view.other_goal.y - SCORE_AIM_Y;

  // tactic keeper_aim: with a keeper in front of their goal, the corner away from it comes first
  bool keeper_found = false;
  const Vec2 keeper = findKeeper(view, keeper_found);
  const bool use_keeper = settings_.keeper_aim && keeper_found;
  if (use_keeper)
  {
    const double open_side = (keeper.y >= view.other_goal.y) ? RIGHT_SIDE : LEFT_SIDE;
    Vec2 open_corner = view.other_goal;
    open_corner.y = view.other_goal.y + open_side * KEEPER_AIM_Y;
    Vec2 keeper_side = view.other_goal;
    keeper_side.y = view.other_goal.y - open_side * SCORE_AIM_Y;
    aims = {open_corner, base_aim, keeper_side};
  } // if

  Vec2 chosen = base_aim;
  can_score = false;
  open_corner_ = false;

  const bool last_chance = view.attack_sign * (view.other_goal.x - view.ball.x) < LAST_CHANCE_ZONE;

  for (size_t index = 0; index < aims.size(); ++index)
  {
    const double free_roll = computeFreeRoll(view, aims[index], settings_.shoot_speed);
    const double roll = std::max(free_roll, computeDistance(view.ball, aims[index]) - LONGEST_PUSH);
    const bool open = computePathRoom(view.ball, aims[index], view.others) > SHOT_ROOM;
    const bool reaches = free_roll >= ZERO && (roll < reach || last_chance);
    if (!can_score && open && reaches)
    {
      chosen = aims[index];
      can_score = true;
      open_corner_ = use_keeper && index == static_cast<size_t>(FIRST_INDEX);
    } // if
  } // for

  return chosen;
}

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: Tactic keeper_aim: finds the goalkeeper of the other team, the opponent in front of their goal.
Input: view - the game; found - set to true if there is one
Output: the position of the keeper [m] (meaningless if found is false)
Additional info: The keeper is the opponent closest to the centre of their goal line, if it is at most
                 KEEPER_ZONE from it.
*/
Vec2 Striker::findKeeper(const GameView & view, bool & found) const
{
  Vec2 keeper;
  double closest = KEEPER_ZONE;
  found = false;

  for (const Vec2 & opponent : view.opponents)
  {
    const double distance = computeDistance(opponent, view.other_goal);
    if (distance < closest)
    {
      closest = distance;
      keeper = opponent;
      found = true;
    } // if
  } // for

  return keeper;
}

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: Tactic cutback: a ball in the corner beside their penalty area is first pulled back out in front
         of the area.
Input: view - the game; in_corner - set to true if the ball is in that corner
Output: the cutback point [m] (meaningless if in_corner is false)
Additional info: The corner is the part of the field beside their area: the ball is closer to their
                 goal line than the front edge of the area (less CUTBACK_MARGIN) and further to the
                 side than the area. A shot from there has to go in at 60-80 degrees and the robot
                 cannot follow the ball into the area. So the ball is dribbled to the cutback point
                   C = (front edge - CUTBACK_DISTANCE towards the centre line,
                        goal centre + CUTBACK_SIDE on the side of the ball),
                 and from there the normal shot takes over.
*/
Vec2 Striker::computeCutbackPoint(const GameView & view, bool & in_corner) const
{
  const double front_edge = (view.attack_sign > ZERO) ? view.other_area.x_min : view.other_area.x_max;
  const bool deep = view.attack_sign * (view.ball.x - front_edge) > -CUTBACK_MARGIN;
  const bool beside = view.ball.y > view.other_area.y_max || view.ball.y < view.other_area.y_min;
  const double ball_side = (view.ball.y >= view.other_goal.y) ? LEFT_SIDE : RIGHT_SIDE;
  Vec2 cutback_point;

  in_corner = deep && beside;
  cutback_point.x = front_edge - view.attack_sign * CUTBACK_DISTANCE;
  cutback_point.y = view.other_goal.y + ball_side * CUTBACK_SIDE;
  return cutback_point;
}

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: Moves the ball to an aim with the striker's movement (used by the keeper and the defender).
Input: view - the game; aim - where the ball should go [m]; speed - push speed [m/s];
       forbidden - areas the robot must not enter
Output: (v, omega)
Additional info: The same ball handling as the striker, without shots or tactics: lined up behind the
                 ball (or already pushing it with the ball in front) it pushes the ball along the
                 line to the aim (pushBall), otherwise it goes round the rolling ball to get behind it
                 (getBehindBall). A turned aim (along_wall) allows a wider line-up, since a ball near a
                 wall or my goal line has little room behind it. The safety rules, the turn away from
                 robots and the stuck check (BACK) work as for the striker.
*/
RobotVelocity Striker::carryBall(
  const GameView & view, const Vec2 & aim, double speed, const std::vector<Rect> & forbidden, bool along_wall)
{
  trackBall(view);
  cutback_ = false;
  open_corner_ = false;
  shooting_ = false;
  const LinePlace place = computeLinePlace(view.me, view.ball, aim);
  const Vec2 ball_in_robot = convertToRobotFrame(view.me, view.ball);
  const double distance = computeDistance(getPosition(view.me), view.ball);
  const bool ball_in_front = ball_in_robot.x > ZERO && ball_in_robot.x < FRONT_AHEAD &&
    std::fabs(ball_in_robot.y) < FRONT_SIDE && std::fabs(place.heading_error) < FRONT_HEADING;
  const double line_across = along_wall ? WALL_LINE_ACROSS : LINE_ACROSS;
  const bool lined_up = place.along < -BEHIND_MIN && std::fabs(place.across) < line_across &&
    std::fabs(place.heading_error) < LINE_HEADING && distance < LINE_RANGE;
  RobotVelocity command;

  // back off, push the ball, or get behind it
  if (back_time_ > ZERO)
  {
    mode_ = StrikerMode::BACK;
    back_time_ -= CONTROL_PERIOD;
    command.v = -BACK_SPEED;
    command.omega = BACK_TURN;
  }
  else if (lined_up || (mode_ == StrikerMode::DRIBBLE && ball_in_front))
  {
    mode_ = StrikerMode::DRIBBLE;
    command = pushBall(view, aim, speed, along_wall);
  }
  else
  {
    mode_ = StrikerMode::BEHIND;
    command = getBehindBall(view, aim, forbidden);
  } // if-else

  command = applyRules(view, forbidden, command);
  watchProgress(view, command);
  return command;
}

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: Drives to a point and waits there facing the ball (used by the keeper and the defender).
Input: view - the game; point - where to wait [m]; forbidden - areas the robot must not enter
Output: (v, omega)
Additional info: waitAt (slows down on arrival, bends round robots, turns to face the ball), then the
                 safety rules. Waiting is not playing, so the stuck check never starts BACK here.
*/
RobotVelocity Striker::holdPoint(const GameView & view, const Vec2 & point, const std::vector<Rect> & forbidden)
{
  trackBall(view);
  cutback_ = false;
  open_corner_ = false;
  shooting_ = false;
  mode_ = StrikerMode::WAIT;
  back_time_ = ZERO;
  RobotVelocity command = waitAt(view, point, forbidden);

  command = applyRules(view, forbidden, command);
  watchProgress(view, command);
  return command;
}

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: Runs a command of another role through the striker's safety rules (used by the keeper).
Input: view - the game; command - (v, omega) wanted; forbidden - areas the robot must not enter
Output: (v, omega) after the safety rules
Additional info: Counts as waiting (no turn away from robots, no stuck check), like holdPoint.
*/
RobotVelocity Striker::driveSafely(const GameView & view, RobotVelocity command, const std::vector<Rect> & forbidden)
{
  trackBall(view);
  cutback_ = false;
  open_corner_ = false;
  shooting_ = false;
  mode_ = StrikerMode::WAIT;
  back_time_ = ZERO;

  command = applyRules(view, forbidden, command);
  watchProgress(view, command);
  return command;
}

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: Whether the robot is backing off after getting stuck (for the state name of the other roles).
Input: none
Output: true in BACK
Additional info: none
*/
bool Striker::isBackingOff() const
{
  return mode_ == StrikerMode::BACK;
}

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: The measured velocity of the ball (for the keeper).
Input: none
Output: the filtered velocity of the ball [m/s] (trackBall)
Additional info: none
*/
Vec2 Striker::getBallVelocity() const
{
  return ball_velocity_;
}

/*
Date: 22.12.2026
Developed by: Ömer Kayra Bekar
Summary: A note for the log about the aim, while a tactic is in use.
Input: none
Output: LOG_CUTBACK during a cutback, LOG_OPEN_CORNER while aiming away from their keeper, else empty
Additional info: The state name itself stays BEHIND, DRIBBLE, SHOT, ... (the bridge reads it).
*/
std::string Striker::getAimNote() const
{
  std::string note;
  if (cutback_)
  {
    note = LOG_CUTBACK;
  }
  else if (open_corner_)
  {
    note = LOG_OPEN_CORNER;
  } // if-else if
  return note;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Measures the velocity of the ball.
Input: view - the game
Output: none (ball_velocity_ is updated)
Additional info: raw = (ball - ball_last) / CONTROL_PERIOD, then a first order low-pass filter with the
                 time constant BALL_VELOCITY_TAU:
                   velocity <- velocity + a (raw - velocity),  a = T / (BALL_VELOCITY_TAU + T)
                 A jump faster than BALL_JUMP_SPEED (the ball was put back by hand, a wrong camera
                 frame) is not a velocity: the filter is not fed with it.
*/
void Striker::trackBall(const GameView & view)
{
  Vec2 raw;
  raw.x = (view.ball.x - ball_last_.x) / CONTROL_PERIOD;
  raw.y = (view.ball.y - ball_last_.y) / CONTROL_PERIOD;
  const bool jump = std::hypot(raw.x, raw.y) > BALL_JUMP_SPEED;
  const double gain = CONTROL_PERIOD / (BALL_VELOCITY_TAU + CONTROL_PERIOD);

  // feed the filter, or start it again after a jump
  if (ball_seen_ && !jump)
  {
    ball_velocity_.x += gain * (raw.x - ball_velocity_.x);
    ball_velocity_.y += gain * (raw.y - ball_velocity_.y);
  }
  else
  {
    ball_velocity_ = Vec2();
  } // if-else

  ball_last_ = view.ball;
  ball_seen_ = true;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Where the ball will be when my robot gets there.
Input: view - the game
Output: the predicted ball [m]
Additional info: P = B + V t, t = distance to the ball / approach speed, at most BALL_LOOKAHEAD_TIME.
                 A ball slower than BALL_STILL_SPEED counts as lying still (camera noise). P is kept
                 inside the field.
*/
Vec2 Striker::predictBall(const GameView & view) const
{
  const double speed = std::hypot(ball_velocity_.x, ball_velocity_.y);
  const double reach_time = computeDistance(getPosition(view.me), view.ball) / settings_.approach_speed;
  const double time = (speed > BALL_STILL_SPEED) ? std::min(reach_time, BALL_LOOKAHEAD_TIME) : ZERO;
  Vec2 predicted;

  predicted.x = view.ball.x + ball_velocity_.x * time;
  predicted.y = view.ball.y + ball_velocity_.y * time;
  return clampToField(predicted, BALL_RADIUS);
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Where the ball should go.
Input: view - the game; turned - set here: true if the aim had to be turned away from their goal
Output: the aim point [m]
Additional info: The aim is on their goal line: the centre, moved towards the side of the ball by
                 AIM_FOLLOW of its height, at most AIM_MAX_Y (inside the posts).
                 The robot has to be able to stand behind the ball for that push: the point
                 STAND_BACK behind it must be inside the field (WALL_MARGIN) and outside the areas.
                 For a ball at a wall or in a corner it is not, so the direction is turned in steps of
                 AIM_TURN_STEP, to both sides (0, +1, -1, +2, -2, ... up to AIM_TURN_STEPS), until the
                 robot can stand behind the ball: the smallest turn that works. Next to a side wall
                 that is a push along the wall. The aim is then AIM_TURNED_LENGTH along that direction.
*/
Vec2 Striker::computeAim(const GameView & view, bool & turned) const
{
  Vec2 goal_aim;
  goal_aim.x = view.other_goal.x;
  goal_aim.y = view.other_goal.y +
    std::max(-AIM_MAX_Y, std::min(AIM_FOLLOW * (view.ball.y - view.other_goal.y), AIM_MAX_Y));
  const Vec2 base = computeUnitVector(view.ball, goal_aim);
  const double base_angle = std::atan2(base.y, base.x);
  const std::vector<Rect> areas = {view.own_area, view.other_area};
  Vec2 aim = goal_aim;
  bool found = false;
  turned = false;

  // try 0, +1, -1, +2, -2, ... steps: the smallest turn that works
  for (int step = FIRST_INDEX; step <= TWO * AIM_TURN_STEPS && !found; ++step)
  {
    const double size = (step + ONE_STEP) / TWO_STEPS;
    const double sign = (step % TWO_STEPS == ONE_STEP) ? ONE : -ONE;
    const double angle = base_angle + sign * size * AIM_TURN_STEP;
    Vec2 stand;
    stand.x = view.ball.x - STAND_BACK * std::cos(angle);
    stand.y = view.ball.y - STAND_BACK * std::sin(angle);
    bool outside_areas = true;
    for (const Rect & area : areas)
    {
      outside_areas = outside_areas && !isInsideRect(stand, area, STAND_MARGIN);
    } // for
    found = computeDistance(stand, clampToField(stand)) < TINY_DISTANCE && outside_areas;
    if (found && step > FIRST_INDEX)
    {
      aim.x = view.ball.x + AIM_TURNED_LENGTH * std::cos(angle);
      aim.y = view.ball.y + AIM_TURNED_LENGTH * std::sin(angle);
      turned = true;
    } // if
  } // for

  return aim;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Drives to the point behind the ball.
Input: view - the game; aim - where the ball should go [m]; forbidden - areas the robot must not enter
Output: (v, omega)
Additional info: B is where the ball will be when the robot gets there (predictBall), u points from B
                 to the aim, along and across are the robot place along u and n (computeLinePlace).
                 Behind the ball (along < -BEHIND_MIN): drive to the lead-in point on the line,
                 LEAD_IN ahead of the robot but never past the contact point, so the robot joins the
                 line at a shallow angle and drives straight on into the ball.
                 Otherwise go round the ball on a circle of radius AROUND_RADIUS:
                   phi = angle of the robot round B, measured from -u (0 = right behind the ball),
                   the next point is on the circle at |phi| - AROUND_STEP (at least 0), so the robot
                   moves round the ball towards its back side without touching it.
                 The side (sign of phi) is kept once chosen; it changes only when the robot is
                 clearly on the other side (|phi| < pi - SIDE_SWITCH_ANGLE there) or the point is
                 outside the field. This is what stops the robot from turning back and forth while
                 the ball rolls. The point is moved into the field and out of the areas, and the way
                 goes round the areas. Full speed all the time, bending round other robots
                 (steerAround). A robot already at the point turns to face the aim.
*/
RobotVelocity Striker::getBehindBall(
  const GameView & view, const Vec2 & aim, const std::vector<Rect> & forbidden)
{
  const Vec2 ball = predictBall(view);
  const Vec2 u = computeUnitVector(ball, aim);
  const LinePlace place = computeLinePlace(view.me, ball, aim);
  Vec2 target;

  // on the line behind the ball, or round the ball first
  if (place.along < -BEHIND_MIN)
  {
    const double lead_in = std::min(place.along + LEAD_IN, -(ROBOT_BALL_CONTACT + CONTACT_SLACK));
    target.x = ball.x + lead_in * u.x;
    target.y = ball.y + lead_in * u.y;
    side_ = ZERO;
  }
  else
  {
    // angle of the robot round the ball, from the back direction -u
    const double dx = view.me.x - ball.x;
    const double dy = view.me.y - ball.y;
    const double back_x = -u.x;
    const double back_y = -u.y;
    const double phi = std::atan2(back_x * dy - back_y * dx, back_x * dx + back_y * dy);
    const double phi_side = (phi >= ZERO) ? LEFT_SIDE : RIGHT_SIDE;

    // keep the side; change it only when the robot is clearly on the other side
    const bool other_side = side_ != ZERO && phi_side != side_;
    if (side_ == ZERO || (other_side && std::fabs(phi) < PI - SIDE_SWITCH_ANGLE))
    {
      side_ = phi_side;
    } // if

    // the next point on the circle, one step closer to the back of the ball
    double around = side_ * phi;
    if (around < ZERO)
    {
      around += TWO * PI;
    } // if
    const double next_angle = side_ * std::max(ZERO, around - AROUND_STEP);
    target.x = ball.x + AROUND_RADIUS * (back_x * std::cos(next_angle) - back_y * std::sin(next_angle));
    target.y = ball.y + AROUND_RADIUS * (back_x * std::sin(next_angle) + back_y * std::cos(next_angle));

    // that side is blocked by a wall: go round the other side
    if (computeDistance(target, clampToField(target)) > TINY_DISTANCE)
    {
      side_ = -side_;
    } // if
  } // if-else

  target = makeReachable(target, forbidden, STAND_MARGIN);
  RobotVelocity command;

  // already at the point (it was moved out of a wall or an area): turn to face the aim; otherwise drive
  if (computeDistance(getPosition(view.me), target) < AT_POINT_TOLERANCE)
  {
    command = turnToHeading(view.me, std::atan2(u.y, u.x), settings_.turn_speed);
  }
  else
  {
    const Vec2 next = routeAroundAreas(getPosition(view.me), target, forbidden);
    command = steerAround(view.me, next, view.others, settings_.approach_speed, settings_.turn_speed);
  } // if-else

  return command;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Pushes the ball towards the aim.
Input: view - the game; aim - where the ball should go [m]; speed - push speed [m/s];
       along_wall - true if the aim was turned away from their goal (a ball at a wall)
Output: (v, omega)
Additional info: u points from the ball B to the aim. Until the robot touches the ball it steers at the
                 point of the line B + s u that is PURSUIT_LOOKAHEAD ahead of the robot (pure pursuit; s at
                 least -ROBOT_BALL_CONTACT, the contact point), so a robot a few cm to the side of the line
                 is brought onto it smoothly and hits the ball in the middle. (Modified 23.12: it steered
                 at the contact point itself, which is centimetres away just before the touch, so tiny
                 sideways offsets swung omega: the small jitter just before the ball.) While touching (and with a turned aim) it
                 steers at A = B + PUSH_AHEAD u, straight along the line. The steering point is kept
                 WALL_STEER_MARGIN inside the walls. A dribble slows down to TOUCH_SPEED + TOUCH_GAIN
                 gap just before it touches the ball (soft touch); a shot does not. A shot that is
                 pushing the ball turns at most SHOT_MAX_TURN, so it drives straight through the ball.
*/
RobotVelocity Striker::pushBall(const GameView & view, const Vec2 & aim, double speed, bool along_wall) const
{
  const Vec2 u = computeUnitVector(view.ball, aim);
  const double gap = computeDistance(getPosition(view.me), view.ball) - ROBOT_BALL_CONTACT;
  const bool touching = gap < CONTACT_SLACK;
  // where the robot is along the push line (negative: behind the ball centre)
  const double along = (view.me.x - view.ball.x) * u.x + (view.me.y - view.ball.y) * u.y;
  // before the touch: pure pursuit on the push line, PURSUIT_LOOKAHEAD ahead of the robot, at least the
  // contact point (no jitter just before the touch); touching: PUSH_AHEAD beyond the ball
  const double pursuit = std::max(along + PURSUIT_LOOKAHEAD, -ROBOT_BALL_CONTACT);
  const double ahead = (touching || along_wall) ? std::max(PUSH_AHEAD, pursuit) : std::min(pursuit, PUSH_AHEAD);
  Vec2 steer_point;

  steer_point.x = view.ball.x + ahead * u.x;
  steer_point.y = view.ball.y + ahead * u.y;
  // near a wall the robot stays inside the field (it cannot get behind the middle of the ball)
  steer_point = clampToField(steer_point, WALL_STEER_MARGIN);

  // dribbling: touch the ball softly, so it is not kicked away (a shot hits it at full speed)
  double limit = speed;
  if (speed < settings_.shoot_speed && !touching)
  {
    limit = std::min(speed, TOUCH_SPEED + TOUCH_GAIN * gap);
  } // if

  // a shot that is already pushing the ball goes straight: only a gentle correction of the direction
  const bool straight = speed >= settings_.shoot_speed && touching;
  const double max_turn = straight ? std::min(SHOT_MAX_TURN, settings_.turn_speed) : settings_.turn_speed;

  return steerFast(view.me, steer_point, limit, max_turn);
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Waits at a point, facing the ball.
Input: view - the game; point - where to wait [m]; forbidden - areas the robot must not enter
Output: (v, omega)
Additional info: Drives there (slowing down at the end) and, within WAIT_TOLERANCE of it, turns to face
                 the ball.
*/
RobotVelocity Striker::waitAt(const GameView & view, const Vec2 & point, const std::vector<Rect> & forbidden) const
{
  const Vec2 target = makeReachable(point, forbidden);
  const double distance = computeDistance(getPosition(view.me), target);
  RobotVelocity command;

  // drive to the point, or face the ball when near it (an exact stop is not needed to wait)
  if (distance > WAIT_TOLERANCE)
  {
    const Vec2 next = routeAroundAreas(getPosition(view.me), target, forbidden);
    command = steerAround(
      view.me, next, view.others, computeArrivalSpeed(distance, settings_.approach_speed), settings_.turn_speed);
  }
  else
  {
    command = turnToHeading(
      view.me, std::atan2(view.ball.y - view.me.y, view.ball.x - view.me.x), settings_.turn_speed);
  } // if-else

  return command;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: The safety rules, with a turn away from a robot in the way that is kept up for a while.
Input: view - the game; forbidden - areas the robot must not enter; command - (v, omega)
Output: the safe command
Additional info: Rules 2, 4 and 5 (applySafetyRules). A robot in the zone of rule 2 in front of my
                 robot is turned away from for ESCAPE_TIME, driving at ESCAPE_FORWARD_SPEED, so the
                 robot gets round it instead of waiting. Backing off (v < 0) is left as it is.
*/
RobotVelocity Striker::applyRules(const GameView & view, const std::vector<Rect> & forbidden, RobotVelocity command)
{
  double side = ZERO;
  const bool robot_in_way = mode_ != StrikerMode::WAIT && findRobotAhead(view.me, view.others, side);

  // an escape that has started goes on, a new one starts when a robot is in the way
  if (escape_time_ > ZERO)
  {
    escape_time_ -= CONTROL_PERIOD;
    command.v = ESCAPE_FORWARD_SPEED;
    command.omega = escape_turn_;
  }
  else if (robot_in_way && command.v >= ZERO)
  {
    escape_time_ = ESCAPE_TIME;
    escape_turn_ = turnAwayFrom(side, settings_.turn_speed).omega;
    command.v = ZERO;
    command.omega = escape_turn_;
  } // if-else

  stopped_ = applySafetyRules(view.me, view.others, forbidden, command);
  return command;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Watches whether anything happens while the robot plays the ball.
Input: view - the game; command - the command of this step (not used)
Output: none
Additional info: While the robot plays the ball (BEHIND, DRIBBLE, SHOT), the robot or the ball has to move
                 STUCK_MOVE within STUCK_TIME. If neither does (a ball against a wall, the wall check
                 of the bridge, a point it cannot reach), it backs off for BACK_TIME (BACK) and tries
                 again. Not during the first START_GRACE_TIME, while the bridge waits before it starts.
*/
void Striker::watchProgress(const GameView & view, const RobotVelocity & /*command*/)
{
  const Vec2 position = getPosition(view.me);
  const bool playing = mode_ == StrikerMode::BEHIND || mode_ == StrikerMode::DRIBBLE ||
    mode_ == StrikerMode::SHOT;
  const bool moved = computeDistance(position, progress_point_) > STUCK_MOVE ||
    computeDistance(view.ball, progress_ball_) > STUCK_MOVE;

  // the first seconds the bridge holds the robot still before it starts: not a stuck robot
  run_time_ += CONTROL_PERIOD;
  const bool starting = run_time_ < START_GRACE_TIME;

  // the robot or the ball moved, or the robot is not playing: start watching again from here
  if (!playing || moved || starting)
  {
    progress_point_ = position;
    progress_ball_ = view.ball;
    progress_time_ = ZERO;
  }
  else
  {
    progress_time_ += CONTROL_PERIOD;
  } // if-else

  if (progress_time_ > STUCK_TIME)
  {
    back_time_ = BACK_TIME;
    progress_time_ = ZERO;
  } // if
}

}  // namespace team
