/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: Implementation of the motion rules (see motion.hpp).
*/

#include "motion.hpp"

#include <algorithm>
#include <cmath>

namespace team
{

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Smallest gap between my robot body and the body of another robot.
Input: position - my robot centre [m]; others - centres of the other robots [m]
Output: distance between the centres minus two robot radii [m] (NO_ROBOT_ROOM if there is no robot)
Additional info: none
*/
double computeClearance(const Vec2 & position, const std::vector<Vec2> & others)
{
  double clearance = NO_ROBOT_ROOM;

  for (const Vec2 & other : others)
  {
    clearance = std::min(clearance, computeDistance(position, other) - ENCIRCLING_DISTANCE);
  } // for

  return clearance;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: How deep a point is in the forbidden areas.
Input: position - a robot centre [m]; forbidden - the areas this robot must not enter
Output: the largest depth inside an area grown by AREA_MARGIN [m] (zero or less outside all areas)
Additional info: none
*/
double computeForbiddenDepth(const Vec2 & position, const std::vector<Rect> & forbidden)
{
  double depth = ZERO;

  for (const Rect & area : forbidden)
  {
    depth = std::max(depth, computeDepthInRect(position, area, AREA_MARGIN));
  } // for

  return depth;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: How far a point is outside the part of the field the robot centre may use.
Input: position - a robot centre [m]
Output: distance to that part [m], zero inside it
Additional info: The part is the field shrunk by DWA_WALL_MARGIN.
*/
double computeWallExcess(const Vec2 & position)
{
  return computeDistance(position, clampToField(position, DWA_WALL_MARGIN));
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Looks for another robot right in front of my robot (the zone of rule 2).
Input: robot - my pose; others - positions of the other robots [m];
       side - set here: the sideways position of the nearest such robot in my robot frame [m]
Output: true if a robot is closer than SAFETY_AHEAD in front and less than SAFETY_SIDE to the side
Additional info: none
*/
bool findRobotAhead(const Pose & robot, const std::vector<Vec2> & others, double & side)
{
  bool found = false;
  double nearest = NO_ROBOT_ROOM;

  for (const Vec2 & other : others)
  {
    const Vec2 seen = convertToRobotFrame(robot, other);
    if (seen.x > ZERO && seen.x < SAFETY_AHEAD && std::fabs(seen.y) < SAFETY_SIDE && seen.x < nearest)
    {
      found = true;
      nearest = seen.x;
      side = seen.y;
    } // if
  } // for

  return found;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Looks for the nearest other robot in front of my robot.
Input: robot - my pose; others - positions of the other robots [m];
       side - set here: the sideways position of that robot in my robot frame [m]
Output: true if a robot is in front of my robot and closer than DWA_ESCAPE_RANGE
Additional info: none
*/
bool findNearestRobotInFront(const Pose & robot, const std::vector<Vec2> & others, double & side)
{
  bool found = false;
  double nearest = DWA_ESCAPE_RANGE;

  for (const Vec2 & other : others)
  {
    const Vec2 seen = convertToRobotFrame(robot, other);
    const double distance = computeDistance(getPosition(robot), other);
    if (seen.x > ZERO && distance < nearest)
    {
      found = true;
      nearest = distance;
      side = seen.y;
    } // if
  } // for

  return found;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Turning on the spot away from a robot that blocks the way.
Input: side - sideways position of the blocking robot in my robot frame [m]; max_turn - turning rate cap [rad/s]
Output: v = 0, omega = ESCAPE_TURN_SPEED (at most max_turn) to the side away from the robot
Additional info: A robot exactly in front (side = 0) is passed on the left.
*/
RobotVelocity turnAwayFrom(double side, double max_turn)
{
  RobotVelocity command;

  command.v = ZERO;
  command.omega = std::copysign(std::min(ESCAPE_TURN_SPEED, max_turn), (side > ZERO) ? -ONE : ONE);

  return command;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: The highest speed from which the robot still stops at a point.
Input: distance - distance to the point [m]; max_speed - speed cap [m/s]
Output: min(max_speed, sqrt(2 a d), ARRIVAL_GAIN d) [m/s]
Additional info: sqrt(2 a d) is the speed that braking at ARRIVAL_DECELERATION can take away on the
                 distance d. The linear part ARRIVAL_GAIN d takes over in the last centimetres, where
                 the camera delay matters more than braking.
*/
double computeArrivalSpeed(double distance, double max_speed)
{
  const double braking_speed = std::sqrt(TWO * ARRIVAL_DECELERATION * std::max(distance, ZERO));
  return std::min(max_speed, std::min(braking_speed, ARRIVAL_GAIN * distance));
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Drives to a target around the other robots.
Input: robot - my pose; current - the command of the last step; target - point to drive to [m];
       max_speed - speed cap [m/s]; settings - turning rate cap and the chosen planner;
       others - positions of the other robots [m]; forbidden - areas this robot must not enter
Output: (v, omega) of this step
Additional info: settings.use_dynamic_window chooses between planDynamicWindow and
                 followPotentialField.
*/
RobotVelocity driveToPoint(
  const Pose & robot, const RobotVelocity & current, const Vec2 & target, double max_speed,
  const Settings & settings, const std::vector<Vec2> & others, const std::vector<Rect> & forbidden)
{
  RobotVelocity command;

  // the planner chosen in the settings
  if (settings.use_dynamic_window)
  {
    command = planDynamicWindow(robot, current, target, max_speed, settings.turn_speed, others, forbidden);
  }
  else
  {
    command = followPotentialField(robot, target, max_speed, settings.turn_speed, others);
  } // if-else

  return command;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: The dynamic window approach (DWA): the best (v, omega) the robot can reach in this step.
Input: robot - my pose; current - the command of the last step; target - point to drive to [m];
       max_speed - speed cap [m/s]; max_turn - turning rate cap [rad/s];
       others - positions of the other robots [m]; forbidden - areas this robot must not enter
Output: (v, omega) of this step
Additional info: 1. The window: v from 0 (braking is never limited) to the last v plus
                    DWA_ACCELERATION dt, and never above the arrival speed of the target;
                    omega within DWA_TURN_ACCELERATION dt of the last omega and within +-max_turn.
                 2. DWA_SPEED_SAMPLES x DWA_TURN_SAMPLES pairs of the window are tried. Each pair is
                    kept for DWA_HORIZON seconds and the arc is predicted in steps of DWA_STEP.
                 3. An arc is not allowed if it brings the robot closer than DWA_MIN_GAP to another
                    robot, deeper into a forbidden area or further over the wall margin than it is
                    now (so a robot that is already too close may still drive away), or if it drives
                    forward with another robot in the zone of rule 2 within the next DWA_ZONE_TIME
                    (applySafetyRules would stop it).
                    A robot that is already in that zone is first turned away from (turnAwayFrom).
                 4. Every allowed arc gets a score, each part between 0 and 1 (progress up to 1):
                      heading   1 - |angle from the end heading to the target| / pi
                      progress  (distance now - distance at the end) / (max_speed DWA_HORIZON)
                      clearance smallest gap on the arc, up to DWA_CLEARANCE_CAP, divided by it
                      speed     v / max_speed
                    score = DWA_HEADING_WEIGHT heading + DWA_PROGRESS_WEIGHT progress
                          + DWA_CLEARANCE_WEIGHT clearance + DWA_SPEED_WEIGHT speed.
                    The arc with the highest score is driven. A pair with v = 0 never moves the robot,
                    so there is always an allowed arc.
                 5. If no allowed arc drives at least at min(top speed of the window, DWA_STUCK_SPEED)
                    although the robot should move, a robot stands in the way (the robot would creep
                    and wait there for ever): it turns away from the nearest robot in front of it,
                    closer than DWA_ESCAPE_RANGE, and the next steps find a way around. A target that
                    is itself closer than SAFETY_AHEAD to another robot cannot be reached at all, so
                    then the robot waits facing it until that robot moves.
*/
RobotVelocity planDynamicWindow(
  const Pose & robot, const RobotVelocity & current, const Vec2 & target, double max_speed,
  double max_turn, const std::vector<Vec2> & others, const std::vector<Rect> & forbidden)
{
  const Vec2 start = getPosition(robot);
  const double distance_now = computeDistance(start, target);
  const double clearance_now = computeClearance(start, others);
  const double depth_now = computeForbiddenDepth(start, forbidden);
  const double excess_now = computeWallExcess(start);
  const int prediction_steps = static_cast<int>(std::lround(DWA_HORIZON / DWA_STEP));

  // the window
  const double top_speed = std::min(
    computeArrivalSpeed(distance_now, max_speed), std::max(current.v, ZERO) + DWA_ACCELERATION * CONTROL_PERIOD);
  const double last_turn = std::max(-max_turn, std::min(current.omega, max_turn));
  const double lowest_turn = std::max(-max_turn, last_turn - DWA_TURN_ACCELERATION * CONTROL_PERIOD);
  const double highest_turn = std::min(max_turn, last_turn + DWA_TURN_ACCELERATION * CONTROL_PERIOD);

  RobotVelocity best;
  double best_score = -NO_ROBOT_ROOM;
  bool moving_allowed = false;
  double side = ZERO;
  const bool blocked_now = findRobotAhead(robot, others, side);
  const int speed_samples = blocked_now ? ZERO : DWA_SPEED_SAMPLES;

  // a robot in the zone of rule 2 already: turn away from it first
  if (blocked_now)
  {
    best = turnAwayFrom(side, max_turn);
  } // if

  for (int speed_index = FIRST_INDEX; speed_index < speed_samples; ++speed_index)
  {
    for (int turn_index = FIRST_INDEX; turn_index < DWA_TURN_SAMPLES; ++turn_index)
    {
      RobotVelocity sample;
      sample.v = top_speed * speed_index / (DWA_SPEED_SAMPLES - ONE_STEP);
      sample.omega = lowest_turn + (highest_turn - lowest_turn) * turn_index / (DWA_TURN_SAMPLES - ONE_STEP);

      // predict the arc
      Pose predicted = robot;
      double smallest_gap = clearance_now;
      bool allowed = true;
      for (int step = FIRST_INDEX; step < prediction_steps; ++step)
      {
        predicted.theta += sample.omega * DWA_STEP;
        predicted.x += sample.v * DWA_STEP * std::cos(predicted.theta);
        predicted.y += sample.v * DWA_STEP * std::sin(predicted.theta);
        const Vec2 position = getPosition(predicted);
        const double gap = computeClearance(position, others);
        smallest_gap = std::min(smallest_gap, gap);
        const bool too_close = gap < DWA_MIN_GAP && gap < clearance_now;
        const bool deeper = computeForbiddenDepth(position, forbidden) > depth_now + TINY_DISTANCE;
        const bool over_wall = computeWallExcess(position) > excess_now + TINY_DISTANCE;
        double ahead_side = ZERO;
        const bool soon = (step + ONE_STEP) * DWA_STEP < DWA_ZONE_TIME + TINY_DISTANCE;
        const bool blocked = soon && sample.v > ZERO && findRobotAhead(predicted, others, ahead_side);
        allowed = allowed && !too_close && !deeper && !over_wall && !blocked;
      } // for

      // score of an allowed arc
      if (allowed)
      {
        const Vec2 end = getPosition(predicted);
        const double distance_end = computeDistance(end, target);
        double heading = ONE;
        if (distance_end > DWA_NEAR_TARGET)
        {
          const double error = wrapAngle(std::atan2(target.y - end.y, target.x - end.x) - predicted.theta);
          heading = ONE - std::fabs(error) / PI;
        } // if
        const double progress = (distance_now - distance_end) / (max_speed * DWA_HORIZON);
        const double clearance = std::max(ZERO, std::min(smallest_gap, DWA_CLEARANCE_CAP)) / DWA_CLEARANCE_CAP;
        const double speed = sample.v / max_speed;
        const double score = DWA_HEADING_WEIGHT * heading + DWA_PROGRESS_WEIGHT * progress +
          DWA_CLEARANCE_WEIGHT * clearance + DWA_SPEED_WEIGHT * speed;
        moving_allowed = moving_allowed || sample.v > std::min(top_speed, DWA_STUCK_SPEED) - TINY_DISTANCE;
        if (score > best_score)
        {
          best_score = score;
          best = sample;
        } // if
      } // if
    } // for
  } // for

  // no arc may drive forward although the target is not reached: a robot stands in the way, turn away from it
  const bool target_free = computeClearance(target, others) + ENCIRCLING_DISTANCE > SAFETY_AHEAD;
  if (!blocked_now && !moving_allowed && target_free && top_speed > ZERO && findNearestRobotInFront(robot, others, side))
  {
    best = turnAwayFrom(side, max_turn);
  } // if

  return best;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Drives towards a point and steers around the other robots with the potential function.
Input: robot - my pose; target - point to drive to [m]; max_speed - speed cap [m/s];
       max_turn - turning rate cap [rad/s]; others - positions of the other robots [m]
Output: (v, omega) of this step
Additional info: Gradient descent on the artificial potential function of chapter 5,
                 U(X) = gamma^k / beta, gamma = |X - G|^2, beta = product of beta_i,
                 beta_i = |X - O_i|^2 - (rho_r + rho_i)^2, over the robots closer than
                 INFLUENCE_DISTANCE (my one change: far robots do not bend the path, so a
                 robot holding a point stays on it). The direction is tau = -grad U,
                 and since U > 0 it has the direction of -grad U / U:
                   tau ~ k (G - X) / gamma + sum over i of (X - O_i) / beta_i
                 (the common factor 2 is left out; only the direction is used, as in the
                 slides: X(k+1) = X(k) + alpha tau / |tau|).
                 Then the rule of the third project: e = wrap(direction - theta),
                 omega = 3 e, v = arrival speed * max(0, cos e).
*/
RobotVelocity followPotentialField(
  const Pose & robot, const Vec2 & target, double max_speed, double max_turn, const std::vector<Vec2> & others)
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

  const double heading_error = wrapAngle(std::atan2(direction.y, direction.x) - robot.theta);
  RobotVelocity command;
  command.v = computeArrivalSpeed(distance, max_speed) * std::max(ZERO, std::cos(heading_error));
  command.omega = std::max(-max_turn, std::min(ANGULAR_GAIN * heading_error, max_turn));

  return command;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Drives at a fixed speed and turns towards a point.
Input: robot - my pose; target - point to steer to [m]; speed - forward speed [m/s];
       max_turn - turning rate cap [rad/s]
Output: v = speed, omega = 3 wrap(direction - theta), limited to +-max_turn
Additional info: Used while pushing the ball: the robot must stay behind the ball, so there is no
                 avoiding and no slowing down here (the safety rules still apply afterwards).
*/
RobotVelocity steerToPoint(const Pose & robot, const Vec2 & target, double speed, double max_turn)
{
  const double heading_error = wrapAngle(std::atan2(target.y - robot.y, target.x - robot.x) - robot.theta);
  RobotVelocity command;

  command.v = speed;
  command.omega = std::max(-max_turn, std::min(ANGULAR_GAIN * heading_error, max_turn));

  return command;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Turns on the spot towards a heading.
Input: robot - my pose; heading - wanted heading [rad]; max_turn - turning rate cap [rad/s]
Output: v = 0, omega = 3 wrap(heading - theta), between MIN_TURN_SPEED and max_turn
Additional info: Zero within half of ALIGNED_TOLERANCE, so a waiting robot stands still.
*/
RobotVelocity turnToHeading(const Pose & robot, double heading, double max_turn)
{
  RobotVelocity command;
  command.v = ZERO;
  const double error = wrapAngle(heading - robot.theta);

  if (std::fabs(error) > ALIGNED_TOLERANCE / TWO)
  {
    const double rate = std::min(std::max(ANGULAR_GAIN * std::fabs(error), MIN_TURN_SPEED), max_turn);
    command.omega = std::copysign(rate, error);
  } // if

  return command;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Checks whether the straight way between two points stays out of every forbidden area.
Input: a, b - the ends of the way [m]; forbidden - the penalty areas
Output: true if the way is free
Additional info: none
*/
bool isWayFree(const Vec2 & a, const Vec2 & b, const std::vector<Rect> & forbidden)
{
  bool free = true;

  for (const Rect & area : forbidden)
  {
    free = free && !doesSegmentCrossRect(a, b, area, AREA_MARGIN);
  } // for

  return free;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Chooses the point to drive to so that the path does not cross a forbidden area.
Input: position - where the robot is [m]; target - where it wants to go [m];
       forbidden - the penalty areas this robot must not enter
Output: the target itself if the straight path is free, otherwise the first corner of the shortest
        way around the areas
Additional info: The roadmap of chapter 5 (visibility graph): the shortest way around rectangles goes
                 through their corners. The corners are taken TARGET_MARGIN outside the areas, only
                 those inside the field. The way may need several corners (from beside a goal to the
                 other side of it), so the length from every corner to the target is improved until
                 nothing changes. A robot that already stands in the margin of an area first drives
                 straight out of it.
*/
Vec2 routeAroundAreas(const Vec2 & position, const Vec2 & target, const std::vector<Rect> & forbidden)
{
  Vec2 next = target;

  // out of the margin of an area first
  Vec2 start = position;
  for (const Rect & area : forbidden)
  {
    start = pushOutOfRect(start, area, AREA_MARGIN + TINY_DISTANCE);
  } // for

  if (!isWayFree(start, target, forbidden))
  {
    // the corners of all areas, and the length of the way from each of them to the target
    const double no_way = NUMBER_OF_CORNERS * FIELD_LENGTH;
    std::vector<Vec2> corners;
    for (const Rect & area : forbidden)
    {
      for (const double x : {area.x_min - TARGET_MARGIN, area.x_max + TARGET_MARGIN})
      {
        for (const double y : {area.y_min - TARGET_MARGIN, area.y_max + TARGET_MARGIN})
        {
          Vec2 corner;
          corner.x = x;
          corner.y = y;
          if (computeDistance(corner, clampToField(corner)) < TINY_DISTANCE)
          {
            corners.push_back(corner);
          } // if
        } // for
      } // for
    } // for

    std::vector<double> length(corners.size(), no_way);
    for (size_t index = FIRST_INDEX; index < corners.size(); ++index)
    {
      if (isWayFree(corners[index], target, forbidden))
      {
        length[index] = computeDistance(corners[index], target);
      } // if
    } // for
    for (size_t round = FIRST_INDEX; round < corners.size(); ++round)
    {
      for (size_t from = FIRST_INDEX; from < corners.size(); ++from)
      {
        for (size_t to = FIRST_INDEX; to < corners.size(); ++to)
        {
          const double way = computeDistance(corners[from], corners[to]) + length[to];
          if (way < length[from] && isWayFree(corners[from], corners[to], forbidden))
          {
            length[from] = way;
          } // if
        } // for
      } // for
    } // for

    // the corner the robot can see that gives the shortest way
    double best_length = no_way;
    for (size_t index = FIRST_INDEX; index < corners.size(); ++index)
    {
      const double way = computeDistance(start, corners[index]) + length[index];
      if (way < best_length && isWayFree(start, corners[index], forbidden))
      {
        best_length = way;
        next = corners[index];
      } // if
    } // for
  } // if

  return next;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Makes the command obey the collision rule and the penalty area rules.
Input: robot - my pose; others - positions of the other robots [m];
       forbidden - penalty areas this robot must not enter; command - (v, omega), changed here
Output: true if a forward speed was set to zero
Additional info: Rule 2: the robot that moves towards another one is responsible, so the robot stops
                 driving forward when a robot is closer than SAFETY_AHEAD in front of it and less
                 than SAFETY_SIDE to the side, and turns on the spot away from that robot.
                 Rules 4, 5: a point in front of the robot (LOOK_AHEAD, plus v * STOPPING_TIME
                 because the robot needs a moment to stop) is checked against every forbidden
                 area grown by the robot radius and a gap. If that point is inside and deeper
                 than the robot is now, the robot would go (further) into the area, so it stops.
                 Driving out of the area stays allowed.
*/
bool applySafetyRules(
  const Pose & robot, const std::vector<Vec2> & others, const std::vector<Rect> & forbidden,
  RobotVelocity & command)
{
  bool stop = false;
  double side = ZERO;
  const Vec2 position = getPosition(robot);
  Vec2 ahead;
  const double look_ahead = LOOK_AHEAD + std::max(command.v, ZERO) * STOPPING_TIME;
  ahead.x = robot.x + look_ahead * std::cos(robot.theta);
  ahead.y = robot.y + look_ahead * std::sin(robot.theta);

  // a robot right in front of this robot
  const bool robot_ahead = findRobotAhead(robot, others, side);
  stop = robot_ahead;

  // a forbidden area right in front of this robot: stop if the point ahead is inside the grown area and
  // deeper than the robot is now (driving out of the area is still allowed)
  for (const Rect & area : forbidden)
  {
    const double depth_ahead = computeDepthInRect(ahead, area, AREA_MARGIN);
    const double depth_now = computeDepthInRect(position, area, AREA_MARGIN);
    stop = stop || (depth_ahead > ZERO && depth_ahead > depth_now);
  } // for

  // only forward motion is stopped; a robot in the way is turned away from, so the robot does not wait forever
  const bool stopped = stop && command.v > ZERO;
  if (stopped)
  {
    command.v = ZERO;
  } // if
  if (stopped && robot_ahead)
  {
    command = turnAwayFrom(side, std::max(std::fabs(command.omega), ESCAPE_TURN_SPEED));
  } // if

  return stopped;
}

namespace
{
/*
Date: 23.12.2026
Summary: Whether an arc of (v, omega) stays clear of the other robots and of the forbidden areas.
Input: robot - my pose; others - the other robots [m]; v, omega - the arc; forbidden - areas
Output: true if no point of the next COLLISION_HORIZON comes closer than COLLISION_CLEARANCE to a robot
        while getting closer to it, and none gets deeper into a forbidden area (with AREA_MARGIN)
Additional info: none
*/
bool isArcClear(const Pose & robot, const std::vector<Vec2> & others, double v, double omega,
                const std::vector<Rect> & forbidden)
{
  const Vec2 start = getPosition(robot);
  double x = robot.x;
  double y = robot.y;
  double heading = robot.theta;
  for (double t = COLLISION_STEP; t <= COLLISION_HORIZON + 1e-9; t += COLLISION_STEP)
  {
    heading += omega * COLLISION_STEP;
    x += v * std::cos(heading) * COLLISION_STEP;
    y += v * std::sin(heading) * COLLISION_STEP;
    for (const Vec2 & other : others)
    {
      const double now = std::hypot(other.x - start.x, other.y - start.y);
      const double then = std::hypot(other.x - x, other.y - y);
      if (then < COLLISION_CLEARANCE && then < now - 1e-4)
      {
        return false;
      } // if
    } // for
    Vec2 point;
    point.x = x;
    point.y = y;
    for (const Rect & area : forbidden)
    {
      const double depth = computeDepthInRect(point, area, AREA_MARGIN);
      if (depth > ZERO && depth > computeDepthInRect(start, area, AREA_MARGIN))
      {
        return false;
      } // if
    } // for
  } // for
  return true;
}
}  // namespace

/*
Date: 23.12.2026
Summary: The collision guard: the last check of every command, for every role.
Input: robot - my pose; others - positions of the other robots [m]; command - (v, omega), changed here;
       sidestep - may bend round a robot instead of stopping; forbidden - areas a sidestep must not enter
Output: true if the command was changed
Additional info: The arc of (v, omega) is predicted for COLLISION_HORIZON in steps of COLLISION_STEP. If
                 some point of it is closer than COLLISION_CLEARANCE to another robot AND closer to it than
                 my robot is now (the motion goes towards it), v is cut to 60 % and 30 %. If even that is
                 blocked and sidestep is on, arcs at SIDESTEP_SPEED_PART of the speed turning
                 SIDESTEP_TURNS more or less are tried (the smallest change first): the robot bends round
                 the other robot and keeps going for the ball instead of standing. Only if none is clear,
                 v = 0 (turning on the spot is always allowed). A motion that keeps or increases the
                 distance is never stopped, so a robot that is already close can always drive away. The
                 look ahead grows with the speed (v x COLLISION_HORIZON). The same backwards. The other
                 robots are taken as standing still: if one drives at mine, mine is not responsible.
*/
bool guardAgainstCollisions(const Pose & robot, const std::vector<Vec2> & others, RobotVelocity & command,
                            bool sidestep, const std::vector<Rect> & forbidden)
{
  if (std::fabs(command.v) < 1e-6 || others.empty())
  {
    return false;
  } // if
  const double scales[] = {1.0, 0.6, 0.3};
  for (const double scale : scales)
  {
    if (isArcClear(robot, others, command.v * scale, command.omega, {}))
    {
      command.v *= scale;
      return scale < 1.0;
    } // if
  } // for
  if (sidestep)
  {
    for (const double turn : SIDESTEP_TURNS)
    {
      const double v = command.v * SIDESTEP_SPEED_PART;
      const double omega = command.omega + turn;
      if (isArcClear(robot, others, v, omega, forbidden))
      {
        command.v = v;
        command.omega = omega;
        return true;
      } // if
    } // for
  } // if
  command.v = ZERO;
  return true;
}

}  // namespace team
