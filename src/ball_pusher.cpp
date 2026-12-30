/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: Implementation of the ball-pushing state machine (see ball_pusher.hpp).
*/

#include "ball_pusher.hpp"

#include <cmath>

namespace team
{

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Pa, the point behind the ball where the robot starts pushing.
Input: ball - ball position [m]; aim - where the ball should go [m];
       approach_distance - how far behind the ball [m]
Output: Pa = ball - approach_distance u
Additional info: u is the unit vector from the ball towards the aim.
*/
Vec2 computeApproachPoint(const Vec2 & ball, const Vec2 & aim, double approach_distance)
{
  const Vec2 u = computeUnitVector(ball, aim);
  Vec2 approach_point;

  approach_point.x = ball.x - approach_distance * u.x;
  approach_point.y = ball.y - approach_distance * u.y;

  return approach_point;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Where the robot stands compared with the line from the ball to the aim.
Input: robot - my pose; ball - ball position [m]; aim - where the ball should go [m]
Output: along, across and the heading error (see LinePlace)
Additional info: none
*/
LinePlace computeLinePlace(const Pose & robot, const Vec2 & ball, const Vec2 & aim)
{
  const Vec2 u = computeUnitVector(ball, aim);
  LinePlace place;

  place.along = (robot.x - ball.x) * u.x + (robot.y - ball.y) * u.y;
  place.across = -(robot.x - ball.x) * u.y + (robot.y - ball.y) * u.x;
  place.heading_error = wrapAngle(std::atan2(u.y, u.x) - robot.theta);

  return place;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Makes a target reachable: inside the field and outside the forbidden areas.
Input: target - a point [m]; forbidden - areas the robot must not enter;
       margin - how far outside them [m]
Output: the moved point
Additional info: none
*/
Vec2 makeReachable(const Vec2 & target, const std::vector<Rect> & forbidden, double margin)
{
  Vec2 reachable = clampToField(target);

  // move the point out of every forbidden area
  for (const Rect & area : forbidden)
  {
    reachable = pushOutOfRect(reachable, area, margin);
  } // for

  return reachable;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Constructor: the pusher starts with APPROACH.
Input: none
Output: none
Additional info: none
*/
BallPusher::BallPusher()
: phase_(PushPhase::APPROACH)
{
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Starts again from APPROACH.
Input: none
Output: none
Additional info: none
*/
void BallPusher::reset()
{
  phase_ = PushPhase::APPROACH;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: The aim has changed while the ball is played.
Input: robot - my pose; ball - ball position [m]; aim - the new aim [m]
Output: none
Additional info: A dribble that already points at the new aim (within SHOT_HEADING_KEEP) goes on
                 pushing, so the shot starts out of the dribble; otherwise start again behind the ball.
*/
void BallPusher::retarget(const Pose & robot, const Vec2 & ball, const Vec2 & aim)
{
  const double aim_heading = std::atan2(aim.y - ball.y, aim.x - ball.x);
  const Vec2 u = computeUnitVector(ball, aim);
  const double across = (ball.y - robot.y) * u.x - (ball.x - robot.x) * u.y;
  if (phase_ != PushPhase::PUSH || std::fabs(across) > SHOT_ACROSS_KEEP ||
    std::fabs(wrapAngle(aim_heading - robot.theta)) > SHOT_HEADING_KEEP)
  {
    phase_ = PushPhase::APPROACH;
  } // if
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Whether the ball is being pushed.
Input: none
Output: true in PUSH
Additional info: none
*/
bool BallPusher::isPushing() const
{
  return phase_ == PushPhase::PUSH;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Name of the current phase.
Input: none
Output: APPROACH, ALIGN or PUSH
Additional info: none
*/
std::string BallPusher::getPhaseName() const
{
  std::string name = NAME_PUSH;

  // pick the name of the phase
  if (phase_ == PushPhase::APPROACH)
  {
    name = NAME_APPROACH;
  }
  else if (phase_ == PushPhase::ALIGN)
  {
    name = NAME_ALIGN;
  } // if-else

  return name;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: The point the robot drives to in APPROACH.
Input: robot - my pose; ball - ball position; aim - where the ball should go [m];
       approach_distance - distance of Pa behind the ball [m]; forbidden - areas the robot must not enter
Output: behind the ball: the lead-in point on the line behind the ball; otherwise the side point S
        on its own side
Additional info: along, across as in computeLinePlace. Behind means along < -BEHIND_DISTANCE.
                 Lead-in point: on the line, LEAD_IN_LOOKAHEAD in front of the robot, but never closer
                 to the ball than Pa. The robot so joins the line at a shallow angle and is already
                 facing the aim when it reaches it (a pursuit of a point on the line), instead of
                 stopping at Pa and turning on the spot.
                 S = ball - 0.3 u +- 0.5 n. If S on its own side lies in a forbidden area (a ball next
                 to a penalty area), it would be moved out of the area and would no longer be behind
                 the ball, so S on the other side is used.
*/
Vec2 BallPusher::computeApproachTarget(
  const Pose & robot, const Vec2 & ball, const Vec2 & aim, double approach_distance,
  const std::vector<Rect> & forbidden) const
{
  const Vec2 u = computeUnitVector(ball, aim);
  Vec2 n;
  n.x = -u.y;
  n.y = u.x;
  const LinePlace place = computeLinePlace(robot, ball, aim);
  Vec2 target;

  // behind the ball: the lead-in point on the line, otherwise around the ball first
  if (place.along < -BEHIND_DISTANCE)
  {
    const double lead_in = std::min(place.along + LEAD_IN_LOOKAHEAD, -approach_distance);
    target.x = ball.x + lead_in * u.x;
    target.y = ball.y + lead_in * u.y;
    target = makeReachable(target, forbidden, STAND_MARGIN);
  }
  else
  {
    double side = (place.across >= ZERO) ? LEFT_SIDE : RIGHT_SIDE;
    target.x = ball.x - SIDE_BACK_DISTANCE * u.x + side * SIDE_DISTANCE * n.x;
    target.y = ball.y - SIDE_BACK_DISTANCE * u.y + side * SIDE_DISTANCE * n.y;

    // S blocked by a forbidden area: use the other side
    if (computeDistance(makeReachable(target, forbidden), target) > ZERO)
    {
      side = -side;
      target.x = ball.x - SIDE_BACK_DISTANCE * u.x + side * SIDE_DISTANCE * n.x;
      target.y = ball.y - SIDE_BACK_DISTANCE * u.y + side * SIDE_DISTANCE * n.y;
    } // if
    target = makeReachable(target, forbidden);
  } // if-else

  return target;
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: One control step of pushing the ball towards the aim.
Input: robot - my pose; current - the command of the last step; ball - ball position;
       aim - where the ball should go [m]; push_speed - speed of the PUSH phase [m/s];
       push_aim_distance - how far beyond the ball the robot steers in PUSH [m];
       others - the other robots; forbidden - areas this robot must not enter;
       settings - approach and turning speed, the planner
Output: (v, omega) of this step
Additional info: A shot (push_speed above the dribble speed) starts from RUN_UP_DISTANCE behind the
                 ball, so the robot reaches the shot speed before it touches the ball and hits it;
                 a dribble starts from APPROACH_DISTANCE. A dribble uses the looser DRIBBLE_ limits
                 for lining up and turning, so the robot keeps moving with the ball.
                 APPROACH: lined up (behind the ball no farther back than Pa + LINE_UP_RANGE,
                   |across| < LINE_UP_ACROSS, heading error < LINE_UP_HEADING) -> PUSH at once. Close to Pa, or on the line no farther back than
                   Pa -> ALIGN. Otherwise drive to the approach target (around forbidden areas).
                 ALIGN: turn on the spot to face ball -> aim; facing within ALIGNED_TOLERANCE -> PUSH;
                   robot no longer close to Pa or on the line behind the ball -> APPROACH.
                 PUSH: drive at push_speed; steer at the contact point G = ball - ROBOT_BALL_CONTACT u
                   until the robot touches the ball (so it hits the ball in the middle), then at
                   A = ball + push_aim_distance u; ball lost (not in the zone in front of the robot)
                   -> APPROACH.
*/
RobotVelocity BallPusher::step(
  const Pose & robot, const RobotVelocity & current, const Vec2 & ball, const Vec2 & aim, double push_speed,
  double push_aim_distance, const std::vector<Vec2> & others, const std::vector<Rect> & forbidden,
  const Settings & settings)
{
  RobotVelocity command;
  const double approach_distance = (push_speed > settings.dribble_speed) ? RUN_UP_DISTANCE : APPROACH_DISTANCE;

  const Vec2 approach_point = makeReachable(computeApproachPoint(ball, aim, approach_distance), forbidden, STAND_MARGIN);
  const double distance_to_approach_point = computeDistance(getPosition(robot), approach_point);
  const bool shooting = push_speed > settings.dribble_speed;
  const double line_up_across = shooting ? LINE_UP_ACROSS : DRIBBLE_LINE_UP_ACROSS;
  const double line_up_heading = shooting ? LINE_UP_HEADING : DRIBBLE_LINE_UP_HEADING;
  const double aligned_tolerance = shooting ? ALIGNED_TOLERANCE : DRIBBLE_ALIGNED_TOLERANCE;
  const LinePlace place = computeLinePlace(robot, ball, aim);
  const bool behind = place.along < -BEHIND_DISTANCE;
  const bool lined_up = behind && std::fabs(place.across) < line_up_across &&
    std::fabs(place.heading_error) < line_up_heading && -place.along < approach_distance + LINE_UP_RANGE;
  const bool on_line_near = behind && std::fabs(place.across) < line_up_across &&
    -place.along < approach_distance + AT_POINT_TOLERANCE;
  const bool still_near = distance_to_approach_point < REAPPROACH_DISTANCE ||
    (behind && std::fabs(place.across) < REALIGN_ACROSS && -place.along < approach_distance + REAPPROACH_DISTANCE);

  // run the current phase
  if (phase_ == PushPhase::APPROACH)
  {
    if (lined_up)
    {
      phase_ = PushPhase::PUSH;
      command = steerToPoint(robot, ball, push_speed, settings.turn_speed);
    }
    else if (distance_to_approach_point < AT_POINT_TOLERANCE || on_line_near)
    {
      phase_ = PushPhase::ALIGN;
    }
    else
    {
      const Vec2 target = computeApproachTarget(robot, ball, aim, approach_distance, forbidden);
      const Vec2 next = routeAroundAreas(getPosition(robot), target, forbidden);
      command = driveToPoint(robot, current, next, settings.approach_speed, settings, others, forbidden);
    } // if-else
  }
  else if (phase_ == PushPhase::ALIGN)
  {
    if (!still_near)
    {
      phase_ = PushPhase::APPROACH;
    }
    else if (std::fabs(place.heading_error) < aligned_tolerance)
    {
      phase_ = PushPhase::PUSH;
    }
    else
    {
      command = turnToHeading(robot, robot.theta + place.heading_error, settings.turn_speed);
    } // if-else
  }
  else
  {
    const Vec2 ball_in_robot = convertToRobotFrame(robot, ball);
    const bool ball_lost = ball_in_robot.x < ZERO || ball_in_robot.x > BALL_LOST_AHEAD ||
      std::fabs(ball_in_robot.y) > BALL_LOST_SIDEWAYS;
    if (ball_lost)
    {
      phase_ = PushPhase::APPROACH;
    }
    else
    {
      const Vec2 u = computeUnitVector(ball, aim);
      Vec2 steer_point;
      steer_point.x = ball.x + push_aim_distance * u.x;
      steer_point.y = ball.y + push_aim_distance * u.y;

      // not touching the ball yet: steer the robot centre to the contact point G behind the ball, so the
      // ball is hit in the middle and leaves along u (steering at A would hit it off-centre)
      if (computeDistance(getPosition(robot), ball) > ROBOT_BALL_CONTACT + CONTACT_SLACK)
      {
        steer_point.x = ball.x - ROBOT_BALL_CONTACT * u.x;
        steer_point.y = ball.y - ROBOT_BALL_CONTACT * u.y;
      } // if

      // steer without avoiding: the robot must stay behind the ball
      command = steerToPoint(robot, steer_point, push_speed, settings.turn_speed);
    } // if-else
  } // if-else

  return command;
}

}  // namespace team
