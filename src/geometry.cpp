/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: Implementation of the geometry helpers (see geometry.hpp).
*/

#include "geometry.hpp"

#include <algorithm>
#include <cmath>

namespace team
{

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Brings an angle into [-pi, pi].
Input: angle - any angle [rad]
Output: the same direction as an angle in [-pi, pi] [rad]
Additional info: sin and cos do not change when 2 pi is added, and atan2 answers in [-pi, pi].
*/
double wrapAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Distance between two points.
Input: a, b - two points [m]
Output: |b - a| [m]
Additional info: none
*/
double computeDistance(const Vec2 & a, const Vec2 & b)
{
  return std::hypot(b.x - a.x, b.y - a.y);
}

/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Summary: Distance from a point to the segment from a to b.
Input: point - the point [m]; a, b - the two ends of the segment [m]
Output: the smallest distance between the point and the segment [m]
Additional info: The point is projected on the line through a and b; the projection is kept
                 between a and b (t from 0 to 1), so beyond an end the distance to that end is
                 returned.
*/
double computeDistanceToSegment(const Vec2 & point, const Vec2 & a, const Vec2 & b)
{
  const double segment_x = b.x - a.x;
  const double segment_y = b.y - a.y;
  const double squared_length = segment_x * segment_x + segment_y * segment_y;
  double t = ZERO;

  // projection of the point on the segment, as a fraction t of the way from a to b
  if (squared_length > TINY_DISTANCE)
  {
    t = ((point.x - a.x) * segment_x + (point.y - a.y) * segment_y) / squared_length;
    t = std::max(ZERO, std::min(t, ONE));
  } // if

  Vec2 closest;
  closest.x = a.x + t * segment_x;
  closest.y = a.y + t * segment_y;
  return computeDistance(point, closest);
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Unit vector pointing from a to b.
Input: a, b - two points [m]
Output: (b - a) / |b - a|
Additional info: If the two points are the same, +x is returned.
*/
Vec2 computeUnitVector(const Vec2 & a, const Vec2 & b)
{
  const double distance = computeDistance(a, b);
  Vec2 unit;

  // divide by the distance only when the two points are different
  if (distance > TINY_DISTANCE)
  {
    unit.x = (b.x - a.x) / distance;
    unit.y = (b.y - a.y) / distance;
  }
  else
  {
    unit.x = ONE;
  } // if-else

  return unit;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Position of a pose.
Input: pose - a robot pose
Output: the point (x, y)
Additional info: none
*/
Vec2 getPosition(const Pose & pose)
{
  Vec2 position;

  position.x = pose.x;
  position.y = pose.y;

  return position;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Writes a world point in the robot frame.
Input: robot - pose of the robot; point - a point of the world frame [m]
Output: the point seen from the robot: x ahead, y to the left [m]
Additional info: The rotation R(theta) of the mobile robot slides applied to point - robot.
*/
Vec2 convertToRobotFrame(const Pose & robot, const Vec2 & point)
{
  const double dx = point.x - robot.x;
  const double dy = point.y - robot.y;
  Vec2 in_robot_frame;

  in_robot_frame.x = std::cos(robot.theta) * dx + std::sin(robot.theta) * dy;
  in_robot_frame.y = -std::sin(robot.theta) * dx + std::cos(robot.theta) * dy;

  return in_robot_frame;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Checks whether a point is inside a rectangle grown by a margin.
Input: point - a point [m]; rect - the rectangle; margin - how much to grow it on every side [m]
Output: true if the point is inside
Additional info: Used with the robot centre and margin = robot radius + a gap, so that "inside"
                 means "some part of the robot would be inside the area".
*/
bool isInsideRect(const Vec2 & point, const Rect & rect, double margin)
{
  return point.x > rect.x_min - margin && point.x < rect.x_max + margin &&
    point.y > rect.y_min - margin && point.y < rect.y_max + margin;
}

/*
Date: 15.12.2026
Developed by: Ömer Kayra Bekar
Summary: How deep a point is inside a rectangle grown by a margin.
Input: point - a point [m]; rect - the rectangle; margin - how much to grow it on every side [m]
Output: the distance from the point to the nearest edge of the grown rectangle [m]; positive
        inside, negative or zero outside
Additional info: Used to stop only the motion that goes deeper into a penalty area, so a robot
                 that is already a little inside can still drive out.
*/
double computeDepthInRect(const Vec2 & point, const Rect & rect, double margin)
{
  const double from_left = point.x - (rect.x_min - margin);
  const double from_right = (rect.x_max + margin) - point.x;
  const double from_bottom = point.y - (rect.y_min - margin);
  const double from_top = (rect.y_max + margin) - point.y;

  return std::min(std::min(from_left, from_right), std::min(from_bottom, from_top));
}

/*
Date: 15.12.2026
Developed by: Ömer Kayra Bekar
Summary: Checks whether a straight path from a to b passes through a grown rectangle.
Input: a, b - the ends of the path [m]; rect - the rectangle; margin - how much to grow it [m]
Output: true if some point of the path is inside the grown rectangle
Additional info: The path is checked at points SEGMENT_STEP apart, which is fine enough for a
                 robot of radius 0.165 m.
*/
bool doesSegmentCrossRect(const Vec2 & a, const Vec2 & b, const Rect & rect, double margin)
{
  const double length = computeDistance(a, b);
  const int number_of_steps = static_cast<int>(std::ceil(length / SEGMENT_STEP));
  bool crosses = isInsideRect(a, rect, margin);
  int step = ONE_STEP;

  // walk along the path until a point inside is found or the end is reached
  while (!crosses && step <= number_of_steps)
  {
    const double fraction = static_cast<double>(step) / static_cast<double>(number_of_steps);
    Vec2 point;
    point.x = a.x + fraction * (b.x - a.x);
    point.y = a.y + fraction * (b.y - a.y);
    crosses = isInsideRect(point, rect, margin);
    ++step;
  } // while

  return crosses;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Moves a point out of a grown rectangle, to the nearest edge that faces the field.
Input: point - a point [m]; rect - the rectangle; margin - how much it is grown [m]
Output: the point itself if it is outside, otherwise the nearest point on the grown edge
Additional info: The penalty areas touch the goal walls, so the edge at the wall is never
                 chosen: only the front edge (towards the centre) and the two side edges.
*/
Vec2 pushOutOfRect(const Vec2 & point, const Rect & rect, double margin)
{
  Vec2 moved = point;

  // only a point inside the grown rectangle is moved
  if (isInsideRect(point, rect, margin))
  {
    const bool area_on_positive_side = rect.x_min > ZERO;
    const double front_x = area_on_positive_side ? rect.x_min - margin : rect.x_max + margin;
    const double to_front = std::fabs(point.x - front_x);
    const double to_low_side = point.y - (rect.y_min - margin);
    const double to_high_side = (rect.y_max + margin) - point.y;
    const double nearest = std::min(to_front, std::min(to_low_side, to_high_side));

    // move across the edge that is closest
    if (nearest == to_front)
    {
      moved.x = front_x;
    }
    else if (nearest == to_low_side)
    {
      moved.y = rect.y_min - margin;
    }
    else
    {
      moved.y = rect.y_max + margin;
    } // if-else
  } // if

  return moved;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Keeps a point inside the octagonal field, WALL_MARGIN away from the walls.
Input: point - a point [m]
Output: the point, moved inside if needed
Additional info: The field is |x| <= 3, |y| <= 2.5 and |x| + |y| <= 4.8 (cut corners). The first
                 two are clamped; if the corner limit is still broken, x and y are both moved
                 back by half of the excess.
*/
Vec2 clampToField(const Vec2 & point, double margin)
{
  const double x_limit = HALF_FIELD_LENGTH - margin;
  const double y_limit = HALF_FIELD_WIDTH - margin;
  const double corner_limit = FIELD_CORNER_SUM - margin;
  Vec2 inside;

  inside.x = std::max(-x_limit, std::min(point.x, x_limit));
  inside.y = std::max(-y_limit, std::min(point.y, y_limit));

  // cut corners: share the excess between x and y
  const double excess = std::fabs(inside.x) + std::fabs(inside.y) - corner_limit;
  if (excess > ZERO)
  {
    inside.x -= std::copysign(excess / TWO, inside.x);
    inside.y -= std::copysign(excess / TWO, inside.y);
  } // if

  return inside;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Heading theta of a robot from the orientation quaternion of its pose.
Input: qx, qy, qz, qw - the quaternion
Output: the yaw angle theta [rad], in [-pi, pi]
Additional info: The same formula as ToEulerAngle of the third project. For a rotation about z
                 only, q = (0, 0, sin(theta/2), cos(theta/2)), and the two arguments below become
                 sin(theta) and cos(theta).
*/
double computeYaw(double qx, double qy, double qz, double qw)
{
  const double sin_part = TWO * (qw * qz + qx * qy);
  const double cos_part = ONE - TWO * (qy * qy + qz * qz);

  return std::atan2(sin_part, cos_part);
}

}  // namespace team
