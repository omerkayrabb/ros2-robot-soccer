/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: Points, poses, rectangles and the small geometry helpers that every other file uses
         (no ROS inside).
*/

#pragma once

#include "team_parameters.hpp"

namespace team
{

// a point or a direction in the floor plane
struct Vec2
{
  double x = ZERO;
  double y = ZERO;
}; // struct Vec2

// pose of a robot in the world frame, xi_I = [x, y, theta]
struct Pose
{
  double x = ZERO;
  double y = ZERO;
  double theta = ZERO;
}; // struct Pose

// an axis-aligned rectangle, as written in field.yaml
struct Rect
{
  double x_min = ZERO;
  double y_min = ZERO;
  double x_max = ZERO;
  double y_max = ZERO;
}; // struct Rect

// Brings an angle into [-pi, pi], so that the robot always turns the short way.
double wrapAngle(double angle);

// Distance between two points.
double computeDistance(const Vec2 & a, const Vec2 & b);

// Distance from a point to the segment from a to b.
double computeDistanceToSegment(const Vec2 & point, const Vec2 & a, const Vec2 & b);

// Unit vector pointing from a to b.
Vec2 computeUnitVector(const Vec2 & a, const Vec2 & b);

// Position (x, y) of a pose.
Vec2 getPosition(const Pose & pose);

// A point of the world frame written in the robot frame (x ahead, y to the left).
Vec2 convertToRobotFrame(const Pose & robot, const Vec2 & point);


// true if the point is inside the rectangle grown by margin on every side
bool isInsideRect(const Vec2 & point, const Rect & rect, double margin);

// How deep the point is inside the grown rectangle [m]: positive inside, not positive outside.
double computeDepthInRect(const Vec2 & point, const Rect & rect, double margin);

// true if some point of the segment a-b is inside the rectangle grown by margin.
bool doesSegmentCrossRect(const Vec2 & a, const Vec2 & b, const Rect & rect, double margin);

// Moves a point that is inside the grown rectangle to its nearest edge, on the field side.
Vec2 pushOutOfRect(const Vec2 & point, const Rect & rect, double margin);

// Moves a point inside the field, WALL_MARGIN away from the walls.
Vec2 clampToField(const Vec2 & point, double margin = WALL_MARGIN);

// Yaw (rotation about z) of an orientation quaternion (x, y, z, w).
double computeYaw(double qx, double qy, double qz, double qw);

}  // namespace team
