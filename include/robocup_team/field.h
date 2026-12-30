#ifndef ROBOCUP_TEAM_FIELD_H
#define ROBOCUP_TEAM_FIELD_H

// Dimensions of the field and of the robot. The same numbers are defined in
// worlds/soccer_field.sdf and in urdf/robocup_robot.urdf.xacro, they are
// written here so that they can be read from the code as well. The positions
// of the field boundary, the goals, the penalty areas and the starting poses
// of the robots are in config/field.yaml.


// ---------------- the field ----------------
// The field is an octagon: the four corners of a 6 by 5 m rectangle are cut,
// FIELD_CORNER being measured from the corner along each of the two edges.
// A point lies inside the field when
//     |x| <= FIELD_LENGTH / 2,  |y| <= FIELD_WIDTH / 2  and
//     |x| + |y| <= FIELD_LENGTH / 2 + FIELD_WIDTH / 2 - FIELD_CORNER
#define FIELD_LENGTH 6.00
#define FIELD_WIDTH 5.00
#define FIELD_CORNER 0.70

// the goal line is the segment between the centres of the two posts, the two
// goals open towards -x and towards +x
#define GOAL_WIDTH 2.80              // new format: 2.8 m goal (1.40 m to each side of the centre)
#define GOAL_DEPTH 0.40
#define GOAL_HEIGHT 0.30

#define PENALTY_AREA_DEPTH 0.495     // new format: 0.495 m from the goal wall ...
#define PENALTY_AREA_WIDTH 3.52      // ... and 3.52 m wide (1.76 m to each side)
#define CENTER_CIRCLE_RADIUS 0.70

#define WALL_THICKNESS 0.10
#define WALL_HEIGHT 0.30
#define LINE_WIDTH 0.02

#define BALL_RADIUS 0.05


// ---------------- the robot ----------------
// The turtlebot_striker robot of the third project. It has nothing attached
// to it, it hits the ball with its bare front, and its only movable joints
// are the two wheels.
#define BASE_RADIUS 0.16495
#define WHEEL_RADIUS 0.036
#define WHEEL_SEPARATION 0.26
#define MAX_WHEEL_VELOCITY 20.0

// the front of the base, on the x axis of the robot
#define CONTACT_POINT_OFFSET 0.16495

// the centre of a ball touching the front, on the same axis
#define BALL_CONTACT_OFFSET 0.21495


// ---------------- interfaces of the robots ----------------
// Every robot lives in its own namespace, <name> being one of the names
// below.
//   /<name>/wheel_velocity_controller/commands   Float64MultiArray, rad/s
//   /<name>/joint_states                         JointState
//   /model/<name>/pose                           Pose
#define WHEEL_COMMAND_TOPIC_SUFFIX "/wheel_velocity_controller/commands"
#define JOINT_STATES_TOPIC_SUFFIX "/joint_states"
#define BALL_POSE_TOPIC "/model/ball/pose"

#define LEFT_WHEEL_JOINT_NAME "left_wheel_joint"
#define RIGHT_WHEEL_JOINT_NAME "right_wheel_joint"

#endif  // ROBOCUP_TEAM_FIELD_H
