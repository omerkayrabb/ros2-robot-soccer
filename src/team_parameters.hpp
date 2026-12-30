/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: All constants of my team code in one place: robot limits, the distances, speeds and gains
         of the plan, the zones of the three roles, the parameter and topic names and the log texts.
         The field itself (goals, penalty areas, robot names) is read from config/field.yaml, the
         dimensions of the field and of the robot come from include/robocup_team/field.h.
*/

#pragma once

#include <string>

#include "robocup_team/field.h"

namespace team
{

// ---------------------------------------------------------------------------------------------
// General numbers
// ---------------------------------------------------------------------------------------------
const double ZERO = 0.0;
const double ONE = 1.0;
const double TWO = 2.0;
const double TINY_DISTANCE = 1e-9;     // [m] two points closer than this are the same point
const double FULL_TURN = 6.283185307179586;   // [rad]
const double PI = FULL_TURN / TWO;            // [rad] half a turn
const double DEGREES_PER_HALF_TURN = 180.0;   // [deg] for settings given in degrees
const int FIRST_INDEX = 0;
const int ONE_STEP = 1;
const int TWO_STEPS = 2;
const int X_MIN_INDEX = 0;             // rectangles in field.yaml are [x_min, y_min, x_max, y_max]
const int Y_MIN_INDEX = 1;
const int X_MAX_INDEX = 2;
const int Y_MAX_INDEX = 3;
const int SEGMENT_X1_INDEX = 0;        // segments in field.yaml are [x1, y1, x2, y2]
const int SEGMENT_Y1_INDEX = 1;
const int SEGMENT_X2_INDEX = 2;
const int SEGMENT_Y2_INDEX = 3;

// ---------------------------------------------------------------------------------------------
// Robot (from field.h, the same robot as in the third project)
// ---------------------------------------------------------------------------------------------
const double ROBOT_WHEEL_RADIUS = WHEEL_RADIUS;                       // r [m]
const double HALF_WHEEL_SEPARATION = WHEEL_SEPARATION / TWO;          // l = L / 2 [m]
const double ROBOT_MAX_WHEEL_VELOCITY = MAX_WHEEL_VELOCITY;           // [rad/s]
const double ROBOT_RADIUS = 0.18;         // [m] the real Kobuki (0.177 m), a bit wider than the simulated base
const double ROBOT_BALL_CONTACT = ROBOT_RADIUS + BALL_RADIUS;         // [m] ball centre touching the front

// ---------------------------------------------------------------------------------------------
// Field (from field.h): a point is inside when |x| <= 3, |y| <= 2.5, |x| + |y| <= 4.8
// ---------------------------------------------------------------------------------------------
const double HALF_FIELD_LENGTH = FIELD_LENGTH / TWO;                  // 3.0 m
const double HALF_FIELD_WIDTH = FIELD_WIDTH / TWO;                    // 2.5 m
const double FIELD_CORNER_SUM = HALF_FIELD_LENGTH + HALF_FIELD_WIDTH - FIELD_CORNER;   // 4.8 m
const double WALL_MARGIN = 0.25;       // [m] targets are kept this far inside the walls

// ---------------------------------------------------------------------------------------------
// Pushing the ball (the plan of the third project)
// ---------------------------------------------------------------------------------------------
const double APPROACH_DISTANCE = 0.45;    // [m] Pa = B - 0.45 u, behind the ball
const double RUN_UP_DISTANCE = 0.65;      // [m] Pa of a shot: the robot reaches the shot speed before it touches
                                          // the ball and hits it (the videos showed that a slow push makes the ball
                                          // roll only about 0.5 m)
const double LEAD_IN_LOOKAHEAD = 0.30;    // [m] the lead-in point is this far along the line in front of the robot
const double LINE_UP_ACROSS = 0.05;       // [m] "on the line behind the ball"
const double LINE_UP_HEADING = 0.30;      // [rad] ... and facing the aim within this: push without stopping
const double LINE_UP_RANGE = 0.15;        // [m] ... and at most this much farther back than Pa
const double REALIGN_ACROSS = 0.10;       // [m] while turning on the line, a robot this far off it approaches again
// dribbling is looser than shooting: the push steering corrects a small error while moving, so the robot
// keeps going instead of stopping to turn on the spot (shots keep the strict values above)
const double DRIBBLE_LINE_UP_ACROSS = 0.10;   // [m]
const double DRIBBLE_LINE_UP_HEADING = 0.50;  // [rad]
const double DRIBBLE_ALIGNED_TOLERANCE = 0.25;   // [rad]
const double BEHIND_DISTANCE = 0.2;       // [m] the robot is "behind" when along < -0.2
const double SIDE_DISTANCE = 0.5;         // [m] side point S = B - 0.3 u +- 0.5 n
const double SIDE_BACK_DISTANCE = 0.3;    // [m]
const double LEFT_SIDE = 1.0;
const double RIGHT_SIDE = -1.0;
// The real robot sees itself late and does not turn cleanly at very low rates, so the tolerances are
// wider than in the simulation; the steering during PUSH takes out the small error that is left.
const double AT_POINT_TOLERANCE = 0.08;   // [m] "at the point" (the camera and the wheels are not exact to a few cm)
const double ALIGNED_TOLERANCE = 0.10;    // [rad] "facing the aim" (the push steering corrects the rest)
const double MIN_TURN_SPEED = 0.25;       // [rad/s] slowest turn on the spot (below it the real wheels may stick)
const double REAPPROACH_DISTANCE = 0.15;  // [m] while turning, a ball that moved this much is approached again
const double PUSH_AIM_DISTANCE = 0.15;    // [m] A = B + 0.15 u (close to the ball, so the robot keeps it in the middle of its front)
const double BALL_LOST_SIDEWAYS = 0.20;   // [m] the ball may slide this far to the side of the front before it counts as lost
const double BALL_LOST_AHEAD = 0.95;      // [m] more than RUN_UP_DISTANCE + LINE_UP_RANGE
const double CONTACT_SLACK = 0.03;        // [m] the robot counts as touching the ball up to this gap

// Where the ball is played. In phase two the ball rolls much farther than in the world of phase
// one, like a real ball on the real floor (the launch argument ball_roll sets how much farther), so
// a ball pushed at the top speed reaches the goal from anywhere within SHOT_MAX_DISTANCE, from any
// angle. Every step the robot looks for an open shot:
//   1. it tries SHOT_AIM_COUNT aim points spread over the goal mouth (y = -SHOT_AIM_SPREAD ...
//      +SHOT_AIM_SPREAD from the goal centre, so at least 0.4 m inside the posts) and takes the one
//      whose ball path has the most room: the smallest gap between the path and another robot
//   2. shot: if that aim is closer than SHOT_MAX_DISTANCE, its path has more room than SHOT_ROOM and
//      the robot can stand behind the ball for it (Pa inside the field and outside their penalty
//      area), the ball is pushed at the top speed at it. Once the shot has started, the same aim is
//      kept while its path has more room than SHOT_ROOM_KEEP (no switching between aim points).
//   3. dribble: otherwise the ball is pushed gently towards the shooting spot, SHOT_SPOT_BACK in
//      front of their goal line on the side of the most open aim, so that a shot opens on the way
//      (first straight back out in front of their area if the way would cross it).
// The ball stops after about ball_roll (settings.hpp) metres for every 1 m/s of shot speed. The real value
// is printed by the bridge after every shot ("SHOT RESULT ... ball_roll:=..."); put it in config/robot.yaml.
const double SHOT_MAX_DISTANCE = 2.2;     // [m] a shot starts closer than this to the aim
// On the real field the robot has to let the ball go in front of their penalty area (rule 4), so the
// ball rolls the last part alone. A shot starts only if the robot can touch the ball before it has to
// stop, and if the ball can roll from there over the goal line.
// Without rule 4 the robot may push the ball over the line: the aim is this far inside the goal, and the
// robot stops only in front of the line GOAL_ENTRY behind the goal line.
const double AIM_INSIDE_GOAL = 0.3;       // [m]
const double GOAL_ENTRY = 0.25;           // [m]
const double GOAL_OVER = 0.15;            // [m] the ball should roll at least this far past the goal line
const double SHORTEST_FREE_ROLL = 1.45;   // [m] the shortest free roll from in front of their area (the robot has to stop there)
// Corner shot: if the measured ball_roll is too short for a shot from in front of their area
// (ball_roll x shoot - GOAL_OVER < SHORTEST_FREE_ROLL), the ball is dribbled to the corner spot
// beside their area, close to their goal line, on the side of the ball. From there it only has to
// roll about 1 m to the near side of the goal. The ball is first taken out wide (corner entry
// point, in front of the corner of the area) if the straight way would cross their area.
const double CORNER_SPOT_BACK = 0.4;      // [m] the corner spot: this far in front of their goal line ...
const double CORNER_SPOT_Y = 2.0;         // [m] ... and this far to the side (area edge 1.76 + room for the robot to push)
const double CORNER_ENTRY_BACK = 1.3;     // [m] the corner entry point: this far in front of their goal line, same side
const double SHORTEST_CORNER_ROLL = 1.0;  // [m] the free roll a shot from the corner spot needs to the near side of the goal
const double CORNER_SPOT_TOLERANCE = 0.3; // [m] a ball this close to the corner spot is shot even if the roll looks too short
const double RELEASE_STEP = 0.01;         // [m] step of the search for the point where the ball is let go
const double MIN_PUSH_LENGTH = 0.02;      // [m] the robot has to touch the ball at least this long
const double LONGEST_PUSH = 0.6;          // [m] a shot counts on at most this much pushing: the longer the push, the farther the ball drifts off the line
const double SHOT_ACROSS_KEEP = 0.02;     // [m] ... and the robot is this close to the line behind the ball
const double SHOT_HEADING_KEEP = 0.15;    // [rad] a dribble that already points at the aim goes on into the shot without stopping
const double SHOT_DISTANCE_KEEP = 0.2;    // [m] a started shot is kept up to this much farther
const int SHOT_AIM_COUNT = 5;             // aim points tried over the goal mouth
const double SHOT_AIM_SPREAD = 1.0;       // [m] the outermost aim points, to each side of the goal centre (posts at 1.40 m)
const double SHOT_ROOM = 0.12;            // [m] gap between the ball path and a robot needed to start a shot
const double SHOT_ROOM_KEEP = 0.06;       // [m] gap needed to keep a started shot
const double NO_ROBOT_ROOM = FIELD_LENGTH;    // [m] room of a path with no robot near it
const double BALL_SIZE = BALL_RADIUS;     // [m] radius of the ball
// The shooting spot is wide and early: off-centre, on the side of the ball, and just outside the zone
// where a keeper like mine comes out (0.6 m around its area). A keeper that follows the ball sideways
// then stands on that side, and the far corner opens while it is still on its line.
const double SHOT_SPOT_BACK = 1.7;        // [m] the shooting spot: 1.7 m in front of their goal line (red: x = 1.3)
const double WIDE_SPOT_Y = 0.5;           // [m] ... and 0.5 m to the side of the ball
// While dribbling the robot steers at a point farther ahead of the ball, so it keeps the direction
// and the ball does not drift to the side. For the shot it steers close to the ball
// (PUSH_AIM_DISTANCE), to keep the ball in the middle of its front.
const double FAR_PUSH_AIM_DISTANCE = 0.45;    // [m] A = B + 0.45 u
const double BALL_PATH_MARGIN = 0.1;      // [m] a ball path closer than this to their area counts as crossing it
const double POSITIVE_SIDE = 1.0;
const double NEGATIVE_SIDE = -1.0;
const int STAGE_DRIBBLE = 1;
const int STAGE_SHOT = 2;
const int STAGE_CLEAR = 3;
const double SIDE_SWITCH_Y = 0.2;         // [m] a side (receiving spot, wide spot) changes only when the ball is farther than this from the middle
const double NO_SIDE = 0.0;

// Dribbling around opponents: instead of always pushing straight at the shooting spot, the robot
// tries DRIBBLE_DIRECTION_COUNT directions, DRIBBLE_ANGLE_STEP apart and centred on the way to the
// spot, each DRIBBLE_LENGTH long. It takes the straightest one whose path has more room than
// DRIBBLE_ROOM to every opponent (between two equally straight ones: the one it took last time, then
// the one with more room). If none is open it takes the one with the most room. A direction is only
// tried if it stays in the field, does not cross their area, and the robot can stand behind the ball.
const int DRIBBLE_DIRECTION_COUNT = 7;
const double DRIBBLE_ANGLE_STEP = 0.5236;     // [rad] 30 degrees
const double DRIBBLE_LENGTH = 0.8;            // [m] how far ahead a direction is checked
const double DRIBBLE_ROOM = 0.2;              // [m] room needed to call a direction open
const double DRIBBLE_ROOM_KEEP = 0.1;         // [m] room needed to keep the direction taken last time
const int NO_INDEX = -1;

// A ball next to a wall: the robot cannot stand straight behind it. ESCAPE_DIRECTION_COUNT directions all
// around the ball are tried, the robot standing as far behind the ball as the wall lets it, and the one
// closest to the wanted direction is taken. If there is none (for example a ball less than a robot radius
// in front of an area line), the robot waits: such a ball has to be moved by hand.
const int ESCAPE_DIRECTION_COUNT = 24;
const double ESCAPE_LENGTH = 0.4;             // [m] how far ahead a direction is checked
const double ESCAPE_BEND = 0.6;               // [rad] the wall may turn the push this much
const double ESCAPE_KEEP = 0.3;               // [rad] the direction taken last time counts as this much closer
const double BALL_WALL_MARGIN = 0.04;         // [m] a ball next to a wall is at least this far inside
const double STAND_CLEARANCE = 0.36;          // [m] the robot has to stand at least this far from the ball
const double STALL_TIME = 1.0;                // [s] a push stopped by the safety rules for this long is given up

// Following up a shot: when the ball is close to their goal (closer than FOLLOW_UP_ZONE to their goal
// line), the defender comes forward to the follow-up spot in front of their area, on the far side
// (where a blocked or deflected shot often goes), instead of guarding my goal. There the one of the
// two that is clearly closer to the ball (by FOLLOW_UP_MARGIN) plays it, and the other waits at the
// follow-up spot, so they do not both drive at the ball.
// ---------------- the striker (striker.cpp) ----------------
const double BEHIND_MIN = 0.12;       // [m] the robot is behind the ball when along < -0.12
const double LEAD_IN = 0.35;          // [m] the lead-in point is this far along the line in front of the robot
const double LINE_ACROSS = 0.12;      // [m] lined up: at most this far off the line behind the ball ...
const double LINE_HEADING = 0.55;     // [rad] ... facing the aim within this ...
const double LINE_RANGE = 0.90;       // [m] ... and at most this far from the ball
const double FRONT_AHEAD = 0.80;      // [m] the push goes on while the ball is at most this far ahead ...
const double FRONT_SIDE = 0.18;       // [m] ... at most this far to the side ...
const double FRONT_HEADING = 1.00;    // [rad] ... and the robot faces the aim within this
const double PUSH_AHEAD = 0.25;       // [m] steering point A = B + 0.25 u while touching the ball
const double PURSUIT_LOOKAHEAD = 0.30; // [m] before the touch: steer at the point of the push line this far ahead of the
                                      //     robot (pure pursuit), not at the contact point right in front of it (that
                                      //     point is centimetres away just before the touch: tiny offsets swung omega)
const double SCORE_AIM_Y = 0.60;      // [m] a shot is also tried this far to each side of the goal centre
                                      //     (new 2.8 m goal, posts at 1.40; was 0.35 with posts at 0.59). Not wider:
                                      //     from 1 m in front of their goal 0.8 m is a 43 deg turn next to their
                                      //     area (sim test 23.12: the striker circled the ball into the area line);
                                      //     0.6 m still passes a keeper in the middle with 0.2 m room
const double CUTBACK_MARGIN = 0.10;   // [m] cutback corner: the ball is past the front edge of their area less this ...
const double CUTBACK_DISTANCE = 0.50; // [m] ... and is pulled back to this far in front of that edge ...
const double CUTBACK_SIDE = 0.50;     // [m] ... this far from the goal centre on the side of the ball
const double KEEPER_ZONE = 1.6;       // [m] an opponent this close to the centre of their goal line is their keeper
                                      //     (it can now stand up to 1.4 m to the side; was 1.2)
const double KEEPER_AIM_Y = 1.00;     // [m] the open corner: this far from the goal centre, away from the keeper
                                      //     (posts at 1.40: 40 cm from the post; was 0.40 with posts at 0.59)
const double LAST_CHANCE_ZONE = 1.6;  // [m] a ball this close to their goal line is shot even if the roll looks short
const double START_GRACE_TIME = 3.0;  // [s] the bridge waits before it starts: no stuck check in this time
const double AROUND_RADIUS = 0.45;    // [m] going round the ball: on a circle of this radius ...
const double AROUND_STEP = 1.05;      // [rad] ... aiming 60 degrees further round towards the back each step
const double SIDE_SWITCH_ANGLE = 0.52; // [rad] the side is changed only if the robot is 30 degrees past the front
const double BALL_VELOCITY_TAU = 0.25; // [s] time constant of the filter on the ball velocity
const double BALL_JUMP_SPEED = 4.0;   // [m/s] faster than this is a jump (ball put back), not a velocity
const double BALL_STILL_SPEED = 0.05; // [m/s] slower than this the ball counts as lying still
const double BALL_LOOKAHEAD_TIME = 1.0; // [s] the ball is predicted at most this far ahead
const double SHOT_FRONT_AHEAD = 1.20; // [m] a started shot goes on while the ball is at most this far ahead ...
const double SHOT_FRONT_SIDE = 0.18;  // [m] ... and at most this far to the side (a ball further off has gone)
const double SHOT_MAX_TURN = 0.6;     // [rad/s] a shot pushing the ball turns at most this fast (the log of 21.12:
                                      // turning at 1-3 rad/s while pushing sent the ball into their area, not the goal)
const double TOUCH_SPEED = 0.30;      // [m/s] a dribble touches the ball at this speed ...
const double TOUCH_GAIN = 2.0;        // [1/s] ... plus 2 m/s for every metre of gap still left
const double STAND_BACK = 0.30;       // [m] the robot must be able to stand this far behind the ball ...
const double AIM_TURN_STEP = 0.2618;  // [rad] ... otherwise the aim is turned in 15 degree steps, to both sides ...
const int AIM_TURN_STEPS = 9;         // ... at most this many to each side (135 degrees) ...
const double AIM_TURNED_LENGTH = 1.0; // [m] ... and a turned aim is this far from the ball
const double WALL_LINE_ACROSS = 0.22; // [m] lined up with a turned aim (the robot can only be on the field side)
const double WALL_STEER_MARGIN = 0.30;   // [m] the push steering point stays this far inside the walls (the bridge stops the robot 0.20 from a wall)
const double AIM_FOLLOW = 0.40;       // the aim moves towards the side of the ball by this part of its height ...
const double AIM_MAX_Y = 0.60;        // [m] ... at most this far from the goal centre (posts at 1.40: 0.8 m from
                                      //     the post for direction errors; was 0.35 with posts at 0.59)
const double WAIT_GAP = 0.45;         // [m] waiting point: this far outside the penalty area ...
const double WAIT_MAX_Y = 1.50;       // [m] ... at the height of the ball, at most this far from the middle
                                      //     (the area is now 1.76 m to each side; was 0.90)
const double WAIT_TOLERANCE = 0.20;   // [m] closer than this to the waiting point the robot only faces the ball
const double STUCK_MOVE = 0.08;       // [m] while playing, neither the robot nor the ball has moved this much ...
const double STUCK_TIME = 1.5;        // [s] ... for this long: the robot backs off
const double BACK_TIME = 0.8;         // [s] backing off lasts this long ...
const double BACK_SPEED = 0.20;       // [m/s] ... backwards at this speed ...
const double BACK_TURN = 1.5;         // [rad/s] ... turning at this rate
const double FOLLOW_UP_ZONE = 2.0;        // [m] from their goal line (red: ball at x > 1.0)
const double FOLLOW_UP_BACK = 1.6;        // [m] the follow-up spot: in front of their goal line (red: x = 1.4) ...
const double FOLLOW_UP_Y = 0.6;           // [m] ... and to the far side, away from the ball
const double FOLLOW_UP_MARGIN = 0.3;      // [m] "clearly closer to the ball"

// ---------------------------------------------------------------------------------------------
// Gains (the speeds are in settings.hpp)
// ---------------------------------------------------------------------------------------------
const double ARRIVAL_DECELERATION = 0.8;  // [m/s^2] a robot driving to a point brakes at most this hard ...
const double ARRIVAL_GAIN = 3.0;          // [1/s] ... and at most at v = 3 d in the last centimetres
// the dynamic window approach (motion.cpp, planDynamicWindow)
const double DWA_ACCELERATION = 1.5;      // [m/s^2] the speed grows at most this fast (as in the bridge)
const double DWA_TURN_ACCELERATION = 6.0; // [rad/s^2] the turning rate changes at most this fast
const int DWA_SPEED_SAMPLES = 7;          // speeds tried in the window
const int DWA_TURN_SAMPLES = 11;          // turning rates tried in the window
const double DWA_HORIZON = 1.0;           // [s] how long every (v, omega) is predicted
const double DWA_STEP = 0.1;              // [s] step of the prediction
const double DWA_MIN_GAP = 0.05;          // [m] smallest gap allowed between two robot bodies on an arc
const double DWA_CLEARANCE_CAP = 0.5;     // [m] gaps larger than this all count as free
const double DWA_NEAR_TARGET = 0.05;      // [m] an arc that ends this close to the target has no heading error
const double DWA_WALL_MARGIN = 0.25;      // [m] the robot centre stays this far inside the walls
const double DWA_ESCAPE_RANGE = 1.0;      // [m] a robot this close in front is turned away from when no arc may go forward
const double DWA_STUCK_SPEED = 0.05;      // [m/s] allowed arcs all slower than this (and than the window) mean stuck
const double DWA_ZONE_TIME = 1.0;         // [s] arcs that put another robot in the zone of rule 2 this soon are not allowed
const double DWA_HEADING_WEIGHT = 1.0;    // weights of the score
const double DWA_PROGRESS_WEIGHT = 1.0;
const double DWA_CLEARANCE_WEIGHT = 0.3;
const double DWA_SPEED_WEIGHT = 0.5;     // prefers the top speed (higher made it overshoot the point behind the ball)
const double ANGULAR_GAIN = 3.0;          // [1/s] omega = 3 e

// ---------------------------------------------------------------------------------------------
// Avoiding the other robots (potential function of chapter 5 + a safety stop)
// ---------------------------------------------------------------------------------------------
// Artificial potential function of chapter 5 (workspace): U(X) = gamma(X, G)^k / beta(X) with
//   gamma(X, G) = (X - G)^T (X - G)
//   beta(X)     = product over the other robots of (X - O_i)^T (X - O_i) - (rho_r + rho_i)^2
// rho_r, rho_i: radii of the disks around my robot and the other robot.
const double NAVIGATION_EXPONENT = 20.0;  // k: how strongly the goal pulls compared with the robots
const double ENCIRCLING_DISTANCE = ROBOT_RADIUS + ROBOT_RADIUS;   // [m] rho_r + rho_i
const double SMALLEST_BETA = 0.0001;      // [m^2] gamma and beta_i are not taken below this (no division by zero; a robot that touches this one pushes very hard)
const double INFLUENCE_DISTANCE = 0.8;    // [m] only robots closer than this are put in beta (far robots do not bend the path)
const double SAFETY_AHEAD = 0.40;         // [m] a robot centre closer than this in front ... (was 0.45: that stopped and turned
                                          //     away a robot contesting the ball, robots on both sides of it are 0.46 apart)
const double SAFETY_SIDE = 0.32;          // [m] ... and within this to the side makes the robot stop
const double ESCAPE_TURN_SPEED = 1.0;     // [rad/s] a robot stopped by another one turns away from it this fast
const double ESCAPE_TIME = 1.0;           // [s] ... keeps turning away this long ...
const double ESCAPE_FORWARD_SPEED = 0.30; // [m/s] ... and drives forward this fast meanwhile
// Collision guard (motion.cpp, guardAgainstCollisions), the last check of every command of every role:
// the motion of the next COLLISION_HORIZON is predicted from (v, omega); if it would bring my robot closer
// than COLLISION_CLEARANCE (centre to centre) to another robot, v is cut to 60 %, 30 %, then 0. Turning on
// the spot is always allowed and moving away from a robot is never stopped (rule 2: the robot that moves
// towards the other is responsible; a robot that stands still is not). Forwards and backwards.
const double COLLISION_CLEARANCE = 2.0 * ROBOT_RADIUS + 0.06;  // [m] two robot radii + 6 cm (0.42 m): two robots touching
                                          //     the ball from both sides are 0.46 apart, so a ball an opponent holds can still be played
const double SIDESTEP_SPEED_PART = 0.6;   // ... if the way is blocked, an arc at this part of the speed ...
const double SIDESTEP_TURNS[] = {1.0, -1.0, 2.0, -2.0, 3.0, -3.0}; // [rad/s] ... turning this much more or less is tried
const double COLLISION_HORIZON = 0.60;    // [s] camera, network and braking, with room to spare
const double COLLISION_STEP = 0.05;       // [s] prediction step

// ---------------------------------------------------------------------------------------------
// Rules 4 and 5: penalty areas
// ---------------------------------------------------------------------------------------------
// The whole robot must stay out, so the areas are grown by the robot radius and a margin.
const double AREA_MARGIN = ROBOT_RADIUS + 0.03;   // [m]
const double STAND_MARGIN = AREA_MARGIN + 0.04;   // [m] the same for the place behind the ball
const double LOOK_AHEAD = 0.04;           // [m] the point checked in front of the robot
// The robot needs a moment to stop, so the point is checked farther ahead at higher speed:
// look ahead = LOOK_AHEAD + v * STOPPING_TIME.
const double STOPPING_TIME = 0.25;        // [s] real robot: camera, network and braking
// Targets (waiting points, Pa, S) are kept farther out, so that a robot standing at its target
// can drift or be nudged a little without entering the area.
const double TARGET_MARGIN = AREA_MARGIN + 0.12;  // [m]
// A path that would cross a forbidden area goes around it, through the corner of the area that
// gives the shorter way, kept TARGET_MARGIN outside. The path is checked every SEGMENT_STEP.
const double SEGMENT_STEP = 0.05;         // [m]
const int NUMBER_OF_CORNERS = 4;

// ---------------------------------------------------------------------------------------------
// Roles
// ---------------------------------------------------------------------------------------------
// A (keeper): stands on a line in front of its own goal and follows the ball sideways, and clears
// the ball out of its own penalty area.
const double KEEPER_MAX_Y = 1.20;         // [m] the keeper stays between the posts (new 2.8 m goal: posts at 1.40,
                                          //     less the robot radius and 2 cm; was 0.45 for the 1.2 m goal)
const double GOAL_HALF_WIDTH = GOAL_WIDTH / TWO;   // [m] from the goal centre to a post (1.40 m, new format)
// B (striker): plays the ball in the other half, waits beside the halfway line otherwise.
const double STRIKER_WAIT_X = -0.2;       // [m] towards my goal from the halfway line (red side)
const double STRIKER_WAIT_Y = 1.2;        // [m] on the side away from the ball
// C (defender): plays the ball in my half, guards the line from my goal to the ball otherwise.
const double DEFENDER_GUARD_DISTANCE = 1.5;   // [m] from the centre of my goal
// keeper and defender built on the striker's movement (keeper.cpp, defender.cpp)
const double KEEPER_NEAR_LINE = 0.50;     // [m] closer than this the keeper drives straight onto its line
const double KEEPER_ON_LINE = 0.10;       // [m] the keeper is on its line within this ...
const double KEEPER_ALIGN = 0.35;         // [rad] ... facing along it within 20 degrees ...
const double KEEPER_LEAVE_LINE = 0.30;    // [m] ... and leaves it only if pushed this far off
const double KEEPER_SLIDE_GAIN = 3.0;     // [1/s] ... at v = 3 (distance along the line) close to the guard point ...
const double KEEPER_SLIDE_BRAKE = 0.8;    // [m/s^2] ... farther away at v = sqrt(2 * this * distance), so it brakes smoothly ...
const double KEEPER_SLIDE_TOLERANCE = 0.01; // [m] ... and stops within 1 cm of a guard point that stands still
const double KEEPER_GUARD_TAU = 0.10;     // [s] the guard point is smoothed (camera noise) ...
const double KEEPER_RATE_TAU = 0.20;      // [s] ... and so is its speed, which the keeper follows directly
const double KEEPER_TURN_FADE = 0.10;     // [m/s] the heading correction fades out below this speed (no wiggle when v changes sign)
const double KEEPER_LINE_GAIN = 2.0;      // [rad/m] heading correction back onto the line ...
const double KEEPER_LINE_TURN = 0.5;      // [rad] ... at most this much
const double KEEPER_BALL_CLEARANCE = 0.30; // [m] the keeper does not slide into a ball this close ahead ...
const double KEEPER_BALL_FRONT = -0.03;   // [m] ... that is behind its centre (towards my goal) by more than 3 cm: a ball beside
                                          //     the keeper is blocked with its side (pushed along the line, not goalwards)
const double KEEPER_BALL_GAP = 0.03;      // [m] a ball lying on the keeper line: the keeper stands this far in front of it
const double KEEPER_INCOMING_OFF = 0.08;  // [m/s] ... and is followed until it is slower than this (no switching back and forth)
const double KEEPER_INCOMING_SPEED = 0.15; // [m/s] a ball rolling towards my goal faster than this is stopped, not chased
const double KEEPER_WIDE_MARGIN = 0.20;   // [m] a ball that will cross the keeper line farther than this outside a post
                                          //     misses: it is not chased (no lunge to the side and back)
const double KEEPER_LATCH_DISTANCE = 0.80; // [m] a ball rolling in closer than this to the keeper line: its crossing point is
                                          //     kept (camera noise on the direction must not pull the keeper back)
const double KEEPER_BOX_MARGIN = 0.02;    // [m] the whole keeper stays this far inside my penalty area ...
const double KEEPER_BOX_BACK = ROBOT_RADIUS + 0.02; // [m] ... and its centre this far in front of my goal line
const double DEFENDER_PLAY_LINE = 0.0;    // [m] the defender goes for a ball in my half (behind this line) ...
const double DEFENDER_RELEASE_LINE = 0.50; // [m] ... and keeps playing it until it is this far into their half
const double DEFENDER_HALF_MARGIN = 0.30; // [m] its guard point stays this far inside my half
// C (defender, defender.cpp): never attacks, only reacts to a ball in my half.
const double DEFENDER_POST_DISTANCE = 1.5;  // [m] the post: this far in front of my goal line ...
const double DEFENDER_POST_Y_GAIN = 0.4;    // ... shifted sideways by this part of the ball's y ...
const double DEFENDER_POST_MAX_Y = 1.0;     // ... at most this far from the middle (new 2.8 m goal; was 0.8)
const double DEFENDER_ENTER_DEPTH = -0.10;  // [m] the defender reacts once the ball is 10 cm behind the halfway line (camera noise at kick-off) ...
const double DEFENDER_LEAVE_DEPTH = 0.30;   // ... and goes back to its post once the ball is this far into their half
const double DEFENDER_PRESS_DEPTH = 0.30;   // [m] the robot centre goes at most this far into their half (pressing)
const double DEFENDER_PATH_SPEED = 0.12;    // [m/s] a ball faster than this has a path to cut ...
const double DEFENDER_INCOMING_SPEED = 0.05; // [m/s] ... if it rolls towards my goal faster than this
const double DEFENDER_LEAD_TIME = 0.40;     // [s] a rolling ball is met where it will be at most this soon (no long prediction:
                                            //     a far prediction jumps around and turned the robot back and forth)
const double DEFENDER_CHASE_GAP = 0.30;     // [m] ... the robot centre goes this far goal-side of that point, facing the ball
const double DEFENDER_REVERSE_RANGE = 0.80; // [m] a target behind the robot closer than this is reached backwards ...
const double DEFENDER_REVERSE_ANGLE = 1.9;  // [rad] ... "behind": more than 110 deg off the heading (no half turns)
const double DEFENDER_BLOCK_GAP = 0.45;     // [m] blocking: this far from the ball towards my goal
const double DEFENDER_CLEAR_RANGE = 0.70;   // [m] the defender clears only closer than this to the ball ...
const double DEFENDER_CLEAR_COS = 0.5;      // ... and within 60 deg of the line ball -> my goal
const double DEFENDER_CLEAR_SPEED = 0.35;   // [m/s] a ball rolling towards my goal faster than this is stopped first ...
const double DEFENDER_TACKLE_RANGE = 0.50;  // [m] ... unless it is this close: then it is played at once (a dribble at my goal
                                            //     is tackled, the defender does not stand and wait in front of it)
const double DEFENDER_SCRUM_RANGE = 0.50;   // [m] a ball at a wall is not played only while an opponent is this close to it
const double DEFENDER_CLEAR_X = 1.5;        // [m] a clear aims this far into their half ...
const double DEFENDER_CLEAR_Y = 1.5;        // ... on the side of the ball, this far from the middle
const double DEFENDER_SHOT_ROOM = 0.25;     // [m] a clear goes at their goal at the shot speed if the ball path has this much room ...
const double DEFENDER_SHOT_ROOM_KEEP = 0.12; // [m] ... and stays a shot while it has this much
const double DEFENDER_TEAMMATE_MARGIN = 0.40; // [m] a team-mate closer to the ball by this plays it (the striker)
const double DEFENDER_KEEPER_ZONE = 0.10;   // [m] a team-mate this close to my area is the keeper, not counted (the area is
                                            //     now 3.52 m wide: 0.30 would also catch the striker coming back on a wing)
const double DEFENDER_MATE_ON_BALL = 0.60;  // [m] a team-mate this close to the ball (or closer than me) has it ...
const double DEFENDER_COVER_GAP = 1.0;      // [m] ... then the defender covers this far behind the ball towards my goal ...
const double DEFENDER_MATE_ROOM = 0.70;     // [m] ... at least this far from that team-mate
const double DEFENDER_MATE_IDLE_TIME = 1.0; // [s] a team-mate that has not moved DEFENDER_MATE_IDLE_MOVE in this long is idle
const double DEFENDER_MATE_IDLE_MOVE = 0.05; // [m]  (switched off, taken off for 30 s, ...): it is not "on the ball"
const double DEFENDER_WALL_BALL = 0.17;     // [m] a ball centre this close to a wall is not cleared, only blocked
const double DEFENDER_ARRIVE = 0.06;        // [m] closer than this to its target the robot only faces the ball
const double DEFENDER_TARGET_TAU = 0.15;    // [s] the target point is smoothed (camera noise) ...
const double DEFENDER_TARGET_JUMP = 0.50;   // [m] ... except a jump bigger than this, followed at once
const double ARRIVE_LEAVE = 0.12;           // [m] once at its target, the defender drives again only when it is this far off
const double REVERSE_CHECK = 0.30;          // [m] driving backwards, the point this far behind must not be deeper in a
                                            //     forbidden area (the safety rules only check forward motion)
// B and C: when the ball is inside the penalty area of the other team none of my robots may touch it,
// so the robot waits in front of that area for the ball to come out
const double REBOUND_DISTANCE = 0.6;      // [m] in front of the area
const double REBOUND_MAX_Y = 0.8;         // [m]
const double POSE_KEEP_TIME = 30.0;                // [s] another robot not seen for this long is taken off the field (it stays
                                                   //     where it was last seen until then: a robot standing still whose
                                                   //     markers are lost for a moment is still there; was 3 s)
const double OBSTACLE_KEEP_TIME = 1.0;             // [s] the obstacle list of the bridge is used while it is this fresh
const std::string OBSTACLE_TOPIC = "/obstacles";   // PoseArray from the bridge: tracked rigid bodies that are not known robots
// shared: the ball is "in my half" when it is behind the halfway line, x = 0
const double HALFWAY_X = 0.0;

// ---------------------------------------------------------------------------------------------
// Timing
// ---------------------------------------------------------------------------------------------
const double CONTROL_RATE = 50.0;                  // control steps per second
const double CONTROL_PERIOD = ONE / CONTROL_RATE;  // [s]
const double PRINT_PERIOD = 1.0;                   // [s]

// ---------------------------------------------------------------------------------------------
// ROS names
// ---------------------------------------------------------------------------------------------
const std::string NODE_NAME = "player";
const std::string PARAM_ROBOT = "robot";        // my robot, the rigid body name, e.g. robot6
const std::string PARAM_ROLE = "role";          // A, B or C
const std::string PARAM_TEAM = "team";          // red or blue
const std::string DEFAULT_ROBOT = "robot6";
const std::string DEFAULT_ROLE = "B";
const std::string DEFAULT_TEAM = "red";
const std::string TEAM_RED = "red";
const std::string TEAM_BLUE = "blue";
const std::string ROLE_KEEPER = "A";
const std::string ROLE_STRIKER = "B";
const std::string ROLE_DEFENDER = "C";
const std::string PARAM_APPROACH_SPEED = "speed";
const std::string PARAM_DRIBBLE_SPEED = "dribble";
const std::string PARAM_SHOOT_SPEED = "shoot";
const std::string PARAM_TURN_SPEED = "turn";
const std::string PARAM_BALL_ROLL = "ball_roll";
const std::string PARAM_SOLO = "solo";
const std::string PARAM_PENALTY_RULE = "penalty_rule";
const std::string PARAM_CUTBACK = "cutback";
const std::string PARAM_KEEPER_AIM = "keeper_aim";
const std::string PARAM_SHOT_ANGLE = "shot_angle_deg";
const std::string PARAM_KEEPER_LINE = "keeper_line";
const std::string STATE_TOPIC_SUFFIX = "/player_state";   // the bridge allows the shot speed only in NAME_SHOT
const std::string COMMAND_TOPIC_SUFFIX = "/player_command";   // (v, omega) for the bridge, geometry_msgs/Twist
const std::string PARAM_PLANNER = "planner";
const std::string PLANNER_DWA = "dwa";               // dynamic window approach
const std::string PLANNER_POTENTIAL = "potential";   // potential function of chapter 5
const std::string PARAM_ROBOTS_SUFFIX = ".robots";
const std::string PARAM_GOAL_LINE_SUFFIX = ".goal_line";
const std::string PARAM_PENALTY_AREA_SUFFIX = ".penalty_area";
const std::string TOPIC_ROOT = "/";
const std::string MODEL_POSE_PREFIX = "/model/";
const std::string MODEL_POSE_SUFFIX = "/pose";
const int QUEUE_DEPTH = 10;
const int NUMBER_OF_WHEELS = 2;
const int LEFT_WHEEL_INDEX = 0;        // commands are [left, right] in rad/s
const int RIGHT_WHEEL_INDEX = 1;

// ---------------------------------------------------------------------------------------------
// Log texts
// ---------------------------------------------------------------------------------------------
const int LOG_DECIMALS = 2;
const std::string LOG_START = "player started: ";
const std::string LOG_ROLE = ", role ";
const std::string LOG_STATE = "state ";
const std::string LOG_ROBOT = "  robot (";
const std::string LOG_BALL = ")  ball (";
const std::string LOG_SEP = ", ";
const std::string LOG_V = ")  v = ";
const std::string LOG_OMEGA = "  omega = ";
const std::string LOG_STOP = "  [safety stop]";
const std::string LOG_CUTBACK = "  [cutback: pulling the ball out of the corner]";
const std::string LOG_OPEN_CORNER = "  [open corner: aiming away from their keeper]";

// state names for the log
const std::string NAME_APPROACH = "APPROACH";
const std::string NAME_ALIGN = "ALIGN";
const std::string NAME_PUSH = "PUSH";
const std::string NAME_HOLD = "HOLD";
const std::string NAME_BLOCKED = "BLOCKED";    // the ball cannot be played from where it lies
const std::string NAME_SHOT = "SHOT";      // PUSH with the ball on its way to the goal
const std::string NAME_BEHIND = "BEHIND";      // striker: getting behind the ball
const std::string NAME_DRIBBLE = "DRIBBLE";    // striker: pushing the ball
const std::string NAME_WAIT = "WAIT";          // striker: the ball is in a penalty area, waiting outside
const std::string NAME_BACK = "BACK";          // striker: no progress, backing off
const std::string NAME_GUARD = "GUARD";        // keeper: on its line / defender: on its guard point
const std::string NAME_CLEAR = "CLEAR";        // defender: playing the ball up the field
const std::string NAME_POST = "POST";          // defender: the ball is in their half, at its post
const std::string NAME_INTERCEPT = "INTERCEPT"; // defender: getting onto the path of a rolling ball
const std::string NAME_BLOCK = "BLOCK";        // defender: between a (nearly) still ball and my goal
const std::string NAME_COVER = "COVER";        // defender: the striker has the ball, cover behind it
const std::string NAME_SETUP = "SETUP";        // keeper: getting onto its line, facing along it

}  // namespace team
