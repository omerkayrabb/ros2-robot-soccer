/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: Implementation of the player node (see player_node.hpp).
         Every control step (CONTROL_RATE times per second):
           1. the latest poses of the robots and of the ball are put into the GameView,
           2. the role gives (v, omega),
           3. the inverse velocity kinematics gives the wheel velocities, they are kept inside the
              wheel limit and turned back into (v, omega) (the forward velocity kinematics),
           4. (v, omega) is published to the bridge of my robot.
*/

#include "player_node.hpp"

#include <chrono>
#include <functional>
#include <iomanip>
#include <sstream>

namespace team
{

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Role from its letter.
Input: letter - A, B or C
Output: KEEPER for A, STRIKER for B, DEFENDER otherwise
Additional info: none
*/
Role readRole(const std::string & letter)
{
  Role role = Role::DEFENDER;

  // pick the role of the letter
  if (letter == ROLE_KEEPER)
  {
    role = Role::KEEPER;
  }
  else if (letter == ROLE_STRIKER)
  {
    role = Role::STRIKER;
  } // if-else

  return role;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Rectangle from field.yaml.
Input: values - [x_min, y_min, x_max, y_max]
Output: the rectangle
Additional info: none
*/
Rect readRect(const std::vector<double> & values)
{
  Rect rect;

  rect.x_min = values[X_MIN_INDEX];
  rect.y_min = values[Y_MIN_INDEX];
  rect.x_max = values[X_MAX_INDEX];
  rect.y_max = values[Y_MAX_INDEX];

  return rect;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Centre of a goal line from field.yaml.
Input: values - [x1, y1, x2, y2], the two ends of the goal line
Output: the middle of the line
Additional info: none
*/
Vec2 readGoalCentre(const std::vector<double> & values)
{
  Vec2 centre;

  centre.x = (values[SEGMENT_X1_INDEX] + values[SEGMENT_X2_INDEX]) / TWO;
  centre.y = (values[SEGMENT_Y1_INDEX] + values[SEGMENT_Y2_INDEX]) / TWO;

  return centre;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Constructor: parameters, field, subscriptions, publisher and the control timer.
Input: none
Output: none
Additional info: Nothing is commanded until my pose and the ball have arrived.
*/
PlayerNode::PlayerNode()
: rclcpp::Node(NODE_NAME),
  robot_name_(declare_parameter<std::string>(PARAM_ROBOT, DEFAULT_ROBOT)),
  team_name_(declare_parameter<std::string>(PARAM_TEAM, DEFAULT_TEAM)),
  player_(readRole(declare_parameter<std::string>(PARAM_ROLE, DEFAULT_ROLE)), readSettings()),
  view_(),
  own_index_(FIRST_INDEX),
  own_team_size_(FIRST_INDEX),
  ball_received_(false),
  time_since_print_(PRINT_PERIOD)
{
  readField();
  subscribeToRobots();

  ball_subscription_ = create_subscription<geometry_msgs::msg::Pose>(
    BALL_POSE_TOPIC, QUEUE_DEPTH, std::bind(&PlayerNode::onBallPose, this, std::placeholders::_1));
  // other tracked rigid bodies (a robot with an unknown name, standing idle, ...): avoided like robots
  obstacle_age_ = OBSTACLE_KEEP_TIME;
  obstacle_subscription_ = create_subscription<geometry_msgs::msg::PoseArray>(
    OBSTACLE_TOPIC, QUEUE_DEPTH,
    [this](const geometry_msgs::msg::PoseArray & message)
    {
      obstacles_.clear();
      for (const auto & pose : message.poses)
      {
        Vec2 position;
        position.x = pose.position.x;
        position.y = pose.position.y;
        obstacles_.push_back(position);
      } // for
      obstacle_age_ = ZERO;
    });
  command_publisher_ = create_publisher<geometry_msgs::msg::Twist>(
    TOPIC_ROOT + robot_name_ + COMMAND_TOPIC_SUFFIX, QUEUE_DEPTH);
  state_publisher_ = create_publisher<std_msgs::msg::String>(
    TOPIC_ROOT + robot_name_ + STATE_TOPIC_SUFFIX, QUEUE_DEPTH);
  control_timer_ = create_wall_timer(
    std::chrono::duration<double>(CONTROL_PERIOD), std::bind(&PlayerNode::onControlTimer, this));

  std::ostringstream text;
  text << LOG_START << robot_name_ << LOG_ROLE << get_parameter(PARAM_ROLE).as_string();
  RCLCPP_INFO_STREAM(get_logger(), text.str());
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Reads the numbers that are tuned at the field.
Input: none (the parameters come from the launch file)
Output: the settings
Additional info: The defaults are the ones of settings.hpp.
*/
Settings PlayerNode::readSettings()
{
  Settings settings;

  settings.approach_speed = declare_parameter<double>(PARAM_APPROACH_SPEED, settings.approach_speed);
  settings.dribble_speed = declare_parameter<double>(PARAM_DRIBBLE_SPEED, settings.dribble_speed);
  settings.shoot_speed = declare_parameter<double>(PARAM_SHOOT_SPEED, settings.shoot_speed);
  settings.turn_speed = declare_parameter<double>(PARAM_TURN_SPEED, settings.turn_speed);
  settings.ball_roll = declare_parameter<double>(PARAM_BALL_ROLL, settings.ball_roll);
  settings.solo = declare_parameter<bool>(PARAM_SOLO, settings.solo);
  settings.penalty_rule = declare_parameter<bool>(PARAM_PENALTY_RULE, settings.penalty_rule);
  settings.cutback = declare_parameter<bool>(PARAM_CUTBACK, settings.cutback);
  settings.keeper_aim = declare_parameter<bool>(PARAM_KEEPER_AIM, settings.keeper_aim);
  settings.shot_start_heading = declare_parameter<double>(
    PARAM_SHOT_ANGLE, settings.shot_start_heading * DEGREES_PER_HALF_TURN / PI) * PI / DEGREES_PER_HALF_TURN;
  settings.keeper_line = declare_parameter<double>(PARAM_KEEPER_LINE, settings.keeper_line);
  settings.use_dynamic_window =
    declare_parameter<std::string>(PARAM_PLANNER, PLANNER_DWA) != PLANNER_POTENTIAL;

  return settings;
}

/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Summary: Reads the goals and the penalty areas of both teams and the names of all robots.
Input: none (the parameters come from config/field.yaml)
Output: none
Additional info: My goal and area belong to my team, the others to the other team. Red attacks
                 towards +x, so attack_sign is the sign of x of the goal my team attacks. The
                 robots of my team come first in robot_names_, so the first own_team_size_ are my
                 team-mates (and me).
*/
void PlayerNode::readField()
{
  const std::string other_team = (team_name_ == TEAM_RED) ? TEAM_BLUE : TEAM_RED;

  view_.own_goal = readGoalCentre(
    declare_parameter<std::vector<double>>(team_name_ + PARAM_GOAL_LINE_SUFFIX));
  view_.other_goal = readGoalCentre(
    declare_parameter<std::vector<double>>(other_team + PARAM_GOAL_LINE_SUFFIX));
  view_.own_area = readRect(
    declare_parameter<std::vector<double>>(team_name_ + PARAM_PENALTY_AREA_SUFFIX));
  view_.other_area = readRect(
    declare_parameter<std::vector<double>>(other_team + PARAM_PENALTY_AREA_SUFFIX));
  view_.attack_sign = (view_.other_goal.x > ZERO) ? ONE : -ONE;

  // without rule 4 only a line inside the goal is left of their area, so the robot may push the ball in
  if (!get_parameter(PARAM_PENALTY_RULE).as_bool())
  {
    view_.other_area.x_min = view_.other_goal.x + view_.attack_sign * GOAL_ENTRY;
    view_.other_area.x_max = view_.other_area.x_min;
  } // if

  // all robots: my team first, then the other team
  const std::vector<std::string> own_robots =
    declare_parameter<std::vector<std::string>>(team_name_ + PARAM_ROBOTS_SUFFIX);
  const std::vector<std::string> other_robots =
    declare_parameter<std::vector<std::string>>(other_team + PARAM_ROBOTS_SUFFIX);
  robot_names_ = own_robots;
  own_team_size_ = own_robots.size();
  robot_names_.insert(robot_names_.end(), other_robots.begin(), other_robots.end());
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: One pose subscription for every robot.
Input: none
Output: none
Additional info: The index of the robot is bound to its callback, so one function serves all of them.
*/
void PlayerNode::subscribeToRobots()
{
  robot_poses_.resize(robot_names_.size());
  robot_pose_received_.resize(robot_names_.size(), false);
  robot_pose_age_.resize(robot_names_.size(), ZERO);

  // a subscription for every robot, and remember which one is this robot
  for (size_t index = FIRST_INDEX; index < robot_names_.size(); ++index)
  {
    if (robot_names_[index] == robot_name_)
    {
      own_index_ = index;
    } // if
    robot_subscriptions_.push_back(create_subscription<geometry_msgs::msg::Pose>(
      MODEL_POSE_PREFIX + robot_names_[index] + MODEL_POSE_SUFFIX, QUEUE_DEPTH,
      [this, index](const geometry_msgs::msg::Pose & message)
      {
        onRobotPose(message, index);
      }));
  } // for
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Stores the pose of one robot.
Input: message - pose of the robot; index - which robot
Output: none
Additional info: theta is the yaw of the orientation quaternion.
*/
void PlayerNode::onRobotPose(const geometry_msgs::msg::Pose & message, size_t index)
{
  robot_poses_[index].x = message.position.x;
  robot_poses_[index].y = message.position.y;
  robot_poses_[index].theta = computeYaw(
    message.orientation.x, message.orientation.y, message.orientation.z, message.orientation.w);
  robot_pose_received_[index] = true;
  robot_pose_age_[index] = ZERO;
}

/*
Date: 14.12.2026
Developed by: Ömer Kayra Bekar
Summary: Stores the ball position.
Input: message - pose of the ball
Output: none
Additional info: none
*/
void PlayerNode::onBallPose(const geometry_msgs::msg::Pose & message)
{
  view_.ball.x = message.position.x;
  view_.ball.y = message.position.y;
  ball_received_ = true;
}

/*
Date: 20.12.2026
Developed by: Ömer Kayra Bekar
Summary: One control step.
Input: none
Output: none
Additional info: The command is kept in the view, because the dynamic window starts from it.
                 The other robots whose pose has not arrived yet, or that have not been seen for
                 POSE_KEEP_TIME (taken off the field), are left out of the view. Obstacles from the bridge
                 (/obstacles: tracked rigid bodies that are not known robots) are added to others. Every
                 other robot is in others (for avoiding it), and also in teammates or opponents.
*/
void PlayerNode::onControlTimer()
{
  RobotVelocity command;

  // role -> (v, omega) -> wheel limit, once my pose and the ball are known
  if (robot_pose_received_[own_index_] && ball_received_)
  {
    view_.me = robot_poses_[own_index_];
    view_.others.clear();
    view_.teammates.clear();
    view_.opponents.clear();
    for (size_t index = FIRST_INDEX; index < robot_names_.size(); ++index)
    {
      robot_pose_age_[index] += CONTROL_PERIOD;
      if (index != own_index_ && robot_pose_received_[index] && robot_pose_age_[index] < POSE_KEEP_TIME)
      {
        const Vec2 position = getPosition(robot_poses_[index]);
        view_.others.push_back(position);
        if (index < own_team_size_)
        {
          view_.teammates.push_back(position);
        }
        else
        {
          view_.opponents.push_back(position);
        } // if-else
      } // if
    } // for
    // other rigid bodies from the bridge: only avoided (in others, neither team-mates nor opponents)
    obstacle_age_ += CONTROL_PERIOD;
    if (obstacle_age_ < OBSTACLE_KEEP_TIME)
    {
      view_.others.insert(view_.others.end(), obstacles_.begin(), obstacles_.end());
    } // if

    command = computeForwardVelocityKinematics(
      limitWheelVelocities(computeInverseVelocityKinematics(player_.step(view_))));
  } // if
  view_.my_velocity = command;

  std_msgs::msg::String state;
  state.data = player_.getStateName();
  state_publisher_->publish(state);
  publishCommand(command);
  reportStatus(command);
}

/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Summary: Sends (v, omega) of my robot to the bridge.
Input: command - forward speed [m/s] and turning rate [rad/s]
Output: none
Additional info: The bridge checks it (fresh camera data, walls, speed limits) and drives the robot.
*/
void PlayerNode::publishCommand(const RobotVelocity & command)
{
  geometry_msgs::msg::Twist message;

  message.linear.x = command.v;
  message.angular.z = command.omega;

  command_publisher_->publish(message);
}

void PlayerNode::reportStatus(const RobotVelocity & command)
{
  // print only once every PRINT_PERIOD
  if (time_since_print_ >= PRINT_PERIOD)
  {
    std::ostringstream text;
    text << std::fixed << std::setprecision(LOG_DECIMALS)
         << LOG_STATE << player_.getStateName()
         << LOG_ROBOT << view_.me.x << LOG_SEP << view_.me.y << LOG_SEP << view_.me.theta
         << LOG_BALL << view_.ball.x << LOG_SEP << view_.ball.y
         << LOG_V << command.v << LOG_OMEGA << command.omega
         << (player_.wasStopped() ? LOG_STOP : std::string())
         << player_.getAimNote();
    RCLCPP_INFO_STREAM(get_logger(), text.str());
    time_since_print_ = ZERO;
  } // if

  time_since_print_ += CONTROL_PERIOD;
}

}  // namespace team
