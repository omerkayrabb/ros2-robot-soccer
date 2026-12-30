"""
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: One robot of the team: the player node plus the bridge to the cameras and the robot driver.

    ros2 launch robocup_team play.launch.py                 # watch only, the robot does not move
    ros2 launch robocup_team play.launch.py motion:=true    # drives the robot

The defaults of all arguments are in config/robot.yaml; the field is in config/field.yaml.
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = "robocup_team"
ALL_ROBOTS = [f"robot{number}" for number in range(1, 8)]
ROLES = {"keeper": "A", "striker": "B", "defender": "C"}
PLANNERS = ("dwa", "potential")
FRONT_ROLL_BEYOND_AREA = 0.50   # [m] a straight shot needs this roll plus the depth of their area (config/field.yaml)


def config_path(name):
    return Path(get_package_share_directory(PACKAGE)) / "config" / name


def read_list(text):
    """A list argument, written as [a, b] or a,b."""
    return [item.strip() for item in text.strip("[] ").split(",") if item.strip()]


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def choice(name, allowed):
        if value(name) not in allowed:
            raise RuntimeError(f"{name} must be one of: {', '.join(allowed)}")
        return value(name)

    def flag(name):
        text = value(name).lower()
        if text not in ("true", "false"):
            raise RuntimeError(f"{name} must be true or false")
        return text == "true"

    robot = value("robot")
    attack = choice("attack", ("east", "west"))
    role = choice("role", tuple(ROLES))
    planner = choice("planner", PLANNERS)
    teammates = [name for name in read_list(value("teammates")) if name != robot]
    opponents = [name for name in ALL_ROBOTS if name != robot and name not in teammates]
    numbers = {name: float(value(name)) for name in ("speed", "shoot", "turn", "shot_angle_deg", "keeper_line")}
    ball_roll = float(value("ball_roll"))

    team, other = ("red", "blue") if attack == "east" else ("blue", "red")
    field = str(config_path("field.yaml"))
    shared = {"robot": robot, "solo": flag("solo"), "penalty_rule": flag("penalty_rule"),
              "cutback": flag("cutback"), "keeper_aim": flag("keeper_aim"), **numbers}

    actions = [
        Node(package=PACKAGE, executable="player", output="screen",
             parameters=[field, shared, {
                 f"{team}.robots": [robot] + teammates, f"{other}.robots": opponents,
                 "team": team, "role": ROLES[role], "planner": planner,
                 "dribble": min(float(value("dribble")), numbers["speed"]), "ball_roll": ball_roll}]),
        Node(package=PACKAGE, executable="bridge.py", name="bridge", output="screen",
             parameters=[field, shared, {
                 "others": teammates + opponents, "motion": flag("motion"),
                 "attack": 1.0 if attack == "east" else -1.0, "striker": role == "striker",
                 "rigid_topic": value("rigid_topic"), "markers_topic": value("markers_topic"),
                 "cmd_topic": value("cmd_topic"), "ball_body": value("ball_body"),
                 "use_markers": flag("use_markers"),
                 "yaw_offset_deg": float(value("yaw_offset_deg")), "auto_yaw": flag("auto_yaw"),
                 "duration": float(value("duration"))}]),
    ]
    roll = ball_roll * numbers["shoot"]
    field_data = yaml.safe_load(config_path("field.yaml").read_text())["/**"]["ros__parameters"]
    their = field_data[other]
    goal_x = their["goal_line"][0]
    depth = max(abs(their["penalty_area"][0] - goal_x), abs(their["penalty_area"][2] - goal_x))   # 0.495 m
    front_roll = FRONT_ROLL_BEYOND_AREA + depth
    if role == "striker" and flag("penalty_rule") and roll < front_roll:
        actions.insert(0, LogInfo(msg=(
            f"NOTE: with ball_roll {ball_roll} the ball rolls about {roll:.2f} m after a shot; from in front of their "
            f"area it needs about {front_roll:.2f} m. The striker then shoots only close to their area. "
            "Check the SHOT RESULT lines and set ball_roll.")))
    return actions


def generate_launch_description():
    defaults = yaml.safe_load(config_path("robot.yaml").read_text())
    defaults.update(motion=False)
    arguments = []
    for name, default in defaults.items():
        text = "[" + ", ".join(default) + "]" if isinstance(default, list) else str(default)
        arguments.append(DeclareLaunchArgument(name, default_value=text))
    return LaunchDescription(arguments + [OpaqueFunction(function=start)])
