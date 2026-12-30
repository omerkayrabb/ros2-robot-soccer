#!/usr/bin/env python3
"""
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: Connects the player node to the real robot and to the lab camera system.
           camera (mocap frame)  ->  /model/<robot>/pose and /model/ball/pose (field frame) for the player
           /<robot>/player_command (Twist from the player)  ->  the velocity topic of the robot driver
           /<robot>/player_state: the higher shot speed is allowed only while the player says SHOT
         The ball is taken from its rigid body if it has one, otherwise from the loose markers.
         The camera topics and the velocity topic are found by themselves. The robot is stopped
         whenever its pose, the ball or the player command is missing or old, near a wall, after a
         goal (it starts again by itself when the ball is back), at the time limit and on Ctrl+C.
         Without motion:=true no velocity publisher exists at all (watch mode).
"""
import math
import signal
import socket
import time

import rclpy
from geometry_msgs.msg import Pose, PoseArray, Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String

# ---- topics -------------------------------------------------------------------------------------
RIGID_TOPICS = ("/mocap/rigid_bodies", "/rigid_bodies")     # tried in this order
MARKER_TOPICS = ("/mocap/markers", "/markers")
VELOCITY_TOPICS = ("/{host}/commands/velocity", "/{host}/cmd_vel", "/commands/velocity", "/cmd_vel")
COMMAND_SUFFIX = "/player_command"
STATE_SUFFIX = "/player_state"
POSE_TOPIC = "/model/{name}/pose"
BALL_TOPIC = "/model/ball/pose"
OBSTACLE_TOPIC = "/obstacles"   # every other tracked rigid body (not a known robot, not the ball), field frame
SHOT_STATE = "SHOT"
BLOCKED_STATE = "BLOCKED"
PUSH_STATES = ("PUSH", "DRIBBLE", "SHOT")
QUEUE = 10

# ---- timing -------------------------------------------------------------------------------------
PERIOD = 0.04               # [s] one step of the bridge
COMMAND_FRESH = 0.3         # [s] an older player command stops the robot
GAP = 0.8                   # [s] camera gaps up to this long are bridged by dead reckoning ...
GAP_DISTANCE = 0.25         # [m] ... but never longer than this much driving (the lab data comes in bursts)
SHOT_GAP_DISTANCE = 0.30    # [m] the same during a shot (stopping in the middle of a shot wastes it)
BALL_HOLD = 5.0             # [s] the ball may be missing this much longer than the robot (it mostly lies still)
FIRST_WAIT = 1.5            # [s] everything must be fine this long before the first move
RESTART_WAIT = 0.05         # [s] the same after a short stop during the run
RESUME_TIME = 3.0           # [s] after a goal, the ball must be back on the field this long
LOG_PERIOD = 1.0            # [s] one status line per second
BLOCKED_LOG_PERIOD = 5.0    # [s]
STOP_REPEAT = 5             # zero commands sent on Ctrl+C ...
STOP_PAUSE = 0.02           # [s] ... this far apart
SPIN_TIMEOUT = 0.01         # [s]

# ---- limits -------------------------------------------------------------------------------------
SPEED_CAP = 0.70            # [m/s] largest allowed speed setting (Kobuki top speed; a white Create 1 can do 0.5)
SHOOT_CAP = 0.70            # [m/s] only while the player says SHOT (the top speed of a Kobuki)
TURN_CAP = 4.0              # [rad/s]
SPEED_UP = 1.5              # [m/s^2] the speed grows at most this fast (top speed in 0.3 s) ...
SHOT_SPEED_UP = 1.5         # [m/s^2] ... and this fast in a shot, so the robot is fast when it hits the ball
WALL_CLEARANCE = 0.20       # [m] robot centre to wall: radius 0.177 + 0.023
WALL_REACTION = 0.3         # [s] reaction plus braking time used for the wall check
WALL_LOOK = 0.02            # [m] the wall check always looks this far ahead
WALL_PARTS = (1.0, 0.75, 0.5, 0.25)   # parts of v tried before stopping at a wall
GOAL_OPENING = 0.3          # [m] without the penalty rule the robot may go this far into the goal mouth
GOAL_LINE_X = 2.9           # [m] boundary points beyond this |x| belong to a goal line

# ---- ball ---------------------------------------------------------------------------------------
UNLABELED = -1              # marker id of a marker that belongs to no rigid body
BALL_NAME = "ball"          # a rigid body whose name contains this is the ball
BODY_HEIGHT = (-0.02, 0.20) # [m] height of the centre of a ball rigid body
BODY_MEMORY = 1.0           # [s] while the ball rigid body was seen this recently, loose markers are not used
BALL_SMOOTH_TIME = 0.06     # [s] time constant of the ball smoothing (the body jumps a few cm when it is re-solved)
BALL_HEIGHT = (0.015, 0.12)  # [m] marker height of the ball
BALL_OUTSIDE = 0.05         # [m] the ball may be this far past the boundary
SAME_MARKER = 0.012         # [m] unnamed markers can be published twice
OTHER_ROBOT_CLEAR = 0.25    # [m] a marker this close to another tracked robot is on that robot
MY_ROBOT_CLEAR = 0.35       # [m] a marker this close to my robot is on it, unless it is in front of it:
FRONT_MIN = 0.15            # [m] ... at least this far ahead of my robot centre ...
FRONT_SIDE = 0.15           # [m] ... and at most this far to the side (where a pushed ball is)
BALL_CLUSTER = 0.10         # [m] markers this close together belong to the ball
OBJECT_SPREAD = 0.35        # [m] another loose marker 0.10 - 0.35 m away: part of a bigger object (an untracked robot)
CONFIRM_TIME = 0.3          # [s] a ball seen at a new place must stay there this long before it is believed
CONFIRM_DISTANCE = 0.05     # [m] ... moving at most this much
BALL_RADIUS = 0.05          # [m]
BALL_JUMP = 0.30            # [m] a candidate this close to the last ball is the ball ...
BALL_TOP_SPEED = 1.5        # [m/s] ... plus this much for every second the ball was not seen (a rolling ball)
CARRY_AHEAD = 0.30          # [m] a ball this far ahead of a pushing robot ...
CARRY_SIDE = 0.12           # [m] ... and this far to the side moves with it during a camera gap
GOAL_DEPTH = 0.60           # [m] a ball seen this far behind the goal line is in the goal
GOAL_MEMORY = 1.5           # [s] the ball was going into the goal at most this long ago
GOAL_FRAMES = 2             # camera frames with the ball in the goal needed for a goal
TRACK_TIME = 1.0            # [s] ball positions kept for the goal and shot checks
TRACK_MIN_TIME = 0.1        # [s]
TOWARDS_GOAL_SPEED = 0.05   # [m/s]
GOAL_APPROACH = 0.8         # [m] the ball was at most this far in front of the goal line
LOST_IN_GOAL = 0.8          # [s] a shot ball not seen for this long near the goal counts as a goal

# ---- shot measurement ---------------------------------------------------------------------------
RELEASE_DISTANCE = 0.32     # [m] ball this far from the robot centre: it has left the robot
RELEASE_SPEED_PART = 0.8    # the robot must have reached this part of the shot speed
BALL_STILL = 0.015          # [m] the ball moved less than this in ...
STILL_TIME = 0.8            # [s] ... this time: it has stopped
SHOT_DATA_AGE = 0.2         # [s]
MIN_ROLL = 0.1              # [m]

# ---- heading check ------------------------------------------------------------------------------
YAW_CHECK = 0.30            # [m] straight drive needed to compare the heading with the motion
YAW_MIN_SPEED = 0.08        # [m/s] straight means at least this fast ...
YAW_MAX_TURN = 0.25         # [rad/s] ... turning at most this fast ...
YAW_MAX_CHANGE = 0.1        # [rad] ... and the heading changing at most this much
YAW_WARNING = 4.0           # [deg] a larger error is reported
YAW_LEARN = 0.5             # part of the measured error that is corrected at once (auto_yaw)
YAW_STEP = 5.0              # [deg] largest single correction
YAW_LIMIT = 25.0            # [deg] largest total offset that is learnt
YAW_IGNORE = 60.0           # [deg] a larger error is the robot still rolling backwards after a reversal, not an offset


def to_field(x, y, origin, angle):
    """
    Summary: Mocap position -> field position.
    Input: x, y [m] in the mocap frame; origin - field centre in the mocap frame; angle - field x axis [rad]
    Output: (x, y) in the field frame [m]
    """
    dx, dy = x - origin[0], y - origin[1]
    c, s = math.cos(angle), math.sin(angle)
    return c * dx + s * dy, -s * dx + c * dy


def yaw_of(q):
    """
    Summary: Yaw angle of a quaternion.
    Input: q - quaternion with x, y, z, w
    Output: yaw [rad]
    """
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def clearance(boundary, x, y):
    """
    Summary: Distance from a point to the nearest wall.
    Input: boundary - corners of the field (convex, counter-clockwise); x, y [m]
    Output: distance [m], positive inside the field
    """
    best = math.inf
    for (ax, ay), (bx, by) in zip(boundary, boundary[1:] + boundary[:1]):
        ex, ey = bx - ax, by - ay
        best = min(best, (ex * (y - ay) - ey * (x - ax)) / math.hypot(ex, ey))
    return best


def limit(v, w, v_max, w_max):
    """
    Summary: Scales v and w by one factor so both stay inside their limits.
    Input: v [m/s], w [rad/s], v_max, w_max
    Output: (v, w); the path keeps its curve
    """
    factor = min(1.0, v_max / abs(v) if v else 1.0, w_max / abs(w) if w else 1.0)
    return v * factor, w * factor


def make_pose(x, y, yaw):
    """
    Summary: Pose message of a point and a heading in the plane.
    Input: x, y [m]; yaw [rad]
    Output: geometry_msgs/Pose
    """
    pose = Pose()
    pose.position.x, pose.position.y = float(x), float(y)
    pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return pose


class Bridge(Node):
    """The bridge between the player, the camera system and the robot driver."""

    def __init__(self):
        super().__init__("bridge")

        def get(name, default):
            return self.declare_parameter(name, default).value

        self.robot = get("robot", "robot6")
        self.others = [name for name in get("others", [""]) if name and name != self.robot]
        self.motion = get("motion", False)
        self.speed = get("speed", 0.65)
        self.shoot = get("shoot", 0.70)
        self.turn = get("turn", 3.0)
        self.duration = get("duration", 0.0)
        self.yaw_offset = math.radians(get("yaw_offset_deg", 0.0))
        self.auto_yaw = get("auto_yaw", True)
        self.cmd_topic = get("cmd_topic", "")
        self.rigid_topic = get("rigid_topic", "")
        self.markers_topic = get("markers_topic", "")
        self.origin = (get("origin_x", 0.0), get("origin_y", 0.0))
        self.angle = get("field_angle", 0.0)
        self.attack = get("attack", 1.0)        # +1 east, -1 west
        self.striker = get("striker", True)
        self.solo = get("solo", True)
        self.penalty_rule = get("penalty_rule", True)
        flat = list(get("field.boundary", [0.0]))
        self.boundary = list(zip(flat[::2], flat[1::2]))
        # without the penalty area rule the robot may push the ball a little way into the goal
        self.goal_boundary = [(x + GOAL_OPENING * self.attack if x * self.attack > GOAL_LINE_X else x, y)
                              for x, y in self.boundary]
        self.areas = [list(get(f"{team}.penalty_area", [0.0] * 4)) for team in ("red", "blue")]
        goal = list(get("blue.goal_line" if self.attack > 0 else "red.goal_line", [0.0] * 4))
        self.goal_x = (goal[0] + goal[2]) / 2
        self.goal_y = (min(goal[1], goal[3]), max(goal[1], goal[3]))
        if not (0 < self.speed <= SPEED_CAP and 0 < self.shoot <= SHOOT_CAP and 0 < self.turn <= TURN_CAP
                and self.duration >= 0 and len(self.boundary) >= 3):
            raise SystemExit(f"Bad setting: need 0 < speed <= {SPEED_CAP}, 0 < shoot <= {SHOOT_CAP}, "
                             f"0 < turn <= {TURN_CAP}, duration >= 0 (0 = no time limit)")

        self.state = "-"            # what the player is doing
        self.sent = (0.0, 0.0)      # the last (v, w) sent to the robot
        self.worst_gap = 0.0        # [s] longest camera gap since the last status line
        self.raw = {}               # topic -> (bytes, arrival) newest message only
        self.types = {}             # topic -> message class
        self.subs = {}              # topic -> subscription
        self.frames = {}            # topic -> last frame number used
        self.pose, self.pose_time = None, -math.inf
        self.ball, self.ball_time, self.candidates = None, -math.inf, 0
        self.command, self.command_time = (0.0, 0.0), -math.inf
        self.ok_since = self.started = None
        self.finished = ""          # why the run is over (time limit)
        self.paused = ""            # why the run waits (a goal)
        self.goals = 0
        self.resume_since = None
        self.blocked_log = -math.inf
        self.ball_track = []        # (time, x, y) of the last second
        self.goal_frames = 0
        self.last_shot = None       # dict: top speed, release point
        self.yaw_start = None       # real pose at the start of a straight drive
        self.seen = {}              # last real position of every robot
        self.last_log = -math.inf
        self.velocity_pub = None
        self.velocity_note = ""
        self.marker_report = "no marker message yet"   # why markers were or were not taken as the ball
        self.pending = None         # (time, place) of a ball seen at a new place, not yet believed
        self.ball_body = get("ball_body", BALL_NAME)   # rigid body name of the ball, "" = found by itself
        self.use_markers = get("use_markers", False)  # also read /mocap/markers (heavy: all markers, 120 Hz)
        self.body_time = -math.inf  # when the ball rigid body was last seen
        self.body_names = []        # names of the rigid bodies that are not robots, for the log

        self.pose_pubs = {name: self.create_publisher(Pose, POSE_TOPIC.format(name=name), QUEUE)
                          for name in [self.robot] + self.others}
        self.ball_pub = self.create_publisher(Pose, BALL_TOPIC, QUEUE)
        self.obstacle_pub = self.create_publisher(PoseArray, OBSTACLE_TOPIC, QUEUE)
        self.create_subscription(Twist, f"/{self.robot}{COMMAND_SUFFIX}", self.on_command, 1)
        self.create_subscription(String, f"/{self.robot}{STATE_SUFFIX}", self.on_state, 1)
        self.create_timer(PERIOD, self.tick)
        self.get_logger().info("MOTION ON: keep a hand near the robot's power switch" if self.motion
                               else "WATCH MODE: the robot does not move (add motion:=true to drive)")

    # ---- topics ---------------------------------------------------------------------------------
    def connect(self):
        """
        Summary: Subscribes to the camera topics once they exist, whatever package their types come from.
        Input: none
        Output: none
        Additional info: A topic given as a parameter is used as it is; otherwise the first topic of
                         RIGID_TOPICS / MARKER_TOPICS that exists. Both are best effort (sensor data), so
                         a lost packet over Wi-Fi does not hold back the newer ones. The marker topic
                         (every marker, 120 times a second) is only read with use_markers.
        """
        wanted_topics = ((self.rigid_topic, RIGID_TOPICS), (self.markers_topic, MARKER_TOPICS))
        wanted_topics = wanted_topics if self.use_markers else wanted_topics[:1]
        if len(self.subs) == len(wanted_topics):
            return
        existing = dict(self.get_topic_names_and_types())
        for wanted, choices in wanted_topics:
            names = [wanted] if wanted else [name for name in choices if name in existing]
            if names and names[0] in existing and names[0] not in self.subs:
                name = names[0]
                self.types[name] = get_message(existing[name][0])
                self.subs[name] = self.create_subscription(
                    self.types[name], name,
                    lambda data, topic=name: self.raw.__setitem__(topic, (data, time.monotonic())),
                    qos_profile_sensor_data, raw=True)
                if name in RIGID_TOPICS or name == self.rigid_topic:
                    self.rigid_topic = name
                else:
                    self.markers_topic = name
                self.get_logger().info(f"camera topic {name} ({existing[name][0]})")

    def find_velocity_topic(self):
        """
        Summary: Chooses the velocity topic of the robot driver and creates its publisher (motion only).
        Input: none
        Output: none
        Additional info: A topic given as a parameter is used as it is. Otherwise the first topic of
                         VELOCITY_TOPICS ({host} = this computer, e.g. pi1) that exactly one program
                         listens to: the driver of this robot.
        """
        if not self.motion or self.velocity_pub is not None:
            return
        host = socket.gethostname()
        choices = [self.cmd_topic] if self.cmd_topic else [name.format(host=host) for name in VELOCITY_TOPICS]
        listeners = {name: self.count_subscribers(name) for name in choices}
        found = [name for name in choices if listeners[name] == 1]
        busy = [f"{name} ({count})" for name, count in listeners.items() if count > 1]
        self.velocity_note = ("no robot driver found on " + ", ".join(choices) if not busy else
                              "more than one program listens to " + ", ".join(busy))
        if found:
            self.cmd_topic = found[0]
            self.velocity_pub = self.create_publisher(Twist, self.cmd_topic, 1)
            self.get_logger().info(f"robot driver found: velocity topic {self.cmd_topic}")

    # ---- input ----------------------------------------------------------------------------------
    @property
    def shooting(self):
        return self.state == SHOT_STATE

    @property
    def cap(self):
        return self.shoot if self.shooting else self.speed

    @property
    def fresh(self):
        """How long a camera gap may last at the speed allowed now [s]."""
        return min(GAP, (SHOT_GAP_DISTANCE if self.shooting else GAP_DISTANCE) / self.cap)

    @property
    def ball_fresh(self):
        return self.fresh + BALL_HOLD

    def room(self, x, y):
        """
        Summary: Distance to the nearest wall; the mouth of the goal is open if the robot may go there.
        Input: x, y [m] in the field frame
        Output: distance [m]
        """
        middle = sum(self.goal_y) / 2
        open_goal = not self.penalty_rule and abs(y - middle) < self.goal_y[1] - middle - WALL_CLEARANCE
        return clearance(self.goal_boundary if open_goal else self.boundary, x, y)

    def on_state(self, message):
        """Stores what the player does; starts the measurement of a new shot."""
        if message.data == SHOT_STATE and not self.shooting:
            self.last_shot = {"top": 0.0, "release": None}
            self.get_logger().info("SHOT!")
        now = time.monotonic()
        if message.data == BLOCKED_STATE and now - self.blocked_log > BLOCKED_LOG_PERIOD:
            self.blocked_log = now
            self.get_logger().warning("The ball cannot be played from there (at a wall or a line): "
                                      "move it a little into the field")
        self.state = message.data

    def on_command(self, message):
        """Stores the (v, w) the player wants."""
        v, w = message.linear.x, message.angular.z
        if math.isfinite(v) and math.isfinite(w):
            self.command, self.command_time = (v, w), time.monotonic()

    def take(self, topic):
        """
        Summary: The newest message of a camera topic.
        Input: topic name
        Output: (message, arrival time), or (None, 0) if there is nothing new
        """
        data, arrival = self.raw.pop(topic, (None, 0.0))
        if data is None:
            return None, 0.0
        message = deserialize_message(data, self.types[topic])
        frame = getattr(message, "frame_number", None)
        if frame is not None and self.frames.get(topic) == frame:
            return None, 0.0
        self.frames[topic] = frame
        return message, arrival

    def read_robots(self):
        """
        Summary: Publishes the field poses of all robots; bridges a short camera gap for my robot.
        Input: none
        Output: none
        Additional info: In a gap my pose is moved on with the command it is following (dead reckoning).
        """
        message, arrival = self.take(self.rigid_topic) if self.rigid_topic in self.subs else (None, 0.0)
        if message is None:
            if self.pose and time.monotonic() - self.pose_time < self.fresh:
                x, y, yaw = self.pose
                v, w = self.sent
                yaw += w * PERIOD
                self.pose = (x + v * PERIOD * math.cos(yaw), y + v * PERIOD * math.sin(yaw), yaw)
                self.pose_pubs[self.robot].publish(make_pose(*self.pose))
            return
        extra = []
        for body in message.rigid_bodies:
            if body.name not in self.pose_pubs:
                extra.append(body)
            if body.name not in self.pose_pubs or not body.tracking_valid:
                continue
            x, y = to_field(body.pose.position.x, body.pose.position.y, self.origin, self.angle)
            yaw = yaw_of(body.pose.orientation) - self.angle
            if body.name == self.robot:
                yaw += self.yaw_offset
            if not all(map(math.isfinite, (x, y, yaw))):
                continue
            self.seen[body.name] = (x, y)
            if body.name == self.robot:
                self.check_yaw(x, y, yaw)
                if self.pose:
                    self.worst_gap = max(self.worst_gap, arrival - self.pose_time)
                self.pose, self.pose_time = (x, y, yaw), arrival
            self.pose_pubs[body.name].publish(make_pose(x, y, yaw))
        self.publish_obstacles(extra)
        self.read_ball_body(extra, arrival)

    def publish_obstacles(self, bodies):
        """
        Summary: Publishes every tracked rigid body that is neither a known robot nor the ball as an obstacle.
        Input: bodies - the rigid bodies that are not robots
        Output: none (PoseArray on OBSTACLE_TOPIC, field frame, also when empty)
        Additional info: A robot whose rigid body has another name (not robot1 ... robot7), for example one that
                         stands idle on the field, is otherwise invisible to the player and can be driven into.
        """
        message = PoseArray()
        for body in bodies:
            name = body.name.lower()
            is_ball = body.name == self.ball_body if self.ball_body else BALL_NAME in name
            if is_ball or BALL_NAME in name or not body.tracking_valid:
                continue
            x, y = to_field(body.pose.position.x, body.pose.position.y, self.origin, self.angle)
            if all(map(math.isfinite, (x, y))):
                message.poses.append(make_pose(x, y, 0.0))
        self.obstacle_pub.publish(message)

    def read_ball_body(self, bodies, arrival):
        """
        Summary: Takes the ball from the rigid bodies, if the ball is set up as one in the camera software.
        Input: bodies - the rigid bodies that are not robots; arrival - time of the frame [s]
        Output: none
        Additional info: The ball body is the one named ball_body; without that name, a body whose name
                         contains BALL_NAME; without one, a tracked body at ball height inside the field
                         (the one nearest the last ball if there are several).
        """
        names = sorted(body.name for body in bodies)
        if names != self.body_names:
            self.body_names = names
            self.get_logger().info("rigid bodies that are not robots: " + (", ".join(names) or "none"))
        spots = []
        for body in bodies:
            p = body.pose.position
            x, y = to_field(p.x, p.y, self.origin, self.angle)
            usable = body.tracking_valid and all(map(math.isfinite, (x, y, p.z)))
            named = body.name == self.ball_body if self.ball_body else BALL_NAME in body.name.lower()
            low = BODY_HEIGHT[0] <= p.z <= BODY_HEIGHT[1] and clearance(self.boundary, x, y) >= -BALL_OUTSIDE
            if usable and (named or (not self.ball_body and low)):
                spots.append((0 if named else 1, x, y))
        if not spots:
            return
        best = min(rank for rank, _, _ in spots)
        spots = [(x, y) for rank, x, y in spots if rank == best]
        if self.ball is not None and len(spots) > 1:
            spots.sort(key=lambda spot: math.dist(spot, self.ball))
        self.body_time = arrival
        self.candidates = len(spots)
        self.pending = None
        self.check_goal([spots[0]], arrival)
        self.accept_ball(spots[0], arrival)

    def accept_ball(self, spot, arrival):
        """
        Summary: Stores and publishes the ball position of one camera frame.
        Input: spot - the ball position seen [m]; arrival - time of the frame [s]
        Output: none
        Additional info: A small move from the last ball is smoothed (time constant BALL_SMOOTH_TIME), so
                         the few-cm jumps of a re-solved rigid body do not look like bursts of speed.
        """
        if self.ball is not None and math.dist(spot, self.ball) < BALL_JUMP and arrival > self.ball_time:
            part = 1.0 - math.exp(-(arrival - self.ball_time) / BALL_SMOOTH_TIME)
            spot = (self.ball[0] + part * (spot[0] - self.ball[0]), self.ball[1] + part * (spot[1] - self.ball[1]))
        self.ball, self.ball_time = spot, arrival
        self.ball_pub.publish(make_pose(*spot, 0.0))
        self.ball_track = [p for p in self.ball_track if arrival - p[0] < TRACK_TIME] + [(arrival, *spot)]

    def check_goal(self, spots, arrival):
        """Counts camera frames with the ball in the goal after it was rolling in; two of them are a goal."""
        goal_seen = any(self.in_goal(x, y) for x, y in spots)
        self.goal_frames = self.goal_frames + 1 if goal_seen and self.goal_was_near(arrival) else 0
        if self.goal_frames >= GOAL_FRAMES:
            self.score()

    def check_yaw(self, x, y, yaw):
        """
        Summary: Driving straight, the robot moves where it points; if not, the heading offset is wrong.
        Input: x, y [m], yaw [rad] - my pose just seen
        Output: none
        Additional info: With auto_yaw the offset is corrected by part of the error (at most YAW_STEP,
                         in total at most YAW_LIMIT), otherwise the right value is printed. An error above
                         YAW_IGNORE is not an offset: the robot was still rolling backwards after it changed
                         from reversing to driving forwards (the keeper does this all the time).
        """
        v, w = self.sent
        start = self.yaw_start
        if v < YAW_MIN_SPEED or abs(w) > YAW_MAX_TURN or \
                start and abs(math.remainder(yaw - start[2], math.tau)) > YAW_MAX_CHANGE:
            self.yaw_start = None
            return
        if start is None:
            self.yaw_start = (x, y, yaw)
            return
        dx, dy = x - start[0], y - start[1]
        if math.hypot(dx, dy) < YAW_CHECK:
            return
        middle = start[2] + math.remainder(yaw - start[2], math.tau) / 2
        error = math.degrees(math.remainder(math.atan2(dy, dx) - middle, math.tau))
        self.yaw_start = None
        if abs(error) > YAW_IGNORE:
            return
        if self.auto_yaw:
            step = max(-YAW_STEP, min(YAW_STEP, YAW_LEARN * error))
            offset = max(-YAW_LIMIT, min(YAW_LIMIT, math.degrees(self.yaw_offset) + step))
            self.yaw_offset = math.radians(offset)
            if abs(error) > YAW_WARNING:
                self.get_logger().warning(f"heading check: the robot drove {error:+.1f} deg off its heading, "
                                          f"offset corrected to {offset:.1f} deg (yaw_offset_deg: {offset:.1f})")
        elif abs(error) > YAW_WARNING:
            self.get_logger().warning(f"heading check: the robot drove {error:+.1f} deg off its heading. If this "
                                      f"repeats, use yaw_offset_deg:={math.degrees(self.yaw_offset) + error:.1f}")

    def in_goal(self, x, y):
        """True if the point is inside the goal my team attacks."""
        behind = self.attack * (x - self.goal_x)
        return BALL_RADIUS < behind < GOAL_DEPTH and self.goal_y[0] < y < self.goal_y[1]

    def goal_was_near(self, now):
        """True if the ball was on its way into the goal when it was last seen."""
        if not self.ball_track or now - self.ball_track[-1][0] > GOAL_MEMORY:
            return False
        (t0, x0, y0), (t1, x1, y1) = self.ball_track[0], self.ball_track[-1]
        if t1 - t0 < TRACK_MIN_TIME or self.attack * (x1 - x0) / (t1 - t0) < TOWARDS_GOAL_SPEED:
            return False
        to_line = self.attack * (self.goal_x - x1)
        at_line = y1 + (y1 - y0) / (x1 - x0) * (self.goal_x - x1)
        return to_line < GOAL_APPROACH and self.goal_y[0] < at_line < self.goal_y[1]

    def follow_ball(self, now):
        """Moves the ball on with the robot during a camera gap while it is being pushed."""
        if self.ball is None or self.pose is None or self.state not in PUSH_STATES:
            return
        if now - self.ball_time < 1.5 * PERIOD or now - self.ball_time > self.ball_fresh:
            return
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = self.ball[0] - x, self.ball[1] - y
        if 0 < c * dx + s * dy < CARRY_AHEAD and abs(-s * dx + c * dy) < CARRY_SIDE:
            step = self.sent[0] * PERIOD
            self.ball = (self.ball[0] + step * c, self.ball[1] + step * s)
            self.ball_pub.publish(make_pose(*self.ball, 0.0))

    def watch_shot(self, now):
        """
        Summary: Measures every shot: top speed, how far the ball rolled, and the ball_roll that gives.
        Input: now [s]
        Output: none (prints the SHOT RESULT line)
        """
        shot = self.last_shot
        if shot is None or self.ball is None or self.pose is None or now - self.ball_time > SHOT_DATA_AGE:
            return
        if self.shooting:
            shot["top"] = max(shot["top"], self.sent[0])
        if shot["release"] is None:
            if math.dist(self.ball, self.pose[:2]) > RELEASE_DISTANCE and shot["top"] > RELEASE_SPEED_PART * self.shoot:
                shot["release"] = self.ball
            return
        t0, x0, y0 = self.ball_track[0]
        if now - t0 < STILL_TIME or math.dist((x0, y0), self.ball) > BALL_STILL:
            return
        rolled = math.dist(shot["release"], self.ball)
        self.last_shot = None
        if rolled < MIN_ROLL:
            return
        self.get_logger().info(
            f"SHOT RESULT: speed {shot['top']:.2f} m/s, ball rolled {rolled:.2f} m -> "
            f"ball_roll:={rolled / shot['top']:.1f} | still to the goal line "
            f"{max(0.0, self.attack * (self.goal_x - self.ball[0])):.2f} m")

    def read_ball(self):
        """
        Summary: Finds the ball among the loose markers and publishes it; detects goals.
        Input: none
        Output: none
        Additional info: Markers named "ball" (or starting with it) are the ball at once. Otherwise a
                         ball marker is unlabeled, not occluded, at ball height and inside the field,
                         and it is not on a robot: not within OTHER_ROBOT_CLEAR of another tracked robot,
                         not within MY_ROBOT_CLEAR of my robot unless it is in front of it (a pushed
                         ball), and with no other loose marker 0.10 - 0.35 m away (a robot whose rigid
                         body is not tracked shows up as a group of loose markers). Near the last ball
                         the nearest candidate is taken at once; a ball at a new place has to stay
                         there for CONFIRM_TIME first, so a marker that flickers for a moment is ignored.
        """
        message, arrival = self.take(self.markers_topic) if self.markers_topic in self.subs else (None, 0.0)
        if message is None:
            return
        if arrival - self.body_time < BODY_MEMORY:
            self.marker_report = "the ball is taken from its rigid body"
            return
        count = {"labeled": 0, "occluded": 0, "height": 0, "robot": 0, "object": 0, "outside": 0}
        loose, heights, named = [], [], []
        for marker in message.markers:
            p = marker.position
            if marker.name.lower().startswith(BALL_NAME) and not marker.occluded:
                named.append(to_field(p.x, p.y, self.origin, self.angle))
            elif marker.id != UNLABELED or marker.name:
                count["labeled"] += 1
            elif marker.occluded:
                count["occluded"] += 1
            else:
                x, y = to_field(p.x, p.y, self.origin, self.angle)
                loose.append((x, y, p.z))
                heights.append(p.z)
        # markers named "ball" (or "ball:...") belong to the ball rigid body: their middle is the ball
        if named:
            spot = (sum(x for x, _ in named) / len(named), sum(y for _, y in named) / len(named))
            self.marker_report = f"the ball is taken from {len(named)} marker(s) named {BALL_NAME}"
            self.candidates = 1
            self.pending = None
            self.check_goal([spot], arrival)
            self.accept_ball(spot, arrival)
            return
        found, low = [], []
        for x, y, z in loose:
            if not BALL_HEIGHT[0] <= z <= BALL_HEIGHT[1]:
                count["height"] += 1
                continue
            low.append((x, y))
            if self.on_robot(x, y):
                count["robot"] += 1
            elif any(BALL_CLUSTER < math.hypot(x - a, y - b) < OBJECT_SPREAD for a, b, _ in loose):
                count["object"] += 1
            elif clearance(self.boundary, x, y) < -BALL_OUTSIDE:
                count["outside"] += 1
            elif all(math.hypot(x - a, y - b) > BALL_CLUSTER for a, b in found):
                found.append((x, y))
        span = f" at heights {min(heights):.3f}-{max(heights):.3f} m" if heights else ""
        self.marker_report = (f"markers {len(message.markers)}: {count['labeled']} on rigid bodies, "
                              f"{len(loose) + count['occluded']} loose ({count['occluded']} occluded{span}), "
                              f"rejected: {count['height']} wrong height, {count['robot']} on a robot, "
                              f"{count['object']} part of a bigger object, {count['outside']} outside the field")
        self.check_goal(low, arrival)
        self.candidates = len(found)
        chosen = self.choose_ball(found, arrival)
        if chosen:
            self.accept_ball(chosen, arrival)

    def on_robot(self, x, y):
        """
        Summary: True if a marker at (x, y) is probably on a robot.
        Input: x, y [m] in the field frame
        Output: True near another tracked robot, or near my robot but not in front of it
        """
        for name, (a, b) in self.seen.items():
            if name != self.robot and math.hypot(x - a, y - b) < OTHER_ROBOT_CLEAR:
                return True
        if self.pose is None:
            return False
        rx, ry, yaw = self.pose
        dx, dy = x - rx, y - ry
        ahead = math.cos(yaw) * dx + math.sin(yaw) * dy
        side = -math.sin(yaw) * dx + math.cos(yaw) * dy
        in_front = ahead > FRONT_MIN and abs(side) < FRONT_SIDE
        return math.hypot(dx, dy) < MY_ROBOT_CLEAR and not in_front

    def choose_ball(self, found, arrival):
        """
        Summary: The ball among the candidates of one camera frame.
        Input: found - candidate positions [m]; arrival - time of the frame [s]
        Output: the ball position, or None if this frame gives none
        Additional info: Near the last ball (BALL_JUMP, growing by BALL_TOP_SPEED for every second the
                         ball was not seen, so a rolling ball is followed through a camera gap): the
                         nearest candidate. Otherwise a single
                         candidate (or the one nearest the last ball) becomes the ball only after it has
                         stayed at one place for CONFIRM_TIME.
        """
        if not found:
            return None
        known = self.ball is not None and arrival - self.ball_time < self.ball_fresh
        if known:
            distance, nearest = min((math.dist(spot, self.ball), spot) for spot in found)
            if distance < BALL_JUMP + BALL_TOP_SPEED * (arrival - self.ball_time):
                self.pending = None
                return nearest
            new = nearest
        elif len(found) == 1:
            new = found[0]
        else:
            return None
        if self.pending is None or math.dist(self.pending[1], new) > CONFIRM_DISTANCE:
            self.pending = (arrival, new)
            return None
        if arrival - self.pending[0] >= CONFIRM_TIME:
            self.pending = None
            return new
        return None

    def score(self):
        """A goal: the robot waits until the ball is back on the field."""
        if not self.paused:
            self.goals += 1
            self.paused = f"GOAL! ({self.goals} so far) Put the ball back; play goes on by itself"
            self.resume_since = None
            self.last_shot = None

    def check_resume(self, now):
        """Ends the pause after a goal once the ball has been back on the field for RESUME_TIME."""
        if not self.paused:
            return
        back = self.ball is not None and now - self.ball_time < self.ball_fresh and not self.in_goal(*self.ball) \
            and clearance(self.boundary, *self.ball) > 0
        self.resume_since = (self.resume_since or now) if back else None
        if back and now - self.resume_since > RESUME_TIME:
            self.paused = ""
            self.ball_track = []
            self.get_logger().info("ball is back: playing again")

    # ---- output ---------------------------------------------------------------------------------
    def problem(self, now):
        """
        Summary: The reason the robot must not move now.
        Input: now [s]
        Output: the reason, or "" if everything is fine
        """
        if now - self.pose_time > self.fresh:
            return f"{self.robot} not seen by the cameras" if self.pose is None else "camera data stopped"
        if now - self.ball_time > self.ball_fresh:
            if self.pending is not None:
                return "ball seen at a new place, checking it"
            if self.candidates > 1:
                return "several ball candidates, remove the extra markers"
            return "ball lost by the cameras (hidden by the robot or the wall?): move the ball a little"
        if now - self.command_time > COMMAND_FRESH:
            return "no command from the player node"
        if self.motion and self.velocity_pub is None:
            return self.velocity_note or "looking for the robot driver"
        if self.velocity_pub:
            drivers = self.velocity_pub.get_subscription_count()
            if drivers != 1:
                return f"{drivers} programs listen to {self.cmd_topic}, there must be exactly 1 (the driver)"
            if self.count_publishers(self.cmd_topic) != 1:
                return f"another program also sends velocities on {self.cmd_topic}"
        return ""

    def hint(self):
        """Why a healthy robot would not go to the ball."""
        x, y = self.pose[:2]
        for x0, y0, x1, y1 in self.areas:
            if self.striker and self.penalty_rule and x0 <= x <= x1 and y0 <= y <= y1:
                return " | robot is inside a penalty area, put it outside"
        x0, y0, x1, y1 = self.areas[1 if self.attack > 0 else 0]
        if self.striker and self.penalty_rule and x0 <= self.ball[0] <= x1 and y0 <= self.ball[1] <= y1:
            return " | ball is in their penalty area (not allowed there): put it back if it stays"
        if self.striker and not self.solo and self.ball[0] * self.attack < 0:
            return " | ball is in our half: the striker waits"
        return ""

    def safe_command(self):
        """
        Summary: The player command inside the limits of the bridge.
        Input: none
        Output: (v, w, note)
        Additional info: Speed and turning caps, a limited speed-up forwards and backwards (faster in a
                         shot; braking is never limited), and only the
                         part of v that still stops in front of a wall. A robot outside the field (in
                         a goal) may turn, and drive only in a direction that brings it back in.
        """
        v, w = limit(*self.command, self.cap, self.turn)
        speed_up = SHOT_SPEED_UP if self.shooting else SPEED_UP
        grow = speed_up * PERIOD
        if v >= 0:
            v = min(v, max(self.sent[0], 0.0) + grow)
        else:
            v = max(v, min(self.sent[0], 0.0) - grow)
        x, y, yaw = self.pose
        here = self.room(x, y)
        if here < 0:
            # outside the field (for example in the goal): turning is allowed, driving only back in
            sign = 1.0 if v >= 0 else -1.0
            step = WALL_LOOK + abs(v) * (self.fresh + WALL_REACTION)
            there = self.room(x + sign * step * math.cos(yaw), y + sign * step * math.sin(yaw))
            if v != 0 and there > here:
                return v, w, " [outside the field: driving back in]"
            return 0.0, w, " [outside the field: only driving back in is allowed]"
        for part in WALL_PARTS:
            ahead = WALL_LOOK + max(v * part, 0.0) * (self.fresh + WALL_REACTION)
            there = self.room(x + ahead * math.cos(yaw), y + ahead * math.sin(yaw))
            if v <= 0 or there >= WALL_CLEARANCE or there >= here:
                return v * part, w, "" if part == WALL_PARTS[0] else " [wall, slower]"
        return 0.0, w, " [wall]"

    def send(self, v=0.0, w=0.0):
        """Sends (v, w) to the robot driver (nothing in watch mode)."""
        self.sent = (v, w) if self.velocity_pub else (0.0, 0.0)
        if self.velocity_pub:
            command = Twist()
            command.linear.x, command.angular.z = float(v), float(w)
            self.velocity_pub.publish(command)

    def tick(self):
        """One step: read the cameras, check everything, send the command, print the status."""
        self.connect()
        self.find_velocity_topic()
        self.read_robots()
        self.read_ball()
        now = time.monotonic()
        self.follow_ball(now)
        self.watch_shot(now)
        if self.started and self.last_shot and now - self.ball_time > LOST_IN_GOAL and self.goal_was_near(now):
            self.score()
        self.check_resume(now)
        if self.started and self.duration > 0 and now - self.started > self.duration:
            self.finished = self.finished or f"time limit of {self.duration:.0f} s reached (duration:=0 for none)"
        problem, v, w, note = self.problem(now), 0.0, 0.0, ""
        problem = self.finished or self.paused or problem
        if problem:
            self.ok_since = None
        else:
            self.ok_since = self.ok_since or now
            v, w, note = self.safe_command()
            if self.velocity_pub and now - self.ok_since < (RESTART_WAIT if self.started else FIRST_WAIT):
                v, w, note = 0.0, 0.0, " [about to start]"
            elif self.velocity_pub:
                self.started = self.started or now
        self.send(v, w)
        if now - self.last_log >= LOG_PERIOD:
            self.last_log = now
            robot = "not seen" if self.pose is None else "(%.2f, %.2f) heading %.0f deg" % (
                self.pose[0], self.pose[1], math.degrees(math.remainder(self.pose[2], math.tau)))
            ball = "not seen" if now - self.ball_time > self.ball_fresh else "(%.2f, %.2f)" % self.ball
            state = f"STOPPED: {problem}" if problem else f"{self.state} v={v:.2f} w={w:.2f}{note}{self.hint()}"
            self.get_logger().info(
                f"{self.robot} {robot} | ball {ball}, candidates {self.candidates} | "
                f"camera gap {self.worst_gap:.2f} s | {state}")
            if self.candidates != 1:
                self.get_logger().info(f"    ball check: {self.marker_report} (ball height must be "
                                       f"{BALL_HEIGHT[0]}-{BALL_HEIGHT[1]} m)")
            self.worst_gap = 0.0


def main():
    """Runs the bridge; on Ctrl+C the last zero commands are really sent before it ends."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop = []
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stop.append(True))
    node = Bridge()
    try:
        while not stop:
            rclpy.spin_once(node, timeout_sec=SPIN_TIMEOUT)
    finally:
        for _ in range(STOP_REPEAT):
            node.send()
            time.sleep(STOP_PAUSE)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
