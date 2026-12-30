# robocup_team

EE 451 term project, phase two: one robot of the team on the real field (OptiTrack cameras, Kobuki or
iRobot Create 1). Two programs run on the robot's Raspberry Pi:

- **player** (C++): the game. Striker, keeper or defender. All three use the same movement (src/striker.cpp):
  the keeper (src/keeper.cpp) and the defender (src/defender.cpp) are built on it.
- **bridge** (Python): camera system -> field poses for the player; player command -> robot driver, with
  all safety checks (old camera data, walls, speed limits, Ctrl+C).

## Install (once, and again after every change)

    cd ~/Downloads && unzip -o robocup_team.zip -d ~/ws/src/
    cd ~/ws && colcon build --packages-select robocup_team

## Run (our black Kobuki, robot6 on pi1)

Terminal 1, the robot driver (switch the Kobuki on, plug in the USB cable first):

    source /opt/ros/jazzy/setup.bash && source ~/robots_ws/install/setup.bash
    ros2 launch kobuki_node kobuki_node-launch.py

Terminal 2, the team code:

    source /opt/ros/jazzy/setup.bash && source ~/robots_ws/install/setup.bash && source ~/ws/install/setup.bash
    ros2 launch robocup_team play.launch.py                  # watch only: check the positions first
    ros2 launch robocup_team play.launch.py motion:=true     # drive

Ctrl+C stops the robot. Everything is set in `config/robot.yaml`; any line can be changed on the command
line, for example `shoot:=0.65`, `attack:=west`, `role:=keeper`, `planner:=potential`.

A white Create 1: start its driver as in the lab readme, then the same command with its rigid body name,
e.g. `robot:=robot4 speed:=0.35`. The velocity topic is found automatically.

## What the status line says

    robot6 (-1.02, 0.31) heading 12 deg | ball (0.50, 0.02), candidates 1 | camera gap 0.03 s | APPROACH v=0.40 w=0.21

- `STOPPED: ...` gives the reason (robot or ball not seen, no driver found, wall, ...).
- `SHOT RESULT: ... ball_roll:=1.8` after every shot: put that number in `config/robot.yaml`.
- `heading check: ...` the rigid body does not point to the front of the robot; it is corrected by itself.
- `GOAL!` the robot waits; put the ball back and it plays on by itself after 3 s.

## Striker strategy (src/striker.cpp)

The striker is always moving and never stops to think:

1. **BEHIND**: get behind the ball on the line from the ball to their goal. The ball often keeps rolling,
   so the robot aims at where the ball will be when it gets there (ball velocity x time to reach it).
   It goes round the ball on a circle and keeps to the side it chose, so it does not turn back and forth
   while the ball moves. Then it joins the line at a shallow angle and drives straight on into the ball.
   It steers round other robots with the potential function of chapter 5, at full speed.
2. **Can it score from here?** Three aims are tried (towards the side of the ball, at most 0.60 m from the
   goal centre, and 0.60 m to each side of the goal centre; posts at 1.40 m). An aim can score if no robot is near the ball path and the ball can roll from where
   the robot has to stop (in front of their area, rule 4) over the goal line, with the measured ball_roll.
3. **DRIBBLE**: if not, it pushes the ball towards their goal, touching it softly so it is not kicked away.
4. **SHOT**: if it can score and faces the shot within 20 degrees, it pushes the ball at 0.70 m/s at
   the goal (no backing off first) until it has to stop in front of their area; the ball rolls on.
   Facing further off, it keeps dribbling while it turns onto the shot line (it does not stop). Until
   it touches the ball it steers at the contact point right behind the ball on the shot line, so an
   angled shot is hit in the middle and goes at the angle; in the last 12 cm it steers straight along
   the shot, so it does not swing to the side just before the contact. Within 1.6 m of their goal line it
   always shoots, instead of pushing the ball into their area.
5. **Walls and corners**: if it cannot stand behind the ball, the push is turned (e.g. along the wall).
   Before the touch the robot steers at the point of the push line 0.30 m ahead of itself (pure pursuit),
   not at the contact point right in front of it: that removed the small jitter just before the ball (in
   simulation the swing of omega in the last 0.6 s before the touch went from 0.69 to 0.23 rad/s).
6. **BACK**: if neither the robot nor the ball moves for 1.5 s, it backs off and tries again.
7. **WAIT**: a ball in a penalty area is not played (rules 4 and 5); the robot waits just outside it.

Speeds (config/robot.yaml): driving 0.65, dribbling 0.55, shot 0.70 m/s, turning 3 rad/s. ball_roll 2.7 (measured 2.4 - 4.0):
copy the value from the SHOT RESULT lines after a few shots.

## Field format (23.12)

- **Goal**: 2.8 m wide, 1.40 m to each side of the goal centre (`goal_line` in `config/field.yaml`,
  `GOAL_WIDTH` in `include/robocup_team/field.h`).
- **Penalty areas**: 0.495 m deep from the goal wall, 3.52 m wide (1.76 m to each side of the goal centre):
  `penalty_area` in `config/field.yaml` is the only place they are written; the player, the keeper's box and
  the bridge all read them from there. (The `area_depth` setting and the old 1 m / 0.5 m x 2.02 m areas are
  gone, as is the old keeper code with its pass and clear spots.)
- What follows from the wider goal (src/team_parameters.hpp): keeper range `KEEPER_MAX_Y` 0.45 -> 1.20 m,
  striker aims `AIM_MAX_Y` 0.35 -> 0.60, `SCORE_AIM_Y` 0.35 -> 0.60 (not wider: close to their area a
  wider aim means a sharp turn next to the area line), open corner `KEEPER_AIM_Y` 0.40 -> 1.00,
  their keeper `KEEPER_ZONE` 1.2 -> 1.6 m, striker waiting point `WAIT_MAX_Y` 0.90 -> 1.50 (wider area),
  defender post `DEFENDER_POST_MAX_Y` 0.8 -> 1.0, keeper recognition `DEFENDER_KEEPER_ZONE` 0.30 -> 0.10 m.

## Extra tactics (switches, off by default)

With both switches off the striker plays exactly like v16. Switch on one at a time to test it.

- `cutback:=true`: a ball in the corner beside their penalty area is first dribbled back out to a point
  0.5 m in front of the area and 0.5 m to the side of the goal centre; the normal shot takes over from
  there. The log shows `[cutback: pulling the ball out of the corner]` while it does this.
- `keeper_aim:=true`: if an opponent stands within 1.6 m of the centre of their goal line (their keeper),
  the shot first tries the corner 1.00 m from the goal centre (40 cm inside the post) on the side away from it. The log shows
  `[open corner: aiming away from their keeper]`.

`shot_angle_deg` (config/robot.yaml, default 20): the striker starts a shot only when it faces the shot
within this angle; otherwise it keeps dribbling while it turns. `shot_angle_deg:=31` is the v11 rule.

## Keeper (role:=keeper, src/keeper.cpp)

The keeper lives on one straight line in front of our goal line and never aims, circles or passes. The
distance of the line is `keeper_line` (config/robot.yaml, default 0.25 m; v21/v22 used 0.35 m), so it can
be changed at the field without building again, for example `keeper_line:=0.30`.

- **SETUP** (not on its line yet): from farther than 0.5 m it drives to its spot like the striker; closer,
  it drives straight onto the line; there it turns once on the spot to face along the line (+90 or -90
  degrees, whichever is closer).
- **GUARD** (on its line): it only drives forwards or backwards along the line. Its spot is between the ball
  and our goal (on the bisector of the angle from the ball to our posts), at most 1.20 m from the centre
  (posts at 1.40 m; it covers the post with its radius). On its 0.25 m line the whole robot stays inside our
  0.495 m deep area. A
  ball rolling towards our goal: its spot is where the ball will cross the line (it switches to this above
  0.15 m/s and back below 0.08 m/s, so the spot does not jump back and forth) - only if the ball is on target
  (within 0.20 m of a post): a ball from the wing that will miss is not chased. Once an incoming ball is
  closer than 0.8 m to the line, its crossing point is kept (no lunge towards the ball and back).
- **Box**: the keeper never leaves our penalty area. Its centre stays in the area shrunk by the robot radius
  + 2 cm (new areas: 0.20 - 0.295 m in front of the goal line, within 1.56 m of the middle), taken from
  `view.own_area`, i.e. only from config/field.yaml. Every command goes through this check,
  forwards and backwards; from outside (kick-off) it may drive in.
- Smooth sliding: the spot is smoothed (camera noise), and the keeper follows a moving spot at the spot's own
  speed and only corrects the remaining distance, braking smoothly on arrival. So it glides along with the
  ball instead of stop - start - stop. Its heading correction fades out when it changes direction.
- It never pushes the ball towards our goal: a ball behind it (between it and our goal), less than 0.3 m ahead
  in the direction it is sliding, stops the slide. A ball beside it does not: the keeper blocks it with its
  side (that pushes it along the line, not into the goal). A ball on the keeper line no longer makes the keeper
  step out in front of it (that took it out of the new area).
- **BACK**: stuck for 1.5 s: backs off and tries again.

## Collision guard (all roles, motion.cpp: guardAgainstCollisions)

The last check of every command, in `Player::step`, for the keeper, the defender and the striker: the motion
of the next 0.6 s is predicted from (v, omega); if it would come closer than 0.42 m (centre to centre: two
robot radii + 6 cm) to another robot, team-mate or opponent, the speed is cut to 60 %, then 30 %. If that is
still blocked, the defender and the striker **bend round** the robot: arcs at 60 % of the speed, turning
1 to 3 rad/s more or less, are tried (smallest change first) - they never enter a penalty area. Only if
none is free does the robot stop (the keeper only stops: it must stay in its box). Turning on the spot is
always allowed, and moving away from a robot is never stopped. Forwards and backwards; the look-ahead grows
with the speed. By rule 2 the robot that moves towards the other is responsible; ours never does. The status
line shows `[safety stop]` when it acts. 0.42 m (not more) so that a ball an opponent holds can still be
played: two robots touching the ball from both sides are 0.46 m apart. The old fixed check in front of the
robot (`SAFETY_AHEAD`) is now 0.40 m, inside that distance, so it no longer stops a robot playing the ball.

**Robots the player can see**: the robots of `teammates` and all rigid bodies named robot1 ... robot7. A
robot that is not tracked for a moment stays where it was last seen for 30 s (was 3 s). Every other tracked
rigid body (not the ball) - for example an idle robot whose rigid body has another name - is published by the
bridge on `/obstacles` and avoided like a robot. Check the bridge line `rigid bodies that are not robots:`
at the start: a robot on the field must appear either as robotN or in that list. A robot with no rigid body
at all (no markers in the camera software) cannot be seen by any program and will be driven into.
(Tested 23.12 in simulation: an idle robot missing from the robot list was hit in 3 of 3 runs; given on
`/obstacles` it was never touched and the striker went round it to the ball.)

Bridge (all three roles):
- Outside the field (for example pushed into the goal): the robot may turn on the spot and drive only in the
  direction that brings it back onto the field; driving deeper out is blocked.
- Reversing speeds up as gently as driving forwards (before, reversing jumped to full speed at once, a jolt
  every time the keeper changed direction). Braking is never limited.
- The heading check ignores errors above 60 degrees: that is the robot still rolling backwards just after it
  changed from reversing to driving forwards, not a wrong heading offset.
- Camera gaps: if the cameras lose our robot for longer than about 0.4 s the bridge must stop it until it is
  seen again (it cannot drive blind). Near our goal this happens often (see the status line "camera gap"),
  and every such stop is a short jerk.

## Defender (role:=defender, src/defender.cpp)

States on the status line: POST, INTERCEPT, BLOCK, COVER, CLEAR, SHOT, BACK.

The defender never attacks: the striker is the only attacker. It only reacts to a ball in our half.

- **POST**: the ball is in their half: stand 1.5 m in front of our goal line, shifted towards the side
  of the ball (0.4 x ball y, at most 1.0 m), facing the ball.
- The defender becomes active once the ball is 10 cm inside our half (`DEFENDER_ENTER_DEPTH`, camera noise
  at the kick-off) and goes back to POST once the ball is 0.30 m into their half (`DEFENDER_LEAVE_DEPTH`).
- **INTERCEPT**: the ball rolls towards our goal: the robot goes towards the ball - to 0.30 m goal-side of
  where the ball will be in at most 0.4 s - facing it. (Before 23.12 it ran to a 3 s prediction of the
  ball's path, which jumped around and turned the robot back and forth, sometimes with its back to the ball.)
- A target less than 0.8 m away and more than 110 deg behind the robot is reached driving backwards, so the
  defender does not make half turns and keeps facing the play.
- **BLOCK**: the ball lies (nearly) still or rolls away from our goal: stand on the line from the ball to
  our goal, 0.45 m from the ball, i.e. in the way of an opponent dribbling it to our goal.
- **CLEAR**: the defender is between the ball and our goal (within 0.7 m, within 60 deg of the line ball ->
  our goal) and the striker is not on the ball. A ball rolling hard at our goal (> 0.35 m/s) is first met,
  unless it is closer than 0.5 m: then it is played at once (an opponent dribbling at our goal is tackled,
  the defender does not stand and wait in front of it). It pushes the ball out of our half towards the wing on
  the ball's side (1.5 m into their half, 1.5 m to the side), then goes back to POST.
- **SHOT**: during a clear, if the way to their goal is open (the ball path to the centre of their goal or
  0.6 m to a side has 0.25 m room to every robot, team-mates included), the clear becomes a full-speed shot
  at their goal (state SHOT, so the bridge allows the shot speed); the robot still stops 0.30 m into their
  half and the ball rolls on towards their goal. It goes back to a normal clear if the path closes (0.12 m).
- **COVER**: the striker came back and is on the ball (a team-mate other than the keeper within 0.6 m of the
  ball, or closer to it than the defender): the defender does not touch the ball (no two of our robots on
  it, no collision between them). It stands 1.0 m behind the ball on the line to our goal, at least 0.7 m
  from that team-mate, so it is already in the way if the striker loses the ball.
- A ball against a wall (centre within 0.17 m of it) with an opponent within 0.5 m of it is not cleared,
  only blocked (no scrum at the wall); a free ball at a wall is cleared.
- A ball in our penalty area is the keeper's: BLOCK in front of the area, never played.
- Pressing limit: the robot centre goes at most 0.30 m into their half (`DEFENDER_PRESS_DEPTH`, a forbidden
  area just beyond the halfway line). It never enters either penalty area.
- **BACK**: stuck for 1.5 s: backs off and tries again; backing off never goes into a penalty area (our area
  is 3.52 m wide now: a defender backing into it while the keeper is there would break rule 5).

All numbers are in `src/team_parameters.hpp` (block "C (defender, defender.cpp)").
