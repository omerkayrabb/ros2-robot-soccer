/*
Date: 21.12.2026
Developed by: Ömer Kayra Bekar
Project: EE 451 Term Project (phase two) - soccer with real differential drive robots (ROS 2, OptiTrack)
Summary: The numbers that are tuned at the field, without building again (no ROS inside). They are
         set in config/robot.yaml or on the command line of the launch file; everything else
         stays in team_parameters.hpp. The values below are only used if the launch file gives none.
*/

#pragma once

namespace team
{

struct Settings
{
  double approach_speed = 0.65;   // [m/s] driving to the ball or to a point
  double dribble_speed = 0.55;    // [m/s] pushing the ball towards their goal
  double shoot_speed = 0.70;      // [m/s] speed of the shot (the top speed of a Kobuki)
  double turn_speed = 3.0;        // [rad/s] largest turning rate
  double ball_roll = 2.7;         // [m per m/s] how far the ball rolls for 1 m/s of shot speed (measure it)
  bool solo = true;               // true: this robot plays the ball in both halves (one robot on the field)
  bool penalty_rule = true;       // rule 4: stay out of the penalty area of the other team
  bool use_dynamic_window = true; // planner: true = dynamic window approach, false = potential function
  bool cutback = false;           // tactic: pull a ball in the corner beside their area back out first
  bool keeper_aim = false;        // tactic: aim at the corner away from their keeper first
  double shot_start_heading = 0.35; // [rad] a shot starts only facing the shot within this (20 deg; v11: 31 deg)
  double keeper_line = 0.25;      // [m] distance of the keeper line from my goal line
};  // struct Settings

}  // namespace team
