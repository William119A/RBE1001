/************************************************
119A Think Award Submission Over Under 2023-2024
Custom 0 tracking wheel odometry implementation


All of our autonomus routes implement our custom 0 tracking wheel odometry,
we use drive motors and inertial sensor to track the position of the robot on the field in real time.
This allows us to make precise movements and turns based on our current position.
We have found this is much more consistent than normal PID, because of the real time updates
to position. The odom.hpp is a deffinition file that we can import to main in order to use all the functions we made
in odom.cpp, it contains the function skeltons and variable definitions for the odometry system.
************************************************/






#pragma once
#include "main.h"
#include <cmath>






//calling variable names defined in main
extern pros::Motor LB;
extern pros::Motor LC;
extern pros::Motor LF;
extern pros::Motor RB;
extern pros::Motor RC;
extern pros::Motor RF;
extern pros::Imu inertial;


//file specific variables for doing math
constexpr double WHEEL_DIAMETER_IN = 2.75; //the diameter of the drive wheels in inches
constexpr double WHEEL_CIRCUMFERENCE_IN = WHEEL_DIAMETER_IN * M_PI;
constexpr double DRIVE_RATIO = .2; //gear ratio, (motorRPM * motor gear) / wheel gear




//sets up an odom state that has three values, x, y, and theta
struct OdomState {
   double x;
   double y;
   double theta; // radians
};


//pulling in the functions defined in odom.cpp
double deg_to_rad(double deg);
double rad_to_deg(double rad);
double normalize_angle_rad(double angle);
double motor_deg_to_inches(double motor_deg);
double get_left_motor_deg();
double get_right_motor_deg();
double get_left_inches();
double get_right_inches();
double get_heading_rad();


//update odom and get the current position and heading of the robot
void reset_odom(double x = 0.0, double y = 0.0, double heading_deg = 0.0);
void update_odom();
void odom_task_fn(void*);
OdomState get_odom_state();


//motor grouping functions, so we dont have to call all 6 motors individually
void set_drive_brake(pros::motor_brake_mode_e_t mode);
void move_left(int power);
void move_right(int power);
void drive_move(int left, int right);
void drive_stop();


//sets up the 2 most important movements for auton
void drive_forward_inches(double target_inches, int max_power = 90);
void turn_to_heading_deg(double target_deg, int max_power = 80);
void drive_to_point(double target_x, double target_y, int max_power = 90);

