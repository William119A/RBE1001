/************************************************
119A Think Award Submission Over Under 2023-2024
Custom 0 tracking wheel odometry implementation


All of our autonomus routes implement our custom 0 tracking wheel odometry,
we use drive motors and inertial sensor to track the position of the robot on the field in real time.
This allows us to make precise movements and turns based on our current position.
We have found this is much more consistent than normal PID, because of the real time updates
to position. The odom.cpp file contains all of the functions that are used to track the position of the robot,
and also some basic movement commands that utilize the odometry.
************************************************/










//global imports
#include "odom.hpp"
#include "main.h"


//file specific variables
static double odom_x = 0.0;
static double odom_y = 0.0;
static double odom_theta = 0.0;
static double prev_left_inches = 0.0;
static double prev_right_inches = 0.0;




/*
math utility functions
*/




//converting degrees to radians
double deg_to_rad(double deg) {
   return deg * M_PI / 180.0;
}


//converting radians to degrees
double rad_to_deg(double rad) {
   return rad * 180.0 / M_PI;
}


//bounding angle on -pi < theta < pi
double normalize_angle_rad(double angle) {
   //if angle is too big make it smaller
   while (angle > M_PI) angle -= 2.0 * M_PI;
   //if angle is too small make it bigger
   while (angle < -M_PI) angle += 2.0 * M_PI;
   //return result
   return angle;
}


//converting degrees to inches
double motor_deg_to_inches(double motor_deg) {
   double motor_revs = motor_deg / 360.0;
   double wheel_revs = motor_revs * DRIVE_RATIO;
   return wheel_revs * WHEEL_CIRCUMFERENCE_IN;
}




/*
reading the drive motor encoders to find robot position
*/




//get all 3 left drive motor positions, avrage them
double get_left_motor_deg() {
   return (LB.get_position() + LC.get_position() + LF.get_position()) / 3.0;
}


//get all 3 right drive motor positions, avrage them
double get_right_motor_deg() {
   return (RB.get_position() + RC.get_position() + RF.get_position()) / 3.0;
}


//convert the motor degrees to inches for left side
double get_left_inches() {
   return motor_deg_to_inches(get_left_motor_deg());
}


//convert the motor degrees to inches for right side
double get_right_inches() {
   return motor_deg_to_inches(get_right_motor_deg());
}


//find heading using the inertial sensor
double get_heading_rad() {
   return deg_to_rad(inertial.get_rotation());
}




/*
motor functions, to simplify giving motor commands
*/




//set all drive motors to brake, can choose hold or coast later on
void set_drive_brake(pros::motor_brake_mode_e_t mode) {
   LB.set_brake_mode(mode);
   LC.set_brake_mode(mode);
   LF.set_brake_mode(mode);
   RB.set_brake_mode(mode);
   RC.set_brake_mode(mode);
   RF.set_brake_mode(mode);
}


//grouping left motors for easier calls later
void move_left(int power) {
   LB.move(power);
   LC.move(power);
   LF.move(power);
}


//grouping right motors for easier calls later
void move_right(int power) {
   RB.move(power);
   RC.move(power);
   RF.move(power);
}


//basic move command using left and right groups
void drive_move(int left, int right) {
   move_left(left);
   move_right(right);
}


//simple stop command that calls move with 0 power
void drive_stop() {
   drive_move(0, 0);
}




/*
odom functions
*/




//resetting all values
void reset_odom(double x, double y, double heading_deg) {
   //reset motor encoder values
   LB.tare_position();
   LC.tare_position();
   LF.tare_position();
   RB.tare_position();
   RC.tare_position();
   RF.tare_position();


   //reset current position to default position
   odom_x = x;
   odom_y = y;
   odom_theta = deg_to_rad(heading_deg);


   //reset how far the drive has travled to 0
   prev_left_inches = 0.0;
   prev_right_inches = 0.0;
}


//updating the odom call with the current position of the robot, using the change in distance travled and the change in heading to find the new position
void update_odom() {
   //setting start position
   double left_inches = get_left_inches();
   double right_inches = get_right_inches();


   //error calculation of the drive, current pos - starting pos
   double delta_left = left_inches - prev_left_inches;
   double delta_right = right_inches - prev_right_inches;
   prev_left_inches = left_inches;
   prev_right_inches = right_inches;


   //avraging left and right to return one value for the chassis
   double delta_center = (delta_left + delta_right) / 2;


   //finding the change in heading using the inertial sensor
   double new_theta = get_heading_rad();
   double avg_theta = normalize_angle_rad((odom_theta + new_theta) / 2);


   //returning new x,y,theta positions
   odom_x += delta_center * std::cos(avg_theta);
   odom_y += delta_center * std::sin(avg_theta);
   odom_theta = normalize_angle_rad(new_theta);
}


//returning the current position of the robot as an OdomState struct, to implement it easily in other functions
OdomState get_odom_state() {
   return {odom_x, odom_y, odom_theta};
}


//real time update call
void odom_task_fn(void*) {
   while (true) {
       update_odom();


       //printing to brain for tuning
       OdomState state = get_odom_state();
       pros::lcd::print(0, "X: %.2f", state.x);
       pros::lcd::print(1, "Y: %.2f", state.y);
       pros::lcd::print(2, "H: %.2f deg", rad_to_deg(state.theta));


       pros::delay(10);
   }
}




/*
Basic movement commands
*/




void drive_forward_inches(double target_inches, int max_power) {
    double start_left = get_left_inches();
    double start_right = get_right_inches();

    double kP_drive = 8.0;
    double kP_turn = 2.0;
    double start_heading = inertial.get_rotation();

    int min_drive = 25;   // tune this: minimum power to overcome friction
    double settle_error = 0.5;

    while (true) {
        update_odom();

        double traveled_left = get_left_inches() - start_left;
        double traveled_right = get_right_inches() - start_right;
        double traveled = (traveled_left + traveled_right) / 2.0;

        double drive_error = target_inches - traveled;
        double heading_error = start_heading - inertial.get_rotation();

        int drive_power = static_cast<int>(drive_error * kP_drive);

        // Clamp to max
        if (drive_power > max_power) drive_power = max_power;
        if (drive_power < -max_power) drive_power = -max_power;

        // Enforce minimum power while still outside settle range
        if (std::fabs(drive_error) > settle_error) {
            if (drive_power > 0 && drive_power < min_drive) drive_power = min_drive;
            if (drive_power < 0 && drive_power > -min_drive) drive_power = -min_drive;
        }

        int turn_power = static_cast<int>(heading_error * kP_turn);

        int left = drive_power + turn_power;
        int right = drive_power - turn_power;

        if (left > 127) left = 127;
        if (left < -127) left = -127;
        if (right > 127) right = 127;
        if (right < -127) right = -127;

        drive_move(left, right);

        if (std::fabs(drive_error) < settle_error) {
            break;
        }

        pros::delay(10);
    }

    drive_stop();
}
//turning while updating odom position
void turn_to_heading_deg(double target_deg, int max_power) {
    double kP_turn = 1.4;
    int min_turn = 20;      // tune this
    double settle_deg = 1.0;

    while (true) {
        update_odom();

        double error = target_deg - inertial.get_rotation();

        while (error > 180) error -= 360;
        while (error < -180) error += 360;

        int power = static_cast<int>(error * kP_turn);

        // apply minimum turn power so it doesn't stall near target
        if (std::fabs(error) > settle_deg) {
            if (power > 0 && power < min_turn) power = min_turn;
            if (power < 0 && power > -min_turn) power = -min_turn;
        }

        if (power > max_power) power = max_power;
        if (power < -max_power) power = -max_power;

        drive_move(power, -power);

        if (std::fabs(error) < settle_deg) break;

        pros::delay(10);
    }

    drive_stop();
}
//drive to point x,y on the field, using the current position from odom

void drive_to_point(double target_x, double target_y, int max_power) {

    double kP_drive = 4.5;
    double kP_turn = 80.0;

    double settle_dist = 1.5;
    int settle_timer = 0;
    int settle_time_needed = 100;   // ms

    int min_drive = 10;
    int min_turn = 10;

    int stall_timer = 0;
    int stall_timeout = 1500;
    double torque_threshold = 0.5;

    int total_time = 0;
    int max_time = 3000;

    while (true) {
        update_odom();
        OdomState state = get_odom_state();
        

        double dx = target_x - state.x;
        double dy = target_y - state.y;

        double distance_error = std::sqrt(dx * dx + dy * dy);
        double target_heading = std::atan2(dy, dx);
        double heading_error = normalize_angle_rad(target_heading - state.theta);

        int drive_power = static_cast<int>(distance_error * kP_drive);
        int turn_power  = static_cast<int>(heading_error * kP_turn);
        
        //tuning
        printf("x: %.2f y: %.2f tx: %.2f ty: %.2f dist: %.2f headErr: %.2f\n",
        state.x, state.y, target_x, target_y,
        distance_error, rad_to_deg(heading_error));
        
        // If facing too far away, turn first
        if (std::fabs(rad_to_deg(heading_error)) > 25) {
            drive_power = 0;
        }
        // only force minimum drive when still far from target
        else if (distance_error > 6.0) {
            if (drive_power > 0 && drive_power < min_drive) drive_power = min_drive;
        }

        // minimum turn power
        if (std::fabs(rad_to_deg(heading_error)) > 2) {
            if (turn_power > 0 && turn_power < min_turn) turn_power = min_turn;
            if (turn_power < 0 && turn_power > -min_turn) turn_power = -min_turn;
        }

        if (drive_power > max_power) drive_power = max_power;
        if (drive_power < -max_power) drive_power = -max_power;

        if (turn_power > 127) turn_power = 127;
        if (turn_power < -127) turn_power = -127;

        int left = drive_power + turn_power;
        int right = drive_power - turn_power;

        if (left > 127) left = 127;
        if (left < -127) left = -127;
        if (right > 127) right = 127;
        if (right < -127) right = -127;

        drive_move(left, right);

        double left_torque = LF.get_torque();
        double right_torque = RF.get_torque();

        if (std::fabs(left_torque) > torque_threshold ||
            std::fabs(right_torque) > torque_threshold) {
            stall_timer += 10;
        } else {
            stall_timer = 0;
        }

        if (stall_timer >= stall_timeout) {
            break;
        }

        // must remain in settle zone briefly
        if (distance_error < settle_dist) {
            settle_timer += 10;
        } else {
            settle_timer = 0;
        }

        if (settle_timer >= settle_time_needed) {
            break;
        }

        if (total_time >= max_time) {
            break;
        }

        pros::delay(10);
        total_time += 10;
    }

    drive_stop();
}


