#include "main.h"
#include "odom.hpp"

//sensor definitions
pros::Imu inertial(9);
pros::Controller master(pros::E_CONTROLLER_MASTER);
pros::adi::AnalogIn lt1('A');//left
pros::adi::AnalogIn lt2('B');//right
pros::adi::DigitalIn bumper('D');//back
pros::adi::DigitalIn bumper2('C');//front
pros::Vision vision_sensor(8);


//motor deffinitions
pros::Motor LB(-4);
pros::Motor LC(-5);
pros::Motor LF(-6);
pros::Motor RB(1);
pros::Motor RC(2);
pros::Motor RF(3);
pros::Motor lift(10);

//seting up color definitions
enum FruitColor {
    COLOR_NONE,
    COLOR_GREEN,
    COLOR_ORANGE,
    COLOR_PURPLE
};

FruitColor color = COLOR_NONE;
//vision definitions

#define GREEN_SIG_ID  1
#define PURPLE_SIG_ID 2
#define ORANGE_SIG_ID 3

// green
pros::vision_signature_s_t GREEN_SIG =
    pros::Vision::signature_from_utility(
        GREEN_SIG_ID,
        -5591, -5075, -5332,
        -3417, -2895, -3156,
        3.000, 0
    );

// purple
pros::vision_signature_s_t PURPLE_SIG =
    pros::Vision::signature_from_utility(
        PURPLE_SIG_ID,
        1225, 1577, 1402,
        3917, 4381, 4150,
        3.000, 0
    );

// orange
pros::vision_signature_s_t ORANGE_SIG =
    pros::Vision::signature_from_utility(
        ORANGE_SIG_ID,
        5871, 6253, 6062,
        -2275, -2011, -2142,
        3.000, 0
    );


//looking at baskets
//orange  green  purple



//vex default competition functions
void disabled() {}
void competition_initialize() {}
void autonomous() {}

//simple helper functions
void bumper_press_back() {
    // wait until bumper is pressed
    while (!bumper.get_value()) {
        pros::delay(10);
    }

    // optional: small debounce delay
    pros::delay(300);
    
    // reset odom at the instant the bumper is contacted
    reset_odom(0, 0, 0);
    inertial.reset();
    pros::delay(3000);
    master.rumble("-");
}
void bumper_press_front() {
    // wait until bumper is pressed
    while (!bumper2.get_value()) {
        pros::delay(10);
    }

    // optional: small debounce delay
    pros::delay(300);
    
    // reset odom at the instant the bumper is contacted
    reset_odom(0, 0, 0);
    inertial.reset();
    pros::delay(3000);
    master.rumble("-");
}
void hit_wall_front() {
    int neg_or_pos_1 =1;
    
    while (bumper2.get_value() == 0) {
        LB.move(30*neg_or_pos_1);
        LC.move(30*neg_or_pos_1);
        LF.move(30*neg_or_pos_1);
        RB.move(30*neg_or_pos_1);
        RC.move(30*neg_or_pos_1);
        RF.move(30*neg_or_pos_1);
    }

    LB.move(0);
    LC.move(0);
    LF.move(0);
    RB.move(0);
    RC.move(0);
    RF.move(0);
}   
void hit_wall_back() {
    int neg_or_pos_1 =-1;
    
    while (bumper.get_value() == 0) {
        LB.move(30*neg_or_pos_1);
        LC.move(30*neg_or_pos_1);
        LF.move(30*neg_or_pos_1);
        RB.move(30*neg_or_pos_1);
        RC.move(30*neg_or_pos_1);
        RF.move(30*neg_or_pos_1);
    }

    LB.move(0);
    LC.move(0);
    LF.move(0);
    RB.move(0);
    RC.move(0);
    RF.move(0);
}   
void initialize() {
    pros::lcd::initialize();
    inertial.reset();
    vision_sensor.set_signature(GREEN_SIG_ID, &GREEN_SIG);
    vision_sensor.set_signature(PURPLE_SIG_ID, &PURPLE_SIG);
    vision_sensor.set_signature(ORANGE_SIG_ID, &ORANGE_SIG);
    //defing variables for the timeout function
    int timeout = 4000; 
    int elapsed = 0;
    bool success = true;

    //wait for inertial to calibrate, if it takes too long, set success to false
    while (inertial.is_calibrating()) {
        pros::delay(20);
        elapsed += 20;

        //if the sensor hasnt calibrated within the timeout, it failed and exit the loop
        if (elapsed >= timeout) {
            success = false;
            break;
        }
    }

    // Reset odometry
    reset_odom(0, 0, 0);
    pros::delay(200); // Give it a moment to reset
    static pros::Task odom_task(odom_task_fn, nullptr);

    
    //if inertial calibrated, buzz once to let you know your good to run auto
    master.rumble("-");
}
void check_color() {

    
    pros::vision_object_s_t green  = vision_sensor.get_by_sig(0, 1);
    pros::vision_object_s_t orange = vision_sensor.get_by_sig(0, 2);
    pros::vision_object_s_t purple = vision_sensor.get_by_sig(0, 3);

    int green_area  = green.width * green.height;
    int orange_area = orange.width * orange.height;
    int purple_area = purple.width * purple.height;

    //camra fov
    int min_area = 3; 

    if (green_area < min_area) green_area = 0;
    if (orange_area < min_area) orange_area = 0;
    if (purple_area < min_area) purple_area = 0;

    if (green_area >= orange_area && green_area >= purple_area && green_area > 0) {
        color = COLOR_GREEN;
    }
    else if (orange_area >= green_area && orange_area >= purple_area && orange_area > 0) {
        color = COLOR_ORANGE;
    }
    else if (purple_area >= green_area && purple_area >= orange_area && purple_area > 0) {
        color = COLOR_PURPLE;
    }
    else {
        color = COLOR_NONE;
    }
}

/*
simple logic functions for specific driving tasks
*/

void off_line(){
        LB.move(-50);LC.move(-50);LF.move(-50);
        RB.move(-50);RC.move(-50);RF.move(-50);
        pros::delay(320);
    

    LB.move(0); LC.move(0); LF.move(0);
    RB.move(0); RC.move(0); RF.move(0);
}
void driveback_line(int speed, int dist_inches) {
    // Reset encoders
    LB.tare_position();
    RB.tare_position();

    //get sensor values
    
    //drivetrain math
    const double wheel_diameter = 2.75;
    const double wheel_circumference = wheel_diameter * M_PI;
    const double gear_ratio = 5.0;

    // Convert distance to motor degrees
    double target_degrees = (dist_inches / wheel_circumference) * 360.0 * gear_ratio;

    // Line detection threshold (tune based on your sensor readings)
    const int line_threshold = 2700;

    // Correction scaling factor
    const double kp = 0.4;

    while (true) {
        int left_line = lt1.get_value();
        int right_line = lt2.get_value();
        int pitch = inertial.get_pitch();
        //stopping condiditons

        //stop if wall hit
        if (bumper.get_value() == 1) {
            break;
        }

        //stop after too much distance
        if (fabs(LB.get_position()) >= target_degrees || fabs(RB.get_position()) >= target_degrees) {
            break;
        }

        //stop at an intersection
        if (left_line < line_threshold && right_line < line_threshold && pitch < 5) {
            break;
        }

        
        //driving logic

        //drive back/fwd, -/+
        int left_power = -speed;
        int right_power = -speed;

        //left sensor on line, correct right
        if (left_line < line_threshold && right_line >= line_threshold) {
            left_power = -speed;
            right_power = -speed * kp;
        }
        //right sensor on line, correct left
        else if (right_line < line_threshold && left_line >= line_threshold) {
            left_power = -speed * kp;
            right_power = -speed;
        }

        //moveing code
        LB.move(left_power);LC.move(left_power);LF.move(left_power);
        RB.move(right_power);RC.move(right_power);RF.move(right_power);

        pros::delay(10);
    }

    //brake
    LB.move(0);LC.move(0);LF.move(0);
    RB.move(0);RC.move(0);RF.move(0);
   
    //set brake not coast
    LB.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);LC.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);LF.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    RB.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);RC.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);RF.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
}

/*
specific points to drive to
*/


void purple_bucket() {
    drive_to_point(20, -1);
    pros::delay(300);
    turn_to_heading_deg(90);
    pros::delay(300);
    hit_wall_front();
    pros::delay(300);
    lift.move(-127);
    pros::delay(1500);
    lift.move(0);

}
void green_bucket() {
    drive_to_point(34, -1);
    pros::delay(300);
    turn_to_heading_deg(90);
    pros::delay(300);
    hit_wall_front();
    pros::delay(300);
    lift.move(-127);
    pros::delay(1500);
    lift.move(0);
}
void orange_bucket() {
    drive_to_point(55, 3);
    drive_to_point(60, 3);
    pros::delay(300);
    turn_to_heading_deg(90);
    pros::delay(300);
    hit_wall_front();
    pros::delay(300);
    lift.move(-127);
    pros::delay(1500);
    lift.move(0);
}
void tree2() {
    drive_to_point(36, -4);
    turn_to_heading_deg(0);
    pros::delay(300);
}
void tree3() {
    drive_to_point(50, 2);
    drive_to_point(48, -3);
    turn_to_heading_deg(0);
    pros::delay(300);

}
void circle_tree() {
    //first tree side 1
    drive_forward_inches(13.5,80);
    pros::delay(300);
    //first tree side 2
    turn_to_heading_deg(270);
    pros::delay(300);
    drive_forward_inches(9.5,80);
    pros::delay(300);
    //first tree side 3
    pros::delay(300);
    turn_to_heading_deg(180);
    pros::delay(300);
    drive_forward_inches(11,80);
    pros::delay(300);
    //first tree side 4
    turn_to_heading_deg(90);
    pros::delay(300);
    drive_forward_inches(18.5,80);
    pros::delay(300);
    
   
}
void home_from_bucket(){
    off_line();
    pros::delay(300);
    turn_to_heading_deg(0);
    pros::delay(300);
    driveback_line(70, 600);
    hit_wall_back();
    bumper_press_back();
    pros::delay(300);
}







/*
auton definitions
*/



//second color check routes

void purple_then_green() {
    //score greens
    green_bucket();
    pros::delay(300);
    home_from_bucket();
    pros::delay(300);
    //last tree
    tree3();
    pros::delay(300);
    circle_tree();
    pros::delay(300);
    home_from_bucket();
    //score orange
    orange_bucket();



}

void purple_then_orange() {
    //score orange
    orange_bucket();
    pros::delay(300);
    home_from_bucket();
    pros::delay(300);
    //last tree
    tree3();
    pros::delay(300);
    circle_tree();
    pros::delay(300);
    home_from_bucket();
    //score green
    green_bucket();
    
}

void green_then_orange() {
    //score orange
    orange_bucket();
    pros::delay(300);
    home_from_bucket();
    pros::delay(300);
    //move to next tree
    tree3();
    pros::delay(300);
    circle_tree();
    pros::delay(300);
    home_from_bucket();
    //score purple
    purple_bucket();
    
}

void green_then_purple() {
   //score purple
    purple_bucket();
    pros::delay(300);
    home_from_bucket();
    pros::delay(300);
    //move to next tree
    tree3();
    pros::delay(300);
    circle_tree();
    pros::delay(300);
    home_from_bucket();
    //score purple
    orange_bucket();
    
}

void orange_then_green() {
    //score green
    green_bucket();
    pros::delay(300);
    home_from_bucket();
    pros::delay(300);
    //move to next tree
    tree3();
    pros::delay(300);
    circle_tree();
    pros::delay(300);
    home_from_bucket();
    //score purple
    purple_bucket();
    
}

void orange_then_purple() {
    //score purple
    purple_bucket();
    pros::delay(300);
    home_from_bucket();
    pros::delay(300);
    //move to next tree
    tree3();
    pros::delay(300);
    circle_tree();
    pros::delay(300);
    home_from_bucket();
    //score green
    green_bucket();
    
}





//1st color check routes

void run_purple_route() {
    //score purples
    purple_bucket();
    home_from_bucket();
    //move to next tree
    tree2();
    circle_tree();
    home_from_bucket();
    
    //color check
    check_color();
    pros::delay(300);

    //run first route
    if (color == 1) {
        purple_then_green();
    }
    else if (color == 3) {
        purple_then_orange();
    }
    
    
    
    
}

void run_green_route() {
    green_bucket();
    home_from_bucket();
    //move to next tree
    tree2();
    circle_tree();
    home_from_bucket();

    // second check
    
    check_color();

    if (color == 3) {
        green_then_orange();
    }
    else if (color == 2) {
        green_then_purple();
    }
}

void run_orange_route() {
    orange_bucket();
    home_from_bucket();
    //move to next tree
    tree2();
    circle_tree();
    home_from_bucket();

   

    // second check
    check_color();

    if (color == 1) {
        orange_then_green();
    }
    else if (color == 2) {
        orange_then_purple();
    }
}







//put it all together
void final(){
    //getting up ramp
    driveback_line(127, 600);
    pros::delay(300);
    off_line();
    pros::delay(300);
    turn_to_heading_deg(270);
    pros::delay(300);
    driveback_line(60, 600);
    bumper_press_back();
    pros::delay(1000);
    //first tree side 1
    drive_to_point(6, -6);
    pros::delay(300);
    turn_to_heading_deg(0);
    pros::delay(300);
    drive_forward_inches(15,80);
    pros::delay(300);
    //first tree side 2
    turn_to_heading_deg(270);
    pros::delay(300);
    drive_forward_inches(9.5,80);
    pros::delay(300);
    //first tree side 3
    pros::delay(300);
    turn_to_heading_deg(180);
    pros::delay(300);
    drive_forward_inches(11,80);
    pros::delay(300);
    //first tree side 4
    turn_to_heading_deg(90);
    pros::delay(300);
    drive_forward_inches(15.5,80);
    pros::delay(300);
    //follow line to 0 on wall
    turn_to_heading_deg(0);
    pros::delay(300);
    driveback_line(70, 600);
    off_line();
    driveback_line(70, 600);
    bumper_press_back();
    pros::delay(1000);

    check_color();
    pros::delay(300);

    //run first route
    if (color == 1) {
        run_green_route();
    }
    else if (color == 2) {
        run_purple_route();
    }
    else if (color == 3) {
        run_orange_route();
    }

}








/*
driver control functions
*/



//0=fast, 1=slow, 2=really slow
int drive_mode = 0; 
bool l1_last = false;
bool l2_last = false;
void driver_control_loop() {
   

    
    bool l1_current = master.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
    bool l2_current = master.get_digital(pros::E_CONTROLLER_DIGITAL_L2);

   
    if (l1_current && !l1_last) {
        if (drive_mode == 1 || drive_mode == 2) {
            drive_mode = 0; 
        } else {
            drive_mode = 1; 
        }
    }

    if (l2_current && !l2_last) {
        if (drive_mode == 1 || drive_mode == 2) {
            drive_mode = 0; 
        } else {
            drive_mode = 2; 
        }
    }

    l1_last = l1_current;
    l2_last = l2_current;

   
    int left = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int right = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

    int fast_power = 127;
    int slow_power = 65;
    int ultra_slow_power = 40;

    int power;
    if (drive_mode == 1) {
        power = slow_power;
    } else if (drive_mode == 2) {
        power = ultra_slow_power;
    } else {
        power = fast_power;
    }

    
    if (abs(left) < 5) {
        left = 0;
    } else {
        left = (left > 0) ? power : -power;
    }

    if (abs(right) < 5) {
        right = 0;
    } else {
        right = (right > 0) ? power : -power;
    }

 
    LB.move(left);
    LC.move(left);
    LF.move(left);
    RB.move(right);
    RC.move(right);
    RF.move(right);

    pros::delay(20);
}

//0 off, 1=forward, -1=reverse
int intake_state = 0; 
bool r1_prev = false;
bool r2_prev = false;
void intake_driver_control() {
    bool r1 = master.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
    bool r2 = master.get_digital(pros::E_CONTROLLER_DIGITAL_R2);

    if (r1 && !r1_prev) {
        if (intake_state == 1) intake_state = 0;
        else intake_state = 1;
    }

    if (r2 && !r2_prev) {
        if (intake_state == -1) intake_state = 0;
        else intake_state = -1;
    }

    r1_prev = r1;
    r2_prev = r2;

    if (intake_state == 1) {
        lift.move(127);
    } else if (intake_state == -1) {
        lift.move(-127);
    } else {
        lift.move(0);
    }
}




void opcontrol() {
    

    bool sequence_started = false;

    while (true) {
        
        
        //running the auton with a button
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            final();
            

        }

         if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            run_green_route();
            //run_orange_route();
            //run_purple_route();
           

            
        }
        
        //drive code
        intake_driver_control();
        driver_control_loop();
        
    }
}
	