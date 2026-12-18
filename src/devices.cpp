#pragma once

#include "main.h"
#include "lift.h"
#include "pros/distance.hpp"
#include <cmath>
// fl 9
// br2
// fr3
// bl 8

// ml10
// mr 1
//
//distance sensors:
//forward: none  :3
//backward: 4cm
//right: 29-17.5cm
//left: 11.5cm
pros::MotorGroup right_motor_group({4, 3, 2}, pros::MotorGears::blue);
pros::MotorGroup left_motor_group({-7, -8, -9}, pros::MotorGears::blue);

// pros::MotorGroup cascade({[0]=-2, [1]=11} gearset::pros:MotorGears::blue); // cascade lift motors

//pros::MotorGroup cascade{ 5, -6};
pros::MotorGroup cascadeDown{-6, 5};
pros::MotorGroup cascade{ 5, -6, 10}; // port 10 is also the toggle motor below. flip to -10 if it fights 5/6
pros::Motor toggle{-10};
//Lift lift({-4, 7}, 9, 0.1, 0.0, 0.0, 0.0, -1000, 1000);

// drivetrain setting
lemlib::Drivetrain drivetrain(&left_motor_group,  // left motor group
                              &right_motor_group, // right motor group
                              10.9,               // track width
                              lemlib::Omniwheel::NEW_275,
                              450, // drivetrain rpm is 360
                              1    // horizontal drift is 2 (for now)
);


// imu
pros::Imu imu(11);

pros::Distance forward_distance_sensor(15);
pros::Distance backward_distance_sensor(14);
pros::Distance right_distance_sensor(16);
pros::Distance left_distance_sensor(17);
pros::Distance clawdistance(12);
pros::Rotation horizontal_rotation(18); 
pros::Rotation vertical_rotation(19);

//vertical 3.5
//hroizontal

lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_rotation, lemlib::Omniwheel::NEW_2, 3.5);
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_rotation, lemlib::Omniwheel::NEW_2, 5.5);

lemlib::OdomSensors sensors(&vertical_tracking_wheel,                    // vertical tracking wheel 1, set to null
                            nullptr,                    // vertical tracking wheel 2, set to nullptr as we are using IMEs
                            &horizontal_tracking_wheel, // horizontal tracking wheel 1
                            nullptr,                    // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu                        // inertial sensor
);

// // lateral PID controller
// lemlib::ControllerSettings lateral_controller(2, // proportional gain (kP)
//                                               0, // integral gain (kI)
//                                               3, // derivative gain (kD)
//                                               3, // anti windup
//                                               1, // small error range, in inches
//                                               100, // small error range timeout, in milliseconds
//                                               3, // large error range, in inches
//                                               500, // large error range timeout, in milliseconds
//                                               20 // maximum acceleration (slew)
// );
lemlib::ControllerSettings lateral_controller(4.5,   // proportional gain (kP)
                                              0,   // integral gain (kI)
                                              0,   // derivative gain (kD)
                                              3,   // anti windup
                                              1,   // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              2,   // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20   // maximum acceleration (slew)
);

// angular PID controller
// lemlib::ControllerSettings angular_controller(.5 , // proportional gain (kP)
//                                               0, // integral gain (kI)
//                                               15, // derivative gain (kD)
//                                               3, // anti windup
//                                               1, // small error range, in degrees
//                                               100, // small error range timeout, in milliseconds
//                                               3, // large error range, in degrees
//                                               500, // large error range timeout, in milliseconds
//                                               0 // maximum acceleration (slew)
// );
lemlib::ControllerSettings angular_controller(2,    // proportional gain (kP) //good: 2
                                              0,    // integral gain (kI)
                                              9, // derivative gain (kD) //good: 9
                                              3,    // anti windup
                                              1,    // small error range, in inches
                                              100,  // small error range timeout, in milliseconds
                                              1,    // large error range, in inches
                                              500,  // large error range timeout, in milliseconds
                                              0     // maximum acceleration (slew)
);

lemlib::ExpoDriveCurve throttle_curve(3,    // joystick deadband out of 127
                                      10,   // minimum output where drivetrain will move out of 127
                                      1.019 // expo curve gain
);
lemlib::ExpoDriveCurve steer_curve(3, 10, 1.019); // ali code

// create the chassis
lemlib::Chassis chassis(drivetrain,         // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors,
                        &throttle_curve, // ali code
                        &steer_curve     // odometry sensors      //ali code
);

pros::Controller controller(pros::E_CONTROLLER_MASTER);

pros::adi::Pneumatics claw = pros::adi::Pneumatics('H', true);
pros::adi::Pneumatics roofToggle = pros::adi::Pneumatics('G', false);

// initialize function. Runs on program startup
