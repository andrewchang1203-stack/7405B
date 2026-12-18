#pragma once

#include "main.h"
#include "pros/adi.hpp"
#include "pros/misc.hpp"
#include "lift.h"


// motors
extern pros::MotorGroup left_motor_group;
extern pros::MotorGroup right_motor_group;
extern pros::MotorGroup cascade;
extern pros::MotorGroup cascadeDown;
extern pros::Motor toggle;
//extern Lift lift;

// sensors
extern pros::Imu imu;
extern pros::Rotation horizontal_rotation;
extern lemlib::TrackingWheel horizontal_tracking_wheel;
extern pros::Rotation vertical_rotation;
extern lemlib::TrackingWheel vertical_tracking_wheel;
extern lemlib::OdomSensors sensors;
extern pros::Distance forward_distance_sensor;
extern pros::Distance backward_distance_sensor;
extern pros::Distance right_distance_sensor;
extern pros::Distance left_distance_sensor;
extern pros::Distance clawdistance;
// Distance reset (defined in main.cpp). Pass which sensor reads each wall, NONE to skip.
enum Sensor { NONE = -1, FRONT, RIGHT, BACK, LEFT };
void distanceReset(Sensor close, Sensor far, Sensor right, Sensor left);
// lemlib config
extern lemlib::Drivetrain drivetrain;
extern lemlib::ControllerSettings lateral_controller;
extern lemlib::ControllerSettings angular_controller;
extern lemlib::ExpoDriveCurve throttle_curve;
extern lemlib::ExpoDriveCurve steer_curve;
extern lemlib::Chassis chassis;

// controller and pneumatics
extern pros::Controller controller;
extern pros::adi::Pneumatics claw;
extern pros::adi::Pneumatics roofToggle;