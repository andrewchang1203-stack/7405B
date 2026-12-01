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

pros::MotorGroup cascade{ 5, -6};
pros::Motor toggle{10};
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

pros::Distance forward_distance_sensor(16);
pros::Distance backward_distance_sensor(17);
pros::Distance right_distance_sensor(15);
pros::Distance left_distance_sensor(14);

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

pros::adi::Pneumatics claw = pros::adi::Pneumatics('H', false);

// initialize function. Runs on program startup

// ---------------------------------------------------------------------------
// Distance reset
// ---------------------------------------------------------------------------
// Uses the distance sensors to re-measure how far the robot is from the field
// walls and overwrites the odom X/Y (heading is left alone, the IMU is better).
//
// Field frame: inches, (0, 0) is the middle of the STARTING-side wall.
// +Y points from the starting wall across the field, +X is to the right when
// facing +Y. Heading is degrees clockwise from +Y (LemLib convention).
//   starting wall: y = 0             far wall:  y = FIELD_WIDTH
//   left wall:     x = -FIELD_WIDTH/2 right wall: x = +FIELD_WIDTH/2

struct ResetSensor {
    pros::Distance* sensor;
    float forwardOffset; // inches from tracking center to sensor FACE, + = in front
    float rightOffset;   // inches from tracking center to sensor FACE, + = right
    float facing;        // degrees clockwise from robot front: 0 fwd, 90 right, 180 back, 270 left
};

// Offsets from the measurements at the top of this file (cm -> in).
static const ResetSensor RESET_SENSORS[] = {
    {&forward_distance_sensor,   0.0f,                    0.0f,                   0.0f},   // forward: none
    {&backward_distance_sensor, -4.0f / 2.54f,            0.0f,                   180.0f}, // backward: 4cm
    {&right_distance_sensor,     0.0f,                    (29.0f - 17.5f) / 2.54f, 90.0f},  // right: 29-17.5cm
    {&left_distance_sensor,      0.0f,                   -11.5f / 2.54f,          270.0f}, // left: 11.5cm
};

constexpr float FIELD_WIDTH = 140.4f;          // VEX V5RC field, inside wall-to-wall (in)
constexpr float RESET_ANGLE_TOLERANCE = 15.0f; // deg. Sensor must point within this of straight at a wall
constexpr float RESET_MAX_RANGE = 60.0f;       // in. Ignore readings farther than this (less accurate)
constexpr int RESET_MIN_CONFIDENCE = 30;       // 0-63, only checked for readings > 200mm

void distanceReset(bool resetX, bool resetY) {
    const lemlib::Pose pose = chassis.getPose();
    const float h = pose.theta * M_PI / 180.0f;

    // robot's forward and right unit vectors in field coords
    const float fx = std::sin(h), fy = std::cos(h);
    const float rx = std::cos(h), ry = -std::sin(h);

    float sumX = 0, sumY = 0;
    int countX = 0, countY = 0;

    for (const ResetSensor& s : RESET_SENSORS) {
        const int mm = s.sensor->get_distance();
        if (mm <= 0) continue;
        if (mm > 200 && s.sensor->get_confidence() < RESET_MIN_CONFIDENCE) continue;
        const float reading = mm / 25.4f;
        if (reading > RESET_MAX_RANGE) continue;

        // direction the beam points on the field, snapped to the nearest wall
        float beam = std::fmod(pose.theta + s.facing, 360.0f);
        if (beam < 0) beam += 360.0f;
        const int wall = static_cast<int>(std::round(beam / 90.0f)) % 4; // 0:far 1:right 2:starting 3:left
        float err = beam - wall * 90.0f;
        if (err > 180.0f) err -= 360.0f;
        if (std::fabs(err) > RESET_ANGLE_TOLERANCE) continue;

        // perpendicular distance from the sensor face to the wall
        const float perp = reading * std::cos(err * M_PI / 180.0f);

        // where the sensor face sits relative to the tracking center, in field coords
        const float ox = s.forwardOffset * fx + s.rightOffset * rx;
        const float oy = s.forwardOffset * fy + s.rightOffset * ry;

        switch (wall) {
            case 0: sumY += FIELD_WIDTH - perp - oy;        countY++; break; // far wall
            case 1: sumX += FIELD_WIDTH / 2 - perp - ox;    countX++; break; // right wall
            case 2: sumY += perp - oy;                      countY++; break; // starting wall
            case 3: sumX += -FIELD_WIDTH / 2 + perp - ox;   countX++; break; // left wall
        }
    }

    chassis.setPose((resetX && countX > 0) ? sumX / countX : pose.x,
                    (resetY && countY > 0) ? sumY / countY : pose.y,
                    pose.theta);
}
