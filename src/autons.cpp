#include "main.h"
#include "devices.h"
#include "lift.h"

void test(){
    chassis.setPose(0, 0,0);
    chassis.swingToPoint(5, 20, lemlib::DriveSide::RIGHT, 1000);
    chassis.waitUntilDone();
}

void loaderSide() {
    chassis.setPose(0,0,0);
    cascade.set_zero_position(0);
    //toggle.move(127);
    //chassis.waitUntilDone();
    cascade.move_absolute(-200, 127);
    //pros::delay(300);
    //chassis.swingToPoint(13.62, 30.3, lemlib::DriveSide::RIGHT, 1000);
    //chassis.moveToPoint(6.5,15,700, {.earlyExitRange = 3});
    //chassis.moveToPoint(0,16,1000);
    //chassis.turnToHeading(90,1000);
    chassis.moveToPoint(25,23,1000, {.maxSpeed = 70});
    chassis.waitUntilDone();
    pros::delay(500);
    claw.toggle();
    pros::delay(1000);
    chassis.moveToPoint(11,23,1000, {.forwards = false});
    chassis.turnToPoint(32,10,1000);
    cascade.move_absolute(0, -127);
    chassis.moveToPoint(33,7.7,1000, {.maxSpeed = 70});
    chassis.swingToPoint(35, 1, lemlib::DriveSide::RIGHT, 1000);
    chassis.waitUntilDone();
    claw.toggle();
    chassis.turnToHeading(0, 1000);
    cascade.move_absolute(-300, 127);
    chassis.moveToPoint(26.23, 7.44, 1000);
    chassis.waitUntilDone();
    pros::delay(500);
    claw.toggle();
    pros::delay(500);
    // chassis.moveToPoint(26.23, 3, 1000, {.forwards = false});
    //cascade.move_absolute(400, 127);
    

}

void far2(){
    chassis.setPose(0, 0, 0);
    cascade.move_absolute(1320, 127);
    pros::delay(200);
    chassis.moveToPoint(0, -10, 500, {.forwards = false});
    chassis.waitUntilDone();
    chassis.moveToPoint(0, 10, 700, {.maxSpeed = 45});
    pros::delay(500);
    chassis.moveToPoint(0, -7, 500, {.forwards = false});
    chassis.waitUntilDone();
    chassis.moveToPoint(0, 10, 700, {.maxSpeed = 45});
    pros::delay(500);
    //flip toggle
    chassis.moveToPoint(0, -12.7, 700, {.forwards = false});
    chassis.turnToHeading(-96, 1000);
    chassis.moveToPoint(10, -12.7, 500, {.forwards = false, .maxSpeed = 45});
    chassis.moveToPoint(20, -12.7, 1000, {.forwards = false, .maxSpeed = 40});
    //move to goal
    chassis.waitUntilDone();
    cascade.move_absolute(400, 127);
    pros::delay(500);
    claw.toggle();
    pros::delay(600);
    //place pin
    chassis.moveToPoint(9, -13, 800);
    chassis.turnToHeading(-27.5   ,700); 
    chassis.moveToPoint(21.7, -29.5, 1000, {.forwards = false, .maxSpeed = 45});  //22.4 -28
    chassis.waitUntilDone();
    pros::delay(200);
    claw.toggle();
    pros::delay(200);
    //get second pin
    cascade.move_absolute(2520, 127);
    chassis.turnToPoint(21.5, -12.7, 1000, {.forwards = false});
    chassis.moveToPoint(21.5, -12.7, 1000, {.forwards = false, .maxSpeed = 50});
    chassis.waitUntilDone();
    cascade.move_absolute(400, 127);
    pros::delay(500);
    claw.toggle();
    //to goal second time
    //chassis.moveToPoint(-6, -13.5, 1000);

}   

void close() {
    // chassis.setPose(0, 0, 0);
    // cascade.move_absolute(1320, 127);
    // pros::delay(200);
    // chassis.moveToPoint(0, -10, 500, {.forwards = false});
    // chassis.waitUntilDone();
    // chassis.moveToPoint(0, 10, 1000, {.maxSpeed = 50});
    // pros::delay(500);
    // chassis.moveToPoint(0, -7, 500, {.forwards = false});
    // chassis.waitUntilDone();
    // chassis.moveToPoint(0, 10, 1000, {.maxSpeed = 50});
    // pros::delay(500);
    // chassis.moveToPoint(0, -12.7, 1000, {.forwards = false});
    // chassis.turnToHeading(95, 1000);
    // chassis.moveToPoint(-20, -12.7, 1500, {.forwards = false});
    // chassis.waitUntilDone();
    // cascade.move_absolute(350, 127);
    // pros::delay(200);
    // claw.toggle();

    chassis.setPose(0, 0, 0);
    cascade.move_absolute(1320, 127);
    pros::delay(200);
    chassis.moveToPoint(0, -10, 500, {.forwards = false});
    chassis.waitUntilDone();
    chassis.moveToPoint(0, 10, 1000, {.maxSpeed = 45});
    pros::delay(500);
    chassis.moveToPoint(0, -7, 500, {.forwards = false});
    chassis.waitUntilDone();
    chassis.moveToPoint(0, 10, 1000, {.maxSpeed = 45});
    pros::delay(500);
    //flip toggle
    chassis.moveToPoint(0, -12.7, 1000, {.forwards = false});
    chassis.turnToHeading(95, 1000);
    chassis.moveToPoint(-20, -13.5, 2000, {.forwards = false, .maxSpeed = 55});
    chassis.waitUntilDone();
    cascade.move_absolute(400, 127);
    pros::delay(200);
    claw.toggle();
    pros::delay(600);
    chassis.moveToPoint(0, -13.5, 1000);
    
}