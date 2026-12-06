#include "main.h"
#include "devices.h"
#include "lift.h"
#include "pros/motors.h"

void test(){
    chassis.setPose(0, 0,0);
    distanceReset(true, true);
    chassis.waitUntilDone();
}

void loaderSide() {
    
    //goes to the goal to place first pin
    chassis.setPose(0,0,0);
    cascade.set_zero_position(0);
    cascade.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    
    toggle.move(-127);
    pros::delay(500);
    toggle.move(0);
    cascade.move_absolute(-420, 127);
    chassis.moveToPoint(25,22,800, {.maxSpeed = 80});
    chassis.waitUntilDone();
    pros::delay(200);
    cascade.move_absolute(-100, 127);
    pros::delay(200);
    claw.toggle();
    pros::delay(100);
    //1st pin done

    //moving to the first wall pin
    chassis.moveToPoint(11,23,500, {.forwards = false});
    chassis.turnToPoint(32,10,500);
    cascade.move_absolute(0, -127);
    chassis.moveToPoint(33,7.7,900, {.maxSpeed = 70});
    chassis.swingToPoint(35, 1, lemlib::DriveSide::RIGHT, 800);//swing to pin
    chassis.waitUntilDone();
    claw.toggle();
    pros::delay(200);
    //distanceReset(false, true);
    pros::delay(100);
    //has the first wall pin, going to goal
    cascade.move_absolute(-500, 127);
    chassis.turnToHeading(90, 700);//after grabbing 2nd pin
    chassis.moveToPoint(18.5, 11, 700, {.forwards = false});
    chassis.turnToPoint(26, 18, 500);
    chassis.moveToPoint(26, 18, 600); //movetogoal
    chassis.waitUntilDone();
    cascade.move_absolute(-300, 127);
    pros::delay(300);
    claw.toggle();
    pros::delay(300);
    chassis.moveToPoint(14.4, 7.7, 700, {.forwards = false});
    //2nd pin done

    

    chassis.turnToPoint(-4.21, 1, 600);
    cascade.move_absolute(0, -127);
    chassis.moveToPoint(-4.21, 1, 1000 ,{.maxSpeed = 70});
    chassis.turnToPoint(-1.6, -2.75, 1000);
    chassis.moveToPoint(-1.6, -2.75, 1000);
    chassis.swingToPoint(-1.6, -2.75, lemlib::DriveSide::LEFT, 800,{.forwards = false, .maxSpeed = 100});
    //chassis.waitUntilDone();
    //claw.toggle();
    //pros::delay(200);
    /*
    chassis.turnToHeading(-90, 700);
    chassis.moveToPoint(0, -5.1, 800, {.forwards = false});
    cascade.move_absolute(-600, 127);
    chassis.turnToPoint(-15.5, 5.5, 600);
    chassis.moveToPoint(-15.5, 5.5, 700);
    chassis.waitUntilDone();
    cascade.move_absolute(-400, 127);
    pros::delay(300);
    claw.toggle();
    */
    /*
    
    //getting 2nd wall pin
    
    chassis.waitUntilDone();
    distanceReset(true, false);
    claw.toggle();
    pros::delay(200);
    chassis.turnToHeading(-90, 1000);

    //going to goal
    chassis.moveToPoint(-11, -4.5, 800);
    cascade.move_absolute(-600, 127);
    chassis.turnToHeading(0, 500);
    chassis.moveToPoint(-25, 9.5, 800);
    chassis.waitUntilDone();
    cascade.move_absolute(-200, 80);
    //pros::delay(200);
    //claw.toggle();

    */


    


}

void farSide(){
    //score first pin
    chassis.setPose(0,0,0);
    cascade.set_zero_position(0);
    cascade.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    toggle.move(-127);
    pros::delay(370);
    toggle.move(0);
    cascade.move_absolute(-420, 127);
    chassis.moveToPoint(-20.7,8.7,1800, {.maxSpeed = 70});
    chassis.waitUntilDone();
    pros::delay(200);
    cascade.move_absolute(-100, 127);
    pros::delay(200);
    claw.toggle();
    pros::delay(100);

    //get wall pin
    chassis.moveToPoint(3,8,1000, {.forwards = false});
    chassis.turnToPoint(-7,-3,1000);
    cascade.move_absolute(0, -119);
    chassis.moveToPoint(-9,-1,1000, {.maxSpeed = 70});
    chassis.swingToPoint(-13, -1, lemlib::DriveSide::LEFT, 800, {.forwards = false, .maxSpeed = 70});//swing to pin
    chassis.waitUntilDone();
    claw.toggle();
    pros::delay(200);

    //has pin, going to goal
    cascade.move_absolute(-600, 127);
    chassis.turnToHeading(-90, 1000);//after grabbing 2nd pin
    chassis.moveToPoint(-6, 1, 1000, {.forwards = false});
    chassis.turnToPoint(25, 24.5, 1000);
    chassis.moveToPoint(25, 24.5, 1000); //movetogoal
    chassis.waitUntilDone();
    cascade.move_absolute(-300, 127);
    pros::delay(300);
    claw.toggle();
    pros::delay(300);

    //getting second wall pin
    chassis.moveToPoint(9.5, 21, 700, {.forwards = false});
    cascade.move_absolute(0, -127);
    chassis.turnToPoint(31, 6, 1000);
    chassis.moveToPoint(31, 6, 1000);
    chassis.swingToPoint(35, -1, lemlib::DriveSide::LEFT, 1200);
    chassis.waitUntilDone();
    claw.toggle();
    // pros::delay(300);
    // cascade.move_absolute(-600, 127);

    // //scoring
    // chassis.turnToHeading(180, 1000);

   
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
    pros::delay(500);
    cascade.move_absolute(-400,127);
    chassis.moveToPoint(-4, -4, 1000, {.forwards = false});
    chassis.moveToPoint(0, -13.5, 1000);
    chassis.turnToHeading(47, 700);
    chassis.moveToPoint(-14, 5, 1000, {.maxSpeed = 50});
}