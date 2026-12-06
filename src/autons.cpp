#include "main.h"
#include "devices.h"
#include "lift.h"
#include "pros/motors.h"

void test(){
    chassis.setPose(0, 0,0);
    distanceReset(true, true);
    chassis.waitUntilDone();
}
void skills() {
    
    //goes to the goal to place first pin
    chassis.setPose(0,0,0);
    cascade.set_zero_position(0);
    cascade.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    
    toggle.move(-127);
    pros::delay(375);
    toggle.move(0);
    cascade.move_absolute(-420, 127);
    chassis.moveToPoint(25,22,1200, {.maxSpeed = 70});
    chassis.waitUntilDone();
    pros::delay(200);
    cascade.move_absolute(-100, 127);
    pros::delay(300);
    claw.toggle();
    pros::delay(100);
    //1st pin done

    //moving to the first wall pin
    chassis.moveToPoint(11,23,500, {.forwards = false});
    chassis.turnToPoint(32,10,500);
    cascade.move_absolute(100, -127);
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
    chassis.turnToPoint(-6, -3, 700);
    chassis.moveToPoint(-6, -3, 700);
    chassis.swingToHeading(180, lemlib::DriveSide::LEFT, 800);
    chassis.waitUntilDone();
    claw.toggle();
    pros::delay(200);
    chassis.turnToHeading(-90, 700);
    cascade.move_absolute(-1100, 127);
    chassis.moveToPoint(-4, -2, 700, {.forwards = false});
    chassis.turnToPoint(25, 23, 700);
    
    chassis.moveToPoint(25, 23, 1200);
    chassis.waitUntilDone();
    cascade.move_absolute(-600, 127);
    pros::delay(300);
    claw.toggle();
    pros::delay(200);
    chassis.moveToPoint(0, 24, 1000, {.forwards = false});
    chassis.turnToPoint(0, 60, 1000);
    chassis.moveToPoint(0, 60, 2000);

    


    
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

void loaderSide() {
    
    //goes to the goal to place first pin
    chassis.setPose(0,0,0);
    cascade.set_zero_position(0);
    cascade.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    
    toggle.move(-127);
    pros::delay(375);
    toggle.move(0);
    cascade.move_absolute(-420, 127);
    chassis.moveToPoint(25,22,1200, {.maxSpeed = 60});
    chassis.waitUntilDone();
    pros::delay(200);
    cascade.move_absolute(-100, 127);
    pros::delay(300);
    claw.toggle();
    pros::delay(100);
    //1st pin done

    //moving to the first wall pin
    chassis.moveToPoint(11,23,500, {.forwards = false});
    chassis.turnToPoint(32,10,500);
    cascade.move_absolute(100, -127);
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
    chassis.turnToPoint(-6, -3, 700);
    chassis.moveToPoint(-6, -3, 700);
    chassis.swingToHeading(180, lemlib::DriveSide::LEFT, 800);
    chassis.waitUntilDone();
    claw.toggle();
    pros::delay(200);
    chassis.turnToHeading(-90, 700);
    chassis.moveToPoint(-4, -2, 700, {.forwards = false});
    chassis.turnToPoint(-15.1, 6.2, 700);
    cascade.move_absolute(-400, 127);
    chassis.moveToPoint(-15.1, 6.2, 700);
    chassis.waitUntilDone();
    
    pros::delay(300);
    claw.toggle();

    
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
    pros::delay(375);
    toggle.move(0);
    cascade.move_absolute(-420, 127);
    chassis.moveToPoint(-20.7,8.7,1000, {.maxSpeed = 60});
    chassis.waitUntilDone();
    pros::delay(200);
    cascade.move_absolute(0, 127);
    pros::delay(300);
    claw.toggle();
    pros::delay(100);

    //get wall pin
    chassis.moveToPoint(3,8,700, {.forwards = false});
    chassis.turnToPoint(-7,-3,500);
    cascade.move_absolute(0, -119);
    chassis.moveToPoint(-7,-3,800, {.maxSpeed = 70});
    chassis.swingToPoint(-13, -1, lemlib::DriveSide::LEFT, 800, {.forwards = false, .maxSpeed = 70});//swing to pin
    chassis.waitUntilDone();
    claw.toggle();
    pros::delay(200);

    //has pin, going to goal
    cascade.move_absolute(-600, 127);
    chassis.turnToHeading(-90, 650);//after grabbing 2nd pin
    chassis.moveToPoint(0.6, 2, 700, {.forwards = false});
    chassis.turnToPoint(25, 22, 700);
    chassis.moveToPoint(25, 22, 1000); //movetogoal
    chassis.waitUntilDone();
    cascade.move_absolute(-300, 127);
    pros::delay(300);
    claw.toggle();
    pros::delay(300);

    //getting second wall pin
    chassis.moveToPoint(9.5, 21, 700, {.forwards = false});
    cascade.move_absolute(100, -127);
    chassis.turnToPoint(29.5, 9, 600);
    chassis.moveToPoint(29.5, 9, 850, {.maxSpeed = 100});
    //chassis.swingToPoint(38, -2, lemlib::DriveSide::LEFT, 1000);
    chassis.swingToHeading(180, lemlib::DriveSide::RIGHT, 800);
    chassis.waitUntilDone();
    claw.toggle();
    
    pros::delay(300);
    cascade.move_absolute(-600, 127);
    chassis.turnToHeading(90,600);
    chassis.moveToPoint(13.1, 9.52, 700, {.forwards = false});


    chassis.turnToPoint(-14.69, 8, 700);
    chassis.moveToPoint(-14.69, 8, 800, {.maxSpeed = 70});
    chassis.waitUntilDone();
    cascade.move_absolute(-250, 80);
    pros::delay(200);
    claw.toggle();


    // cascade.move_absolute(-600, 127);

    // //scoring
    // chassis.turnToHeading(180, 1000);

   
}
