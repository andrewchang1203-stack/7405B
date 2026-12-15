//#include "main.h"
#include "devices.h"
//#include "lift.h"
#include "claw.h"
#include "pros/motors.h"
#include "pros/rtos.hpp"

void test2(){
    chassis.setPose(0, 0, 0);  
    cascade.move_absolute(-420, 127);  
    cascade.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);                // heading must be the real field heading (0 = facing far wall)
    distanceReset(BACK, NONE, RIGHT, NONE); 
    chassis.moveToPoint(73, 23.9, 700);     // close, far, right, left wall sensors
    chassis.turnToPoint(99, 31.8, 700);
    chassis.moveToPoint(99, 31.8, 1000);   
    chassis.waitUntilDone();
    cascade.move_absolute(-100, 127);
    pros::delay(200);
    claw.toggle();
    pros::delay(200);
    //distanceReset(BACK, NONE, RIGHT, NONE); 
    //1st pin scored going to 2nd
    
    chassis.moveToPoint(86.2, 31.8, 900, {.forwards = false});   
    cascade.move_absolute(0, 127);
    while(true){
        chassis.turnToHeading(0, 1000, {.maxSpeed = 30});
        if(clawdistance.get() < 35){
            break;
        }
    }
    /*
    chassis.moveToPoint(91.2, 44.8, 1000, {.maxSpeed = 70}, true);   
    chassis.moveToPoint(94.5, 48.8, 1000, {.maxSpeed = 30}, true);   
    pros::delay(200);
    claw.toggle();
    /*
    pros::delay(200);
    cascade.move_absolute(-650, 127);  
    chassis.turnToPoint(108.5, 34.3, 1000, {.maxSpeed = 70});   
    chassis.moveToPoint(108.5, 34.3, 1000, {.maxSpeed = 70});   
    chassis.waitUntilDone();
    cascade.move_absolute(-360, 127);
    pros::delay(200);
    claw.toggle();
    pros::delay(200);
    //2nd pin scored
    /**/



}
void test(){
    //score first pin
    
    //chassis.setPose(0,0,0);
    cascade.set_zero_position(0);
    cascade.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    //toggle.move(-127);
    // pros::delay(375);
    // toggle.move(0);
    cascade.move_absolute(-420, 127);
    chassis.moveToPoint(-22,8.7,1500, {.maxSpeed = 60});
    chassis.waitUntilDone();
    pros::delay(500);
    cascade.move_absolute(-100, 127);
    pros::delay(350);
    claw.toggle();
    pros::delay(100);

    //get wall pin
    chassis.moveToPoint(-1,8,700, {.forwards = false});
    chassis.turnToPoint(-8,-3,400);
    cascade.move_absolute(0, -119);
    chassis.moveToPoint(-8,-3,800, {.maxSpeed = 70});
    chassis.swingToPoint(-13, -1, lemlib::DriveSide::LEFT, 675, {.forwards = false, .maxSpeed = 70});//swing to pin
    chassis.waitUntilDone();
    claw.toggle();
    pros::delay(200);

    // //has pin, going to goal
     cascade.move_absolute(-600, 127);
     chassis.turnToHeading(60, 1000);//after grabbing 2nd pin
    // chassis.moveToPoint(0.6, 2, 700, {.forwards = false});
    // chassis.turnToPoint(25, 22, 600);
    
    // chassis.moveToPoint(14, 19, 700, {.minSpeed = 70}); //movetogoal
    // chassis.moveToPoint(25, 22, 300, {.maxSpeed = 70});
    // chassis.waitUntilDone();
    // cascade.move_absolute(-300, 127);
    // pros::delay(300);
    // claw.toggle();
    // pros::delay(290);
    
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
    
    //chassis.setPose(0,0,0);
    cascade.set_zero_position(0);
    cascade.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    //toggle.move(-127);
    // pros::delay(375);
    // toggle.move(0);
    cascade.move_absolute(-420, 127);
    chassis.moveToPoint(-13.3,6.5,800, {.minSpeed = 70}); //dont increase minspeed
    chassis.waitUntilDone();
    
    pros::delay(500);
    cascade.move_absolute(-100, 127);
    pros::delay(350);
    claw.toggle();
    pros::delay(100);

    

    //get wall pin
    chassis.moveToPoint(0,8,700, {.forwards = false});
    chassis.turnToPoint(-9,-3,400, {.minSpeed = 50});
    cascade.move_absolute(0, -119);
    chassis.moveToPoint(-9,-3,800, {.maxSpeed = 70});
    chassis.swingToPoint(-13, -1, lemlib::DriveSide::LEFT, 675, {.forwards = false, .maxSpeed = 70});//swing to pin
    chassis.waitUntilDone();
    claw.toggle();
    pros::delay(200);
    

    //has pin, going to goal
    cascade.move_absolute(-650, 127);
    chassis.turnToHeading(-115, 700);//after grabbing 2nd pin
    chassis.moveToPoint(0, 4, 700, {.forwards = false});
    chassis.turnToHeading(-270, 700);//after grabbing 2nd pin
    chassis.moveToPoint(23, 21, 700, {.minSpeed = 10}); //movetogoal
    chassis.waitUntilDone();
    pros::delay(500);
    claw.toggle();
    pros::delay(100);

    //getting second wall pin
    chassis.moveToPoint(10, 19, 500, {.forwards = false});
    cascade.move_absolute(0, -127);
    chassis.turnToHeading(-230, 700);
    chassis.moveToPoint(29.5, 7.65, 500);
    chassis.turnToPoint(35, 2.4, 700);
    //chassis.turnToPoint(28, 4, 600, {.minSpeed = 50});
    chassis.turnToHeading(-180, 500);
    //claw.toggle();
    // chassis.moveToPoint(28.5, 9, 850, {.maxSpeed = 100});
    // //chassis.swingToPoint(38, -2, lemlib::DriveSide::LEFT, 1000);
    // chassis.swingToHeading(195, lemlib::DriveSide::RIGHT, 890);
    // chassis.waitUntilDone();
    // claw.toggle();
    // //Has pin going to goal
    // pros::delay(300);
    // cascade.move_absolute(-600, 127);
    // //Backed out
    // chassis.turnToHeading(90,600);
    // chassis.moveToPoint(13.1, 9.52, 700, {.forwards = false});
    // chassis.turnToPoint(-14.69, 7.4, 600);
    // chassis.moveToPoint(-2.8, 3, 300, {.minSpeed = 50});
    // chassis.moveToPoint(-14.69, 7.4, 800, {.maxSpeed = 70});
    // chassis.waitUntilDone();
    // cascade.move_absolute(-250, 80);
    // pros::delay(200);
    // claw.toggle();

    // chassis.moveToPoint(3,8,700, {.forwards = false});
    // cascade.move_absolute(0, 127);
    // chassis.turnToHeading(327, 300);
    // chassis.moveToPoint(-21.67, 29.9, 1500, {.maxSpeed = 40});
    // chassis.waitUntilDone();
    // claw.toggle();
    // cascade.move_absolute(-100, 127);

    // // //scoring
    // // chassis.turnToHeading(180, 1000);

   
}
