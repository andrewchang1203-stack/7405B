//#include "main.h"
#include "devices.h"
//#include "lift.h"
//#include "claw.h"
#include "pros/motors.h"
#include "pros/rtos.hpp"

void loader3pin(){
    roofToggle.toggle();
    chassis.setPose(73, 0, 0); 
    
    cascade.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);     
              // heading must be the real field heading (0 = facing far wall)
    distanceReset(BACK, NONE, NONE, NONE);
    pros::delay(100);
    //put preload in goal 
    chassis.moveToPoint(73, 23.9, 700);     // close, far, right, left wall sensors
    cascadeDown.move_absolute(-420, 127);  
    chassis.turnToPoint(99, 31.8, 700);
    chassis.moveToPoint(99, 31.8, 800);   
    chassis.waitUntilDone();
    cascadeDown.move_absolute(-100, 127);
    pros::delay(200);
    claw.toggle();
    roofToggle.toggle();
    pros::delay(200);
    //distanceReset(BACK, NONE, RIGHT, NONE); 
    //1st pin scored going to 2nd
    
    chassis.moveToPoint(86.2, 31.8, 900, {.forwards = false});   
    chassis.turnToPoint(92.3, 45, 700);
    cascadeDown.move_absolute(50, 127);
    chassis.moveToPoint(92.3, 45, 900, {.maxSpeed = 80});
    chassis.moveToPoint(96.3, 48.77, 650);
    chassis.waitUntilDone();
    pros::delay(200);
    claw.toggle();
    pros::delay(200);
    cascadeDown.move_absolute(-600, 127);  
    chassis.turnToPoint(111, 31.7, 600);
    chassis.moveToPoint(111, 31.7, 800);
    chassis.waitUntilDone();
    cascadeDown.move_absolute(-260, 127);  
    pros::delay(250);
    claw.toggle();
    chassis.moveToPoint(106, 45.32, 1000, {.forwards = false});
    cascadeDown.move_absolute(50, 127);  
    chassis.turnToPoint(124.33, 37, 700);
    chassis.moveToPoint(124.33, 37, 900, {.maxSpeed = 80});
    chassis.moveToPoint(129, 33, 700, {.maxSpeed = 50});
    //getting 3rd done
    chassis.waitUntilDone();
    claw.toggle();
    pros::delay(200);
    cascadeDown.move_absolute(-850, 127);  
    chassis.turnToPoint(112, 20, 750);
    chassis.moveToPoint(112, 20, 850);
    chassis.waitUntilDone();
    cascadeDown.move_absolute(-600, 127);  
    pros::delay(200);
    claw.toggle();
    pros::delay(200);
    /**/
}
void test2(){
    roofToggle.toggle();
    chassis.setPose(73, 0, 0); 
    
    cascadeDown.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);     
              // heading must be the real field heading (0 = facing far wall)
    distanceReset(BACK, NONE, NONE, NONE);
    pros::delay(100);
    //put preload in goal 
    chassis.moveToPoint(73, 23.9, 700);     // close, far, right, left wall sensors
    cascadeDown.move_absolute(-420, 127);  
    chassis.turnToPoint(99, 31.8, 700);
    chassis.moveToPoint(99, 31.8, 1000);   
    chassis.waitUntilDone();
    cascadeDown.move_absolute(-100, 127);
    pros::delay(200);
    claw.toggle();
    roofToggle.toggle();
    pros::delay(200);
    //distanceReset(BACK, NONE, RIGHT, NONE); 
    //1st pin scored going to 2nd
    
    chassis.moveToPoint(86.2, 31.8, 900, {.forwards = false});   
    chassis.turnToPoint(93, 45, 700);
    cascadeDown.move_absolute(50, 127);
    chassis.moveToPoint(93, 45, 1000, {.maxSpeed = 80});
    chassis.moveToPoint(96.5, 48.77, 850);
    chassis.waitUntilDone();
    pros::delay(200);
    claw.toggle();
    pros::delay(200);
    cascadeDown.move_absolute(-600, 127);  
    chassis.turnToPoint(111, 31.7, 600);
    chassis.moveToPoint(111, 31.7, 1200);
    chassis.waitUntilDone();
    cascadeDown.move_absolute(-260, 127);  
    pros::delay(250);
    claw.toggle();
    chassis.moveToPoint(106, 45.32, 1000, {.forwards = false});
    cascadeDown.move_absolute(50, 127);  
    chassis.turnToPoint(124.33, 36.2, 700);
    chassis.moveToPoint(124.33, 36.2, 1000, {.maxSpeed = 80});
    chassis.moveToPoint(127.65, 34.4, 1000, {.maxSpeed = 50});
    // pros::delay(300);
    // claw.toggle();
    // pros::delay(200);
    // cascadeDown.move_absolute(-850, 127);  
    // chassis.turnToPoint(114, 16.4, 850);
    // chassis.moveToPoint(114, 16.4, 850);
    // chassis.waitUntilDone();
    // cascadeDown.move_absolute(-600, 127);  
    // pros::delay(200);
    // claw.toggle();
    // pros::delay(200);


    // chassis.moveToPoint(138, 16.64, 1000,  {.forwards = false});


    

    //skills starts ehre
    //ere


    
    


    



    /*
    cascadeDown.move_absolute(0, 127);
    chassis.turnToHeading(45, 700);
    chassis.moveToPoint(94.6, 42.5, 900);
    //chassis.moveToPoint(91.7, 38.8, 900);

/*
    int clawHeading = 0;
    int currHeading = chassis.getPose().theta;

    while(true){
         chassis.turnToHeading(currHeading, 10);
         if(clawdistance.get() < 1500){
                 break;
    }
     currHeading -= 7;
}
    /*
    chassis.moveToPoint(91.2, 44.8, 1000, {.maxSpeed = 70}, true);   
    chassis.moveToPoint(94.5, 48.8, 1000, {.maxSpeed = 30}, true);   
    pros::delay(200);
    claw.toggle();
    /*
    pros::delay(200);
    cascadeDown.move_absolute(-650, 127);  
    chassis.turnToPoint(108.5, 34.3, 1000, {.maxSpeed = 70});   
    chassis.moveToPoint(108.5, 34.3, 1000, {.maxSpeed = 70});   
    chassis.waitUntilDone();
    cascadeDown.move_absolute(-360, 127);
    pros::delay(200);
    claw.toggle();
    pros::delay(200);
    //2nd pin scored
    /**/



}
void test(){
     //score first pin
    //roofToggle.toggle();
    chassis.setPose(0,0,0);
    cascadeDown.set_zero_position(0);
    cascadeDown.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    toggle.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    // toggle.move(-127);
    // pros::delay(375);
    // toggle.move(0);
    
    
    // chassis.moveToPoint(0, 6.5, 700);
    cascadeDown.move_absolute(-420, 127);
    // pros::delay(50);
    // // chassis.turnToPoint(-16,6.5,600);
    // chassis.moveToPoint(-16,6.5,800); //dont increase minspeed
    // chassis.waitUntilDone();
    //roofToggle.toggle();

    
   // pros::delay(500);
    cascadeDown.move_absolute(-100, -127);
    // pros::delay(350);
    // claw.toggle();
    // pros::delay(100);

    

    // //get wall pin
    // chassis.moveToPoint(0,8,700, {.forwards = false});
    cascadeDown.move_absolute(0,127);
   // chassis.turnToPoint(-9,-3,400);
    cascadeDown.move_absolute(0, -127);
    // chassis.moveToPoint(-9,-3,800, {.maxSpeed = 70});
    // chassis.swingToPoint(-13, -1, lemlib::DriveSide::LEFT, 675, {.forwards = false, .maxSpeed = 70});//swing to pin
    // chassis.waitUntilDone();
    // claw.toggle();
    // pros::delay(200);
    

    //has pin, going to goal
    cascadeDown.move_absolute(-650, 127);
    // chassis.turnToHeading(-115, 700);//after grabbing 2nd pin
    // chassis.moveToPoint(0, 4, 700, {.forwards = false});
    // chassis.turnToHeading(-270, 700);//after grabbing 2nd pin
    // chassis.moveToPoint(23, 21, 700, {.minSpeed = 10}); //movetogoal
    // chassis.waitUntilDone();
    cascadeDown.move_absolute(-250, 80);
    pros::delay(500);
    claw.toggle();
    pros::delay(100);

    //getting second wall pin
    chassis.moveToPoint(10.2, 19.3, 500, {.forwards = false});
    cascadeDown.move_absolute(0, -127);
    //chassis.turnToHeading(-230, 700);
    chassis.turnToPoint(29, 6, 500);
    chassis.moveToPoint(30, 6, 800, {.maxSpeed = 70});
    chassis.swingToHeading(-180, lemlib::DriveSide::RIGHT, 800);
    chassis.waitUntilDone();
    claw.toggle();
    // chassis.turnToPoint(34.5, -1, 700);
    // chassis.turnToPoint(28, 4, 600, {.minSpeed = 50});
    // chassis.turnToHeading(-180, 500);
    // claw.toggle();
    // chassis.moveToPoint(28.5, 9, 850, {.maxSpeed = 100});
    // //chassis.swingToPoint(38, -2, lemlib::DriveSide::LEFT, 1000);
    // chassis.swingToHeading(195, lemlib::DriveSide::RIGHT, 890);
    // chassis.waitUntilDone();
    // claw.toggle();
    // //Has pin going to goal
    // pros::delay(300);
    // cascadeDown.move_absolute(-600, 127);
    //Backed out
    chassis.turnToHeading(90,600);
    chassis.moveToPoint(13.1, 9.52, 700, {.forwards = false});
    cascadeDown.move_absolute(-420, 127);
    chassis.turnToPoint(-14.69, 7.4, 600);
    chassis.moveToPoint(-2.8, 3, 300, {.minSpeed = 50});
    chassis.moveToPoint(-14.69, 6.4, 800, {.maxSpeed = 70});
    chassis.waitUntilDone();
    cascadeDown.move_absolute(-250, 80);
    pros::delay(200);
    claw.toggle();

    // chassis.moveToPoint(3,8,700, {.forwards = false});
    // cascadeDown.move_absolute(0, 127);
    // chassis.turnToHeading(327, 300);
    // chassis.moveToPoint(-21.67, 29.9, 1500, {.maxSpeed = 40});
    // chassis.waitUntilDone();
    // claw.toggle();
    // cascadeDown.move_absolute(-100, 127);

    // // //scoring
    // // chassis.turnToHeading(180, 1000);
}
void skills() {
    
    //goes to the goal to place first pin
    chassis.setPose(0,0,0);
    cascadeDown.set_zero_position(0);
    cascadeDown.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    
    toggle.move(-127);
    pros::delay(375);
    toggle.move(0);
    cascadeDown.move_absolute(-420, 127);
    chassis.moveToPoint(25,22,1200, {.maxSpeed = 70});
    chassis.waitUntilDone();
    pros::delay(200);
    cascadeDown.move_absolute(-100, 127);
    pros::delay(300);
    claw.toggle();
    pros::delay(100);
    //1st pin done

    //moving to the first wall pin
    chassis.moveToPoint(11,23,500, {.forwards = false});
    chassis.turnToPoint(32,10,500);
    cascadeDown.move_absolute(100, -127);
    chassis.moveToPoint(33,7.7,900, {.maxSpeed = 70});
    chassis.swingToPoint(35, 1, lemlib::DriveSide::RIGHT, 800);//swing to pin
    chassis.waitUntilDone();
    claw.toggle();
    pros::delay(200);
    pros::delay(100);
    //has the first wall pin, going to goal
    cascadeDown.move_absolute(-500, 127);
    chassis.turnToHeading(90, 700);//after grabbing 2nd pin
    chassis.moveToPoint(18.5, 11, 700, {.forwards = false});
    chassis.turnToPoint(26, 18, 500);
    chassis.moveToPoint(26, 18, 600); //movetogoal
    chassis.waitUntilDone();
    cascadeDown.move_absolute(-300, 127);
    pros::delay(300);
    claw.toggle();
    pros::delay(300);
    chassis.moveToPoint(14.4, 7.7, 700, {.forwards = false});
    //2nd pin done

    

    chassis.turnToPoint(-4.21, 1, 600);
    cascadeDown.move_absolute(0, -127);
    chassis.moveToPoint(-4.21, 1, 1000 ,{.maxSpeed = 70});
    chassis.turnToPoint(-6, -3, 700);
    chassis.moveToPoint(-6, -3, 700);
    chassis.swingToHeading(180, lemlib::DriveSide::LEFT, 800);
    chassis.waitUntilDone();
    claw.toggle();
    pros::delay(200);
    chassis.turnToHeading(-90, 700);
    cascadeDown.move_absolute(-1100, 127);
    chassis.moveToPoint(-4, -2, 700, {.forwards = false});
    chassis.turnToPoint(25, 23, 700);
    
    chassis.moveToPoint(25, 23, 1200);
    chassis.waitUntilDone();
    cascadeDown.move_absolute(-600, 127);
    pros::delay(300);
    claw.toggle();
    pros::delay(200);
    chassis.moveToPoint(0, 24, 1000, {.forwards = false});
    chassis.turnToPoint(0, 60, 1000);
    chassis.moveToPoint(0, 60, 2000);

    


    
    /*
    chassis.turnToHeading(-90, 700);
    chassis.moveToPoint(0, -5.1, 800, {.forwards = false});
    cascadeDown.move_absolute(-600, 127);
    chassis.turnToPoint(-15.5, 5.5, 600);
    chassis.moveToPoint(-15.5, 5.5, 700);
    chassis.waitUntilDone();
    cascadeDown.move_absolute(-400, 127);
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
    cascadeDown.move_absolute(-600, 127);
    chassis.turnToHeading(0, 500);
    chassis.moveToPoint(-25, 9.5, 800);
    chassis.waitUntilDone();
    cascadeDown.move_absolute(-200, 80);
    //pros::delay(200);
    //claw.toggle();

    */


    


}

void loaderSide() {
    
    //goes to the goal to place first pin
    chassis.setPose(0,0,0);
    cascadeDown.set_zero_position(0);
    cascadeDown.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    
    toggle.move(-127);
    pros::delay(2000);
    toggle.move(0);
    cascadeDown.move_absolute(-420, 127);
    chassis.moveToPoint(25,22,1200, {.maxSpeed = 60});
    chassis.waitUntilDone();
    pros::delay(200);
    cascadeDown.move_absolute(-100, 127);
    pros::delay(300);
    claw.toggle();
    pros::delay(100);
    //1st pin done

    //moving to the first wall pin
    chassis.moveToPoint(11,23,500, {.forwards = false});
    chassis.turnToPoint(32,10,500);
    cascadeDown.move_absolute(100, -127);
    chassis.moveToPoint(33,7.7,900, {.maxSpeed = 70});
    chassis.swingToPoint(35, 1, lemlib::DriveSide::RIGHT, 800);//swing to pin
    chassis.waitUntilDone();
    claw.toggle();
    pros::delay(200);
    pros::delay(100);
    //has the first wall pin, going to goal
    cascadeDown.move_absolute(-500, 127);
    chassis.turnToHeading(90, 700);//after grabbing 2nd pin
    chassis.moveToPoint(18.5, 11, 700, {.forwards = false});
    chassis.turnToPoint(26, 18, 500);
    chassis.moveToPoint(26, 18, 600); //movetogoal
    chassis.waitUntilDone();
    cascadeDown.move_absolute(-300, 127);
    pros::delay(300);
    claw.toggle();
    pros::delay(300);
    chassis.moveToPoint(14.4, 7.7, 700, {.forwards = false});
    //2nd pin done

    

    chassis.turnToPoint(-4.21, 1, 600);
    cascadeDown.move_absolute(0, -127);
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
    cascadeDown.move_absolute(-400, 127);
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
    roofToggle.toggle();
    chassis.setPose(0,0,0);
    cascadeDown.set_zero_position(0);
    cascadeDown.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    toggle.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    // toggle.move(-110);
    pros::delay(200);   //was 700
    // toggle.move(0);
    
    
    // chassis.moveToPoint(0, 6.5, 700);
    cascadeDown.move_absolute(-420, 127);
    pros::delay(50);
    // chassis.turnToPoint(-16,6.5,600);
    chassis.moveToPoint(0,19,750); //dont increase minspeed
    chassis.turnToPoint(-10,10,600);
    chassis.moveToPoint(-10.5,10,700); //dont increase minspeed
    chassis.waitUntilDone();
    roofToggle.toggle();

    
    cascadeDown.move_absolute(-100, -127);
    pros::delay(350);
    claw.toggle();
    pros::delay(100);

    

    //get wall pin
    chassis.moveToPoint(0,8,700, {.forwards = false});
    cascadeDown.move_absolute(0,127);
    chassis.turnToPoint(-9,-3,400);
    cascadeDown.move_absolute(0, -127);
    chassis.moveToPoint(-9,-3,800, {.maxSpeed = 70});
    chassis.swingToPoint(-13, -1, lemlib::DriveSide::LEFT, 670, {.forwards = false, .maxSpeed = 70});//swing to pin
    chassis.waitUntilDone();
    claw.toggle();
    pros::delay(200);
    

    //has pin, going to goal
    cascadeDown.move_absolute(-650, 127);
    chassis.turnToHeading(-115, 700);//after grabbing 2nd pin
    chassis.moveToPoint(0, 4, 700, {.forwards = false});
    chassis.turnToHeading(-275, 700);//after grabbing 2nd pin
    chassis.moveToPoint(25.5, 22.5, 750, {.minSpeed = 10}); //movetogoal
    chassis.waitUntilDone();
    cascadeDown.move_absolute(-250, 80);
    pros::delay(400);
    claw.toggle();
    pros::delay(100);

    //getting second wall pin
    chassis.moveToPoint(7.2, 19.3, 500, {.forwards = false});
    cascadeDown.move_absolute(0, -127);
    //chassis.turnToHeading(-230, 700);
    chassis.turnToPoint(31.5, 5.5, 500);
    chassis.moveToPoint(31.5, 5.5, 800, {.maxSpeed = 70});
    chassis.swingToHeading(-175, lemlib::DriveSide::RIGHT, 800);
    chassis.waitUntilDone();
    claw.toggle();
    // chassis.turnToPoint(34.5, -1, 700);
    // chassis.turnToPoint(28, 4, 600, {.minSpeed = 50});
    // chassis.turnToHeading(-180, 500);
    // claw.toggle();
    // chassis.moveToPoint(28.5, 9, 850, {.maxSpeed = 100});
    // //chassis.swingToPoint(38, -2, lemlib::DriveSide::LEFT, 1000);
    // chassis.swingToHeading(195, lemlib::DriveSide::RIGHT, 890);
    // chassis.waitUntilDone();
    // claw.toggle();
    // //Has pin going to goal
    // pros::delay(300);
    // cascade.move_absolute(-600, 127);
    //Backed out
    pros::delay(200);
    chassis.turnToHeading(95,600);
    chassis.moveToPoint(13.1, 9.9, 700, {.forwards = false});
    cascadeDown.move_absolute(-500, 127);
    chassis.turnToPoint(-14.69, 7.4, 600);
    chassis.moveToPoint(-2.8, 3, 300, {.minSpeed = 90});
    chassis.moveToPoint(-16.69, 7, 750, {.maxSpeed = 90});
    chassis.waitUntilDone();
    cascadeDown.move_absolute(-250, 80);
    pros::delay(200);
    claw.toggle();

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
