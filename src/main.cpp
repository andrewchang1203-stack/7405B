#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "devices.h"
#include "autons.h"
#include "claw.h"

/**
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */
// bool readyToClamp = true; // moved to claw.cpp
void on_center_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
}
void distance_offset(){
	pros::lcd::print(0, "forward: %.2f", forward_distance_sensor.get());
	pros::lcd::print(1, "backward: %.2f", backward_distance_sensor.get());
	pros::lcd::print(2, "right: %.2f", right_distance_sensor.get());
	pros::lcd::print(3, "left: %.2f", left_distance_sensor.get());
}
/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
// void initialize() {
// 	pros::lcd::initialize();
// 	pros::lcd::set_text(1, "Hello PROS User!");

// 	pros::lcd::register_btn1_cb(on_center_button);
// }

void initialize() {
    pros::lcd::initialize();

    cascade.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);

    pros::lcd::print(0, "Calibrating...");

    chassis.calibrate();
    clawInit(); // zero cascade encoder (lift must be DOWN at boot)
	//lift.start();
	pros::delay(1000);//delay for thought
    chassis.setPose(0, 0, 0);
	
    pros::lcd::print(0, "Calibration done");

    pros::Task screen_task([] {
        while (true) {
            lemlib::Pose pose = chassis.getPose();

            pros::lcd::print(0, "X: %.2f", pose.x);
            pros::lcd::print(1, "Y: %.2f", pose.y);
            pros::lcd::print(2, "H: %.2f", pose.theta);

            pros::delay(50);
        }
    });
}



/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {
	//skills();
	farSide();
	//loaderSide();
	//test();
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */

	
	
	
	


void opcontrol() {
	// bool done = true; // replaced by clawLiftActive()
	pros::Controller master(pros::E_CONTROLLER_MASTER);
	left_motor_group.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
	right_motor_group.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
	cascade.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
	pros::MotorGroup left_mg({10, 16});    // Creates a motor group with forwards ports 1 & 3 and reversed port 2
	pros::MotorGroup right_mg({7, 19});  // Creates a motor group with forwards port 5 and reversed ports 4 & 6
	
	bool wasR2 = false; // so toggle only stops port 10 once on release, not every loop (port 10 is also in cascade)
	while (true) {
		int dir = master.get_analog(ANALOG_LEFT_Y);    // Gets amount forward/backward from left joystick
		int turn = master.get_analog(ANALOG_RIGHT_X);  // Gets the turn left/right from right joystick
		left_motor_group.move(dir + turn);
		right_motor_group.move(dir - turn);
		
		// pros::lcd::print(0, "%d %d %d", (pros::lcd::read_buttons() & LCD_BTN_LEFT) >> 2,
		//                  (pros::lcd::read_buttons() & LCD_BTN_CENTER) >> 1,
		//                  (pros::lcd::read_buttons() & LCD_BTN_RIGHT) >> 0);  // Prints status of the emulated screen LCDs

		// Arcade control scheme
		if (controller.get_digital(DIGITAL_L2)) {
			clawCancelLift(); // driver takes the cascade back from autoclamp
			cascade.move(127);
			//toggle.move(127);
			//lift.setTarget(0);
		}
		else if (controller.get_digital(DIGITAL_L1)) {
			clawCancelLift(); // driver takes the cascade back from autoclamp
			cascade.move(-127);
			//toggle.move(-127);
			//left_motor_group.move_voltage(50);
		}
		// else if(done) {
		else if (!clawLiftActive()) {
			cascade.move(0); 
		}
		// if (controller.get_digital_new_press(DIGITAL_R1)) {
		// 	claw.toggle();		
		// 	
		// }
		// if(clawdistance.get()>500){
		// 	readyToClamp = true;
		// }
		// 
		// if ((clawdistance.get() < 60 + (240/127)/0.01*(exp(0.01*dir)-1))&&readyToClamp==true) {
		// 	claw.toggle();
		// 	
		// 	readyToClamp = false;
		// 	cascade.move_absolute(-600, 127);
		// 	done = false;
		// }

		// claw (see claw.h)
		if (controller.get_digital_new_press(DIGITAL_R1)) {
			clawToggle();
		}
		if (controller.get_digital_new_press(DIGITAL_A)) {
			autoClampToggle();
			controller.rumble(autoClampEnabled() ? "." : "-"); // short = on, long = off
		}
		// autoClamp(dir);
		autoClamp(); // scales on bot speed
	
		
		// if (controller.get_digital(DIGITAL_R2)){
		// 	toggle.move(-127);
		// }
		// else{
		// 	toggle.move(0);
		// }
		// R2 runs port 10 alone as the toggle (overrides cascade on port 10 while held)
		bool r2 = controller.get_digital(DIGITAL_R2);
		if (r2) {
			toggle.move(-127);
		}
		else if (wasR2) {
			toggle.move(0); // just released, hand port 10 back to cascade
		}
		wasR2 = r2;
		
		pros::delay(15);                               // Run for 20 ms then update
	}
}