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

constexpr double FIELD = 144.0;   // inner wall to wall, tune if needed

// Pick which sensor reads each wall. Origin = close-left corner.
// x: 0 = left wall, 144 = right wall. y: 0 = close wall, 144 = far wall.
// Heading 0 = facing the far wall (LemLib standard).
// Reads each assigned sensor once (robot must be still), then sets X/Y.
// e.g. distanceReset(BACK, NONE, NONE, LEFT); // back sees close wall, left sees left wall
void distanceReset(Sensor close, Sensor far, Sensor right, Sensor left)
{
    pros::Distance* sens[4] = {&forward_distance_sensor, &right_distance_sensor,
                               &backward_distance_sensor, &left_distance_sensor};
    // sensor position from the tracking center (in): fwd = toward robot front, rgt = toward robot right
    // FRONT fwd and RIGHT rgt are measured on this robot, the rest are still TODO
    const double fwd[4]   = {7.88, 3.5,  -5.03,  -0.5};
    const double rgt[4]   = {0.25, 4.55, -5.125, -4.75};
    const double mount[4] = {0, 90, 180, -90};   // direction each sensor faces vs. robot front

    // wall order: 0 = close, 1 = far, 2 = right, 3 = left
    Sensor assign[4] = {close, far, right, left};

    lemlib::Pose pose = chassis.getPose();
    double th = pose.theta * M_PI / 180.0;

    double xSum = 0, ySum = 0;
    int xN = 0, yN = 0;

    for (int w = 0; w < 4; w++)
    {
        if (assign[w] == NONE) continue;
        int i = assign[w];

        // keep reading until the sensor gives a valid value (it updates every ~33 ms
        // and can return 0 / an error right after startup). Gives up after 500 ms
        // so a sensor that's unplugged or sees no wall can't freeze the auton.
        double mm = sens[i]->get();
        int start = pros::millis();
        while ((mm <= 0 || mm >= 2000) && pros::millis() - start < 500)
        {
            pros::delay(10);
            mm = sens[i]->get();
        }
        if (mm <= 0 || mm >= 2000) continue;            // still nothing: unplugged or no wall in range
        double d = mm / 25.4;                           // mm -> in
        double a = th + mount[i] * M_PI / 180.0;        // beam direction in field frame
        double sa = sin(a), ca = cos(a);                // +x and +y components of the beam

        // The beam has to actually point at the wall you assigned (within ~25 deg of square)
        const double MIN_ALIGN = 0.9;

        if (w == 0 && ca < -MIN_ALIGN)                  // close wall, y = 0
        {
            ySum += (0 - d * ca) - fwd[i] * cos(th) + rgt[i] * sin(th);
            yN++;
        }
        else if (w == 1 && ca > MIN_ALIGN)              // far wall, y = 144
        {
            ySum += (FIELD - d * ca) - fwd[i] * cos(th) + rgt[i] * sin(th);
            yN++;
        }
        else if (w == 2 && sa > MIN_ALIGN)              // right wall, x = 144
        {
            xSum += (FIELD - d * sa) - fwd[i] * sin(th) - rgt[i] * cos(th);
            xN++;
        }
        else if (w == 3 && sa < -MIN_ALIGN)             // left wall, x = 0
        {
            xSum += (0 - d * sa) - fwd[i] * sin(th) - rgt[i] * cos(th);
            xN++;
        }
    }

    if (xN || yN)
        chassis.setPose(xN ? xSum / xN : pose.x,
                        yN ? ySum / yN : pose.y,
                        pose.theta);
}

// Pick which sensor reads each wall. Origin = close-left corner.
// x: 0 = left wall, 144 = right wall. y: 0 = close wall, 144 = far wall.
// Heading 0 = facing the far wall (LemLib standard).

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
	//skills2();
	farSide();
	//loaderSide();
	//test();
	//test2();
	//loader3pin();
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
		if (controller.get_digital_new_press(DIGITAL_B)){
			roofToggle.toggle();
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