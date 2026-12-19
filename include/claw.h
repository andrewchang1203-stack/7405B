#pragma once

#include "main.h"
#include "devices.h"

/**
 * Claw + autoclamp.
 *
 * Uses the existing devices from devices.h:
 *   - claw          (pros::adi::Pneumatics, port 'H')
 *   - clawdistance  (pros::Distance, port 12, reads mm)
 *   - cascade       (pros::MotorGroup, lifts after a clamp)
 *
 * ---------------------------------------------------------------------------
 * USAGE (main.cpp)
 * ---------------------------------------------------------------------------
 *   void opcontrol() {
 *       while (true) {
 *           int dir = master.get_analog(ANALOG_LEFT_Y);
 *           ...
 *           if (controller.get_digital_new_press(DIGITAL_R1)) clawToggle(); // manual
 *           autoClamp();                                                    // auto (uses bot speed)
 *           pros::delay(15);
 *       }
 *   }
 * ---------------------------------------------------------------------------
 */

// ---- tunables (same numbers the temp autoclamp in opcontrol used) ----------
// constexpr int CLAW_REARM_DIST = 500;      // mm. object must be farther than this before autoclamp re-arms
// constexpr int CLAW_REARM_DIST = 350;      // mm. object must be farther than this before autoclamp re-arms (keep > max clamp dist ~290)
// constexpr int CLAW_REARM_DIST = 400;      // mm. object must be farther than this before autoclamp re-arms (keep > max clamp dist ~270)
constexpr int CLAW_REARM_MS = 1000;       // ms. autoclamp re-arms this long after the claw last moved (auto or R1)
// constexpr int CLAW_BASE_DIST = 60;        // mm. clamp distance when the robot is stopped
constexpr int CLAW_BASE_DIST = 55;        // mm. clamp distance when the robot is stopped
// constexpr double CLAW_SPEED_GAIN = 1.0;   // was (240/127) -> integer division = 1
// constexpr double CLAW_SPEED_GAIN = 0.9;   // full speed: 1.0 -> +256mm, 0.9 -> +230mm (~1 in less)
// constexpr double CLAW_SPEED_GAIN = 2.85;  // curve height. GAIN/EXPO = max mm added (~285)
// constexpr double CLAW_SPEED_EXPO = 0.01;  // how fast the curve flattens out. higher = flattens sooner
constexpr double CLAW_SPEED_ADD = 215;    // mm added at full speed (55 + 215 = 270mm)
constexpr double CLAW_SPEED_POW = 2.5;    // curve bend. higher = flatter at low speed, steeper at the end
// clamp dist now: speed 0 -> 55mm, 32 -> ~62mm, 64 -> ~94mm, 96 -> ~156mm, 127 -> ~270mm
// constexpr double CLAW_SPEED_SHIFT = 20;   // stick units. shifts the curve LEFT -> clamps earlier (stopped: 60->80mm, full: 290->360mm)
// clamp dist now: stick 0 -> 55mm, 32 -> ~132mm, 64 -> ~190mm, 96 -> ~231mm, 127 -> ~260mm
// constexpr double CLAW_LIFT_POS = -600;    // cascade position to go to after a clamp
// constexpr double CLAW_LIFT_RAISE = -400;  // how far to move the cascade from where it is after a clamp
constexpr double CLAW_LIFT_RAISE = -100;  // how far to move the cascade from where it is after a clamp
constexpr double CLAW_DRIVE_MAX_RPM = 600;  // blue cartridge free speed, used to scale rpm to 0-127
constexpr int CLAW_LIFT_SPEED = 127;      // cascade speed for that move
constexpr double CLAW_BOTTOM_POS = 0;     // cascade encoder reading at the bottom (zeroed in clawInit)
// constexpr double CLAW_BOTTOM_TOL = 50;    // only autoclamp when cascade is within this of the bottom (up is negative)
// constexpr double CLAW_BOTTOM_TOL = 80;    // only autoclamp when cascade is within this of the bottom (keep < |CLAW_LIFT_RAISE|)
constexpr double CLAW_BOTTOM_TOL = 300;   // only autoclamp when cascade is within this of the bottom (up is negative)

/** Zero the cascade encoder. Call in initialize() with the lift fully DOWN. */
void clawInit();

/** True when the cascade is at / near the bottom. */
bool cascadeAtBottom();

/** Flip the claw (manual button). Also restarts the re-arm timer. */
void clawToggle();

/**
 * Call every loop in opcontrol. If the cascade is at the bottom and an object is inside the clamp distance
 * (which grows with drive speed so it clamps earlier when moving fast),
 * clamps once and raises the cascade by CLAW_LIFT_RAISE. Re-arms CLAW_REARM_MS
 * after the claw last moved. Only closes the claw, never opens it.
 *
 * Speed comes from the drive motor encoders (botSpeed), not the joystick.
 *
 * @return true on the loop it clamped
 */
// bool autoClamp(int drive);
bool autoClamp();

/** Forward speed of the bot from the drive motors, scaled to -127..127 (same scale as the stick). */
double botSpeed();

/** Clamp distance (mm) for a given speed (-127 to 127). */
// double clampDistance(int drive);
double clampDistance(double speed);

/** True while the cascade is running the post-clamp move (opcontrol must not cascade.move(0) it). */
bool clawLiftActive();

/** Stop treating the cascade as auto-controlled (call when the driver takes over). */
void clawCancelLift();

/** Turn autoclamp on/off (starts ON). */
void autoClampToggle();
bool autoClampEnabled();

/** Re-arm autoclamp manually (e.g. after opening the claw by hand). */
void clawRearm();

void autisticAutoClamp();
