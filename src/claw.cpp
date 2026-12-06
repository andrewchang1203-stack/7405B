#include "claw.h"
#include <cmath>
#include <algorithm>

static bool autoClampOn = true;   // driver toggle (button A), starts enabled
static bool readyToClamp = true;  // autoclamp armed
static uint32_t lastClawMove = 0; // pros::millis() when the claw last moved
static bool liftActive = false;   // cascade is doing the post-clamp move_absolute

void clawInit() {
    cascade.tare_position_all();
}

bool cascadeAtBottom() {
    return std::abs(cascade.get_position() - CLAW_BOTTOM_POS) < CLAW_BOTTOM_TOL;
}

void clawToggle() {
    claw.toggle();
    // give the driver CLAW_REARM_MS to back away before autoclamp can grab again
    readyToClamp = false;
    lastClawMove = pros::millis();
}

double botSpeed() {
    // average every drive motor's rpm; turning cancels out, leaving forward speed
    double sum = 0;
    int n = 0;
    for (double v : left_motor_group.get_actual_velocity_all())  { sum += v; n++; }
    for (double v : right_motor_group.get_actual_velocity_all()) { sum += v; n++; }
    if (n == 0) return 0;
    return (sum / n) / CLAW_DRIVE_MAX_RPM * 127.0;
}

// double clampDistance(int drive) {
double clampDistance(double drive) {
    // 60 + (240/127)/0.01*(exp(0.01*dir)-1)  from the temp autoclamp
    // return CLAW_BASE_DIST
    //      + CLAW_SPEED_GAIN / CLAW_SPEED_EXPO * (std::exp(CLAW_SPEED_EXPO * drive) - 1);
    // return CLAW_BASE_DIST
    //      + CLAW_SPEED_GAIN / CLAW_SPEED_EXPO * (std::exp(CLAW_SPEED_EXPO * (drive + CLAW_SPEED_SHIFT)) - 1);
    // flipped curve: rises fast at low speed, flattens at high speed
    // return CLAW_BASE_DIST
    //      + CLAW_SPEED_GAIN / CLAW_SPEED_EXPO * (1 - std::exp(-CLAW_SPEED_EXPO * drive));
    // power curve: ~flat at low speed, steepest near full speed
    double s = std::clamp(drive / 127.0, 0.0, 1.0);  // reverse/stopped -> base distance
    return CLAW_BASE_DIST + CLAW_SPEED_ADD * std::pow(s, CLAW_SPEED_POW);
}

// bool autoClamp(int drive) {
bool autoClamp() {
    if (!autoClampOn) return false;
    double drive = botSpeed();
    int dist = clawdistance.get();

    // if (dist > CLAW_REARM_DIST) {
    //     readyToClamp = true;
    // }
    if (pros::millis() - lastClawMove >= CLAW_REARM_MS) {
        readyToClamp = true;
    }

    // if (readyToClamp && dist < clampDistance(drive)) {
    // if (readyToClamp && cascadeAtBottom() && dist < clampDistance(drive)) {
    // claw.is_extended() = closed (claw starts retracted/open, first toggle closes it)
    if (readyToClamp && !claw.is_extended() && cascadeAtBottom() && dist < clampDistance(drive)) {
        claw.toggle();
        readyToClamp = false;
        lastClawMove = pros::millis();
        // cascade.move_absolute(CLAW_LIFT_POS, CLAW_LIFT_SPEED);
        cascade.move_relative(CLAW_LIFT_RAISE, CLAW_LIFT_SPEED);
        liftActive = true;
        return true;
    }
    return false;
}

bool clawLiftActive() { return liftActive; }

void clawCancelLift() { liftActive = false; }

void autoClampToggle() { autoClampOn = !autoClampOn; }

bool autoClampEnabled() { return autoClampOn; }

void clawRearm() { readyToClamp = true; }
