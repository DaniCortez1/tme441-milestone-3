/* TME 441
*  Milestone 3 - Object Manipulation
*  @author Matthew Ford - original code, Team 8 - updated code
*  @version 2026
*
*  Task: a 3" cube is placed 5-50 cm straight ahead. The robot drives up to it,
*  grabs and lifts it, drives forward and back with it lifted, flips it 90 deg
*  so a new face is on top, lowers it, backs away while letting go, then
*  returns the arm to its starting position.
*
*  Tabs:
*    tme441-milestone-3 - SETTINGS (all measurements) + the main program
*    motor_control.h    - motor pins, encoders, PI wheel-speed controller
*    sensors.ino        - readSonarCm(): distance to whatever is in front
*    navigation.ino     - approachBlock(): drive up to the cube
*    driving.ino        - driveDistance(), backAwayAndOpen()
*    arm.ino            - gripper, lift, and flip moves
*/
#include "motor_control.h"
#include <Servo.h>
#include <Stepper.h>

// ======================================================================
//  SETTINGS: every pin, angle, and measurement is here
// ======================================================================

// Pins
const int GRIP_SERVO_PIN = 13;     // gripper servo signal
const int SONAR_TRIG_PIN = 41;
const int SONAR_ECHO_PIN = 39;

// Stepper pins, in the order the Stepper library needs: IN1, IN3, IN2, IN4
const int FLIP_PIN_1 = 53, FLIP_PIN_2 = 47, FLIP_PIN_3 = 51, FLIP_PIN_4 = 49;   // found by testing
const int LIFT_PIN_1 = 44, LIFT_PIN_2 = 50, LIFT_PIN_3 = 46, LIFT_PIN_4 = 48;   // found by testing

// Gripper angles [deg] (from arm testing)
const int GRIP_OPEN_DEG    = 90;   // jaws wide open
const int GRIP_CLOSED_DEG  = 15;   // jaws holding the cube (lower = tighter)
const int SERVO_MS_PER_DEG = 10;   // pause per degree while the servo moves [ms]

// Steppers (both are 28BYJ-48)
const int STEPS_PER_REV = 2048;    // with its 64:1 gearbox

// Lift (stepper winch: winds a rope that tilts the arm back)
// The arm must start DOWN with the rope just snug: there's no limit switch.
const int LIFT_STEPS       = 800;  // steps to wind the rope from arm down to cube off the floor
const int LIFT_STEPPER_RPM = 8;    // slower = more torque for lifting

// Flip (stepper)
const int FLIP_STEPPER_RPM = 10;   // stalls above ~15 RPM
const int FLIP_DEG         = 90;   // how far to flip the cube [deg]
const unsigned long SHOW_FLIP_MS = 2000;   // hold the flipped cube this long [ms]

// Robot measurements
const float TICKS_PER_CM = 64.0884901332;  // encoder ticks per cm of wheel travel

// Approach
const int  GRAB_RANGE_CM  = 5;     // sonar reading when the cube is between the jaws
const long APPROACH_SPEED = 300;   // [ticks/s], slow so it stops right at the cube
const unsigned long APPROACH_TIMEOUT_MS = 20000;
const unsigned long SONAR_PERIOD_MS     = 60;    // time between sonar pings [ms]

// Driving
const float CARRY_CM     = 20.0;   // drive this far forward, then back [cm]
const long  CARRY_SPEED  = 300;    // [ticks/s]
const float BACK_AWAY_CM = 15.0;   // back away from the cube at the end [cm]
const float K_SYNC       = 2.0;    // keeps both wheels at the same distance = straight line

// Debug
const bool STEP_BY_STEP = false;    // true = wait for Enter before each step (false for battery runs)
const bool SONAR_DEBUG  = false;    // true = print every sonar reading during the approach


// ======================================================================
//  Shared objects
// ======================================================================
Servo grip_servo;
Stepper flip_stepper(STEPS_PER_REV, FLIP_PIN_1, FLIP_PIN_2, FLIP_PIN_3, FLIP_PIN_4);
Stepper lift_stepper(STEPS_PER_REV, LIFT_PIN_1, LIFT_PIN_2, LIFT_PIN_3, LIFT_PIN_4);

// Functions from the other tabs
int  readSonarCm();                 // sensors.ino
int  approachBlock();               // navigation.ino
void driveDistance(float cm);       // driving.ino
void backAwayAndOpen(float cm);     // driving.ino
void closeGripper();                // arm.ino
void liftArm();                     // arm.ino
void lowerArm();                    // arm.ino
void flipGripper(int degrees);      // arm.ino
void releaseFlipStepper();          // arm.ino
void waitForEnter(const char *step_name);   // below


// ======================================================================
//  Main program
// ======================================================================
int main() {
  init();
  Serial.begin(115200);
  initMotors();

  // Gripper starts open. Write BEFORE attach so it doesn't jump.
  grip_servo.write(GRIP_OPEN_DEG);
  grip_servo.attach(GRIP_SERVO_PIN, 500, 2500);   // 500-2500 us = full 0-180 deg

  flip_stepper.setSpeed(FLIP_STEPPER_RPM);
  lift_stepper.setSpeed(LIFT_STEPPER_RPM);

  pinMode(SONAR_TRIG_PIN, OUTPUT);
  pinMode(SONAR_ECHO_PIN, INPUT);

  Serial.println("Milestone 3 ready. Gripper level, arm down, rope snug (no limit switches).");
  if (!STEP_BY_STEP) delay(3000);   // battery run: 3 s to get hands clear

  // ======================================================================
  //  MILESTONE STEPS: to skip a step, comment out all of its lines.
  // ======================================================================
  waitForEnter("1: drive up to the cube");
  int result = approachBlock();
  if (result != 1) {
    Serial.println("Approach failed (timeout). Halting.");
    stopMotors();
    while (true) {}
  }

  waitForEnter("2: close the gripper");
  closeGripper();

  waitForEnter("3: lift the cube");
  liftArm();

  waitForEnter("4: drive forward with the cube");
  driveDistance(CARRY_CM);

  waitForEnter("5: drive backward with the cube");
  driveDistance(-CARRY_CM);

  waitForEnter("6: flip the cube 90 deg");
  flipGripper(FLIP_DEG);
  releaseFlipStepper();             // gearbox holds it; frees up current
  delay(SHOW_FLIP_MS);              // hold it so the new top face can be seen

  waitForEnter("7: lower the cube");
  lowerArm();

  waitForEnter("8: back away while opening the gripper");
  backAwayAndOpen(BACK_AWAY_CM);

  waitForEnter("9: close the gripper");
  closeGripper();

  waitForEnter("10: return the arm to its starting position");
  liftArm();                        // raise so the jaws clear the floor while turning
  flipGripper(-FLIP_DEG);           // turn the gripper back to level
  releaseFlipStepper();
  lowerArm();                       // arm back down

  Serial.println("Done. Halting.");
  stopMotors();
  while (true) {}
}


/**
 * Print the name of the next step. If STEP_BY_STEP is on, wait until
 * something is sent from the Serial Monitor, so we can run one step at a time.
 * @param step_name  text describing the next step
 */
void waitForEnter(const char *step_name) {
  Serial.print("NEXT STEP -> ");
  Serial.println(step_name);
  if (!STEP_BY_STEP) return;

  Serial.println("  type any letter and press Enter to run it");
  while (Serial.available() == 0) {}             // wait for input
  delay(50);                                     // let the rest of the line arrive
  while (Serial.available() > 0) Serial.read();  // throw it away
}