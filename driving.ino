/* driving.ino
*  driveDistance()   - drive straight forward or backward a set distance
*  backAwayAndOpen() - back up while opening the gripper
*/

/**
 * Drive straight a set distance, measured with the wheel encoders.
 * If one wheel gets ahead, it is slowed and the other sped up (K_SYNC),
 * so the robot keeps a straight line.
 * @param cm  distance [cm]; + = forward, - = backward
 */
void driveDistance(float cm) {
  long target_ticks = (long)(fabs(cm) * TICKS_PER_CM);
  long sign = (cm > 0) ? 1 : -1;   // +1 = forward, -1 = backward

  resetPID();
  long start_l = enc_l.read();
  long start_r = enc_r.read();

  while (true) {
    // Distance each wheel has turned so far [ticks]
    long moved_l = abs(enc_l.read() - start_l);
    long moved_r = abs(enc_r.read() - start_r);
    if ((moved_l + moved_r) / 2 >= target_ticks) break;

    // Left ahead -> sync > 0 -> slow left, speed up right (and the reverse)
    long sync = (long)(K_SYNC * (moved_l - moved_r));
    updatePID(sign * (CARRY_SPEED - sync), sign * (CARRY_SPEED + sync));
  }
  stopMotors();
}


/**
 * Drive straight backward a set distance while opening the gripper,
 * so the jaws slide off the cube as the robot pulls away.
 * @param cm  distance to back up [cm], positive number
 */
void backAwayAndOpen(float cm) {
  long target_ticks = (long)(fabs(cm) * TICKS_PER_CM);
  int grip_deg = GRIP_CLOSED_DEG;                         // gripper starts closed
  int dir = (GRIP_OPEN_DEG > GRIP_CLOSED_DEG) ? 1 : -1;   // which way is "open"
  unsigned long last_servo_ms = millis();

  resetPID();
  long start_l = enc_l.read();
  long start_r = enc_r.read();

  while (true) {
    // 1. Backed up far enough?
    long moved_l = abs(enc_l.read() - start_l);
    long moved_r = abs(enc_r.read() - start_r);
    if ((moved_l + moved_r) / 2 >= target_ticks) break;

    // 2. Open the gripper 1 degree every SERVO_MS_PER_DEG, using millis()
    //    instead of delay() so the wheels never stop being controlled
    if (grip_deg != GRIP_OPEN_DEG && millis() - last_servo_ms >= SERVO_MS_PER_DEG) {
      grip_deg += dir;
      grip_servo.write(grip_deg);
      last_servo_ms = millis();
    }

    // 3. Back up straight: if one wheel gets ahead, slow it and speed up the other
    long sync = (long)(K_SYNC * (moved_l - moved_r));
    updatePID(-(CARRY_SPEED - sync), -(CARRY_SPEED + sync));
  }
  stopMotors();
  grip_servo.write(GRIP_OPEN_DEG);   // make sure it ends fully open
}