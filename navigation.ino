/* navigation.ino
*  approachBlock(): drive straight at the cube until it is between the jaws.
*  The cube is always placed straight ahead, so no turning or camera is needed.
*/

/**
 * Drive straight forward until the sonar reads GRAB_RANGE_CM or less.
 * @return 1 = arrived at the cube, -1 = timeout
 */
int approachBlock() {
  resetPID();
  long start_l = enc_l.read();
  long start_r = enc_r.read();
  unsigned long start_ms     = millis();
  unsigned long last_ping_ms = 0;
  int range_cm = -1;

  while (true) {
    // 1. Ping the sonar every SONAR_PERIOD_MS (faster pings hear old echoes)
    if (millis() - last_ping_ms >= SONAR_PERIOD_MS) {
      range_cm = readSonarCm();
      last_ping_ms = millis();
      if (SONAR_DEBUG) {
        Serial.print("approach: range = ");
        Serial.println(range_cm);
      }
    }

    // 2. Close enough? (-1 means no echo, so ignore it)
    if (range_cm > 0 && range_cm <= GRAB_RANGE_CM) {
      stopMotors();
      Serial.println("approach: cube is between the jaws");
      return 1;
    }

    // 3. Taking too long?
    if (millis() - start_ms > APPROACH_TIMEOUT_MS) {
      stopMotors();
      return -1;
    }

    // 4. Drive straight: if one wheel gets ahead, slow it and speed up the other
    long moved_l = enc_l.read() - start_l;
    long moved_r = enc_r.read() - start_r;
    long sync = (long)(K_SYNC * (moved_l - moved_r));
    updatePID(APPROACH_SPEED - sync, APPROACH_SPEED + sync);
  }
}