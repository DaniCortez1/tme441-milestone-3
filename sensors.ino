/* sensors.ino
*  readSonarCm(): distance from the sonar to whatever is in front of it.
*/

/**
 * Measure the range to whatever is in front of the sonar.
 * @return range [cm], or -1 if no echo came back
 */
int readSonarCm() {
  digitalWrite(SONAR_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(SONAR_TRIG_PIN, HIGH);    // a 15 us pulse starts one measurement
  delayMicroseconds(15);
  digitalWrite(SONAR_TRIG_PIN, LOW);

  long echo_us = pulseIn(SONAR_ECHO_PIN, HIGH, 30000);   // give up after 30 ms
  if (echo_us == 0) return -1;
  return echo_us / 58;                   // sound goes out and back: ~58 us per cm
}
