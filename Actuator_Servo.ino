void initServo() {
  sg90.attach(SERVO_PIN);
  sg90.write(90);
  Serial.println("# [Init] SG90 Servo on Pin 2 ready.");
}

void testServo() {
  static int pos = 90;
  static int dir = 1;
  static unsigned long lastUpdate = 0;

  if (millis() - lastUpdate > 15) {
    pos += dir;
    if (pos >= 135 || pos <= 45) dir *= -1;
    sg90.write(pos);
    lastUpdate = millis();
  }
}
