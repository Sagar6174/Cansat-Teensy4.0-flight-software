void initIMU() {
  // Adafruit ICM20948: I2C address is 0x69 (default) or 0x68 depending on the AD0 pin
  if (icm.begin_I2C(0x69, &Wire) || icm.begin_I2C(0x68, &Wire)) {
    imuOK = true;
    Serial.println("# [Init] ICM20948 ready.");
  } else {
    imuOK = false;
    Serial.println("# [Error] ICM20948 not detected! Check wiring.");
  }
}

void readIMU() {
  if (!imuOK) return;

  sensors_event_t accel, gyro, temp, mag;
  if (icm.getEvent(&accel, &gyro, &temp, &mag)) {
    accX = accel.acceleration.x; // m/s^2
    accY = accel.acceleration.y;
    accZ = accel.acceleration.z;
    gyrX=gyro.gyro.x;
    gyrY=gyro.gyro.y;
    gyrZ=gyro.gyro.z;
    magX=mag.magnetic.x;
    magY=mag.magnetic.y;
    magZ=mag.magnetic.z;
    imu_temp=temp.temperature;
  }
}
