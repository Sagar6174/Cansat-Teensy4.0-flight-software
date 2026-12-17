void initGPS() {
  GPS_SERIAL.begin(GPS_BAUD);
  Serial.println("# [Init] NEO-6M GPS on Serial1");
}

void updateGPS() {
  while (GPS_SERIAL.available() > 0) {
    gps.encode(GPS_SERIAL.read());
  }

  gpsFix  = gps.location.isValid();
  gpsSats = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;

  if (gpsFix) {
    gpsLat  = gps.location.lat();
    gpsLon  = gps.location.lng();
    gpsAltM = gps.altitude.isValid() ? (float)gps.altitude.meters() : 0;
  }
  // Without a fix, the last known position is kept and gps_fix = 0
}
