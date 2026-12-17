void initBMP390() {
  if (!bmp390.begin_I2C(BMP390_I2C_ADDR)) {
    bmpOK = false;
    Serial.println("# [Error] Waveshare BMP390 not detected!");
  } else {
    bmpOK = true;
    Serial.println("# [Init] Waveshare BMP390 ready.");

    bmp390.setTemperatureOversampling(BMP3_OVERSAMPLING_8X);
    bmp390.setPressureOversampling(BMP3_OVERSAMPLING_4X);
    bmp390.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
    bmp390.setOutputDataRate(BMP3_ODR_50_HZ);
  }
}

void readBMP390() {
  if (!bmpOK) return;
  if (!bmp390.performReading()) return; // keep previous values on a failed read

  bmpTempC    = bmp390.temperature;
  bmpPressHPa = bmp390.pressure / 100.0;
  bmpAltM     = bmp390.readAltitude(1013.25);
}
