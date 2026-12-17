# CanSat Flight Software & Master Circuit (Teensy 4.0)

## Overview
Flight software for our CanSat competition payload, powered by a **Teensy 4.0** microcontroller. The firmware polls barometric, inertial, GNSS, and power sensors non-blockingly, executes ground station commands via XBee API frames, controls an SG90 servo mechanism, and transmits CSV telemetry packets at 1 Hz or 4 Hz.

---

## Hardware & Master Circuit Components
* **Microcontroller:** Teensy 4.0 (ARM Cortex-M7)
* **Barometer / Altimeter:** Waveshare BMP390 (I2C Address `0x77`)
* **9-DoF IMU:** Adafruit ICM20948 (I2C Address `0x69` / `0x68`)
* **Power Monitor:** Adafruit INA219 Current/Voltage Sensor (I2C Address `0x40`)
* **GNSS Module:** NEO-6M GPS (9600 baud)
* **Telemetry Radio:** XBee PRO S3B 900 MHz (115200 baud, API Mode `AP = 1`)
* **Actuator:** SG90 Micro Servo

---

## Pinout & Wiring Table
| Component | Teensy 4.0 Pin(s) | Protocol / Interface | Notes |
| :--- | :--- | :--- | :--- |
| **BMP390 Barometer** | Pin 18 (`SDA`), Pin 19 (`SCL`) | I2C (`0x77`) | 50 Hz ODR, 8x Temp / 4x Press oversampling |
| **ICM20948 IMU** | Pin 18 (`SDA`), Pin 19 (`SCL`) | I2C (`0x69` / `0x68`) | Accel, Gyro, Mag, Internal Temp |
| **INA219 Power Sensor** | Pin 18 (`SDA`), Pin 19 (`SCL`) | I2C (`0x40`) | Measures Bus Voltage (V) & Current (A) |
| **NEO-6M GPS** | Pin 0 (`RX1`), Pin 1 (`TX1`) | UART (`Serial1`) | 9600 baud |
| **XBee PRO S3B** | Pin 7 (`RX2`), Pin 8 (`TX2`) | UART (`Serial2`) | 115200 baud (`BD = 7`), API Mode (`AP = 1`) |
| **SG90 Servo** | Pin 2 | PWM | Initialized to 90° on boot |
| **Status Heartbeat LED** | Pin 13 | Digital Out | Toggles on each transmitted packet |

---

## Repository Structure
* `Teensy_Flight_System_main code.ino` — Main `setup()`/`loop()`, XBee API frame builder/parser, INA219 power monitoring, and telemetry packetizer
* `Sensor_BMP390.ino` — Barometric pressure, temperature, and altitude calculations
* `Sensor_IMU.ino` — 9-axis accelerometer, gyroscope, and magnetometer polling
* `Sensor_GPS.ino` — NMEA parsing for GNSS coordinates, altitude, and satellite count
* `Actuator_Servo.ino` — SG90 servo initialization and non-blocking sweep routines

---

## Telemetry Packet Format (30-Field CSV)
Packets are transmitted over USB Serial and XBee (`0x10` Transmit Request frame) in the following 30-field CSV order:

> `TEAM_ID, MODE, MISSION_TIME, PACKET_COUNT, COMMAND_COUNT, ALTITUDE, TEMPERATURE, PRESSURE, VOLTAGE, CURRENT, GNSS_TIME, GNSS_ALTITUDE, GNSS_LATITUDE, GNSS_LONGITUDE, GNSS_SATS, ROT_RATE_X, ROT_RATE_Y, ROT_RATE_Z, ACCEL_X, ACCEL_Y, ACCEL_Z, MAG_X, MAG_Y, MAG_Z, SOLAR_1, SOLAR_2, MECH_STATE, CMD_ECHO, SERVO_SWEEP, SCIENCE_EXP`

---

## Ground Station Commands (XBee API `0x90`)
Send ASCII payloads to control telemetry and actuation mid-flight:
* `1` — **Start** telemetry transmission
* `2` — **Stop** telemetry transmission
* `3` or `3 <deg>` — **Start servo sweep** between `0°` and `<deg>` (`1–180°`, defaults to `90°`)
* `4` — **Stop servo sweep** and return servo to `0°`
* `5` — Set telemetry rate to **4 Hz** (`250 ms`)
* `6` — Set telemetry rate to **1 Hz** (`1000 ms`)

---

## Arduino IDE Setup & Installation
1. Install **Arduino IDE** and the **Teensyduino** board support package.
2. Install the required libraries via Library Manager: `TinyGPSPlus`, `Adafruit Unified Sensor`, `Adafruit ICM20X`, `Adafruit BMP3XX Library`, and `Adafruit INA219`.
3. Download this repository (`<> Code` > `Download ZIP`) and extract it.
4. Rename the extracted folder to `Teensy_Flight_System_main code` so it matches the main `.ino` filename.
5. Update `#define TEAM_ID` and `XBEE_DEST_HIGH` / `XBEE_DEST_LOW` in the main file before flashing.
6. Select **Tools > Board > Teensy 4.0** and click **Upload**.
