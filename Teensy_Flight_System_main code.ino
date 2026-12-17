// ==========================================
// MAIN FILE: ALL LIBRARIES AND GLOBALS HERE
// ==========================================
#include <Wire.h>
#include <TinyGPS++.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ICM20948.h>
#include <Adafruit_BMP3XX.h>
#include <Servo.h>
#include <Adafruit_INA219.h>

// --- GPS Variables ---
TinyGPSPlus gps;
#define GPS_SERIAL Serial1 // Teensy Pins 0 (RX) and 1 (TX)
#define GPS_BAUD 9600

// --- IMU Variables (Adafruit ICM20948) ---
Adafruit_ICM20948 icm;

// --- Barometer Variables (Waveshare BMP390) ---
Adafruit_BMP3XX bmp390;
#define BMP390_I2C_ADDR 0x77 // Default Waveshare address

// --- Power Monitor (INA219, I2C address 0x40) ---
Adafruit_INA219 ina219;
bool inaOK = false;

// --- Servo Variables ---
Servo sg90;
const int ledPin = 13;
const int SERVO_PIN = 2; // Teensy PWM pin

// --- XBee PRO S3B (900 MHz) on Serial2: Teensy Pins 7 (RX2) and 8 (TX2) ---
#define XBEE_SERIAL Serial2
#define XBEE_BAUD 115200 // XBee factory default is 9600: set BD = 7 in XCTU

// --- XBee API mode: set AP = 1 (API without escapes) on the flight XBee ---
// Destination = receiver's SH + SL (laptop XBee: 0013A200 426C1146)
// For broadcast use HIGH = 0x00000000, LOW = 0x0000FFFF
const uint32_t XBEE_DEST_HIGH = 0x0013A200;
const uint32_t XBEE_DEST_LOW  = 0x426C1146;
const uint16_t XBEE_MAX_PAYLOAD = 255; // check NP in XCTU

// --- Packet settings ---
#define TEAM_ID 1000 // <-- put your team ID here
unsigned long packetIntervalMs = 1000; // 1000 = 1 Hz, 250 = 4 Hz
bool transmitting = false;             // nothing is sent until command 1

// --- Servo sweep ---
bool sweepOn = false;
int  sweepMax = 0;                     // sweeps 0 .. sweepMax degrees
int  sweepPos = 0;
int  sweepStep = 2;                    // degrees per update
const unsigned long SWEEP_UPDATE_MS = 15;
unsigned long packetCount = 0;
unsigned long commandCount = 0;
char flightMode = 'F';            // 'F' = flight, 'S' = simulation

// --- Latest sensor values (shared between tabs) ---
bool  imuOK = false;
float accX = 0, accY = 0, accZ = 0;   // m/s^2
float magX = 0, magY = 0, magZ = 0;   // uT
float gyrX = 0, gyrY = 0, gyrZ = 0;   // rad/s (converted to deg/s in packet)
float imu_temp = 0;

bool  bmpOK = false;
float bmpTempC = 0, bmpPressHPa = 0, bmpAltM = 0;

bool   gpsFix = false;
double gpsLat = 0, gpsLon = 0;
float  gpsAltM = 0;
int    gpsSats = 0;

// Placeholders
float V = 0.0;
float I = 0.0;
float solar1 = 0;
float solar2 = 0;
float sciexp = 0;
float mech = 0;
char  cmd_echo[24] = "NONE"; // last command, no commas
float img = 0;

// ==========================================
// SETUP & LOOP
// ==========================================
void setup() {
  pinMode(ledPin, OUTPUT);

  Serial.begin(115200);
  while (!Serial && millis() < 3000);

  XBEE_SERIAL.begin(XBEE_BAUD);

  Wire.begin(); // I2C Bus on Teensy Pins 18 (SDA) & 19 (SCL)

  // Lines starting with '#' are diagnostics, not data packets
  Serial.println("# Booting Teensy Flight System");

  initGPS();
  initIMU();
  initBMP390();
  initServo();
  initINA219();

  Serial.println("# System Ready");
  Serial.println("# FORMAT: 1ID,2MODE,3MISSION_TIME,4PACKET_COUNT,5COMMAND_COUNT,6ALTITUDE,"
                 "7TEMPERATURE,8PRESSURE,9VOLTAGE,10CURRENT,11GNSS_TIME,12GNSS_ALTITUDE,"
                 "13GNSS_LATITUDE,14GNSS_LONGITUDE,15GNSS_SATS,16ROT_RATE_X,17ROT_RATE_Y,"
                 "ROT_RATE_Z,ACCEL_X,ACCEL_Y,ACCEL_Z,MAG_X,MAG_Y,MAG_Z,SOLAR_1,"
                 "SOLAR_2,MECH_STATE,CMD_ECHO,SERVO_SWEEP,SCIENCE_EXP");
}

void loop() {
  // Poll sensors continuously; GPS must be fed constantly
  updateGPS();
  readIMU();
  readBMP390();
  readINA219();
  readXBee();         // ground commands
  updateServoSweep();

  // Send one packet at a fixed interval (non-blocking)
  static unsigned long lastPacket = 0;
  if (transmitting && millis() - lastPacket >= packetIntervalMs) {
    lastPacket = millis();
    packetCount++;          // first packet is 1
    sendPacket();
    digitalWrite(ledPin, !digitalRead(ledPin)); // heartbeat, no delay()
  }
}

// ==========================================
// TELEMETRY
// ==========================================
// Builds one CSV packet, prints it to USB and sends it in an API frame
void sendPacket() {
  char gnssTime[9] = "00:00:00";
  char missionTime[9];

  if (gps.time.isValid() && gps.time.value() != 0) {
    snprintf(gnssTime, sizeof(gnssTime), "%02d:%02d:%02d",
             gps.time.hour(), gps.time.minute(), gps.time.second());
    strcpy(missionTime, gnssTime); // UTC
  } else {
    unsigned long s = millis() / 1000; // fallback: time since boot
    snprintf(missionTime, sizeof(missionTime), "%02lu:%02lu:%02lu",
             (s / 3600) % 24, (s / 60) % 60, s % 60);
  }

  char line[256];
  int n = snprintf(line, sizeof(line),
    "%d,%c,%s,%lu,%lu,"                // ID .. COMMAND_COUNT
    "%.1f,%.1f,%.2f,%.2f,%.2f,"        // ALTITUDE .. CURRENT
    "%s,%.1f,%.6f,%.6f,%d,"            // GNSS
    "%.2f,%.2f,%.2f,"                  // ROT_RATE
    "%.2f,%.2f,%.2f,"                  // ACCEL
    "%.2f,%.2f,%.2f,"                  // MAG
    "%.2f,%.2f,%.0f,%s,%d,%.2f\r",     // SOLAR .. SCIENCE_EXP
    TEAM_ID, flightMode, missionTime, packetCount, commandCount,
    bmpAltM, bmpTempC, bmpPressHPa, V, I,
    gnssTime, gpsAltM, gpsLat, gpsLon, gpsSats,
    gyrX * RAD_TO_DEG, gyrY * RAD_TO_DEG, gyrZ * RAD_TO_DEG,
    accX, accY, accZ,
    magX, magY, magZ,
    solar1, solar2, mech, cmd_echo, sweepOn ? sweepMax : 0, sciexp);

  if (n <= 0 || n >= (int)sizeof(line) || n > XBEE_MAX_PAYLOAD) {
    Serial.println("# Packet too long, not sent");
    return;
  }

  Serial.write((const uint8_t*)line, n);   // USB: plain text
  Serial.println();
  xbeeSendFrame((const uint8_t*)line, n);  // radio: API frame
}

// Wraps a payload in an XBee API "Transmit Request" (0x10) frame and sends it
void xbeeSendFrame(const uint8_t* payload, uint16_t len) {
  if (len > XBEE_MAX_PAYLOAD) return;

  uint8_t frame[XBEE_MAX_PAYLOAD + 18]; // 3 header + 14 fields + data + checksum
  uint16_t frameLen = 14 + len;         // bytes between length and checksum
  uint16_t i = 0;

  frame[i++] = 0x7E;                    // start delimiter
  frame[i++] = frameLen >> 8;           // length MSB
  frame[i++] = frameLen & 0xFF;         // length LSB
  frame[i++] = 0x10;                    // frame type: Transmit Request
  frame[i++] = 0x00;                    // frame ID 0 = no TX status reply

  for (int shift = 24; shift >= 0; shift -= 8) frame[i++] = (XBEE_DEST_HIGH >> shift) & 0xFF;
  for (int shift = 24; shift >= 0; shift -= 8) frame[i++] = (XBEE_DEST_LOW  >> shift) & 0xFF;

  frame[i++] = 0xFF;                    // 16-bit address: 0xFFFE
  frame[i++] = 0xFE;
  frame[i++] = 0x00;                    // broadcast radius (0 = max)
  frame[i++] = 0x00;                    // transmit options

  memcpy(&frame[i], payload, len);
  i += len;

  uint8_t sum = 0;
  for (uint16_t k = 3; k < i; k++) sum += frame[k]; // from frame type onward
  frame[i++] = 0xFF - sum;              // checksum

  XBEE_SERIAL.write(frame, i);
}

// ==========================================
// COMMANDS FROM GROUND
// ==========================================
// Collects incoming API frames one byte at a time (never blocks)
void readXBee() {
  static uint8_t buf[300];    // frame data + checksum
  static uint16_t len = 0, idx = 0;
  static uint8_t state = 0;   // 0 = start, 1 = len MSB, 2 = len LSB, 3 = data
  static unsigned long lastByte = 0;

  if (state != 0 && millis() - lastByte > 100) state = 0; // drop partial frame

  while (XBEE_SERIAL.available()) {
    uint8_t b = XBEE_SERIAL.read();
    lastByte = millis();

    switch (state) {
      case 0: if (b == 0x7E) state = 1; break;
      case 1: len = (uint16_t)b << 8; state = 2; break;
      case 2:
        len |= b;
        idx = 0;
        state = (len > 0 && len < sizeof(buf)) ? 3 : 0;
        break;
      case 3:
        buf[idx++] = b;
        if (idx == len + 1) {            // data + checksum received
          uint8_t sum = 0;
          for (uint16_t k = 0; k < idx; k++) sum += buf[k];
          // 0x90 = Receive Packet: 12 header bytes, then the payload
          if (sum == 0xFF && buf[0] == 0x90 && len > 12) {
            handleCommand(&buf[12], len - 12);
          }
          state = 0;
        }
        break;
    }
  }
}

// Payload is ASCII: "1", "2", "3" or "3 45", "4", "5", "6"
void handleCommand(const uint8_t* data, uint16_t len) {
  char cmd[24];
  uint16_t n = 0;
  for (uint16_t k = 0; k < len && n < sizeof(cmd) - 1; k++) {
    if (data[k] == '\r' || data[k] == '\n') break;
    cmd[n++] = (data[k] == ',') ? ' ' : (char)data[k];
  }
  cmd[n] = '\0';

  int code = 0, degrees = 0;
  int fields = sscanf(cmd, "%d %d", &code, &degrees);
  if (fields < 1) return;

  switch (code) {
    case 1: transmitting = true;  break;
    case 2: transmitting = false; break;
    case 3:
      if (fields < 2) degrees = 90;       // default sweep angle
      if (degrees < 1 || degrees > 180) {
        Serial.println("# Sweep needs 1-180 degrees");
        return;
      }
      sweepMax = degrees;
      sweepPos = 0;
      sweepStep = 2;
      sweepOn = true;
      break;
    case 4:                               // stop and return to 0
      sweepOn = false;
      sweepPos = 0;
      sg90.write(0);
      break;
    case 5: packetIntervalMs = 250;  break;
    case 6: packetIntervalMs = 1000; break;
    default:
      Serial.println("# Unknown command");
      return;
  }

  commandCount++;
  strcpy(cmd_echo, cmd);
  Serial.print("# CMD: ");
  Serial.println(cmd);
}

// Moves the servo back and forth between 0 and sweepMax without delay()
void updateServoSweep() {
  static unsigned long lastMove = 0;
  if (!sweepOn || millis() - lastMove < SWEEP_UPDATE_MS) return;
  lastMove = millis();

  sweepPos += sweepStep;
  if (sweepPos >= sweepMax) { sweepPos = sweepMax; sweepStep = -2; }
  else if (sweepPos <= 0)   { sweepPos = 0;        sweepStep = 2;  }

  sg90.write(sweepPos);
}

// ==========================================
// INA219: VOLTAGE (V) AND CURRENT (A)
// ==========================================
void initINA219() {
  inaOK = ina219.begin();     // default range: 32 V, 2 A
  Serial.println(inaOK ? "# INA219 OK" : "# INA219 not found");
}

void readINA219() {
  if (!inaOK) return;
  // supply voltage = load side (bus) + drop across the shunt
  V = ina219.getBusVoltage_V() + ina219.getShuntVoltage_mV() / 1000.0;
  I = ina219.getCurrent_mA() / 1000.0;   // mA -> A
}
