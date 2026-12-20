/*
 * ============================================================================
 *  POTHOLE DETECTING ROBOT  -  Arduino UNO + L293D Motor Shield (Adafruit v1)
 * ============================================================================
 *  - Drives a 4WD chassis on 4 DC motors (M1..M4 on the shield)
 *  - Scans the road with a DOWNWARD-facing HC-SR04 mounted at the front:
 *      ground further than normal  -> POTHOLE
 *      ground closer than normal   -> HUMP / obstacle
 *  - Feels shocks and tilt with an MPU6050 (rough road / robot tipped over)
 *  - Tags every hazard with NEO-6M GPS coordinates + UTC time
 *  - Sounds a warning load (buzzer / beacon / marker) through the relay
 *  - Tells the ESP32-CAM, which photographs it and logs it to its dashboard
 *
 *  PIN MAP (only pins the L293D shield leaves free)
 *    D0  (RX)  <- NEO-6M TX                 ** unplug this wire while uploading **
 *    D1  (TX)  -> USB Serial Monitor (debug, 9600 baud)
 *    D9        <- ESP32-CAM U0T (GPIO1)     SoftwareSerial RX
 *    D10       -> ESP32-CAM U0R (GPIO3)     SoftwareSerial TX  (via 1k / 2k divider!)
 *    A0        -> HC-SR04 TRIG
 *    A1        <- HC-SR04 ECHO
 *    A2        -> Relay module IN
 *    A4 / A5  <-> MPU6050 SDA / SCL
 *    M1 / M2   -> Left motors  (front / rear)
 *    M3 / M4   -> Right motors (rear / front)
 *  The shield itself uses D3 D4 D5 D6 D7 D8 D11 D12 - never use those.
 *
 *  LIBRARIES (Arduino IDE > Library Manager)
 *    - "Adafruit Motor Shield library"  (AFMotor.h, the V1 library)
 *    - "TinyGPSPlus" by Mikal Hart
 *
 *  LINK PROTOCOL (Arduino -> ESP32-CAM, one line each, '\n' terminated)
 *    $PH,<id>,<type>,<depth_cm>,<jolt_g>,<lat>,<lng>,<sats>,<utc>
 *          type = POTHOLE | HUMP | ROUGH | TILT,  depth -1 = deeper than sensor range
 *    $ST,<mode>,<state>,<dist_cm>,<base_cm>,<lat>,<lng>,<sats>,<speed>,<events>,<jolt_g>,<imu_ok>
 *  (ESP32-CAM -> Arduino): '#' followed by one command letter
 *    A=auto  G=resume  S=stop/pause  M=manual  F/B/L/R=drive  U/D=speed +/-
 *    C=recalibrate  T=test alarm
 * ============================================================================
 */

#include <AFMotor.h>
#include <SoftwareSerial.h>
#include <TinyGPSPlus.h>
#include <Wire.h>

// ============================ USER SETTINGS =================================
#define GPS_BAUD            9600UL   // NEO-6M factory default (also USB debug speed)
#define LINK_BAUD           38400UL  // Arduino <-> ESP32-CAM (must match ESP32 sketch)

// 12 V battery: TT motors are rated 3-6 V. The L293D drops ~2 V, so full PWM would put
// ~10 V on the motors. MAX_MOTOR_PWM caps the duty cycle so they see about 6 V on average.
// All speeds below are 0..255 "of that maximum".  (Use 255 with a 2S 7.4 V pack.)
#define MAX_MOTOR_PWM       150

#define AUTO_START          true     // start driving by itself after calibration
#define CRUISE_SPEED        200      // 0..255 (of MAX_MOTOR_PWM) speed in AUTO mode
#define TURN_SPEED          230
#define MANUAL_SPEED        220      // starting speed in MANUAL mode
#define SPEED_STEP          20

#define DEFAULT_BASELINE_CM 8.0      // used if calibration cannot see the ground
#define POTHOLE_DEPTH_CM    3.0      // ground this much FURTHER than normal = pothole
#define HUMP_HEIGHT_CM      3.0      // ground this much CLOSER than normal = hump/obstacle
#define CONFIRM_READINGS    1        // filtered readings needed (filter is already median-of-3)
#define CLEAR_READINGS      5        // normal readings before a new hazard can be reported
#define NO_ECHO_IS_POTHOLE  true     // lost echo = very deep hole / drop-off / edge
#define ECHO_TIMEOUT_US     10000UL  // ~170 cm max range
#define PING_INTERVAL_MS    40

#define JOLT_THRESHOLD_G    0.55     // IMU shock (beyond gravity) that counts as rough road
#define JOLT_COOLDOWN_MS    1500
#define TILT_LIMIT_DEG      45.0     // robot considered tipped over beyond this

#define STOP_MS             2000     // wait at a pothole (camera takes the photo)
#define REVERSE_MS          600
#define TURN_MS             550
#define MANUAL_TIMEOUT_MS   600      // dead-man: stop if dashboard stops sending

#define RELAY_ACTIVE_LOW    true     // JQC3F module: jumper on L = true, jumper on H = false
#define ALARM_MS            1500
#define STATUS_INTERVAL_MS  1000

// Motor positions on the shield. Flip an INV_ flag if that wheel spins backwards.
AF_DCMotor motorFL(1);   // M1 front-left
AF_DCMotor motorRL(2);   // M2 rear-left
AF_DCMotor motorRR(3);   // M3 rear-right
AF_DCMotor motorFR(4);   // M4 front-right
const bool INV_FL = false, INV_RL = false, INV_RR = false, INV_FR = false;

// ================================ PINS ======================================
const uint8_t PIN_TRIG    = A0;
const uint8_t PIN_ECHO    = A1;
const uint8_t PIN_RELAY   = A2;
const uint8_t PIN_ESP_RX  = 9;    // from ESP32-CAM U0T
const uint8_t PIN_ESP_TX  = 10;   // to   ESP32-CAM U0R (through divider)
const uint8_t MPU_ADDR    = 0x68; // AD0 low

SoftwareSerial esp(PIN_ESP_RX, PIN_ESP_TX);
TinyGPSPlus gps;                  // fed from hardware Serial (D0)

// ================================ STATE =====================================
enum Mode  : uint8_t { MODE_AUTO, MODE_MANUAL };
enum State : uint8_t { ST_CALIB, ST_CRUISE, ST_PAUSED, ST_AT_HAZARD,
                       ST_REVERSE, ST_TURN, ST_TILT, ST_MANUAL };

Mode  mode  = MODE_AUTO;
State state = ST_CALIB;
unsigned long stateSince = 0;

// Ultrasonic
float baselineCm = DEFAULT_BASELINE_CM;
float distCm     = DEFAULT_BASELINE_CM;   // median-filtered, 999 = no echo
float distRaw[3] = {DEFAULT_BASELINE_CM, DEFAULT_BASELINE_CM, DEFAULT_BASELINE_CM};
uint8_t distIdx  = 0;
uint8_t holeHits = 0, humpHits = 0, clearHits = 0;
bool detectArmed = true;
unsigned long lastPing = 0;

// IMU
bool  imuOk = false;
float gBase = 1.0, rollBase = 0, pitchBase = 0;
float joltNow = 0, joltPeak = 0, rollNow = 0, pitchNow = 0;
unsigned long lastImu = 0, lastJolt = 0, tiltSince = 0, levelSince = 0;

// Driving
int  curL = 32767, curR = 32767;          // last values sent to the motors
int  manualL = 0, manualR = 0, manualSpeed = MANUAL_SPEED;
unsigned long lastManualCmd = 0;
bool turnRightNext = true;

// Misc
unsigned long alarmOffAt = 0, lastStatus = 0;
uint16_t eventCount = 0;
bool cmdPrefix = false;

// ============================== HELPERS =====================================
const char* stateName(State s) {
  switch (s) {
    case ST_CALIB:     return "CALIB";
    case ST_CRUISE:    return "CRUISE";
    case ST_PAUSED:    return "PAUSED";
    case ST_AT_HAZARD: return "AT_HAZARD";
    case ST_REVERSE:   return "REVERSE";
    case ST_TURN:      return "TURN";
    case ST_TILT:      return "TILT";
    case ST_MANUAL:    return "MANUAL";
  }
  return "?";
}

void setState(State s) { state = s; stateSince = millis(); }

// ---- Relay / alarm ----
void relayWrite(bool on) { digitalWrite(PIN_RELAY, (on ^ RELAY_ACTIVE_LOW) ? HIGH : LOW); }
void alarm(unsigned long ms) {
  relayWrite(true);
  alarmOffAt = millis() + ms;
  if (alarmOffAt == 0) alarmOffAt = 1;
}

// ---- Motors ----
void runMotor(AF_DCMotor &m, int spd, bool inv) {
  if (inv) spd = -spd;
  spd = constrain(spd, -255, 255);
  spd = (int)((long)spd * MAX_MOTOR_PWM / 255);   // voltage cap for the 12 V battery
  if (spd > 0)     { m.setSpeed(spd);  m.run(FORWARD);  }
  else if (spd < 0) { m.setSpeed(-spd); m.run(BACKWARD); }
  else              { m.setSpeed(0);    m.run(RELEASE);  }
}

void drive(int left, int right) {
  if (left == curL && right == curR) return;   // avoid re-writing the shift register
  curL = left; curR = right;
  runMotor(motorFL, left,  INV_FL);
  runMotor(motorRL, left,  INV_RL);
  runMotor(motorFR, right, INV_FR);
  runMotor(motorRR, right, INV_RR);
}
void stopMotors() { drive(0, 0); }
bool isMoving()   { return curL != 0 || curR != 0; }

// ---- GPS ----
void feedGps() { while (Serial.available()) gps.encode(Serial.read()); }
bool gpsFix()  { return gps.location.isValid() && gps.location.age() < 3000; }
uint8_t gpsSats() { return gps.satellites.isValid() ? (uint8_t)gps.satellites.value() : 0; }

// ---- Ultrasonic ----
float pingCm() {
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);
  return us ? us / 58.0 : 999.0;
}
float median3(float a, float b, float c) { return max(min(a, b), min(max(a, b), c)); }

// ---- MPU6050 (raw registers, no extra library) ----
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool mpuInit() {
  if (!mpuWrite(0x6B, 0x00)) return false;   // wake up
  mpuWrite(0x1C, 0x08);                       // accel range +-4 g (8192 LSB/g)
  mpuWrite(0x1A, 0x03);                       // digital low-pass ~44 Hz
  return true;
}
bool mpuRead(float &ax, float &ay, float &az) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;
  int16_t x = (Wire.read() << 8) | Wire.read();
  int16_t y = (Wire.read() << 8) | Wire.read();
  int16_t z = (Wire.read() << 8) | Wire.read();
  ax = x / 8192.0; ay = y / 8192.0; az = z / 8192.0;
  return true;
}

// =========================== EVENTS / STATUS ================================
void sendLine(const char *line) { esp.println(line); Serial.println(line); }

void reportEvent(const char *type, float depth, float jolt) {
  eventCount++;
  char line[110], d[8], j[8], la[14], lo[14], utc[22];
  bool fix = gpsFix();
  dtostrf(depth, 1, 1, d);
  dtostrf(jolt, 1, 2, j);
  dtostrf(fix ? gps.location.lat() : 0.0, 1, 6, la);
  dtostrf(fix ? gps.location.lng() : 0.0, 1, 6, lo);
  if (gps.date.isValid() && gps.time.isValid() && gps.date.year() > 2000)
    snprintf(utc, sizeof(utc), "%04u-%02u-%02uT%02u:%02u:%02uZ",
             gps.date.year(), gps.date.month(), gps.date.day(),
             gps.time.hour(), gps.time.minute(), gps.time.second());
  else
    strcpy(utc, "-");
  snprintf(line, sizeof(line), "$PH,%u,%s,%s,%s,%s,%s,%u,%s",
           eventCount, type, d, j, la, lo, (unsigned)gpsSats(), utc);
  sendLine(line);
  alarm(strcmp(type, "ROUGH") == 0 ? 300 : ALARM_MS);
}

void sendStatus() {
  char line[120], d[8], b[8], la[14], lo[14], j[8];
  bool fix = gpsFix();
  dtostrf(distCm >= 999.0 ? -1.0 : distCm, 1, 1, d);
  dtostrf(baselineCm, 1, 1, b);
  dtostrf(fix ? gps.location.lat() : 0.0, 1, 6, la);
  dtostrf(fix ? gps.location.lng() : 0.0, 1, 6, lo);
  dtostrf(joltPeak, 1, 2, j);
  snprintf(line, sizeof(line), "$ST,%s,%s,%s,%s,%s,%s,%u,%d,%u,%s,%d",
           mode == MODE_AUTO ? "AUTO" : "MANUAL", stateName(state), d, b, la, lo,
           (unsigned)gpsSats(), mode == MODE_AUTO ? CRUISE_SPEED : manualSpeed,
           eventCount, j, imuOk ? 1 : 0);
  sendLine(line);
  joltPeak = 0;
}

// What to do when the ultrasonic finds a hazard
void onHazard(const char *type, float depth) {
  reportEvent(type, depth, joltPeak);
  if (mode == MODE_AUTO && state == ST_CRUISE) {
    stopMotors();
    setState(ST_AT_HAZARD);
  } else if (mode == MODE_MANUAL) {
    manualL = manualR = 0;           // stop; the driver decides what to do next
    stopMotors();
  }
}

// ============================== CALIBRATION =================================
void calibrate() {
  setState(ST_CALIB);
  stopMotors();
  Serial.println(F("# Calibrating - keep the robot still on normal road..."));

  float sum = 0; uint8_t n = 0;
  for (uint8_t i = 0; i < 25; i++) {
    float d = pingCm();
    if (d > 2.0 && d < 60.0) { sum += d; n++; }
    feedGps();
    delay(PING_INTERVAL_MS);
  }
  baselineCm = (n >= 10) ? sum / n : DEFAULT_BASELINE_CM;
  distRaw[0] = distRaw[1] = distRaw[2] = distCm = baselineCm;

  if (imuOk) {
    float gs = 0, rs = 0, ps = 0; uint8_t m = 0;
    for (uint8_t i = 0; i < 100; i++) {
      float ax, ay, az;
      if (mpuRead(ax, ay, az)) {
        gs += sqrt(ax * ax + ay * ay + az * az);
        rs += atan2(ay, az) * RAD_TO_DEG;
        ps += atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG;
        m++;
      }
      feedGps();
      delay(5);
    }
    if (m > 50) { gBase = gs / m; rollBase = rs / m; pitchBase = ps / m; }
  }

  holeHits = humpHits = clearHits = 0;
  detectArmed = true;
  joltPeak = 0;
  Serial.print(F("# Ground baseline = ")); Serial.print(baselineCm, 1);
  Serial.print(F(" cm ("));                 Serial.print(n);
  Serial.print(F("/25 echoes), IMU "));    Serial.println(imuOk ? F("OK") : F("NOT FOUND"));
}

// ============================== SENSING =====================================
void updateDistance() {
  distRaw[distIdx] = pingCm();
  distIdx = (distIdx + 1) % 3;
  distCm = median3(distRaw[0], distRaw[1], distRaw[2]);

  bool  noEcho = distCm >= 999.0;
  float delta  = distCm - baselineCm;          // + = deeper, - = higher
  bool  hole   = noEcho ? NO_ECHO_IS_POTHOLE : (delta >= POTHOLE_DEPTH_CM);
  bool  hump   = !noEcho && (-delta >= HUMP_HEIGHT_CM);

  holeHits = hole ? min(holeHits + 1, 255) : 0;
  humpHits = hump ? min(humpHits + 1, 255) : 0;
  if (!hole && !hump) {
    if (clearHits < 255) clearHits++;
    if (clearHits >= CLEAR_READINGS) detectArmed = true;   // back on normal road
  } else {
    clearHits = 0;
  }

  if (!detectArmed || state == ST_CALIB) return;
  if (holeHits >= CONFIRM_READINGS) { detectArmed = false; onHazard("POTHOLE", noEcho ? -1.0 : delta); }
  else if (humpHits >= CONFIRM_READINGS) { detectArmed = false; onHazard("HUMP", delta); }
}

void updateImu(unsigned long now) {
  float ax, ay, az;
  if (!imuOk || !mpuRead(ax, ay, az)) return;
  float mag = sqrt(ax * ax + ay * ay + az * az);
  joltNow  = fabs(mag - gBase);
  if (joltNow > joltPeak) joltPeak = joltNow;
  rollNow  = atan2(ay, az) * RAD_TO_DEG - rollBase;
  pitchNow = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG - pitchBase;

  // Rough road: a strong shock while driving
  if (joltNow >= JOLT_THRESHOLD_G && isMoving() &&
      (state == ST_CRUISE || state == ST_MANUAL) && now - lastJolt > JOLT_COOLDOWN_MS) {
    lastJolt = now;
    reportEvent("ROUGH", 0.0, joltNow);
  }

  // Tipped over: stop everything until level again for 2 s
  bool tilted = fabs(rollNow) > TILT_LIMIT_DEG || fabs(pitchNow) > TILT_LIMIT_DEG;
  if (tilted) {
    levelSince = 0;
    if (!tiltSince) tiltSince = now;
    if (state != ST_TILT && now - tiltSince > 500) {
      manualL = manualR = 0;
      stopMotors();
      setState(ST_TILT);
      reportEvent("TILT", 0.0, joltPeak);
    }
  } else {
    tiltSince = 0;
    if (state == ST_TILT) {
      if (!levelSince) levelSince = now;
      if (now - levelSince > 2000) { levelSince = 0; setState(mode == MODE_AUTO ? ST_PAUSED : ST_MANUAL); }
    }
  }
}

// ============================== COMMANDS ====================================
void doCommand(char c) {
  switch (c) {
    case 'A': mode = MODE_AUTO; if (state != ST_TILT) setState(ST_CRUISE); break;
    case 'G': if (mode == MODE_AUTO && state != ST_TILT) setState(ST_CRUISE); break;
    case 'S':
      manualL = manualR = 0; stopMotors();
      if (mode == MODE_AUTO && state != ST_TILT) setState(ST_PAUSED);
      break;
    case 'M':
      mode = MODE_MANUAL; manualL = manualR = 0;
      if (state != ST_TILT) setState(ST_MANUAL);
      break;
    case 'F': case 'B': case 'L': case 'R':
      if (state == ST_TILT) break;
      if (mode != MODE_MANUAL || state != ST_MANUAL) { mode = MODE_MANUAL; setState(ST_MANUAL); }
      manualL = (c == 'F' || c == 'R') ? manualSpeed : -manualSpeed;
      manualR = (c == 'F' || c == 'L') ? manualSpeed : -manualSpeed;
      lastManualCmd = millis();
      break;
    case 'U': manualSpeed = min(255, manualSpeed + SPEED_STEP); break;
    case 'D': manualSpeed = max(80,  manualSpeed - SPEED_STEP); break;
    case 'C': calibrate(); setState(mode == MODE_AUTO ? ST_PAUSED : ST_MANUAL); break;
    case 'T': alarm(500); break;
  }
}

void handleLink() {
  while (esp.available()) {
    char c = esp.read();
    if (c == '#') { cmdPrefix = true; continue; }    // framing ignores ESP32 boot noise
    if (cmdPrefix) { cmdPrefix = false; doCommand(c); }
  }
}

// ============================ STATE MACHINE =================================
void runStateMachine() {
  unsigned long t = millis() - stateSince;
  switch (state) {
    case ST_CRUISE:
      drive(CRUISE_SPEED, CRUISE_SPEED);
      break;
    case ST_AT_HAZARD:                       // stand still so the camera gets a sharp photo
      stopMotors();
      if (t >= STOP_MS) setState(ST_REVERSE);
      break;
    case ST_REVERSE:
      drive(-CRUISE_SPEED, -CRUISE_SPEED);
      if (t >= REVERSE_MS) setState(ST_TURN);
      break;
    case ST_TURN:
      if (turnRightNext) drive(TURN_SPEED, -TURN_SPEED);
      else               drive(-TURN_SPEED, TURN_SPEED);
      if (t >= TURN_MS) { turnRightNext = !turnRightNext; setState(ST_CRUISE); }
      break;
    case ST_MANUAL:
      if (millis() - lastManualCmd > MANUAL_TIMEOUT_MS) manualL = manualR = 0;  // dead-man
      drive(manualL, manualR);
      break;
    default:                                 // CALIB, PAUSED, TILT
      stopMotors();
      break;
  }
}

// ============================== SETUP / LOOP ================================
void setup() {
  digitalWrite(PIN_RELAY, RELAY_ACTIVE_LOW ? HIGH : LOW);  // relay OFF before enabling output
  pinMode(PIN_RELAY, OUTPUT);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);

  Serial.begin(GPS_BAUD);     // RX = GPS, TX = USB debug
  esp.begin(LINK_BAUD);
  stopMotors();

  Wire.begin();
  Wire.setClock(400000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);   // don't freeze if motor noise glitches the I2C bus
#endif
  imuOk = mpuInit();

  Serial.println(F("# Pothole robot booting"));
  delay(500);
  calibrate();

  if (AUTO_START) {
    for (uint8_t i = 0; i < 3; i++) {         // 3 clicks = about to move
      relayWrite(true);  delay(100);
      relayWrite(false); delay(900);
      feedGps();
    }
    mode = MODE_AUTO;
    setState(ST_CRUISE);
  } else {
    setState(ST_PAUSED);
  }
}

void loop() {
  unsigned long now = millis();

  feedGps();
  handleLink();

  if (now - lastImu >= 10)               { lastImu  = now; updateImu(now); }
  if (now - lastPing >= PING_INTERVAL_MS) { lastPing = now; updateDistance(); }

  runStateMachine();

  if (alarmOffAt && (long)(millis() - alarmOffAt) >= 0) { relayWrite(false); alarmOffAt = 0; }
  if (now - lastStatus >= STATUS_INTERVAL_MS)           { lastStatus = now; sendStatus(); }
}
