/*
  MODE 2 - OBSTACLE AVOIDANCE (autonomous)  |  ARDUINO UNO

  Uses the 3 ultrasonic sensors:  LEFT (D6 TRIG / D7 ECHO),  FRONT (D8 / D9),  RIGHT (D10 / D11)
  Motors, steering and brake servos are driven exactly like in Mode 1 (same pins, same settings).
  No WiFi/ESP32 is needed in this mode. After power-up the car waits 3 s, releases the brakes and drives.
  The main switch / E-stop is the stop button. WHEELS OFF THE GROUND FOR THE FIRST TEST.

  WHAT IT DOES
   - Path clear:       drives at CRUISE_PWM, centred between close side walls (steers away from them).
   - Obstacle ahead:   starts steering toward the side with more room and slows down from FRONT_SLOW_CM.
   - Too close:        stops, steers to the opposite lock, REVERSES, then drives forward steering toward
                       the free side (a three-point turn) until the front is clear again.
   - Stuck:            after MAX_ESCAPES escapes in a row it stops, applies the brakes and waits. It drives
                       on by itself once the front has been clear for 3 s.
  The car cannot turn tighter than about 1.06 m radius, so a close obstacle always needs the reverse manoeuvre.

  WARNING: there is NO rear sensor. The reverse is blind: keep about 1 m free behind the car.

  SENSOR MOUNTING (HC-SR04): 3 sensors about 15 cm apart (centre one on the centreline), facing straight ahead,
  10-15 cm above the floor, nothing in front of them. Test: put your hand in front of ONE sensor and check in
  the Serial Monitor (DEBUG 1) that the matching number (L / F / R) drops. If left and right are swapped,
  swap the two sensors' pins below.

  DEBUG 1 prints the state and the three distances over USB (unplug the ESP32 wire from D0 first).
  Distances are in cm (200 = nothing seen). States: 0 start, 1 cruise, 2 settle, 3 reverse, 4 turn, 5 halt.
*/
#include <Servo.h>

// ---------------- Pins ----------------
#define M1_DIR     2
#define M1_PWM     3
#define M2_DIR     4
#define M2_PWM     5
#define STEER_PIN  12
#define BRAKE_PIN  A5          // both brake servos share this one signal wire
const uint8_t TRIG_PIN[3] = {6, 8, 10};   // left, front, right
const uint8_t ECHO_PIN[3] = {7, 9, 11};

// ---------------- Motor / steering / brake settings (same as Mode 1) ----------------
#define MAX_PWM           254     // overall motor power cap
#define SLEW_STEP         6       // PWM change per 10 ms (soft start / soft stop)
#define FWD_LEVEL         HIGH    // DIR level that means "forward"
#define M1_REVERSED       false
#define M2_REVERSED       false

#define STEER_CENTER      90
#define STEER_RANGE       29      // max degrees each side (stops are at about 30). Do NOT exceed
#define STEER_SIGN        1       // 1 or -1: flip if RIGHT steers left
#define STEER_RATE_DPS    100     // steering speed limit in degrees per second

#define BRAKE_OFF_ANGLE   0
#define BRAKE_ON_ANGLE    180
#define BRAKE_MOVE_MS     800
#define BRAKE_RELEASE_MS  800
#define BRAKE_DETACH_WHEN_BRAKED 1

// ---------------- Obstacle avoidance settings ----------------
#define CRUISE_PWM        100     // normal speed
#define SLOW_PWM          70      // speed when something is close
#define TURN_PWM          80      // speed while turning away after a reverse
#define REVERSE_PWM       80      // reverse speed

#define FRONT_STOP_CM     35      // closer than this in front = stop and escape
#define FRONT_SLOW_CM     120     // start slowing down and steering away
#define FRONT_CLEAR_CM    90      // front is "clear" again above this
#define SIDE_NEAR_CM      60      // steer away from walls closer than this
#define MAX_RANGE_CM      200     // anything farther counts as "nothing"

#define SETTLE_MS         600     // time for the steering to reach the opposite lock before reversing
#define REVERSE_MS        1200    // how long to reverse (calibrate: measure the distance covered!)
#define TURN_MAX_MS       3000    // longest forward turn after a reverse
#define MAX_ESCAPES       4       // escapes in a row before giving up and halting
#define FREE_RUN_RESET_MS 3000    // this long without an escape = the counter restarts
#define HALT_RESUME_MS    3000    // front clear this long while halted = try again

#define PING_GAP_MS       20      // pause between sonar pings (avoids echoes from the previous sensor)
#define ECHO_TIMEOUT_US   12000   // 12 ms = about 2 m
#define START_DELAY_MS    3000
#define DEBUG             0

// ---------------- States ----------------
#define ST_START    0
#define ST_CRUISE   1
#define ST_SETTLE   2
#define ST_REVERSE  3
#define ST_TURN     4
#define ST_HALT     5

Servo steerServo;
Servo brakeServo;

uint8_t state = ST_START;
unsigned long stateStart = 0;
int escapeDir = 1;                        // -1 = left, +1 = right (the free side)
int lastEscapeDir = 1;
int avoidDir = 0;                         // committed steering side while something is ahead
uint8_t escapes = 0;
unsigned long lastEscapeAt = 0;
unsigned long clearSince = 0;

bool braked = true;
unsigned long brakeReleasedAt = 0;
unsigned long brakeMovedAt = 0;
int curSpeed = 0;
int targetSpeed = 0;
float steerCur = 0;
int steerPct = 0;
int lastAngle = -1000;

int hist[3][3];                           // last 3 readings of each sensor (median filter)
int dist[3];                              // filtered distances: [0] left, [1] front, [2] right
uint8_t sonarIdx = 0;
unsigned long lastPing = 0;

// ---------------- Motors ----------------
void driveMotor(uint8_t dirPin, uint8_t pwmPin, bool reversed, int spd) {
  if (reversed) spd = -spd;
  uint8_t rev = (FWD_LEVEL == HIGH) ? LOW : HIGH;
  digitalWrite(dirPin, spd >= 0 ? FWD_LEVEL : rev);
  analogWrite(pwmPin, abs(spd));
}

void setMotors(int spd) {
  driveMotor(M1_DIR, M1_PWM, M1_REVERSED, spd);
  driveMotor(M2_DIR, M2_PWM, M2_REVERSED, spd);
}

void stopMotorsNow() {
  targetSpeed = 0;
  curSpeed = 0;
  setMotors(0);
}

// Ramps curSpeed toward targetSpeed (also through zero when reversing).
void updateDrive() {
  static unsigned long last = 0;
  unsigned long now = millis();
  unsigned long dt = now - last;
  if (dt < 10) return;
  last = now;
  if (dt > 50) dt = 50;
  int step = SLEW_STEP * (int)(dt / 10);
  if (curSpeed < targetSpeed) curSpeed = min(curSpeed + step, targetSpeed);
  else if (curSpeed > targetSpeed) curSpeed = max(curSpeed - step, targetSpeed);
  setMotors(curSpeed);
}

// ---------------- Brakes ----------------
void moveBrakeServo(int angle) {
  brakeServo.write(angle);
  if (!brakeServo.attached()) brakeServo.attach(BRAKE_PIN);
  brakeServo.write(angle);
  brakeMovedAt = millis();
}

void updateBrakeServo() {
  if (!brakeServo.attached()) return;
  if (!braked || BRAKE_DETACH_WHEN_BRAKED) {
    if (millis() - brakeMovedAt >= BRAKE_MOVE_MS) brakeServo.detach();
  }
}

void applyBrake() {
  moveBrakeServo(BRAKE_ON_ANGLE);
  braked = true;
}

void releaseBrake() {
  moveBrakeServo(BRAKE_OFF_ANGLE);
  braked = false;
  brakeReleasedAt = millis();
}

bool brakeReady() {
  return !braked && (millis() - brakeReleasedAt >= BRAKE_RELEASE_MS);
}

// ---------------- Steering (rate limited) ----------------
void updateSteer() {
  static unsigned long last = 0;
  unsigned long now = millis();
  if (now - last < 10) return;
  float dt = (now - last) / 1000.0;
  if (dt > 0.05) dt = 0.05;
  last = now;

  float target = (float)steerPct * STEER_RANGE / 100.0;
  float maxStep = STEER_RATE_DPS * dt;
  float diff = target - steerCur;
  if (diff > maxStep) diff = maxStep;
  else if (diff < -maxStep) diff = -maxStep;
  steerCur += diff;

  int off = (int)(steerCur + (steerCur >= 0 ? 0.5 : -0.5));
  off = constrain(off, -STEER_RANGE, STEER_RANGE);
  int angle = STEER_CENTER + STEER_SIGN * off;
  if (angle != lastAngle) {
    steerServo.write(angle);
    lastAngle = angle;
  }
}

// ---------------- Ultrasonic sensors ----------------
// Distance in cm, or 999 when nothing is seen.
int readCm(uint8_t trig, uint8_t echo, unsigned long timeoutUs) {
  digitalWrite(trig, LOW);
  delayMicroseconds(3);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long d = pulseIn(echo, HIGH, timeoutUs);
  if (d == 0) return 999;
  return (int)(d / 58);
}

int median3(int a, int b, int c) {
  if (a > b) { int t = a; a = b; b = t; }
  if (b > c) { int t = b; b = c; c = t; }
  if (a > b) { int t = a; a = b; b = t; }
  return b;
}

void storeReading(uint8_t i, int cm) {
  if (cm > MAX_RANGE_CM) cm = MAX_RANGE_CM;
  hist[i][0] = hist[i][1];
  hist[i][1] = hist[i][2];
  hist[i][2] = cm;
  dist[i] = median3(hist[i][0], hist[i][1], hist[i][2]);
}

// One sensor per call, one ping every PING_GAP_MS (round robin).
void pollSonar() {
  if (millis() - lastPing < PING_GAP_MS) return;
  storeReading(sonarIdx, readCm(TRIG_PIN[sonarIdx], ECHO_PIN[sonarIdx], ECHO_TIMEOUT_US));
  lastPing = millis();
  sonarIdx = (sonarIdx + 1) % 3;
}

// ---------------- Behaviour ----------------
void enterState(uint8_t s) {
  state = s;
  stateStart = millis();
}

void startEscape(int dL, int dR) {
  stopMotorsNow();
  escapes++;
  lastEscapeAt = millis();
  if (escapes > MAX_ESCAPES) {
    enterState(ST_HALT);
    return;
  }
  if (dL > dR) escapeDir = -1;              // more room on the left
  else if (dR > dL) escapeDir = 1;          // more room on the right
  else escapeDir = -lastEscapeDir;          // equal: alternate
  lastEscapeDir = escapeDir;
  enterState(ST_SETTLE);
}

void runBehaviour() {
  unsigned long now = millis();
  int dL = dist[0];
  int dF = dist[1];
  int dR = dist[2];

  switch (state) {
    case ST_START:
      steerPct = 0;
      targetSpeed = 0;
      if (now - stateStart >= START_DELAY_MS) {
        if (braked) releaseBrake();
        if (brakeReady()) {
          lastEscapeAt = now;
          enterState(ST_CRUISE);
        }
      }
      break;

    case ST_CRUISE: {
      if (dF < FRONT_STOP_CM) {
        startEscape(dL, dR);
        break;
      }
      int steer = 0;
      if (dF < FRONT_SLOW_CM) {
        if (avoidDir == 0) avoidDir = (dL >= dR) ? -1 : 1;           // commit to the side with more room
        int mag = (int)(100L * (FRONT_SLOW_CM - dF) / (FRONT_SLOW_CM - FRONT_STOP_CM));
        steer += avoidDir * constrain(mag, 0, 100);
      } else if (dF > FRONT_SLOW_CM + 20) {
        avoidDir = 0;
      }
      long pushL = constrain(SIDE_NEAR_CM - dL, 0, SIDE_NEAR_CM);    // left wall close -> steer right (+)
      long pushR = constrain(SIDE_NEAR_CM - dR, 0, SIDE_NEAR_CM);    // right wall close -> steer left (-)
      steer += (int)(100L * (pushL - pushR) / SIDE_NEAR_CM);
      steerPct = constrain(steer, -100, 100);

      int spd = CRUISE_PWM;
      if (dF < FRONT_SLOW_CM) {
        spd = (int)map(dF, FRONT_STOP_CM, FRONT_SLOW_CM, SLOW_PWM, CRUISE_PWM);
      }
      if (min(dL, dR) < SIDE_NEAR_CM / 2) spd = min(spd, SLOW_PWM);
      targetSpeed = constrain(spd, 0, MAX_PWM);

      if (now - lastEscapeAt > FREE_RUN_RESET_MS) escapes = 0;       // a long free run resets the counter
      break;
    }

    case ST_SETTLE:                         // steer to the opposite lock first, then reverse
      steerPct = -escapeDir * 100;
      targetSpeed = 0;
      if (now - stateStart >= SETTLE_MS) enterState(ST_REVERSE);
      break;

    case ST_REVERSE:                        // reverse with opposite lock: the nose swings toward the free side
      steerPct = -escapeDir * 100;
      targetSpeed = -constrain(REVERSE_PWM, 0, MAX_PWM);
      if (now - stateStart >= REVERSE_MS) enterState(ST_TURN);
      break;

    case ST_TURN:                           // drive away toward the free side
      steerPct = escapeDir * 100;
      targetSpeed = constrain(TURN_PWM, 0, MAX_PWM);
      if (dF < FRONT_STOP_CM) {
        startEscape(dL, dR);
      } else if (dF > FRONT_CLEAR_CM || now - stateStart >= TURN_MAX_MS) {
        avoidDir = 0;
        lastEscapeAt = now;
        enterState(ST_CRUISE);
      }
      break;

    case ST_HALT:                           // stuck: stop, brake, wait for a clear path
      stopMotorsNow();
      steerPct = 0;
      if (!braked) applyBrake();
      if (dF > FRONT_CLEAR_CM) {
        if (clearSince == 0) clearSince = now;
        if (now - clearSince >= HALT_RESUME_MS) {
          clearSince = 0;
          escapes = 0;
          enterState(ST_START);
        }
      } else {
        clearSince = 0;
      }
      break;
  }
}

void debugPrint() {
#if DEBUG
  static unsigned long last = 0;
  if (millis() - last < 200) return;
  last = millis();
  Serial.print(F("state "));
  Serial.print(state);
  Serial.print(F("  L "));
  Serial.print(dist[0]);
  Serial.print(F("  F "));
  Serial.print(dist[1]);
  Serial.print(F("  R "));
  Serial.print(dist[2]);
  Serial.print(F("  steer "));
  Serial.print(steerPct);
  Serial.print(F("  speed "));
  Serial.println(targetSpeed);
#endif
}

// ---------------- Main ----------------
void setup() {
  pinMode(M1_DIR, OUTPUT);
  pinMode(M1_PWM, OUTPUT);
  pinMode(M2_DIR, OUTPUT);
  pinMode(M2_PWM, OUTPUT);
  setMotors(0);
  for (uint8_t i = 0; i < 3; i++) {
    pinMode(TRIG_PIN[i], OUTPUT);
    pinMode(ECHO_PIN[i], INPUT);
  }

  steerServo.attach(STEER_PIN);
  steerServo.write(STEER_CENTER);
  lastAngle = STEER_CENTER;
  applyBrake();                                 // brakes start applied

#if DEBUG
  Serial.begin(115200);
#endif

  for (uint8_t i = 0; i < 3; i++) {              // fill the filters before moving
    for (uint8_t k = 0; k < 3; k++) {
      storeReading(i, readCm(TRIG_PIN[i], ECHO_PIN[i], ECHO_TIMEOUT_US));
      delay(PING_GAP_MS);
    }
  }
  enterState(ST_START);
}

void loop() {
  pollSonar();
  runBehaviour();
  updateBrakeServo();
  updateDrive();
  updateSteer();
  debugPrint();
}
