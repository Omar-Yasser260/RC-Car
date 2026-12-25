/*
  MODE 1 - REMOTE CONTROL  |  ARDUINO UNO = MAIN CONTROLLER

  The ESP32 is only a WiFi bridge. It sends frames over the serial line, and this sketch does
  ALL the work: motors, steering, brakes and the safety failsafe.

  You can drive forward/back and steer at the same time. Brake overrides everything.
  Changing direction: the motors ramp down to zero, pause for REVERSE_DWELL_MS, then ramp up.

  WIRING
    ESP32 GPIO17 (TX2) -> Uno D0 (RX)        (plus common GND). Leave Uno D1 (TX)   unconnected.
    Motor driver:  D2 DIR1, D3 PWM1, D4 DIR2, D5 PWM2, driver GND to Uno GND
    Steering servo signal: D12      Brake servos (both, one shared signal wire): A5
  UPLOADING: D0 is also the USB serial line. UNPLUG the ESP32 wire from D0 while uploading.
  POWER: Uno 5V pin from the 5V logic buck, never USB and the buck at the same time.

  Frame from the ESP32:  C,<throttle>,<steer>,<brake>*HH\n
    throttle -100..100 (+ forward), steer -100..100 (+ right), brake 0/1, HH = XOR checksum (hex)
  Safety: no valid frame for 300 ms (or never received one) = motors off, brakes ON, steering centred.

  BRAKE SERVOS: they only move when the brake state changes (0 deg = released, 180 deg = braked).
  They move in small steps (not one jump) to keep the current surge low.
  After the move they are detached (no signal), so they stay still and do not buzz or draw current.

  FIRST TEST WITH THE WHEELS OFF THE GROUND.
*/
#include <Servo.h>

// ---------------- Pins ----------------
#define M1_DIR     2
#define M1_PWM     3
#define M2_DIR     4
#define M2_PWM     5
#define STEER_PIN  12
#define BRAKE_PIN  A5          // both brake servos share this one signal wire

// ---------------- Settings ----------------
#define LINK_BAUD         57600   // must match UART_BAUD in the ESP32 sketch
#define LINK_TIMEOUT_MS   300     // no valid frame for this long = failsafe

#define MAX_PWM           254     // overall motor power cap (lower it for the first tests, e.g. 120)
#define SLEW_STEP         6       // PWM change per 10 ms (soft start / soft stop)
#define REVERSE_DWELL_MS  700     // pause at zero before driving in the opposite direction
#define FWD_LEVEL         HIGH    // DIR level that means "forward" (flip if the car goes backwards)
#define M1_REVERSED       false   // true if motor 1 spins the wrong way
#define M2_REVERSED       false   // true if motor 2 spins the wrong way

#define STEER_CENTER      90      // servo angle for wheels straight
#define STEER_RANGE       29      // max degrees each side (stops are at about 30). Do NOT exceed
#define STEER_SIGN        1       // 1 or -1: flip if RIGHT steers left
#define STEER_RATE_DPS    100     // steering speed limit in degrees per second

#define BRAKE_OFF_ANGLE   0       // servo angle with the brakes released
#define BRAKE_ON_ANGLE    180     // servo angle with the brakes applied (full 180 turn)
#define BRAKE_MOVE_MS     800     // time the servos get to finish moving, then they are switched off
#define BRAKE_RELEASE_MS  800     // wait after releasing the brakes before driving (>= BRAKE_MOVE_MS)
#define BRAKE_STEP_DEG    3       // degrees per step (bigger = faster, more surge)
#define BRAKE_STEP_MS     10      // time between steps
#define BRAKE_DETACH_WHEN_BRAKED 1 // 1 = also switch the servos off while braked, 0 = keep them
                                   //     powered while braked (they hold the brake, may buzz)

// ---------------- State ----------------
Servo steerServo;
Servo brakeServo;

bool braked = true;                       // brakes start applied
unsigned long brakeReleasedAt = 0;
unsigned long brakeMovedAt = 0;           // when the brake servos were last commanded
int brakeCur = BRAKE_ON_ANGLE;            // where the brake servos are now
int brakeTarget = BRAKE_ON_ANGLE;         // where they should go
int curSpeed = 0;                         // current motor PWM  (-255..255)
int targetSpeed = 0;
int lastDir = 0;                          // last direction driven: 1 fwd, -1 back, 0 none yet
unsigned long stoppedAt = 0;              // last time the motors were seen turning
float steerCur = 0;                       // current steering, degrees from centre
int steerPct = 0;                         // wanted steering -100..100
int lastAngle = -1000;

int cmdThr = 0, cmdStr = 0, cmdBrk = 1;   // last valid frame
bool haveFrame = false;
unsigned long lastFrame = 0;

char rxBuf[32];
uint8_t rxLen = 0;
bool rxSkip = false;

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

// Ramps curSpeed toward targetSpeed. When reversing: ramp to zero, wait, then ramp up.
void updateDrive() {
  static unsigned long last = 0;
  unsigned long now = millis();
  unsigned long dt = now - last;
  if (dt < 10) return;
  last = now;
  if (dt > 50) dt = 50;
  int step = SLEW_STEP * (int)(dt / 10);

  int goal = targetSpeed;
  if (curSpeed != 0) {
    lastDir = (curSpeed > 0) ? 1 : -1;
    stoppedAt = now;
    if ((goal > 0 && curSpeed < 0) || (goal < 0 && curSpeed > 0)) goal = 0;
  } else if (goal != 0 && lastDir != 0 && ((goal > 0) != (lastDir > 0)) && now - stoppedAt < REVERSE_DWELL_MS) {
    goal = 0;
  }
  if (curSpeed < goal) curSpeed = min(curSpeed + step, goal);
  else if (curSpeed > goal) curSpeed = max(curSpeed - step, goal);
  setMotors(curSpeed);
}

// ---------------- Brakes ----------------
// Sets the new brake angle. The servos are only attached (powered with signal) while moving.
void moveBrakeServo(int angle) {
  brakeTarget = angle;
  if (!brakeServo.attached()) {
    brakeServo.write(brakeCur);             // start from where it was, no jump
    brakeServo.attach(BRAKE_PIN);
  }
  brakeMovedAt = millis();
}

// Moves the servos toward the target in small steps, then switches the signal off.
void updateBrakeServo() {
  if (!brakeServo.attached()) return;
  static unsigned long last = 0;
  unsigned long now = millis();
  if (now - last >= BRAKE_STEP_MS) {
    last = now;
    if (brakeCur < brakeTarget) brakeCur = min(brakeCur + BRAKE_STEP_DEG, brakeTarget);
    else if (brakeCur > brakeTarget) brakeCur = max(brakeCur - BRAKE_STEP_DEG, brakeTarget);
    brakeServo.write(brakeCur);
    if (brakeCur != brakeTarget) brakeMovedAt = now;
  }
  if (brakeCur == brakeTarget && (!braked || BRAKE_DETACH_WHEN_BRAKED)) {
    if (now - brakeMovedAt >= BRAKE_MOVE_MS) brakeServo.detach();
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

// ---------------- Link (frames from the ESP32) ----------------
int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Returns true only for a complete, correct frame:  C,<thr>,<str>,<brk>*HH
bool parseFrame(const char *s, int &thr, int &str, int &brk) {
  if (s[0] != 'C' || s[1] != ',') return false;
  const char *star = strchr(s, '*');
  if (star == NULL) return false;
  int hi = hexVal(star[1]);
  int lo = (hi >= 0) ? hexVal(star[2]) : -1;
  if (hi < 0 || lo < 0 || star[3] != '\0') return false;
  uint8_t x = 0;
  for (const char *p = s; p < star; p++) x ^= (uint8_t)*p;
  if (x != (uint8_t)((hi << 4) | lo)) return false;

  char *p;
  long t = strtol(s + 2, &p, 10);
  if (*p != ',') return false;
  long st = strtol(p + 1, &p, 10);
  if (*p != ',') return false;
  long b = strtol(p + 1, &p, 10);
  if (p != star) return false;

  thr = constrain(t, -100, 100);
  str = constrain(st, -100, 100);
  brk = (b != 0) ? 1 : 0;
  return true;
}

void readLink() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      if (!rxSkip) {
        rxBuf[rxLen] = '\0';
        int t, s, b;
        if (parseFrame(rxBuf, t, s, b)) {
          cmdThr = t;
          cmdStr = s;
          cmdBrk = b;
          haveFrame = true;
          lastFrame = millis();

          Serial.print(F("RX  throttle="));
          Serial.print(t);
          Serial.print(F("  steer="));
          Serial.print(s);
          Serial.print(F("  brake="));
          Serial.println(b ? F("ON") : F("OFF"));
        }
      }
      rxLen = 0;
      rxSkip = false;
    } else if (c != '\r') {
      if (rxLen < sizeof(rxBuf) - 1) rxBuf[rxLen++] = c;
      else rxSkip = true;                       // too long: ignore until the next newline
    }
  }
}

// ---------------- Main ----------------
void setup() {
  pinMode(M1_DIR, OUTPUT);
  pinMode(M1_PWM, OUTPUT);
  pinMode(M2_DIR, OUTPUT);
  pinMode(M2_PWM, OUTPUT);
  setMotors(0);

  steerServo.attach(STEER_PIN);
  steerServo.write(STEER_CENTER);
  lastAngle = STEER_CENTER;
  applyBrake();                                 // brakes start applied (attaches the servos for the move)

  Serial.begin(LINK_BAUD);
}

void loop() {
  readLink();

  bool alive = haveFrame && (millis() - lastFrame <= LINK_TIMEOUT_MS);
  int thr = 0, str = 0, brk = 1;                // failsafe values
  if (alive) {
    thr = cmdThr;
    str = cmdStr;
    brk = cmdBrk;
  }

  steerPct = str;                               // steering works together with throttle

  if (brk) {                                    // brake overrides the throttle
    stopMotorsNow();
    if (!braked) applyBrake();
  } else {
    if (braked) releaseBrake();
    int pwm = (int)((long)thr * MAX_PWM / 100);
    targetSpeed = brakeReady() ? pwm : 0;       // wait until the brakes are really released
  }

  updateBrakeServo();
  updateDrive();
  updateSteer();
}