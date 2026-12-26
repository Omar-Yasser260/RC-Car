#include <Servo.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

// =================================
// MOTOR SETTINGS
// =================================

#define M1_DIR 2
#define M1_PWM 3
#define M2_DIR 4
#define M2_PWM 5

#define MAX_PWM 254
#define SLEW_STEP 6
#define REVERSE_DWELL 700
#define M1_REVERSED false
#define M2_REVERSED false

// =================================
// COMMUNICATION
// =================================

#define LINK_BAUD 57600
#define LINK_TIMEOUT 300

// =================================
// SERVO SETTINGS
// =================================

#define STEER_PIN 12
#define STEER_CENTER 90
#define STEER_RANGE 29
#define STEER_RATE 100

#define BRAKE_PIN A5
#define BRAKE_OFF 0
#define BRAKE_ON 180
#define BRAKE_STEP 3
#define BRAKE_WAIT 800

// =================================
// VARIABLES
// =================================

Servo steeringServo, brakeServo;

int targetThrottle=0, targetSteer=0, targetBrake=1;
int currentThrottle=0, currentSteer=90, currentBrake=180;

bool brakeAttached=false, reverseWaiting=false;

unsigned long lastValid=0, lastMotor=0, lastSteer=0;
unsigned long lastBrake=0, reverseStart=0, brakeSettled=0;

char buffer[50];
byte indexBuffer=0;

// =================================
// MOTOR CONTROL
// =================================

void setMotor(int dir,int pwm,int speed,bool reversed) {
  speed=constrain(speed,-MAX_PWM,MAX_PWM);
  bool forward=speed>=0;
  if(reversed) forward=!forward;
  digitalWrite(dir,forward?LOW:HIGH);
  analogWrite(pwm,abs(speed));
}

void updateMotors() {
  unsigned long now=millis();
  if(now-lastMotor<10) return;
  lastMotor=now;

  int desired=targetThrottle;

  if((currentThrottle>0&&desired<0)||(currentThrottle<0&&desired>0)) {
    desired=0; reverseWaiting=true; reverseStart=now;
  }

  if(reverseWaiting) {
    if(currentThrottle!=0||now-reverseStart<REVERSE_DWELL) desired=0;
    else reverseWaiting=false;
  }

  if(currentThrottle<desired) currentThrottle=min(currentThrottle+SLEW_STEP,desired);
  else if(currentThrottle>desired) currentThrottle=max(currentThrottle-SLEW_STEP,desired);

  setMotor(M1_DIR,M1_PWM,currentThrottle,M1_REVERSED);
  setMotor(M2_DIR,M2_PWM,currentThrottle,M2_REVERSED);
}

// =================================
// STEERING
// =================================

void updateSteering() {
  unsigned long now=millis();
  if(now-lastSteer<10) return;

  int desired=constrain(STEER_CENTER+targetSteer*STEER_RANGE/100,61,119);
  int step=max(1,(int)ceil(STEER_RATE*(now-lastSteer)/1000.0));
  lastSteer=now;

  if(currentSteer<desired) currentSteer=min(currentSteer+step,desired);
  else if(currentSteer>desired) currentSteer=max(currentSteer-step,desired);

  steeringServo.write(currentSteer);
}

// =================================
// BRAKE
// =================================

void updateBrake() {
  unsigned long now=millis();
  if(now-lastBrake<10) return;
  lastBrake=now;

  int desired=targetBrake?BRAKE_ON:BRAKE_OFF;

  if(currentBrake!=desired&&!brakeAttached) {
    brakeServo.attach(BRAKE_PIN);
    brakeAttached=true;
  }

  if(currentBrake<desired) currentBrake=min(currentBrake+BRAKE_STEP,desired);
  else if(currentBrake>desired) currentBrake=max(currentBrake-BRAKE_STEP,desired);

  if(brakeAttached) {
    brakeServo.write(currentBrake);

    if(currentBrake==desired) {
      if(!brakeSettled) brakeSettled=now;
      if(now-brakeSettled>=BRAKE_WAIT) {
        brakeServo.detach();
        brakeAttached=false;
        brakeSettled=0;
      }
    } else brakeSettled=0;
  }
}

// =================================
// SERIAL CHECKSUM & FRAME
// =================================

bool validateFrame(char *frame) {
  char *star=strchr(frame,'*');
  if(!star) return false;

  uint8_t sum=0;
  for(char *p=frame;p<star;p++) sum^=(uint8_t)*p;

  return sum==(uint8_t)strtol(star+1,NULL,16);
}

void processFrame(char *frame) {
  if(!validateFrame(frame)) return;

  char *star=strchr(frame,'*');
  *star='\0';

  char *token=strtok(frame,",");
  if(!token||strcmp(token,"C")) return;

  token=strtok(NULL,",");
  if(!token) return;
  targetThrottle=constrain(atoi(token),-100,100);

  token=strtok(NULL,",");
  if(!token) return;
  targetSteer=constrain(atoi(token),-100,100);

  token=strtok(NULL,",");
  if(!token) return;
  targetBrake=atoi(token)?1:0;

  lastValid=millis();
}

// =================================
// SERIAL READER
// =================================

void readSerial() {
  while(Serial.available()) {
    char c=Serial.read();
    if(c=='\r') continue;

    if(c=='\n') {
      buffer[indexBuffer]='\0';
      if(indexBuffer) processFrame(buffer);
      indexBuffer=0;
    } else if(indexBuffer<sizeof(buffer)-1) buffer[indexBuffer++]=c;
    else indexBuffer=0;
  }
}

// =================================
// FAILSAFE
// =================================

void checkFailsafe() {
  if(millis()-lastValid>LINK_TIMEOUT) {
    targetThrottle=0;
    targetSteer=0;
    targetBrake=1;
  }
}

// =================================
// SETUP
// =================================

void setup() {
  pinMode(M1_DIR,OUTPUT); pinMode(M1_PWM,OUTPUT);
  pinMode(M2_DIR,OUTPUT); pinMode(M2_PWM,OUTPUT);

  analogWrite(M1_PWM,0); analogWrite(M2_PWM,0);
  Serial.begin(LINK_BAUD);

  steeringServo.attach(STEER_PIN);
  steeringServo.write(STEER_CENTER);

  brakeServo.attach(BRAKE_PIN);
  brakeAttached=true;
  brakeServo.write(BRAKE_ON);
  delay(800);
  brakeServo.detach();
  brakeAttached=false;

  lastValid=millis();
}

// =================================
// MAIN LOOP
// =================================

void loop() {
  readSerial();
  checkFailsafe();
  updateMotors();
  updateSteering();
  updateBrake();
}