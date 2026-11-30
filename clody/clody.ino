// CLODY - Collision-free Labyrinth Obstacle-Dodging sYstem
// DFRobot Cherokey 4WD, URM37 ultrasonic sensor on a servo.

#include <Servo.h>

// Robot geometry (cm), distances measured from the sensor
const int ROBOT_WID          = 18;
const int SENSOR_FROM_FRONT  = 5;
const int SENSOR_FROM_CENTER = 22 / 2 - SENSOR_FROM_FRONT;
const float HALF_W           = ROBOT_WID / 2.0;

// Front thresholds
const int D_STOP   = SENSOR_FROM_FRONT + 20;  // stop
const int D_SLOW   = D_STOP + 15;             // slow down, start turning
const int D_MIN_GO = D_STOP + 10;             // dead end
const int D_OPEN   = D_STOP + 20;             // free to restart

// Servo sweep
const int SWEEP_STEP = 5;
const int N_MAP      = 37;                    // 0, 5, ..., 180 deg
const unsigned long STEP_MS         = 40;
const unsigned long SERVO_SETTLE_MS = 20;
const unsigned long ECHO_TIMEOUT_US = 20000;  // 400 cm
const float CM_PER_S = 20.0;                  // estimated speed

// Driving
const int   LOOK_AHEAD = 35;
const int   SIDE_CLAMP = 30;
const float KP_CENTER  = 2.5;
const int   STEER_MAX  = 60;
const int   ARC        = 70;
const int   SPEED_FWD  = 98;
const int   SPEED_SLOW = 80;

// Turning in place
const int   SPEED_TURN   = 170;
const float MS_PER_DEG   = 3.0;   // not calibrated
const int   ROT_STEP_MAX = 90;
const int   MIN_TURN_DEG = 20;
const int   CORNER_CLEAR = 12;
const int   SPEED_BACK   = 90;
const unsigned long BACK_MS = 350;

// Hardware
const bool INVERT_M1 = true, INVERT_M2 = false, M1_IS_LEFT = false;
const int M1_SPEED = 5, M1_DIR = 4, M2_SPEED = 6, M2_DIR = 7;
const int URPWM = 3, URTRIG = 10, SERVO_PIN = 9;
const int MAX_DIST = 500;         // no echo = free space
const int UNKNOWN  = -1;
// Servo: 0 = right, 90 = ahead, 180 = left

Servo myservo;
int  mapDist[N_MAP];
unsigned long mapFwd[N_MAP];
unsigned long fwdMs = 0;
int  servoPos = 90, sweepDir = 1;

enum State { FORWARD, STOPPED, TURNING };
State state = FORWARD;
bool preferLeft = true;
int  turnDir = 0;                 // +1 left, -1 right
int  turnDeg = 0;
bool justTurned = false;
unsigned long turnEnd = 0, lastLoopMs = 0;
bool driving = false;

// map cell -> robot angle (+ left)
int cellAngle(int i) { return i * SWEEP_STEP - 90; }

void setup() {
  pinMode(M1_DIR, OUTPUT);
  pinMode(M2_DIR, OUTPUT);
  carStop();
  myservo.attach(SERVO_PIN);
  myservo.write(servoPos);
  clearMap();
  Serial.begin(9600);
  pinMode(URTRIG, OUTPUT);
  digitalWrite(URTRIG, HIGH);
  pinMode(URPWM, INPUT);
  const uint8_t pwmMode[4] = {0x44, 0x02, 0xbb, 0x01};   // URM37 PWM mode
  for (int i = 0; i < 4; i++) Serial.write(pwmMode[i]);
  Serial.println();
  delay(1000);
}

void loop() {
  unsigned long now = millis();
  if (lastLoopMs && driving) fwdMs += now - lastLoopMs;
  lastLoopMs = now;

  bool sweepDone = sweepStep();

  // Map analysis
  bool unknownAhead = false;
  int  frontY = MAX_DIST, gapRight = MAX_DIST, gapLeft = MAX_DIST;
  int  valR[13], valL[13];
  int  nR = 0, nL = 0;

  for (int i = 0; i < N_MAP; i++) {
    int t = cellAngle(i);
    if (mapDist[i] == UNKNOWN) { if (abs(t) <= 30) unknownAhead = true; continue; }
    if (t <= -20 && t >= -80) valR[nR++] = mapDist[i];
    if (t >=  20 && t <=  80) valL[nL++] = mapDist[i];
    if (mapDist[i] >= MAX_DIST) continue;

    float r = t * DEG_TO_RAD;
    float x = mapDist[i] * sin(r);
    float y = mapDist[i] * cos(r) - CM_PER_S * (fwdMs - mapFwd[i]) / 1000.0;
    if (y < -SENSOR_FROM_CENTER) continue;           // behind the robot
    if (fabs(x) < HALF_W + 2) {                      // in the robot's lane
      if (y < frontY) frontY = (int)y;
    } else if (y < LOOK_AHEAD) {                     // side wall
      int gap = (int)(fabs(x) - HALF_W);
      if (x < 0) gapRight = min(gapRight, gap);
      else       gapLeft  = min(gapLeft,  gap);
    }
  }

  if (sweepDone) {
    int openRight = median(valR, nR);
    int openLeft  = median(valL, nL);
    preferLeft = (openLeft != openRight) ? (openLeft > openRight) : (gapLeft >= gapRight);
    Serial.print("front="); printCm(frontY);
    Serial.print(" right="); printCm(gapRight);
    Serial.print(" left=");  printCm(gapLeft);
    Serial.println();
  }

  // Wheels
  switch (state) {
    case FORWARD: {
      if (unknownAhead) { carStop(); return; }
      if (frontY < D_STOP) {
        carStop();
        Serial.println("WALL AHEAD -> stop");
        state = STOPPED;
        return;
      }
      int speed = (frontY < D_SLOW) ? SPEED_SLOW : SPEED_FWD;
      int corr = constrain((int)(KP_CENTER * (min(gapLeft, SIDE_CLAMP) - min(gapRight, SIDE_CLAMP))),
                           -STEER_MAX, STEER_MAX);
      if (frontY < D_SLOW) corr += preferLeft ? ARC : -ARC;
      drive(speed - corr / 2, speed + corr / 2);
      driving = true;
      break;
    }

    case STOPPED: {
      carStop();
      if (!(sweepDone || justTurned) || unknownAhead) break;
      justTurned = false;
      if (frontY >= D_OPEN) {
        Serial.println("Way ahead free -> FORWARD");
        turnDir = 0;
        state = FORWARD;
        break;
      }
      int score;
      int t = bestMapDir(&score);
      if (score < D_MIN_GO) t = preferLeft ? 180 : -180;
      if (abs(t) < MIN_TURN_DEG) t = preferLeft ? MIN_TURN_DEG : -MIN_TURN_DEG;
      if (turnDir > 0 && t < 0) t =  30;
      if (turnDir < 0 && t > 0) t = -30;

      bool leftBlocked  = nearestOnSide( 1) < CORNER_CLEAR;
      bool rightBlocked = nearestOnSide(-1) < CORNER_CLEAR;
      if (leftBlocked && rightBlocked) {
        Serial.println("Both corners blocked -> short reverse");
        drive(-SPEED_BACK, -SPEED_BACK);
        delay(BACK_MS);
        carStop();
        clearMap();
        turnDir = 0;
        break;
      }
      if (t > 0 && leftBlocked)  t = -max(abs(t), 30);
      if (t < 0 && rightBlocked) t =  max(abs(t), 30);
      turnDir = (t > 0) ? 1 : -1;

      turnDeg = constrain(t, -ROT_STEP_MAX, ROT_STEP_MAX);
      Serial.print("Best direction "); Serial.print(t);
      Serial.print(" (free "); Serial.print(score);
      Serial.print(") turn "); Serial.println(turnDeg);
      int s = (turnDeg > 0) ? SPEED_TURN : -SPEED_TURN;
      drive(-s, s);
      turnEnd = millis() + (unsigned long)(abs(turnDeg) * MS_PER_DEG);
      state = TURNING;
      break;
    }

    case TURNING:
      if ((long)(millis() - turnEnd) >= 0) {
        carStop();
        shiftMap(turnDeg);
        justTurned = true;
        state = STOPPED;
      }
      break;
  }
}

// One servo step and one reading, true at the end of a sweep
bool sweepStep() {
  unsigned long start = millis();
  bool done = false;
  servoPos += sweepDir * SWEEP_STEP;
  if (servoPos >= 180) { servoPos = 180; sweepDir = -1; done = true; }
  if (servoPos <= 0)   { servoPos = 0;   sweepDir =  1; done = true; }
  myservo.write(servoPos);
  while (millis() - start < SERVO_SETTLE_MS) { }
  int i = servoPos / SWEEP_STEP;
  mapDist[i] = readCm();
  mapFwd[i]  = fwdMs;
  while (millis() - start < STEP_MS) { }
  return done;
}

// Most open direction (each cell checked with its neighbours)
int bestMapDir(int* bestScore) {
  int bestT = 0;
  *bestScore = -1;
  for (int i = 0; i < N_MAP; i++) {
    if (mapDist[i] == UNKNOWN) continue;
    int s = mapDist[i];
    if (i > 0         && mapDist[i - 1] != UNKNOWN) s = min(s, mapDist[i - 1]);
    if (i < N_MAP - 1 && mapDist[i + 1] != UNKNOWN) s = min(s, mapDist[i + 1]);
    int t = cellAngle(i);
    bool tie = (s == *bestScore);
    if (s > *bestScore || (tie && abs(t) < abs(bestT)) ||
        (tie && abs(t) == abs(bestT) && (t > 0) == preferLeft)) {
      *bestScore = s;
      bestT = t;
    }
  }
  return bestT;
}

// Closest wall on the front diagonal (+1 left, -1 right)
int nearestOnSide(int sign) {
  int m = MAX_DIST;
  for (int i = 0; i < N_MAP; i++) {
    int t = cellAngle(i) * sign;
    if (mapDist[i] != UNKNOWN && t >= 15 && t <= 75) m = min(m, mapDist[i]);
  }
  return m;
}

// Shift the map after a turn of 'deg' degrees (+ left)
void shiftMap(int deg) {
  int k = (deg >= 0 ? deg + SWEEP_STEP / 2 : deg - SWEEP_STEP / 2) / SWEEP_STEP;
  int d[N_MAP]; unsigned long f[N_MAP];
  for (int i = 0; i < N_MAP; i++) {
    int j = i + k;
    bool ok = (j >= 0 && j < N_MAP);
    d[i] = ok ? mapDist[j] : UNKNOWN;
    f[i] = ok ? mapFwd[j]  : fwdMs;
  }
  for (int i = 0; i < N_MAP; i++) { mapDist[i] = d[i]; mapFwd[i] = f[i]; }
}

// Median (sorts in place)
int median(int* v, int n) {
  if (n == 0) return 0;
  for (int i = 1; i < n; i++)
    for (int j = i; j > 0 && v[j - 1] > v[j]; j--) { int k = v[j]; v[j] = v[j - 1]; v[j - 1] = k; }
  return v[n / 2];
}

void clearMap() {
  for (int i = 0; i < N_MAP; i++) { mapDist[i] = UNKNOWN; mapFwd[i] = fwdMs; }
}

void printCm(int d) { if (d >= MAX_DIST) Serial.print("inf"); else Serial.print(d); }

// Motors: positive speed = forward
void setMotor(int speedPin, int dirPin, int speed, bool invert) {
  bool forward = (speed >= 0) != invert;
  digitalWrite(dirPin, forward ? LOW : HIGH);
  analogWrite(speedPin, min(abs(speed), 255));
}
void drive(int left, int right) {
  setMotor(M1_SPEED, M1_DIR, M1_IS_LEFT ? left : right, INVERT_M1);
  setMotor(M2_SPEED, M2_DIR, M1_IS_LEFT ? right : left, INVERT_M2);
}
void carStop() { drive(0, 0); driving = false; }

// URM37 PWM: 50 us = 1 cm
int readCm() {
  digitalWrite(URTRIG, LOW);
  digitalWrite(URTRIG, HIGH);
  unsigned long t = pulseIn(URPWM, LOW, ECHO_TIMEOUT_US);
  if (t == 0) return MAX_DIST;
  return (int)min(t / 50, (unsigned long)MAX_DIST);
}
