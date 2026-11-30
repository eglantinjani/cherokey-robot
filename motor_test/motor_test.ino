// Motor test: runs each motor alone, then the four movements.
// Watch the wheels and set INVERT_M1, INVERT_M2 and M1_IS_LEFT.

const bool INVERT_M1  = true;
const bool INVERT_M2  = false;
const bool M1_IS_LEFT = false;   // set to true if steps 7 and 8 are swapped

const int SPEED      = 120;
const int SPEED_TURN = 220;
const unsigned long MOVE_MS  = 2000;
const unsigned long PAUSE_MS = 2000;

const int M1_SPEED = 5, M1_DIR = 4;
const int M2_SPEED = 6, M2_DIR = 7;

void setup() {
  pinMode(M1_DIR, OUTPUT);
  pinMode(M2_DIR, OUTPUT);
  carStop();
  Serial.begin(9600);
  Serial.println("Motor test starts in 3 s");
  delay(3000);
}

void loop() {
  test("1) M1 forward",  true,  false,  SPEED);
  test("2) M1 backward", true,  false, -SPEED);
  test("3) M2 forward",  false, true,   SPEED);
  test("4) M2 backward", false, true,  -SPEED);

  Serial.println("5) Forward");
  carAdvance(SPEED);        wait();

  Serial.println("6) Backward");
  carBack(SPEED);           wait();

  Serial.println("7) Turn left");
  carTurnLeft(SPEED_TURN);  wait();

  Serial.println("8) Turn right");
  carTurnRight(SPEED_TURN); wait();

  Serial.println();
  delay(5000);
}

void test(const char* msg, bool useM1, bool useM2, int speed) {
  Serial.println(msg);
  if (useM1) setMotor(M1_SPEED, M1_DIR, speed, INVERT_M1);
  if (useM2) setMotor(M2_SPEED, M2_DIR, speed, INVERT_M2);
  wait();
}

void wait() {
  delay(MOVE_MS);
  carStop();
  delay(PAUSE_MS);
}

// positive speed = forward
void setMotor(int speedPin, int dirPin, int speed, bool invert) {
  bool forward = (speed >= 0) != invert;
  digitalWrite(dirPin, forward ? LOW : HIGH);
  analogWrite(speedPin, abs(speed));
}

void drive(int left, int right) {
  setMotor(M1_SPEED, M1_DIR, M1_IS_LEFT ? left : right, INVERT_M1);
  setMotor(M2_SPEED, M2_DIR, M1_IS_LEFT ? right : left, INVERT_M2);
}

void carStop()           { drive(0, 0); }
void carAdvance(int s)   { drive(s, s); }
void carBack(int s)      { drive(-s, -s); }
void carTurnLeft(int s)  { drive(-s, s); }
void carTurnRight(int s) { drive(s, -s); }
