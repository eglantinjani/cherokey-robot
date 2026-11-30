// Sensor test: the servo sweeps the URM37 and the distance is printed
// on the serial monitor ("inf" = no echo).

#include <Servo.h>
#include <Metro.h>

Metro measureTimer = Metro(50);   // one reading every 50 ms
Metro sweepTimer   = Metro(15);   // one servo step every 15 ms

const int MIN_ANGLE = 60;
const int MAX_ANGLE = 120;
const int MAX_DIST  = 500;        // cm

const int URPWM = 3, URTRIG = 10, SERVO_PIN = 9;

Servo myservo;
int pos = MIN_ANGLE;
int step = 1;

void setup() {
  myservo.attach(SERVO_PIN);
  myservo.write(pos);
  Serial.begin(9600);
  pinMode(URTRIG, OUTPUT);
  digitalWrite(URTRIG, HIGH);
  pinMode(URPWM, INPUT);
  const uint8_t pwmMode[4] = {0x44, 0x02, 0xbb, 0x01};   // URM37 PWM mode
  for (int i = 0; i < 4; i++) Serial.write(pwmMode[i]);
  Serial.println();
}

void loop() {
  if (sweepTimer.check()) {
    pos += step;
    if (pos >= MAX_ANGLE) { pos = MAX_ANGLE; step = -1; }
    if (pos <= MIN_ANGLE) { pos = MIN_ANGLE; step = 1; }
    myservo.write(pos);
  }

  if (measureTimer.check()) {
    long d = readCm();
    if (d < 0) Serial.println("inf");
    else       Serial.println(d);
  }
}

// URM37 PWM: 50 us = 1 cm, -1 if no echo
long readCm() {
  digitalWrite(URTRIG, LOW);
  digitalWrite(URTRIG, HIGH);
  unsigned long t = pulseIn(URPWM, LOW, 30000UL);
  if (t == 0) return -1;
  long cm = t / 50;
  return (cm > MAX_DIST) ? -1 : cm;
}
