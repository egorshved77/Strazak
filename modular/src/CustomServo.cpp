#include "CustomServo.h"

CustomServo::CustomServo(int startAngle, int low, int high) {
  currentAngle = startAngle;
  limitLow = low;
  limitHigh = high;
}

void CustomServo::begin(int pin) {
  servoObj.attach(pin);
  delay(50);          // даём PWM-генератору стабилизироваться перед первой командой
  setAngle(currentAngle);
}

void CustomServo::setAngle(int angle) {
  currentAngle = constrain(angle, limitLow, limitHigh);
  servoObj.write(currentAngle);
}

void CustomServo::stepUp() {
  setAngle(currentAngle + 1);
}

void CustomServo::stepDown() {
  setAngle(currentAngle - 1);
}