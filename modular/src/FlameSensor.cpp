#include "FlameSensor.h"

FlameSensor::FlameSensor(int dPin, int aPin) {
  digitalPin = dPin;
  analogPin = aPin;
}

void FlameSensor::begin() {
  pinMode(digitalPin, INPUT);
  pinMode(analogPin, INPUT);
}

int FlameSensor::readDigital() {
  return digitalRead(digitalPin);
}

int FlameSensor::readAnalog() {
  return analogRead(analogPin);
}