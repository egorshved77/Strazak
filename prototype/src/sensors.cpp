#include <Arduino.h>
#include "sensors.h"

const int trigCenter = 23;
const int echoCenter = 4;

const int trigLeft = 22;
const int echoLeft = 5;

const int trigRight = 21;
const int echoRight = 13;

void initSensors() {
  pinMode(trigCenter, OUTPUT);
  pinMode(echoCenter, INPUT);
  
  pinMode(trigLeft, OUTPUT);
  pinMode(echoLeft, INPUT);
  
  pinMode(trigRight, OUTPUT);
  pinMode(echoRight, INPUT);
}

long getDistance(int trig, int echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  
  long duration = pulseIn(echo, HIGH, 30000);
  if (duration == 0) return 999;
  return duration * 0.034 / 2;
}
