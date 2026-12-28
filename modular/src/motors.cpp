#include <Arduino.h>
#include "motors.h"
#include "config.h"

void initMotors() {
  pinMode(PIN_L_RPWM, OUTPUT);
  pinMode(PIN_L_LPWM, OUTPUT);
  pinMode(PIN_R_RPWM, OUTPUT);
  pinMode(PIN_R_LPWM, OUTPUT);

  stopMotors();
  Serial.println("Motors initialized");
}

void moveForward(int speed) {
  setMotorSpeeds(speed, speed);
}

void moveBackward(int speed) {
  setMotorSpeeds(-speed, -speed);
}

void turnLeft(int speed) {
  setMotorSpeeds(-speed, speed);
}

void turnRight(int speed) {
  setMotorSpeeds(speed, -speed);
}

void stopMotors() {
  setMotorSpeeds(0, 0);
}

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  if (leftSpeed >= 0) {
    analogWrite(PIN_L_RPWM, leftSpeed);
    analogWrite(PIN_L_LPWM, 0);
  } else {
    analogWrite(PIN_L_RPWM, 0);
    analogWrite(PIN_L_LPWM, -leftSpeed);
  }

  if (rightSpeed >= 0) {
    analogWrite(PIN_R_RPWM, rightSpeed);
    analogWrite(PIN_R_LPWM, 0);
  } else {
    analogWrite(PIN_R_RPWM, 0);
    analogWrite(PIN_R_LPWM, -rightSpeed);
  }
}
