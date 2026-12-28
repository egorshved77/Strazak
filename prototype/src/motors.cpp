#include <Arduino.h>
#include "motors.h"

const int leftRPWM = 25; 
const int leftLPWM = 26;  

const int rightRPWM = 14; 
const int rightLPWM = 27; 

void initMotors() {
  pinMode(leftRPWM, OUTPUT);
  pinMode(leftLPWM, OUTPUT);
  pinMode(rightRPWM, OUTPUT);
  pinMode(rightLPWM, OUTPUT);
  
  stopMotors();
  Serial.println("Motors initialized: Lfwd=" + String(leftRPWM) + " Lrev=" + String(leftLPWM) + " Rfwd=" + String(rightRPWM) + " Rrev=" + String(rightLPWM));
}

void moveForward(int speed) {
  analogWrite(leftRPWM, speed);
  analogWrite(leftLPWM, 0);
  analogWrite(rightRPWM, speed);
  analogWrite(rightLPWM, 0);
}

void moveBackward(int speed) {
  analogWrite(leftRPWM, 0);
  analogWrite(leftLPWM, speed);
  analogWrite(rightRPWM, 0);
  analogWrite(rightLPWM, speed);
}

void turnLeft(int speed) {
  analogWrite(leftRPWM, 0);
  analogWrite(leftLPWM, speed);   
  analogWrite(rightRPWM, speed);
  analogWrite(rightLPWM, 0);       
}

void turnRight(int speed) {
  analogWrite(leftRPWM, speed);
  analogWrite(leftLPWM, 0);      
  analogWrite(rightRPWM, 0);
  analogWrite(rightLPWM, speed);   
}

void stopMotors() {
  analogWrite(leftRPWM, 0);
  analogWrite(leftLPWM, 0);
  analogWrite(rightRPWM, 0);
  analogWrite(rightLPWM, 0);
}

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  // leftSpeed/rightSpeed: positive = forward, negative = backward
  Serial.print("setMotorSpeeds L="); Serial.print(leftSpeed); Serial.print(" R="); Serial.println(rightSpeed);
  if (leftSpeed >= 0) {
    analogWrite(leftRPWM, leftSpeed);
    analogWrite(leftLPWM, 0);
  } else {
    analogWrite(leftRPWM, 0);
    analogWrite(leftLPWM, -leftSpeed);
  }

  if (rightSpeed >= 0) {
    analogWrite(rightRPWM, rightSpeed);
    analogWrite(rightLPWM, 0);
  } else {
    analogWrite(rightRPWM, 0);
    analogWrite(rightLPWM, -rightSpeed);
  }
}
