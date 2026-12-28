#ifndef MOTORS_H
#define MOTORS_H

void initMotors();
void moveForward(int speed);
void moveBackward(int speed);
void turnLeft(int speed);
void turnRight(int speed);
void stopMotors();
void setMotorSpeeds(int leftSpeed, int rightSpeed); // -255..255, ujemne = wstecz

#endif
