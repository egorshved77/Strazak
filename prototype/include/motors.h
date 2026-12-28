#ifndef MOTORS_H
#define MOTORS_H

// ==========================================
// ПИНЫ МОТОРОВ (Драйверы BTS7960 / HW-039)
// ==========================================
extern const int leftRPWM;   // Левый борт вперед
extern const int leftLPWM;   // Левый борт назад
extern const int rightRPWM;  // Правый борт вперед
extern const int rightLPWM;  // Правый борт назад

// ==========================================
// ФУНКЦИИ МОТОРОВ
// ==========================================
void initMotors();
void moveForward(int speed);
void moveBackward(int speed);
void turnLeft(int speed);
void turnRight(int speed);
void stopMotors();
void setMotorSpeeds(int leftSpeed, int rightSpeed); // left/right in range -255..255

#endif
