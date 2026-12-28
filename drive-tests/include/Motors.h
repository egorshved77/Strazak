#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>

// ==========================================
//          KONFIGURACJA SILNIKÓW
// ==========================================

// --- PRAWY SILNIK (HW-039) ---
const int RIGHT_F_PWM = 18; // Do przodu
const int RIGHT_B_PWM = 19; // Do tyłu

// --- LEWY SILNIK (HW-039) ---
const int LEFT_F_PWM = 32;  // Do przodu
const int LEFT_B_PWM = 33;  // Do tyłu

// --- PARAMETRY PRĘDKOŚCI ---
const int SPEED = 160;      // Prędkość robocza (0-255). 160 jest bezpieczne dla żółtych silników!
const int TURN_SPEED = 140; // Prędkość obrotu w miejscu

// ==========================================
//          ФУНКЦИИ УПРАВЛЕНИЯ МОТОРАМИ
// ==========================================

/**
 * Zatrzymanie silników
 */
void stopMotors() {
    analogWrite(LEFT_F_PWM, 0); 
    analogWrite(RIGHT_F_PWM, 0);
    analogWrite(LEFT_B_PWM, 0); 
    analogWrite(RIGHT_B_PWM, 0);
}

/**
 * Inicjalizacja pinów silników
 */
void initMotors() {
    pinMode(LEFT_F_PWM, OUTPUT);
    pinMode(LEFT_B_PWM, OUTPUT);
    pinMode(RIGHT_F_PWM, OUTPUT);
    pinMode(RIGHT_B_PWM, OUTPUT);
    
    // Na starcie zawsze zatrzymujemy silniki
    stopMotors();
}

/**
 * Jazda do przodu
 */
void moveForward() {
    analogWrite(LEFT_B_PWM, 0); 
    analogWrite(RIGHT_B_PWM, 0);
    analogWrite(LEFT_F_PWM, SPEED); 
    analogWrite(RIGHT_F_PWM, SPEED);
}

/**
 * Obrót w miejscu: lewa strona do tyłu, prawa do przodu
 */
void turnLeft() {
    analogWrite(LEFT_F_PWM, 0); 
    analogWrite(RIGHT_B_PWM, 0);
    analogWrite(LEFT_B_PWM, TURN_SPEED); 
    analogWrite(RIGHT_F_PWM, TURN_SPEED);
}

/**
 * Obrót w miejscu: lewa strona do przodu, prawa do tyłu
 */
void turnRight() {
    analogWrite(LEFT_B_PWM, 0); 
    analogWrite(RIGHT_F_PWM, 0);
    analogWrite(LEFT_F_PWM, TURN_SPEED); 
    analogWrite(RIGHT_B_PWM, TURN_SPEED);
}

#endif // MOTORS_H
