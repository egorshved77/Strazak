#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>

// ==========================================
//       KONFIGURACJA CZUJNIKÓW ULTRADŹWIĘKOWYCH
// ==========================================

// --- LEWY CZUJNIK ---
const int TRIG_L = 25;
const int ECHO_L = 26;

// --- CZUJNIK ŚRODKOWY ---
const int TRIG_C = 12;
const int ECHO_C = 13;

// --- PRAWY CZUJNIK ---
const int TRIG_R = 14;
const int ECHO_R = 27;

// --- PARAMETRY CZUJNIKÓW ---
const int THRESHOLD = 30;   // Niebezpieczna odległość od przeszkody (w centymetrach)

// ==========================================
//          ФУНКЦИИ УПРАВЛЕНИЯ ДАТЧИКАМИ
// ==========================================

/**
 * Inicjalizacja pinów czujników
 */
void initSensors() {
    pinMode(TRIG_L, OUTPUT);
    pinMode(ECHO_L, INPUT);
    pinMode(TRIG_C, OUTPUT);
    pinMode(ECHO_C, INPUT);
    pinMode(TRIG_R, OUTPUT);
    pinMode(ECHO_R, INPUT);
}

/**
 * Odczyt odległości z jednego czujnika
 * @param trig Pin TRIG czujnika
 * @param echo Pin ECHO czujnika
 * @return Odległość w centymetrach (lub 999, jeśli brak odpowiedzi)
 */
long getDistance(int trig, int echo) {
    digitalWrite(trig, LOW);
    delayMicroseconds(2);
    digitalWrite(trig, HIGH);
    delayMicroseconds(10);
    digitalWrite(trig, LOW);
    
    // Czekamy na echo z limitem 30 ms, aby robot się nie zawieszał
    long duration = pulseIn(echo, HIGH, 30000); 
    
    // Jeśli brak odpowiedzi (bardzo daleko albo błąd), zwracamy dużą wartość
    if (duration == 0) return 999; 
    
    // Przeliczenie czasu na centymetry
    return duration * 0.034 / 2;
}

/**
 * Odczytaj odległość po lewej
 * @return Odległość w centymetrach
 */
long getDistanceLeft() {
    return getDistance(TRIG_L, ECHO_L);
}

/**
 * Odczytaj odległość na środku
 * @return Odległość w centymetrach
 */
long getDistanceCenter() {
    return getDistance(TRIG_C, ECHO_C);
}

/**
 * Odczytaj odległość po prawej
 * @return Odległość w centymetrach
 */
long getDistanceRight() {
    return getDistance(TRIG_R, ECHO_R);
}

#endif // SENSORS_H
