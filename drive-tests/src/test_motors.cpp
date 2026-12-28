/**
 * PROGRAM TESTOWY DLA SILNIKÓW
 * 
 * Ten program testuje wszystkie ruchy robota:
 * - Jazda do przodu
 * - Zatrzymanie
 * - Skręt w lewo
 * - Skręt w prawo
 * 
 * Jak używać:
 * 1. Zastąp tym plikiem zwykły main.cpp
 * 2. Otwórz Serial Monitor (115200 baud)
 * 3. Obserwuj, jak robot wykonuje polecenia
 * 4. Sprawdź, czy silniki obracają się we właściwym kierunku
 */

#include <Arduino.h>
#include "Motors.h"

void setup() {
    Serial.begin(115200);
    delay(1000);
    
    // Inicjalizacja silników
    initMotors();
    
    Serial.println("===========================================");
    Serial.println("        TESTOWANIE SILNIKÓW");
    Serial.println("===========================================");
    Serial.println("Każdy test trwa 2 sekundy");
    Serial.println("");
    
    delay(2000); // Pauza przed rozpoczęciem
}

void loop() {
    // TEST 1: Jazda do przodu
    Serial.println("► TEST 1: Jazda DO PRZODU przez 2 s...");
    moveForward();
    delay(2000);
    stopMotors();
    delay(1000);

    // TEST 2: Zatrzymanie (sprawdzamy, czy silniki są wyłączone)
    Serial.println("► TEST 2: ZATRZYMANIE (bez ruchu)...");
    stopMotors();
    delay(2000);
    delay(500);

    // TEST 3: Skręt w lewo
    Serial.println("► TEST 3: Skręt W LEWO przez 2 s...");
    turnLeft();
    delay(2000);
    stopMotors();
    delay(1000);

    // TEST 4: Skręt w prawo
    Serial.println("► TEST 4: Skręt W PRAWO przez 2 s...");
    turnRight();
    delay(2000);
    stopMotors();
    delay(1000);

    // TEST 5: Jazda do przodu (kontrola końcowa)
    Serial.println("► TEST 5: Jazda DO PRZODU (kontrola końcowa)...");
    moveForward();
    delay(2000);
    stopMotors();
    delay(2000);

    Serial.println("");
    Serial.println("===========================================");
    Serial.println("Cykl testów zakończony. Restart...");
    Serial.println("===========================================");
    Serial.println("");
    delay(3000);
}
