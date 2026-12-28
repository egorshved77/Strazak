/**
 * PROGRAM TESTOWY DLA CZUJNIKÓW
 * 
 * Ten program testuje odczyt odległości ze wszystkich trzech czujników
 * 
 * Jak używać:
 * 1. Zastąp tym plikiem zwykły main.cpp
 * 2. Otwórz Serial Monitor (115200 baud)
 * 3. Zbliż rękę do czujników i obserwuj wartości odległości
 */

#include <Arduino.h>
#include "Sensors.h"

void setup() {
    Serial.begin(115200);
    delay(1000);
    
    // Inicjalizacja czujników
    initSensors();
    
    Serial.println("===========================================");
    Serial.println("   TESTOWANIE CZUJNIKÓW ULTRADŹWIĘKOWYCH");
    Serial.println("===========================================");
    Serial.println("Zbliż rękę do czujników i obserwuj odległości");
    Serial.println("Zakres: 2 cm - 400 cm");
    Serial.println("");
}

void loop() {
    // Odczytujemy odległość z lewego czujnika
    long distL = getDistanceLeft();
    delay(30);
    
    // Odczytujemy odległość ze środkowego czujnika
    long distC = getDistanceCenter();
    delay(30);
    
    // Odczytujemy odległość z prawego czujnika
    long distR = getDistanceRight();
    delay(30);

    // Wyświetlamy wyniki w czytelnym formacie
    Serial.print("LEWY: ");
    if (distL >= 999) {
        Serial.print("--- cm | ");
    } else {
        Serial.print(distL);
        Serial.print(" cm | ");
    }
    
    Serial.print("ŚRODEK: ");
    if (distC >= 999) {
        Serial.print("--- cm | ");
    } else {
        Serial.print(distC);
        Serial.print(" cm | ");
    }
    
    Serial.print("PRAWY: ");
    if (distR >= 999) {
        Serial.println("--- cm");
    } else {
        Serial.print(distR);
        Serial.println(" cm");
    }

    // Sprawdzenie progów zagrożenia
    if (distC < THRESHOLD) {
        Serial.println("  ⚠️  NIEBEZPIECZEŃSTWO PROSTO!");
    }
    if (distL < (THRESHOLD - 10)) {
        Serial.println("  ⚠️  NIEBEZPIECZEŃSTWO Z LEWEJ!");
    }
    if (distR < (THRESHOLD - 10)) {
        Serial.println("  ⚠️  NIEBEZPIECZEŃSTWO Z PRAWEJ!");
    }
    
    delay(500); // Wyświetlanie co 500 ms
}
