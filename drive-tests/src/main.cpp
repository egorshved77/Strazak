#include <Arduino.h>
#include "Motors.h"
#include "Sensors.h"

// ==========================================
//                INICJALIZACJA
// ==========================================
void setup() {
    Serial.begin(115200);
    
    // Inicjalizacja czujników
    initSensors();
    
    // Inicjalizacja silników
    initMotors();
    
    Serial.println("--- Робот-пожарный: Система навигации запущена ---");
    delay(2000); // Pauza przed rozpoczęciem ruchu
}

// ==========================================
//                   PĘTLA
// ==========================================
void loop() {
    // 1. Odczytujemy wszystkie trzy czujniki
    long distL = getDistanceLeft();
    delay(10); // Krótkie przerwy między czujnikami zmniejszają zakłócenia
    long distC = getDistanceCenter();
    delay(10);
    long distR = getDistanceRight();
    delay(10);

    Serial.print("Дистанция | Лев: "); Serial.print(distL);
    Serial.print(" | Центр: "); Serial.print(distC);
    Serial.print(" | Прав: "); Serial.println(distR);

    // 2. Logika autopilota
    if (distC < THRESHOLD) {
        // Przeszkoda prosto przed robotem!
        stopMotors();
        delay(150); // Tłumimy bezwładność
        
        // Sprawdzamy, po której stronie jest więcej miejsca do manewru
        if (distL > distR) {
            Serial.println("  -> Разворот НАЛЕВО");
            turnLeft();
        } else {
            Serial.println("  -> Разворот НАПРАВО");
            turnRight();
        }
        delay(400); // Czas skrętu dopasuj do masy robota
        
    } else if (distL < (THRESHOLD - 10)) {
        // Za blisko ściana po lewej, trzeba odbić w prawo
        Serial.println("  -> Korekta w prawo");
        turnRight();
        delay(100);
        
    } else if (distR < (THRESHOLD - 10)) {
        // Za blisko ściana po prawej, trzeba odbić w lewo
        Serial.println("  -> Korekta w lewo");
        turnLeft();
        delay(100);
        
    } else {
        // Droga wolna, jedziemy prosto
        moveForward();
    }

    delay(50); // Główna pętla nie powinna działać zbyt szybko
}