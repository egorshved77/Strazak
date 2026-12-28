#include <Arduino.h>
#include "sensors.h"
#include "config.h"
#include "shared_state.h"
#include "tasks.h"

void initSensors() {
  pinMode(PIN_TRIG_CENTER, OUTPUT);
  pinMode(PIN_ECHO_CENTER, INPUT);

  pinMode(PIN_TRIG_LEFT, OUTPUT);
  pinMode(PIN_ECHO_LEFT, INPUT);

  pinMode(PIN_TRIG_RIGHT, OUTPUT);
  pinMode(PIN_ECHO_RIGHT, INPUT);
}

long getDistance(int trig, int echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  long duration = pulseIn(echo, HIGH, 15000); // 15 ms ≈ 2.5 m zasięgu — wystarczy
  // POPRAWKA: <150 us to <2.5 cm — poniżej zakresu HC-SR04. Takie odczyty
  // (0-2 cm w logach) to szum/przesłuch, nie przeszkoda.
  if (duration < 150) return 999;
  return duration * 0.034 / 2;
}

// Mediana z 3 pomiarów — pojedynczy błędny odczyt (przesłuch między
// czujnikami, zakłócenia od silników) nie przejdzie do logiki jazdy.
static long medianDistance(int trig, int echo) {
  long a = getDistance(trig, echo);
  vTaskDelay(pdMS_TO_TICKS(5)); // przerwa, by wygasły echa poprzedniego pomiaru
  long b = getDistance(trig, echo);
  vTaskDelay(pdMS_TO_TICKS(5));
  long c = getDistance(trig, echo);

  if (a > b) { long t = a; a = b; b = t; }
  if (b > c) { long t = b; b = c; c = t; }
  if (a > b) { long t = a; a = b; b = t; }
  return b;
}

// ====================================================================
// TASK 1: czujniki ultradźwiękowe.
// pulseIn() blokuje do 30 ms na czujnik — dlatego pomiary mają własny
// task, a logika jazdy tylko czyta gotowe wyniki ze stanu współdzielonego.
// (Wcześniej driveTask sam mierzył 3 czujniki co 10 ms — realnie cykl
// trwał do ~100 ms i blokował reakcję na ogień.)
// ====================================================================
void ultrasonicTask(void *pvParameters) {
  for (;;) {
    long c = medianDistance(PIN_TRIG_CENTER, PIN_ECHO_CENTER);
    vTaskDelay(pdMS_TO_TICKS(10)); // przerwa między czujnikami przeciw przesłuchom
    long l = medianDistance(PIN_TRIG_LEFT, PIN_ECHO_LEFT);
    vTaskDelay(pdMS_TO_TICKS(10));
    long r = medianDistance(PIN_TRIG_RIGHT, PIN_ECHO_RIGHT);
    sharedSetDistances(c, l, r);
    vTaskDelay(pdMS_TO_TICKS(ULTRA_PERIOD_MS));
  }
}
