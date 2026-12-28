#include <Arduino.h>
#include "config.h"
#include "shared_state.h"
#include "tasks.h"

// ====================================================================
// TASK 4: obsługa pompy — jedyny właściciel PIN_PUMP.
// Pompa w stanie EXTINGUISH. PUMP_FAST_SHOOT=1: ogień widoczny → strzał
// od razu (wieżyczka śledzi, nie czeka na aim lock). PUMP_FAST_SHOOT=0:
// wymaga stabilnego aimLocked (dłuższe celowanie).
//
// (W starym kodzie wywoływano shootWater(false) — pompa nigdy nie mogła
//  się włączyć. Dodatkowo wyjście awaryjne: zmiana stanu natychmiast
//  wyłącza pompę.)
// ====================================================================
void pumpTask(void *pvParameters) {
  pinMode(PIN_PUMP, OUTPUT);
  digitalWrite(PIN_PUMP, LOW);

#if PUMP_TEST_ON_BOOT
  // Test sprzętu: strzał bez żadnych warunków. Jeśli tu nie ma wody,
  // problem jest w elektronice/pompie, nie w logice.
  vTaskDelay(pdMS_TO_TICKS(2000));
  Serial.println("PUMP: TEST ON");
  digitalWrite(PIN_PUMP, HIGH);
  vTaskDelay(pdMS_TO_TICKS(500));
  digitalWrite(PIN_PUMP, LOW);
  Serial.println("PUMP: TEST OFF");
#endif

  bool pumping = false;
  unsigned long pumpStart = 0;
  unsigned long lastPumpEnd = 0;

  for (;;) {
    RobotData d = sharedGet();
    unsigned long now = millis();

#if PUMP_FAST_SHOOT
    bool allowed = (d.state == SystemState::Extinguish) && d.fireVisible;
#else
    bool allowed = (d.state == SystemState::Extinguish) && d.fireVisible && d.aimLocked;
#endif

    if (!pumping && allowed && (now - lastPumpEnd > PUMP_COOLDOWN_MS)) {
      digitalWrite(PIN_PUMP, HIGH);
      pumping = true;
      pumpStart = now;
      Serial.println("PUMP: ON");
    }

    if (pumping && ((now - pumpStart > PUMP_ON_MS) || d.state != SystemState::Extinguish)) {
      digitalWrite(PIN_PUMP, LOW);
      pumping = false;
      lastPumpEnd = now;
      sharedSetLastPumpEnd(now);
      Serial.println("PUMP: OFF");
    }

    vTaskDelay(pdMS_TO_TICKS(PUMP_PERIOD_MS));
  }
}
