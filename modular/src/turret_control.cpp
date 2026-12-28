#include <Arduino.h>
#include "Turret.h"
#include "config.h"
#include "shared_state.h"
#include "tasks.h"

// Obiekt Turret jest używany WYŁĄCZNIE przez flameTask — żaden inny task
// nie dotyka go bezpośrednio. Wyniki publikowane są przez sharedSetFlame()
// pod mutexem (wcześniej driveTask czytał pola Turreta bez synchronizacji).
static Turret turret(PIN_FLAME_UP, PIN_FLAME_DOWN, PIN_FLAME_LEFT, PIN_FLAME_RIGHT);

void initTurretSystem() {
  // begin() wykonuje kalibrację otoczenia (~1 s) — startować BEZ ognia w polu widzenia
  turret.begin(PIN_SERVO_H, PIN_SERVO_V);
}

// ====================================================================
// TASK 2: czujniki płomienia + wieżyczka.
// - W stanie SEARCH: pełny skan wieżyczką (krok 1 algorytmu). Jeśli skan
//   nic nie znajdzie, zgłasza scanDone — wtedy driveTask obraca podwozie.
// - W pozostałych stanach: ciągłe śledzenie ognia (track).
// ====================================================================
void flameTask(void *pvParameters) {
  unsigned long nextScanAllowed = 0;
#if FlameSensorLog
  bool prevFireVisible = false;
  unsigned long lastFireLog = 0;
#endif

  for (;;) {
    RobotData d = sharedGet();

    if (d.state == SystemState::Search && !turret.isFireVisible() && millis() > nextScanAllowed) {
      int angleH = turret.scanHorizontal(); // blokujące (~3 s) — OK, robot stoi
      if (angleH >= 0) {
        turret.scanVertical(angleH);
        turret.track(false); // обновить EMA после скана, без движения серв
        turret.logFlameSensors("SCAN");
        // daj track() czas na potwierdzenie (m.in. analizę migotania) zanim zaczniemy nowy skan
        nextScanAllowed = millis() + 3000;
      } else {
        sharedSetScanDone(true); // nic nie znaleziono -> driveTask obróci podwozie
        nextScanAllowed = millis() + 1000;
      }
    } else if (d.state == SystemState::Search) {
      // В SEARCH: EMA-фильтры обновляем ВСЕГДА (иначе isFireVisible не сработает),
      // но двигаем сервы только если огонь уже виден — иначе башня дрейфует к лампам.
      turret.track(turret.isFireVisible());
    } else {
      // APPROACH / EXTINGUISH / VERIFY — огонь уже найден, всегда следим.
      turret.track();
    }

    bool fireVisible = turret.isFireVisible();
#if FlameSensorLog
    if (fireVisible && !prevFireVisible) {
      turret.logFlameSensors("FOUND");
      lastFireLog = millis();
    } else if (fireVisible && millis() - lastFireLog > 1000) {
      turret.logFlameSensors("TRACK");
      lastFireLog = millis();
    }
    prevFireVisible = fireVisible;
#endif

    sharedSetFlame(fireVisible, turret.isFireClose(), turret.isAimLocked(), turret.getOffsetH(),
                   turret.getFlameAvg(), turret.getFireThreshold());
    vTaskDelay(pdMS_TO_TICKS(FLAME_PERIOD_MS));
  }
}
