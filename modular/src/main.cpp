#include <Arduino.h>
#include <esp_system.h>
#include "config.h"
#include "shared_state.h"
#include "sensors.h"
#include "motors.h"
#include "tasks.h"

// ====================================================================
// Robot strażacki — architektura FreeRTOS:
//   Task 1: ultrasonicTask — czujniki odległości   (core 0)
//   Task 2: flameTask      — płomień + wieżyczka   (core 0)
//   Task 3: driveTask      — maszyna stanów, jazda (core 1)
//   Task 4: pumpTask       — pompa                 (core 1)
// Wymiana danych wyłącznie przez shared_state (mutex).
// ====================================================================

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.printf("Reset reason: %d (12=brownout)\n", (int)esp_reset_reason());

  sharedInit();        // mutex MUSI istnieć przed startem tasków
  initSensors();
  initMotors();
  delay(2000);         // БП стабилизируется перед attach() серв — иначе brownout
  initTurretSystem();  // zawiera kalibrację otoczenia (~1 s, bez ognia w polu widzenia!)
  delay(1000);

  xTaskCreatePinnedToCore(ultrasonicTask, "Ultra", 4096, NULL, 2, NULL, 0); // 4096: pulseIn x3 + FreeRTOS overhead
  xTaskCreatePinnedToCore(flameTask,      "Flame", 4096, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(driveTask,      "Drive", 4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(pumpTask,       "Pump",  2048, NULL, 4, NULL, 1);

  Serial.println("FreeRTOS tasks started");
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000)); // wszystko robią taski
}
