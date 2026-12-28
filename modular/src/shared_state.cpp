#include "shared_state.h"

static RobotData g_data;
static SemaphoreHandle_t g_mutex = NULL;

void sharedInit() {
  g_mutex = xSemaphoreCreateMutex();
  configASSERT(g_mutex != NULL);
}

RobotData sharedGet() {
  RobotData copy;
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  copy = g_data;
  xSemaphoreGive(g_mutex);
  return copy;
}

void sharedSetDistances(long c, long l, long r) {
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  g_data.distC = c;
  g_data.distL = l;
  g_data.distR = r;
  xSemaphoreGive(g_mutex);
}

void sharedSetFlame(bool fireVisible, bool fireClose, bool aimLocked, float offsetH,
                    float flameAvg, float fireThr) {
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  g_data.fireVisible   = fireVisible;
  g_data.fireClose     = fireClose;
  g_data.aimLocked     = aimLocked;
  g_data.turretOffsetH = offsetH;
  g_data.flameAvg      = flameAvg;
  g_data.fireThr       = fireThr;
  xSemaphoreGive(g_mutex);
}

void sharedSetScanDone(bool done) {
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  g_data.scanDone = done;
  xSemaphoreGive(g_mutex);
}

void sharedSetLastPumpEnd(unsigned long ms) {
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  g_data.lastPumpEnd = ms;
  xSemaphoreGive(g_mutex);
}

void sharedSetState(SystemState s) {
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  g_data.state = s;
  xSemaphoreGive(g_mutex);
}
