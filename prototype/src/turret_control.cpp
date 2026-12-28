#include <Arduino.h>
#include "Turret.h"

static constexpr int SensorPinUp = 35;
static constexpr int SensorPinDown = 34;
static constexpr int SensorPinLeft = 33;
static constexpr int SensorPinRight = 32;

static constexpr int ServoPinHorizontal = 19;
static constexpr int ServoPinVertical = 18;

static constexpr int PumpPin = 17;

static Turret fireTurret(SensorPinUp, SensorPinDown, SensorPinLeft, SensorPinRight);

void initTurretSystem() {
  fireTurret.begin(ServoPinHorizontal, ServoPinVertical, PumpPin);
  delay(500);
}

void updateTurretSystem() {
  fireTurret.track();
  fireTurret.shootWater(false);
}

float getTurretHorizontalError() {
  return fireTurret.getHorizontalError();
}

bool isFireVisible() {
  return fireTurret.isFireVisible();
}