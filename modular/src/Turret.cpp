#include "Turret.h"

Turret::Turret(int pinUp, int pinDown, int pinLeft, int pinRight)
  : horizontal(HorizontalStart, HorizontalLimitLow, HorizontalLimitHigh),
    vertical(VerticalStart, VerticalLimitLow, VerticalLimitHigh) {
  ldrUp = pinUp;
  ldrDown = pinDown;
  ldrLeft = pinLeft;
  ldrRight = pinRight;

  prevErrorVert = 0;
  errorVert = 0;
  derivVert = 0;
  angleVert = VerticalStart;
  prevErrorHoriz = 0;
  errorHoriz = 0;
  derivHoriz = 0;
  angleHoriz = HorizontalStart;

  filteredUp = 0;
  filteredDown = 0;
  filteredLeft = 0;
  filteredRight = 0;

  ambientLevel = 4095;
  flickMin = 4095;
  flickMax = 0;
  flickerSpread = 0;
  flickWindowStart = 0;

  lastTrackTime = 0;
  lockedSince = 0;
}

void Turret::begin(int pinHoriz, int pinVert) {
  // Serwa podłączane pojedynczo z dłuższą przerwą — mniejszy skok prądu przy starcie.
  // 600 ms zamiast 300 ms: dajemy czas zasilaczowi na ustabilizowanie napięcia
  // po skoku prądowym przy ruchu serwa do pozycji startowej.
  horizontal.begin(pinHoriz);
  delay(600);
  vertical.begin(pinVert);
  delay(600); // czekamy aż serwo dojedzie do VerticalStart przed kalibracją

  calibrateAmbient();
  seedFilters();
  flickWindowStart = millis();

  Serial.printf("Deadzone H: %d V: %d\n", HorizontalDeadzone, VerticalDeadzone);
  Serial.printf("KpH: %.4f KdH: %.4f | KpV: %.4f KdV: %.4f\n", KpH, KdH, KpV, KdV);
  Serial.printf("TimeStep: %d ms, EMA Alpha: %.2f\n", TimeStep, EmaAlpha);
}

void Turret::seedFilters() {
  filteredUp = analogRead(ldrUp);
  filteredDown = analogRead(ldrDown);
  filteredLeft = analogRead(ldrLeft);
  filteredRight = analogRead(ldrRight);
}

// Pomiar poziomu otoczenia (~1 s). Robot musi startowac BEZ ognia w polu widzenia.
// Dzieki temu prog detekcji jest wzgledny - dziala i w sloncu, i w ciemnosci.
void Turret::calibrateAmbient() {
  const int samples = 50;
  long sum = 0;
  for (int i = 0; i < samples; i++) {
    sum += (analogRead(ldrUp) + analogRead(ldrDown) + analogRead(ldrLeft) + analogRead(ldrRight)) / 4;
    delay(20);
  }
  ambientLevel = (float)sum / samples;
  Serial.printf("Kalibracja otoczenia: %.0f (prog ognia: < %.0f)\n",
                ambientLevel, ambientLevel - FireDetectMargin);
}

void Turret::track(bool moveServos) {
  if (millis() - lastTrackTime > TimeStep) {
    // --- ВСЕГДА: читаем датчики, обновляем EMA и детектор мерцания ---
    // Без этого isFireVisible() работает на устаревших данных и не видит огонь.
    int rawUp    = analogRead(ldrUp);
    int rawDown  = analogRead(ldrDown);
    int rawLeft  = analogRead(ldrLeft);
    int rawRight = analogRead(ldrRight);

    filteredUp    = (EmaAlpha * rawUp)    + ((1.0 - EmaAlpha) * filteredUp);
    filteredDown  = (EmaAlpha * rawDown)  + ((1.0 - EmaAlpha) * filteredDown);
    filteredLeft  = (EmaAlpha * rawLeft)  + ((1.0 - EmaAlpha) * filteredLeft);
    filteredRight = (EmaAlpha * rawRight) + ((1.0 - EmaAlpha) * filteredRight);

    float rawAvg = (rawUp + rawDown + rawLeft + rawRight) / 4.0f;
    if (rawAvg < flickMin) flickMin = rawAvg;
    if (rawAvg > flickMax) flickMax = rawAvg;
    if (millis() - flickWindowStart >= FlickerWindowMs) {
      flickerSpread = flickMax - flickMin;
      flickMin = 4095;
      flickMax = 0;
      flickWindowStart = millis();
    }

    errorVert  = filteredDown - filteredUp;
    errorHoriz = filteredRight - filteredLeft;
    if (abs(errorVert)  < VerticalDeadzone)   errorVert  = 0;
    if (abs(errorHoriz) < HorizontalDeadzone) errorHoriz = 0;

    // --- ТОЛЬКО при moveServos=true: двигаем сервы по PID ---
    if (moveServos) {
      if (errorVert != 0) {
        // Nie podnosic wieżyczki w stronę lampy/sufitu (U jasny, D ciemny).
        if (errorVert > 0 && isOverheadGlare(filteredUp, filteredDown)) {
          errorVert = 0;
        }
        derivVert = errorVert - prevErrorVert;
        float outputVert = (KpV * errorVert) + (KdV * derivVert);
        prevErrorVert = errorVert;
        outputVert = constrain(outputVert, -MaxStepsDegree, MaxStepsDegree);
        angleVert += outputVert;
        angleVert = constrain(angleVert, VerticalLimitLow, VerticalTrackLimitHigh);
        vertical.setAngle((int)angleVert);
      } else {
        // POPRAWKA: bez tego pochodna "zamarzała" na wartości sprzed deadzone
        // i isAimLocked() potrafiło nigdy nie wrócić -> pompa przestawała strzelać
        derivVert = 0;
        prevErrorVert = 0;
      }

      if (errorHoriz != 0) {
        derivHoriz = errorHoriz - prevErrorHoriz;
        float outputHoriz = (KpH * errorHoriz) + (KdH * derivHoriz);
        prevErrorHoriz = errorHoriz;
        outputHoriz = constrain(outputHoriz, -MaxStepsDegree, MaxStepsDegree);
        angleHoriz += outputHoriz;
        angleHoriz = constrain(angleHoriz, HorizontalLimitLow, HorizontalLimitHigh);
        horizontal.setAngle((int)angleHoriz);
      } else {
        derivHoriz = 0;
        prevErrorHoriz = 0;
      }
    }

    lastTrackTime = millis();
  }
}

int Turret::scanHorizontal() {
  int step = 0;
  int minAngle = -1;
  float minValue = 4095;
  vertical.setAngle(VerticalStart); // Keep vertical fixed during horizontal scan
  for (int angle = HorizontalLimitLow; angle <= HorizontalLimitHigh; angle += ScanStepsDegreeHoriz) {
    horizontal.setAngle(angle);
    delay(100); // POPRAWKA: najpierw czekamy az serwo dojedzie, POTEM czytamy
    scanHorizData[step] = (analogRead(ldrLeft) + analogRead(ldrRight)) / 2.0f;

    if (scanHorizData[step] < minValue) {
      minValue = scanHorizData[step];
      minAngle = angle;
    }
    step++;
  }

  // POPRAWKA: minimum istnieje zawsze - liczy sie tylko, jesli jest wyraznie
  // jasniejsze od otoczenia. Inaczej skan "znajdowalby ogien" w sloncu.
  if (minValue >= ambientLevel - FireDetectMargin) {
    horizontal.setAngle(HorizontalStart);
    return -1;
  }

  horizontal.setAngle(minAngle);
  delay(100);
  if (!passesFireChecks(analogRead(ldrUp), analogRead(ldrDown),
                        analogRead(ldrLeft), analogRead(ldrRight))) {
    horizontal.setAngle(HorizontalStart);
    return -1;
  }
  return minAngle;
}

int Turret::scanVertical(int startAngleHoriz) {
  int step = 0;
  int minAngle = -1;
  float minValue = 4095;
  horizontal.setAngle(startAngleHoriz);
  for (int angle = VerticalLimitLow; angle <= VerticalScanLimitHigh; angle += ScanStepsDegreeVert) {
    vertical.setAngle(angle);
    delay(100);
    scanVertData[step] = (analogRead(ldrUp) + analogRead(ldrDown)) / 2.0f;

    if (scanVertData[step] < minValue) {
      minValue = scanVertData[step];
      minAngle = angle;
    }
    step++;
  }

  if (minValue >= ambientLevel - FireDetectMargin) {
    minAngle = -1;
  }

  if (minAngle != -1) {
    vertical.setAngle(minAngle);
    delay(100);
    if (!passesFireChecks(analogRead(ldrUp), analogRead(ldrDown),
                          analogRead(ldrLeft), analogRead(ldrRight))) {
      minAngle = -1;
    }
  }

  if (minAngle == -1) {
    vertical.setAngle(VerticalStart);
  } else {
    vertical.setAngle(minAngle);
    angleHoriz = startAngleHoriz;
    angleVert = minAngle;
    prevErrorHoriz = 0;
    prevErrorVert = 0;
    errorHoriz = 0;
    errorVert = 0;
    seedFilters(); // filtry startuja od aktualnych odczytow, zamiast zbiegac sekundami
  }

  return minAngle;
}

void Turret::lookAt(int angleH, int angleV) {
  horizontal.setAngle(angleH);
  vertical.setAngle(angleV);
}

// Dawne shouldFire() - sama decyzja o wycelowaniu. Sterowanie pompa
// przeniesione do pumpTask (osobny task, bez wyscigow na pinie pompy).
bool Turret::isAimLocked() {
  bool deadzoneOk = abs(errorVert) < ShootVerticalThreshold && abs(errorHoriz) < ShootHorizontalThreshold;
  bool targetStopped = abs(derivVert) < ShootTargetStoppedThreshold && abs(derivHoriz) < ShootTargetStoppedThreshold;
  bool conditionsMet = deadzoneOk && targetStopped && isFireVisible();

  // Diagnostyka co 1 s: który warunek blokuje strzał
  static unsigned long lastAimLog = 0;
  if (millis() - lastAimLog > 1000) {
    Serial.printf("AIM: deadzone=%d stopped=%d fire=%d | errH=%.0f errV=%.0f dH=%.0f dV=%.0f\n",
                  deadzoneOk, targetStopped, isFireVisible(),
                  errorHoriz, errorVert, derivHoriz, derivVert);
    lastAimLog = millis();
  }

  if (conditionsMet) {
    if (lockedSince == 0) {
      lockedSince = millis();
    }
    if (millis() - lockedSince > ShootLockDuration) {
      return true;
    }
  } else {
    lockedSince = 0;
  }
  return false;
}

float Turret::getHorizontalError() const {
  return errorHoriz;
}

float Turret::getVerticalError() const {
  return errorVert;
}

float Turret::getOffsetH() const {
  return angleHoriz - HorizontalStart;
}

bool Turret::isOverheadGlare(float up, float down) const {
  float fireThr = ambientLevel - FireDetectMargin;
  return (up < fireThr) && (down > fireThr) && ((down - up) > OverheadMinSpread);
}

// POPRAWKA (czulosc na slonce / sufit):
// - prog wzgledny, migotanie,
// - odrzucenie bocznego slonca (sunGlare),
// - odrzucenie lampy/sufitu (overhead: U jasny, D ciemny).
bool Turret::passesFireChecks(float up, float down, float left, float right) const {
  float fireThr = ambientLevel - FireDetectMargin;
  float sensors[4] = {up, down, left, right};
  float avg = (up + down + left + right) / 4.0f;
  float minS = sensors[0];
  float maxS = sensors[0];
  int litCount = 0;

  for (int i = 0; i < 4; i++) {
    if (sensors[i] < fireThr) litCount++;
    if (sensors[i] < minS) minS = sensors[i];
    if (sensors[i] > maxS) maxS = sensors[i];
  }

  bool brightEnough = avg < fireThr;
  bool strongSignal = avg < (fireThr - FireStrongMargin);
  int minLit = strongSignal ? 2 : FireMinLitSensors;
  bool enoughSensors = litCount >= minLit;
  bool sunGlare = (maxS > ambientLevel - FireDetectMargin / 2)
                  && ((maxS - minS) > SunGlareMinSpread);
  bool overhead = isOverheadGlare(up, down);
  bool verticalBalanced = (up < fireThr && down < fireThr)
                          || (abs(up - down) < VerticalBalanceMax);
  bool pointingUp = angleVert > VerticalFireMaxAngle;
  bool marginal = brightEnough && !strongSignal;
  bool deepEnough = minS < (fireThr - FlameDeepMinMargin);
  bool enoughContrast = (maxS - minS) >= FlameMinContrast;
  bool marginalOk = !marginal || (deepEnough && enoughContrast);
#if UseFlickerCheck
  bool flickerOk = flickerSpread > FlickerMinSpread;
  return brightEnough && enoughSensors && !sunGlare && !overhead
         && verticalBalanced && !pointingUp && marginalOk && flickerOk;
#else
  return brightEnough && enoughSensors && !sunGlare && !overhead
         && verticalBalanced && !pointingUp && marginalOk;
#endif
}

bool Turret::isFireVisible() const {
  return passesFireChecks(filteredUp, filteredDown, filteredLeft, filteredRight);
}

// Bardzo silny sygnał IR = fizycznie blisko płomienia. Sonar nie odbija się od
// ognia — drive_task używa tego jako sygnału „cofnij”, nie jako warunku strzału.
bool Turret::isFireClose() const {
  return getFlameAvg() < ambientLevel - FireCloseMargin;
}

float Turret::getFlameAvg() const {
  return (filteredUp + filteredDown + filteredLeft + filteredRight) / 4.0f;
}

float Turret::getFireThreshold() const {
  return ambientLevel - FireDetectMargin;
}

#if FlameSensorLog
void Turret::logFlameSensors(const char* tag) const {
  float avg = (filteredUp + filteredDown + filteredLeft + filteredRight) / 4.0f;
  float fireThr = ambientLevel - FireDetectMargin;
  float closeThr = ambientLevel - FireCloseMargin;
  bool brightEnough = avg < fireThr;
  Serial.printf("FLAME[%s]: U=%.0f D=%.0f L=%.0f R=%.0f avg=%.0f\n",
                tag, filteredUp, filteredDown, filteredLeft, filteredRight, avg);
  int litCount = 0;
  float vals[4] = {filteredUp, filteredDown, filteredLeft, filteredRight};
  float minS = vals[0], maxS = vals[0];
  for (int i = 0; i < 4; i++) {
    if (vals[i] < fireThr) litCount++;
    if (vals[i] < minS) minS = vals[i];
    if (vals[i] > maxS) maxS = vals[i];
  }
  bool sunGlare = (maxS > ambientLevel - FireDetectMargin / 2)
                  && ((maxS - minS) > SunGlareMinSpread);
  bool overhead = isOverheadGlare(filteredUp, filteredDown);
  bool verticalBalanced = (filteredUp < fireThr && filteredDown < fireThr)
                          || (abs(filteredUp - filteredDown) < VerticalBalanceMax);
  bool pointingUp = angleVert > VerticalFireMaxAngle;
  bool strongSignal = avg < (fireThr - FireStrongMargin);
  bool marginal = brightEnough && !strongSignal;
  bool deepEnough = minS < (fireThr - FlameDeepMinMargin);
  bool enoughContrast = (maxS - minS) >= FlameMinContrast;
  bool ceilReject = overhead || !verticalBalanced || pointingUp
                    || (marginal && (!deepEnough || !enoughContrast));
  Serial.printf("  ambient=%.0f fireThr=%.0f bright=%d lit=%d/4 ceil=%d vAng=%.0f vis=%d\n",
                ambientLevel, fireThr, brightEnough, litCount, ceilReject,
                angleVert, isFireVisible());
#if UseFlickerCheck
  Serial.printf("  flicker=%.0f flickOk=%d (min=%d)\n",
                flickerSpread, flickerSpread > FlickerMinSpread, FlickerMinSpread);
#endif
  Serial.printf("  errH=%.0f errV=%.0f angleH=%.0f angleV=%.0f\n",
                errorHoriz, errorVert, angleHoriz, angleVert);
}
#else
void Turret::logFlameSensors(const char* tag) const {
  (void)tag;
}
#endif
