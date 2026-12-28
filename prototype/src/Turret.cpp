#include "Turret.h"

Turret::Turret(int pinUp, int pinDown, int pinLeft, int pinRight)
  : horizontal(HorizontalStart, HorizontalLimitLow, HorizontalLimitHigh), vertical(VerticalStart, VerticalLimitLow, VerticalLimitHigh) {
  // Initialize LDR pins
  ldrUp = pinUp;
  ldrDown = pinDown;
  ldrLeft = pinLeft;
  ldrRight = pinRight;

  // Initialize PID variables
  prevErrorVert = 0;
  angleVert = VerticalStart;
  prevErrorHoriz = 0;
  angleHoriz = HorizontalStart;

  // Initialize moving average filter variables
  filteredUp = 0;
  filteredDown = 0;
  filteredLeft = 0;
  filteredRight = 0;

  lastTrackTime=0;
}

void Turret::begin(int pinHoriz, int pinVert, int pinPump) {
  horizontal.begin(pinHoriz);
  vertical.begin(pinVert);
  pumpPin = pinPump;

  // Initialize filtered values with initial readings
  filteredUp = analogRead(ldrUp);
  filteredDown = analogRead(ldrDown);
  filteredLeft = analogRead(ldrLeft);
  filteredRight = analogRead(ldrRight);

  pinMode(pumpPin, OUTPUT);

  Serial.printf("Deadzone H: %d V: %d\n", HorizontalDeadzone, VerticalDeadzone);
  Serial.printf("KpH: %.4f KdH: %.4f\n", KpH, KdH);
  Serial.printf("KpV: %.4f KdV: %.4f\n", KpV, KdV);
  Serial.printf("TimeStep: %d ms\n", TimeStep);
  Serial.printf("EMA Alpha: %.2f\n", EmaAlpha);

}

void Turret::track() {
  if (millis() - lastTrackTime > TimeStep) {
    // Read raw LDR values
    int rawUp = analogRead(ldrUp);
    int rawDown = analogRead(ldrDown);
    int rawLeft = analogRead(ldrLeft);
    int rawRight = analogRead(ldrRight);

    // Apply exponential moving average filter
    filteredUp = (EmaAlpha * rawUp) + ((1.0 - EmaAlpha) * filteredUp);
    filteredDown = (EmaAlpha * rawDown) + ((1.0 - EmaAlpha) * filteredDown);
    filteredLeft = (EmaAlpha * rawLeft) + ((1.0 - EmaAlpha) * filteredLeft);
    filteredRight = (EmaAlpha * rawRight) + ((1.0 - EmaAlpha) * filteredRight);

    // Calculate errors
    errorVert = filteredDown - filteredUp;
    errorHoriz = filteredRight - filteredLeft;

    if (abs(errorVert) < VerticalDeadzone) {
      errorVert = 0;
    }
    if (abs(errorHoriz) < HorizontalDeadzone) {
      errorHoriz = 0;
    }

    if (errorVert != 0) {
      // PID calculations for vertical axis    
      derivVert = errorVert - prevErrorVert;
      float outputVert = (KpV * errorVert) + (KdV * derivVert);
      prevErrorVert = errorVert;

      if (errorVert != 0) {
        outputVert = constrain(outputVert, -MaxStepsDegree, MaxStepsDegree); // Limit the output to prevent large jumps
        angleVert += outputVert;
      }

      angleVert = constrain(angleVert, VerticalLimitLow, VerticalLimitHigh);
      vertical.setAngle((int)angleVert);
    }

    if (errorHoriz !=0){
      // PID calculations for horizontal axis
      derivHoriz = errorHoriz - prevErrorHoriz;
      float outputHoriz = (KpH * errorHoriz) + (KdH * derivHoriz);
      prevErrorHoriz = errorHoriz;

      if (errorHoriz != 0) {
        outputHoriz = constrain(outputHoriz, -MaxStepsDegree, MaxStepsDegree); // Limit the output to prevent large jumps
        angleHoriz += outputHoriz;
      }

      angleHoriz = constrain(angleHoriz, HorizontalLimitLow, HorizontalLimitHigh);
      horizontal.setAngle((int)angleHoriz);
    }
    
    // Print debug information
    Serial.print("ErrV: ");
    Serial.print(errorVert);
    Serial.print(" | ErrH: ");
    Serial.print(errorHoriz);
    
    Serial.print(" | U:");
    Serial.print(filteredUp);
    Serial.print(" D:");
    Serial.print(filteredDown);
    Serial.print(" L:");
    Serial.print(filteredLeft);
    Serial.print(" R:");
    Serial.print(filteredRight);
    Serial.print(" | AngleV: ");
    Serial.print(angleVert);
    Serial.print(" | AngleH: ");
    Serial.println(angleHoriz);
    
    lastTrackTime = millis();
  }
}

int Turret::scanHorizontal() {
  int step = 0;
  int minAngle = -1; // Here fire is
  float minValue = 4095; // Max ADC value for ESP32
  vertical.setAngle(VerticalStart); // Keep vertical fixed during horizontal scan
  for (int angle = HorizontalLimitLow; angle <= HorizontalLimitHigh; angle += ScanStepsDegreeHoriz) {
    Serial.printf("Scanning angle: %d\n", angle);
    horizontal.setAngle(angle);
    scanHorizData[step] = analogRead(ldrLeft) + analogRead(ldrRight);

    if (scanHorizData[step] < minValue) {
        minValue = scanHorizData[step];
        minAngle = step * ScanStepsDegreeHoriz + HorizontalLimitLow;
    }
    
    step++;
    delay(100); // Short delay to allow servo to move and stabilize
  }
  horizontal.setAngle(HorizontalStart);
   return minAngle;
}

int Turret::scanVertical(int startAngleHoriz) {
  int step = 0;
  int minAngle = -1; // Here fire is
  float minValue = 4095; // Max ADC value for ESP32
  horizontal.setAngle(startAngleHoriz); // Set horizontal to the angle found in horizontal scan
  for (int angle = VerticalLimitLow; angle <= VerticalLimitHigh; angle += ScanStepsDegreeVert) {
    Serial.printf("Scanning angle: %d\n", angle);
    vertical.setAngle(angle);
    scanVertData[step] = analogRead(ldrUp) + analogRead(ldrDown);

    if (scanVertData[step] < minValue) {
        minValue = scanVertData[step];
        minAngle = step * ScanStepsDegreeVert + VerticalLimitLow;
    }
    
    step++;
    delay(100); // Short delay to allow servo to move and stabilize
  }

  if (minAngle == -1) {
    vertical.setAngle(VerticalStart);
  } else {
    vertical.setAngle(minAngle);
    angleHoriz = startAngleHoriz; // Keep horizontal at the angle found in horizontal scan
    angleVert = minAngle;
    prevErrorHoriz = 0;
    prevErrorVert = 0;
    errorHoriz = 0;
    errorVert = 0;
  }

  return minAngle;
}

void Turret::lookAt(int angleH, int angleV) {
  horizontal.setAngle(angleH);
  vertical.setAngle(angleV);
}

void Turret::shootWater(bool shouldFire) {
  static unsigned long pumpTimer = 0;
  static bool isPumping = false;
  static unsigned long lastFireTime = 0;

  // Turn on the pump if conditions are met and it's not currently pumping or in cooldown
  if (shouldFire && !isPumping && (millis() - lastFireTime > PumpCooldown)) {
      digitalWrite(pumpPin, HIGH);
      pumpTimer = millis();
      isPumping = true;
      Serial.println("Pump On");
  } 

  // Turn off the pump after the specified duration
  if (isPumping && (millis() - pumpTimer > PumpOnDuration)) {
      digitalWrite(pumpPin, LOW);
      isPumping = false;
      lastFireTime = millis();
      Serial.println("Pump Off");
  }
}

bool Turret::shouldFire() {
  bool deadzoneOk = abs(errorVert) < ShootVerticalThreshold && abs(errorHoriz) < ShootHorizontalThreshold;
  bool brightEnough = (filteredUp + filteredDown + filteredLeft + filteredRight)/4 < ShootBrightnessThreshold;
  bool targetStoped = abs(derivVert) < ShootTargetStoppedThreshold  && abs(derivHoriz) < ShootTargetStoppedThreshold;

  static unsigned long targetLockedTime = 0;
  bool conditionsMet = deadzoneOk && brightEnough && targetStoped;
  Serial.printf("Should fire check - Deadzone OK: %d, Bright enough: %d, Target stopped: %d\n", deadzoneOk, brightEnough, targetStoped);

  if (conditionsMet) {
      if (targetLockedTime == 0) {
          targetLockedTime = millis();
      }

      if (millis() - targetLockedTime > ShootLockDuration) {
          Serial.println("Target locked, ready to shoot");
          return true;
      }
  } else {
      targetLockedTime = 0;
  }
  return false;
}

float Turret::getHorizontalError() const {
  return errorHoriz;
}

float Turret::getVerticalError() const {
  return errorVert;
}

bool Turret::isFireVisible() const {
  return (filteredUp + filteredDown + filteredLeft + filteredRight) / 4 < ShootBrightnessThreshold;
}
