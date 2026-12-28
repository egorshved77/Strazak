#include <Arduino.h>
#include "sensors.h"
#include "motors.h"

void initTurretSystem();
void updateTurretSystem();
float getTurretHorizontalError();
bool isFireVisible();
void updateDrive();  // Forward declaration for FreeRTOS task

const int safeDist = 30;     
const int minDist = 10;      
const int speedMove = 150;   
const int speedTurn = 150;  
const int fireTurnDeadzone = 100;

enum class DrivePhase {
  Forward,
  BackingUp,
  Turning
};

DrivePhase drivePhase = DrivePhase::Forward;
unsigned long drivePhaseUntil = 0;
bool turnLeftAfterBackup = false;

// FreeRTOS task prototypes
void turretTask(void *pvParameters);
void driveTask(void *pvParameters);

// FreeRTOS tasks
void turretTask(void *pvParameters) {
  while(1) {
    updateTurretSystem();
    vTaskDelay(50 / portTICK_PERIOD_MS);  // 50ms update rate
  }
}

void driveTask(void *pvParameters) {
  while(1) {
    updateDrive();
    vTaskDelay(10 / portTICK_PERIOD_MS);  // 10ms update rate
  }
}

void setup() {
  Serial.begin(115200);
  initSensors();
  initMotors();
  initTurretSystem();
  delay(3000);
  
  // Create FreeRTOS tasks
  // Turret task: priority 2 (higher priority)
  xTaskCreate(turretTask, "Turret", 4096, NULL, 2, NULL);
  
  // Drive task: priority 1 (lower priority)
  xTaskCreate(driveTask, "Drive", 4096, NULL, 1, NULL);
  
  Serial.println("FreeRTOS tasks created!");
}

void loop() {
  // Main loop is now handled by FreeRTOS scheduler
  vTaskDelay(1000 / portTICK_PERIOD_MS);  // Idle delay
}

void updateDrive() {
  const unsigned long now = millis();
  long distC = getDistance(trigCenter, echoCenter);
  long distL = getDistance(trigLeft, echoLeft);
  long distR = getDistance(trigRight, echoRight);
  float fireError = getTurretHorizontalError();
  bool fireVis = isFireVisible();

  static bool prevFireVis = false;
  if (fireVis != prevFireVis) {
    if (fireVis) {
      Serial.printf("*** FIRE DETECTED at distance %ld cm ***\n", distC);
    } else {
      Serial.println("*** FIRE LOST ***");
    }
    prevFireVis = fireVis;
  }

  Serial.printf("DRIVE: Fire=%d Dist[C:%ld L:%ld R:%ld] Error=%.0f Phase=%d\n", 
                fireVis, distC, distL, distR, fireError, (int)drivePhase);

  if (!fireVis) {
    stopMotors();
    drivePhase = DrivePhase::Forward;
    drivePhaseUntil = 0;
    return;
  }

  switch (drivePhase) {
    case DrivePhase::Forward:
      if (distC <= minDist && distL <= minDist && distR <= minDist) {
        moveBackward(speedMove);
        drivePhase = DrivePhase::BackingUp;
        drivePhaseUntil = now + 700;
        return;
      }

      if (distC <= safeDist) {
        turnLeftAfterBackup = distL > distR;
        if (turnLeftAfterBackup) {
          turnLeft(speedTurn);
        } else {
          turnRight(speedTurn);
        }
        drivePhase = DrivePhase::Turning;
        drivePhaseUntil = now + 400;
        return;
      }

      if (abs(fireError) > fireTurnDeadzone) {
        // Drive forward while biasing turn: reduce speed on the side of the target
        int bias = speedMove / 2; // how much to reduce
        if (fireError > 0) {
          // target is to the right -> slow LEFT motor to turn right
          setMotorSpeeds(max(0, speedMove - bias), speedMove);
          Serial.printf("  -> Turn RIGHT (slow L motor) Error=%.0f\n", fireError);
        } else {
          // target is to the left -> slow RIGHT motor to turn left
          setMotorSpeeds(speedMove, max(0, speedMove - bias));
          Serial.printf("  -> Turn LEFT (slow R motor) Error=%.0f\n", fireError);
        }
      } else {
        setMotorSpeeds(speedMove, speedMove);
        Serial.println("  -> Straight");
      }
      break;

    case DrivePhase::BackingUp:
      moveBackward(speedMove);
      if (now >= drivePhaseUntil) {
        turnLeftAfterBackup = distL > distR;
        if (turnLeftAfterBackup) {
          turnLeft(speedTurn);
        } else {
          turnRight(speedTurn);
        }
        drivePhase = DrivePhase::Turning;
        drivePhaseUntil = now + 400;
      }
      break;

    case DrivePhase::Turning:
      if (turnLeftAfterBackup) {
        turnLeft(speedTurn);
      } else {
        turnRight(speedTurn);
      }

      if (now >= drivePhaseUntil) {
        stopMotors();
        drivePhase = DrivePhase::Forward;
        drivePhaseUntil = 0;
      }
      break;
  }
}

