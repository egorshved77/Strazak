#include <Arduino.h>
#include "config.h"
#include "shared_state.h"
#include "motors.h"
#include "tasks.h"

// ====================================================================
// TASK 3: logika jazdy — właściciel maszyny stanów systemu.
//
// Algorytm (zgodnie z założeniami):
//   1. SEARCH     – wieżyczka skanuje (flameTask); brak ognia po pełnym
//                   skanie -> obrót podwozia o sektor i kolejny skan.
//   2./3. APPROACH – dojazd do ognia: podwozie skręca tak, by wieżyczka
//                   wróciła do osi robota (sterowanie kątem wieżyczki,
//                   nie surowym błędem czujników — to usuwa konflikt
//                   dwóch równoległych regulatorów ze starego kodu).
//   4. EXTINGUISH – stop w paśmie FIRE_DIST_MIN..MAX (sonar), pumpTask gasi.
//   VERIFY        – obserwacja, czy ogień nie wrócił.
// ====================================================================

enum class AvoidPhase { None, Backing, Turning };

static bool sonarValid(long dist) {
  return dist > 0 && dist < 999;
}

// Cel: zatrzymać się w paśmie [FIRE_DIST_MIN_CM .. FIRE_DIST_MAX_CM].
static bool inFireRange(long distC) {
  return sonarValid(distC)
         && distC <= FIRE_DIST_MAX_CM
         && distC >= FIRE_DIST_MIN_CM;
}

static bool tooCloseToFire(long distC) {
  return sonarValid(distC) && distC < FIRE_DIST_MIN_CM;
}

// Sonar nie odbija się od płomienia — przy bardzo silnym IR jesteśmy za blisko,
// trzeba cofnąć do pasma strzału zamiast od razu gasić.
static bool needRepositionCloser(const RobotData &d, bool chasing) {
  if (chasing) return false;
  if (tooCloseToFire(d.distC)) return true;
  return !sonarValid(d.distC) && d.fireClose;
}

static bool flameSignalWeak(const RobotData &d) {
  return d.fireThr > 0 && d.flameAvg > (d.fireThr - REAPPROACH_WEAK_MARGIN);
}

static bool flameSignalStrong(const RobotData &d) {
  return d.fireThr > 0 && d.flameAvg < (d.fireThr - REAPPROACH_WEAK_MARGIN);
}

static bool patrolFrontObstacle(long distC) {
  return sonarValid(distC) && distC < PATROL_OBSTACLE_CM;
}

static bool patrolSideObstacle(const RobotData &d) {
  return (sonarValid(d.distL) && d.distL < PATROL_SIDE_OBSTACLE_CM)
      || (sonarValid(d.distR) && d.distR < PATROL_SIDE_OBSTACLE_CM);
}

// Boki sprawdzamy tylko gdy stoimy/skanujemy — przy obrocie ściana z boku
// jest normalna; inaczej robot w kółko tylko cofa się.
static bool patrolShouldBackup(const RobotData &d, bool isRotating) {
  if (patrolFrontObstacle(d.distC)) return true;
  if (!isRotating && patrolSideObstacle(d)) return true;
  return false;
}

void driveTask(void *pvParameters) {
  SystemState state = SystemState::Search;
  AvoidPhase avoid = AvoidPhase::None;
  unsigned long phaseUntil = 0;
  bool turnLeftDir = false;
  bool chasingFire = false;

  unsigned long fireLastSeen = 0;
  unsigned long fireFarSince = 0;
  unsigned long stateSince = millis();
  unsigned long rotateUntil = 0;
  unsigned long patrolBackUntil = 0;
  unsigned long lastLog = 0;

  sharedSetState(state);

  for (;;) {
    RobotData d = sharedGet();
    unsigned long now = millis();
    SystemState prevState = state;

    if (d.fireVisible) fireLastSeen = now;

    switch (state) {

      case SystemState::Search:
        chasingFire = false;

        // Przeszkoda z przodu lub z boku podczas patrolu — krótki cof.
        if (patrolBackUntil != 0) {
          if (now < patrolBackUntil) {
            moveBackward(SPEED_MOVE_SLOW);
          } else {
            patrolBackUntil = 0;
            stopMotors();
          }
          break;
        }
        if (patrolShouldBackup(d, rotateUntil != 0)) {
          rotateUntil = 0;
          patrolBackUntil = now + PATROL_BACKUP_MS;
          moveBackward(SPEED_MOVE_SLOW);
          break;
        }

        if (d.fireVisible) {
          stopMotors();
          rotateUntil = 0;
          patrolBackUntil = 0;
          state = SystemState::Approach;
        } else if (rotateUntil != 0) {
          // trwa obrót podwozia — turnRight co cykl (inaczej tylko jeden impuls PWM)
          turnRight(SPEED_TURN);
          if (now >= rotateUntil) {
            stopMotors();
            rotateUntil = 0;
          }
        } else if (d.scanDone) {
          // pełny skan wieżyczki bez wykrycia -> obróć podwozie o sektor
          stopMotors();
          turnRight(SPEED_TURN);
          rotateUntil = now + SEARCH_ROTATE_MS;
          sharedSetScanDone(false);
        } else {
          stopMotors(); // stoimy, wieżyczka skanuje
        }
        break;

      case SystemState::Approach: {
        if (!d.fireVisible && (now - fireLastSeen > FIRE_LOST_MS)) {
          stopMotors();
          avoid = AvoidPhase::None;
          chasingFire = false;
          state = SystemState::Search;
          break;
        }

        // --- omijanie przeszkód (pod-fazy czasowe, bez delay) ---
        if (avoid == AvoidPhase::Backing) {
          moveBackward(SPEED_MOVE);
          if (now >= phaseUntil) {
            turnLeftDir = d.distL > d.distR;
            avoid = AvoidPhase::Turning;
            phaseUntil = now + TURN_MS;
          }
          break;
        }
        if (avoid == AvoidPhase::Turning) {
          if (turnLeftDir) turnLeft(SPEED_TURN);
          else turnRight(SPEED_TURN);
          if (now >= phaseUntil) {
            avoid = AvoidPhase::None;
            stopMotors();
          }
          break;
        }

        // --- za blisko — cofnij do pasma strzału (nie podczas dogonu) ---
        if (needRepositionCloser(d, chasingFire)) {
          moveBackward(SPEED_MOVE_SLOW);
          break;
        }

        // --- dogon zakończony: silny sygnał + właściwa odległość → gaszenie ---
        if (chasingFire && flameSignalStrong(d)) {
          chasingFire = false;
        }

        if (!chasingFire && inFireRange(d.distC)) {
          stopMotors();
          state = SystemState::Extinguish;
          break;
        }

        // --- przeszkoda bardzo blisko z boku/przodu ---
        if (d.distL <= MIN_DIST_CM || d.distR <= MIN_DIST_CM) {
          avoid = AvoidPhase::Backing;
          phaseUntil = now + BACKUP_MS;
          break;
        }

        // --- jazda: skręcaj tak, by wieżyczka wróciła do osi robota ---
        int speed = SPEED_MOVE;
        if (sonarValid(d.distC) && d.distC <= FIRE_DIST_MAX_CM + 12) {
          speed = SPEED_MOVE_SLOW; // wolniej przed strefą 10–15 cm
        }

        float off = d.turretOffsetH * (TURRET_RIGHT_POSITIVE ? 1.0f : -1.0f);
        if (off > STEER_DEADZONE_DEG) {
          setMotorSpeeds(speed, speed - STEER_BIAS);
        } else if (off < -STEER_DEADZONE_DEG) {
          setMotorSpeeds(speed - STEER_BIAS, speed);
        } else {
          setMotorSpeeds(speed, speed);
        }
        break;
      }

      case SystemState::Extinguish:
        // Za blisko (sonar lub silny IR bez echa) — cofnij, potem strzelaj z właściwej odległości.
        if (needRepositionCloser(d, false)) {
          fireFarSince = 0;
          state = SystemState::Approach;
          moveBackward(SPEED_MOVE_SLOW);
          break;
        }

        stopMotors(); // pompą steruje pumpTask

        // Ogień oddalił się — jedź za nim. Po strzale zostajemy na miejscu (bryzgi
        // fałszują offset i IR). W strefie 10–15 cm wyższy próg obrotu wieżyczki.
        {
          bool pumpHold = d.lastPumpEnd != 0
                          && (now - d.lastPumpEnd < PUMP_REAPPROACH_HOLD_MS);
          bool inShootZone = sonarValid(d.distC)
                             && d.distC <= FIRE_DIST_MAX_CM + 5;
          int offsetThr = inShootZone ? REAPPROACH_OFFSET_SHOOT_DEG
                                      : REAPPROACH_OFFSET_DEG;

          bool farBySonar  = d.fireVisible && sonarValid(d.distC)
                             && d.distC > REAPPROACH_DIST_CM;
          bool farByOffset = d.fireVisible
                             && abs(d.turretOffsetH) >= offsetThr;
          // Słaby IR tylko poza strefą strzału (w strefie bryzgi podbijają avg)
          bool farByWeakIr = d.fireVisible && flameSignalWeak(d) && !inShootZone;

          if (!pumpHold && (farBySonar || farByOffset || farByWeakIr)) {
            if (fireFarSince == 0) fireFarSince = now;
            if (now - fireFarSince > REAPPROACH_CONFIRM_MS) {
              fireFarSince = 0;
              chasingFire = true;
              state = SystemState::Approach;
              break;
            }
          } else {
            fireFarSince = 0;
          }
        }

        if (!d.fireVisible && (now - fireLastSeen > EXTINGUISH_CONFIRM_MS)) {
          state = SystemState::Verify;
        }
        break;

      case SystemState::Verify:
        stopMotors();
        if (d.fireVisible) {
          state = SystemState::Extinguish; // ogień wrócił
        } else if (now - stateSince > VERIFY_MS) {
          state = SystemState::Search; // ugaszone — szukaj dalej
        }
        break;
    }

    if (state != prevState) {
      stateSince = now;
      Serial.printf("STATE: %d -> %d\n", (int)prevState, (int)state);
      sharedSetState(state);
    }

    if (now - lastLog > 500) {
      Serial.printf("DRIVE: st=%d rot=%d fire=%d off=%.0f D[C:%ld L:%ld R:%ld]\n",
                    (int)state, rotateUntil != 0, d.fireVisible, d.turretOffsetH,
                    d.distC, d.distL, d.distR);
      lastLog = now;
    }

    vTaskDelay(pdMS_TO_TICKS(DRIVE_PERIOD_MS));
  }
}
