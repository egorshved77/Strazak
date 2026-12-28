#ifndef TURRET_H
#define TURRET_H

#include <Arduino.h>
#include "CustomServo.h"

// ================================================================
// PID constants for track();
#define KpH 0.0010
#define KdH 0.0100

#define KpV 0.0005
#define KdV 0.0150

// Deadzone thresholds (ustawia czułość systemu, im wyższe wartości, tym większy błąd jest ignorowany)
#define HorizontalDeadzone 120
#define VerticalDeadzone 120

// Servo limits and starting positions
#define HorizontalLimitLow 10
#define HorizontalStart 110
#define HorizontalLimitHigh 170
#define VerticalLimitLow 5
#define VerticalStart 15
#define VerticalLimitHigh 90

#define TimeStep 60 // Time step for PID updates in milliseconds
#define EmaAlpha 0.04 // Smoothing factor for exponential moving average filter
#define MaxStepsDegree 1 // Degrees to step

// ================================================================
// Scan pattern parameters
#define ScanStepsDegreeHoriz 5
#define ScanStepsDegreeVert 5

// ================================================================
// Shoot and check parameters
#define PumpOnDuration 400 // Duration to keep the pump on in milliseconds
#define ShootLockDuration 1000 // Target lock duration in milliseconds before shooting
#define PumpCooldown 3000 // Cooldown duration after shooting before the pump can be activated again in milliseconds

#define ShootHorizontalThreshold 100 // Maximum error to consider for shooting
#define ShootVerticalThreshold 100 // Maximum error to consider for shooting
#define ShootBrightnessThreshold 1500 // Maximum brightness to consider for shooting 0 - 4095 (4095 dark, 0 bright)
#define ShootTargetStoppedThreshold 100 // Maximum derivative to consider the target as stopped



class Turret {
  private:
    CustomServo horizontal;
    CustomServo vertical;

    // Pins
    int ldrUp;
    int ldrDown;
    int ldrLeft;
    int ldrRight;
    int pumpPin;

    // PID control variables
    float prevErrorVert;
    float errorVert;
    float derivVert;
    float angleVert;

    float prevErrorHoriz;
    float errorHoriz;
    float derivHoriz;
    float angleHoriz;

    // For moving average filter
    float filteredUp;
    float filteredDown;
    float filteredLeft;
    float filteredRight;

    float scanHorizData[(HorizontalLimitHigh - HorizontalLimitLow + 1)/ScanStepsDegreeHoriz];
    float scanVertData[(VerticalLimitHigh - VerticalLimitLow + 1)/ScanStepsDegreeVert];

    unsigned long lastTrackTime;

  public:
    Turret(int pinUp, int pinDown, int pinLeft, int pinRight); //pin order: up, down, left, right
    void begin(int pinHoriz, int pinVert, int pinPump); //pin order: horizontal servo, vertical servo, pump
    void track(); // Call this in the main loop to continuously track the target
    int scanHorizontal(); // Call this to perform a horizontal scan and return the angle with the strongest signal
    int scanVertical(int startAngleHoriz); // Call this to perform a vertical scan and return the angle with the strongest signal
    void lookAt(int angleH, int angleV); // Call this to set the turret to specific angles
    void shootWater(bool shouldFire); // Call this to turn the pump on or off. You can integrate this with the tracking logic to shoot when a target is detected.
    bool shouldFire(); // Call this to check if the pump should be fired based on current tracking data
    float getHorizontalError() const;
    float getVerticalError() const;
    bool isFireVisible() const;
  };

#endif