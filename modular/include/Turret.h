#ifndef TURRET_H
#define TURRET_H

#include <Arduino.h>
#include "CustomServo.h"

// ================================================================
// PID constants for track();
#define KpH 0.0025
#define KdH 0.0100

#define KpV 0.0015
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

#define TimeStep 60     // Time step for PID updates in milliseconds
#define EmaAlpha 0.10   // Smoothing factor for EMA filter (0.04 było zbyt wolne — ~1.5 s opóźnienia)
#define MaxStepsDegree 3 // Degrees to step (1 dawało ~1-2 st./s — wieżyczka celowała kilkanaście sekund)

// ================================================================
// Scan pattern parameters
#define ScanStepsDegreeHoriz 5
#define ScanStepsDegreeVert 5

// ================================================================
// Detekcja ognia odporna na słońce:
// 1) jasność względem skalibrowanego poziomu otoczenia (nie próg bezwzględny),
// 2) migotanie — płomień migocze (1-10 Hz), słońce świeci stabilnie.
#define FireDetectMargin 400    // kompromis: 600=blisko, 300=sufit fałszywie; 400≈50 cm (3 świece)
#define FireCloseMargin 1500    // sygnał tak silny = ogień blisko -> warunek STOPU w APPROACH
#define UseFlickerCheck 1       // 1 = odrzucaj stabilny blik (słońce z okna)
#define FlickerMinSpread 80     // min. rozrzut surowego sygnału w oknie (świeca migocze)
#define FlickerWindowMs 1000    // długość okna analizy migotania
#define FireMinLitSensors 3       // sufit często 2/4; ogień na stole zwykle 3–4/4
#define FireStrongMargin 250    // avg < fireThr - to → silny sygnał, wystarczy 2 czujniki
#define SunGlareMinSpread 1800    // rozrzut U/D/L/R gdy tylko 1-2 w pełnym słońcu
#define OverheadMinSpread 500     // U jasny + D ciemny (było 900 — nie łapało sufitu)
#define VerticalBalanceMax 450    // |U−D| większe = światło z góry, nie płomień na stole
#define VerticalFireMaxAngle 32   // kąt wieżyczki > to = patrzy w sufit → nie ogień
#define FlameDeepMinMargin 280    // słaby avg: jeden czujnik musi być wyraźnie jaśniejszy
#define FlameMinContrast  320     // słaby avg: rozrzut max-min (sufit = równomierny, mały)
#define VerticalScanLimitHigh  40 // skan nie sięga sufitu
#define VerticalTrackLimitHigh 55 // śledzenie nie kieruje wieżyczki na sufit

// ================================================================
// Aim-lock parameters (warunki wycelowania — pompa jest w osobnym tasku)
#define ShootLockDuration 100         // używane tylko gdy PUMP_FAST_SHOOT=0
#define ShootHorizontalThreshold 200  // tolerancja kołysania płomienia
#define ShootVerticalThreshold 250
#define ShootTargetStoppedThreshold 300 // płomień migocze — nie wymagamy „nieruchomości”

// 1 = печатать показания LDR при обнаружении огня (диагностика)
#define FlameSensorLog 1

class Turret {
  private:
    CustomServo horizontal;
    CustomServo vertical;

    // Pins
    int ldrUp;
    int ldrDown;
    int ldrLeft;
    int ldrRight;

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

    // Kalibracja otoczenia + detekcja migotania
    float ambientLevel;
    float flickMin;
    float flickMax;
    float flickerSpread;
    unsigned long flickWindowStart;

    // POPRAWKA: stary rozmiar (High-Low+1)/Step był o 1 za mały -> przepełnienie bufora
    float scanHorizData[(HorizontalLimitHigh - HorizontalLimitLow) / ScanStepsDegreeHoriz + 1];
    float scanVertData[(VerticalLimitHigh - VerticalLimitLow) / ScanStepsDegreeVert + 1];

    unsigned long lastTrackTime;
    unsigned long lockedSince;

    void seedFilters(); // ustawia filtry EMA na bieżące odczyty
    bool passesFireChecks(float up, float down, float left, float right) const;
    bool isOverheadGlare(float up, float down) const;

  public:
    Turret(int pinUp, int pinDown, int pinLeft, int pinRight); // pin order: up, down, left, right
    void begin(int pinHoriz, int pinVert);  // pompa usunięta z klasy — obsługuje ją pumpTask
    void calibrateAmbient();                // zmierz poziom otoczenia (BEZ ognia w polu widzenia!)
    void track(bool moveServos = true); // слежение: EMA всегда, сервы только при moveServos=true
    int scanHorizontal();                   // skan poziomy; zwraca kąt ognia lub -1
    int scanVertical(int startAngleHoriz);  // skan pionowy; zwraca kąt ognia lub -1
    void lookAt(int angleH, int angleV);
    bool isAimLocked();                     // czy cel jest stabilnie wycelowany (dawne shouldFire)
    float getHorizontalError() const;
    float getVerticalError() const;
    float getOffsetH() const;               // odchylenie od HorizontalStart [stopnie]
    bool isFireVisible() const;
    bool isFireClose() const;               // sygnał na tyle silny, że jesteśmy przy ogniu
    float getFlameAvg() const;
    float getFireThreshold() const;
    void logFlameSensors(const char* tag) const; // диагностика: значения датчиков
};

#endif
