#ifndef SHARED_STATE_H
#define SHARED_STATE_H

#include <Arduino.h>

// Maszyna stanów systemu (zapisuje ją wyłącznie task jazdy)
enum class SystemState {
  Search,      // 1. wieżyczka skanuje / podwozie się obraca
  Approach,    // 2-3. wykryto ogień, dojazd na bezpieczną odległość
  Extinguish,  // 4. stop, pompa gasi
  Verify       // kontrola czy ogień nie wrócił
};

// Dane współdzielone między taskami — dostęp TYLKO przez funkcje poniżej
struct RobotData {
  // ultradźwięki [cm]
  long distC = 999;
  long distL = 999;
  long distR = 999;

  // płomień / wieżyczka
  bool  fireVisible   = false;
  bool  fireClose     = false; // sygnał bardzo silny -> jesteśmy przy ogniu (warunek stopu)
  bool  aimLocked     = false; // wieżyczka stabilnie wycelowana w ogień
  float turretOffsetH = 0;     // odchylenie wieżyczki od osi robota [stopnie]
  float flameAvg      = 4095;  // średni odczyt LDR (niżej = jaśniej)
  float fireThr       = 0;     // próg detekcji ognia (ambient - margin)
  bool  scanDone      = false; // pełny skan zakończony bez wykrycia ognia
  unsigned long lastPumpEnd = 0; // millis() końca ostatniego cyklu pompy

  SystemState state = SystemState::Search;
};

void sharedInit();                                   // wywołać raz w setup()
RobotData sharedGet();                               // kopia danych pod mutexem
void sharedSetDistances(long c, long l, long r);     // task ultradźwięków
void sharedSetFlame(bool fireVisible, bool fireClose, bool aimLocked, float offsetH,
                    float flameAvg, float fireThr); // task płomienia
void sharedSetScanDone(bool done);                   // task płomienia / jazdy
void sharedSetLastPumpEnd(unsigned long ms);         // task pompy
void sharedSetState(SystemState s);                  // tylko task jazdy

#endif
