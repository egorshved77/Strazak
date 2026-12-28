#ifndef TASKS_H
#define TASKS_H

// Task 1: czujniki ultradźwiękowe
void ultrasonicTask(void *pvParameters);
// Task 2: czujniki płomienia + śledzenie wieżyczką
void flameTask(void *pvParameters);
// Task 3: logika jazdy (maszyna stanów systemu)
void driveTask(void *pvParameters);
// Task 4: obsługa pompy
void pumpTask(void *pvParameters);

void initTurretSystem(); // inicjalizacja wieżyczki + kalibracja otoczenia

#endif
