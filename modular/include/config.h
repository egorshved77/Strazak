#ifndef CONFIG_H
#define CONFIG_H

// ================================================================
// PINY
// ================================================================
// Czujniki ultradźwiękowe HC-SR04
#define PIN_TRIG_CENTER 23
#define PIN_ECHO_CENTER 4
#define PIN_TRIG_LEFT   22
#define PIN_ECHO_LEFT   5
#define PIN_TRIG_RIGHT  21
#define PIN_ECHO_RIGHT  13

// Silniki (BTS7960)
#define PIN_L_RPWM 25   // lewy przód
#define PIN_L_LPWM 26   // lewy tył
#define PIN_R_RPWM 14   // prawy przód
#define PIN_R_LPWM 27   // prawy tył

// Czujniki płomienia (ADC1)
#define PIN_FLAME_UP    35
#define PIN_FLAME_DOWN  34
#define PIN_FLAME_LEFT  33
#define PIN_FLAME_RIGHT 32

// Wieżyczka + pompa
#define PIN_SERVO_H 19
#define PIN_SERVO_V 18
#define PIN_PUMP    15

// ================================================================
// JAZDA
// ================================================================
#define FIRE_DIST_MIN_CM  22  // nie zbliżaj się bliżej — cofnij (było 10)
#define FIRE_DIST_MAX_CM  32  // zatrzymaj i gaszenie w paśmie 22–32 cm (było 10–15)
#define MIN_DIST_CM       15   // boczna przeszkoda — awaryjne cofanie
#define PATROL_OBSTACLE_CM      25  // SEARCH: przeszkoda z przodu — zacznij cofać
#define PATROL_SIDE_OBSTACLE_CM 12  // SEARCH: boki tylko gdy stoimy (nie w obrocie)
#define PATROL_BACKUP_MS        600 // SEARCH: jak długo cofać przy przeszkodzie
#define SPEED_MOVE        150
#define SPEED_MOVE_SLOW   75  // wolny dojazd przed strefą gaszenia
#define SPEED_TURN        150

#define STEER_DEADZONE_DEG 8     // tolerowane odchylenie wieżyczki od osi robota [stopnie]
#define STEER_BIAS         75    // o ile zmniejszyć PWM wewnętrznego koła przy skręcie
#define TURRET_RIGHT_POSITIVE 0  // ustaw 0, jeśli robot skręca w złą stronę

#define BACKUP_MS          700
#define TURN_MS            400
#define FIRE_LOST_MS       1500  // tyle bez ognia w APPROACH -> powrót do SEARCH
#define SEARCH_ROTATE_MS   600   // obrót podwozia między skanami wieżyczki
#define EXTINGUISH_CONFIRM_MS 2000 // tyle bez ognia w EXTINGUISH -> VERIFY
#define REAPPROACH_DIST_CM 40      // histereza: MUSI być > FIRE_DIST_MAX_CM
#define REAPPROACH_CONFIRM_MS 300  // przez tyle ms ogień musi być "daleko", zanim ruszymy
#define REAPPROACH_OFFSET_DEG 12       // ogień poza strefą strzału — jedź za nim
#define REAPPROACH_OFFSET_SHOOT_DEG 28 // w strefie gaszenia: wyższy próg (bryzgi nie ruszają robota)
#define REAPPROACH_WEAK_MARGIN 600     // avg > fireThr - to → słaby sygnał IR
#define VERIFY_MS          4000  // obserwacja po ugaszeniu

// ================================================================
// POMPA
// ================================================================
#define PUMP_ON_MS       800   // czas pracy pompy w jednym cyklu (było 500)
#define PUMP_COOLDOWN_MS 800   // przerwa między strzałami w tej samej pozycji
#define PUMP_FAST_SHOOT  1     // 1 = strzelać od razu w EXTINGUISH+fire (bez aim lock)
#define PUMP_REAPPROACH_HOLD_MS 2500 // po strzale nie ruszaj się (koniec oscylacji 2↔1)
#define PUMP_TEST_ON_BOOT 0    // 1 = testowy strzał 500 ms zaraz po starcie (diagnostyka sprzętu)

// ================================================================
// OKRESY TASKÓW
// ================================================================
#define ULTRA_PERIOD_MS 100
#define FLAME_PERIOD_MS 20
#define DRIVE_PERIOD_MS 50
#define PUMP_PERIOD_MS  20

#endif
