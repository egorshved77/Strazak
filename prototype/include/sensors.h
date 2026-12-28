#ifndef SENSORS_H
#define SENSORS_H


extern const int trigCenter;
extern const int echoCenter;

extern const int trigLeft;
extern const int echoLeft;

extern const int trigRight;
extern const int echoRight;

void initSensors();
long getDistance(int trig, int echo);

#endif
