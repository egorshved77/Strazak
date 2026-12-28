#ifndef FLAMESENSOR_H
#define FLAMESENSOR_H

#include <Arduino.h>

class FlameSensor {
  private:
    int digitalPin;
    int analogPin;

  public:
    FlameSensor(int dPin, int aPin);
    void begin();
    int readDigital();
    int readAnalog();
};

#endif