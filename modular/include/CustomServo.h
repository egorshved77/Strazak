#ifndef CUSTOMSERVO_H
#define CUSTOMSERVO_H

#include <ESP32Servo.h>
    
class CustomServo {
  private:
    Servo servoObj;
    int currentAngle;
    int limitLow;
    int limitHigh;

  public:
    CustomServo(int startAngle, int low, int high);
    void begin(int pin);
    void setAngle(int angle);
    void stepUp();
    void stepDown();
};

#endif