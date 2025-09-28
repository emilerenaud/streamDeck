#ifndef MOTORDRIVER_H
#include <Arduino.h>

class motorDriver
{
public:
    motorDriver(int pinA, int pinB, int enable);
    void init();        
    void move(int speed);
    void stop(void);
    void enable();
    void disable();
    void update();
    void setpos(float pos);


private:
    int _pinA;
    int _pinB;
    int _enable;

    unsigned long last_time = 0;
};

#endif