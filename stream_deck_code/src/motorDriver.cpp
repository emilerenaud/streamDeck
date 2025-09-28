#include <motorDriver.h>

motorDriver::motorDriver(int pinA, int pinB, int enable)
{
    _pinA = pinA;
    _pinB = pinB;
    _enable = enable;
}
    
void motorDriver::init()
{
    pinMode(_pinA,OUTPUT);
    pinMode(_pinB,OUTPUT);
    pinMode(_enable,OUTPUT);

    disable();

    last_time = millis();
}

void motorDriver::move(int speed)
{
    if(abs(speed) <= 100)
    {
        enable();
        if(speed > 0)
        {
            analogWrite(_pinA, speed);
            analogWrite(_pinB, 0);
        }
        else
        {
            analogWrite(_pinA, 0);
            analogWrite(_pinB, speed);
        }
    }
}

void motorDriver::enable()
{
    digitalWrite(_enable,HIGH);
}

void motorDriver::disable()
{
    digitalWrite(_enable,LOW);
    digitalWrite(_pinA, LOW);
    digitalWrite(_pinB, LOW);
}

void motorDriver::stop(void)
{
    digitalWrite(_pinA,HIGH);
    digitalWrite(_pinB,HIGH);
}

void motorDriver::update()
{
    if(millis() - last_time > 10)
    {
        last_time = millis();

    }
}

void motorDriver::setpos(float pos)
{

}