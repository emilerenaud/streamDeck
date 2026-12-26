// One motorized slider: finds its own limits, then moves to a position with a PID.
//
// Positions are in percent of the measured travel, 0 = lowest reading.
// Duties are in percent, positive = the direction that makes the reading go up.
// The caller powers the 8V boost and wakes the motor driver first.

#pragma once
#include <Arduino.h>

class Slider
{
public:
    // Called often while the motor runs. Return true to stop it.
    typedef bool (*StopCheck)();

    Slider(uint8_t in1, uint8_t in2, uint8_t positionPin);

    // Called when the motor stops responding. Restarts something and returns true,
    // or returns false when there is nothing left to try. attempt starts at 1.
    typedef bool (*Recover)(int attempt);

    // Pulses to both ends, then measures the lowest duty that moves the slider each way.
    // duty is the strength of the pulses, and the most it tries when looking for the lowest duty.
    bool calibrate(int duty, StopCheck stop, Recover recover);
    bool isCalibrated() const { return calibrated; }
    void printCalibration() const;

    // PID to get close, then small pulses to land. Returns true once it rests within 1%.
    // Always leaves the motor off.
    bool moveTo(float target, StopCheck stop);
    float position() const;

    float moveLimit = 90; // highest duty % that moveTo() uses
    float kp = 2.0f;  // duty % per % of error
    float ki = 10.0f; // duty % per second, per % of error
    float kd = 0.02f; // duty % per %/s of speed

private:
    enum Result
    {
        OK,
        BLOCKED,
        STOPPED,
        TIMEOUT
    };

    int readPosition() const;
    void driveRaw(float duty) const; // positive = IN1
    void drive(float duty) const { driveRaw(in1GoesUp ? duty : -duty); }
    void coast() const { driveRaw(0); }

    int settle() const;
    int pulse(float duty, float ms) const;
    bool seekEnd(int direction, StopCheck stop, int &end) const;
    bool goToMiddle(StopCheck stop) const;
    bool findMinDuty(int direction, StopCheck stop, float &duty) const;

    Result approach(float target, uint32_t start, StopCheck stop) const;
    Result nudge(float target, uint32_t start, StopCheck stop) const;

    const uint8_t in1;
    const uint8_t in2;
    const uint8_t positionPin;

    bool calibrated = false;
    bool in1GoesUp = true;
    int low = 0; // ADC reading at each end
    int high = 4095;
    float minUp = 0; // duty that just starts to move the slider
    float minDown = 0;
    float pulseDuty = 80;
};
