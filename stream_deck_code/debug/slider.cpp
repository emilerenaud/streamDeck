#include "slider.h"

// Calibration works in short pulses and reads the position between them, with the motor off.
// The reading shifts by 100 counts or more while the motor runs, and a pulse is too short
// to slam into the end or to load the boost for long.
static const float PULSE_MS = 20;
static const int MOVED_COUNTS = 30;      // out of 4095, more than the noise at rest
static const int END_PULSES = 4;         // this many pulses without movement = at the end
static const int ADC_TOP = 4000;         // the ADC reads 4095 before the top of the travel
static const int MAX_PULSES = 150;
static const int MIN_TRAVEL = 1000;      // less than this: the motor did not really move
static const int USUAL_TRAVEL = 3000;    // less than this: something may be in the way
static const int RAMP_START = 10;        // duty %
static const int RAMP_STEP = 2;
static const uint32_t REST_LIMIT_MS = 200;

// PID, in percent of travel and milliseconds
static const uint32_t PERIOD_MS = 5;
static const float HANDOVER = 3.0f;        // close enough to finish with nudges
static const float INTEGRAL_ZONE = 10.0f;  // only integrate this close to the target
static const float INTEGRAL_LIMIT = 30.0f; // duty %
static const float FRICTION_SHARE = 1.0f;  // less than this and it crawls near the target
static const int MAX_APPROACHES = 4;
static const uint32_t BLOCKED_MS = 400;
static const uint32_t MOVE_LIMIT_MS = 3000;

// Final nudges, with the position read while the motor is off
static const float TOLERANCE = 1.0f;
static const float NUDGE_DUTY = 1.3f;      // times the lowest duty that moves it
static const float FIRST_NUDGE_MS = 6;
static const float MIN_NUDGE_MS = 2;
static const float MAX_NUDGE_MS = 30;
static const int MAX_NUDGES = 20;

Slider::Slider(uint8_t in1, uint8_t in2, uint8_t positionPin)
    : in1(in1), in2(in2), positionPin(positionPin)
{
}

// Averages over 1 ms, one full PWM period, so the PWM ripple cancels out.
int Slider::readPosition() const
{
    const uint32_t start = micros();
    uint32_t sum = 0;
    uint32_t count = 0;
    do
    {
        sum += analogRead(positionPin);
        count++;
    } while (micros() - start < 1000);
    return sum / count;
}

float Slider::position() const
{
    return 100.0f * (readPosition() - low) / (high - low);
}

void Slider::driveRaw(float duty) const
{
    // Always analogWrite and never a negative value: see motor_debug.cpp.
    const int value = constrain(fabsf(duty), 0.0f, 100.0f) * 2.55f;
    analogWrite(duty > 0 ? in2 : in1, 0);
    analogWrite(duty > 0 ? in1 : in2, value);
}

// ------------------------------------------------------------ calibration

// Motor off until the slider has stopped, then returns the reading.
int Slider::settle() const
{
    coast();
    const uint32_t start = millis();
    int last = readPosition();
    while (millis() - start < REST_LIMIT_MS)
    {
        delay(8);
        const int now = readPosition();
        if (abs(now - last) < 10)
        {
            return now;
        }
        last = now;
    }
    return last;
}

// One short push. Returns how far the slider went, in ADC counts. Positive duty = IN1.
int Slider::pulse(float duty, float ms) const
{
    const int before = readPosition();
    driveRaw(duty);
    delayMicroseconds(ms * 1000);
    return settle() - before;
}

// Pulses one way until the slider stops moving. direction: 1 = IN1, -1 = IN2.
bool Slider::seekEnd(int direction, StopCheck stop, int &end) const
{
    int still = 0;
    for (int i = 0; i < MAX_PULSES && still < END_PULSES; i++)
    {
        if (stop())
        {
            return false;
        }
        still = abs(pulse(direction * pulseDuty, PULSE_MS)) > MOVED_COUNTS ? 0 : still + 1;
    }
    end = readPosition();
    return still >= END_PULSES;
}

// Only needs to be rough, to leave room on both sides before measuring friction.
bool Slider::goToMiddle(StopCheck stop) const
{
    const bool up = position() < 50;
    int still = 0;
    for (int i = 0; i < MAX_PULSES && still < END_PULSES && !stop(); i++)
    {
        if ((position() < 50) != up)
        {
            return true;
        }
        const int moved = pulse(up == in1GoesUp ? pulseDuty : -pulseDuty, PULSE_MS);
        still = abs(moved) > MOVED_COUNTS ? 0 : still + 1;
    }
    return false;
}

// Tries stronger and stronger pulses until one moves the slider. direction: 1 = up, -1 = down.
bool Slider::findMinDuty(int direction, StopCheck stop, float &duty) const
{
    for (int d = RAMP_START; d <= pulseDuty && !stop(); d += RAMP_STEP)
    {
        const int moved = pulse(direction * (in1GoesUp ? d : -d), PULSE_MS);
        if (moved * direction > MOVED_COUNTS)
        {
            duty = d;
            return true;
        }
    }
    return false;
}

bool Slider::calibrate(int duty, StopCheck stop, Recover recover)
{
    calibrated = false;
    pulseDuty = duty;

    int endIn1, endIn2;
    Serial.println("Looking for both ends...");
    bool found = seekEnd(1, stop, endIn1) && seekEnd(-1, stop, endIn2);

    // Seen once on the board: no reverse movement right after forward reached the end.
    for (int attempt = 1; found && abs(endIn1 - endIn2) < MIN_TRAVEL; attempt++)
    {
        Serial.printf("IN1 stops at %d but IN2 only gets to %d.\n", endIn1, endIn2);
        if (!recover(attempt))
        {
            Serial.println("Calibration failed: the motor has to move both ways. Try f and r from mid-travel.");
            return false;
        }
        found = seekEnd(-1, stop, endIn2);
        if (found && abs(endIn1 - endIn2) >= MIN_TRAVEL)
        {
            Serial.println("It moves again after that restart.");
        }
    }
    if (!found)
    {
        Serial.println("Calibration stopped: no end found.");
        return false;
    }
    const int travel = abs(endIn1 - endIn2);
    in1GoesUp = endIn1 > endIn2;
    low = min(endIn1, endIn2);
    // Keep 100% where the reading still changes, so that the PID can see an overshoot.
    high = min(max(endIn1, endIn2), ADC_TOP);

    Serial.println("Measuring the lowest duty that moves it...");
    if (!goToMiddle(stop) && !stop())
    {
        recover(2);
    }
    float up[2], down[2];
    for (int i = 0; i < 2; i++)
    {
        if (!goToMiddle(stop) || !findMinDuty(1, stop, up[i]) ||
            !goToMiddle(stop) || !findMinDuty(-1, stop, down[i]))
        {
            Serial.println("Calibration stopped: the slider did not move as expected.");
            return false;
        }
    }
    minUp = (up[0] + up[1]) / 2;
    minDown = (down[0] + down[1]) / 2;
    calibrated = true;

    printCalibration();
    if (travel < USUAL_TRAVEL)
    {
        Serial.println("Note: short travel. If something was in the way, calibrate again.");
    }
    if (high == ADC_TOP)
    {
        Serial.println("Note: the ADC is full before the top end, so 100% stops a little short of it.");
    }
    return true;
}

void Slider::printCalibration() const
{
    if (!calibrated)
    {
        Serial.println("Not calibrated.");
        return;
    }
    Serial.printf("ends %d to %d | %s makes it go up | min duty up %.0f%%, down %.0f%% | calibrated at %.0f%%, moves up to %.0f%%\n",
                  low, high, in1GoesUp ? "IN1 (forward)" : "IN2 (reverse)", minUp, minDown, pulseDuty, moveLimit);
}

// ------------------------------------------------------------------ moves

// PID until the slider is within HANDOVER of the target. Returns the reason it ended.
Slider::Result Slider::approach(float target, uint32_t start, StopCheck stop) const
{
    const float dt = PERIOD_MS / 1000.0f;
    uint32_t next = millis();
    uint32_t lastMove = next;
    float last = position();
    float reference = last;
    float speed = 0;
    float integral = 0;
    int step = 0;

    while (millis() - start < MOVE_LIMIT_MS)
    {
        const float now = position();
        const float error = target - now;
        speed += 0.3f * ((now - last) / dt - speed); // filtered, the reading is noisy
        last = now;

        if (fabsf(error) <= HANDOVER)
        {
            return OK;
        }
        if (fabsf(error) < INTEGRAL_ZONE)
        {
            integral = constrain(integral + ki * error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
        }
        float duty = kp * error + integral - kd * speed;
        // Start from the duty that overcomes friction in that direction.
        duty += duty > 0 ? FRICTION_SHARE * minUp : -FRICTION_SHARE * minDown;
        duty = constrain(duty, -moveLimit, moveLimit);
        drive(duty);

        if (step++ % 2 == 0)
        {
            Serial.printf("%lu,%.1f,%.1f,%.0f\n", (unsigned long)(millis() - start), target, now, duty);
        }
        if (fabsf(now - reference) > HANDOVER)
        {
            reference = now;
            lastMove = millis();
        }
        else if (millis() - lastMove >= BLOCKED_MS)
        {
            return BLOCKED;
        }
        if (stop())
        {
            return STOPPED;
        }

        next += PERIOD_MS;
        const int32_t wait = next - millis();
        if (wait > 0)
        {
            delay(wait);
        }
        else
        {
            next = millis();
        }
    }
    return TIMEOUT;
}

// Small pushes until the slider rests on the target. Each push gets longer if the
// last one did too little, and shorter if it went past the target.
Slider::Result Slider::nudge(float target, uint32_t start, StopCheck stop) const
{
    float ms = FIRST_NUDGE_MS;
    for (int i = 0; i < MAX_NUDGES; i++)
    {
        const float error = target - position();
        if (fabsf(error) <= TOLERANCE)
        {
            return OK;
        }
        if (stop())
        {
            return STOPPED;
        }
        float duty = NUDGE_DUTY * (error > 0 ? minUp : minDown);
        duty = min(duty, moveLimit) * (error > 0 ? 1 : -1);
        pulse(in1GoesUp ? duty : -duty, ms);

        const float after = target - position();
        Serial.printf("%lu,%.1f,%.1f,%.0f\n", (unsigned long)(millis() - start), target, target - after, duty);
        if (error * after < 0)
        {
            ms = max(ms * 0.6f, MIN_NUDGE_MS);
        }
        else if (fabsf(error) - fabsf(after) < fabsf(error) / 2)
        {
            ms = min(ms * 1.4f, MAX_NUDGE_MS);
        }
    }
    return TIMEOUT;
}

bool Slider::moveTo(float target, StopCheck stop)
{
    static const char *const REASONS[] = {"ok", "blocked, motor off", "stopped", "timeout"};
    if (!calibrated)
    {
        Serial.println("Not calibrated.");
        return false;
    }
    target = constrain(target, 0.0f, 100.0f);

    Serial.println("t_ms,target,position,duty");
    const uint32_t start = millis();
    Result result;
    int tries = 0;
    do
    {
        // Again if it coasted too far, above all into the top where the ADC is full.
        result = approach(target, start, stop);
        settle();
    } while (result == OK && fabsf(target - position()) > 2 * HANDOVER && ++tries < MAX_APPROACHES);
    if (result == OK)
    {
        result = nudge(target, start, stop);
    }
    Serial.printf("target %.1f%%, ended at %.1f%% after %lu ms: %s\n",
                  target, position(), (unsigned long)(millis() - start), REASONS[result]);
    return result == OK;
}
