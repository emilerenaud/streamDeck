// Bench test for the 8V boost (U4), the motor driver (U2, MP6507) and the two keys.
//
//   pio run -e motor_debug -t upload
//   pio device monitor -e motor_debug
//
// Type a command and press Enter. "h" lists the commands. Nothing moves until
// you ask for it, every motor run has a time limit, and pressing Enter ends a run.
//
// The board has no way to measure 8V, motor current or the FAULT pin from the
// ESP32, so the program tells you when to look at the multimeter or at LED1.

#include <Arduino.h>
#include "slider.h"

#define EN_8V_PIN 21
#define SLEEP_DRIVE 9 // shared by both motors, low = driver asleep

// Each key closes to GND. The key board has a 10k pull-up and 0.1 uF per key.
struct Button
{
    const char *name;
    uint8_t pin;
};

static const Button BUTTONS[2] = {
    {"SW-1 (IO5)", 5},
    {"SW-2 (IO6)", 6},
};

struct Motor
{
    const char *name;
    uint8_t in1;
    uint8_t in2;
    uint8_t slidePin;
    uint8_t servoPin;
};

static const Motor MOTORS[2] = {
    {"1 (P6)", 10, 11, 1, 4},
    {"2 (P7)", 13, 12, 14, 18},
};

static const int MAX_RUN_MS = 3000;
static const int DEFAULT_DUTY = 80;  // percent. Moves with g have their own limit, in slider.h
static const int DEFAULT_MS = 25;    // moves about 10% of the travel at 80%
static const int MOVED_COUNTS = 100; // out of 4095, well above ADC noise

// Calibration and PID work on the servo track.
static Slider sliders[2] = {
    Slider(MOTORS[0].in1, MOTORS[0].in2, MOTORS[0].servoPin),
    Slider(MOTORS[1].in1, MOTORS[1].in2, MOTORS[1].servoPin),
};

static const Motor *motor = &MOTORS[0];
static bool boostOn = false;
static bool driverAwake = false;

// ---------------------------------------------------------------- outputs

// Always go through analogWrite. Once a pin has been used for PWM,
// digitalWrite no longer changes it.
static void drivePin(uint8_t pin, int percent)
{
    analogWrite(pin, constrain(percent, 0, 100) * 255 / 100);
}

// Both inputs low: outputs off, the motor is free.
static void coast()
{
    for (const Motor &m : MOTORS)
    {
        drivePin(m.in1, 0);
        drivePin(m.in2, 0);
    }
}

// Positive = IN1 (forward), negative = IN2 (reverse).
static void drive(int percent)
{
    drivePin(motor->in1, percent > 0 ? percent : 0);
    drivePin(motor->in2, percent < 0 ? -percent : 0);
}

static void setBoost(bool on)
{
    digitalWrite(EN_8V_PIN, on);
    boostOn = on;
}

static void setDriver(bool awake)
{
    coast();
    digitalWrite(SLEEP_DRIVE, awake);
    driverAwake = awake;
    delay(5); // the MP6507 needs up to 1.5 ms to wake
}

static void allOff()
{
    setDriver(false);
    setBoost(false);
}

struct PowerState
{
    bool boost;
    bool driver;
};

// Turns the boost and driver on for a test. Returns what they were before.
static PowerState powerUp()
{
    const PowerState before = {boostOn, driverAwake};
    setBoost(true);
    delay(200);
    setDriver(true);
    return before;
}

static void restorePower(const PowerState &before)
{
    setDriver(before.driver);
    setBoost(before.boost);
}

// ----------------------------------------------------------------- inputs

static int readAvg(uint8_t pin)
{
    uint32_t sum = 0;
    for (int i = 0; i < 16; i++)
    {
        sum += analogRead(pin);
    }
    return sum / 16;
}

static void flushInput()
{
    while (Serial.available())
    {
        Serial.read();
    }
}

static void printStatus()
{
    Serial.printf("motor %s | boost %s | driver %s | slide %d | servo %d\n",
                  motor->name, boostOn ? "ON" : "off", driverAwake ? "AWAKE" : "asleep",
                  readAvg(motor->slidePin), readAvg(motor->servoPin));
}

// ------------------------------------------------------------------- runs

static bool readyToDrive()
{
    if (!driverAwake)
    {
        Serial.println("Driver is asleep. Send w1 first.");
        return false;
    }
    if (!boostOn)
    {
        Serial.println("Note: boost is off, so the motor only gets about 4.5V through D2.");
    }
    return true;
}

// Runs the selected motor and logs the position. Returns false if stopped from the keyboard.
static bool run(int percent, int ms, bool log)
{
    ms = constrain(ms, 1, MAX_RUN_MS);
    flushInput();
    if (log)
    {
        Serial.println("t_ms,slide,servo");
    }

    const uint32_t start = millis();
    uint32_t nextLog = 0;
    bool completed = true;
    drive(percent);
    while (millis() - start < (uint32_t)ms)
    {
        if (Serial.available())
        {
            completed = false;
            break;
        }
        const uint32_t t = millis() - start;
        if (log && t >= nextLog)
        {
            Serial.printf("%lu,%d,%d\n", (unsigned long)t, analogRead(motor->slidePin), analogRead(motor->servoPin));
            nextLog = t + 2;
        }
    }
    coast();
    // Keep logging a little, to see how far it coasts.
    while (log && completed && millis() - start < (uint32_t)ms + 40)
    {
        Serial.printf("%lu,%d,%d\n", (unsigned long)(millis() - start), analogRead(motor->slidePin), analogRead(motor->servoPin));
        delay(4);
    }

    if (!completed)
    {
        flushInput();
        Serial.println("Stopped.");
    }
    return completed;
}

static void runCommand(int percent, int ms)
{
    if (!readyToDrive())
    {
        return;
    }
    const int before = readAvg(motor->servoPin);
    run(percent, ms, true);
    delay(100);
    const int after = readAvg(motor->servoPin);
    Serial.printf("servo %d -> %d (%+d)\n", before, after, after - before);
}

// ------------------------------------------------------------------ tests

// Drives each control pin low and high and reads the pin back. A mismatch means
// a short on that net. It cannot see an open joint: probe the driver side for that.
static void pinTest()
{
    struct
    {
        const char *name;
        uint8_t pin;
    } const pins[] = {
        {"Drive_1A", 10}, {"Drive_1B", 11}, {"Drive_2A", 13}, {"Drive_2B", 12},
        {"SLEEP_DRIVE", SLEEP_DRIVE}, {"EN-8V", EN_8V_PIN},
    };

    const PowerState powerBefore = {boostOn, driverAwake};
    allOff();
    // Take the motor pins back from PWM so digitalWrite and digitalRead work on them.
    for (const auto &p : pins)
    {
        pinMode(p.pin, OUTPUT);
        digitalWrite(p.pin, LOW);
    }
    for (const auto &p : pins)
    {
        digitalWrite(p.pin, LOW);
        delay(2);
        const int low = digitalRead(p.pin);
        digitalWrite(p.pin, HIGH);
        delay(2);
        const int high = digitalRead(p.pin);
        digitalWrite(p.pin, LOW);
        Serial.printf("%-12s GPIO%-2d low reads %d, high reads %d  %s\n", p.name, p.pin, low, high,
                      (low == 0 && high == 1) ? "ok" : "SHORTED?");
    }
    restorePower(powerBefore);
}

// Holds each driver input high with full-on DC so it can be followed with a multimeter.
static void probeTest()
{
    if (!readyToDrive())
    {
        return;
    }
    Serial.println("UNPLUG THE MOTOR first. Press Enter when ready.");
    flushInput();
    while (!Serial.available())
    {
        delay(10);
    }

    for (int dir = 1; dir >= -1; dir -= 2)
    {
        flushInput();
        drive(dir * 100);
        Serial.printf("IN%d high. Expect about 8V on %s and 0V on %s. Enter for next (20 s limit).\n",
                      dir > 0 ? 1 : 2, dir > 0 ? "OUT1" : "OUT2", dir > 0 ? "OUT2" : "OUT1");
        const uint32_t start = millis();
        while (!Serial.available() && millis() - start < 20000)
        {
            delay(10);
        }
        coast();
    }
    flushInput();
    Serial.println("Done, outputs off.");
}

// Moves the fader both ways and works out what the result points to.
static void autoTest()
{
    const PowerState powerBefore = powerUp();

    // The fader may start against either end, so go forward, back, then forward again.
    static const int STEPS[3] = {DEFAULT_DUTY, -DEFAULT_DUTY, DEFAULT_DUTY};
    int delta[3];
    for (int i = 0; i < 3; i++)
    {
        const int before = readAvg(motor->servoPin);
        if (!run(STEPS[i], DEFAULT_MS, false))
        {
            restorePower(powerBefore);
            return;
        }
        delay(200);
        delta[i] = readAvg(motor->servoPin) - before;
        Serial.printf("%s: servo moved %+d\n", STEPS[i] > 0 ? "forward" : "reverse", delta[i]);
    }
    restorePower(powerBefore);

    const int fwd = abs(delta[0]) > abs(delta[2]) ? delta[0] : delta[2];
    const int rev = delta[1];
    const bool fwdMoved = abs(fwd) > MOVED_COUNTS;
    const bool revMoved = abs(rev) > MOVED_COUNTS;

    if (fwdMoved && revMoved && (fwd > 0) != (rev > 0))
    {
        Serial.printf("PASS: moves both ways. Forward makes servo go %s.\n", fwd > 0 ? "up" : "down");
    }
    else if (fwdMoved && revMoved)
    {
        Serial.println("ODD: both directions moved the same way. Was the fader touched? Run it again.");
    }
    else if (fwdMoved || revMoved)
    {
        Serial.printf("FAIL: only %s works. Put the fader mid-travel and repeat. If it still fails, use p and d.\n",
                      fwdMoved ? "forward" : "reverse");
    }
    else
    {
        Serial.println("FAIL: no movement seen. Check in this order:");
        Serial.println(" 1. Does servo change in 's' when you move the fader by hand? If not, it is the slider wiring.");
        Serial.println(" 2. b1, then measure 8V on the motor side of T8.");
        Serial.println(" 3. b1, w1, d, then follow the 8V to the motor connector.");
    }
}

// Repeated starts, to watch 8V under load on a meter (min hold) or a scope.
static void loadTest(int percent)
{
    if (!readyToDrive())
    {
        return;
    }
    Serial.printf("40 quick reversals at %d%%. Watch 8V on J3. Enter stops.\n", percent);
    for (int i = 0; i < 40; i++)
    {
        if (!run(i % 2 ? -percent : percent, DEFAULT_MS, false))
        {
            return;
        }
    }
    Serial.println("Done.");
}

// Prints each press and release. Does not touch the motors or the boost.
static void buttonTest()
{
    static const uint32_t TEST_MS = 30000;
    static const uint32_t DEBOUNCE_MS = 10;
    bool pressed[2];
    uint32_t changedAt[2];
    uint32_t pressedAt[2];
    int presses[2] = {0, 0};

    flushInput();
    for (int i = 0; i < 2; i++)
    {
        pressed[i] = digitalRead(BUTTONS[i].pin) == LOW;
        changedAt[i] = pressedAt[i] = millis();
        Serial.printf("%s starts %s\n", BUTTONS[i].name, pressed[i] ? "PRESSED" : "released");
    }
    if (pressed[0] || pressed[1])
    {
        Serial.println("If nobody is holding that key: it is shorted to GND, or GND and 3V3 are swapped in the cable.");
    }
    Serial.println("Press the keys. Enter stops (30 s limit).");

    const uint32_t start = millis();
    while (!Serial.available() && millis() - start < TEST_MS)
    {
        for (int i = 0; i < 2; i++)
        {
            const uint32_t now = millis();
            const bool down = digitalRead(BUTTONS[i].pin) == LOW;
            if (down == pressed[i])
            {
                changedAt[i] = now;
            }
            else if (now - changedAt[i] >= DEBOUNCE_MS)
            {
                pressed[i] = down;
                changedAt[i] = now;
                if (down)
                {
                    presses[i]++;
                    pressedAt[i] = now;
                    Serial.printf("%s pressed\n", BUTTONS[i].name);
                }
                else
                {
                    Serial.printf("%s released after %lu ms\n", BUTTONS[i].name, (unsigned long)(now - pressedAt[i]));
                }
            }
        }
        delay(1);
    }
    flushInput();
    for (int i = 0; i < 2; i++)
    {
        Serial.printf("%s: %d presses%s\n", BUTTONS[i].name, presses[i],
                      presses[i] == 0 ? ", check its solder joints and wire" : "");
    }
}

// ----------------------------------------------------- calibration and PID

static Slider &slider()
{
    return sliders[motor - MOTORS];
}

static bool keyPressed()
{
    return Serial.available() > 0;
}

// Powers the motor for one calibration or a list of moves, then puts the power back as it was.
static void withPower(void (*action)(const float *, int), const float *values, int count)
{
    const PowerState powerBefore = powerUp();
    flushInput();
    action(values, count);
    flushInput();
    restorePower(powerBefore);
}

// The MP6507 stops its regulator and charge pump in sleep, so waking it is a clean restart.
// EN-8V only switches the boost if jumper T1 is bridged.
static bool restartPower(int attempt)
{
    if (attempt == 1)
    {
        Serial.println("Restarting the motor driver...");
        setDriver(false);
        delay(20);
        setDriver(true);
        return true;
    }
    if (attempt == 2)
    {
        Serial.println("Restarting the boost and the motor driver...");
        allOff();
        delay(300);
        setBoost(true);
        delay(200);
        setDriver(true);
        return true;
    }
    return false;
}

static void calibrateAction(const float *duty, int)
{
    slider().calibrate(*duty, keyPressed, restartPower);
}

static void moveAction(const float *targets, int count)
{
    for (int i = 0; i < count; i++)
    {
        if (!slider().moveTo(targets[i], keyPressed))
        {
            return;
        }
        delay(300);
    }
}

static void calibrateCommand(float duty)
{
    withPower(calibrateAction, &duty, 1);
}

// Reads up to max positive decimal numbers separated by spaces. Returns how many, or -1 if
// something else is in the text. sscanf("%f") rejected valid numbers on the board.
static int parseNumbers(const char *text, float *values, int max)
{
    int count = 0;
    while (true)
    {
        while (*text == ' ' || *text == '\t')
        {
            text++;
        }
        if (*text == '\0')
        {
            return count;
        }
        if (count == max)
        {
            return -1;
        }

        float value = 0;
        float scale = 0; // 0 until the decimal point, then 0.1, 0.01...
        bool digits = false;
        for (; *text != '\0' && *text != ' ' && *text != '\t'; text++)
        {
            if (*text >= '0' && *text <= '9')
            {
                const int digit = *text - '0';
                value = scale == 0 ? value * 10 + digit : value + digit * scale;
                scale /= 10;
                digits = true;
            }
            else if ((*text == '.' || *text == ',') && scale == 0)
            {
                scale = 0.1f;
            }
            else
            {
                return -1;
            }
        }
        if (!digits)
        {
            return -1;
        }
        values[count++] = value;
    }
}

static void goCommand(const char *args)
{
    static const float DEMO[] = {10, 90, 50};
    float values[2]; // position, power limit
    const int n = parseNumbers(args, values, 2);
    if (!slider().isCalibrated())
    {
        Serial.println("Send c first to calibrate this slider.");
    }
    else if (n > 0)
    {
        if (n == 2)
        {
            slider().moveLimit = constrain(values[1], 30.0f, 100.0f);
        }
        withPower(moveAction, values, 1);
    }
    else if (n == 0)
    {
        withPower(moveAction, DEMO, 3);
    }
    else
    {
        Serial.printf("Could not read \"%s\". Give a position, for example: g 50\n", args);
    }
}

static void gainsCommand(const char *args)
{
    float gains[3];
    const int n = parseNumbers(args, gains, 3);
    if (n == 3)
    {
        slider().kp = gains[0];
        slider().ki = gains[1];
        slider().kd = gains[2];
    }
    else if (n != 0)
    {
        Serial.printf("Could not read \"%s\". Give all three, for example: k 2 10 0.02\n", args);
    }
    Serial.printf("kp %.3f | ki %.3f | kd %.3f\n", slider().kp, slider().ki, slider().kd);
    slider().printCalibration();
}

// --------------------------------------------------------------- commands

static void printHelp()
{
    Serial.println();
    Serial.println("Stream deck motor debug");
    Serial.println("  t              automatic test of the selected motor");
    Serial.println("  m1 / m2        select motor 1 (P6) or 2 (P7)");
    Serial.println("  s              status and fader position");
    Serial.println("  b1 / b0        8V boost on / off");
    Serial.println("  w1 / w0        wake / sleep the motor driver");
    Serial.println("  f [duty] [ms]  forward, default 80 25, max 3000 ms");
    Serial.println("  r [duty] [ms]  reverse");
    Serial.println("  c [duty]       calibrate: find both ends, direction and lowest duty (default 80)");
    Serial.println("  g [percent]    move to a position, or to 10, 90 then 50 if none given");
    Serial.println("  g 50 80        same, and set the power limit for moves to 80% (default 90, kept until reset)");
    Serial.println("  k [p i d]      show or set the PID gains, kept until reset");
    Serial.println("  l [duty]       load test: 40 quick reversals, watch 8V");
    Serial.println("  p              check control pins for shorts (motors off)");
    Serial.println("  d              hold each driver input high to probe with a meter");
    Serial.println("  n              button test: shows each press of SW-1 and SW-2");
    Serial.println("  x              everything off");
    Serial.println();
}

static void handle(const char *line)
{
    int a = 0;
    int b = 0;
    const int n = sscanf(line + 1, "%d %d", &a, &b);
    const int duty = n >= 1 ? constrain(a, 0, 100) : DEFAULT_DUTY;
    const int ms = n >= 2 ? b : DEFAULT_MS;

    switch (line[0])
    {
    case 't':
        autoTest();
        break;
    case 'm':
        if (n >= 1 && (a == 1 || a == 2))
        {
            coast();
            motor = &MOTORS[a - 1];
        }
        printStatus();
        break;
    case 's':
        printStatus();
        break;
    case 'b':
    case 'w':
        if (n < 1 || (a != 0 && a != 1))
        {
            Serial.println("Use b1, b0, w1 or w0.");
            break;
        }
        line[0] == 'b' ? setBoost(a) : setDriver(a);
        printStatus();
        break;
    case 'f':
        runCommand(duty, ms);
        break;
    case 'r':
        runCommand(-duty, ms);
        break;
    case 'c':
        calibrateCommand(n >= 1 ? constrain(a, 30, 100) : DEFAULT_DUTY);
        break;
    case 'g':
        goCommand(line + 1);
        break;
    case 'k':
        gainsCommand(line + 1);
        break;
    case 'l':
        loadTest(duty);
        break;
    case 'p':
        pinTest();
        break;
    case 'd':
        probeTest();
        break;
    case 'n':
        buttonTest();
        break;
    case 'x':
        allOff();
        printStatus();
        break;
    default:
        printHelp();
    }
}

void setup()
{
    // Everything off before anything else. R1 pulls EN-8V up, so the boost runs
    // from power-on until this point.
    pinMode(EN_8V_PIN, OUTPUT);
    pinMode(SLEEP_DRIVE, OUTPUT);
    allOff();

    // The internal pull-up keeps an unconnected key reading as released.
    for (const Button &b : BUTTONS)
    {
        pinMode(b.pin, INPUT_PULLUP);
    }

    Serial.begin(115200);
}

void loop()
{
    static char line[32];
    static size_t length = 0;
    static bool greeted = false;

    // USB serial drops what is printed before the monitor opens.
    if (!greeted && Serial)
    {
        greeted = true;
        delay(200);
        printHelp();
        printStatus();
    }

    while (Serial.available())
    {
        const char c = Serial.read();
        if (c == '\r' || c == '\n')
        {
            if (length > 0)
            {
                line[length] = '\0';
                length = 0;
                handle(line);
            }
        }
        else if (length < sizeof(line) - 1)
        {
            line[length++] = c;
        }
    }
}
