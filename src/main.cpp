// DATA OBTAINED:
// friction	approx = 215.2 + 63.7*speed + -8.7*direction

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

const int   CHANNEL    = 0;       // servo's channel on the PCA9685
const int   SHUNT_PIN  = A0;
const float SHUNT_OHMS = 0.1;
const float VREF       = 1.1;     // analog input's full-scale voltage (Uno's internal reference)
const float ADC_STEPS  = 1024;
const float MAX_mA     = 1200;    // cut the servo when the ~1 s average passes this

const int   HOME  = 300;          // rest position, in PCA9685 counts (1 count = 4.88 us)
const int   RANGE = 120;          // how far the sweeps go each way

Adafruit_PWMServoDriver pwm;
int pos = HOME;                   // last commanded position
float average = 0;                // current average for cutoff
unsigned long stepStart = 0;      // when the current 20 ms step began

// Move by `speed` counts, average the current until the 20 ms step is over, print one line.
void moveAndLog(int speed, const char* state)
{
    pos += speed;
    pwm.setPWM(CHANNEL, 0, pos);
    unsigned long sum = 0, n = 0;
    while (micros() - stepStart < 20000)
    {
        sum += analogRead(SHUNT_PIN);
        n++;
    }
    stepStart += 20000;   // the next step begins now, so printing uses up part of it

    float mA = (float)sum / n * VREF / ADC_STEPS / SHUNT_OHMS * 1000;
    Serial.print(F("micros:"));      Serial.print(micros());
    Serial.print(F(",state:"));      Serial.print(state);
    Serial.print(F(",speed:"));      Serial.print(speed);
    Serial.print(F(",pos_steps:"));  Serial.print(pos);
    Serial.print(F(",current_mA:")); Serial.println(mA);

    average += (mA - average) * 0.02;
    if (average > MAX_mA)
    {
        pwm.setPWM(CHANNEL, 0, 4096);   // 4096 = output fully off
        Serial.println(F("ESTOPPED OVERCURRENT."));
        while (true) {}
    }
}

// Steady-speed move. The first 12 steps are marked START, because reversing disturbs them.
void sweep(int distance, int speed)
{
    int steps = abs(distance) / speed;
    for (int i = 0; i < steps; i++)
        moveAndLog(distance > 0 ? speed : -speed, i < 12 ? "START" : "SWEEP");
}

void setup()
{
    Serial.begin(115200);
    analogReference(INTERNAL);   // 1.1 V
    pwm.begin();
    pwm.setPWMFreq(50);

    stepStart = micros();
    for (int i = 0; i < 50; i++) moveAndLog(0, "HOLD");   // 1s to reach home
    sweep(-RANGE, 2);
}

// Up and down at each speed, about 10 s per round, repeating.
void loop()
{
    for (int speed = 2; speed <= 8; speed += 2)
    {
        sweep(2 * RANGE, speed);
        sweep(-2 * RANGE, speed);
    }
}
