#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

const int   CHANNEL    = 0;       // servo's channel on the PCA9685
const int   SHUNT_PIN  = A0;
const float SHUNT_OHMS = 0.1;
const float VREF       = 1.1;     // analog input's full-scale voltage (Uno's internal reference)
const float ADC_STEPS  = 1024;
const float MAX_mA     = 1200;    // cut the servo when the ~1 s average passes this

// Positions are in PCA9685 counts (1 count = 4.88 us)
const int   HOME    = 300;
const int   MIN_POS = 100;
const int   MAX_POS = 500;
const int   STEP    = 2;          // counts per 20 ms step
const int   ROCK    = 8 * STEP;   // full size of one rock, 8 steps

// Tune these
const float STIFFNESS = 15;       // mA of load per count moved, higher = harder to push
const float THRESHOLD = 100;      // ignore loads smaller than this
const int   MAX_MOVE  = 40;       // most counts moved per rock

Adafruit_PWMServoDriver pwm;
int   pos = HOME;                 // last commanded position
float load = 0;                   // positive = pushed towards lower counts
float zero = 0;                   // load with nothing touching the arm
float average = 0;                // current average for cutoff
unsigned long stepStart = 0;      // when the current 20 ms step began

// Move, then return the average current until the 20 ms step is over.
float moveAndRead(int count)
{
    pos = count;
    pwm.setPWM(CHANNEL, 0, pos);
    unsigned long sum = 0, n = 0;
    while (micros() - stepStart < 20000)
    {
        sum += analogRead(SHUNT_PIN);
        n++;
    }
    stepStart += 20000;

    float mA = (float)sum / n * VREF / ADC_STEPS / SHUNT_OHMS * 1000;
    Serial.print(F("micros:"));      Serial.print(micros());
    Serial.print(F(",pos_steps:"));  Serial.print(pos);
    Serial.print(F(",current_mA:")); Serial.println(mA);

    average += (mA - average) * 0.02;
    if (average > MAX_mA)
    {
        pwm.setPWM(CHANNEL, 0, 4096);   // 4096 = output fully off
        Serial.println(F("ESTOPPED OVERCURRENT."));
        while (true) {}
    }
    return mA;
}

// Move to target at STEP counts per step. Returns the average current of steps 4 to 8.
float sweepTo(int target)
{
    float sum = 0;
    for (int i = 1; pos != target; i++)
    {
        float mA = moveAndRead(pos + (target > pos ? STEP : -STEP));
        if (i > 3 && i <= 8) sum += mA;
    }
    return sum / 5;
}

// One rock up and back down, ending `move` counts from where it started.
void rock(int move)
{
    int start = pos;
    float up   = sweepTo(start + ROCK + max(move, 0));   // goes further up if pushed up
    float down = sweepTo(start + move);                  // goes further down if pushed down
    load = up - down - zero;
}

void setup()
{
    Serial.begin(115200);
    analogReference(INTERNAL);   // 1.1 V
    pwm.begin();
    pwm.setPWMFreq(50);

    stepStart = micros();
    for (int i = 0; i < 50; i++) moveAndRead(HOME);   // 1s to reach home

    // Measure zero, hands off
    rock(0);
    float sum = 0;
    for (int i = 0; i < 5; i++) { rock(0); sum += load; }
    zero = sum / 5;
    load = 0;
}

void loop()
{
    int move = 0;
    if (abs(load) > THRESHOLD) move = -load / STIFFNESS;   // give way to the push
    move = constrain(move, -MAX_MOVE, MAX_MOVE);
    move = constrain(pos + move, MIN_POS, MAX_POS - ROCK) - pos;
    rock(move / STEP * STEP);   // whole steps only

    Serial.print(F("load_mA:")); Serial.println(load);
}
