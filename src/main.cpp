#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

const int   CHANNEL    = 0;       // servo's channel on the PCA9685
const int   SHUNT_PIN  = A0;
const float SHUNT_OHMS = 0.1;
const float VREF       = 1.1;     // analog input's full-scale voltage (Uno's internal reference)
const float ADC_STEPS  = 1024;
const float MAX_mA     = 1200;    // cut the servo when the ~1 s average passes this

const int   HOME = 300;           // rest position, in PCA9685 counts (1 count = 4.88 us)
const int   ROCK = 8;             // rock size each way, in counts (8 steps of 2 counts per sweep)
const int   LIMIT = 180;
Adafruit_PWMServoDriver pwm;

float up = 0, down = 0;     // average current of the latest sweep each way
float average = 0;          // current average for cutoff

float zero = -35.4;         // make per joint and do a better calibration with warmup
float friction = 699.7;     // "
bool rockingUp = true;
bool bigSweep = false;

// Move, then return the average current over one 20 ms servo period.
float moveAndRead(int count)
{
    pwm.setPWM(CHANNEL, 0, count);
    unsigned long start = micros(), sum = 0, n = 0;
    while (micros() - start < 20000) 
    { 
        sum += analogRead(SHUNT_PIN); 
        n++; 
    }
    float mA = (float)sum / n * VREF / ADC_STEPS / SHUNT_OHMS * 1000;
    Serial.print(F("micros:")); Serial.print(micros());
    Serial.print(F(",pos_steps:"));  Serial.print(count);
    Serial.print(F(",current_mA:"));  Serial.println(mA);

    average += (mA - average) * 0.02;
    if (average > MAX_mA)
    {
        pwm.setPWM(CHANNEL, 0, 4096);   // 4096 = output fully off
        Serial.println(F("ESTOPPED OVERCURRENT."));
        while (true) {}
    }
    return mA;
}

// Move 2*ROCK in 8 steps and average the last 5 (reversing disturbs the first 3).
float sweep(int from, int to)
{
    float sum = 0;
    for (int i = 1; i <= 8; i++) 
    {
        float mA = moveAndRead(from + (to - from) * i / 8);
        if (i > 3) sum += mA;
    }
    return sum / 5;
}

float idleRock()
{
    if (rockingUp) {
        up   = sweep(HOME - ROCK, HOME + ROCK);
    } else {
        down = sweep(HOME + ROCK, HOME - ROCK);
    }
    rockingUp = !rockingUp;
    return up - down;
}

void setup() 
{
    Serial.begin(115200);
    analogReference(INTERNAL);   // 1.1 V
    pwm.begin();
    pwm.setPWMFreq(50);
    for (int i = 0; i < 50; i++) moveAndRead(HOME);   // 1s to reach home 
    
    idleRock();
    idleRock();
}

void loop()
{
    if (bigSweep) { return; }

    if (millis() > 20000) 
    {
        for (int i = 0; i < 50; i++) moveAndRead(HOME-LIMIT);
        float sum = 0;
        // 360 counts in 40 * (9 counts per 20ms step), max speed ~16 counts per step
        for (int i = 1; i <= 40; i++) 
        {
            float mA = moveAndRead(HOME-LIMIT + (2*LIMIT) * i / 40);
            if (i > 3) sum += mA;
        }
        float movingLoad = 2 * (sum / (40-3));
        Serial.print(F(",load_mA:"));  Serial.println(movingLoad);
        bigSweep = true;
    } else 
    {
        float idleLoad = idleRock() - zero;
        Serial.print(F(",load_mA:"));  Serial.println(idleLoad);
    }
}
