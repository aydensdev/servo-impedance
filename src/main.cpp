#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

enum Mode { RAW, TORQUE, IMPEDANCE };
const Mode MODE = TORQUE;

const int   CHANNEL    = 0;       // servo's channel on the PCA9685
const int   SHUNT_PIN  = A0;
const float SHUNT_OHMS = 0.1;
const float VREF       = 5.0;     // analog input's full-scale voltage
const float ADC_STEPS  = 1024;    // 4096 for a 12-bit board
const float HOME_US    = 1416;   // rest position, in us (290 counts x 4.88 us)
const float MAX_mA     = 5000;    // cut the servo above this current

const float ROCK_US    = 30;      // rock size, about 4 degrees each way

Adafruit_PWMServoDriver pwm;
float zero = 0;    // load reading with nothing touching the arm
float shift = 0;   // how far the arm has given way

enum State { SETTLING, FORWARD, REVERSE };
const char* stateNames[] = { "SETTLING", "FORWARD", "REVERSE" };

float toMA(float reading) 
{ 
    return reading * VREF / ADC_STEPS / SHUNT_OHMS * 1000; 
}

void logState(State state) 
{
    Serial.print(F("micros:")); Serial.print(micros());
    Serial.print(F(",state:")); Serial.println(stateNames[state]);
}

void checkCurrent(float mA) 
{
    if (mA <= MAX_mA) return;
    pwm.setPWM(CHANNEL, 0, 4096);   // 4096 = output fully off
    Serial.println(F("ESTOPPED OVERCURRENT."));
    while (true) {}
}

// Move, then return the average current over one 20 ms servo period.
float moveAndRead(float us) 
{
    pwm.writeMicroseconds(CHANNEL, us);
    unsigned long start = micros(), sum = 0, n = 0;
    while (micros() - start < 20000) 
    { 
        sum += analogRead(SHUNT_PIN); 
        n++; 
    }
    float mA = toMA((float)sum / n);
    checkCurrent(mA);
    Serial.print(F("micros:")); Serial.print(micros());
    Serial.print(F(",current_mA:"));  Serial.println(mA);
    return mA;
}

// Move 2*ROCK_US in 8 steps and average the last 5 (reversing disturbs the first 3).
float sweep(float from, float to) 
{
    float sum = 0;
    for (int i = 1; i <= 8; i++) 
    {
        float mA = moveAndRead(from + (to - from) * i / 8);
        if (i > 3) sum += mA;
    }
    return sum / 5;
}

// returns value averaged over 160ms forward minus 160ms reverse (8 steps * 20 ms)
float measureLoad() 
{
    float low = HOME_US - ROCK_US;
    float high = HOME_US + ROCK_US;

    logState(SETTLING);
    for (int i = 0; i < 5; i++) moveAndRead(low);   // settle at the start

    logState(FORWARD);
    float up = sweep(low, high);

    logState(REVERSE);
    float down = sweep(high, low);

    return up - down; // friction cancels, leaving a signed load.
}

void setup() 
{
    Serial.begin(115200);
    pwm.begin();
    pwm.setPWMFreq(50);
    for (int i = 0; i < 50; i++) moveAndRead(HOME_US);   // 1s to reach home
    zero = measureLoad();                                // measure gravity load
}

void loop() 
{
    float load = measureLoad() - zero;
    Serial.print(F("micros:")); Serial.print(micros());
    Serial.print(F(",load_mA:"));  Serial.println(load);
}
