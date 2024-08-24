#include <Arduino.h>
#include <AccelStepper.h>
#include <RotaryEncoder.h>
#include "constants.h"

#define DEBUG_PRINTS

RotaryEncoder encoder(ENC_PIN_1, ENC_PIN_2, RotaryEncoder::LatchMode::TWO03);
AccelStepper stepper(AccelStepper::DRIVER, STEPPER_STEP_PIN, STEPPER_DIR_PIN);

// Linear Quadratic Regulator gain matrix. u = -Kx
// const float K[] {-3.162277660168767, -2.4461177687933504, 13.807496884803022, 1.670923325406005};
const float K[] {-1.0000000000000278, -1.19348872953557, 11.479737279626745, 1.3327856591100424};

typedef struct
{
  float x;               //      m, +right, far left = 0
  float v;               //    m/s, +right
  float theta = THETA_0; //   rads, +CCW,   straight upwards = 0
  float omega;           // rads/s, +CCW
} SystemState;

SystemState X;

void setAcceleration_MPerS2(float acc)
{
    // This is a bit exploitative of how the lib works.
    // This may also be kind of slow. TBD
    stepper.setAcceleration(metersToSteps(abs(acc)));
    stepper.moveTo(acc * 999999);
    // ^^^ arbitrary target, just in the same
    // direction as given acceleration
}

// From Euler-Lagrange equations of motion
float getDesiredAccel_MPerS2()
{
    static float deltaX = 0;
    // auto mills = millis();
    // if (mills % 6000 < 200)
    //     deltaX = 0.2f;
    // else if (mills % 3000 < 200)
    //     deltaX = -0.2f;
    // deltaX = 0.3*sinf(millis() / 500.0f * TWO_PI);
    // Serial.println(deltaX);

    float u = -(K[0]*(X.x - CENTER_POS_M - deltaX) + K[1]*(X.v) + K[2]*(X.theta) + K[3]*(X.omega));
    return (u + m*g*sinf(X.theta)*cosf(X.theta) - m*L * X.omega*X.omega * sinf(X.theta)) / (M + m*sinf(X.theta)*sinf(X.theta));
}

// Call as often as possible
void refreshMeasurements()
{
    static unsigned long prevTime = 0;
    unsigned long now = micros();
    unsigned long deltaTimeMicros = now - prevTime;
    static float lastTheta = THETA_0;

    X.x = stepsToMeters(stepper.currentPosition());
    X.v = stepsToMeters(stepper.speed());

    X.theta = encoder.getPosition() / ENCODER_TICKS_PER_REV * TWO_PI;
    X.theta = fmod(X.theta + PI, TWO_PI) - PI;

    if (X.theta > 0)
        X.theta -= PI;
    else
        X.theta += PI;

    X.omega = (X.theta - lastTheta) * 1000000.0f / deltaTimeMicros;

    lastTheta = X.theta;
    prevTime = now;
}

void calibratePosition()
{
    stepper.setSpeed(metersToSteps(0.1));
    while (digitalRead(TACTILE_PIN) == HIGH)
    {
        stepper.runSpeed();
        delayMicroseconds(10);
    }
    
    stepper.setCurrentPosition(STEPS_IN_TRACK);

    stepper.setAcceleration(metersToSteps(0.2));
    stepper.runToNewPosition(metersToSteps(CENTER_POS_M));
}

IRAM_ATTR void tickEncoder()
{
    encoder.tick();
}

void setup()
{
    Serial.begin(115200);

    pinMode(TACTILE_PIN, INPUT_PULLUP);

    // Encoder ticking interrupts
    attachInterrupt(digitalPinToInterrupt(ENC_PIN_1), tickEncoder, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_PIN_2), tickEncoder, CHANGE);

    stepper.setPinsInverted(IS_STEPPER_INVERTED);
    stepper.setMaxSpeed(metersToSteps(MAX_SPEED_MPS));
    calibratePosition();
}

void loop()
{
    static float desiredVelocity = 0;

    static unsigned long prevTime = 0;
    unsigned long now = micros();
    float deltaTimeMicros = now - prevTime;

    if (deltaTimeMicros > ACTUATION_DELAY_MICROS)
    {
        refreshMeasurements();
        float accel = 0.0f;

        float distFromCenter = fabs(stepsToMeters(stepper.currentPosition()) - CENTER_POS_M);
        if (distFromCenter > FREE_SPACE_M / 2)
        {
            desiredVelocity = 0;
            stepper.runToNewPosition(metersToSteps(CENTER_POS_M));
        }
        else if (fabs(X.theta) > LQR_THRESHOLD_RADS)
        {
            desiredVelocity = 0;
        }
        else
        {
            accel = getDesiredAccel_MPerS2();
            desiredVelocity += accel * (deltaTimeMicros / 1000000.0f);

            if (desiredVelocity > 0)
                desiredVelocity = min(MAX_SPEED_MPS, desiredVelocity);
            else
                desiredVelocity = max(-MAX_SPEED_MPS, desiredVelocity);
        }

        stepper.setSpeed(metersToSteps(desiredVelocity));

        // Debug prints, DO NOT TEST RUN WITH ALL OF THESE, THEY ARE VERY SLOW
        // Serial.print("x: ");
        // Serial.print(X.x);
        // Serial.print(" v: ");
        // Serial.print(X.v);
        // Serial.print(" Theta: ");
        // Serial.print(X.theta);
        // Serial.print(" Omega: ");
        // Serial.println(X.omega);
        // Serial.print(" Force: ");
        // Serial.print(-(K[0]*(X.x) + K[1]*(X.v) + K[2]*(X.theta) + K[3]*(X.omega)));
        // Serial.print(" Accel: ");
        // Serial.println(accel);

        prevTime = now;
    }

    stepper.runSpeed();
}