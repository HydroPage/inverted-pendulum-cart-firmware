#include <Arduino.h>
#include <AccelStepper.h>
#include <RotaryEncoder.h>
#include "balancer.h"

RotaryEncoder encoder(ENC_PIN_1, ENC_PIN_2, RotaryEncoder::LatchMode::TWO03);
AccelStepper stepper(AccelStepper::DRIVER, STEPPER_STEP_PIN, STEPPER_DIR_PIN);

struct SystemState
{
  float x;               //      m, +right, far left = 0
  float v;               //    m/s, +right
  float theta = THETA_0; //   rads, +CCW,   straight upwards = 0
  float omega;           // rads/s, +CCW
};

SystemState X;

void calibratePosition()
{
    stepper.setSpeed(metersToSteps(0.2));
    while (digitalRead(TACTILE_PIN) == HIGH)
    {
        stepper.runSpeed();
        yield();
    }
    
    stepper.setCurrentPosition(STEPS_IN_TRACK);

    stepper.setAcceleration(metersToSteps(0.2));
    stepper.runToNewPosition(metersToSteps(CENTER_POS_M));
}

float wrapPlusMinusPi(float angleRads)
{
    angleRads = fmod(angleRads + PI, TWO_PI);
    if (angleRads < 0)
        angleRads += TWO_PI;
    return angleRads - PI;
}

float encoderTicksToRadians(long encoderTicks)
{
    return wrapPlusMinusPi(encoderTicks / ENCODER_TICKS_PER_REV * TWO_PI);
}

float radiansToEncoderTicks(float rads)
{
    return rads / TWO_PI * ENCODER_TICKS_PER_REV;
}

IRAM_ATTR void onEncoderPulse()
{
    encoder.tick();
    
    static long prevEncoderPos = radiansToEncoderTicks(THETA_0);
    static unsigned long prevTickMicros = 0;

    long encoderPos = encoder.getPosition() - radiansToEncoderTicks(THETA_0);

    if (encoderPos != prevEncoderPos)
    {
        unsigned long now = micros();

        X.theta = encoderTicksToRadians(encoderPos);
        float prevTheta = encoderTicksToRadians(prevEncoderPos);

        X.x = stepsToMeters(stepper.currentPosition());
        X.v = stepsToMeters(stepper.speed());
        X.omega = (X.theta - prevTheta) * 1000000.0f / (now - prevTickMicros);

        prevEncoderPos = encoderPos;
        prevTickMicros = now;
    }
}

unsigned long lastBalancerTickMicros = 0;

void initializeBalancer()
{
    pinMode(TACTILE_PIN, INPUT_PULLUP);

    // Encoder ticking interrupts
    attachInterrupt(digitalPinToInterrupt(ENC_PIN_1), onEncoderPulse, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_PIN_2), onEncoderPulse, CHANGE);

    stepper.setPinsInverted(IS_STEPPER_INVERTED);
    stepper.setMaxSpeed(metersToSteps(MAX_SPEED_MPS));
    calibratePosition();

    lastBalancerTickMicros = micros();
}

// From Euler-Lagrange equations of motion
float getDesiredAccel_MPerS2(float targetX)
{
    float u = -(K[0]*(X.x - CENTER_POS_M - targetX) + K[1]*(X.v) + K[2]*(X.theta) + K[3]*(X.omega));
    return (u + m*g*sinf(X.theta)*cosf(X.theta) - m*L * X.omega*X.omega * sinf(X.theta)) / (M + m*sinf(X.theta)*sinf(X.theta));
}

inline float clampMag(float val, float maxAbs)
{
    return (val > 0) ? min(maxAbs, val) : max(-maxAbs, val);
}

void runBalancer()
{
    static float desiredVelocity = 0;

    unsigned long now = micros();
    float deltaTimeMicros = now - lastBalancerTickMicros;

    if (deltaTimeMicros > ACTUATION_DELAY_MICROS)
    {
        float distFromCenter = fabs(stepsToMeters(stepper.currentPosition()) - CENTER_POS_M);
        if (distFromCenter > FREE_SPACE_M / 2)
        {
            desiredVelocity = 0;
            stepper.runToNewPosition(metersToSteps(CENTER_POS_M));
            lastBalancerTickMicros = micros();
            return;
        }
        else if (fabs(X.theta) > LQR_THRESHOLD_RADS)
        {
            // if (digitalRead(TACTILE_PIN) == LOW)
            //     desiredVelocity = 0;

            float swingupAccel = 1.0f;
            if (X.omega * cosf(X.theta) < 0)
                swingupAccel = -1.0f;
            
            // Center bias
            swingupAccel += 2*(CENTER_POS_M - X.x);

            desiredVelocity += swingupAccel * deltaTimeMicros / 1000000.0f;
            desiredVelocity = clampMag(desiredVelocity, MAX_SPEED_MPS);
        }
        else
        {
            desiredVelocity += getDesiredAccel_MPerS2(0) * deltaTimeMicros / 1000000.0f;
            desiredVelocity = clampMag(desiredVelocity, MAX_SPEED_MPS);
        }

        stepper.setSpeed(metersToSteps(desiredVelocity));
        lastBalancerTickMicros = now;
    }

    stepper.runSpeed();
}