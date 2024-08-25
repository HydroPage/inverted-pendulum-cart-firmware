#ifndef CONSTS_H
#define CONSTS_H


#define TRACK_LENGTH_M 0.884f
#define STEPS_IN_TRACK 4430.0f * 16.0f
#define STEPS_PER_M (STEPS_IN_TRACK / TRACK_LENGTH_M)
#define CENTER_POS_M (TRACK_LENGTH_M / 2)
#define FREE_SPACE_M 0.85f
#define MAX_SPEED_MPS 0.75f

    //    cart     encoder  misc
#define M 0.108f + 0.135f + 0.020f  // Cart mass, kg
#define m 0.183f / 3                 // Equivalent tip mass, kg
#define L 0.61f                      // Rod length, m
#define g 9.81f                     // m/s^2

#define metersToSteps(m) m * STEPS_PER_M
#define stepsToMeters(st) st / STEPS_PER_M

#define TACTILE_PIN D3
#define MODE_CHANGE_PIN D4
#define MODE_LED_PIN D7

// Rotary encoder
#define ENC_PIN_1 D1  // GREEN WIRE
#define ENC_PIN_2 D2  // WHITE WIRE
#define ENCODER_TICKS_PER_REV 1200.0f

// Stepper motor
#define STEPPER_STEP_PIN D6
#define STEPPER_DIR_PIN D5
#define IS_STEPPER_INVERTED true

#define THETA_0 PI
#define ACTUATION_REFRESH_RATE_HZ 1200
#define ACTUATION_DELAY_MICROS (1000000 / ACTUATION_REFRESH_RATE_HZ)

#define LQR_THRESHOLD_RADS 0.4
#define DEACTIVATION_THRESHOLDS_RADS 0.4

#endif