#ifndef BALANCER_H_
#define BALANCER_H_

#include "constants.h"

struct SystemState
{
  float x;               //      m, +right, far left = 0
  float v;               //    m/s, +right
  float theta = THETA_0; //   rads, +CCW,   straight upwards = 0
  float omega;           // rads/s, +CCW
};

SystemState X;

// Linear Quadratic Regulator gain matrix. u = -Kx
const float K[] {-0.31622776601686736, -0.5990909498934376, 8.729971437420447, 2.0209143502985536};

// Moves toward the edge until meeting the limit switch
// then goes to the center
void calibratePosition();

void initializeBalancer();

// Call as often as possible
// Measures system variables
// Runs current speed and changes speed with physics
void runBalancer();

#endif