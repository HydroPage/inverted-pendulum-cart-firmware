#ifndef BALANCER_H_
#define BALANCER_H_

#include "constants.h"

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