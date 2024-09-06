#ifndef BALANCER_H_
#define BALANCER_H_

#include "constants.h"

// Linear Quadratic Regulator gain matrix. u = -Kx
const float K[] {-0.3162277660168736, -0.5984091766547727, 8.717307914820614, 2.019270802825008};

// Moves toward the edge until meeting the limit switch
// then goes to the center
void calibratePosition();

void initializeBalancer();

// Call as often as possible
// Measures system variables
// Runs current speed and changes speed with physics
void runBalancer();

#endif