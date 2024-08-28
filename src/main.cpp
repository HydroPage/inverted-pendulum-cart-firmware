#include <Arduino.h>
#include "balancer.h"

void setup()
{
    Serial.begin(115200);
    initializeBalancer();
}

void loop()
{
    runBalancer();
}