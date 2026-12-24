
/* firmware/c/controller.h */

#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <stdint.h>

typedef struct
{
    int32_t proportional_gain,
            integral_gain,
            output_min,
            output_max,
            integrator;
} PIController;

void controller_init(
    PIController *controller,
    int32_t proportional_gain,
    int32_t integral_gain,
    int32_t output_min,
    int32_t output_max
);


int32_t controller_step(
    PIController *controller,
    int32_t target_setpoint,
    int32_t current_measurement
);

#endif