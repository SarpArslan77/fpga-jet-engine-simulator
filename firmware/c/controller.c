
/* firmware/c/controller.c */

#include "controller.h"
#include "firmware_params.h"

/*
 ? static: Makes the function private to other files.
*/
static int32_t clamp(
    int32_t value,
    int32_t min,
    int32_t max
) {
    int32_t clamped_value;
    if (value > max) {
        clamped_value = max;
    } else if (value < min) {
        clamped_value = min;
    } else {
        clamped_value = value;
    }

    return clamped_value;
}

void controller_init(
    PIController *controller,
    int32_t proportional_gain,
    int32_t integral_gain,
    int32_t output_min,
    int32_t output_max
) {
    controller->proportional_gain = proportional_gain;
    controller->integral_gain = integral_gain;
    controller->output_min = output_min;
    controller->output_max = output_max;

    /* Explicitly zero states to avoid uninitialized RAM. */
    controller->integrator = 0;
}

int32_t controller_step(
    PIController *controller,
    int32_t target_setpoint,
    int32_t current_measurement
) {
    /* Computes the current_error. */
    int32_t current_error = target_setpoint - current_measurement;

    /* Computes proportional term and realigns. */
    int64_t proportional_q64 = (int64_t)(controller->proportional_gain) * (int64_t)current_error;
    int32_t proportional_q32 = proportional_q64 >> FRACTIONAL_BIT_WIDTH;

    /* Pre-checks raw output for conditional anti-windup before integrating. */
    int32_t raw_output = proportional_q32 + (controller->integrator);
    if ((raw_output >= (controller->output_min)) && (raw_output <= (controller->output_max))) {
        /* Accumulates integral contribution only while actuator is unsaturated. */
        int32_t integrator_step = ((int64_t)(controller->integral_gain) * (int64_t)current_error) >> FRACTIONAL_BIT_WIDTH;
        controller->integrator += integrator_step;
        controller->integrator = clamp(
            controller->integrator, /* value */
            controller->output_min, /* min */
            controller->output_max /* max */
        );
    }

    /* Sums proportional and integral terms, then satures final actuator command. */
    int32_t output = proportional_q32 + (controller->integrator);
    int32_t clamped_output = clamp(
        output,
        controller->output_min,
        controller->output_max
    );

    return clamped_output;
}