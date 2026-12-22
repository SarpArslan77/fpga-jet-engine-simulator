
/* firmware/c/main.c */

#include "engine.h"

/*
 ? int: Return Type.
 ? void: States that the function takes no arguments.
*/
int main(void)
{
    /*
     ? Writes number '1' directly to memory address 0x40000000.
    */
    /* Ignites the engine simulator by asserting start_engine (Bit 0). */
    REG_ENGINE_CONTROL = 0x01;

    /* Commands operational fuel flow rate (50 kg/h in Q16.16 format). */
    REG_ENGINE_FUEL_CMD = (50 << 16);

    /*
     ? '= READ_ENGINE_SPEED': Read whatever value the engine hardware has written to
        address 0x40000000 and saves it into 'live_speed'.
    */
    /*
     ? (void) live_speed: Casting a variable to '(void)' silences the warning due to compiler
        ('warning: unused variable 'live_speed'').
    */
    /* Samples live rotational speed telemetry. */
    volatile int32_t live_speed = REG_ENGINE_SPEED;
    (void) live_speed;

    /* Idle spinlock: Holds execution while engine hardware advances (Idle Spinlock). */
    while (1) {
    }

    return 0;
}