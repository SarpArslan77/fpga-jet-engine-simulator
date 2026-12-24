
/* firmware/c/main.c */

#include "engine.h"
#include "controller.h"
#include "firmware_params.h"

/*
 ? __asm__: Assembly Instruction.
 ? "rdcycle %0": Reads the 32-bit hardware cycle counter into the output operand %0.
 ? "=r"(cycles): Tells GCC to pick any general-purpose register for %0 and store its result into cycles.
*/
static uint32_t read_cycle_counter(void)
{
    uint32_t cycles;
    __asm__ volatile ("rdcycle %0" : "=r"(cycles));

    return cycles;
}

/*
 ? int: Return Type.
 ? void: States that the function takes no arguments.
*/
int main(void)
{
    /* Creates the controller struct. */
    PIController fadec_pi;

    /* Initializes the controller. */
    controller_init(
        &fadec_pi,
        PROPORTIONAL_GAIN,
        INTEGRAL_GAIN,
        MIN_FUEL_FLOW,
        MAX_FUEL_FLOW
    );

    /* Ignites the engine simulator by asserting 'start_engine' (Bit 0). */
    REG_ENGINE_CONTROL = 0x01;

    /* Reads PicoRV32s hardware cycle counter. */
    uint32_t start_cycles = read_cycle_counter();

    /* Runs the closed loop. */
    while (1) {
        /* Checks, IF engine is broken. */
        if (REG_ENGINE_STATUS != 0) {
            REG_ENGINE_FUEL_CMD = 0;
            break;
        }

        /* Reads the current speed. */
        volatile int32_t current_speed = REG_ENGINE_SPEED;

        /* Steps the controller. */
        REG_ENGINE_FUEL_CMD = controller_step(
            &fadec_pi,
            TARGET_SPEED,
            current_speed
        );

        while((read_cycle_counter() - start_cycles) < WAIT_DURATION_CYCLES) {

        }
        start_cycles += WAIT_DURATION_CYCLES;
    }

    return 0;
}