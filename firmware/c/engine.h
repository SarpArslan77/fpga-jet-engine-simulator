
/* firmware/c/engine.h */

/*
 ? #ifndef <CONST>: IF, 'CONST' is not defined, proceed.
 ? #define <CONST>: Defines the 'CONST'.
 ? #endif: Ends the conditional check.
*/
#ifndef ENGINE_H
#define ENGINE_H

/*
 ? stdint.h: Gives standardized integer types.
*/
#include <stdint.h>

/*
 ? ...UL: Unsigned Long.
*/
/* ------- Peripheral Memory Map Base. ------- */
/* Target address prefix '4'h4' defined in 'axi4_lite_interconnect.v'. */
#define ENGINE_BASE_ADDR 0x40000000UL


/*
 ? volatile: Tells the compiler to not optimize this, leave it as it is.
 ? uint32_t*: Type Cast, tells compiler, to treat this number as an address in memory that
    holds this '32-bit unsigned integer'.
 ? '*': Turns a type into pointer (address pointing to a location in memory).
 ? '*(...)': Dereference Operator, accesses the actual data sitting at that address.
*/
/* ------- Engine Control & Status Registers. ------- */
/* Control Register (0x00): Bit 0 = 'start_engine', Bit 1 = 'restart_engine'. */
#define REG_ENGINE_CONTROL (*(volatile uint32_t*)(ENGINE_BASE_ADDR + 0x00))

/* Status Register (0x04): Read-only, Bit 0 = 'is_engine_broken'. */
#define REG_ENGINE_STATUS (*(volatile uint32_t*)(ENGINE_BASE_ADDR + 0x04))

/* Commanded Fuel Flow Register (0x08): Q16.16 fixed-point format [kg/h]. */
#define REG_ENGINE_FUEL_CMD (*(volatile int32_t*)(ENGINE_BASE_ADDR + 0x08))

/* ------- Telemetry Readout Registers (Read-Only, Q16.16). ------- */
/* Spool Rotational Speed (0x0C): Normalized [%]. */
#define REG_ENGINE_SPEED (*(volatile int32_t*)(ENGINE_BASE_ADDR + 0x0C))

/* Compressor Outlet Pressure (0x10): [kPa]. */
#define REG_ENGINE_PRESSURE (*(volatile int32_t*)(ENGINE_BASE_ADDR + 0x10))

/* Exhaust Gas Temperature (0x14): [*C]. */
#define REG_ENGINE_TEMPERATURE (*(volatile int32_t*)(ENGINE_BASE_ADDR + 0x14))

/* ------- Fault-Injection Register ------- */
/* Fault Injection (0x18): Bit 0 = 'compressor_stall', Bit 1 = 'sensor_corruption'. */
#define REG_ENGINE_FAULT_INJ (*(volatile uint32_t*)(ENGINE_BASE_ADDR + 0x18))

#endif /* ENGINE_H */