/**
 * ? OUTPUT_ARCH("arch"): Tells the linker which CPU architecture the
 * ?   binary targets so it validates object files and chooses the right
 * ?   instruction encoding.
 */
OUTPUT_ARCH("riscv")

/**
 * ? ENTRY(symbol): Declares the very first instruction label the CPU
 * ?   will execute upon reset.
 */
ENTRY(_start)

/**
 * ? MEMORY { name (perms) : ORIGIN = addr, LENGTH = size }:
 * ?   Describes the physical hardware memory available on the SoC.
 * ?   - RAM   : Arbitrary name for the unified instruction / data memory block.
 * ?   - (rwx) : Permissions -> Readable (r), Writable (w), Executable (x).
 * ?   - ORIGIN: Starting byte address.
 * ?   - LENGTH: Total capacity (f.e. 16K = 16,384 bytes).
 */
MEMORY
{
    RAM (rwx) : ORIGIN = 0x00000000, LENGTH = 16K
}

/**
 * ? SECTIONS { ... }: Maps logical code / data buckets from compiled
 * ?   '.o' files into physical addresses inside the 'MEMORY' regions.
 */
SECTIONS
{
    /**
     * ? .text: { ... } > RAM:
     * ?   - '.' (Location Counter): Tracks the current byte address and auto-increments.
     * ?   - ALIGN(4): Rounds '.' up to the next 4-byte (32-bit word) boundary.
     * ?   - *(section): Means 'Collect from all input '.o' files'.
     * ?   - '> RAM': Places this entire output section inside 'RAM' region.
     */
    .text :
    {
        . = ALIGN(4);
        *(.text.start)
        *(.text*)
        . = ALIGN(4);
    } > RAM

    /**
     * ? .rodata: Holds immutable constants (f.e., LUTs, 'const' variables...).
     */
    .rodata :
    {
        . = ALIGN(4);
        *(.rodata*)
        . = ALIGN(4);
    } > RAM

    /**
     * ? .data: Holds global / static variables that start with a non-zero value.
     */
    .data :
    {
        . = ALIGN(4);
        *(.data*)
        . = ALIGN(4);
    } > RAM

    /**
     * ? .bss: Holds global / static variables that start at 0.
     * ?   - '_bss_start = .' and '_bss_end = .': Exports boundary addresses
     * ?     as symbols so 'crt0.s' knows which 'RAM' range to wipe to zero on boot.
     * ?   - *(COMMON): Collects uninitialized tentative global symbols from C files.
     */
    .bss :
    {
        . = ALIGN(4);
        _bss_start = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _bss_end = .;
    } > RAM

    /**
     * ? ORIGIN(RAM) + LENGTH(RAM): Computes 0x0000_0000 + 16K = 0x0000_4000.
     * ?   Exports '_stack_top' so 'crt0.s' can initialize the Stack Pointer (sp).
     * ?   Because the RISC-V stack grows downward and decrements before writing,
     * ?   the first 32-bit word pushed lands inside RAM at 0x0000_3FFC.
     */
    _stack_top = ORIGIN(RAM) + LENGTH(RAM);
}