
#* firmware/asm/crt0.s

#* Program Logic:
# 1) Initialize Stack Pointer (sp): Loads top-of-RAM symbol '_stack_top' (0x0000_4000).
# 2) Zero-Initialize '.bss' Section: Loops through memory from '_bss_start' to '_bss_end', writing zeros to
#   satisfy the C standard for uninitialized global / static variables.
# 3) Transfer Control to C Runtime: Calls 'main()'.
# 4) Safe Dead-End Loop (Spinlock): Catches the CPU if 'main()' ever returns.

.section .text.start
.global _start

_start:
    #? la <rd>, <symbol> (Load Address): Pseudo-instruction that resolves the 32-bit numerical address of a
    #   linker symbol or label and places it into destination register 'rd' (expands to 'auipc' + 'addi').
    # Loads '_stack_top' (0x0000_4000) defined in 'linker.ld' into 'sp' (x2).
    la sp, _stack_top

    # Loads boundary addresses exported by 'linker.ld' into registers 'a0' and 'a1'.
    la a0, _bss_start
    la a1, _bss_end

bss_loop:
    #? bgeu <rs1>, <rs1>, <label> (Branch Greater Than or Equal Unsigned): Compares 'rs1' and 'rs2' as a
    #   unsigned integers. IF 'rs1 >= rs2', jumps to 'label'; otherwise, execution falls through to the
    #   next instruction.
    # IF current pointer 'a0' has reached or exceeded '_bss_end' 'a1', exit loop.
    bgeu a0, a1, bss_done

    # Writes zero ('zero' / 'x0') into the memory word pointed to by 'a0': Memory[a0] = 0.
    sw x0, 0(a0)

    # Advances 'a0' by 4 bytes to point to the next word.
    addi a0, a0, 4

    # Unconditionally loops back to evaluate the boundary condition again.
    j bss_loop

bss_done:
    #? call <symbol> (Call for Subroutine): Pseudo-instruction that jumps to the target function label while
    #   saving the return address of the next instruction into the Return Address register 'ra' (x1) (expands
    #   to 'auipc' + 'jalr').
    # Executes C program entry point 'main()'.
    call main

# Traps the CPU indefinitely if 'main()' ever returns to prevent the Program Counter from wandering into
#   uninitialized memory.
spin:
    j spin