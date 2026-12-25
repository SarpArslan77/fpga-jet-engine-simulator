
#* firmware/asm/smoke_test.s

#* Program Logic:
# 1) Establish a Base Address Pointer: Loads peripheral base 0x4000_0000 into t0.
# 2) Command Engine Start (Ignition): Writes 0x0000_0001 to ADDR_CONTROL (0x00).
# 3) Command Fuel Flow: Writes 50 kg/h in Q16.16 to ADDR_FUEL_FLOW (0x08).
# 4) Sample Telemetry: Reads live telemetries from addresses.
# 5) Safe Dead-End Loop (Spinlock): Traps the CPU in an infinite loop.

#? .section: Assembler Directive, tells the assembler: 'Put all following instructions or data'
#   into a specific labeled bucket (section) inside the compiler '.o' object file.
#? .text: Section name for executable code.
#? .global: Symbol visibility directive, exports a label into object files global symbol table,
#   making it visible to other files and to the linker.
#? '_start': Label representing a memory address, marks the location of the very first machine
#   instruction that the CPU should execute when it powers on.
.section .text
.global _start

_start:
    #? lui <rd> <imm20> (Load Upper Immediate): Loads a 20-bit
    #   unsigned immediate into bits [31:12] of destination register
    # and clears the lower 12 bits to zero.
    lui t0, 0x40000

    #? addi <rd>, <rs1>, imm12 (Add Immediate): Adds a 12-bit signed
    #   immediate to register 'rs1' and stores the result into 'rd'.
    addi t1, x0, 1 # Functions as a pseudo-load immediate instruction rd = 0 + imm.

    #? sw rs2, offset12(rs1) (Store Word): Writes a 32-bit word from
    #   register 'rs2' into memory at the effective byte address calculated
    #   by: Address = rs1 + sign_extended(offset12).
    sw t1, 0(t0)

    lui t2, 0x00320

    sw t2, 8(t0)

    #? lw rd, offset12(rs1) (Load Word): Reads a 32-bit word from the
    #   calculated effective address (Address = rs1 + sign_extended(offset12))
    #   and writes it into register 'rd'.
    lw t2, 12(t0)

#? j label (Jump): Pseudo-instruction for 'jal x0, label'. Unconditionally
#   updates the Program Counter (PC) to the target label without
#   saving a return address.
spin:
    j spin # Spins indefinitely to prevent executing past valid instructions.
