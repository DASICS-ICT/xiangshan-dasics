/* Nanhu V3 SimTop self-test. Link at 0x80000000, run in M-mode.
 * A zero trap code means all cases passed. Other codes identify the case.
 * riscv64-linux-gnu-gcc -nostdlib -static -fno-pic -march=rv64imafdc_zicsr_zifencei_zicboz \
 *   -Wl,--build-id=none,-Ttext=0x80000000,--no-relax -o bounds.elf dasics-bounds.S
 * riscv64-linux-gnu-objcopy -O binary bounds.elf bounds.bin
 */
    .option norvc
    .option norelax
    .text
    .globl _start

    .equ CFG, 0xbc0
    .equ DLO, 0x890
    .equ DHI, 0x891
    .equ JLO, 0x8c0
    .equ JHI, 0x8c1
    .equ WHY, 0x8b3

    // Each allowed data operation reaches an EBREAK. A rejected operation
    // traps at its own PC. A permitted jump traps at the destination.
    .macro run id, op, offset, reason=0
    li s0, \id
    li s1, \reason
    la s2, \op
    csrw mepc, s2
    csrw WHY, zero
    addi a0, s4, \offset
    la a3, targets
    addi a3, a3, \offset
    li a1, 0x55
    li a2, -1
    .if \reason == 0
      .ifc \op,branch
        mv s2, a3
      .else
        addi s2, s2, 4
      .endif
    .endif
    la s3, 991f
    li t0, 0x1800
    csrc mstatus, t0
    slli t0, s5, 11
    csrs mstatus, t0
    fence.i
    mret
991:
    .endm

_start:
    csrw mie, zero
    csrw medeleg, zero
    csrw mideleg, zero
    csrw satp, zero
    la t0, trap
    csrw mtvec, t0
    li t0, -1
    csrw pmpaddr0, t0
    li t0, 0x1f
    csrw pmpcfg0, t0
    li s0, 1
    la t0, _start
    csrw 0xbc2, t0
    csrw 0x9e2, t0
    la t0, untrusted
    csrw 0xbc3, t0
    addi t0, t0, -8
    csrw 0x9e3, t0
    li t0, 3
    csrw CFG, t0

    // The jump endpoints are rounded down to 2 and 6, respectively.
    la t0, targets
    addi t1, t0, 3
    csrw JLO, t1
    addi t1, t0, 7
    csrw JHI, t1
    csrr t1, JLO
    addi t2, t0, 2
    bne t1, t2, fail
    csrr t1, JHI
    addi t2, t0, 6
    bne t1, t2, fail
    li t0, 1
    csrw 0x8c8, t0

    la s4, line
    li s5, 1
again:
    // One S-mode pass and one U-mode pass.
    li s0, 2
    li t0, 11
    csrw 0x880, t0
    addi t0, s4, 3
    csrw DLO, t0
    addi t1, s4, 11
    csrw DHI, t1
    csrr t2, DLO
    bne t2, t0, fail
    csrr t2, DHI
    bne t2, t1, fail
    li s6, 0x1122334455667788
    sd s6, 0(s4)
    sd s6, 8(s4)
    sd s6, 56(s4)
    fence rw,rw

    run 3, read_byte, 2, 2
    run 4, read_byte, 3
    li t0, 0x55
    bne a2, t0, fail
    run 5, read_byte, 10
    li t0, 0x66
    bne a2, t0, fail
    run 6, read_byte, 11, 2
    run 7, read_word, 8, 2
    run 8, write_word, 8, 3
    run 9, add_word, 8, 3
    run 10, write_byte, 2, 3
    ld t0, 0(s4)
    bne t0, s6, fail
    ld t0, 8(s4)
    bne t0, s6, fail
    run 11, write_byte, 10
    li t0, 0x1122334455557788
    ld t1, 8(s4)
    bne t0, t1, fail
    run 12, add_word, 4
    li t0, 0x11223344
    bne a2, t0, fail
    li t0, 0x1122339955667788
    ld t1, 0(s4)
    bne t0, t1, fail

    // Grant all but the first byte of a line.
    addi t0, s4, 1
    csrw DLO, t0
    addi t0, s4, 64
    csrw DHI, t0
    run 13, zero_line, 63, 3
    ld t0, 56(s4)
    bne t0, s6, fail
    csrw DLO, s4
    run 14, zero_line, 63
    ld t0, 0(s4)
    ld t1, 56(s4)
    or t0,t0,t1
    bnez t0, fail

    run 15, branch, 0, 4
    run 16, branch, 2
    run 17, branch, 4
    run 18, branch, 6, 4
    beqz s5, success
    li s5, 0
    j again

trap:
    csrr t0, mepc
    bne t0, s2, fail
    csrr t0, mcause
    beqz s1, breakpoint
    addi t1, s5, 24
    bne t0, t1, fail
    csrr t0, WHY
    bne t0, s1, fail
    csrr t0, mtval
    li t1, 4
    beq s1, t1, jump_fault
    bne t0, a0, fail
    j resume
jump_fault:
    bne t0, a3, fail
    j resume
breakpoint:
    li t1, 3
    bne t0, t1, fail
resume:
    csrw mepc, s3
    li t0, 0x1800
    csrs mstatus, t0
    mret
fail:
    mv a0, s0
    j report
success:
    li a0, 0
report:
    .word 0x0005006b
    .balign 8
untrusted:
read_byte: lbu a2,0(a0)
    ebreak
read_word: lwu a2,0(a0)
    ebreak
write_word: sw a1,0(a0)
    ebreak
write_byte: sb a1,0(a0)
    ebreak
add_word: amoadd.w a2,a1,(a0)
    ebreak
zero_line: cbo.zero 0(a0)
    ebreak
branch: jr a3
    .balign 8
targets:
    .rept 4
    .2byte 0x9002 // C.EBREAK
    .endr
    .data
    .balign 64
line: .zero 64
