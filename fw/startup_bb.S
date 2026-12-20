
    .section .init,"ax",@progbits
    .global _start
    .option norvc
_start:
    j handle_reset

    .align 6
_trap_vec:
    j _trap_vec

    .option rvc
    .section .text.handle_reset,"ax",@progbits
    .global handle_reset
handle_reset:
    .option push
    .option norelax
    la gp, __global_pointer$
    .option pop
    la sp, _eusrstack

    /* Copy .data from FLASH to RAM */
    la a0, _data_lma
    la a1, _data_vma
    la a2, _edata
    bgeu a1, a2, 2f
1:
    lw t0, 0(a0)
    sw t0, 0(a1)
    addi a0, a0, 4
    addi a1, a1, 4
    bltu a1, a2, 1b
2:
    /* Zero .bss */
    la a0, _sbss
    la a1, _ebss
    bgeu a0, a1, 4f
3:
    sw zero, 0(a0)
    addi a0, a0, 4
    bltu a0, a1, 3b
4:
    /* Enable CH32V307 branch prediction/prefetch, disable IRQs (polled mode), stay in M-mode */
    li t0, 0x1f
    csrw 0xbc0, t0
    csrw 0x804, zero
    la t0, _trap_vec
    csrw mtvec, t0
    li t0, 0x1800
    csrw mstatus, t0

    call main
5:
    j 5b
