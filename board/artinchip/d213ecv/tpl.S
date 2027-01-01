/* SPDX-License-Identifier: GPL-2.0+ */
/* BootROM supplies boot information and PDAT in a0/a1. */
	.section .text.d213_tpl,"ax"
	.globl d213_tpl_start
	.option push
	.option norelax
d213_tpl_start:
	csrrci t1, mstatus, 8
	lla t0, rom_context
	.set off, 0
	.irp reg,s0,s1,s2,s3,s4,s5,s6,s7,s8,s9,s10,s11,sp,ra,gp,tp,t1
	sd \reg, off(t0)
	.set off, off + 8
	.endr
	csrrw t1, mie, zero
	sd t1, 136(t0)
	lla t1, trap
	csrrw t1, mtvec, t1
	sd t1, 144(t0)
	li t1, 0x400000
	csrrs t1, 0x7c0, t1
	sd t1, 152(t0)
	lla sp, tpl_stack
	lla t0, __bss_start
	lla t1, __bss_end
1:
	bgeu t0, t1, 2f
	sd zero, 0(t0)
	addi t0, t0, 8
	j 1b
2:
	call tpl_main
resume_rom:
	lla t0, rom_context
	ld t1, 152(t0)
	csrw 0x7c0, t1
	ld t1, 144(t0)
	csrw mtvec, t1
	ld t1, 136(t0)
	csrw mie, t1
	.set off, 0
	.irp reg,s0,s1,s2,s3,s4,s5,s6,s7,s8,s9,s10,s11,sp,ra,gp,tp,t1
	ld \reg, off(t0)
	.set off, off + 8
	.endr
	li a0, -1
	csrw mstatus, t1
	ret

	.section .text.d213_trap,"ax"
	.balign 64
trap:
	/* A fault during UART diagnostics must not recurse. */
	lla t0, nested
	csrw mtvec, t0
	lla sp, trap_stack
	csrr a0, mcause
	csrr a1, mepc
	csrr a2, mtval
	call tpl_exception
	.balign 64
nested:
	j resume_rom

/* ROM download uses a private stack and may clobber callee saves. */
	.globl d213_rom_download
d213_rom_download:
	li t0, 0x102f00
	.set slot, 0
	.irp reg,s0,s1,s2,s3,s4,s5,s6,s7,s8,s9,s10,s11,sp,ra,a0,a1,gp,tp
	sd \reg, slot(t0)
	.set slot, slot + 8
	.endr
	mv sp, t0
	li t1, 0x5c08
	jalr t1
	li t0, 0x102f00
	.set slot, 0
	.irp reg,s0,s1,s2,s3,s4,s5,s6,s7,s8,s9,s10,s11,sp,ra,a0,a1,gp,tp
	ld \reg, slot(t0)
	.set slot, slot + 8
	.endr
	ret
	.option pop
