/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Runs in place of the stock LK's jump to the kernel (see lkdump in
 * display.c), copied to LKHOOK_ADDR: stores the kernel arguments and the
 * display registers LK leaves (regions listed in lkhook_table as
 * address, byte count; 0 ends) at LKDUMP_ADDR, cleans them to memory and
 * resets through the watchdog, so U-Boot finds them on the next start.
 * Position independent: literals are PC-relative.
 */

	.section .rodata.lkhook, "a"
	.arm
	.balign 4
	.global lkhook_start
	.global lkhook_table
	.global lkhook_end
lkhook_start:
	ldr	r4, 1f			@ dump address
	ldr	r5, 2f			@ magic
	str	r5, [r4], #4
	str	r1, [r4], #4		@ machine type
	str	r2, [r4], #4		@ tags
	str	sp, [r4], #4
	mov	r7, r2			@ the tag list, 4 KiB
	mov	r8, #4096
0:	ldr	r9, [r7], #4
	str	r9, [r4], #4
	subs	r8, r8, #4
	bne	0b
	adr	r6, lkhook_table
3:	ldr	r7, [r6], #4
	cmp	r7, #0
	beq	5f
	ldr	r8, [r6], #4
4:	ldr	r9, [r7], #4
	str	r9, [r4], #4
	subs	r8, r8, #4
	bne	4b
	b	3b
5:	ldr	r6, 10f			@ PMIC regs 0..0x7fe, one word each
	mov	r7, #0			@ (0xdead on a wrapper timeout)
11:	ldr	r9, [r6, #4]		@ WACS2_RDATA
	ubfx	r9, r9, #16, #3
	cmp	r9, #6			@ waiting for VLDCLR: clear it
	moveq	r9, #1
	streq	r9, [r6, #8]
	mov	r11, #0x100000
12:	subs	r11, r11, #1
	beq	14f
	ldr	r9, [r6, #4]
	ubfx	r9, r9, #16, #3
	cmp	r9, #0			@ idle
	bne	12b
	lsr	r9, r7, #1
	lsl	r9, r9, #16
	str	r9, [r6]		@ WACS2_CMD: read
	mov	r11, #0x100000
13:	subs	r11, r11, #1
	beq	14f
	ldr	r9, [r6, #4]
	ubfx	r10, r9, #16, #3
	cmp	r10, #6
	bne	13b
	uxth	r9, r9
	mov	r10, #1
	str	r10, [r6, #8]		@ VLDCLR
	b	15f
14:	ldr	r9, 16f
15:	str	r9, [r4], #4
	add	r7, r7, #2
	cmp	r7, #0x800
	blo	11b
	ldr	r7, 1f			@ clean + invalidate to PoC
6:	mcr	p15, 0, r7, c7, c14, 1
	add	r7, r7, #32
	cmp	r7, r4
	blo	6b
	dsb
	ldr	r7, 7f			@ TOPRGU software reset
	ldr	r8, 8f
	str	r8, [r7]
9:	b	9b
1:	.word	0x8e000000
2:	.word	0x4c4b4455
7:	.word	0x10007014
8:	.word	0x1209
10:	.word	0x1000d09c		@ PWRAP_WACS2_CMD
16:	.word	0xdead
lkhook_table:
	.space	8 * 24 + 4
lkhook_end:
