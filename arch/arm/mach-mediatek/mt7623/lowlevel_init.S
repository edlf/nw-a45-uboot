/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2018 MediaTek Inc.
 */

#include <linux/linkage.h>

.extern	preloader_param
.extern	boot_cpu_regs

ENTRY(save_boot_params)
	ldr	r6, =preloader_param
	str	r4, [r6]
	/* CPU state as the previous stage left it: SCTLR, ACTLR, NSACR, CPSR */
	ldr	r6, =boot_cpu_regs
	mrc	p15, 0, r5, c1, c0, 0
	str	r5, [r6]
	mrc	p15, 0, r5, c1, c0, 1
	str	r5, [r6, #4]
	mrc	p15, 0, r5, c1, c1, 2
	str	r5, [r6, #8]
	mrs	r5, cpsr
	str	r5, [r6, #12]
	b	save_boot_params_ret
ENDPROC(save_boot_params)

ENTRY(lowlevel_init)
	/* enable SMP bit */
	mrc	p15, 0, r0, c1, c0, 1
	orr	r0, r0, #0x40
	mcr	p15, 0, r0, c1, c0, 1
	mov	pc, lr
ENDPROC(lowlevel_init)
