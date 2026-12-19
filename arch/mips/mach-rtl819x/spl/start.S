/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * RTL8197F SPL entry.
 *
 * The CPU reset vector is 0xbfc00000 (KSEG1).  The SPI NOR boot image is
 * also visible there on the cold-boot path; some boot ROM versions load
 * the same image at 0x80000000 (KSEG0) instead.  Keep the entry code
 * position independent, copy the whole SPL image to the on-chip SRAM at
 * 0x9fe00000 before touching any SoC peripheral (Sheipa SPI, DDR2), and
 * continue execution from SRAM where the rest of the image is linked.
 */

#include <config.h>
#include <asm/asm.h>
#include <asm/regdef.h>
#include <asm/mipsregs.h>

	.set noreorder

	.section .text.start, "ax", @progbits
	.globl _start
	.ent _start
_start:
	/* t0 = address where this first instruction is actually running. */
	bal	1f
	 nop
1:
	addiu	t0, ra, -8

	/* Already executing at the linked SRAM address: skip the copy. */
	li	t1, 0x9fe00000
	beq	t0, t1, 2f
	 nop

	/* Make KSEG0/KSEG1 accesses uncached before copying/executing. */
	mfc0	t2, CP0_CONFIG
	li	t3, ~CONF_CM_CMASK
	and	t2, t2, t3
	ori	t2, t2, CONF_CM_UNCACHED
	mtc0	t2, CP0_CONFIG
	ehb

	/*
	 * Copy the loaded image from its current entry address (XIP flash
	 * at 0xbfc00000 or ROM-loaded copy at 0x80000000) to SRAM.  The
	 * source is exactly the current PC because _start is at offset 0.
	 */
	move	t4, t0
	li	t5, 0x9fe00000
	li	t6, __image_copy_len
3:
	lw	t7, 0(t4)
	sw	t7, 0(t5)
	subu	t6, t6, 4
	addiu	t4, t4, 4
	addiu	t5, t5, 4
	bgtz	t6, 3b
	 nop
	sync

	/* Jump to the SRAM copy; it will take the skip-copy path above. */
	li	t1, 0x9fe00000
	jr	t1
	 nop

2:
	mtc0	zero, CP0_COUNT

	mfc0	t0, CP0_STATUS
	li	t1, (ST0_IMPL | ST0_BEV | ST0_ERL)
	and	t0, t0, t1
	or	t0, t0, ST0_CU0
	mtc0	t0, CP0_STATUS
	ehb

	mtc0	zero, CP0_WATCHLO
	mtc0	zero, CP0_WATCHHI
	mtc0	zero, CP0_CAUSE
	mtc0	zero, CP0_COMPARE

	/* Keep KSEG0/1 accesses uncached while running early code. */
	mfc0	t0, CP0_CONFIG
	li	t1, ~CONF_CM_CMASK
	and	t0, t0, t1
	ori	t0, t0, CONF_CM_UNCACHED
	mtc0	t0, CP0_CONFIG
	ehb

	/* Stack in on-chip SRAM, safely aligned below its top. */
	li	sp, 0x9fe03fe0
	li	t0, -16
	and	sp, sp, t0

	/* Clear the small BSS area (also in SRAM). */
	la	t0, __bss_start
	la	t1, __bss_end
4:
	sltu	t2, t0, t1
	beqz	t2, 5f
	 nop
	sw	zero, 0(t0)
	b	4b
	 addiu	t0, t0, 4

5:
	jal	spl_main
	 nop

6:
	b	6b
	 nop
	.end _start
