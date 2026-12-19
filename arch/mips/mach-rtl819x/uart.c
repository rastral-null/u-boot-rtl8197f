// SPDX-License-Identifier: GPL-2.0+
/*
 * RTL8197F DesignWare APB UART helpers.
 *
 * Mainline Linux describes UART0 at 0x18147000 as ns16550a with
 * reg-shift = 2, reg-io-width = 4 and a 100 MHz clock.  The vendor
 * prom.c notes that the early TX register is at offset 0x24 on this
 * SoC, but the regular ns16550 driver is used for the main U-Boot
 * console; this file is a placeholder for board-specific early setup.
 */

#include <asm/io.h>
#include <mach/rtl8197f.h>

void rtl8197f_uart_early_init(void)
{
	void __iomem *sys = (void __iomem *)RTL8197F_SYS_KSEG1;

	/*
	 * TODO: configure the UART pin mux here if needed before the
	 * bootcode/boot ROM leaves it enabled.  Pin mux registers live
	 * at 0x18000800..0x18000844 (see vendor setup.c).
	 */
	(void)readl(sys + RTL8197F_SR_ID);
}
