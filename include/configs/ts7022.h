/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * TRANSERV TS-7022 (Realtek RTL8197F-VG) U-Boot configuration.
 */

#ifndef __CONFIG_TS7022_H
#define __CONFIG_TS7022_H

#define CFG_SYS_SDRAM_BASE		0x80000000
#define CFG_SYS_INIT_SP_OFFSET		0x7f00000

/* UART0 is a DesignWare/16550-compatible port at 0x18147000, 100 MHz. */
#define CFG_SYS_NS16550_CLK		100000000

#define CFG_SYS_BAUDRATE_TABLE		{ 9600, 19200, 38400, 57600, 115200, \
					  230400, 460800, 921600 }

/*
 * The SPL loads the main U-Boot FIT image from the flash u-boot partition
 * at offset 0x30000 into CONFIG_TEXT_BASE.
 */
#define CFG_SYS_UBOOT_BASE		0

#endif /* __CONFIG_TS7022_H */
