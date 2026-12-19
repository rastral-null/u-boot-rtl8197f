// SPDX-License-Identifier: GPL-2.0+
/*
 * TRANSERV TS-7022 board support (Realtek RTL8197F-VG).
 */

#include <config.h>
#include <init.h>
#include <asm/global_data.h>
#include <mach/rtl8197f.h>

DECLARE_GLOBAL_DATA_PTR;

int board_init(void)
{
	/*
	 * U-Boot is loaded into DRAM by the boot ROM or vendor bootcode
	 * on the first bring-up path.  Machine ID and memory size are
	 * filled in by the generic MIPS init code.
	 */
	gd->bd->bi_boot_params = CFG_SYS_SDRAM_BASE;

	return 0;
}

int board_early_init_f(void)
{
	return 0;
}
