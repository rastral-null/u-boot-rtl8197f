// SPDX-License-Identifier: GPL-2.0+
/*
 * Realtek RTL8197F CPU and board support.
 *
 * The SoC is a little-endian MIPS 24Kc (24KEc compatible in mainline
 * Linux) running at 999 MHz with a CP0 counter at half the core clock
 * (500 MHz).  The boot ROM / vendor bootcode has already initialised
 * DRAM when this U-Boot image starts from DRAM, so DRAM init here is
 * only a size probe.
 */

#include <cpu_func.h>
#include <init.h>
#include <asm/addrspace.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/types.h>
#include <linux/bitops.h>
#include <linux/sizes.h>
#include <mach/rtl8197f.h>

DECLARE_GLOBAL_DATA_PTR;

int dram_init(void)
{
	gd->ram_size = get_ram_size((void *)KSEG1, CONFIG_MAX_MEM_SIZE << 20);

	return 0;
}

int print_cpuinfo(void)
{
	void __iomem *sys = (void __iomem *)RTL8197F_SYS_KSEG1;
	u32 id = readl(sys + RTL8197F_SR_ID);
	u32 boot = readl(sys + RTL8197F_SR_BOOTSTRAP);
	u32 clk = readl(sys + RTL8197F_SR_CLKMANAGE);

	printf("CPU:   Realtek RTL8197F (ID %08x, bootstrap %08x, clk %08x)\n",
	       id, boot, clk);

	return 0;
}

void _machine_restart(void)
{
	void __iomem *wdt = (void __iomem *)RTL8197F_WDT_KSEG1;

	/* The RTL8197F resets when the watchdog timer register is cleared. */
	writel(0, wdt + RTL8197F_WDT_RESET);

	for (;;)
		;
}
