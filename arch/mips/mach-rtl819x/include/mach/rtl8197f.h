/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Realtek RTL8197F SoC register and memory map.
 *
 * Addresses and register facts are taken from the mainline Linux port in
 * arch/mips/boot/dts/realtek/rtl8197f.dtsi and the vendor-derived kernel
 * setup (arch/mips/realtek/setup.c, prom.c and realtek_mem.h).
 */

#ifndef _MACH_RTL8197F_H_
#define _MACH_RTL8197F_H_

/* Physical base addresses */
#define RTL8197F_SYS_BASE		0x18000000
#define RTL8197F_SYS_SIZE		0x1000
#define RTL8197F_INTC_BASE		0x18003000
#define RTL8197F_WDT_BASE		0x18003000
#define RTL8197F_GPIO0_BASE		0x18003500
#define RTL8197F_GPIO1_BASE		0x1800351c
#define RTL8197F_ETH_BASE		0x18010000
#define RTL8197F_DDR_BASE		0x18142000
#define RTL8197F_SPI_BASE		0x18143000
#define RTL8197F_UART0_BASE		0x18147000
#define RTL8197F_PCIE_BASE		0x18b00000
#define RTL8197F_SWITCH_BASE		0x1b800000
#define RTL8197F_SPI_FLASH_BASE		0x10000000

/* KSEG1 aliases used before MMU setup */
#define RTL8197F_SYS_KSEG1		(0xa0000000 + RTL8197F_SYS_BASE)
#define RTL8197F_WDT_KSEG1		(0xa0000000 + RTL8197F_WDT_BASE)
#define RTL8197F_UART0_KSEG1		(0xa0000000 + RTL8197F_UART0_BASE)
#define RTL8197F_SPI_KSEG1		(0xa0000000 + RTL8197F_SPI_BASE)
#define RTL8197F_DDR_KSEG1		(0xa0000000 + RTL8197F_DDR_BASE)
#define RTL8197F_DDR_PHY_KSEG1		0xb8140000UL
#define RTL8197F_FLASH_WIN_KSEG1	0xb0000000

/* System registers (offset from RTL8197F_SYS_BASE) */
#define RTL8197F_SR_ID			0x00
#define RTL8197F_SR_ID_MASK		0xfffff000
#define RTL8197F_SR_ID_8197F		0x8197f000
#define RTL8197F_SR_BOOTSTRAP		0x08
#define RTL8197F_SR_BOND_OPTION		0x0c
#define RTL8197F_SR_CLKMANAGE		0x10
#define RTL8197F_SR_CLKMANAGE2		0x14
/* CLK_MANAGE1 (0x10) bits, from vendor btcode/sys_reg.h */
#define RTL8197F_CLK1_SWITCH_PROTECT	BIT(10)
#define RTL8197F_CLK1_SWCORE		BIT(11)
#define RTL8197F_CLK1_LX1		BIT(12)
#define RTL8197F_CLK1_LX1ARB		BIT(13)
#define RTL8197F_CLK1_LX2		BIT(19)
#define RTL8197F_CLK1_LX2ARB		BIT(20)
/* CLK_MANAGE2 (0x14) bits, from vendor btcode/sys_reg.h */
#define RTL8197F_CLK2_APB_BUS		BIT(4)
#define RTL8197F_CLK2_RT_UART0		BIT(8)
#define RTL8197F_CLK2_SPIFLSHECC	BIT(20)
#define RTL8197F_SR_BS_40MHZ		BIT(24)
#define RTL8197F_SR_PINMUX_800		0x800
#define RTL8197F_SR_PINMUX_804		0x804
#define RTL8197F_SR_PINMUX_808		0x808
#define RTL8197F_SR_PINMUX_834		0x834
#define RTL8197F_SR_PINMUX_844		0x844

/* Watchdog: clearing this register resets the SoC (vendor setup.c) */
#define RTL8197F_WDT_RESET		0x11c

/* SPI flash: 16 MiB part on the TS-7022, mapped linearly at 0x10000000 */
#define RTL8197F_FLASH_SIZE		0x01000000
#define RTL8197F_BOOT_PART_SIZE		0x00030000
#define RTL8197F_KERNEL_OFFSET		0x00030000
#define RTL8197F_ROOTFS_OFFSET		0x00270000

/* New flash layout: SPL at 0x0..0x20000, factory at 0x20000..0x30000. */
#define RTL8197F_UBOOT_FLASH_OFFSET	0x00030000
#define RTL8197F_UBOOT_COPY_SIZE	0x00070000

/* On-chip SRAM used as the early boot stack before DRAM is ready. */
#define RTL8197F_SRAM_STACK		0x9fe03fe0
#define RTL8197F_TIMER_FREQ_HZ		500000000

/* DDR controller offsets used by the RTL8197F DDR2 init sequence. */
#define RTL8197F_DDR_PHY_BASE		0x6200

/* Early init entry points implemented in dram.c. */
void rtl8197f_early_sys_init(void);
void rtl8197f_pre_ddr(void);
int rtl8197f_ddrc_init(void);

#endif /* _MACH_RTL8197F_H_ */
