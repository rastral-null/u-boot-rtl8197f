// SPDX-License-Identifier: GPL-2.0+
/*
 * Realtek RTL8197F DDR2-533 (128 MiB) and early clock/reset setup.
 *
 * Sequence derived from the TS-7022 stock bootcode (flash 0x0..0x14000)
 * and documented in research/SPL-DDR-PLL.md.  The boot ROM / straps
 * establish the base CPU clock; this code programs the clock/reset gates,
 * OTP trims, DDR2 PHY and controller for one fixed board configuration
 * (RTL8197F-VG + 128 MiB DDR2-533, bootstrap 0x41258ae0, bond 0xb).
 */

#include <asm/io.h>
#include <linux/delay.h>
#include <mach/rtl8197f.h>

static inline u32 rtl8197f_sys_rd(u32 off)
{
	return readl((void __iomem *)(RTL8197F_SYS_KSEG1 + off));
}

static inline void rtl8197f_sys_wr(u32 off, u32 val)
{
	writel(val, (void __iomem *)(RTL8197F_SYS_KSEG1 + off));
}

static inline u32 rtl8197f_ddr_rd(u32 off)
{
	return readl((void __iomem *)(RTL8197F_DDR_KSEG1 + off));
}

static inline void rtl8197f_ddr_wr(u32 off, u32 val)
{
	writel(val, (void __iomem *)(RTL8197F_DDR_KSEG1 + off));
}

static inline u32 rtl8197f_phy_rd(u32 off)
{
	return readl((void __iomem *)(RTL8197F_DDR_PHY_KSEG1 + off));
}

static inline void rtl8197f_phy_wr(u32 off, u32 val)
{
	writel(val, (void __iomem *)(RTL8197F_DDR_PHY_KSEG1 + off));
}

static inline u32 rtl8197f_count(void)
{
	u32 val;

	__asm__ __volatile__("mfc0 %0, $9" : "=r"(val));
	return val;
}

/* CP0 Count runs at half the CPU clock (500 MHz on RTL8197F). */
static void rtl8197f_delay_us(u32 us)
{
	u32 start = rtl8197f_count();
	u32 ticks = us * (RTL8197F_TIMER_FREQ_HZ / 1000000);

	while ((u32)(rtl8197f_count() - start) < ticks)
		;
}

static u8 rtl8197f_otp_byte(u32 idx)
{
	u32 word;

	word = readl((void __iomem *)(RTL8197F_SYS_KSEG1 + 0x780 +
				      (idx & ~3U)));
	return (word >> (8 * (idx & 3))) & 0xff;
}

void rtl8197f_early_sys_init(void)
{
	u32 val;

	/*
	 * Bring up every bus/peripheral clock needed by SPL and main U-Boot
	 * from the reset state instead of relying on the Boot ROM.
	 *
	 * CLK_MANAGE1: LX1/LX1ARB (bits 12/13), LX2/LX2ARB (bits 19/20),
	 * switch core (bit 11) and switch reset protection (bit 10).
	 * CLK_MANAGE2: APB bus (bit 4, clocks Sheipa SPI/UART/timers),
	 * UART0 (bit 8) and the SPI flash ECC block (bit 20).
	 */
	val = rtl8197f_sys_rd(0x10);
	val |= RTL8197F_CLK1_SWITCH_PROTECT | RTL8197F_CLK1_SWCORE |
	       RTL8197F_CLK1_LX1 | RTL8197F_CLK1_LX1ARB |
	       RTL8197F_CLK1_LX2 | RTL8197F_CLK1_LX2ARB;
	rtl8197f_sys_wr(0x10, val);

	val = rtl8197f_sys_rd(0x14);
	val |= RTL8197F_CLK2_APB_BUS | RTL8197F_CLK2_RT_UART0 |
	       RTL8197F_CLK2_SPIFLSHECC;
	rtl8197f_sys_wr(0x14, val);

	/*
	 * UART0 and Sheipa SPI NOR use the dedicated reset-default pads; they
	 * have no function-select field in PIN_MUX_SEL0..18.  Clear the
	 * alternate-function fields of SEL0..2 back to the hardware default
	 * (the same values left by the Boot ROM) so the console/SPI pins do
	 * not depend on any previous boot stage.  Board-specific switch/LED
	 * muxing is done later by main U-Boot.
	 */
	rtl8197f_sys_wr(RTL8197F_SR_PINMUX_800, 0);
	rtl8197f_sys_wr(RTL8197F_SR_PINMUX_804, 0);
	rtl8197f_sys_wr(RTL8197F_SR_PINMUX_808, 0);
}

void rtl8197f_pre_ddr(void)
{
	u32 val;

	rtl8197f_sys_wr(0x260, rtl8197f_sys_rd(0x260) & 0x7fffffff);
	rtl8197f_sys_wr(0x264, rtl8197f_sys_rd(0x264) & ~0x3);
	rtl8197f_sys_wr(0x2c8, (rtl8197f_sys_rd(0x2c8) & ~0x3) | 0x2);
	rtl8197f_sys_wr(0x311c, 0xa5600000);
	rtl8197f_sys_wr(0x80c, rtl8197f_sys_rd(0x80c) | 0xc0000000);
	rtl8197f_sys_wr(0x351c, rtl8197f_sys_rd(0x351c) & ~0x40);
	rtl8197f_sys_wr(0x3524, rtl8197f_sys_rd(0x3524) | 0x40);
	rtl8197f_sys_wr(0x3528, rtl8197f_sys_rd(0x3528) & ~0x40);

	/* Timer/watchdog block. */
	rtl8197f_sys_wr(0x3114, 0x30000000);
	rtl8197f_sys_wr(0x3110, 0x00000000);
	rtl8197f_sys_wr(0x3118, 0x00c80000);
	rtl8197f_sys_wr(0x3100, 0xfffffff0);
	rtl8197f_sys_wr(0x3110, 0xc0000000);

	/* Factory OTP trims, when programmed. */
	if (rtl8197f_otp_byte(127) & 0x02) {
		val = rtl8197f_sys_rd(0x260) & ~0x0f;
		val |= rtl8197f_otp_byte(126) & 0x0f;
		rtl8197f_sys_wr(0x260, val);
	}
	if (rtl8197f_otp_byte(125) & 0x08) {
		val = rtl8197f_sys_rd(0x280) & ~0x38;
		val |= (rtl8197f_otp_byte(125) & 0x07) << 3;
		rtl8197f_sys_wr(0x280, val);
	}

	/* Bond 0xb on TS-7022: 128 MiB. */
	rtl8197f_sys_wr(0xf00, 128);
}

int rtl8197f_ddrc_init(void)
{
	int i;

	rtl8197f_sys_wr(0x2b4, rtl8197f_sys_rd(0x2b4) & 0xfffffff2);
	rtl8197f_sys_wr(0x2b8, rtl8197f_sys_rd(0x2b8) & 0xfff2ffff);

	/* System/DDR bring-up from the stock 0x80003324 routine. */
	rtl8197f_sys_wr(0x2b0, 0x00000000);
	rtl8197f_delay_us(1000);
	rtl8197f_sys_wr(0x280, rtl8197f_sys_rd(0x280) | 0x00000001);
	rtl8197f_delay_us(150);
	rtl8197f_sys_wr(0x280, rtl8197f_sys_rd(0x280) | 0x00000002);

	rtl8197f_sys_wr(0x2ec, rtl8197f_sys_rd(0x2ec) | 0x00000002);
	rtl8197f_sys_wr(0x2ec, rtl8197f_sys_rd(0x2ec) | 0x00000001);
	rtl8197f_sys_wr(0x24, rtl8197f_sys_rd(0x24) | 0x80000000);
	rtl8197f_sys_wr(0x24, rtl8197f_sys_rd(0x24) | 0x00800000);
	rtl8197f_sys_wr(0x2b8, rtl8197f_sys_rd(0x2b8) | 0x0000001f);

	/* DDR2-533 (period 1876 ps) clock mode registers. */
	rtl8197f_sys_wr(0x2dc, 0x14cc0017);
	rtl8197f_sys_wr(0x2c8, 0x20a39032);
	rtl8197f_sys_wr(0x2cc, 0x00000121);

	rtl8197f_sys_wr(0x2b4, rtl8197f_sys_rd(0x2b4) | 0x00020000);
	rtl8197f_sys_wr(0x2bc, (rtl8197f_sys_rd(0x2bc) & 0xffffc0ff) |
			0x00000100);
	rtl8197f_sys_wr(0x2c0, 0x00000000);
	rtl8197f_delay_us(50);
	rtl8197f_sys_wr(0x2ec, rtl8197f_sys_rd(0x2ec) | 0x00000004);

	for (i = 0; i < 100001; i++) {
		if (rtl8197f_sys_rd(0x2ec) & 0x00010000)
			break;
	}
	rtl8197f_delay_us(10000);
	rtl8197f_sys_wr(0x2b4, rtl8197f_sys_rd(0x2b4) | 0x0000000f);
	rtl8197f_sys_wr(0x2b8, rtl8197f_sys_rd(0x2b8) | 0x000f0000);

	/* DDR2 PHY/controller block (stock 0x80003794). */
	rtl8197f_phy_wr(0x62d0, 0x00000008);
	rtl8197f_phy_wr(0x625c, rtl8197f_phy_rd(0x625c) & ~0x00000010);
	rtl8197f_phy_wr(0x6260, rtl8197f_phy_rd(0x6260) & ~0x00000010);
	rtl8197f_phy_wr(0x63a0, 0x10000000);
	rtl8197f_phy_wr(0x6228, rtl8197f_phy_rd(0x6228) | 0x00000003);
	rtl8197f_phy_wr(0x63a0, rtl8197f_phy_rd(0x63a0) & 0xfcffffff);
	rtl8197f_phy_wr(0x6224, 0x00000000);

	rtl8197f_phy_wr(0x6200, 0x44444444);
	rtl8197f_phy_wr(0x6204, 0x44444444);
	rtl8197f_phy_wr(0x6208, (rtl8197f_phy_rd(0x6208) & 0xfffff000) |
			0x00000444);
	rtl8197f_phy_wr(0x620c, (rtl8197f_phy_rd(0x620c) & 0xff000000) |
			0x00444444);
	rtl8197f_phy_wr(0x6230, 0x66666666);
	rtl8197f_phy_wr(0x6234, 0x66666666);
	rtl8197f_phy_wr(0x6240, (rtl8197f_phy_rd(0x6240) & 0xffff0000) |
			0x00005444);

	rtl8197f_phy_wr(0x631c, rtl8197f_phy_rd(0x631c) | 0x00000003);
	rtl8197f_phy_wr(0x6244, (rtl8197f_phy_rd(0x6244) & ~0x1f) | 0x0e);
	rtl8197f_phy_wr(0x6248, (rtl8197f_phy_rd(0x6248) & ~0x1f) | 0x0e);
	rtl8197f_phy_wr(0x6254, (rtl8197f_phy_rd(0x6254) & ~0x1f) | 0x0a);

	rtl8197f_phy_wr(0x628c, 0x12111211);
	rtl8197f_phy_wr(0x6290, 0x11121111);
	rtl8197f_phy_wr(0x629c, 0x12111111);
	rtl8197f_phy_wr(0x62a0, 0x12111111);
	rtl8197f_phy_wr(0x62ac, 0x12121312);
	rtl8197f_phy_wr(0x62b0, 0x11121112);
	rtl8197f_phy_wr(0x62bc, 0x12121212);
	rtl8197f_phy_wr(0x62c0, 0x12121211);
	rtl8197f_phy_wr(0x626c, 0x33333333);
	rtl8197f_phy_wr(0x6270, 0x33333333);
	rtl8197f_phy_wr(0x627c, 0x33333333);
	rtl8197f_phy_wr(0x6280, 0x33333333);
	rtl8197f_phy_wr(0x6268, 0x11117777);
	rtl8197f_phy_wr(0x631c, rtl8197f_phy_rd(0x631c) | 0x0000000c);

	/* DDR2 timing registers (stock 0x8000406c). */
	rtl8197f_ddr_wr(0x00c, 0x00000500);
	rtl8197f_ddr_wr(0x224, 0x00000013);
	rtl8197f_ddr_wr(0x004, 0x00000122);
	rtl8197f_ddr_wr(0x008, 0x00307018);
	rtl8197f_ddr_wr(0x03c, 0x00000000);
	rtl8197f_ddr_wr(0x038, 0x00000040);
	rtl8197f_ddr_wr(0x034, 0x00000272);
	rtl8197f_ddr_wr(0x030, 0x000000e6);
	rtl8197f_ddr_wr(0x010, 0x092366af);
	rtl8197f_ddr_wr(0x014, 0x0088af88);
	rtl8197f_ddr_wr(0x018, 0x1b4addf7);
	rtl8197f_ddr_wr(0x01c, 0x00000032);

	/* Start the DDR controller and wait for self-initialization. */
	rtl8197f_ddr_wr(0x00c, 0x00000700);
	rtl8197f_ddr_wr(0x000, 0x00000000);
	rtl8197f_ddr_wr(0x000, 0x00000001);
	for (i = 0; i < 1000; i++) {
		if (rtl8197f_ddr_rd(0x000) & 0x1)
			break;
		rtl8197f_delay_us(10);
	}
	if (!(rtl8197f_ddr_rd(0x000) & 0x1))
		return -1;

	rtl8197f_ddr_wr(0x02c, 0x00000007);
	rtl8197f_ddr_wr(0x000, 0x00000008);
	rtl8197f_ddr_wr(0x00c, 0x00000600);

	/* Fixed 128 MiB geometry and refresh (skip pattern tests). */
	rtl8197f_ddr_wr(0x224, 0x00000023);
	rtl8197f_ddr_wr(0x010, 0x09236644);

	/* Final DDR2 PHY tweaks (stock 0x80002278). */
	rtl8197f_phy_wr(0x6258, (rtl8197f_phy_rd(0x6258) & 0xffcf8000) |
			0x000003fc);
	rtl8197f_phy_wr(0x625c, (rtl8197f_phy_rd(0x625c) & 0xfff0fff0) |
			0x00060009);
	rtl8197f_phy_wr(0x6260, (rtl8197f_phy_rd(0x6260) & 0xfff0fff0) |
			0x00060009);
	rtl8197f_phy_wr(0x6218, rtl8197f_phy_rd(0x6218) | 0x0000000f);
	rtl8197f_phy_wr(0x621c, rtl8197f_phy_rd(0x621c) | 0x0000000f);
	rtl8197f_phy_wr(0x6264, (rtl8197f_phy_rd(0x6264) & ~0xff) | 0x000000ff);
	rtl8197f_phy_wr(0x6210, (rtl8197f_phy_rd(0x6210) & ~0x0f) | 0x0000000f);
	rtl8197f_phy_wr(0x6214, rtl8197f_phy_rd(0x6214) & ~0x0f);
	rtl8197f_phy_wr(0x6218, (rtl8197f_phy_rd(0x6218) & 0xfffff00f) |
			0x00000f00);
	rtl8197f_phy_wr(0x621c, (rtl8197f_phy_rd(0x621c) & 0xfffff00f) |
			0x00000f00);
	rtl8197f_phy_wr(0x625c, (rtl8197f_phy_rd(0x625c) & 0xffff000f) |
			0x0000ff00);
	rtl8197f_phy_wr(0x6260, (rtl8197f_phy_rd(0x6260) & 0xffff000f) |
			0x0000ff00);

	rtl8197f_sys_wr(0x850, rtl8197f_sys_rd(0x850) & ~0x80);
	return 0;
}
