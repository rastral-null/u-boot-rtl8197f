// SPDX-License-Identifier: GPL-2.0+
/*
 * Realtek RTL8197F Ethernet MAC and TRANSERV TS-7022 board glue.
 *
 * The MAC is attached to port 8 of the switch core embedded in the SoC.
 * Port 0 of that core is an RGMII link to the external RTL8367RB-VB switch
 * that carries the Ethernet jacks.  The internal core is configured as a
 * plain untagged two-port bridge between the MAC and the external switch.
 * The external switch inserts and strips its 8-byte rtl8_4 CPU tag; this
 * driver supplies the tag on transmit and removes it on receive.
 *
 * The SMI bus of the external switch is bit-banged on GPIO0 25 (MCK) and
 * GPIO0 31 (MDIO), and the switch is reset through GPIO1 26 (active low).
 * Register settings mirror the mainline rtl8365mb DSA driver and the
 * RTL8197F Ethernet driver so Linux finds the hardware usable afterwards.
 */

#include <cpu_func.h>
#include <dm.h>
#include <errno.h>
#include <fdtdec.h>
#include <malloc.h>
#include <net.h>
#include <spi_flash.h>
#include <time.h>
#include <asm/io.h>
#include <asm/system.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include <mach/rtl8197f.h>

/* CPU interface registers, offsets from the MAC base. */
#define RTL8197F_CPUICR			0x000
#define RTL8197F_CPURPDCR(n)		(0x004 + ((n) << 2))
#define RTL8197F_CPUTPDCR(n)		(0x020 + ((n) << 2))
#define RTL8197F_CPUIIMR		0x028
#define RTL8197F_CPUIISR		0x02c
#define RTL8197F_DMA_CR0		0x03c
#define RTL8197F_DMA_CR1		0x040
#define RTL8197F_TXRINGCR		0x078
#define RTL8197F_DMA_CR4		0x0a0
#define RTL8197F_CPUICR1		0x0a4

#define RTL8197F_TXCMD			BIT(31)
#define RTL8197F_RXCMD			BIT(30)
#define RTL8197F_TXFD			BIT(23)
#define RTL8197F_CPUICR_INIT		(0xC0000000 | (4 << 24) | (2 << 28))
#define RTL8197F_CF_NIC_LITTLE_ENDIAN	BIT(1)
#define RTL8197F_FIFOMARK		((0xa0 << 8) | 0xa0)
#define RTL8197F_FIFOMARK_MASK		((0xff << 8) | 0xff)
#define RTL8197F_TX_RING_EN		(BIT(0) | BIT(1))
#define RTL8197F_TX_RING0_TAIL_AWARE	BIT(0)

/* Descriptor bits. */
#define RTL8197F_DESC_OWN		BIT(0)
#define RTL8197F_DESC_EOR		BIT(1)
#define RTL8197F_RX_LS			BIT(2)
#define RTL8197F_RX_FS			BIT(3)
#define RTL8197F_RX_CRC_ERR		BIT(4)
#define RTL8197F_RX_FAE			BIT(5)
#define RTL8197F_RX_LEN_MASK		GENMASK(13, 0)
#define RTL8197F_RX_EXTSIZE_SHIFT	16
#define RTL8197F_TX_LS			BIT(2)
#define RTL8197F_TX_FS			BIT(3)
#define RTL8197F_TX_PHLEN_SHIFT		6
#define RTL8197F_TX_PHLEN_MASK		GENMASK(22, 6)
#define RTL8197F_TX_MLEN_SHIFT		15
#define RTL8197F_TX_MLEN_MASK		GENMASK(31, 15)
#define RTL8197F_TX_VID_MASK		GENMASK(11, 0)
#define RTL8197F_TX_DP_SHIFT		24
#define RTL8197F_TX_DP_MASK		GENMASK(30, 24)
#define RTL8197F_TX_DP_PORT0		BIT(0)

#define RTL8197F_DESC_ALIGN		256
#define RTL8197F_RX_RING_SIZE		128
#define RTL8197F_TX_RING_SIZE		128
#define RTL8197F_RX_BUF_SIZE		2048
#define RTL8197F_TX_BUF_SIZE		2048
#define RTL8197F_ETH_FCS_LEN		4
#define RTL8197F_DSA_TAG_LEN		8
#define RTL8197F_MIN_TAGGED_FRAME	(ETH_ZLEN + RTL8197F_DSA_TAG_LEN)

/* Internal switch core registers. */
#define RTL8197F_SW_SWTCR0		(0x4400 + 0x18)
#define RTL8197F_SW_PCRP(n)		(0x4104 + ((n) << 2))
#define RTL8197F_SW_PVCR(n)		(0x4a08 + ((n) << 2))
#define RTL8197F_SW_PVID_MASK		GENMASK(11, 0)
#define RTL8197F_SW_SWTACR		(0x4d00 + 0x00)
#define RTL8197F_SW_SWTAA		(0x4d00 + 0x08)
#define RTL8197F_SW_TCR(n)		(0x4d00 + 0x20 + ((n) << 2))
#define RTL8197F_SW_ACTION_START	1
#define RTL8197F_SW_ACTION_DONE		0
#define RTL8197F_SW_ACTION_MASK		0x3
#define RTL8197F_SW_CMD_FORCE		BIT(3)
#define RTL8197F_SW_EN_STOP_TLU		BIT(18)
#define RTL8197F_SW_STOP_TLU_READY	BIT(19)
#define RTL8197F_SW_TBL_BASE		0xbb000000
#define RTL8197F_SW_TYPE_L2_TABLE	0
#define RTL8197F_SW_TYPE_VLAN_TABLE	6
#define RTL8197F_SW_TBL_ENTRY_LEN	32
#define RTL8197F_SW_CPU_PORT		8
#define RTL8197F_SW_TRUNK_PORT		0
#define RTL8197F_SW_CPU_MASK		BIT(RTL8197F_SW_CPU_PORT)
#define RTL8197F_SW_VID			9
#define RTL8197F_SW_TRUNK_MEMBER	(BIT(RTL8197F_SW_TRUNK_PORT) | \
					 RTL8197F_SW_CPU_MASK)
#define RTL8197F_SW_TRUNK_UNTAG		RTL8197F_SW_TRUNK_MEMBER

/* External RTL8365MB family registers. */
#define RTL8365MB_CHIP_ID_REG		0x1300
#define RTL8365MB_CHIP_VER_REG		0x1301
#define RTL8365MB_MAGIC_REG		0x13c2
#define RTL8365MB_MAGIC_VALUE		0x0249
#define RTL8365MB_CHIP_RESET_REG	0x1322
#define RTL8365MB_CHIP_RESET_HW_MASK	BIT(0)
#define RTL8365MB_DIGITAL_INTERFACE_SELECT_REG0	0x1305
#define RTL8365MB_EXT_RGMXF_REG1	0x1307
#define RTL8365MB_DIGITAL_INTERFACE_FORCE_REG1	0x1311
#define RTL8365MB_CPU_PORT_MASK_REG	0x1219
#define RTL8365MB_CPU_CTRL_REG		0x121a
#define RTL8365MB_CFG0_MAX_LEN_REG	0x088c
#define RTL8365MB_CFG0_MAX_LEN_MASK	GENMASK(13, 0)
#define RTL8365MB_PORT_ISOLATION_REG(p)	(0x08a2 + (p))
#define RTL8365MB_PORT_EFID_REG(p)	(0x0a32 + ((p) >> 2))
#define RTL8365MB_PORT_EFID_MASK(p)	(0x7 << (((p) & 3) << 2))
#define RTL8365MB_MSTI_CTRL_REG(p)	(0x0a00 + ((p) >> 3))
#define RTL8365MB_MSTI_CTRL_MASK(p)	(0x3 << (((p) & 7) << 1))
#define RTL8365MB_LUT_PORT_LEARN_LIMIT_REG(p)	(0x0a20 + (p))
#define RTL8365MB_UNKNOWN_UNICAST_FLOODING_PMASK_REG	0x0890
#define RTL8365MB_UNKNOWN_MULTICAST_FLOODING_PMASK_REG	0x0891
#define RTL8365MB_UNKNOWN_BROADCAST_FLOODING_PMASK_REG	0x0892
#define RTL8365MB_PORT_MISC_CFG_REG(p)	(0x000e + ((p) << 5))
#define RTL8365MB_VLAN_CTRL_REG		0x07a8
#define RTL8365MB_VLAN_INGRESS_REG	0x07a9
#define RTL8365MB_VLAN_EGRESS_TRANSPARENT_REG(p)	(0x09d0 + (p))
#define RTL8365MB_VLAN_ACCEPT_FRAME_TYPE_REG(p)	(0x07aa + ((p) >> 3))
#define RTL8365MB_VLAN_ACCEPT_FRAME_TYPE_OFFSET(p) (((p) & 7) << 1)

#define RTL8365MB_PHY_OCP_ADDR_BASE	0xa400
#define RTL8365MB_INDIRECT_ACCESS_CTRL_REG	0x1f00
#define RTL8365MB_INDIRECT_ACCESS_STATUS_REG	0x1f01
#define RTL8365MB_INDIRECT_ACCESS_ADDRESS_REG	0x1f02
#define RTL8365MB_INDIRECT_ACCESS_WRITE_DATA_REG	0x1f03
#define RTL8365MB_INDIRECT_ACCESS_READ_DATA_REG	0x1f04
#define RTL8365MB_GPHY_OCP_MSB_0_REG	0x1d15

/* GPIO bank register offsets. */
#define REALTEK_GPIO_REG_DIR		0x08
#define REALTEK_GPIO_REG_DATA		0x0c

struct rtl8197f_desc {
	u32 opts1;
	u32 addr;
	u32 opts2;
	u32 opts3;
	u32 opts4;
	u32 opts5;
} __packed __aligned(4);

struct rtl8197f_ring {
	struct rtl8197f_desc *desc;
	phys_addr_t desc_dma;
	void *desc_alloc;
	size_t desc_alloc_size;
	void *bounce_alloc;
	void *bounce;
	phys_addr_t bounce_dma;
	unsigned int size;
	unsigned int head;
	unsigned int tail;
	unsigned int last;
};

struct rtl8365mb_smi {
	void __iomem *gpio0;
	unsigned int mdc;
	unsigned int mdio;
};

struct rtl8197f_eth_priv {
	void __iomem *mac;
	void __iomem *sw;
	void __iomem *gpio0;
	void __iomem *gpio1;
	struct rtl8365mb_smi smi;
	struct rtl8197f_ring rx;
	struct rtl8197f_ring tx[2];
	u8 mac_addr[ETH_ALEN];
	int started;
	int core_ready;
};

static inline void rtl8197f_w32(struct rtl8197f_eth_priv *priv, u32 val,
				unsigned int reg)
{
	writel(val, priv->mac + reg);
}

static inline u32 rtl8197f_r32(struct rtl8197f_eth_priv *priv,
			       unsigned int reg)
{
	return readl(priv->mac + reg);
}

static inline void rtl8197f_m32(struct rtl8197f_eth_priv *priv, u32 clear,
				u32 set, unsigned int reg)
{
	u32 val = rtl8197f_r32(priv, reg);

	val &= ~clear;
	val |= set;
	rtl8197f_w32(priv, val, reg);
}

/* ------------------------------------------------------------------ */
/* System controller / pin mux                                         */
/* ------------------------------------------------------------------ */

static void rtl8197f_soc_eth_init(void)
{
	void __iomem *sys = (void __iomem *)RTL8197F_SYS_KSEG1;

	/* Open the switch core clock/resource gates and route RGMII pins. */
	writel(readl(sys + RTL8197F_SR_CLKMANAGE) | 0x3800,
	       sys + RTL8197F_SR_CLKMANAGE);
	writel(0, sys + RTL8197F_SR_PINMUX_800);
	writel(0, sys + RTL8197F_SR_PINMUX_804);
	writel(0x660, sys + RTL8197F_SR_PINMUX_808);
	writel((readl(sys + RTL8197F_SR_PINMUX_834) & 0xf00fffff) | 0x03300000,
	       sys + RTL8197F_SR_PINMUX_834);
}

/* ------------------------------------------------------------------ */
/* Simple GPIO access for the external switch SMI and reset            */
/* ------------------------------------------------------------------ */

static void rtl8197f_gpio_set_dir(void __iomem *bank, unsigned int line,
				  int output)
{
	void __iomem *dir = bank + REALTEK_GPIO_REG_DIR;
	u32 val = readl(dir);

	if (output)
		val |= BIT(line);
	else
		val &= ~BIT(line);
	writel(val, dir);
}

static void rtl8197f_gpio_set_val(void __iomem *bank, unsigned int line,
				  int value)
{
	void __iomem *data = bank + REALTEK_GPIO_REG_DATA;
	u32 val = readl(data);

	if (value)
		val |= BIT(line);
	else
		val &= ~BIT(line);
	writel(val, data);
}

static int rtl8197f_gpio_get_val(void __iomem *bank, unsigned int line)
{
	return !!(readl(bank + REALTEK_GPIO_REG_DATA) & BIT(line));
}

static void rtl8197f_gpio_dir_output(void __iomem *bank, unsigned int line,
				     int value)
{
	/* Set the output latch before enabling the driver. */
	rtl8197f_gpio_set_val(bank, line, value);
	rtl8197f_gpio_set_dir(bank, line, 1);
}

static void rtl8197f_gpio_dir_input(void __iomem *bank, unsigned int line)
{
	rtl8197f_gpio_set_dir(bank, line, 0);
}

/* ------------------------------------------------------------------ */
/* Realtek SMI bit-bang                                                */
/* ------------------------------------------------------------------ */

static void smi_clk_delay(void)
{
	/*
	 * Linux asks for a 10 ns delay.  U-Boot's timer resolution here is
	 * 1 us, which only makes the bit-bang slower and is harmless.
	 */
	udelay(1);
}

static void smi_mdc(struct rtl8365mb_smi *smi, int value)
{
	rtl8197f_gpio_set_val(smi->gpio0, smi->mdc, value);
}

static void smi_mdio(struct rtl8365mb_smi *smi, int value)
{
	rtl8197f_gpio_set_val(smi->gpio0, smi->mdio, value);
}

static void smi_start(struct rtl8365mb_smi *smi)
{
	rtl8197f_gpio_dir_output(smi->gpio0, smi->mdc, 0);
	rtl8197f_gpio_dir_output(smi->gpio0, smi->mdio, 1);
	smi_clk_delay();

	smi_mdc(smi, 1);
	smi_clk_delay();
	smi_mdc(smi, 0);
	smi_clk_delay();

	smi_mdc(smi, 1);
	smi_clk_delay();
	smi_mdio(smi, 0);
	smi_clk_delay();
	smi_mdc(smi, 0);
	smi_clk_delay();
	smi_mdio(smi, 1);
}

static void smi_stop(struct rtl8365mb_smi *smi)
{
	smi_clk_delay();
	smi_mdio(smi, 0);
	smi_mdc(smi, 1);
	smi_clk_delay();
	smi_mdio(smi, 1);
	smi_clk_delay();
	smi_mdc(smi, 1);
	smi_clk_delay();
	smi_mdc(smi, 0);
	smi_clk_delay();
	smi_mdc(smi, 1);

	smi_clk_delay();
	smi_mdc(smi, 0);
	smi_clk_delay();
	smi_mdc(smi, 1);

	rtl8197f_gpio_dir_input(smi->gpio0, smi->mdio);
	rtl8197f_gpio_dir_input(smi->gpio0, smi->mdc);
}

static void smi_write_bits(struct rtl8365mb_smi *smi, u32 data, u32 len)
{
	for (; len > 0; len--) {
		smi_clk_delay();
		smi_mdio(smi, !!(data & (1U << (len - 1))));
		smi_clk_delay();
		smi_mdc(smi, 1);
		smi_clk_delay();
		smi_mdc(smi, 0);
	}
}

static void smi_read_bits(struct rtl8365mb_smi *smi, u32 len, u32 *data)
{
	rtl8197f_gpio_dir_input(smi->gpio0, smi->mdio);

	*data = 0;
	for (; len > 0; len--) {
		u32 bit;

		smi_clk_delay();
		smi_mdc(smi, 1);
		smi_clk_delay();
		bit = !!rtl8197f_gpio_get_val(smi->gpio0, smi->mdio);
		smi_mdc(smi, 0);
		*data |= bit << (len - 1);
	}

	rtl8197f_gpio_dir_output(smi->gpio0, smi->mdio, 0);
}

static int smi_wait_ack(struct rtl8365mb_smi *smi)
{
	int retry = 0;

	for (;;) {
		u32 ack;

		smi_read_bits(smi, 1, &ack);
		if (ack == 0)
			return 0;
		if (++retry > 5)
			return -ETIMEDOUT;
	}
}

static int smi_write_byte(struct rtl8365mb_smi *smi, u8 data)
{
	smi_write_bits(smi, data, 8);
	return smi_wait_ack(smi);
}

static u8 smi_read_byte0(struct rtl8365mb_smi *smi)
{
	u32 val;

	smi_read_bits(smi, 8, &val);
	smi_write_bits(smi, 0x00, 1);
	return val & 0xff;
}

static u8 smi_read_byte1(struct rtl8365mb_smi *smi)
{
	u32 val;

	smi_read_bits(smi, 8, &val);
	smi_write_bits(smi, 0x01, 1);
	return val & 0xff;
}

static int smi_read_reg(struct rtl8365mb_smi *smi, u32 addr, u32 *data)
{
	u8 lo, hi;
	int ret;

	smi_start(smi);

	ret = smi_write_byte(smi, 0xb9);
	if (ret)
		goto out;
	ret = smi_write_byte(smi, addr & 0xff);
	if (ret)
		goto out;
	ret = smi_write_byte(smi, (addr >> 8) & 0xff);
	if (ret)
		goto out;

	lo = smi_read_byte0(smi);
	hi = smi_read_byte1(smi);
	*data = lo | (hi << 8);
	ret = 0;

out:
	smi_stop(smi);
	return ret;
}

static int smi_write_reg(struct rtl8365mb_smi *smi, u32 addr, u32 data,
			 int ack)
{
	int ret;

	smi_start(smi);

	ret = smi_write_byte(smi, 0xb8);
	if (ret)
		goto out;
	ret = smi_write_byte(smi, addr & 0xff);
	if (ret)
		goto out;
	ret = smi_write_byte(smi, (addr >> 8) & 0xff);
	if (ret)
		goto out;
	ret = smi_write_byte(smi, data & 0xff);
	if (ret)
		goto out;
	if (ack) {
		ret = smi_write_byte(smi, (data >> 8) & 0xff);
	} else {
		smi_write_bits(smi, (data >> 8) & 0xff, 8);
		ret = 0;
	}

out:
	smi_stop(smi);
	return ret;
}

/* ------------------------------------------------------------------ */
/* RTL8365MB switch setup                                              */
/* ------------------------------------------------------------------ */

struct rtl8365mb_jam_entry {
	u16 reg;
	u16 val;
};

static const struct rtl8365mb_jam_entry rtl8365mb_jam_vc[] = {
	{ 0x13EB, 0x15BB }, { 0x1303, 0x06D6 }, { 0x1304, 0x0700 },
	{ 0x13E2, 0x003F }, { 0x13F9, 0x0090 }, { 0x121E, 0x03CA },
	{ 0x1233, 0x0352 }, { 0x1237, 0x00A0 }, { 0x123A, 0x0030 },
	{ 0x1239, 0x0084 }, { 0x0301, 0x1000 }, { 0x1349, 0x001F },
	{ 0x18E0, 0x4004 }, { 0x122B, 0x241C }, { 0x1305, 0xC000 },
	{ 0x13F0, 0x0000 },
};

static const struct rtl8365mb_jam_entry rtl8365mb_jam_common[] = {
	{ 0x1200, 0x7FCB }, { 0x0884, 0x0003 }, { 0x06EB, 0x0001 },
	{ 0x03FA, 0x0007 }, { 0x08C8, 0x00C0 }, { 0x0A30, 0x020E },
	{ 0x0800, 0x0000 }, { 0x0802, 0x0000 }, { 0x09DA, 0x0013 },
	{ 0x1D32, 0x0002 },
};

static int rtl8365mb_reg_read(struct rtl8197f_eth_priv *priv, u32 reg,
			      u16 *val)
{
	u32 tmp;
	int ret;

	ret = smi_read_reg(&priv->smi, reg, &tmp);
	if (ret)
		return ret;
	*val = tmp & 0xffff;
	return 0;
}

static int rtl8365mb_reg_write(struct rtl8197f_eth_priv *priv, u32 reg,
			       u16 val)
{
	return smi_write_reg(&priv->smi, reg, val, 1);
}

static int rtl8365mb_update_bits(struct rtl8197f_eth_priv *priv, u32 reg,
				 u16 mask, u16 val)
{
	u16 old;
	int ret;

	ret = rtl8365mb_reg_read(priv, reg, &old);
	if (ret)
		return ret;
	old &= ~mask;
	old |= val & mask;
	return rtl8365mb_reg_write(priv, reg, old);
}

static int rtl8365mb_phy_wait_ready(struct rtl8197f_eth_priv *priv)
{
	u16 val;
	int i, ret;

	for (i = 0; i < 20; i++) {
		ret = rtl8365mb_reg_read(priv,
					 RTL8365MB_INDIRECT_ACCESS_STATUS_REG,
					 &val);
		if (ret)
			return ret;
		if (!val)
			return 0;
		mdelay(1);
	}
	return -ETIMEDOUT;
}

static int rtl8365mb_phy_ocp_prepare(struct rtl8197f_eth_priv *priv, int phy,
				     u32 ocp_addr)
{
	u16 lo = ocp_addr & 0x3e;
	u16 hi = ((ocp_addr >> 6) & 0xf) << 8;
	u16 prefix = (ocp_addr >> 10) & 0x3f;
	u32 addr;
	int ret;

	ret = rtl8365mb_update_bits(priv, RTL8365MB_GPHY_OCP_MSB_0_REG,
				    GENMASK(11, 6), prefix << 6);
	if (ret)
		return ret;

	addr = 0x2000 | (phy << 5) | lo | hi;
	return rtl8365mb_reg_write(priv,
				   RTL8365MB_INDIRECT_ACCESS_ADDRESS_REG, addr);
}

static int rtl8365mb_phy_write(struct rtl8197f_eth_priv *priv, int phy,
			       int reg, u16 val)
{
	u32 ocp_addr = RTL8365MB_PHY_OCP_ADDR_BASE + (reg * 2);
	int ret;

	ret = rtl8365mb_phy_wait_ready(priv);
	if (ret)
		return ret;
	ret = rtl8365mb_phy_ocp_prepare(priv, phy, ocp_addr);
	if (ret)
		return ret;
	ret = rtl8365mb_reg_write(priv,
				  RTL8365MB_INDIRECT_ACCESS_WRITE_DATA_REG, val);
	if (ret)
		return ret;
	ret = rtl8365mb_reg_write(priv,
				  RTL8365MB_INDIRECT_ACCESS_CTRL_REG, 0x3);
	if (ret)
		return ret;
	return rtl8365mb_phy_wait_ready(priv);
}

static int rtl8365mb_switch_init(struct rtl8197f_eth_priv *priv)
{
	/* All five wired ports talk to the CPU port (6) only. */
	static const unsigned int ports[] = { 0, 1, 2, 3, 4, 6 };
	u32 id, ver;
	u16 val;
	int i, j, ret;

	/* Hardware reset through GPIO1 26 (active low). */
	rtl8197f_gpio_dir_output(priv->gpio1, 26, 0);
	mdelay(25);
	rtl8197f_gpio_set_val(priv->gpio1, 26, 1);
	mdelay(100);

	/* SMI idle: MCK = 0, MDIO = 1. */
	rtl8197f_gpio_dir_output(priv->gpio0, priv->smi.mdc, 0);
	rtl8197f_gpio_dir_output(priv->gpio0, priv->smi.mdio, 1);

	ret = smi_write_reg(&priv->smi, RTL8365MB_MAGIC_REG,
			    RTL8365MB_MAGIC_VALUE, 1);
	if (ret) {
		printf("RTL8365MB: magic write failed: %d\n", ret);
		return ret;
	}
	ret = smi_read_reg(&priv->smi, RTL8365MB_CHIP_ID_REG, &id);
	if (ret) {
		printf("RTL8365MB: chip ID read failed: %d\n", ret);
		return ret;
	}
	ret = smi_read_reg(&priv->smi, RTL8365MB_CHIP_VER_REG, &ver);
	if (ret) {
		printf("RTL8365MB: chip version read failed: %d\n", ret);
		return ret;
	}
	ret = smi_write_reg(&priv->smi, RTL8365MB_MAGIC_REG, 0, 1);
	if (ret)
		return ret;

	printf("RTL8365MB: id %04x ver %04x\n", id, ver);
	if (id != 0x6367 || ver != 0x0020) {
		printf("RTL8365MB: unsupported switch\n");
		return -ENODEV;
	}

	/* Chip reset through SMI (no ACK on the last byte by design). */
	ret = smi_write_reg(&priv->smi, RTL8365MB_CHIP_RESET_REG,
			    RTL8365MB_CHIP_RESET_HW_MASK, 0);
	if (ret) {
		printf("RTL8365MB: reset write failed: %d\n", ret);
		return ret;
	}
	mdelay(100);
	for (i = 0; i < 50; i++) {
		ret = rtl8365mb_reg_read(priv, RTL8365MB_CHIP_RESET_REG, &val);
		if (ret)
			return ret;
		if (!(val & RTL8365MB_CHIP_RESET_HW_MASK))
			break;
		mdelay(20);
	}
	if (i == 50) {
		printf("RTL8365MB: reset timeout\n");
		return -ETIMEDOUT;
	}

	/* Vendor jam tables. */
	for (i = 0; i < ARRAY_SIZE(rtl8365mb_jam_vc); i++) {
		ret = rtl8365mb_reg_write(priv, rtl8365mb_jam_vc[i].reg,
					  rtl8365mb_jam_vc[i].val);
		if (ret)
			return ret;
	}
	for (i = 0; i < ARRAY_SIZE(rtl8365mb_jam_common); i++) {
		ret = rtl8365mb_reg_write(priv, rtl8365mb_jam_common[i].reg,
					  rtl8365mb_jam_common[i].val);
		if (ret)
			return ret;
	}

	/* Initial per-port state: blocked, isolated, no learning, flooding. */
	for (i = 0; i < ARRAY_SIZE(ports); i++) {
		int p = ports[i];

		ret = rtl8365mb_update_bits(priv, RTL8365MB_MSTI_CTRL_REG(p),
					    RTL8365MB_MSTI_CTRL_MASK(p), 0);
		if (ret)
			return ret;
		ret = rtl8365mb_reg_write(priv,
					  RTL8365MB_PORT_ISOLATION_REG(p), 0);
		if (ret)
			return ret;
		ret = rtl8365mb_update_bits(priv, RTL8365MB_PORT_EFID_REG(p),
					    RTL8365MB_PORT_EFID_MASK(p), 0);
		if (ret)
			return ret;
		ret = rtl8365mb_reg_write(priv,
					  RTL8365MB_LUT_PORT_LEARN_LIMIT_REG(p), 0);
		if (ret)
			return ret;
		ret = rtl8365mb_update_bits(priv,
				RTL8365MB_UNKNOWN_UNICAST_FLOODING_PMASK_REG,
				BIT(p), BIT(p));
		if (ret)
			return ret;
		ret = rtl8365mb_update_bits(priv,
				RTL8365MB_UNKNOWN_MULTICAST_FLOODING_PMASK_REG,
				BIT(p), BIT(p));
		if (ret)
			return ret;
		ret = rtl8365mb_update_bits(priv,
				RTL8365MB_UNKNOWN_BROADCAST_FLOODING_PMASK_REG,
				BIT(p), BIT(p));
		if (ret)
			return ret;
	}

	/* User ports forward only to the CPU port. */
	for (i = 0; i < 5; i++) {
		ret = rtl8365mb_reg_write(priv,
					  RTL8365MB_PORT_ISOLATION_REG(i),
					  BIT(6));
		if (ret)
			return ret;
	}
	/* CPU port forwards to all user ports. */
	ret = rtl8365mb_reg_write(priv, RTL8365MB_PORT_ISOLATION_REG(6), 0x1f);
	if (ret)
		return ret;

	/* CPU tagging: port 6 is CPU, 8-byte rtl8_4 tag after SA. */
	ret = rtl8365mb_update_bits(priv, RTL8365MB_CPU_PORT_MASK_REG,
				    GENMASK(10, 0), BIT(6));
	if (ret)
		return ret;
	ret = rtl8365mb_reg_write(priv, RTL8365MB_CPU_CTRL_REG, 0x00b1);
	if (ret)
		return ret;

	/* Max frame length: 1500 + VLAN header + FCS. */
	ret = rtl8365mb_update_bits(priv, RTL8365MB_CFG0_MAX_LEN_REG,
				    RTL8365MB_CFG0_MAX_LEN_MASK, 0x05f2);
	if (ret)
		return ret;

	/* Disable VLAN filtering on every available port (transparent mode). */
	for (i = 0; i < ARRAY_SIZE(ports); i++) {
		int p = ports[i];

		ret = rtl8365mb_update_bits(priv, RTL8365MB_VLAN_INGRESS_REG,
					    BIT(p), 0);
		if (ret)
			return ret;
		for (j = 0; j < ARRAY_SIZE(ports); j++) {
			int egr = ports[j];

			ret = rtl8365mb_update_bits(priv,
					RTL8365MB_VLAN_EGRESS_TRANSPARENT_REG(egr),
					BIT(p), BIT(p));
			if (ret)
				return ret;
		}
		ret = rtl8365mb_update_bits(priv,
				RTL8365MB_VLAN_ACCEPT_FRAME_TYPE_REG(p),
				0x3 << RTL8365MB_VLAN_ACCEPT_FRAME_TYPE_OFFSET(p),
				0);
		if (ret)
			return ret;
		ret = rtl8365mb_update_bits(priv,
				RTL8365MB_PORT_MISC_CFG_REG(p),
				GENMASK(5, 4), 3 << 4);
		if (ret)
			return ret;
	}
	ret = rtl8365mb_update_bits(priv, RTL8365MB_VLAN_CTRL_REG, BIT(0),
				    BIT(0));
	if (ret)
		return ret;

	/* RGMII ext interface 1 (port 6): TX delay 0, RX delay 5 steps. */
	ret = rtl8365mb_update_bits(priv, RTL8365MB_EXT_RGMXF_REG1,
				    GENMASK(3, 0), 5);
	if (ret)
		return ret;
	ret = rtl8365mb_update_bits(priv,
				    RTL8365MB_DIGITAL_INTERFACE_SELECT_REG0,
				    GENMASK(7, 4), 1 << 4);
	if (ret)
		return ret;
	/* Force link up: 1000M full duplex, enable, TX/RX pause. */
	ret = rtl8365mb_reg_write(priv,
				  RTL8365MB_DIGITAL_INTERFACE_FORCE_REG1,
				  0x1076);
	if (ret)
		return ret;

	/* Forwarding state for the five user ports and the CPU port. */
	for (i = 0; i < ARRAY_SIZE(ports); i++) {
		int p = ports[i];

		ret = rtl8365mb_update_bits(priv, RTL8365MB_MSTI_CTRL_REG(p),
					    RTL8365MB_MSTI_CTRL_MASK(p),
					    3 << (((p) & 7) << 1));
		if (ret)
			return ret;
	}

	/* Start autonegotiation on the internal user PHYs (best effort). */
	for (i = 0; i < 5; i++) {
		ret = rtl8365mb_phy_write(priv, i, 4, 0x0de1);
		if (!ret)
			ret = rtl8365mb_phy_write(priv, i, 9, 0x0200);
		if (!ret)
			ret = rtl8365mb_phy_write(priv, i, 0, 0x1200);
		if (ret) {
			printf("RTL8365MB: PHY%d config failed: %d\n", i, ret);
			break;
		}
	}

	return 0;
}

/* ------------------------------------------------------------------ */
/* Internal switch core setup                                          */
/* ------------------------------------------------------------------ */

static u32 rtl8197f_sw_r(struct rtl8197f_eth_priv *priv, unsigned int reg)
{
	return readl(priv->sw + reg);
}

static void rtl8197f_sw_w(struct rtl8197f_eth_priv *priv, u32 val,
			  unsigned int reg)
{
	writel(val, priv->sw + reg);
}

static int rtl8197f_sw_wait(struct rtl8197f_eth_priv *priv, unsigned int reg,
			    u32 mask, u32 expected)
{
	unsigned long start = timer_get_us();

	for (;;) {
		u32 val = rtl8197f_sw_r(priv, reg);

		if ((val & mask) == expected)
			return 0;
		if (timer_get_us() - start > 1000000)
			return -ETIMEDOUT;
		udelay(10);
	}
}

static int rtl8197f_intsw_tbl_write(struct rtl8197f_eth_priv *priv, u32 addr,
				    const u32 *entry)
{
	int ret, i;

	rtl8197f_sw_w(priv, rtl8197f_sw_r(priv, RTL8197F_SW_SWTCR0) |
		      RTL8197F_SW_EN_STOP_TLU, RTL8197F_SW_SWTCR0);
	ret = rtl8197f_sw_wait(priv, RTL8197F_SW_SWTCR0,
			       RTL8197F_SW_STOP_TLU_READY,
			       RTL8197F_SW_STOP_TLU_READY);
	if (ret)
		goto out;

	for (i = 0; i < 8; i++)
		rtl8197f_sw_w(priv, entry[i], RTL8197F_SW_TCR(i));

	rtl8197f_sw_w(priv, addr, RTL8197F_SW_SWTAA);
	rtl8197f_sw_w(priv, RTL8197F_SW_ACTION_START | RTL8197F_SW_CMD_FORCE,
		      RTL8197F_SW_SWTACR);
	ret = rtl8197f_sw_wait(priv, RTL8197F_SW_SWTACR,
			       RTL8197F_SW_ACTION_MASK,
			       RTL8197F_SW_ACTION_DONE);
out:
	rtl8197f_sw_w(priv, rtl8197f_sw_r(priv, RTL8197F_SW_SWTCR0) &
		      ~RTL8197F_SW_EN_STOP_TLU, RTL8197F_SW_SWTCR0);
	return ret;
}

static int rtl8197f_intsw_vlan_write(struct rtl8197f_eth_priv *priv, u16 vid,
				     u32 member, u32 untag, u32 fid)
{
	u32 entry[8] = { 0 };

	entry[0] = (member & 0x3f) |
		   (((member >> 6) & 0x7) << 6) |
		   ((untag & 0x3f) << 9) |
		   (((untag >> 6) & 0x7) << 15) |
		   ((fid & 0x3) << 18);

	return rtl8197f_intsw_tbl_write(priv,
			RTL8197F_SW_TBL_BASE +
			(RTL8197F_SW_TYPE_VLAN_TABLE << 16) +
			vid * RTL8197F_SW_TBL_ENTRY_LEN, entry);
}

static int rtl8197f_intsw_l2_cpu(struct rtl8197f_eth_priv *priv,
				 const u8 *mac, u32 fid)
{
	static const u8 fid_hash[4] = { 0x00, 0x0f, 0xf0, 0xff };
	u32 entry[8] = { 0 };
	u32 row;

	row = (mac[0] ^ mac[1] ^ mac[2] ^ mac[3] ^ mac[4] ^ mac[5] ^
	       fid_hash[fid & 0x3]) & 0xff;

	entry[0] = (u32)mac[1] << 24 | (u32)mac[2] << 16 |
		   (u32)mac[3] << 8 | mac[4];
	entry[1] = mac[0] | (0x4 << 14) | BIT(17) | BIT(18) |
		   (3 << 19) | BIT(22) | ((fid & 0x3) << 23) | BIT(25);

	return rtl8197f_intsw_tbl_write(priv,
			RTL8197F_SW_TBL_BASE +
			(RTL8197F_SW_TYPE_L2_TABLE << 16) +
			(row << 2) * RTL8197F_SW_TBL_ENTRY_LEN, entry);
}

static void rtl8197f_intsw_pvid(struct rtl8197f_eth_priv *priv,
				unsigned int port, u16 vid)
{
	unsigned int shift = (port & 1) ? 16 : 0;
	u32 val = rtl8197f_sw_r(priv, RTL8197F_SW_PVCR(port >> 1));

	val &= ~(RTL8197F_SW_PVID_MASK << shift);
	val |= ((u32)vid & RTL8197F_SW_PVID_MASK) << shift;
	rtl8197f_sw_w(priv, val, RTL8197F_SW_PVCR(port >> 1));
}

static int rtl8197f_intsw_setup(struct rtl8197f_eth_priv *priv,
				const u8 *mac)
{
	static const struct {
		unsigned int port;
		u32 value;
	} pcrp[] = {
		{ 0, 0x16972039 },
		{ 1, 0x447f0039 },
		{ 2, 0x487f0039 },
		{ 3, 0x4c7f0039 },
		{ 4, 0x507f0039 },
		{ 6, 0x187f0038 },
		{ 7, 0x1c7f0038 },
		{ 8, 0x207f0038 },
	};
	unsigned int i;
	int ret;

	rtl8197f_sw_w(priv, 0x8500ffff, 0x4004);
	rtl8197f_sw_w(priv, 0x00000001, 0x4100);
	rtl8197f_sw_w(priv, 0x00037d57, 0x414c);
	rtl8197f_sw_w(priv, 0x00000001, 0x4204);
	rtl8197f_sw_w(priv, 0x03007f7f, 0x4234);
	rtl8197f_sw_w(priv, 0x00200000, 0x4300);
	rtl8197f_sw_w(priv, 0x00000003, 0x4428);
	rtl8197f_sw_w(priv, 0x00001249, 0x4754);

	for (i = 0; i < ARRAY_SIZE(pcrp); i++)
		rtl8197f_sw_w(priv, pcrp[i].value,
			      RTL8197F_SW_PCRP(pcrp[i].port));

	ret = rtl8197f_intsw_vlan_write(priv, RTL8197F_SW_VID,
					RTL8197F_SW_TRUNK_MEMBER,
					RTL8197F_SW_TRUNK_UNTAG, 0);
	if (ret)
		return ret;

	rtl8197f_intsw_pvid(priv, RTL8197F_SW_TRUNK_PORT, RTL8197F_SW_VID);
	rtl8197f_intsw_pvid(priv, RTL8197F_SW_CPU_PORT, RTL8197F_SW_VID);

	ret = rtl8197f_intsw_l2_cpu(priv, mac, 0);
	if (ret)
		return ret;

	rtl8197f_sw_w(priv, 0x4000ffff, 0x4008);
	return 0;
}

/* ------------------------------------------------------------------ */
/* DMA rings and MAC operation                                         */
/* ------------------------------------------------------------------ */

static int rtl8197f_alloc_ring(struct rtl8197f_ring *ring, unsigned int size,
			       unsigned int buf_size, int need_bounce)
{
	size_t bytes = size * sizeof(struct rtl8197f_desc) +
		       RTL8197F_DESC_ALIGN;
	phys_addr_t phys, aligned;
	void *alloc;

	alloc = memalign(RTL8197F_DESC_ALIGN, bytes);
	if (!alloc)
		return -ENOMEM;

	/*
	 * The caches are enabled.  Clean any stale lines once, then access
	 * the DMA rings and bounce buffers through their uncached KSEG1
	 * aliases; this keeps descriptors coherent without per-packet
	 * cache maintenance.
	 */
	flush_dcache_range((ulong)alloc, (ulong)alloc + bytes);
	phys = virt_to_phys(alloc);
	aligned = ALIGN(phys, RTL8197F_DESC_ALIGN);
	ring->desc_alloc = alloc;
	ring->desc_alloc_size = bytes;
	ring->desc_dma = aligned;
	ring->desc = (struct rtl8197f_desc *)(0xa0000000UL + aligned);
	ring->size = size;
	ring->head = 0;
	ring->tail = 0;
	ring->last = size - 1;

	if (need_bounce) {
		size_t bounce_bytes = (size_t)size * buf_size;

		alloc = memalign(RTL8197F_DESC_ALIGN, bounce_bytes);
		if (!alloc) {
			free(ring->desc_alloc);
			ring->desc_alloc = NULL;
			return -ENOMEM;
		}
		flush_dcache_range((ulong)alloc, (ulong)alloc + bounce_bytes);
		ring->bounce_alloc = alloc;
		ring->bounce_dma = virt_to_phys(alloc);
		ring->bounce = (void *)(0xa0000000UL + (ulong)ring->bounce_dma);
	}

	return 0;
}

static void rtl8197f_free_ring(struct rtl8197f_ring *ring)
{
	free(ring->bounce_alloc);
	ring->bounce_alloc = NULL;
	ring->bounce = NULL;
	free(ring->desc_alloc);
	ring->desc_alloc = NULL;
	ring->desc = NULL;
}

static int rtl8197f_alloc_rings(struct rtl8197f_eth_priv *priv)
{
	int ret;

	ret = rtl8197f_alloc_ring(&priv->rx, RTL8197F_RX_RING_SIZE,
				  RTL8197F_RX_BUF_SIZE, 1);
	if (ret)
		return ret;
	ret = rtl8197f_alloc_ring(&priv->tx[0], RTL8197F_TX_RING_SIZE,
				  RTL8197F_TX_BUF_SIZE, 1);
	if (ret)
		goto err_rx;
	ret = rtl8197f_alloc_ring(&priv->tx[1], RTL8197F_TX_RING_SIZE,
				  0, 0);
	if (ret)
		goto err_tx0;
	return 0;

err_tx0:
	rtl8197f_free_ring(&priv->tx[0]);
err_rx:
	rtl8197f_free_ring(&priv->rx);
	return ret;
}

static void rtl8197f_free_rings(struct rtl8197f_eth_priv *priv)
{
	rtl8197f_free_ring(&priv->tx[1]);
	rtl8197f_free_ring(&priv->tx[0]);
	rtl8197f_free_ring(&priv->rx);
}

static void rtl8197f_rx_refill(struct rtl8197f_eth_priv *priv,
			       unsigned int idx)
{
	struct rtl8197f_desc *desc = &priv->rx.desc[idx];

	desc->addr = priv->rx.bounce_dma + idx * RTL8197F_RX_BUF_SIZE;
	desc->opts2 = 0;
	desc->opts3 = 0;
	desc->opts4 = 0;
	desc->opts5 = 0;
	wmb();
	desc->opts1 = RTL8197F_DESC_OWN |
		      (idx == priv->rx.size - 1 ? RTL8197F_DESC_EOR : 0) |
		      (RTL8197F_RX_BUF_SIZE << RTL8197F_RX_EXTSIZE_SHIFT);
}

static void rtl8197f_hw_init(struct rtl8197f_eth_priv *priv)
{
	rtl8197f_w32(priv, 0, RTL8197F_CPUICR);
	rtl8197f_w32(priv, RTL8197F_CPUICR_INIT, RTL8197F_CPUICR);
	rtl8197f_m32(priv, RTL8197F_FIFOMARK_MASK, RTL8197F_FIFOMARK,
		     RTL8197F_DMA_CR0);
	rtl8197f_m32(priv, 0, RTL8197F_CF_NIC_LITTLE_ENDIAN,
		     RTL8197F_CPUICR1);
	rtl8197f_w32(priv, 0, RTL8197F_CPUIIMR);
	rtl8197f_w32(priv, 0xffffffff, RTL8197F_CPUIISR);
}

static int rtl8197f_rings_init(struct rtl8197f_eth_priv *priv)
{
	unsigned int i, j;
	u32 cr1;

	for (j = 0; j < priv->rx.size; j++)
		rtl8197f_rx_refill(priv, j);
	rtl8197f_w32(priv, priv->rx.desc_dma, RTL8197F_CPURPDCR(0));

	for (i = 0; i < 2; i++) {
		struct rtl8197f_desc *desc = priv->tx[i].desc;

		for (j = 0; j < priv->tx[i].size; j++) {
			desc[j].opts1 = j == priv->tx[i].size - 1 ?
					RTL8197F_DESC_EOR : 0;
			desc[j].addr = 0;
		}
		rtl8197f_w32(priv, priv->tx[i].desc_dma,
			     RTL8197F_CPUTPDCR(i));
	}

	cr1 = ((priv->tx[0].size - 1) * sizeof(struct rtl8197f_desc)) & 0xffff;
	cr1 |= (((priv->tx[1].size - 1) *
		 sizeof(struct rtl8197f_desc)) & 0xffff) << 16;
	rtl8197f_w32(priv, cr1, RTL8197F_DMA_CR1);
	rtl8197f_w32(priv, RTL8197F_TX_RING0_TAIL_AWARE, RTL8197F_DMA_CR4);
	rtl8197f_m32(priv, GENMASK(3, 0), RTL8197F_TX_RING_EN,
		     RTL8197F_TXRINGCR);
	return 0;
}

static void rtl8197f_tx_reclaim(struct rtl8197f_eth_priv *priv)
{
	struct rtl8197f_ring *ring = &priv->tx[0];
	u32 cdp = rtl8197f_r32(priv, RTL8197F_CPUTPDCR(0));
	u32 hw = ((u32)cdp - (u32)ring->desc_dma) /
		 sizeof(struct rtl8197f_desc);

	if (hw >= ring->size)
		return;
	if (hw == ring->last)
		hw = (hw + 1) % ring->size;
	while (ring->tail != hw)
		ring->tail = (ring->tail + 1) % ring->size;
}

static int rtl8197f_eth_start(struct udevice *dev)
{
	struct eth_pdata *pdata = dev_get_plat(dev);
	struct rtl8197f_eth_priv *priv = dev_get_priv(dev);
	int ret;

	if (!priv->rx.desc) {
		ret = rtl8197f_alloc_rings(priv);
		if (ret) {
			printf("RTL8197F ETH: ring allocation failed: %d\n", ret);
			return ret;
		}
	}

	memcpy(priv->mac_addr, pdata->enetaddr, ETH_ALEN);
	priv->rx.head = 0;
	priv->rx.tail = 0;
	priv->tx[0].head = 0;
	priv->tx[0].tail = 0;
	priv->tx[0].last = priv->tx[0].size - 1;
	priv->tx[1].head = 0;
	priv->tx[1].tail = 0;
	priv->tx[1].last = priv->tx[1].size - 1;

	rtl8197f_hw_init(priv);
	rtl8197f_rings_init(priv);

	ret = rtl8197f_intsw_setup(priv, priv->mac_addr);
	if (ret) {
		printf("RTL8197F ETH: switch core setup failed: %d\n", ret);
		return ret;
	}
	priv->core_ready = 1;

	rtl8197f_m32(priv, 0, RTL8197F_TXCMD | RTL8197F_RXCMD,
		     RTL8197F_CPUICR);
	priv->started = 1;
	return 0;
}

static void rtl8197f_eth_stop(struct udevice *dev)
{
	struct rtl8197f_eth_priv *priv = dev_get_priv(dev);

	if (priv->started) {
		rtl8197f_m32(priv, RTL8197F_TXCMD | RTL8197F_RXCMD, 0,
			     RTL8197F_CPUICR);
		rtl8197f_w32(priv, 0, RTL8197F_CPUIIMR);
		priv->started = 0;
	}
}

static int rtl8197f_eth_send(struct udevice *dev, void *packet, int length)
{
	struct rtl8197f_eth_priv *priv = dev_get_priv(dev);
	struct rtl8197f_ring *ring = &priv->tx[0];
	struct rtl8197f_desc *desc;
	unsigned int next, idx;
	unsigned int total, hwlen;
	u8 *slot;
	phys_addr_t slot_phys;
	if (!priv->started)
		return -EINVAL;
	if (length < ETH_HLEN ||
	    length + RTL8197F_DSA_TAG_LEN > RTL8197F_TX_BUF_SIZE)
		return -EINVAL;

	next = (ring->head + 1) % ring->size;
	if (next == ring->tail)
		rtl8197f_tx_reclaim(priv);
	if (next == ring->tail)
		return -ENOMEM;

	idx = ring->head;
	slot = (u8 *)ring->bounce + idx * RTL8197F_TX_BUF_SIZE;
	slot_phys = ring->bounce_dma + idx * RTL8197F_TX_BUF_SIZE;

	/* DA, SA, then the 8-byte rtl8_4 tag before the EtherType. */
	memcpy(slot, packet, 12);
	slot[12] = 0x88;
	slot[13] = 0x99;
	slot[14] = 0x04;
	slot[15] = 0x00;
	slot[16] = 0x00;
	slot[17] = 0xa0;
	slot[18] = 0x00;
	slot[19] = 0x1f;
	memcpy(slot + 20, (u8 *)packet + 12, length - 12);

	total = length + RTL8197F_DSA_TAG_LEN;
	if (total < RTL8197F_MIN_TAGGED_FRAME) {
		memset(slot + total, 0, RTL8197F_MIN_TAGGED_FRAME - total);
		total = RTL8197F_MIN_TAGGED_FRAME;
	}
	hwlen = total + RTL8197F_ETH_FCS_LEN;

	desc = &ring->desc[idx];
	desc->addr = slot_phys;
	desc->opts2 = (hwlen << RTL8197F_TX_MLEN_SHIFT) &
		      RTL8197F_TX_MLEN_MASK;
	desc->opts3 = RTL8197F_SW_VID & RTL8197F_TX_VID_MASK;
	desc->opts4 = (RTL8197F_TX_DP_PORT0 << RTL8197F_TX_DP_SHIFT) &
		      RTL8197F_TX_DP_MASK;
	desc->opts5 = 0;
	wmb();
	desc->opts1 = RTL8197F_DESC_OWN |
		      (idx == ring->size - 1 ? RTL8197F_DESC_EOR : 0) |
		      RTL8197F_TX_FS | RTL8197F_TX_LS |
		      ((hwlen << RTL8197F_TX_PHLEN_SHIFT) &
		       RTL8197F_TX_PHLEN_MASK);
	wmb();

	ring->head = next;
	ring->last = ring->head == 0 ? ring->size - 1 : ring->head - 1;
	rtl8197f_m32(priv, 0, RTL8197F_TXFD, RTL8197F_CPUICR);

	return 0;
}

static int rtl8197f_eth_recv(struct udevice *dev, int flags, uchar **packetp)
{
	struct rtl8197f_eth_priv *priv = dev_get_priv(dev);
	struct rtl8197f_ring *ring = &priv->rx;
	unsigned int tries = 0;

	if (!priv->started)
		return -EINVAL;

	rtl8197f_tx_reclaim(priv);

	while (tries++ < ring->size) {
		struct rtl8197f_desc *desc;
		u32 opts1, opts2, cdp, hw;
		unsigned int idx, len;
		u8 *slot;

		cdp = rtl8197f_r32(priv, RTL8197F_CPURPDCR(0));
		hw = ((u32)cdp - (u32)ring->desc_dma) /
		     sizeof(struct rtl8197f_desc);
		if (hw < ring->size &&
		    (ring->desc[ring->head].opts1 & RTL8197F_DESC_OWN) &&
		    !(ring->desc[hw].opts1 & RTL8197F_DESC_OWN))
			ring->head = hw;

		idx = ring->head;
		desc = &ring->desc[idx];
		opts1 = desc->opts1;
		if (opts1 & RTL8197F_DESC_OWN)
			return -EAGAIN;
		rmb();

		opts2 = desc->opts2;
		len = opts2 & RTL8197F_RX_LEN_MASK;

		if (len < RTL8197F_ETH_FCS_LEN ||
		    len - RTL8197F_ETH_FCS_LEN > RTL8197F_RX_BUF_SIZE ||
		    (opts1 & (RTL8197F_RX_CRC_ERR | RTL8197F_RX_FAE))) {
			rtl8197f_rx_refill(priv, idx);
			ring->head = (idx + 1) % ring->size;
			continue;
		}

		len -= RTL8197F_ETH_FCS_LEN;
		if (!len) {
			rtl8197f_rx_refill(priv, idx);
			ring->head = (idx + 1) % ring->size;
			continue;
		}

		slot = (u8 *)ring->bounce + idx * RTL8197F_RX_BUF_SIZE;
		if (len >= ETH_HLEN + RTL8197F_DSA_TAG_LEN &&
		    slot[12] == 0x88 && slot[13] == 0x99 &&
		    slot[14] == 0x04) {
			memmove(slot + 12, slot + 20,
				len - 12 - RTL8197F_DSA_TAG_LEN);
			len -= RTL8197F_DSA_TAG_LEN;
		}

		*packetp = slot;
		return len;
	}

	return -EAGAIN;
}

static int rtl8197f_eth_free_pkt(struct udevice *dev, uchar *packet,
				 int length)
{
	struct rtl8197f_eth_priv *priv = dev_get_priv(dev);
	struct rtl8197f_ring *ring = &priv->rx;
	unsigned int idx = ring->head;

	rtl8197f_rx_refill(priv, idx);
	ring->head = (idx + 1) % ring->size;
	return 0;
}

static int rtl8197f_eth_write_hwaddr(struct udevice *dev)
{
	struct eth_pdata *pdata = dev_get_plat(dev);
	struct rtl8197f_eth_priv *priv = dev_get_priv(dev);

	memcpy(priv->mac_addr, pdata->enetaddr, ETH_ALEN);
	if (priv->core_ready)
		return rtl8197f_intsw_l2_cpu(priv, priv->mac_addr, 0);
	return 0;
}

/* ------------------------------------------------------------------ */
/* Probe                                                               */
/* ------------------------------------------------------------------ */

static int rtl8197f_read_flash_mac(u8 *mac)
{
	struct udevice *flash;
	int ret;

	ret = spi_flash_probe_bus_cs(0, 0, &flash);
	if (ret)
		return ret;
	ret = spi_flash_read_dm(flash, 0x20007, ETH_ALEN, mac);
	if (ret)
		return ret;
	if (!is_valid_ethaddr(mac))
		return -EINVAL;
	if (mac[0] == 0x00)
		mac[0] = 0x02;
	return 0;
}

static int rtl8197f_eth_probe(struct udevice *dev)
{
	struct eth_pdata *pdata = dev_get_plat(dev);
	struct rtl8197f_eth_priv *priv = dev_get_priv(dev);
	fdt_addr_t mac_addr, sw_addr;
	u8 fallback[ETH_ALEN] = { 0x02, 0x70, 0x22, 0x00, 0x00, 0x01 };
	int ret;

	memset(priv, 0, sizeof(*priv));
	rtl8197f_soc_eth_init();

	mac_addr = dev_read_addr_name(dev, "mac");
	sw_addr = dev_read_addr_name(dev, "switch");
	if (mac_addr == FDT_ADDR_T_NONE || sw_addr == FDT_ADDR_T_NONE) {
		printf("RTL8197F ETH: missing reg resources\n");
		return -EINVAL;
	}
	priv->mac = map_physmem(mac_addr, 0x200, MAP_NOCACHE);
	priv->sw = map_physmem(sw_addr, 0x10000, MAP_NOCACHE);
	priv->gpio0 = map_physmem(RTL8197F_GPIO0_BASE, 0x1c, MAP_NOCACHE);
	priv->gpio1 = map_physmem(RTL8197F_GPIO1_BASE, 0x1c, MAP_NOCACHE);
	priv->smi.gpio0 = priv->gpio0;
	priv->smi.mdc = 25;
	priv->smi.mdio = 31;
	pdata->iobase = mac_addr;

	ret = rtl8197f_read_flash_mac(pdata->enetaddr);
	if (ret) {
		printf("RTL8197F ETH: flash MAC read failed (%d), using fallback\n",
		       ret);
		memcpy(pdata->enetaddr, fallback, ETH_ALEN);
	}

	ret = rtl8365mb_switch_init(priv);
	if (ret) {
		printf("RTL8365MB: initialization failed: %d\n", ret);
		return ret;
	}

	printf("ETH: RTL8197F MAC %pM\n", pdata->enetaddr);
	return 0;
}

static int rtl8197f_eth_remove(struct udevice *dev)
{
	struct rtl8197f_eth_priv *priv = dev_get_priv(dev);

	rtl8197f_eth_stop(dev);
	rtl8197f_free_rings(priv);
	return 0;
}

static const struct eth_ops rtl8197f_eth_ops = {
	.start		= rtl8197f_eth_start,
	.send		= rtl8197f_eth_send,
	.recv		= rtl8197f_eth_recv,
	.free_pkt	= rtl8197f_eth_free_pkt,
	.stop		= rtl8197f_eth_stop,
	.write_hwaddr	= rtl8197f_eth_write_hwaddr,
};

static const struct udevice_id rtl8197f_eth_ids[] = {
	{ .compatible = "realtek,rtl8197f-eth" },
	{ }
};

U_BOOT_DRIVER(eth_rtl8197f) = {
	.name		= "eth_rtl8197f",
	.id		= UCLASS_ETH,
	.of_match	= rtl8197f_eth_ids,
	.probe		= rtl8197f_eth_probe,
	.remove		= rtl8197f_eth_remove,
	.ops		= &rtl8197f_eth_ops,
	.priv_auto	= sizeof(struct rtl8197f_eth_priv),
	.plat_auto	= sizeof(struct eth_pdata),
	.flags		= DM_FLAG_ALLOC_PRIV_DMA,
};
