// SPDX-License-Identifier: GPL-2.0+
/*
 * Realtek RTL8197F Sheipa SPI NOR controller driver.
 *
 * The controller is a DesignWare SSI variant with a 32-entry data FIFO.
 * Commands, addresses and data are pushed through the FIFO and a transfer
 * completes when the busy bit in the status register clears.  Only
 * standard single-bit SPI transfers are supported here.
 */

#include <dm.h>
#include <errno.h>
#include <spi.h>
#include <spi-mem.h>
#include <asm/io.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include <time.h>

#define SHEIPA_REG_CTRLR0		0x000
#define SHEIPA_REG_CTRLR1		0x004
#define SHEIPA_REG_SSIENR		0x008
#define SHEIPA_REG_SER			0x010
#define SHEIPA_REG_BAUDR		0x014
#define SHEIPA_REG_SR			0x028
#define SHEIPA_REG_DR			0x060
#define SHEIPA_REG_FBAUDR		0x114
#define SHEIPA_REG_ADDR_LENGTH		0x118
#define SHEIPA_REG_AUTO_LENGTH		0x11c

#define SHEIPA_CTRLR0_DFS		GENMASK(3, 0)
#define SHEIPA_CTRLR0_FRF		GENMASK(5, 4)
#define SHEIPA_CTRLR0_TMOD		GENMASK(9, 8)
#define SHEIPA_CTRLR0_ADDR_CH		GENMASK(17, 16)
#define SHEIPA_CTRLR0_DATA_CH		GENMASK(19, 18)

#define SHEIPA_CTRLR0_DFS_8BIT		7
#define SHEIPA_CTRLR0_FRF_STANDARD	0
#define SHEIPA_CTRLR0_TMOD_TX		0
#define SHEIPA_CTRLR0_TMOD_RX		3

#define SHEIPA_SR_BUSY			BIT(0)

/*
 * The dummy cycle counter runs at the base clock while the value derived
 * from the SPI operation is expressed in serial clock cycles.  The counter
 * starts two base clocks before the address ends.
 */
#define SHEIPA_DUMMY_BASE		2
#define SHEIPA_AUTO_LEN_DUM		GENMASK(15, 0)

#define SHEIPA_ADDR_LEN_4		4

/* The FIFO holds 32 frames; leave room for command and address frames. */
#define SHEIPA_MAX_READ			64
#define SHEIPA_MAX_WRITE		32

#define SHEIPA_XFER_TIMEOUT_US		100000
#define SHEIPA_FLASH_TIMEOUT_US		1000000

#define SHEIPA_OP_RDSR			0x05
#define SHEIPA_OP_WREN			0x06

struct rtl819x_sheipa_priv {
	void __iomem *base;
	u32 max_freq;
	u32 cur_freq;
	u32 div;
};

static void sheipa_write(struct rtl819x_sheipa_priv *priv, u32 reg, u32 val)
{
	writel(val, priv->base + reg);
}

static u32 sheipa_read(struct rtl819x_sheipa_priv *priv, u32 reg)
{
	return readl(priv->base + reg);
}

static void sheipa_disable(struct rtl819x_sheipa_priv *priv)
{
	sheipa_write(priv, SHEIPA_REG_SSIENR, 0);
}

static void sheipa_enable(struct rtl819x_sheipa_priv *priv)
{
	sheipa_write(priv, SHEIPA_REG_SSIENR, 1);
}

static int sheipa_wait_idle(struct rtl819x_sheipa_priv *priv)
{
	unsigned long start = timer_get_us();

	while (sheipa_read(priv, SHEIPA_REG_SR) & SHEIPA_SR_BUSY) {
		if (timer_get_us() - start > SHEIPA_XFER_TIMEOUT_US)
			return -ETIMEDOUT;
		udelay(1);
	}

	return 0;
}

static void sheipa_set_mode(struct rtl819x_sheipa_priv *priv, u32 tmod)
{
	u32 val = sheipa_read(priv, SHEIPA_REG_CTRLR0);

	val &= ~(SHEIPA_CTRLR0_TMOD | SHEIPA_CTRLR0_ADDR_CH |
		 SHEIPA_CTRLR0_DATA_CH);
	val |= FIELD_PREP(SHEIPA_CTRLR0_TMOD, tmod);
	sheipa_write(priv, SHEIPA_REG_CTRLR0, val);
}

static void sheipa_set_speed(struct rtl819x_sheipa_priv *priv, u32 speed_hz)
{
	u32 div;

	if (!speed_hz || speed_hz > priv->max_freq)
		speed_hz = priv->max_freq;

	div = DIV_ROUND_UP(priv->max_freq, speed_hz);
	div = clamp(div, 2U, 0xffffU);

	sheipa_write(priv, SHEIPA_REG_BAUDR, div);
	sheipa_write(priv, SHEIPA_REG_FBAUDR, div);

	priv->div = div;
	priv->cur_freq = priv->max_freq / div;
}

static int sheipa_set_dummy_cycles(struct rtl819x_sheipa_priv *priv,
				   unsigned int cycles)
{
	u32 dum = priv->div * cycles * 2 + SHEIPA_DUMMY_BASE;
	u32 val;

	if (dum > FIELD_MAX(SHEIPA_AUTO_LEN_DUM))
		return -EINVAL;

	val = sheipa_read(priv, SHEIPA_REG_AUTO_LENGTH);
	val &= ~SHEIPA_AUTO_LEN_DUM;
	val |= dum;
	sheipa_write(priv, SHEIPA_REG_AUTO_LENGTH, val);

	return 0;
}

static void sheipa_push_data(struct rtl819x_sheipa_priv *priv, const u8 *buf,
			     unsigned int len)
{
	unsigned int i;

	for (i = 0; i + 4 <= len; i += 4) {
		u32 val = buf[i] | (buf[i + 1] << 8) |
			  (buf[i + 2] << 16) | (buf[i + 3] << 24);

		writel(val, priv->base + SHEIPA_REG_DR);
	}
	for (; i < len; i++)
		writeb(buf[i], priv->base + SHEIPA_REG_DR);
}

static void sheipa_pull_data(struct rtl819x_sheipa_priv *priv, u8 *buf,
			     unsigned int len)
{
	unsigned int i;

	for (i = 0; i + 4 <= len; i += 4) {
		u32 val = readl(priv->base + SHEIPA_REG_DR);

		buf[i] = val;
		buf[i + 1] = val >> 8;
		buf[i + 2] = val >> 16;
		buf[i + 3] = val >> 24;
	}
	for (; i < len; i++)
		buf[i] = readb(priv->base + SHEIPA_REG_DR);
}

static void sheipa_push_cmd_addr(struct rtl819x_sheipa_priv *priv, u8 opcode,
				 u32 addr, unsigned int addr_len)
{
	int i;

	sheipa_write(priv, SHEIPA_REG_ADDR_LENGTH, addr_len);
	writeb(opcode, priv->base + SHEIPA_REG_DR);
	for (i = addr_len - 1; i >= 0; i--)
		writeb((addr >> (8 * i)) & 0xff, priv->base + SHEIPA_REG_DR);
}

static int sheipa_send_cmd(struct rtl819x_sheipa_priv *priv, u8 opcode)
{
	sheipa_disable(priv);
	sheipa_set_mode(priv, SHEIPA_CTRLR0_TMOD_TX);
	writeb(opcode, priv->base + SHEIPA_REG_DR);
	sheipa_enable(priv);

	return sheipa_wait_idle(priv);
}

static int sheipa_recv(struct rtl819x_sheipa_priv *priv, u8 opcode,
		       unsigned int cycles, u8 *buf, unsigned int len)
{
	int ret;

	sheipa_disable(priv);
	sheipa_set_mode(priv, SHEIPA_CTRLR0_TMOD_RX);
	ret = sheipa_set_dummy_cycles(priv, cycles);
	if (ret)
		return ret;

	writeb(opcode, priv->base + SHEIPA_REG_DR);
	sheipa_write(priv, SHEIPA_REG_CTRLR1, len);
	sheipa_enable(priv);

	ret = sheipa_wait_idle(priv);
	if (ret)
		return ret;

	sheipa_pull_data(priv, buf, len);

	return 0;
}

static int sheipa_wait_flash_ready(struct rtl819x_sheipa_priv *priv)
{
	unsigned long start = timer_get_us();
	u8 sr;

	for (;;) {
		int ret;

		ret = sheipa_recv(priv, SHEIPA_OP_RDSR, 0, &sr, 1);
		if (ret)
			return ret;
		if (!(sr & 0x1))
			return 0;
		if (timer_get_us() - start > SHEIPA_FLASH_TIMEOUT_US)
			return -ETIMEDOUT;
		udelay(50);
	}
}

static unsigned int sheipa_dummy_cycles(const struct spi_mem_op *op)
{
	if (!op->dummy.nbytes)
		return 0;

	return op->dummy.nbytes * 8 / op->dummy.buswidth;
}

static int sheipa_mem_read(struct rtl819x_sheipa_priv *priv,
			   const struct spi_mem_op *op)
{
	unsigned int cycles = sheipa_dummy_cycles(op);
	unsigned int len = op->data.nbytes;
	u8 *buf = op->data.buf.in;
	u32 addr = op->addr.val;
	int ret;

	while (len) {
		unsigned int chunk = min_t(unsigned int, len, SHEIPA_MAX_READ);

		sheipa_disable(priv);
		sheipa_set_mode(priv, SHEIPA_CTRLR0_TMOD_RX);
		ret = sheipa_set_dummy_cycles(priv, cycles);
		if (ret)
			return ret;

		sheipa_push_cmd_addr(priv, op->cmd.opcode, addr,
				     op->addr.nbytes);
		sheipa_write(priv, SHEIPA_REG_CTRLR1, chunk);
		sheipa_enable(priv);

		ret = sheipa_wait_idle(priv);
		if (ret)
			return ret;

		sheipa_pull_data(priv, buf, chunk);

		buf += chunk;
		addr += chunk;
		len -= chunk;
	}

	return 0;
}

static int sheipa_mem_write(struct rtl819x_sheipa_priv *priv,
			    const struct spi_mem_op *op)
{
	unsigned int len = op->data.nbytes;
	const u8 *buf = op->data.buf.out;
	u32 addr = op->addr.val;
	int ret;

	while (len) {
		unsigned int chunk = min_t(unsigned int, len, SHEIPA_MAX_WRITE);

		ret = sheipa_send_cmd(priv, SHEIPA_OP_WREN);
		if (ret)
			return ret;

		sheipa_disable(priv);
		sheipa_set_mode(priv, SHEIPA_CTRLR0_TMOD_TX);
		sheipa_push_cmd_addr(priv, op->cmd.opcode, addr,
				     op->addr.nbytes);
		sheipa_push_data(priv, buf, chunk);
		sheipa_enable(priv);

		ret = sheipa_wait_idle(priv);
		if (ret)
			return ret;

		ret = sheipa_wait_flash_ready(priv);
		if (ret)
			return ret;

		buf += chunk;
		addr += chunk;
		len -= chunk;
	}

	return 0;
}

static int sheipa_mem_erase(struct rtl819x_sheipa_priv *priv,
			    const struct spi_mem_op *op)
{
	int ret;

	sheipa_disable(priv);
	sheipa_set_mode(priv, SHEIPA_CTRLR0_TMOD_TX);
	sheipa_push_cmd_addr(priv, op->cmd.opcode, op->addr.val,
			     op->addr.nbytes);
	sheipa_enable(priv);

	ret = sheipa_wait_idle(priv);
	if (ret)
		return ret;

	return sheipa_wait_flash_ready(priv);
}

static int sheipa_mem_write_reg(struct rtl819x_sheipa_priv *priv,
				const struct spi_mem_op *op)
{
	u32 saved = sheipa_read(priv, SHEIPA_REG_ADDR_LENGTH);
	int ret;

	sheipa_disable(priv);
	sheipa_set_mode(priv, SHEIPA_CTRLR0_TMOD_TX);
	sheipa_write(priv, SHEIPA_REG_ADDR_LENGTH, 1);
	writeb(op->cmd.opcode, priv->base + SHEIPA_REG_DR);
	sheipa_push_data(priv, op->data.buf.out, op->data.nbytes);
	sheipa_enable(priv);

	ret = sheipa_wait_idle(priv);
	sheipa_write(priv, SHEIPA_REG_ADDR_LENGTH, saved);
	if (ret)
		return ret;

	return sheipa_wait_flash_ready(priv);
}

static bool sheipa_spi_supports_op(struct spi_slave *slave,
				   const struct spi_mem_op *op)
{
	if (!spi_mem_default_supports_op(slave, op))
		return false;

	if (op->cmd.buswidth != 1)
		return false;
	if (op->addr.nbytes && op->addr.buswidth != 1)
		return false;
	if (op->dummy.nbytes && op->dummy.buswidth != 1)
		return false;
	if (op->data.nbytes && op->data.buswidth != 1)
		return false;

	if (op->addr.nbytes > SHEIPA_ADDR_LEN_4 || op->dummy.nbytes > 4)
		return false;

	return true;
}

static int sheipa_spi_exec_op(struct spi_slave *slave,
			      const struct spi_mem_op *op)
{
	struct udevice *bus = dev_get_parent(slave->dev);
	struct rtl819x_sheipa_priv *priv = dev_get_priv(bus);
	u32 speed_hz = slave->max_hz;

	if (speed_hz && speed_hz != priv->cur_freq) {
		sheipa_disable(priv);
		sheipa_set_speed(priv, speed_hz);
	}

	if (!op->addr.nbytes) {
		if (!op->data.nbytes)
			return sheipa_send_cmd(priv, op->cmd.opcode);
		if (op->data.dir == SPI_MEM_DATA_IN)
			return sheipa_recv(priv, op->cmd.opcode,
					   sheipa_dummy_cycles(op),
					   op->data.buf.in, op->data.nbytes);
		return sheipa_mem_write_reg(priv, op);
	}

	if (!op->data.nbytes)
		return sheipa_mem_erase(priv, op);
	if (op->data.dir == SPI_MEM_DATA_IN)
		return sheipa_mem_read(priv, op);

	return sheipa_mem_write(priv, op);
}

static int sheipa_spi_set_speed(struct udevice *bus, uint speed)
{
	struct rtl819x_sheipa_priv *priv = dev_get_priv(bus);

	sheipa_disable(priv);
	sheipa_set_speed(priv, speed);
	sheipa_enable(priv);

	return 0;
}

static int sheipa_spi_set_mode(struct udevice *bus, uint mode)
{
	if (mode & (SPI_CPOL | SPI_CPHA))
		return -EINVAL;

	return 0;
}

static const struct spi_controller_mem_ops sheipa_spi_mem_ops = {
	.supports_op	= sheipa_spi_supports_op,
	.exec_op	= sheipa_spi_exec_op,
};

static const struct dm_spi_ops sheipa_spi_ops = {
	.mem_ops	= &sheipa_spi_mem_ops,
	.set_speed	= sheipa_spi_set_speed,
	.set_mode	= sheipa_spi_set_mode,
};

static int sheipa_spi_probe(struct udevice *bus)
{
	struct rtl819x_sheipa_priv *priv = dev_get_priv(bus);
	fdt_addr_t addr;
	u32 val;

	addr = dev_read_addr(bus);
	if (addr == FDT_ADDR_T_NONE)
		return -EINVAL;

	priv->base = map_physmem(addr, 0x1000, MAP_NOCACHE);
	priv->max_freq = dev_read_u32_default(bus, "clock-frequency",
					      100000000);
	if (!priv->max_freq)
		return -EINVAL;

	sheipa_disable(priv);

	/* Standard single-bit SPI, 8-bit frames, one chip select. */
	val = sheipa_read(priv, SHEIPA_REG_CTRLR0);
	val &= ~(SHEIPA_CTRLR0_DFS | SHEIPA_CTRLR0_FRF);
	val |= FIELD_PREP(SHEIPA_CTRLR0_DFS, SHEIPA_CTRLR0_DFS_8BIT) |
	       FIELD_PREP(SHEIPA_CTRLR0_FRF, SHEIPA_CTRLR0_FRF_STANDARD);
	sheipa_write(priv, SHEIPA_REG_CTRLR0, val);
	sheipa_write(priv, SHEIPA_REG_SER, 1);

	sheipa_set_speed(priv, priv->max_freq);
	sheipa_enable(priv);

	return 0;
}

static const struct udevice_id sheipa_spi_ids[] = {
	{ .compatible = "realtek,sheipa-spi" },
	{ }
};

U_BOOT_DRIVER(rtl819x_sheipa_spi) = {
	.name		= "rtl819x_sheipa_spi",
	.id		= UCLASS_SPI,
	.of_match	= sheipa_spi_ids,
	.ops		= &sheipa_spi_ops,
	.priv_auto	= sizeof(struct rtl819x_sheipa_priv),
	.probe		= sheipa_spi_probe,
};
