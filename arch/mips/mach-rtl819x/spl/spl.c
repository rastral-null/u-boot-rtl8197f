// SPDX-License-Identifier: GPL-2.0+
/*
 * Minimal RTL8197F SPL: early clock/reset setup, DDR2-533 initialization
 * and FIT load/jump to main U-Boot stored at flash offset 0x30000.
 */

#include <config.h>
#include <asm/io.h>
#include <mach/rtl8197f.h>

#define SPL_UART_BASE		RTL8197F_UART0_KSEG1

static void spl_uart_init(void)
{
	/* NS16550 at 38400 baud, 100 MHz clock (divisor 163). */
	writel(0x00, (void __iomem *)(SPL_UART_BASE + 0x04)); /* IER */
	writel(0x03, (void __iomem *)(SPL_UART_BASE + 0x10)); /* MCR */
	writel(0x07, (void __iomem *)(SPL_UART_BASE + 0x08)); /* FCR */
	writel(0x83, (void __iomem *)(SPL_UART_BASE + 0x0c)); /* LCR */
	writel(163,  (void __iomem *)(SPL_UART_BASE + 0x00)); /* DLL */
	writel(0x00, (void __iomem *)(SPL_UART_BASE + 0x04)); /* DLM */
	writel(0x03, (void __iomem *)(SPL_UART_BASE + 0x0c)); /* LCR */
}

static void spl_putc(char c)
{
	if (c == '\n') {
		while (!(readl((void __iomem *)(SPL_UART_BASE + 0x14)) &
			 0x20))
			;
		writel('\r', (void __iomem *)(SPL_UART_BASE + 0x00));
	}
	while (!(readl((void __iomem *)(SPL_UART_BASE + 0x14)) & 0x20))
		;
	writel((u32)(unsigned char)c, (void __iomem *)(SPL_UART_BASE + 0x00));
}

static void spl_puts(const char *s)
{
	while (*s)
		spl_putc(*s++);
}

static void spl_uart_flush(void)
{
	while (!(readl((void __iomem *)(SPL_UART_BASE + 0x14)) & 0x40))
		;
}

static void __noreturn spl_reset(void)
{
	spl_uart_flush();
	writel(0, (void __iomem *)(RTL8197F_SYS_KSEG1 + 0x311c));
	for (;;)
		__asm__ __volatile__("nop");
}

static void spl_puthex(u32 val)
{
	static const char hex[] = "0123456789abcdef";
	int shift;

	for (shift = 28; shift >= 0; shift -= 4)
		spl_putc(hex[(val >> shift) & 0xf]);
}

#ifdef CONFIG_RTL8197F_SPL_TEST
static u32 spl_crc32(const void *buf, u32 len)
{
	const u8 *p = buf;
	u32 crc = 0xffffffff;
	u32 i;
	int bit;

	for (i = 0; i < len; i++) {
		crc ^= p[i];
		for (bit = 0; bit < 8; bit++)
			crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320 : 0);
	}
	return crc ^ 0xffffffff;
}

static int spl_dram_test(void)
{
	static const u32 offsets[] = {
		0x00000000, 0x02000000, 0x07fff000
	};
	unsigned int i;

	for (i = 0; i < 3; i++) {
		volatile u32 *p = (volatile u32 *)(0xa0000000UL +
						   offsets[i]);
		u32 pattern = 0x5a000000 | (i << 16) | 0x1234;
		u32 a, b;

		*p = pattern;
		*(p + 1) = ~pattern;
		a = *p;
		b = *(p + 1);
		if (a != pattern || b != ~pattern) {
			spl_puts("off ");
			spl_puthex(offsets[i]);
			spl_puts(" got ");
			spl_puthex(a);
			spl_puts(" ");
			spl_puthex(b);
			spl_puts(" want ");
			spl_puthex(pattern);
			spl_puts(" ");
			spl_puthex(~pattern);
			spl_puts("\r\n");
			return -1;
		}
	}
	return 0;
}
#endif

static void __noreturn __maybe_unused spl_halt(void)
{
	for (;;)
		__asm__ __volatile__("nop");
}

static u32 spl_be32(const u8 *p)
{
	return ((u32)p[0] << 24) | ((u32)p[1] << 16) |
	       ((u32)p[2] << 8) | (u32)p[3];
}

static int spl_fdt_name_is_data(const u8 *strings, u32 size, u32 nameoff)
{
	const u8 want[] = { 'd', 'a', 't', 'a', '\0' };
	u32 i;

	if (nameoff >= size || size - nameoff < sizeof(want))
		return 0;
	for (i = 0; i < sizeof(want); i++) {
		if (strings[nameoff + i] != want[i])
			return 0;
	}
	return 1;
}

/*
 * Minimal FIT/FDT parser for the single uncompressed U-Boot image stored at
 * flash offset 0x30000.  No libfdt is linked into the SPL; the structure
 * block is walked directly and the "data" property is copied to
 * CONFIG_TEXT_BASE.  Returns the copied size, or 0 on error.
 */
static u32 spl_copy_fit_uboot(void)
{
	const u8 *base = (const u8 *)(RTL8197F_FLASH_WIN_KSEG1 +
				      RTL8197F_UBOOT_FLASH_OFFSET);
	u32 totalsize, off_struct, off_strings, size_strings, size_struct;
	const u8 *p, *end;
	u32 i;

	if (spl_be32(base) != 0xd00dfeed)
		return 0;
	totalsize = spl_be32(base + 4);
	off_struct = spl_be32(base + 8);
	off_strings = spl_be32(base + 12);
	size_strings = spl_be32(base + 32);
	size_struct = spl_be32(base + 36);

	if (totalsize < 40 || totalsize > RTL8197F_UBOOT_COPY_SIZE ||
	    off_struct < 40 || off_struct >= totalsize ||
	    off_strings < 40 || off_strings >= totalsize ||
	    size_strings > totalsize - off_strings ||
	    size_struct > totalsize - off_struct)
		return 0;

	p = base + off_struct;
	end = p + size_struct;
	while (p + 4 <= end) {
		u32 token = spl_be32(p);

		p += 4;
		if (token == 4) {		/* FDT_NOP */
			continue;
		} else if (token == 9) {	/* FDT_END */
			break;
		} else if (token == 1) {	/* FDT_BEGIN_NODE */
			while (p < end && *p)
				p++;
			if (p >= end)
				return 0;
			p++;
			p = (const u8 *)(((ulong)p + 3) & ~3UL);
			continue;
		} else if (token == 2) {	/* FDT_END_NODE */
			continue;
		} else if (token == 3) {	/* FDT_PROP */
			u32 len, nameoff;
			const u8 *data, *strings;
			u32 dst_phys;
			u8 *dst;

			if (p + 8 > end)
				return 0;
			len = spl_be32(p);
			nameoff = spl_be32(p + 4);
			p += 8;
			if (len > (u32)(end - p))
				return 0;
			data = p;
			strings = base + off_strings;
			if (spl_fdt_name_is_data(strings, size_strings, nameoff)) {
				if (len > RTL8197F_UBOOT_COPY_SIZE || !len)
					return 0;
				dst_phys = (u32)CONFIG_TEXT_BASE - 0x80000000UL;
				dst = (u8 *)(0xa0000000UL + dst_phys);
				for (i = 0; i + 4 <= len; i += 4) {
					u32 v = readl((const void __iomem *)(data + i));
					writel(v, (void __iomem *)(dst + i));
				}
				for (; i < len; i++)
					dst[i] = data[i];
				__asm__ __volatile__("sync" ::: "memory");
				return len;
			}
			p += (len + 3) & ~3U;
			if (p > end)
				return 0;
			continue;
		} else {
			return 0;
		}
	}
	return 0;
}

void spl_main(void)
{
	rtl8197f_early_sys_init();
	spl_uart_init();
	spl_puts("\r\nRTL8197F SPL\r\n");

	rtl8197f_pre_ddr();

	spl_puts("DDR2 init... ");
	if (rtl8197f_ddrc_init()) {
		spl_puts("FAILED\r\n");
		spl_reset();
	}
	spl_puts("OK\r\n");

#ifdef CONFIG_RTL8197F_SPL_TEST
	spl_puts("DRAM test: ");
	if (spl_dram_test()) {
		spl_puts("FAILED\r\n");
		spl_reset();
	}
	spl_puts("OK\r\n");

	{
		u32 len = spl_copy_fit_uboot();

		spl_puts("FIT load: ");
		if (!len) {
			spl_puts("FAILED\r\n");
			spl_reset();
		}
		spl_puthex(len);
		spl_puts(" bytes, first word: ");
		spl_puthex(readl((void __iomem *)(u32)CONFIG_TEXT_BASE));
		spl_puts(", CRC32: ");
		spl_puthex(spl_crc32((const void *)(u32)CONFIG_TEXT_BASE, len));
		spl_puts("\r\nSPL test done, resetting\r\n");
		spl_reset();
	}
#else
	{
		u32 len = spl_copy_fit_uboot();

		if (!len) {
			spl_puts("U-Boot FIT load FAILED\r\n");
			spl_reset();
		}
		spl_puts("Loaded U-Boot FIT (");
		spl_puthex(len);
		spl_puts(" bytes), jumping to ");
		spl_puthex((u32)CONFIG_TEXT_BASE);
		spl_puts("\r\n");
	}

	{
		typedef void (*entry_fn_t)(void);
		entry_fn_t entry = (entry_fn_t)(ulong)CONFIG_TEXT_BASE;

		entry();
	}
	spl_halt();
#endif
}
