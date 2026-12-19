/* SPDX-License-Identifier: GPL-2.0+ */

/*
 * The SPL runs from on-chip SRAM at 0x9fe00000.  The first bytes are a
 * position-independent copy stub which is executed from the reset/XIP
 * address and copies the rest of this image to SRAM before jumping here.
 */
MEMORY { .spl_mem : ORIGIN = IMAGE_TEXT_BASE, LENGTH = IMAGE_MAX_SIZE }
MEMORY { .bss_mem : ORIGIN = 0x9fe03000, LENGTH = 0x400 }

OUTPUT_ARCH(mips)
ENTRY(_start)
SECTIONS
{
	. = 0x00000000;

	. = ALIGN(4);
	.text : {
		__text_start = .;
		KEEP(*(.text.start))
		*(EXCLUDE_FILE(*start.o) .text*)
		__text_end = .;
	} > .spl_mem

	. = ALIGN(4);
	.rodata : {
		*(SORT_BY_ALIGNMENT(SORT_BY_NAME(.rodata*)))
	} > .spl_mem

	. = ALIGN(4);
	.data : {
		*(SORT_BY_ALIGNMENT(.data*))
		*(SORT_BY_ALIGNMENT(.sdata*))
	} > .spl_mem

	. = ALIGN(4);
	__u_boot_list : {
		KEEP(*(SORT(__u_boot_list*)));
	} > .spl_mem

	. = ALIGN(4);
	__image_copy_end = .;
	__image_copy_len = __image_copy_end - __text_start;
	_image_binary_end = .;

	.bss (NOLOAD) : {
		__bss_start = .;
		*(.bss*)
		*(.sbss*)
		*(COMMON)
		. = ALIGN(4);
		__bss_end = .;
	} > .bss_mem

	/DISCARD/ : {
		*(.MIPS.abiflags)
		*(.MIPS.options)
		*(.options)
		*(.pdr)
		*(.reginfo)
		*(.eh_frame)
		*(.mdebug*)
		*(.comment)
		*(.debug*)
	}
}

ASSERT(__image_copy_len % 4 == 0,
       "SPL copy length must be 4-byte aligned");
ASSERT(__image_copy_len <= 0x2000,
       "SPL image exceeds SRAM copy area before BSS");
ASSERT(__bss_end <= 0x9fe03400, "SPL BSS overflow");
