/* Copyright (c) 2026, A64Core Contributors. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

ENTRY(_start)

SECTIONS
{
  . = 0x0;
  _image_start = .;

  .header : {
    KEEP(*(.header))
  }

  . = ALIGN(64);
  .text : {
    KEEP(*(.text.entry))
    *(.text .text.*)
  }

  . = ALIGN(4096);
  .rodata : {
    *(.rodata .rodata.*)
  }

  . = ALIGN(4096);
  .data : {
    *(.data .data.*)
    . = ALIGN(8);
  }
  _image_end = .;

  . = ALIGN(4096);
  .bss (NOLOAD) : {
    __bss_start = .;
    __dma_bss_start = .;
    *(.bss.dma .bss.dma.*)
    . = ALIGN(4096);
    __dma_bss_end = .;
    *(.bss .bss.*)
    *(COMMON)
    . = ALIGN(16);
    __bss_end = .;

    . = ALIGN(4096);
    _el2_stacks_bottom = .;
    . += (16 * 0x4000); /* 16 x 16 KiB per-CPU EL2 stacks */
    _el2_stacks_top = .;
    _el2_stack_top = _el2_stacks_bottom + 0x4000;
  }

  . = ALIGN(0x4000);
  _mem_end = .;

  _entry_offset = _start - _image_start;
  _image_size   = _image_end - _image_start;
  _mem_size     = _mem_end - _image_start;

  /DISCARD/ : {
    *(.comment)
    *(.eh_frame*)
    *(.note*)
  }
}

ASSERT(SIZEOF(.got) == 0, "A64CoreMonitor must be position-independent without GOT entries")
ASSERT((el2_vectors_end - el2_vectors) == 0x800, "el2_vectors table must be exactly 0x800 bytes")
