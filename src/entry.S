/* Copyright (c) 2026, A64Core Contributors. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "monitor_abi.h"

.section .header, "a"
.align 3
.global monitor_image_header
monitor_image_header:
  .word AC_MONITOR_IMAGE_MAGIC
  .word AC_MONITOR_IMAGE_VERSION
  .word AC_MONITOR_HEADER_SIZE
  .word _entry_offset
  .quad _image_size
  .quad _mem_size
  .quad 0
  .quad 0
  .quad 0
  .quad 0

.section .text.entry, "ax"
.align 2
.global _start
_start:
  msr daifset, #0xf
  mov x19, x0

  /* Set up boot EL2 stack (PC-relative, position-independent). */
  adrp x1, _el2_stack_top
  add  x1, x1, :lo12:_el2_stack_top
  mov  sp, x1

  /* Clean and invalidate monitor memory before writing BSS / enabling EL2 D-cache. */
  adrp x1, _image_start
  add  x1, x1, :lo12:_image_start
  adrp x2, _mem_end
  add  x2, x2, :lo12:_mem_end
0:
  cmp  x1, x2
  b.hs 4f
  dc   civac, x1
  add  x1, x1, #64
  b    0b
4:
  dsb  sy

  /* Zero .bss (including .bss.dma). */
  adrp x1, __bss_start
  add  x1, x1, :lo12:__bss_start
  adrp x2, __bss_end
  add  x2, x2, :lo12:__bss_end
1:
  cmp  x1, x2
  b.hs 2f
  str  xzr, [x1], #8
  b    1b
2:

  /* Clear residual EL2 state left by prior firmware or SecureLaunch handover. */
  msr  vttbr_el2, xzr
  msr  vtcr_el2, xzr
  msr  mdcr_el2, xzr
  msr  cptr_el2, xzr
  msr  hstr_el2, xzr
  msr  tpidr_el2, xzr
  isb

  /* Install EL2 exception vector table. */
  adrp x1, el2_vectors
  add  x1, x1, :lo12:el2_vectors
  msr  vbar_el2, x1
  isb

  /* Invalidate I-cache and enable EL2 instruction caching (SCTLR_EL2.I=1). */
  ic   iallu
  dsb  nsh
  isb
  mrs  x1, sctlr_el2
  orr  x1, x1, #(1 << 12)
  msr  sctlr_el2, x1
  isb

  /* Enter C runtime with x0 = AC_MONITOR_HANDOFF *. */
  mov  x0, x19
  bl   monitor_main

3:
  wfe
  b    3b

/*
 * Secondary CPU EL2 entry point invoked by PSCI CPU_ON.
 * x0 = logical cpu_idx (context_id passed to PSCI_CPU_ON_64).
 */
.align 2
.global _secondary_entry
_secondary_entry:
  msr  daifset, #0xf
  and  x19, x0, #0xf

  /* Assign dedicated 16 KiB EL2 stack for cpu_idx: _el2_stacks_bottom + (cpu_idx + 1) * 0x4000. */
  add  x1, x19, #1
  lsl  x1, x1, #14
  adrp x2, _el2_stacks_bottom
  add  x2, x2, :lo12:_el2_stacks_bottom
  add  sp, x2, x1

  /* Clear residual EL2 state before enabling Stage-1 MMU and installing vectors. */
  msr  vttbr_el2, xzr
  msr  vtcr_el2, xzr
  msr  mdcr_el2, xzr
  msr  cptr_el2, xzr
  msr  hstr_el2, xzr
  msr  tpidr_el2, xzr
  isb

  adrp x1, el2_vectors
  add  x1, x1, :lo12:el2_vectors
  msr  vbar_el2, x1
  isb

  /* Invalidate local I-cache and enable EL2 instruction caching. */
  ic   iallu
  dsb  nsh
  isb
  mrs  x1, sctlr_el2
  orr  x1, x1, #(1 << 12)
  msr  sctlr_el2, x1
  isb

  /* Enable shared EL2 Stage-1 MMU + D-Cache before touching coherent C state or spinlocks. */
  bl   el2_mmu_enable_secondary

  mov  x0, x19
  bl   monitor_secondary_main

5:
  wfe
  b    5b
