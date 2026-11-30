/** @file
  EL2 Stage-2 1:1 identity translation tables with virtual MMIO aperture carveout.

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#include "monitor.h"

/*
 * Stage-2 4 KiB granule block descriptor attributes for 1:1 passthrough:
 *  - Bits [1:0]   = 0b01 (Block descriptor)
 *  - Bits [5:2]   = 0b1111 (Normal Outer WB + Inner WB; Stage-1 Device overrides cleanly)
 *  - Bits [7:6]   = 0b11 (S2AP Read + Write)
 *  - Bits [9:8]   = 0b11 (Inner Shareable)
 *  - Bit  [10]    = 1    (Access Flag)
 *  - Bits [54:53] = 0b00 (Executable at EL1/EL0)
 */
#define S2_DESC_BLOCK  0x00000000000007FDULL
#define S2_DESC_TABLE  0x0000000000000003ULL
#define S2_L1_ENTRIES  1024U /* 2 concatenated 4 KiB pages = 1 TiB (40-bit IPA) */
#define S2_L2_ENTRIES  512U  /* 1 4 KiB page = 512 x 2 MiB blocks = 1 GiB */
#define S2_BLOCK_1G    0x40000000ULL
#define S2_BLOCK_2M    0x00200000ULL
#define S2_MAX_40B_IPA 0x10000000000ULL

static uint64_t g_s2_l1[S2_L1_ENTRIES] __attribute__ ((aligned (8192)));
static uint64_t g_s2_l2[S2_L2_ENTRIES] __attribute__ ((aligned (4096)));
static uint64_t g_s2_saved_vttbr = 0ULL;
static uint64_t g_s2_saved_vtcr  = 0ULL;
static uint32_t g_s2_enabled     = 0U;

static void
clean_invalidate_range (const void *buf, uint64_t len)
{
  uint64_t addr;
  uint64_t end;

  addr = ((uint64_t)(uintptr_t)buf) & ~63ULL;
  end  = ((uint64_t)(uintptr_t)buf) + len;
  while (addr < end) {
    __asm__ volatile ("dc civac, %0" : : "r"(addr) : "memory");
    addr += 64ULL;
  }

  __asm__ volatile ("dsb sy" : : : "memory");
}

int
stage2_init (uint64_t vmmio_base, uint64_t vmmio_size)
{
  uint64_t mmfr0;
  uint64_t pa_range;
  uint64_t t0sz;
  uint64_t l1_count;
  uint64_t max_ipa;
  uint64_t vtcr;
  uint64_t l1_idx;
  uint64_t l2_idx;
  uint64_t i;

  if ((vmmio_base == 0ULL) || (vmmio_size != S2_BLOCK_2M) || ((vmmio_base & (S2_BLOCK_2M - 1ULL)) != 0ULL)) {
    return 0;
  }

  __asm__ volatile ("mrs %0, id_aa64mmfr0_el1" : "=r"(mmfr0));
  pa_range = mmfr0 & 0xFULL;
  if (pa_range > 5ULL) {
    pa_range = 5ULL;
  }

  if (pa_range < 1ULL) {
    uart_puts ("[A64CoreMonitor] Stage-2 skipped: unsupported PARange\n");
    return 0;
  }

  if (pa_range == 1ULL) {
    t0sz     = 28ULL; /* 36-bit IPA (64 GiB) */
    l1_count = 64ULL;
    max_ipa  = 64ULL * S2_BLOCK_1G;
  } else {
    t0sz     = 24ULL; /* 40-bit IPA (1 TiB, 2 concatenated L1 pages) */
    l1_count = S2_L1_ENTRIES;
    max_ipa  = S2_MAX_40B_IPA;
  }

  if ((vmmio_base + vmmio_size) > max_ipa) {
    uart_puts ("[A64CoreMonitor] Stage-2 skipped: VirtualMmioBase exceeds IPA range\n");
    return 0;
  }

  for (i = 0ULL; i < S2_L1_ENTRIES; i++) {
    g_s2_l1[i] = (i < l1_count) ? ((i * S2_BLOCK_1G) | S2_DESC_BLOCK) : 0ULL;
  }

  l1_idx = vmmio_base >> 30;
  l2_idx = (vmmio_base >> 21) & 0x1FFULL;

  for (i = 0ULL; i < S2_L2_ENTRIES; i++) {
    if (i == l2_idx) {
      g_s2_l2[i] = 0ULL; /* Unmapped -> Stage-2 Translation Fault into EL2 */
    } else {
      g_s2_l2[i] = ((l1_idx * S2_BLOCK_1G) | (i * S2_BLOCK_2M)) | S2_DESC_BLOCK;
    }
  }

  g_s2_l1[l1_idx] = ((uint64_t)(uintptr_t)g_s2_l2) | S2_DESC_TABLE;

  clean_invalidate_range (g_s2_l1, sizeof (g_s2_l1));
  clean_invalidate_range (g_s2_l2, sizeof (g_s2_l2));

  /*
   * VTCR_EL2:
   *  - RES1  [31]    = 1
   *  - PS    [18:16] = pa_range
   *  - TG0   [15:14] = 0b00 (4 KiB granule)
   *  - SH0   [13:12] = 0b11 (Inner Shareable)
   *  - ORGN0 [11:10] = 0b01 (WB RA WA)
   *  - IRGN0 [9:8]   = 0b01 (WB RA WA)
   *  - SL0   [7:6]   = 0b01 (Start at Level 1)
   *  - T0SZ  [5:0]   = t0sz
   */
  vtcr = (1ULL << 31) | (pa_range << 16) | (3ULL << 12) | (1ULL << 10) | (1ULL << 8) | (1ULL << 6) | t0sz;

  g_s2_saved_vttbr = (uint64_t)(uintptr_t)g_s2_l1;
  g_s2_saved_vtcr  = vtcr;
  g_s2_enabled     = 1U;
  clean_invalidate_range (&g_s2_saved_vttbr, 64ULL);
  clean_invalidate_range (&g_s2_saved_vtcr, 64ULL);
  clean_invalidate_range (&g_s2_enabled, 64ULL);

  __asm__ volatile ("dsb ishst\n\t"
                    "msr vttbr_el2, %0\n\t"
                    "msr vtcr_el2, %1\n\t"
                    "isb\n\t"
                    "tlbi vmalls12e1is\n\t"
                    "dsb ish\n\t"
                    "isb"
                    :
                    : "r"(g_s2_saved_vttbr), "r"(g_s2_saved_vtcr)
                    : "memory");

  uart_puts ("[A64CoreMonitor] Stage-2 MMIO trap enabled at IPA=");
  uart_put_hex64 (vmmio_base);
  uart_puts (" size=");
  uart_put_hex64 (vmmio_size);
  uart_puts ("\n");
  return 1;
}

void
stage2_enable_secondary (void)
{
  if (g_s2_enabled == 0U) {
    return;
  }

  __asm__ volatile ("msr vttbr_el2, %0\n\t"
                    "msr vtcr_el2, %1\n\t"
                    "isb\n\t"
                    "tlbi vmalls12e1\n\t"
                    "dsb nsh\n\t"
                    "isb"
                    :
                    : "r"(g_s2_saved_vttbr), "r"(g_s2_saved_vtcr)
                    : "memory");
}
