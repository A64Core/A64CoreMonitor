/** @file
  Minimal EL2 ARM SMMUv2 identity Stage-1 stream binder for dedicated debug DMA.

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#include "monitor.h"

/* ARM SMMUv2 Global Register Space 0 (GR0) offsets */
#define SMMU_CR0         0x0000U
#define SMMU_IDR0        0x0020U
#define SMMU_IDR1        0x0024U
#define SMMU_IDR2        0x0028U
#define SMMU_GFSR        0x0048U
#define SMMU_TLBIALLNSNH 0x0060U
#define SMMU_TLBGSYNC    0x0070U
#define SMMU_TLBGSTATUS  0x0074U
#define SMMU_SMR_BASE    0x0800U
#define SMMU_S2CR_BASE   0x0C00U

/* Global Register Space 1 (GR1) offsets relative to page 1 */
#define SMMU_CBAR_BASE  0x0000U
#define SMMU_CBA2R_BASE 0x0800U

/* Context Bank (CB) offsets */
#define SMMU_CB_SCTLR     0x0000U
#define SMMU_CB_TCR2      0x0010U
#define SMMU_CB_TTBR0     0x0020U
#define SMMU_CB_TCR       0x0030U
#define SMMU_CB_MAIR0     0x0038U
#define SMMU_CB_MAIR1     0x003CU
#define SMMU_CB_FSR       0x0058U
#define SMMU_CB_TLBIALL   0x0618U
#define SMMU_CB_TLBSYNC   0x07F0U
#define SMMU_CB_TLBSTATUS 0x07F4U

#define SMMU_SMR_VALID    (1U << 31)
#define SMMU_S2CR_TRANS   (0U << 16)
#define SMMU_CBAR_S1_BYP  (1U << 16)
#define SMMU_CBA2R_VA64   (1U << 0)
#define SMMU_CB_SCTLR_M   (1U << 0)
#define SMMU_CB_SCTLR_TRE (1U << 1)
#define SMMU_CB_SCTLR_AFE (1U << 2)

/*
 * 4 KiB L1 identity page table: 512 x 1 GiB Normal-NC block entries (512 GiB).
 *  - AttrIndx[4:2] = 0 (MAIR0 Attr0 = 0x44, Inner/Outer Non-Cacheable)
 *  - AP[7:6]       = 0b01 (RW EL1/EL0)
 *  - SH[9:8]       = 0b10 (Outer Shareable)
 *  - AF[10]        = 1
 *  - Type[1:0]     = 0b01 (1 GiB Block)
 */
#define SMMU_L1_BLOCK_ATTR ((1ULL << 10) | (2ULL << 8) | (1ULL << 6) | 1ULL)

static uint64_t g_el2_smmu_l1[512] __attribute__ ((section (".bss.dma"), aligned (4096)));

static inline uint32_t
smmu_rd32 (uint64_t base, uint64_t off)
{
  return *(volatile const uint32_t *)(uintptr_t)(base + off);
}

static inline void
smmu_wr32 (uint64_t base, uint64_t off, uint32_t val)
{
  *(volatile uint32_t *)(uintptr_t)(base + off) = val;
}

static inline void
smmu_wr64 (uint64_t base, uint64_t off, uint64_t val)
{
  smmu_wr32 (base, off, (uint32_t)(val & 0xFFFFFFFFULL));
  smmu_wr32 (base, off + 4ULL, (uint32_t)(val >> 32));
}

static void
smmu_clean_inv_range (const void *buf, uint64_t len)
{
  uint64_t addr = ((uint64_t)(uintptr_t)buf) & ~63ULL;
  uint64_t end  = ((uint64_t)(uintptr_t)buf) + len;

  while (addr < end) {
    __asm__ volatile ("dc civac, %0" : : "r"(addr) : "memory");
    addr += 64ULL;
  }
  __asm__ volatile ("dsb sy" : : : "memory");
}

static void
smmu_tlb_sync_global (uint64_t base)
{
  uint32_t i;

  smmu_wr32 (base, SMMU_TLBGSYNC, 0U);
  __asm__ volatile ("dsb sy" : : : "memory");
  for (i = 0U; i < 100000U; i++) {
    if ((smmu_rd32 (base, SMMU_TLBGSTATUS) & 1U) == 0U) {
      break;
    }
  }
}

static void
smmu_tlb_sync_cb (uint64_t base, uint64_t cb_off)
{
  uint32_t i;

  smmu_wr32 (base, cb_off + SMMU_CB_TLBSYNC, 0U);
  __asm__ volatile ("dsb sy" : : : "memory");
  for (i = 0U; i < 100000U; i++) {
    if ((smmu_rd32 (base, cb_off + SMMU_CB_TLBSTATUS) & 1U) == 0U) {
      break;
    }
  }
}

int
el2_smmu_bind_identity (uint64_t smmu_base, uint32_t stream_id)
{
  uint32_t idr0;
  uint32_t idr1;
  uint32_t idr2;
  uint32_t cr0;
  uint32_t page_size;
  uint32_t num_pages;
  uint32_t num_smr;
  uint32_t num_cb;
  uint32_t oas;
  uint32_t gfsr;
  uint32_t max_gb;
  uint64_t smmu_limit;
  uint32_t i;
  int32_t  cb;
  int32_t  chosen_cb;
  int32_t  slot;
  int32_t  free_slot;
  uint32_t existing_smr;
  int      reuse_masked;
  uint64_t pt_phys;
  uint64_t gr1_base;
  uint64_t cb_off;

  if (smmu_base == 0ULL) {
    return 1;
  }

  cr0 = smmu_rd32 (smmu_base, SMMU_CR0);
  if ((cr0 & 1U) != 0U) {
    uart_puts ("[A64CoreMonitor] EL2 SMMU: global CLIENTPD bypass active\n");
    return 1;
  }

  idr0      = smmu_rd32 (smmu_base, SMMU_IDR0);
  idr1      = smmu_rd32 (smmu_base, SMMU_IDR1);
  idr2      = smmu_rd32 (smmu_base, SMMU_IDR2);
  page_size = ((idr1 & (1U << 31)) != 0U) ? 0x10000U : 0x1000U;
  num_pages = 1U << (((idr1 >> 28) & 0x7U) + 1U);
  num_smr   = idr0 & 0xFFU;
  num_cb    = idr1 & 0xFFU;
  oas       = (idr2 >> 4) & 0x7U;
  if (oas > 5U) {
    oas = 5U;
  }

  if ((num_smr == 0U) || (num_cb == 0U)) {
    uart_puts ("[A64CoreMonitor] EL2 SMMU: invalid geometry\n");
    return 0;
  }

  /* Clear stale global faults before probing context banks. */
  gfsr = smmu_rd32 (smmu_base, SMMU_GFSR);
  if (gfsr != 0U) {
    smmu_wr32 (smmu_base, SMMU_GFSR, gfsr);
  }

  max_gb = 64U;
  if (oas == 0U) {
    max_gb = 4U;
  } else if (oas >= 2U) {
    max_gb = 512U;
  }

  /* Leave [0, 1 GiB) unmapped (SoC MMIO/TZ space); identity-map [1 GiB, max_gb). */
  for (i = 0U; i < 512U; i++) {
    if ((i >= 1U) && (i < max_gb)) {
      g_el2_smmu_l1[i] = (((uint64_t)i) << 30) | SMMU_L1_BLOCK_ATTR;
    } else {
      g_el2_smmu_l1[i] = 0ULL;
    }
  }
  smmu_clean_inv_range (g_el2_smmu_l1, sizeof (g_el2_smmu_l1));
  pt_phys    = (uint64_t)(uintptr_t)g_el2_smmu_l1;
  gr1_base   = (uint64_t)page_size;
  smmu_limit = (page_size == 0x1000U) ? 0x100000ULL : ((uint64_t)num_pages * 2ULL * (uint64_t)page_size);

  /* Pick the highest-numbered unused, NS-writable Context Bank within the aperture. */
  chosen_cb = -1;
  for (cb = (int32_t)num_cb - 1; cb >= 0; cb--) {
    uint64_t probe_lo;
    uint64_t probe_hi;

    if (((uint32_t)cb >= num_pages) ||
        (((uint64_t)(num_pages + (uint32_t)cb + 1U) * (uint64_t)page_size) > smmu_limit)) {
      continue;
    }

    cb_off = (uint64_t)(num_pages + (uint32_t)cb) * (uint64_t)page_size;
    if ((smmu_rd32 (smmu_base, cb_off + SMMU_CB_SCTLR) & SMMU_CB_SCTLR_M) != 0U) {
      continue;
    }

    smmu_wr32 (smmu_base, gr1_base + SMMU_CBA2R_BASE + ((uint64_t)(uint32_t)cb * 4ULL), SMMU_CBA2R_VA64);
    smmu_wr32 (smmu_base, gr1_base + SMMU_CBAR_BASE + ((uint64_t)(uint32_t)cb * 4ULL),
               SMMU_CBAR_S1_BYP | (((uint32_t)cb + 1U) & 0xFFU));
    smmu_wr64 (smmu_base, cb_off + SMMU_CB_TTBR0, pt_phys);
    __asm__ volatile ("dsb sy" : : : "memory");

    probe_lo = (uint64_t)smmu_rd32 (smmu_base, cb_off + SMMU_CB_TTBR0);
    probe_hi = (uint64_t)smmu_rd32 (smmu_base, cb_off + SMMU_CB_TTBR0 + 4ULL);
    if (((probe_hi << 32) | probe_lo) == pt_phys) {
      chosen_cb = cb;
      break;
    }
  }

  if (chosen_cb < 0) {
    uart_puts ("[A64CoreMonitor] EL2 SMMU: no writable Context Bank found\n");
    return 0;
  }

  cb_off = (uint64_t)(num_pages + (uint32_t)chosen_cb) * (uint64_t)page_size;
  smmu_wr32 (smmu_base, cb_off + SMMU_CB_SCTLR, 0U);
  smmu_wr32 (smmu_base, cb_off + SMMU_CB_FSR, 0xFFFFFFFFU);
  smmu_wr32 (smmu_base, cb_off + SMMU_CB_TCR2, (7U << 15) | oas);
  /* T0SZ=25 (39-bit VA, L1 = 1 GiB blocks), WB-WA table walks, Inner Shareable, 4 KiB granule, EPD1=1 */
  smmu_wr32 (smmu_base, cb_off + SMMU_CB_TCR, 25U | (1U << 8) | (1U << 10) | (3U << 12) | (0U << 14) | (1U << 23));
  smmu_wr32 (smmu_base, cb_off + SMMU_CB_MAIR0, 0x00000044U);
  smmu_wr32 (smmu_base, cb_off + SMMU_CB_MAIR1, 0x00000000U);
  smmu_wr64 (smmu_base, cb_off + SMMU_CB_TTBR0, pt_phys);
  __asm__ volatile ("dsb sy" : : : "memory");

  smmu_wr32 (smmu_base, cb_off + SMMU_CB_TLBIALL, 0U);
  smmu_tlb_sync_cb (smmu_base, cb_off);
  smmu_wr32 (smmu_base, cb_off + SMMU_CB_SCTLR, SMMU_CB_SCTLR_M | SMMU_CB_SCTLR_AFE | SMMU_CB_SCTLR_TRE);
  __asm__ volatile ("dsb sy\n\tisb" : : : "memory");

  /* Bind stream_id via existing matching SMR (preserving any mask) or first free SMR. */
  slot         = -1;
  free_slot    = -1;
  existing_smr = 0U;
  reuse_masked = 0;
  for (i = 0U; i < num_smr; i++) {
    uint32_t smr = smmu_rd32 (smmu_base, SMMU_SMR_BASE + ((uint64_t)i * 4ULL));
    if ((smr & SMMU_SMR_VALID) != 0U) {
      uint32_t exist_id   = smr & 0x7FFFU;
      uint32_t exist_mask = (smr >> 16) & 0x7FFFU;
      if ((exist_id & ~exist_mask) == ((stream_id & 0x7FFFU) & ~exist_mask)) {
        slot         = (int32_t)i;
        existing_smr = smr;
        reuse_masked = (exist_mask != 0U);
        break;
      }
    } else if (free_slot < 0) {
      free_slot = (int32_t)i;
    }
  }

  if (slot < 0) {
    slot = free_slot;
  }
  if (slot < 0) {
    uart_puts ("[A64CoreMonitor] EL2 SMMU: no free SMR slot\n");
    return 0;
  }

  smmu_wr32 (smmu_base, SMMU_S2CR_BASE + ((uint64_t)(uint32_t)slot * 4ULL),
             SMMU_S2CR_TRANS | ((uint32_t)chosen_cb & 0xFFU));
  smmu_wr32 (smmu_base, SMMU_SMR_BASE + ((uint64_t)(uint32_t)slot * 4ULL),
             reuse_masked ? existing_smr : (SMMU_SMR_VALID | (stream_id & 0x7FFFU)));
  __asm__ volatile ("dsb sy" : : : "memory");

  smmu_wr32 (smmu_base, SMMU_TLBIALLNSNH, 0U);
  smmu_tlb_sync_global (smmu_base);
  smmu_wr32 (smmu_base, cb_off + SMMU_CB_TLBIALL, 0U);
  smmu_tlb_sync_cb (smmu_base, cb_off);

  uart_puts ("[A64CoreMonitor] EL2 SMMU: bound SID=");
  uart_put_hex64 ((uint64_t)stream_id);
  uart_puts (" CB=");
  uart_put_hex64 ((uint64_t)(uint32_t)chosen_cb);
  uart_puts (" SMR=");
  uart_put_hex64 ((uint64_t)(uint32_t)slot);
  uart_puts ("\n");
  return 1;
}
