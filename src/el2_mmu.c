/** @file
  EL2 Stage-1 1:1 identity MMU with D-Cache enablement and Non-Cacheable DMA carveout.

  Maps all physical address space as Device-nGnRnE by default so MMIO apertures
  (GIC, UART, DWC3, SMMU, init ops, GDB physical peeks) are never speculatively
  cached, while mapping the monitor's own image/BSS/stack as Normal Inner-Shareable
  Write-Back Write-Allocate and its page-aligned .bss.dma buffers as Normal
  Non-Cacheable for non-coherent USB/SMMU DMA coherency.

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#include "monitor.h"

#define EL2_PT_ENTRIES  512U
#define EL2_BLOCK_1G    0x40000000ULL
#define EL2_BLOCK_2M    0x00200000ULL
#define EL2_PAGE_4K     0x00001000ULL
#define EL2_MAX_L3_TABS 2U

/* MAIR_EL2 attribute indices:
 *   Attr0 = 0xFF : Normal, Outer/Inner Write-Back Read-Allocate Write-Allocate
 *   Attr1 = 0x00 : Device-nGnRnE
 *   Attr2 = 0x44 : Normal, Outer/Inner Non-Cacheable
 */
#define EL2_MAIR_VALUE ((0x44ULL << 16) | (0x00ULL << 8) | 0xFFULL)

/* Stage-1 EL2 (E2H=0) descriptor bits:
 *   bit 54    : XN (Execute-Never)
 *   bit 10    : AF (Access Flag)
 *   bits [9:8]: SH (0b11 = Inner Shareable, 0b00 = Non-Shareable for Device)
 *   bit 6     : AP[1] (RES1 in EL2 single-range translation regime)
 *   bits [4:2]: AttrIndx
 *   bits [1:0]: 0b01 = Block (L1/L2), 0b11 = Table (L0/L1/L2) or Page (L3)
 */
#define EL2_DESC_TABLE  0x0000000000000003ULL
#define EL2_DESC_XN     (1ULL << 54)
#define EL2_DESC_AF     (1ULL << 10)
#define EL2_DESC_SH_IS  (3ULL << 8)
#define EL2_DESC_AP_RW  (1ULL << 6)
#define EL2_ATTR_NORMAL (0ULL << 2)
#define EL2_ATTR_DEVICE (1ULL << 2)
#define EL2_ATTR_NC     (2ULL << 2)

#define EL2_BLK_DEVICE (EL2_DESC_XN | EL2_DESC_AF | EL2_DESC_AP_RW | EL2_ATTR_DEVICE | 1ULL)
#define EL2_BLK_WB_XN  (EL2_DESC_XN | EL2_DESC_AF | EL2_DESC_SH_IS | EL2_DESC_AP_RW | EL2_ATTR_NORMAL | 1ULL)
#define EL2_PG_DEVICE  (EL2_DESC_XN | EL2_DESC_AF | EL2_DESC_AP_RW | EL2_ATTR_DEVICE | 3ULL)
#define EL2_PG_WB_EXEC (EL2_DESC_AF | EL2_DESC_SH_IS | EL2_DESC_AP_RW | EL2_ATTR_NORMAL | 3ULL)
#define EL2_PG_WB_XN   (EL2_DESC_XN | EL2_DESC_AF | EL2_DESC_SH_IS | EL2_DESC_AP_RW | EL2_ATTR_NORMAL | 3ULL)
#define EL2_PG_NC_XN   (EL2_DESC_XN | EL2_DESC_AF | EL2_DESC_SH_IS | EL2_DESC_AP_RW | EL2_ATTR_NC | 3ULL)

/* High VA linear alias (512 GiB .. 1 TiB) demand-mapping verified Normal-WB EL1 RAM blocks. */
#define EL2_WB_ALIAS_BASE 0x8000000000ULL
#define EL2_WB_MIN_PA     0x80000000ULL

extern char _image_start[];
extern char _image_end[];
extern char __dma_bss_start[];
extern char __dma_bss_end[];
extern char _mem_end[];

static uint64_t       g_el2_l0[EL2_PT_ENTRIES] __attribute__ ((aligned (4096)));
static uint64_t       g_el2_l1_lo[EL2_PT_ENTRIES] __attribute__ ((aligned (4096)));
uint64_t              g_el2_l1_hi[EL2_PT_ENTRIES] __attribute__ ((aligned (4096)));
static uint64_t       g_el2_l2[EL2_PT_ENTRIES] __attribute__ ((aligned (4096)));
static uint64_t       g_el2_l3[EL2_MAX_L3_TABS][EL2_PT_ENTRIES] __attribute__ ((aligned (4096)));
static uint32_t       g_el2_mmu_enabled = 0U;
uint32_t              g_el2_wb_alias_en = 0U;
static uint64_t       g_el2_mon_l1_idx  = ~0ULL;
static uint64_t       g_el2_saved_tcr   = 0ULL;
static uint64_t       g_el2_saved_ttbr0 = 0ULL;
static el2_spinlock_t g_el2_mmu_lock    = {0U};

static void
el2_clean_inv_range (uint64_t start, uint64_t end)
{
  uint64_t addr = start & ~63ULL;

  while (addr < end) {
    __asm__ volatile ("dc civac, %0" : : "r"(addr) : "memory");
    addr += 64ULL;
  }

  __asm__ volatile ("dsb sy" : : : "memory");
}

int
el2_mmu_is_enabled (void)
{
  return (g_el2_mmu_enabled != 0U) ? 1 : 0;
}

uint64_t
el2_mmu_wb_alias_va (uint64_t pa, uint64_t par_el1)
{
  uint8_t  attr;
  uint64_t sh;
  uint64_t l1_idx;

  if ((g_el2_wb_alias_en == 0U) || (pa < EL2_WB_MIN_PA) || (pa >= EL2_WB_ALIAS_BASE)) {
    return 0ULL;
  }

  /* Require EL1 PAR_EL1 to report Normal Non-Transient Outer+Inner Write-Back, Shareable. */
  attr = (uint8_t)((par_el1 >> 56) & 0xFFU);
  sh   = (par_el1 >> 7) & 3ULL;
  if (((attr & 0xCCU) != 0xCCU) || (sh < 2ULL)) {
    return 0ULL;
  }

  l1_idx = pa >> 30;
  /* Never alias the 1 GiB block containing the monitor image / .bss.dma NC buffers. */
  if ((l1_idx < 2ULL) || (l1_idx >= EL2_PT_ENTRIES) || (l1_idx == g_el2_mon_l1_idx)) {
    return 0ULL;
  }

  if (g_el2_l1_hi[l1_idx] == 0ULL) {
    el2_spin_lock (&g_el2_mmu_lock);
    if (g_el2_l1_hi[l1_idx] == 0ULL) {
      g_el2_l1_hi[l1_idx] = (l1_idx * EL2_BLOCK_1G) | EL2_BLK_WB_XN;
      __asm__ volatile ("dsb ishst\n\tisb" : : : "memory");
    }
    el2_spin_unlock (&g_el2_mmu_lock);
  }

  return EL2_WB_ALIAS_BASE + pa;
}

void
el2_mmu_enable_secondary (void)
{
  uint64_t sctlr;

  if (g_el2_mmu_enabled == 0U) {
    return;
  }

  __asm__ volatile ("msr mair_el2, %0\n\t"
                    "msr tcr_el2, %1\n\t"
                    "msr ttbr0_el2, %2\n\t"
                    "isb\n\t"
                    "tlbi alle2\n\t"
                    "dsb nsh\n\t"
                    "isb"
                    :
                    : "r"(EL2_MAIR_VALUE), "r"(g_el2_saved_tcr), "r"(g_el2_saved_ttbr0)
                    : "memory");

  __asm__ volatile ("mrs %0, sctlr_el2" : "=r"(sctlr));
  sctlr |= (1ULL << 0) | (1ULL << 2) | (1ULL << 12); /* M=1, C=1, I=1 */
  __asm__ volatile ("msr sctlr_el2, %0\n\tisb" : : "r"(sctlr) : "memory");
}

int
el2_mmu_init (void)
{
  uint64_t  img_start;
  uint64_t  img_end;
  uint64_t  dma_start;
  uint64_t  dma_end;
  uint64_t  mem_end;
  uint64_t  mmfr0;
  uint64_t  pa_range;
  uint64_t  max_pa;
  uint64_t  t0sz;
  uint64_t  ttbr0;
  uint64_t  tcr;
  uint64_t  sctlr;
  uint64_t  l1_idx;
  uint64_t  l2_start;
  uint64_t  l2_end;
  uint64_t  l2_count;
  uint64_t  i;
  uint64_t  t;
  uint64_t *l1_target;

  g_el2_mmu_enabled = 0U;
  g_el2_wb_alias_en = 0U;
  g_el2_mon_l1_idx  = ~0ULL;

  img_start = (uint64_t)(uintptr_t)_image_start;
  img_end   = (uint64_t)(uintptr_t)_image_end;
  dma_start = (uint64_t)(uintptr_t)__dma_bss_start;
  dma_end   = (uint64_t)(uintptr_t)__dma_bss_end;
  mem_end   = (uint64_t)(uintptr_t)_mem_end;

  if ((img_start >= mem_end) || ((img_start & (EL2_PAGE_4K - 1ULL)) != 0ULL) ||
      ((mem_end & (EL2_PAGE_4K - 1ULL)) != 0ULL)) {
    return 0;
  }

  __asm__ volatile ("mrs %0, id_aa64mmfr0_el1" : "=r"(mmfr0));
  pa_range = mmfr0 & 0xFULL;
  if (pa_range > 5ULL) {
    pa_range = 5ULL;
  }
  if (pa_range < 1ULL) {
    return 0;
  }

  if (pa_range == 1ULL) {
    /* 36-bit PA (64 GiB): start directly at Level 1. */
    t0sz   = 28ULL;
    max_pa = 64ULL * EL2_BLOCK_1G;
    ttbr0  = (uint64_t)(uintptr_t)g_el2_l1_lo;
  } else {
    /* 40-bit VA (1 TiB): start at Level 0 with two 512 GiB Level-1 tables. */
    t0sz   = 24ULL;
    max_pa = 1024ULL * EL2_BLOCK_1G;
    ttbr0  = (uint64_t)(uintptr_t)g_el2_l0;
  }

  if (mem_end > max_pa) {
    return 0;
  }

  l1_idx = img_start >> 30;
  if (((mem_end - 1ULL) >> 30) != l1_idx) {
    return 0;
  }

  l2_start = (img_start >> 21) & 0x1FFULL;
  l2_end   = ((mem_end - 1ULL) >> 21) & 0x1FFULL;
  l2_count = (l2_end - l2_start) + 1ULL;
  if (l2_count > EL2_MAX_L3_TABS) {
    return 0;
  }

  /* Populate L0 / L1_lo with Device-nGnRnE 1 GiB blocks; leave L1_hi unmapped for demand WB aliases. */
  for (i = 0ULL; i < EL2_PT_ENTRIES; i++) {
    g_el2_l0[i]    = 0ULL;
    g_el2_l1_lo[i] = ((i * EL2_BLOCK_1G) < max_pa) ? ((i * EL2_BLOCK_1G) | EL2_BLK_DEVICE) : 0ULL;
    g_el2_l1_hi[i] = 0ULL;
  }

  if (pa_range >= 2ULL) {
    g_el2_l0[0] = ((uint64_t)(uintptr_t)g_el2_l1_lo) | EL2_DESC_TABLE;
    g_el2_l0[1] = ((uint64_t)(uintptr_t)g_el2_l1_hi) | EL2_DESC_TABLE;
  }

  /* Split the 1 GiB block containing the monitor image into 512 x 2 MiB Device blocks. */
  for (i = 0ULL; i < EL2_PT_ENTRIES; i++) {
    uint64_t blk_pa = (l1_idx * EL2_BLOCK_1G) | (i * EL2_BLOCK_2M);
    g_el2_l2[i]     = blk_pa | EL2_BLK_DEVICE;
  }

  /* Split the 2 MiB block(s) overlapping [_image_start, _mem_end) into 4 KiB pages. */
  for (t = 0ULL; t < l2_count; t++) {
    uint64_t l2_idx  = l2_start + t;
    uint64_t base_pa = (l1_idx * EL2_BLOCK_1G) | (l2_idx * EL2_BLOCK_2M);

    for (i = 0ULL; i < EL2_PT_ENTRIES; i++) {
      uint64_t pg_pa = base_pa + (i * EL2_PAGE_4K);
      uint64_t attr  = EL2_PG_DEVICE;

      if ((pg_pa >= img_start) && (pg_pa < mem_end)) {
        if ((pg_pa >= dma_start) && (pg_pa < dma_end)) {
          attr = EL2_PG_NC_XN;
        } else if (pg_pa < img_end) {
          attr = EL2_PG_WB_EXEC;
        } else {
          attr = EL2_PG_WB_XN;
        }
      }

      g_el2_l3[t][i] = pg_pa | attr;
    }

    g_el2_l2[l2_idx] = ((uint64_t)(uintptr_t)g_el2_l3[t]) | EL2_DESC_TABLE;
  }

  l1_target                    = (l1_idx < 512ULL) ? g_el2_l1_lo : g_el2_l1_hi;
  l1_target[l1_idx & 0x1FFULL] = ((uint64_t)(uintptr_t)g_el2_l2) | EL2_DESC_TABLE;

  /* Flush newly built page tables and NC DMA pages to PoC before enabling MMU+D-Cache. */
  el2_clean_inv_range ((uint64_t)(uintptr_t)g_el2_l0, (uint64_t)(uintptr_t)g_el2_l0 + sizeof (g_el2_l0));
  el2_clean_inv_range ((uint64_t)(uintptr_t)g_el2_l1_lo, (uint64_t)(uintptr_t)g_el2_l1_lo + sizeof (g_el2_l1_lo));
  el2_clean_inv_range ((uint64_t)(uintptr_t)g_el2_l1_hi, (uint64_t)(uintptr_t)g_el2_l1_hi + sizeof (g_el2_l1_hi));
  el2_clean_inv_range ((uint64_t)(uintptr_t)g_el2_l2, (uint64_t)(uintptr_t)g_el2_l2 + sizeof (g_el2_l2));
  el2_clean_inv_range ((uint64_t)(uintptr_t)g_el2_l3, (uint64_t)(uintptr_t)g_el2_l3 + sizeof (g_el2_l3));
  if (dma_start < dma_end) {
    el2_clean_inv_range (dma_start, dma_end);
  }

  /* TCR_EL2 (non-VHE): RES1[31,23], PS[18:16], TG0=4K[15:14]=0, SH0=IS[13:12]=3,
   * ORGN0=WB-RWA[11:10]=1, IRGN0=WB-RWA[9:8]=1, T0SZ[5:0]=t0sz.
   */
  tcr = (1ULL << 31) | (1ULL << 23) | (pa_range << 16) | (3ULL << 12) | (1ULL << 10) | (1ULL << 8) | t0sz;

  __asm__ volatile ("msr mair_el2, %0\n\t"
                    "msr tcr_el2, %1\n\t"
                    "msr ttbr0_el2, %2\n\t"
                    "isb\n\t"
                    "tlbi alle2\n\t"
                    "dsb nsh\n\t"
                    "isb"
                    :
                    : "r"(EL2_MAIR_VALUE), "r"(tcr), "r"(ttbr0)
                    : "memory");

  __asm__ volatile ("mrs %0, sctlr_el2" : "=r"(sctlr));
  sctlr |= (1ULL << 0) | (1ULL << 2) | (1ULL << 12); /* M=1, C=1, I=1 */
  __asm__ volatile ("msr sctlr_el2, %0\n\tisb" : : "r"(sctlr) : "memory");

  g_el2_saved_tcr   = tcr;
  g_el2_saved_ttbr0 = ttbr0;
  g_el2_mmu_enabled = 1U;
  g_el2_mon_l1_idx  = l1_idx;
  if ((pa_range >= 2ULL) && (mem_end <= EL2_WB_ALIAS_BASE)) {
    g_el2_wb_alias_en = 1U;
  }

  el2_clean_inv_range ((uint64_t)(uintptr_t)&g_el2_mmu_enabled, (uint64_t)(uintptr_t)&g_el2_mmu_enabled + 64ULL);
  el2_clean_inv_range ((uint64_t)(uintptr_t)&g_el2_saved_tcr, (uint64_t)(uintptr_t)&g_el2_saved_tcr + 64ULL);
  el2_clean_inv_range ((uint64_t)(uintptr_t)&g_el2_saved_ttbr0, (uint64_t)(uintptr_t)&g_el2_saved_ttbr0 + 64ULL);
  return 1;
}
