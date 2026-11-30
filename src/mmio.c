/** @file
  Stateful EL2 Stage-2 virtual MMIO emulator for Apple platform register windows,
  Virtual AIC v1 (aic,1), and Virtual SMP doorbell (a64core,arm-smp).

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#include "monitor.h"

#define MMIO_TABLE_CAPACITY 256U

/* Virtual Apple Interrupt Controller v1 (aic,1) aperture within VirtualMmioBase.
 * 992 external interrupts (31 * 32) cover all architectural GIC SPIs (0..987, INTID 32..1019)
 * 1:1 while fitting inside AIC_INFO's 10-bit external interrupt count field (max 1023).
 */
#define VAIC_MMIO_OFFSET  0x1E0000ULL
#define VAIC_MMIO_SIZE    0x010000ULL
#define VAIC_NUM_EXT_INTS 992U
#define VAIC_EXT_WORDS    (VAIC_NUM_EXT_INTS / 32U)
#define VAIC_MAX_CPUS     32U

#define VAIC_REG_REV          0x0000U
#define VAIC_REG_INFO         0x0004U
#define VAIC_REG_CFG          0x0010U
#define VAIC_REG_WHOAMI       0x2000U
#define VAIC_REG_EVENT        0x2004U
#define VAIC_REG_IPI_SET      0x2008U
#define VAIC_REG_IPI_CLR      0x200CU
#define VAIC_REG_TARGET_BASE  0x3000U
#define VAIC_REG_SW_SET_BASE  0x4000U
#define VAIC_REG_SW_CLR_BASE  0x4080U
#define VAIC_REG_MASK_SET     0x4100U
#define VAIC_REG_MASK_CLR     0x4180U
#define VAIC_REG_HW_STATE     0x4200U
#define VAIC_REG_CPU_BASE     0x5000U
#define VAIC_REG_CPU_STRIDE   0x0080U
#define VAIC_REG_CPU_CFG_OFF  0x0010U
#define VAIC_REG_CPU_IMSK_SET 0x0024U
#define VAIC_REG_CPU_IMSK_CLR 0x0028U

/* Virtual SMP doorbell registers at AC_MONITOR_VSMP_OFFSET (0x1F0000). */
#define VSMP_REG_INFO        0x0000U
#define VSMP_REG_CPU_ONLINE  0x0004U
#define VSMP_REG_CPU_ON      0x0008U
#define VSMP_REG_LAST_STATUS 0x000CU

typedef struct {
  uint32_t offset_qword; /* 8-byte aligned offset from virtual MMIO base */
  uint32_t read_logs;
  uint32_t write_logs;
  uint64_t value;
} mmio_slot_t;

typedef struct {
  uint32_t num_cpus;
  uint32_t cfg;
  uint32_t target_cpu[VAIC_NUM_EXT_INTS];
  uint32_t hw_pend[VAIC_EXT_WORDS];
  uint32_t sw_pend[VAIC_EXT_WORDS];
  uint32_t ext_mask[VAIC_EXT_WORDS];
  uint32_t ext_active_words;
  uint32_t ipi_active_cpus;
  uint32_t cpu_cfg[VAIC_MAX_CPUS];
  uint32_t ipi_mask[VAIC_MAX_CPUS];
  uint32_t ipi_pend[VAIC_MAX_CPUS];
  uint32_t log_count;
  uint32_t spi_log_count;
} vaic_state_t;

static uint64_t       g_vmmio_base = 0ULL;
static uint64_t       g_vmmio_size = 0ULL;
static mmio_slot_t    g_mmio_table[MMIO_TABLE_CAPACITY];
static uint32_t       g_mmio_count = 0U;
static vaic_state_t   g_vaic;
static el2_spinlock_t g_vaic_lock        = {0U};
static el2_spinlock_t g_mmio_lock        = {0U};
volatile uint32_t     g_vaic_irq_pending = 0U;

static inline void
vaic_update_pending_flag_locked (void)
{
  uint32_t pend = ((g_vaic.ext_active_words | g_vaic.ipi_active_cpus) != 0U) ? 1U : 0U;
  __atomic_store_n (&g_vaic_irq_pending, pend, __ATOMIC_RELEASE);
}

static inline void
vaic_sync_ext_word_locked (uint32_t idx)
{
  if (((g_vaic.hw_pend[idx] | g_vaic.sw_pend[idx]) & ~g_vaic.ext_mask[idx]) != 0U) {
    g_vaic.ext_active_words |= (1U << idx);
  } else {
    g_vaic.ext_active_words &= ~(1U << idx);
  }
  vaic_update_pending_flag_locked ();
}

static inline void
vaic_sync_ipi_cpu_locked (uint32_t cpu)
{
  if ((g_vaic.ipi_pend[cpu] & ~g_vaic.ipi_mask[cpu]) != 0U) {
    g_vaic.ipi_active_cpus |= (1U << cpu);
  } else {
    g_vaic.ipi_active_cpus &= ~(1U << cpu);
  }
  vaic_update_pending_flag_locked ();
}

static uint32_t
vaic_current_cpu_idx (void)
{
  uint32_t idx = monitor_current_cpu ()->cpu_idx;

  if (idx >= g_vaic.num_cpus) {
    idx = 0U;
  }

  return idx;
}

int
vaic_raise_hw_irq (uint32_t hwirq)
{
  uint32_t word;
  uint32_t bit;
  int      log_it = 0;

  if (hwirq >= VAIC_NUM_EXT_INTS) {
    return 0;
  }

  word = hwirq >> 5;
  bit  = 1U << (hwirq & 31U);

  el2_spin_lock (&g_vaic_lock);
  if ((g_vaic.ext_mask[word] & bit) != 0U) {
    el2_spin_unlock (&g_vaic_lock);
    return 0;
  }

  g_vaic.hw_pend[word] |= bit;
  g_vaic.ext_active_words |= (1U << word);
  vaic_update_pending_flag_locked ();

  if (g_vaic.spi_log_count < 8U) {
    g_vaic.spi_log_count++;
    log_it = 1;
  }
  el2_spin_unlock (&g_vaic_lock);

  if (log_it) {
    uart_puts ("[A64CoreMonitor] GIC SPI -> vAIC ExtIRQ ");
    uart_put_hex64 ((uint64_t)hwirq);
    uart_puts ("\n");
  }

  return 1;
}

int
vaic_has_pending_irq (void)
{
  uint32_t cpu = vaic_current_cpu_idx ();
  uint32_t ext_words;
  uint32_t ipi_cpus;

  ext_words = __atomic_load_n (&g_vaic.ext_active_words, __ATOMIC_ACQUIRE);
  if ((cpu == 0U) && (ext_words != 0U)) {
    return 1;
  }

  ipi_cpus = __atomic_load_n (&g_vaic.ipi_active_cpus, __ATOMIC_ACQUIRE);
  return ((ipi_cpus & (1U << cpu)) != 0U) ? 1 : 0;
}

static uint32_t
vaic_access (uint32_t reg, uint32_t is_write, uint32_t wval)
{
  uint32_t rval = 0U;
  uint32_t idx;
  uint32_t cpu             = vaic_current_cpu_idx ();
  uint32_t spi_disable_bit = 0U;
  uint32_t spi_word_idx    = 0U;
  uint32_t spi_enable_mask = 0U;
  uint32_t spi_mask_mask   = 0U;
  int      poke_bsp        = 0;

  el2_spin_lock (&g_vaic_lock);

  if (reg == VAIC_REG_REV) {
    rval = 1U;
  } else if (reg == VAIC_REG_INFO) {
    rval = (((g_vaic.num_cpus - 1U) & 0x1FU) << 16) | (VAIC_NUM_EXT_INTS & 0x3FFU);
  } else if (reg == VAIC_REG_CFG) {
    if (is_write != 0U) {
      g_vaic.cfg = wval;
    }
    rval = g_vaic.cfg;
  } else if (reg == VAIC_REG_WHOAMI) {
    rval = cpu;
  } else if (reg == VAIC_REG_EVENT) {
    if (((g_vaic.ipi_pend[cpu] & (1U << 31)) != 0U) && ((g_vaic.ipi_mask[cpu] & (1U << 31)) == 0U)) {
      g_vaic.ipi_pend[cpu] &= ~(1U << 31);
      vaic_sync_ipi_cpu_locked (cpu);
      rval = (4U << 16) | 1U; /* kAICIackVecTypeIPI | Self */
    } else if (((g_vaic.ipi_pend[cpu] & 1U) != 0U) && ((g_vaic.ipi_mask[cpu] & 1U) == 0U)) {
      g_vaic.ipi_pend[cpu] &= ~1U;
      vaic_sync_ipi_cpu_locked (cpu);
      rval = (4U << 16) | 4U; /* kAICIackVecTypeIPI | Other */
    } else if (g_vaic.ext_active_words != 0U) {
      uint32_t active;
      uint32_t bit_idx;
      uint32_t bit;
      uint32_t hwirq;

      idx     = (uint32_t)__builtin_ctz (g_vaic.ext_active_words);
      active  = (g_vaic.hw_pend[idx] | g_vaic.sw_pend[idx]) & ~g_vaic.ext_mask[idx];
      bit_idx = (uint32_t)__builtin_ctz (active);
      bit     = 1U << bit_idx;
      hwirq   = (idx << 5) | bit_idx;

      /* AIC hardware auto-masks an external interrupt when acknowledged via EVENT. */
      g_vaic.ext_mask[idx] |= bit;
      g_vaic.hw_pend[idx] &= ~bit;
      vaic_sync_ext_word_locked (idx);
      spi_disable_bit = hwirq + 32U;
      rval            = (1U << 16) | (hwirq & 0x3FFU); /* kAICIackVecTypeHW | hwirq */
    } else {
      rval = 0U; /* kAICIackVecTypeNone */
    }
  } else if (reg == VAIC_REG_IPI_SET) {
    if (is_write != 0U) {
      if ((wval & (1U << 31)) != 0U) {
        g_vaic.ipi_pend[cpu] |= (1U << 31);
        vaic_sync_ipi_cpu_locked (cpu);
      }
      for (idx = 0U; idx < g_vaic.num_cpus; idx++) {
        if ((wval & (1U << idx)) != 0U) {
          g_vaic.ipi_pend[idx] |= 1U;
          vaic_sync_ipi_cpu_locked (idx);
        }
      }
    }
  } else if (reg == VAIC_REG_IPI_CLR) {
    if (is_write != 0U) {
      g_vaic.ipi_pend[cpu] &= ~wval;
      vaic_sync_ipi_cpu_locked (cpu);
    }
  } else if ((reg >= VAIC_REG_TARGET_BASE) && (reg < (VAIC_REG_TARGET_BASE + (VAIC_NUM_EXT_INTS * 4U)))) {
    idx = (reg - VAIC_REG_TARGET_BASE) >> 2;
    if (is_write != 0U) {
      g_vaic.target_cpu[idx] = wval;
    }
    rval = g_vaic.target_cpu[idx];
  } else if ((reg >= VAIC_REG_SW_SET_BASE) && (reg < (VAIC_REG_SW_SET_BASE + (VAIC_EXT_WORDS * 4U)))) {
    idx = (reg - VAIC_REG_SW_SET_BASE) >> 2;
    if (is_write != 0U) {
      g_vaic.sw_pend[idx] |= wval;
      vaic_sync_ext_word_locked (idx);
      if ((cpu != 0U) && (g_vaic.ext_active_words != 0U)) {
        poke_bsp = 1;
      }
    }
    rval = g_vaic.sw_pend[idx];
  } else if ((reg >= VAIC_REG_SW_CLR_BASE) && (reg < (VAIC_REG_SW_CLR_BASE + (VAIC_EXT_WORDS * 4U)))) {
    idx = (reg - VAIC_REG_SW_CLR_BASE) >> 2;
    if (is_write != 0U) {
      g_vaic.sw_pend[idx] &= ~wval;
      vaic_sync_ext_word_locked (idx);
    }
    rval = g_vaic.sw_pend[idx];
  } else if ((reg >= VAIC_REG_MASK_SET) && (reg < (VAIC_REG_MASK_SET + (VAIC_EXT_WORDS * 4U)))) {
    idx = (reg - VAIC_REG_MASK_SET) >> 2;
    if (is_write != 0U) {
      spi_word_idx  = idx;
      spi_mask_mask = wval & ~g_vaic.ext_mask[idx];
      g_vaic.ext_mask[idx] |= wval;
      vaic_sync_ext_word_locked (idx);
    }
    rval = g_vaic.ext_mask[idx];
  } else if ((reg >= VAIC_REG_MASK_CLR) && (reg < (VAIC_REG_MASK_CLR + (VAIC_EXT_WORDS * 4U)))) {
    idx = (reg - VAIC_REG_MASK_CLR) >> 2;
    if (is_write != 0U) {
      uint32_t newly_unmasked = wval & g_vaic.ext_mask[idx];
      spi_word_idx            = idx;
      spi_enable_mask         = newly_unmasked & ~g_vaic.hw_pend[idx];
      g_vaic.ext_mask[idx] &= ~wval;
      vaic_sync_ext_word_locked (idx);
      if ((cpu != 0U) && (g_vaic.ext_active_words != 0U)) {
        poke_bsp = 1;
      }
    }
    rval = g_vaic.ext_mask[idx];
  } else if ((reg >= VAIC_REG_HW_STATE) && (reg < (VAIC_REG_HW_STATE + (VAIC_EXT_WORDS * 4U)))) {
    idx  = (reg - VAIC_REG_HW_STATE) >> 2;
    rval = g_vaic.hw_pend[idx] | g_vaic.sw_pend[idx];
  } else if ((reg >= VAIC_REG_CPU_BASE) && (reg < (VAIC_REG_CPU_BASE + (VAIC_MAX_CPUS * VAIC_REG_CPU_STRIDE)))) {
    uint32_t sub     = (reg - VAIC_REG_CPU_BASE) & (VAIC_REG_CPU_STRIDE - 1U);
    uint32_t tgt_cpu = (reg - VAIC_REG_CPU_BASE) / VAIC_REG_CPU_STRIDE;
    if (sub == VAIC_REG_CPU_CFG_OFF) {
      if (is_write != 0U) {
        g_vaic.cpu_cfg[tgt_cpu] = wval;
      }
      rval = g_vaic.cpu_cfg[tgt_cpu];
    } else if (sub == VAIC_REG_CPU_IMSK_SET) {
      if (is_write != 0U) {
        g_vaic.ipi_mask[tgt_cpu] |= wval;
        vaic_sync_ipi_cpu_locked (tgt_cpu);
      }
      rval = g_vaic.ipi_mask[tgt_cpu];
    } else if (sub == VAIC_REG_CPU_IMSK_CLR) {
      if (is_write != 0U) {
        g_vaic.ipi_mask[tgt_cpu] &= ~wval;
        vaic_sync_ipi_cpu_locked (tgt_cpu);
      }
      rval = g_vaic.ipi_mask[tgt_cpu];
    }
  }

  el2_spin_unlock (&g_vaic_lock);

  /* Perform GICD MMIO and cross-CPU SGI outside g_vaic_lock. */
  if (spi_disable_bit != 0U) {
    gic_disable_spi (spi_disable_bit);
  }
  while (spi_mask_mask != 0U) {
    uint32_t bit_idx = (uint32_t)__builtin_ctz (spi_mask_mask);
    gic_disable_spi (((spi_word_idx << 5) | bit_idx) + 32U);
    spi_mask_mask &= spi_mask_mask - 1U;
  }
  while (spi_enable_mask != 0U) {
    uint32_t bit_idx = (uint32_t)__builtin_ctz (spi_enable_mask);
    gic_enable_spi (((spi_word_idx << 5) | bit_idx) + 32U);
    spi_enable_mask &= spi_enable_mask - 1U;
  }
  if (poke_bsp) {
    gic_send_sgi (g_cpus[0].hw_mpidr, GIC_SGI_IPI);
  }

  return rval;
}

static uint32_t
vsmp_access (uint32_t reg, uint32_t is_write, uint32_t wval)
{
  if (reg == VSMP_REG_INFO) {
    return (0x534D50U << 8) | (smp_get_cpu_count () & 0xFFU);
  }
  if (reg == VSMP_REG_CPU_ONLINE) {
    return smp_get_online_mask ();
  }
  if (reg == VSMP_REG_CPU_ON) {
    if (is_write != 0U) {
      (void)smp_start_cpu (wval);
    }
    return smp_get_online_mask ();
  }
  if (reg == VSMP_REG_LAST_STATUS) {
    return (uint32_t)smp_get_last_status ();
  }
  return 0U;
}

static mmio_slot_t *
mmio_find_or_create_locked (uint32_t offset_qword)
{
  uint32_t idx;

  for (idx = 0U; idx < g_mmio_count; idx++) {
    if (g_mmio_table[idx].offset_qword == offset_qword) {
      return &g_mmio_table[idx];
    }
  }

  if (g_mmio_count >= MMIO_TABLE_CAPACITY) {
    return 0;
  }

  g_mmio_table[g_mmio_count].offset_qword = offset_qword;
  g_mmio_table[g_mmio_count].read_logs    = 0U;
  g_mmio_table[g_mmio_count].write_logs   = 0U;
  g_mmio_table[g_mmio_count].value        = 0ULL;
  return &g_mmio_table[g_mmio_count++];
}

void
mmio_init (uint64_t vmmio_base, uint64_t vmmio_size, uint32_t cpu_count)
{
  uint32_t idx;

  g_vmmio_base       = vmmio_base;
  g_vmmio_size       = vmmio_size;
  g_mmio_count       = 0U;
  g_vaic_lock.lock   = 0U;
  g_mmio_lock.lock   = 0U;
  g_vaic_irq_pending = 0U;

  if (cpu_count == 0U) {
    cpu_count = 1U;
  } else if (cpu_count > VAIC_MAX_CPUS) {
    cpu_count = VAIC_MAX_CPUS;
  }

  g_vaic.num_cpus         = cpu_count;
  g_vaic.cfg              = 0U;
  g_vaic.ext_active_words = 0U;
  g_vaic.ipi_active_cpus  = 0U;
  g_vaic.log_count        = 0U;
  g_vaic.spi_log_count    = 0U;
  for (idx = 0U; idx < VAIC_NUM_EXT_INTS; idx++) {
    g_vaic.target_cpu[idx] = 0U;
  }
  for (idx = 0U; idx < VAIC_EXT_WORDS; idx++) {
    g_vaic.hw_pend[idx]  = 0U;
    g_vaic.sw_pend[idx]  = 0U;
    g_vaic.ext_mask[idx] = 0xFFFFFFFFU;
  }
  for (idx = 0U; idx < VAIC_MAX_CPUS; idx++) {
    g_vaic.cpu_cfg[idx]  = 0U;
    g_vaic.ipi_mask[idx] = 0x80000001U;
    g_vaic.ipi_pend[idx] = 0U;
  }
}

int
mmio_handle_trap (monitor_trap_frame_t *frame)
{
  uint64_t     hpfar;
  uint64_t     ipa;
  uint32_t     iss;
  uint32_t     isv;
  uint32_t     sas;
  uint32_t     sse;
  uint32_t     srt;
  uint32_t     sf;
  uint32_t     wnr;
  uint32_t     bits;
  uint64_t     mask;
  uint64_t     offset;
  uint32_t     qword_off;
  uint32_t     bit_shift;
  mmio_slot_t *slot;
  uint64_t     val;
  int          should_log;

  if (g_vmmio_size == 0ULL) {
    return 0;
  }

  __asm__ volatile ("mrs %0, hpfar_el2" : "=r"(hpfar));
  ipa = ((hpfar & ~0xFULL) << 8) | (frame->far & 0xFFFULL);
  if ((ipa < g_vmmio_base) || (ipa >= (g_vmmio_base + g_vmmio_size))) {
    return 0;
  }

  iss = (uint32_t)(frame->esr & 0x01FFFFFFU);
  isv = (iss >> 24) & 1U;
  if (isv == 0U) {
    return 0;
  }

  sas = (iss >> 22) & 3U;
  sse = (iss >> 21) & 1U;
  srt = (iss >> 16) & 0x1FU;
  sf  = (iss >> 15) & 1U;
  wnr = (iss >> 6) & 1U;

  bits   = 8U << sas;
  mask   = (bits == 64U) ? ~0ULL : ((1ULL << bits) - 1ULL);
  offset = ipa - g_vmmio_base;

  /* Dedicated Virtual AIC v1 (aic,1) register window. */
  if ((offset >= VAIC_MMIO_OFFSET) && (offset < (VAIC_MMIO_OFFSET + VAIC_MMIO_SIZE))) {
    uint32_t aic_reg = (uint32_t)(offset - VAIC_MMIO_OFFSET);
    uint32_t wval    = (wnr != 0U) ? (uint32_t)(((srt < 31U) ? frame->x[srt] : 0ULL) & mask) : 0U;
    uint32_t rval    = vaic_access (aic_reg, wnr, wval);

    if ((wnr == 0U) && (srt < 31U)) {
      val = ((uint64_t)rval) & mask;
      if ((sse != 0U) && (bits < 64U) && ((val & (1ULL << (bits - 1U))) != 0ULL)) {
        val |= ~mask;
      }
      if (sf == 0U) {
        val &= 0xFFFFFFFFULL;
      }
      frame->x[srt] = val;
    }

    if (__atomic_fetch_add (&g_vaic.log_count, 1U, __ATOMIC_RELAXED) < 8U) {
      uart_puts ("[A64CoreMonitor] vAIC ");
      uart_puts ((wnr == 0U) ? "RD " : "WR ");
      uart_put_hex64 ((uint64_t)aic_reg);
      uart_puts (" val=");
      uart_put_hex64 ((uint64_t)((wnr == 0U) ? rval : wval));
      uart_puts ("\n");
    }

    frame->elr += 4ULL;
    return 2;
  }

  /* Dedicated Virtual SMP doorbell window (a64core,arm-smp). */
  if ((offset >= AC_MONITOR_VSMP_OFFSET) && (offset < (AC_MONITOR_VSMP_OFFSET + AC_MONITOR_VSMP_SIZE))) {
    uint32_t smp_reg = (uint32_t)(offset - AC_MONITOR_VSMP_OFFSET);
    uint32_t wval    = (wnr != 0U) ? (uint32_t)(((srt < 31U) ? frame->x[srt] : 0ULL) & mask) : 0U;
    uint32_t rval    = vsmp_access (smp_reg, wnr, wval);

    if ((wnr == 0U) && (srt < 31U)) {
      val = ((uint64_t)rval) & mask;
      if ((sse != 0U) && (bits < 64U) && ((val & (1ULL << (bits - 1U))) != 0ULL)) {
        val |= ~mask;
      }
      if (sf == 0U) {
        val &= 0xFFFFFFFFULL;
      }
      frame->x[srt] = val;
    }

    frame->elr += 4ULL;
    return 1;
  }

  qword_off = (uint32_t)(offset & ~7ULL);
  bit_shift = (uint32_t)((offset & 7ULL) * 8ULL);
  if ((bit_shift + bits) > 64U) {
    bit_shift = 0U;
  }

  el2_spin_lock (&g_mmio_lock);
  slot       = mmio_find_or_create_locked (qword_off);
  should_log = 0;

  if (wnr == 0U) {
    val = (slot != 0) ? ((slot->value >> bit_shift) & mask) : 0ULL;
    if ((sse != 0U) && (bits < 64U) && ((val & (1ULL << (bits - 1U))) != 0ULL)) {
      val |= ~mask;
    }

    if (sf == 0U) {
      val &= 0xFFFFFFFFULL;
    }

    if (srt < 31U) {
      frame->x[srt] = val;
    }

    if ((slot == 0) || (slot->read_logs < 2U)) {
      if (slot != 0) {
        slot->read_logs++;
      }

      should_log = 1;
    }
  } else {
    val = ((srt < 31U) ? frame->x[srt] : 0ULL) & mask;
    if (slot != 0) {
      slot->value = (slot->value & ~(mask << bit_shift)) | (val << bit_shift);
      if (slot->write_logs < 2U) {
        slot->write_logs++;
        should_log = 1;
      }
    } else {
      should_log = 1;
    }
  }
  el2_spin_unlock (&g_mmio_lock);

  if (should_log) {
    uart_puts ("[A64CoreMonitor] mmio ");
    uart_puts ((wnr == 0U) ? "RD " : "WR ");
    uart_put_hex64 (offset);
    uart_puts (" val=");
    uart_put_hex64 (val);
    uart_puts (" ELR=");
    uart_put_hex64 (frame->elr);
    uart_puts ("\n");
  }

  frame->elr += 4ULL;
  return 1;
}
