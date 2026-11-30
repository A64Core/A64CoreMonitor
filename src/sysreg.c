/** @file
  Stateful EL2 system register emulation for Apple IMPDEF registers (S3_x_C15_*),
  including per-CPU fast sysregs and Apple Fast IPI (IPI_RR_LOCAL/GLOBAL/SR/CR_EL1).

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#include "monitor.h"

#define SYSREG_TABLE_CAPACITY 64U

#define SYSREG_ENCODE(op0, op1, crn, crm, op2)                                                                         \
  ((((uint32_t)(op0) & 0x3U) << 16) | (((uint32_t)(op1) & 0x7U) << 12) | (((uint32_t)(crn) & 0xFU) << 8) |             \
   (((uint32_t)(crm) & 0xFU) << 4) | ((uint32_t)(op2) & 0x7U))

/* Well-known Apple Silicon architectural IMPDEF system register encodings. */
#define SYSREG_APL_SPRR_CONFIG_EL1  SYSREG_ENCODE (3, 6, 15, 1, 0)
#define SYSREG_APL_SPRR_PERM_EL1    SYSREG_ENCODE (3, 6, 15, 1, 6)
#define SYSREG_APL_AMXIDR_EL1       SYSREG_ENCODE (3, 6, 15, 2, 7)
#define SYSREG_APL_GXF_STATUS_EL1   SYSREG_ENCODE (3, 6, 15, 12, 4)
#define SYSREG_APL_APCTL_EL1        SYSREG_ENCODE (3, 4, 15, 0, 4)
#define SYSREG_APL_KERNKEYLO_EL1    SYSREG_ENCODE (3, 4, 15, 1, 0)
#define SYSREG_APL_KERNKEYHI_EL1    SYSREG_ENCODE (3, 4, 15, 1, 1)
#define SYSREG_APL_AMX_STATE_EL12   SYSREG_ENCODE (3, 4, 15, 1, 3)
#define SYSREG_APL_AMX_CONFIG_EL1   SYSREG_ENCODE (3, 4, 15, 1, 4)
#define SYSREG_APL_CNTPCT_ALIAS     SYSREG_ENCODE (3, 4, 15, 10, 5)
#define SYSREG_APL_CNTVCT_ALIAS     SYSREG_ENCODE (3, 4, 15, 10, 6)
#define SYSREG_APL_IPI_RR_LOCAL_EL1 SYSREG_ENCODE (3, 5, 15, 0, 0)
#define SYSREG_APL_IPI_RR_GLOBAL    SYSREG_ENCODE (3, 5, 15, 0, 1)
#define SYSREG_APL_IPI_SR_EL1       SYSREG_ENCODE (3, 5, 15, 1, 1)
#define SYSREG_APL_IPI_CR_EL1       SYSREG_ENCODE (3, 5, 15, 3, 1)
#define SYSREG_APL_CYC_OVRD         SYSREG_ENCODE (3, 5, 15, 5, 0)
#define SYSREG_APL_HIST_TRIG        SYSREG_ENCODE (3, 5, 15, 10, 1)
#define SYSREG_APL_PMCR0_EL1        SYSREG_ENCODE (3, 1, 15, 0, 0)

/* Architectural EL1 virtual-memory control registers trapped while HCR_EL2.TVM=1. */
#define SYSREG_ARM_SCTLR_EL1      SYSREG_ENCODE (3, 0, 1, 0, 0)
#define SYSREG_ARM_TTBR0_EL1      SYSREG_ENCODE (3, 0, 2, 0, 0)
#define SYSREG_ARM_TTBR1_EL1      SYSREG_ENCODE (3, 0, 2, 0, 1)
#define SYSREG_ARM_TCR_EL1        SYSREG_ENCODE (3, 0, 2, 0, 2)
#define SYSREG_ARM_AFSR0_EL1      SYSREG_ENCODE (3, 0, 5, 1, 0)
#define SYSREG_ARM_AFSR1_EL1      SYSREG_ENCODE (3, 0, 5, 1, 1)
#define SYSREG_ARM_ESR_EL1        SYSREG_ENCODE (3, 0, 5, 2, 0)
#define SYSREG_ARM_FAR_EL1        SYSREG_ENCODE (3, 0, 6, 0, 0)
#define SYSREG_ARM_MAIR_EL1       SYSREG_ENCODE (3, 0, 10, 2, 0)
#define SYSREG_ARM_AMAIR_EL1      SYSREG_ENCODE (3, 0, 10, 3, 0)
#define SYSREG_ARM_CONTEXTIDR_EL1 SYSREG_ENCODE (3, 0, 13, 0, 1)

#define HCR_EL2_DC_BIT  (1ULL << 12)
#define HCR_EL2_TVM_BIT (1ULL << 26)

static inline uint64_t
read_live_cntpct (void)
{
  uint64_t val;

  __asm__ volatile ("isb\n\tmrs %0, cntpct_el0" : "=r"(val));
  return val;
}

static inline uint64_t
read_live_cntvct (void)
{
  uint64_t val;

  __asm__ volatile ("isb\n\tmrs %0, cntvct_el0" : "=r"(val));
  return val;
}

typedef struct {
  uint32_t id;
  uint8_t  used;
  uint8_t  read_logs;
  uint8_t  write_logs;
  uint8_t  pad;
  uint64_t value;
} sysreg_slot_t;

static sysreg_slot_t g_sysreg_table[AC_MONITOR_MAX_CPUS][SYSREG_TABLE_CAPACITY];

static sysreg_slot_t *
sysreg_find_or_create (uint32_t cpu_idx, uint32_t id)
{
  sysreg_slot_t *table;
  uint32_t       slot_idx = ((id * 2654435761U) >> 26) & (SYSREG_TABLE_CAPACITY - 1U);
  uint32_t       probe;

  if (cpu_idx >= AC_MONITOR_MAX_CPUS) {
    cpu_idx = 0U;
  }
  table = g_sysreg_table[cpu_idx];

  for (probe = 0U; probe < SYSREG_TABLE_CAPACITY; probe++) {
    sysreg_slot_t *slot = &table[(slot_idx + probe) & (SYSREG_TABLE_CAPACITY - 1U)];

    if (slot->used == 0U) {
      slot->id         = id;
      slot->used       = 1U;
      slot->read_logs  = 0U;
      slot->write_logs = 0U;
      slot->value      = 0ULL;
      return slot;
    }

    if (slot->id == id) {
      return slot;
    }
  }

  return 0;
}

static void
sysreg_seed_all (uint32_t id, uint64_t init_value)
{
  uint32_t cpu_idx;

  for (cpu_idx = 0U; cpu_idx < AC_MONITOR_MAX_CPUS; cpu_idx++) {
    sysreg_slot_t *slot = sysreg_find_or_create (cpu_idx, id);
    if (slot != 0) {
      slot->value = init_value;
    }
  }
}

void
sysreg_init (void)
{
  uint32_t cpu_idx;
  uint32_t idx;

  for (cpu_idx = 0U; cpu_idx < AC_MONITOR_MAX_CPUS; cpu_idx++) {
    for (idx = 0U; idx < SYSREG_TABLE_CAPACITY; idx++) {
      g_sysreg_table[cpu_idx][idx].id         = 0U;
      g_sysreg_table[cpu_idx][idx].used       = 0U;
      g_sysreg_table[cpu_idx][idx].read_logs  = 0U;
      g_sysreg_table[cpu_idx][idx].write_logs = 0U;
      g_sysreg_table[cpu_idx][idx].value      = 0ULL;
    }
  }

  /* Seed architectural status bits expected by early Apple Silicon kernels. */
  sysreg_seed_all (SYSREG_APL_GXF_STATUS_EL1, 0x1ULL);
  sysreg_seed_all (SYSREG_APL_AMXIDR_EL1, 0x2ULL);
  sysreg_seed_all (SYSREG_APL_SPRR_CONFIG_EL1, 0x0ULL);
  sysreg_seed_all (SYSREG_APL_SPRR_PERM_EL1, 0x0ULL);
  sysreg_seed_all (SYSREG_APL_APCTL_EL1, 0x0ULL);
  sysreg_seed_all (SYSREG_APL_CYC_OVRD, 0x0ULL);
}

int
sysreg_emulate_access (uint32_t is_read, uint32_t id, uint64_t *val_inout, uint64_t elr)
{
  monitor_cpu_t *cpu;
  sysreg_slot_t *slot;
  uint64_t       val;
  int            should_log;

  if (val_inout == 0) {
    return 0;
  }

  /* Pass through EL1 VM register writes trapped while HCR_EL2.DC|TVM is active on secondary boot. */
  if (is_read == 0U) {
    uint64_t wval = *val_inout;

    switch (id) {
      case SYSREG_ARM_SCTLR_EL1:
        if ((wval & 1ULL) != 0ULL) {
          uint64_t hcr;

          __asm__ volatile ("mrs %0, hcr_el2" : "=r"(hcr));
          hcr &= ~(HCR_EL2_DC_BIT | HCR_EL2_TVM_BIT);
          __asm__ volatile ("msr hcr_el2, %0\n\tisb\n\t"
                            "msr sctlr_el1, %1\n\tisb\n\t"
                            "tlbi vmalle1\n\tdsb nsh\n\tisb"
                            :
                            : "r"(hcr), "r"(wval)
                            : "memory");
        } else {
          __asm__ volatile ("msr sctlr_el1, %0\n\tisb" : : "r"(wval) : "memory");
        }
        return 1;
      case SYSREG_ARM_TTBR0_EL1:
        __asm__ volatile ("msr ttbr0_el1, %0\n\tisb" : : "r"(wval) : "memory");
        return 1;
      case SYSREG_ARM_TTBR1_EL1:
        __asm__ volatile ("msr ttbr1_el1, %0\n\tisb" : : "r"(wval) : "memory");
        return 1;
      case SYSREG_ARM_TCR_EL1:
        __asm__ volatile ("msr tcr_el1, %0\n\tisb" : : "r"(wval) : "memory");
        return 1;
      case SYSREG_ARM_MAIR_EL1:
        __asm__ volatile ("msr mair_el1, %0\n\tisb" : : "r"(wval) : "memory");
        return 1;
      case SYSREG_ARM_AMAIR_EL1:
        __asm__ volatile ("msr amair_el1, %0\n\tisb" : : "r"(wval) : "memory");
        return 1;
      case SYSREG_ARM_CONTEXTIDR_EL1:
        __asm__ volatile ("msr contextidr_el1, %0\n\tisb" : : "r"(wval) : "memory");
        return 1;
      case SYSREG_ARM_AFSR0_EL1:
        __asm__ volatile ("msr afsr0_el1, %0" : : "r"(wval) : "memory");
        return 1;
      case SYSREG_ARM_AFSR1_EL1:
        __asm__ volatile ("msr afsr1_el1, %0" : : "r"(wval) : "memory");
        return 1;
      case SYSREG_ARM_ESR_EL1:
        __asm__ volatile ("msr esr_el1, %0" : : "r"(wval) : "memory");
        return 1;
      case SYSREG_ARM_FAR_EL1:
        __asm__ volatile ("msr far_el1, %0" : : "r"(wval) : "memory");
        return 1;
      default:
        break;
    }
  }

  /* Fast-path dynamic hardware counter aliases (Apple CNTPCT/CNTVCT alias). */
  if (is_read != 0U) {
    if (id == SYSREG_APL_CNTPCT_ALIAS) {
      *val_inout = read_live_cntpct ();
      return 1;
    }
    if (id == SYSREG_APL_CNTVCT_ALIAS) {
      *val_inout = read_live_cntvct ();
      return 1;
    }
  }

  /* Apple Fast IPI architectural system registers (per-CPU). */
  cpu = monitor_current_cpu ();
  if (id == SYSREG_APL_IPI_RR_LOCAL_EL1) {
    if (is_read != 0U) {
      *val_inout = 0ULL;
    } else {
      smp_send_fast_ipi (0, *val_inout);
    }
    return 1;
  }
  if (id == SYSREG_APL_IPI_RR_GLOBAL) {
    if (is_read != 0U) {
      *val_inout = 0ULL;
    } else {
      smp_send_fast_ipi (1, *val_inout);
    }
    return 1;
  }
  if (id == SYSREG_APL_IPI_SR_EL1) {
    if (is_read != 0U) {
      *val_inout = (__atomic_load_n (&cpu->ipi_pending, __ATOMIC_ACQUIRE) != 0U) ? 1ULL : 0ULL;
    } else if ((*val_inout & 1ULL) != 0ULL) {
      __atomic_store_n (&cpu->ipi_pending, 0U, __ATOMIC_RELEASE);
      gic_sync_vfiq ();
    }
    return 1;
  }
  if (id == SYSREG_APL_IPI_CR_EL1) {
    if (is_read != 0U) {
      *val_inout = cpu->ipi_cr_el1;
    } else {
      cpu->ipi_cr_el1 = *val_inout;
    }
    return 1;
  }

  /* Fast-path per-CPU GXF & SPRR architectural registers. */
  val = (is_read == 0U) ? *val_inout : 0ULL;
  if (gxf_sysreg_access (is_read, id, &val)) {
    if (is_read != 0U) {
      *val_inout = val;
    }

    return 1;
  }

  /* Keep per-CPU backing slots coherent with vectors.S assembly fast paths. */
  {
    int fast_idx = -1;

    switch (id) {
      case SYSREG_APL_AMX_CONFIG_EL1:
        fast_idx = 0;
        break;
      case SYSREG_APL_AMX_STATE_EL12:
        fast_idx = 1;
        break;
      case SYSREG_APL_KERNKEYLO_EL1:
        fast_idx = 2;
        break;
      case SYSREG_APL_KERNKEYHI_EL1:
        fast_idx = 3;
        break;
      case SYSREG_APL_HIST_TRIG:
        fast_idx = 4;
        break;
      case SYSREG_APL_PMCR0_EL1:
        fast_idx = 5;
        break;
      case SYSREG_APL_APCTL_EL1:
        fast_idx = 6;
        break;
      default:
        break;
    }

    if (fast_idx >= 0) {
      if (is_read != 0U) {
        *val_inout = cpu->fast_sysregs[fast_idx];
      } else {
        cpu->fast_sysregs[fast_idx] = *val_inout;
      }

      return 1;
    }
  }

  if (id == SYSREG_APL_CYC_OVRD) {
    if (is_read != 0U) {
      *val_inout = cpu->cyc_ovrd_el1;
    } else {
      cpu->cyc_ovrd_el1 = *val_inout;
    }
    return 1;
  }

  slot       = sysreg_find_or_create (cpu->cpu_idx, id);
  should_log = 0;

  if (is_read != 0U) {
    val        = (slot != 0) ? slot->value : 0ULL;
    *val_inout = val;

    if ((slot == 0) || (slot->read_logs < 2U)) {
      if (slot != 0) {
        slot->read_logs++;
      }

      should_log = 1;
    }
  } else {
    val = *val_inout;
    if (slot != 0) {
      slot->value = val;
      if (slot->write_logs < 2U) {
        slot->write_logs++;
        should_log = 1;
      }
    } else {
      should_log = 1;
    }
  }

  if (should_log) {
    uart_puts ("[A64CoreMonitor] sysreg ");
    uart_puts ((is_read != 0U) ? "MRS " : "MSR ");
    uart_put_hex64 ((uint64_t)id);
    uart_puts (" val=");
    uart_put_hex64 (val);
    uart_puts (" ELR=");
    uart_put_hex64 (elr);
    uart_puts ("\n");
  }

  return 1;
}

void
sysreg_handle_trap (monitor_trap_frame_t *frame)
{
  uint32_t iss;
  uint32_t is_read;
  uint32_t rt;
  uint32_t op0;
  uint32_t op1;
  uint32_t crn;
  uint32_t crm;
  uint32_t op2;
  uint32_t id;
  uint64_t val;

  iss     = (uint32_t)(frame->esr & 0x01FFFFFFU);
  is_read = iss & 1U;
  rt      = (iss >> 5) & 0x1FU;
  op0     = (iss >> 20) & 0x3U;
  op2     = (iss >> 17) & 0x7U;
  op1     = (iss >> 14) & 0x7U;
  crn     = (iss >> 10) & 0xFU;
  crm     = (iss >> 1) & 0xFU;
  id      = SYSREG_ENCODE (op0, op1, crn, crm, op2);

  val = ((is_read == 0U) && (rt < 31U)) ? frame->x[rt] : 0ULL;
  if (sysreg_emulate_access (is_read, id, &val, frame->elr)) {
    if ((is_read != 0U) && (rt < 31U)) {
      frame->x[rt] = val;
    }
  }

  frame->elr += 4ULL;
}
