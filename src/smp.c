/** @file
  SMP per-CPU state, PSCI CPU_ON bringup, and Apple Fast IPI delivery for A64CoreMonitor.

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#include "monitor.h"

#define PSCI_CPU_ON_64 0xC4000003ULL

monitor_cpu_t g_cpus[AC_MONITOR_MAX_CPUS];

static uint32_t       g_smp_cpu_count        = 1U;
static int32_t        g_smp_last_status      = 0;
static uint64_t       g_secondary_entry_phys = 0ULL;
static el2_spinlock_t g_smp_lock             = {0U};

static void
smp_clean_dcache_all (void)
{
  uint64_t clidr;
  uint64_t mmfr2;
  uint32_t loc;
  uint32_t ccidx;
  uint32_t level;

  __asm__ volatile ("mrs %0, clidr_el1" : "=r"(clidr));
  __asm__ volatile ("mrs %0, id_aa64mmfr2_el1" : "=r"(mmfr2));
  loc   = (uint32_t)((clidr >> 24) & 7ULL);
  ccidx = (((mmfr2 >> 20) & 0xFULL) != 0ULL) ? 1U : 0U;

  for (level = 0U; level < loc; level++) {
    uint32_t ctype = (uint32_t)((clidr >> (level * 3U)) & 7ULL);
    uint64_t ccsidr;
    uint32_t line_shift;
    uint32_t ways;
    uint32_t sets;
    uint32_t way_shift;
    uint32_t w;

    if ((ctype < 2U) || (ctype > 4U)) {
      continue;
    }

    __asm__ volatile ("msr csselr_el1, %0\n\tisb\n\tmrs %1, ccsidr_el1"
                      : "=r"(ccsidr)
                      : "r"((uint64_t)(level << 1))
                      : "memory");

    line_shift = (uint32_t)(ccsidr & 7ULL) + 4U;
    if (ccidx != 0U) {
      ways = (uint32_t)((ccsidr >> 3) & 0x1FFFFFULL) + 1U;
      sets = (uint32_t)((ccsidr >> 32) & 0xFFFFFFULL) + 1U;
    } else {
      ways = (uint32_t)((ccsidr >> 3) & 0x3FFULL) + 1U;
      sets = (uint32_t)((ccsidr >> 13) & 0x7FFFULL) + 1U;
    }

    way_shift = (ways > 1U) ? (uint32_t)__builtin_clz (ways - 1U) : 0U;
    for (w = 0U; w < ways; w++) {
      uint32_t s;
      uint64_t way_bits = (ways > 1U) ? ((uint64_t)w << way_shift) : 0ULL;

      for (s = 0U; s < sets; s++) {
        uint64_t sw = ((uint64_t)level << 1) | ((uint64_t)s << line_shift) | way_bits;
        __asm__ volatile ("dc csw, %0" : : "r"(sw) : "memory");
      }
    }
  }

  __asm__ volatile ("dsb sy\n\tisb" : : : "memory");
}

static void
smp_clean_range (const void *buf, uint64_t len)
{
  uint64_t addr = ((uint64_t)(uintptr_t)buf) & ~63ULL;
  uint64_t end  = ((uint64_t)(uintptr_t)buf) + len;

  while (addr < end) {
    __asm__ volatile ("dc cvac, %0" : : "r"(addr) : "memory");
    addr += 64ULL;
  }

  __asm__ volatile ("dsb sy" : : : "memory");
}

static inline uint64_t
read_hw_mpidr (void)
{
  uint64_t val;

  __asm__ volatile ("mrs %0, mpidr_el1" : "=r"(val));
  return val;
}

static int64_t
psci_smc_cpu_on (uint64_t target_mpidr, uint64_t entry_pa, uint64_t context_id)
{
  register uint64_t x0 __asm__ ("x0") = PSCI_CPU_ON_64;
  register uint64_t x1 __asm__ ("x1") = target_mpidr;
  register uint64_t x2 __asm__ ("x2") = entry_pa;
  register uint64_t x3 __asm__ ("x3") = context_id;

  __asm__ volatile ("smc #0" : "+r"(x0) : "r"(x1), "r"(x2), "r"(x3) : "x4", "x5", "x6", "x7", "memory");
  return (int64_t)x0;
}

void
smp_init (const ac_monitor_handoff_t *handoff)
{
  uint32_t i;
  uint32_t count;
  uint64_t boot_hw_mpidr;
  uint64_t boot_aff;
  uint32_t bsp_idx;
  int      all_aff0_zero;
  uint64_t mt_clusters[AC_MONITOR_MAX_CPUS];
  uint32_t mt_cluster_count;

  count = handoff->CpuCount;
  if (count == 0U) {
    count = 1U;
  } else if (count > AC_MONITOR_MAX_CPUS) {
    count = AC_MONITOR_MAX_CPUS;
  }

  g_smp_cpu_count   = count;
  g_smp_last_status = 0;
  if (handoff->SecondaryEntryPhys != 0ULL) {
    g_secondary_entry_phys = handoff->SecondaryEntryPhys;
  } else {
    g_secondary_entry_phys = handoff->KernelEntryPhys & ~0x3FFFULL;
  }
  g_smp_lock.lock = 0U;

  boot_hw_mpidr = read_hw_mpidr ();
  boot_aff      = boot_hw_mpidr & 0x000000FF00FFFFFFULL;
  bsp_idx       = 0U;

  for (i = 0U; i < AC_MONITOR_MAX_CPUS; i++) {
    uint32_t j;

    for (j = 0U; j < 7U; j++) {
      g_cpus[i].fast_sysregs[j] = 0ULL;
    }
    g_cpus[i].probe_fixup       = 0ULL;
    g_cpus[i].cpu_idx           = i;
    g_cpus[i].timer_vfiq_active = 0U;
    g_cpus[i].ipi_pending       = 0U;
    g_cpus[i].gdb_halt_req      = 0U;
    g_cpus[i].fast_sysreg_count = 0ULL;
    g_cpus[i].trap_count        = 0ULL;
    g_cpus[i].trap_gxf          = 0ULL;
    g_cpus[i].trap_emu          = 0ULL;
    g_cpus[i].timer_fiq_count   = 0ULL;
    g_cpus[i].ipi_rx_count      = 0ULL;
    g_cpus[i].ipi_tx_count      = 0ULL;
    g_cpus[i].hw_mpidr          = 0ULL;
    g_cpus[i].vmpidr            = 0x80000000ULL | (uint64_t)i;
    g_cpus[i].gicr_base         = 0ULL;
    g_cpus[i].online            = 0U;
    g_cpus[i].gdb_halted        = 0U;
    g_cpus[i].ipi_cr_el1        = 0ULL;
    g_cpus[i].last_elr          = 0ULL;
    g_cpus[i].last_esr          = 0ULL;
    g_cpus[i].last_far          = 0ULL;
    g_cpus[i].halt_elr          = 0ULL;
    g_cpus[i].halt_spsr         = 0ULL;
    g_cpus[i].halt_sctlr_el1    = 0ULL;
    g_cpus[i].gxf_ptr           = 0;
    g_cpus[i].cyc_ovrd_el1      = 0ULL;
  }

  /* Detect MT=1 topology (all Aff0 == 0) matching AdtCpu.c cluster/core normalization. */
  all_aff0_zero = (count > 1U) ? 1 : 0;
  for (i = 0U; i < count; i++) {
    uint64_t raw = handoff->CpuMpidrs[i];

    if ((raw == 0ULL) && (i == 0U)) {
      raw = boot_aff;
    }
    g_cpus[i].hw_mpidr = raw & 0x000000FF00FFFFFFULL;
    if ((g_cpus[i].hw_mpidr & 0xFFULL) != 0ULL) {
      all_aff0_zero = 0;
    }
    if (g_cpus[i].hw_mpidr == boot_aff) {
      bsp_idx = i;
    }
  }

  mt_cluster_count = 0U;
  for (i = 0U; i < count; i++) {
    uint64_t hw = g_cpus[i].hw_mpidr;

    if (handoff->Size >= AC_MONITOR_HANDOFF_SIZE) {
      g_cpus[i].vmpidr = 0x80000000ULL | ((uint64_t)handoff->CpuAdtReg[i] & 0x00FFFFFFULL);
    } else if (all_aff0_zero || ((boot_hw_mpidr & (1ULL << 24)) != 0ULL)) {
      uint64_t raw_cluster = (hw >> 16) & 0xFFULL;
      uint32_t k;
      uint32_t cluster_id = 0U;
      uint32_t core_id    = (uint32_t)((hw >> 8) & 0xFFULL);

      for (k = 0U; k < mt_cluster_count; k++) {
        if (mt_clusters[k] == raw_cluster) {
          cluster_id = k;
          break;
        }
      }
      if (k == mt_cluster_count) {
        cluster_id                      = mt_cluster_count;
        mt_clusters[mt_cluster_count++] = raw_cluster;
      }

      g_cpus[i].vmpidr = 0x80000000ULL | (((uint64_t)cluster_id & 0xFFULL) << 8) | ((uint64_t)core_id & 0xFFULL);
    } else {
      g_cpus[i].vmpidr = 0x80000000ULL | (hw & 0x00FFFFFFULL);
    }
  }

  g_cpus[bsp_idx].online = 1U;
  __asm__ volatile ("msr tpidr_el2, %0\n\tisb" : : "r"((uint64_t)(uintptr_t)&g_cpus[bsp_idx]) : "memory");

  smp_clean_range (g_cpus, sizeof (g_cpus));
  smp_clean_range (&g_smp_cpu_count, sizeof (g_smp_cpu_count));
  smp_clean_range (&g_secondary_entry_phys, sizeof (g_secondary_entry_phys));

  uart_puts ("[A64CoreMonitor] SMP initialized: cpus=");
  uart_put_hex64 ((uint64_t)g_smp_cpu_count);
  uart_puts (" bsp=");
  uart_put_hex64 ((uint64_t)bsp_idx);
  uart_puts (" secondary_reset=");
  uart_put_hex64 (g_secondary_entry_phys);
  uart_puts ("\n");
}

uint64_t
smp_get_secondary_entry_phys (void)
{
  return g_secondary_entry_phys;
}

uint32_t
smp_get_cpu_count (void)
{
  return g_smp_cpu_count;
}

uint32_t
smp_get_online_mask (void)
{
  uint32_t mask = 0U;
  uint32_t i;

  for (i = 0U; i < g_smp_cpu_count; i++) {
    if (__atomic_load_n (&g_cpus[i].online, __ATOMIC_ACQUIRE) != 0U) {
      mask |= (1U << i);
    }
  }
  return mask;
}

int32_t
smp_get_last_status (void)
{
  return g_smp_last_status;
}

int32_t
smp_start_cpu (uint32_t cpu_idx)
{
  uint64_t entry_pa;
  uint64_t target_mpidr;
  int64_t  rc;
  uint32_t wait_loops;

  if (cpu_idx >= g_smp_cpu_count) {
    g_smp_last_status = -2; /* PSCI_INVALID_PARAMETERS */
    return g_smp_last_status;
  }

  if (__atomic_load_n (&g_cpus[cpu_idx].online, __ATOMIC_ACQUIRE) != 0U) {
    g_smp_last_status = 0;
    return 0;
  }

  el2_spin_lock (&g_smp_lock);
  if (__atomic_load_n (&g_cpus[cpu_idx].online, __ATOMIC_ACQUIRE) != 0U) {
    el2_spin_unlock (&g_smp_lock);
    g_smp_last_status = 0;
    return 0;
  }

  entry_pa     = (uint64_t)(uintptr_t)_secondary_entry;
  target_mpidr = g_cpus[cpu_idx].hw_mpidr;

  /* Clean all dirty BSP D-cache lines to PoC so secondary CPUs starting with MMU off see fresh kernel tables. */
  smp_clean_dcache_all ();
  smp_clean_range (&g_cpus[cpu_idx], sizeof (g_cpus[cpu_idx]));
  smp_clean_range (&g_secondary_entry_phys, sizeof (g_secondary_entry_phys));

  rc                = psci_smc_cpu_on (target_mpidr, entry_pa, (uint64_t)cpu_idx);
  g_smp_last_status = (int32_t)rc;
  el2_spin_unlock (&g_smp_lock);

  uart_puts ("[A64CoreMonitor] PSCI CPU_ON cpu=");
  uart_put_hex64 ((uint64_t)cpu_idx);
  uart_puts (" mpidr=");
  uart_put_hex64 (target_mpidr);
  uart_puts (" entry=");
  uart_put_hex64 (entry_pa);
  uart_puts (" rc=");
  uart_put_hex64 ((uint64_t)rc);
  uart_puts ("\n");

  if (rc == 0) {
    for (wait_loops = 0U; wait_loops < 500U; wait_loops++) {
      if (__atomic_load_n (&g_cpus[cpu_idx].online, __ATOMIC_ACQUIRE) != 0U) {
        break;
      }
      el2_delay_us (100U);
    }
    if (__atomic_load_n (&g_cpus[cpu_idx].online, __ATOMIC_ACQUIRE) == 0U) {
      uart_puts ("[A64CoreMonitor] WARNING: secondary CPU did not reach EL2 within 50ms idx=");
      uart_put_hex64 ((uint64_t)cpu_idx);
      uart_puts ("\n");
    }
  }

  return (int32_t)rc;
}

void
smp_send_fast_ipi (int is_global, uint64_t val)
{
  monitor_cpu_t *self = monitor_current_cpu ();
  uint32_t       type = (uint32_t)((val >> 28) & 3ULL);
  uint32_t       target_core;
  uint32_t       target_cluster;
  uint64_t       target_aff16;
  uint32_t       i;

  /* Type 1 = retract deferred IPI (no-op since deferred IPIs are delivered immediately). */
  if (type == 1U) {
    return;
  }

  target_core    = (uint32_t)(val & 0xFFULL);
  target_cluster = is_global ? (uint32_t)((val >> 16) & 0xFFULL) : (uint32_t)((self->vmpidr >> 8) & 0xFFULL);
  target_aff16   = (((uint64_t)target_cluster & 0xFFULL) << 8) | ((uint64_t)target_core & 0xFFULL);

  for (i = 0U; i < g_smp_cpu_count; i++) {
    if ((g_cpus[i].vmpidr & 0xFFFFULL) == target_aff16) {
      monitor_cpu_t *target = &g_cpus[i];

      self->ipi_tx_count++;
      __atomic_store_n (&target->ipi_pending, 1U, __ATOMIC_RELEASE);
      if (target == self) {
        gic_sync_vfiq ();
      } else if (__atomic_load_n (&target->online, __ATOMIC_ACQUIRE) != 0U) {
        __asm__ volatile ("dsb ishst" : : : "memory");
        gic_send_sgi (target->hw_mpidr, GIC_SGI_IPI);
      }
      return;
    }
  }
}

void
smp_halt_other_cpus (void)
{
  monitor_cpu_t *self = monitor_current_cpu ();
  uint32_t       i;
  uint32_t       spins;

  for (i = 0U; i < g_smp_cpu_count; i++) {
    if ((i != self->cpu_idx) && (__atomic_load_n (&g_cpus[i].online, __ATOMIC_ACQUIRE) != 0U)) {
      __atomic_store_n (&g_cpus[i].gdb_halt_req, 1U, __ATOMIC_RELEASE);
      __asm__ volatile ("dsb ishst" : : : "memory");
      gic_send_sgi (g_cpus[i].hw_mpidr, GIC_SGI_GDB_HALT);
    }
  }

  for (spins = 0U; spins < 5000U; spins++) {
    int all_halted = 1;

    for (i = 0U; i < g_smp_cpu_count; i++) {
      if ((i != self->cpu_idx) && (__atomic_load_n (&g_cpus[i].online, __ATOMIC_ACQUIRE) != 0U) &&
          (__atomic_load_n (&g_cpus[i].gdb_halted, __ATOMIC_ACQUIRE) == 0U)) {
        all_halted = 0;
        break;
      }
    }
    if (all_halted) {
      break;
    }
    el2_delay_us (10U);
  }
}

void
smp_resume_other_cpus (void)
{
  monitor_cpu_t *self = monitor_current_cpu ();
  uint32_t       i;

  for (i = 0U; i < g_smp_cpu_count; i++) {
    if (i != self->cpu_idx) {
      __atomic_store_n (&g_cpus[i].gdb_halt_req, 0U, __ATOMIC_RELEASE);
    }
  }
  __asm__ volatile ("dsb ishst\n\tsev" : : : "memory");
}

void
smp_check_halt (const monitor_trap_frame_t *frame)
{
  monitor_cpu_t *self = monitor_current_cpu ();
  uint64_t       sctlr;

  if (__atomic_load_n (&self->gdb_halt_req, __ATOMIC_ACQUIRE) == 0U) {
    return;
  }

  __asm__ volatile ("mrs %0, sctlr_el1" : "=r"(sctlr));
  self->halt_elr       = (frame != 0) ? frame->elr : 0ULL;
  self->halt_spsr      = (frame != 0) ? frame->spsr : 0ULL;
  self->halt_sctlr_el1 = sctlr;
  __atomic_store_n (&self->gdb_halted, 1U, __ATOMIC_RELEASE);
  while (__atomic_load_n (&self->gdb_halt_req, __ATOMIC_ACQUIRE) != 0U) {
    __asm__ volatile ("wfe" : : : "memory");
  }
  __atomic_store_n (&self->gdb_halted, 0U, __ATOMIC_RELEASE);
}
