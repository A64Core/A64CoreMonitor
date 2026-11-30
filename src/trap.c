/** @file
  EL2 synchronous exception trap dispatcher (HVC, system register, and MMIO emulation).

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#include "monitor.h"

#define ESR_EC_SHIFT 26U
#define ESR_EC_MASK  0x3FU

#define ESR_EC_HVC64      0x16U
#define ESR_EC_SMC64      0x17U
#define ESR_EC_SYSREG     0x18U
#define ESR_EC_DABT_LOWER 0x24U
#define ESR_EC_BP_LOWER   0x30U
#define ESR_EC_STEP_LOWER 0x32U
#define ESR_EC_WP_LOWER   0x34U
#define ESR_EC_BRK64      0x3CU

static uint64_t g_trap_sysreg = 0ULL;
static uint64_t g_trap_mmio   = 0ULL;
static uint64_t g_trap_other  = 0ULL;

uint64_t
monitor_get_trap_count (void)
{
  uint64_t total = 0ULL;
  uint32_t i;
  uint32_t n = smp_get_cpu_count ();

  for (i = 0U; i < n; i++) {
    total += g_cpus[i].trap_count + g_cpus[i].fast_sysreg_count;
  }
  return total;
}

void
monitor_get_trap_stats (monitor_trap_stats_t *out)
{
  uint64_t fast_total = 0ULL;
  uint64_t gxf_total  = 0ULL;
  uint64_t emu_total  = 0ULL;
  uint32_t i;
  uint32_t n = smp_get_cpu_count ();

  if (out == 0) {
    return;
  }

  for (i = 0U; i < n; i++) {
    fast_total += g_cpus[i].fast_sysreg_count;
    gxf_total += g_cpus[i].trap_gxf;
    emu_total += g_cpus[i].trap_emu;
  }

  out->fast_sysreg = fast_total;
  out->sysreg      = g_trap_sysreg;
  out->gxf         = gxf_total;
  out->emu         = emu_total;
  out->mmio        = g_trap_mmio;
  out->other       = g_trap_other;
}

static inline void
sync_vfiq_if_pending (monitor_cpu_t *cpu)
{
  if ((cpu->timer_vfiq_active != 0U) || (__atomic_load_n (&cpu->ipi_pending, __ATOMIC_ACQUIRE) != 0U)) {
    gic_sync_vfiq ();
  }
}

static void
handle_hvc64 (monitor_cpu_t *cpu, monitor_trap_frame_t *frame)
{
  uint32_t imm16 = (uint32_t)(frame->esr & 0xFFFFU);

  if (gxf_handle_hvc (frame, imm16)) {
    cpu->trap_gxf++;
    sync_vfiq_if_pending (cpu);
    gic_sync_virq ();
    return;
  }

  if (insn_emu_handle_hvc (frame, imm16)) {
    cpu->trap_emu++;
    sync_vfiq_if_pending (cpu);
    return;
  }

  __atomic_fetch_add (&g_trap_other, 1ULL, __ATOMIC_RELAXED);
  if (frame->x[0] == AC_MONITOR_HVC_PING) {
    uart_puts ("[A64CoreMonitor] HVC ping received from EL1\n");
    frame->x[0] = (uint64_t)AC_MONITOR_HANDOFF_MAGIC;
    frame->x[1] = (uint64_t)AC_MONITOR_HANDOFF_VERSION;
    frame->x[2] = monitor_get_trap_count ();
    return;
  }

  frame->x[0] = ~0ULL;
}

void
monitor_handle_sync_el1 (monitor_trap_frame_t *frame)
{
  monitor_cpu_t *cpu = monitor_current_cpu ();
  uint32_t       ec;

  cpu->trap_count++;
  cpu->last_elr = frame->elr;
  cpu->last_esr = frame->esr;
  cpu->last_far = frame->far;
  ec            = (uint32_t)((frame->esr >> ESR_EC_SHIFT) & ESR_EC_MASK);

  if (ec == ESR_EC_HVC64) {
    handle_hvc64 (cpu, frame);
    return;
  }

  if (ec == ESR_EC_SYSREG) {
    __atomic_fetch_add (&g_trap_sysreg, 1ULL, __ATOMIC_RELAXED);
    sysreg_handle_trap (frame);
    sync_vfiq_if_pending (cpu);
    return;
  }

  if (ec == ESR_EC_DABT_LOWER) {
    int mmio_rc = mmio_handle_trap (frame);
    if (mmio_rc != 0) {
      __atomic_fetch_add (&g_trap_mmio, 1ULL, __ATOMIC_RELAXED);
      sync_vfiq_if_pending (cpu);
      if (mmio_rc == 2) {
        gic_sync_virq ();
      }
      return;
    }
  }

  if ((ec == ESR_EC_BP_LOWER) || (ec == ESR_EC_STEP_LOWER) || (ec == ESR_EC_WP_LOWER) || (ec == ESR_EC_BRK64)) {
    __atomic_fetch_add (&g_trap_other, 1ULL, __ATOMIC_RELAXED);
    if (gdb_handle_debug_trap (frame, ec)) {
      return;
    }
  }

  monitor_handle_unhandled (8ULL, frame);
}

void
monitor_handle_irq_el1 (monitor_trap_frame_t *frame)
{
  gic_handle_el2_irq (frame);
}

void
monitor_handle_unhandled (uint64_t vector_id, monitor_trap_frame_t *frame)
{
  monitor_cpu_t *cpu = monitor_current_cpu ();

  uart_puts ("[A64CoreMonitor] UNHANDLED EL2 EXCEPTION cpu=");
  uart_put_hex64 ((uint64_t)cpu->cpu_idx);
  uart_puts (" vec=");
  uart_put_hex64 (vector_id);
  uart_puts (" ESR=");
  uart_put_hex64 (frame->esr);
  uart_puts (" ELR=");
  uart_put_hex64 (frame->elr);
  uart_puts (" FAR=");
  uart_put_hex64 (frame->far);
  uart_puts ("\n");

  if (gdb_stub_is_enabled ()) {
    gdb_enter (frame, 11U, 1);
  }

  for (;;) {
    __asm__ volatile ("wfe");
  }
}
