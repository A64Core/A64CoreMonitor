/** @file
  Per-CPU EL2 Guarded Execution Feature (GXF) virtualization for A64CoreMonitor.

  Emulates Apple GXF register banking (SP_EL1 <-> SP_GL1, GXF_STATUS_EL1,
  TPIDR_GL1, VBAR_GL1, SPSR_GL1, ASPSR_GL1, ESR_GL1, ELR_GL1, FAR_GL1) and
  GENTER/GEXIT transitions trapped via HVC #0x4700..#0x471F and HVC #0x47FF.

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#include "monitor.h"

#define GXF_MAX_CPUS 64U

#define GXF_SYSREG_ENCODE(op0, op1, crn, crm, op2)                                                                     \
  ((((uint32_t)(op0) & 0x3U) << 16) | (((uint32_t)(op1) & 0x7U) << 12) | (((uint32_t)(crn) & 0xFU) << 8) |             \
   (((uint32_t)(crm) & 0xFU) << 4) | ((uint32_t)(op2) & 0x7U))

/* Apple GXF & SPRR system register encodings (all S3_6_C15_*). */
#define GXF_REG_SPRR_CONFIG_EL1 GXF_SYSREG_ENCODE (3, 6, 15, 1, 0)
#define GXF_REG_CONFIG_EL1      GXF_SYSREG_ENCODE (3, 6, 15, 1, 2)
#define GXF_REG_SPRR_UPERM_EL0  GXF_SYSREG_ENCODE (3, 6, 15, 1, 5)
#define GXF_REG_SPRR_PERM_EL1   GXF_SYSREG_ENCODE (3, 6, 15, 1, 6)
#define GXF_REG_SPRR_UMPRR_EL1  GXF_SYSREG_ENCODE (3, 6, 15, 3, 0)
#define GXF_REG_SPRR_PMPRR_EL1  GXF_SYSREG_ENCODE (3, 6, 15, 3, 1)
#define GXF_REG_STATUS_EL1      GXF_SYSREG_ENCODE (3, 6, 15, 8, 0)
#define GXF_REG_ENTER_EL1       GXF_SYSREG_ENCODE (3, 6, 15, 8, 1)
#define GXF_REG_ABORT_EL1       GXF_SYSREG_ENCODE (3, 6, 15, 8, 2)
#define GXF_REG_TPIDR_GL1       GXF_SYSREG_ENCODE (3, 6, 15, 10, 1)
#define GXF_REG_VBAR_GL1        GXF_SYSREG_ENCODE (3, 6, 15, 10, 2)
#define GXF_REG_SPSR_GL1        GXF_SYSREG_ENCODE (3, 6, 15, 10, 3)
#define GXF_REG_ASPSR_GL1       GXF_SYSREG_ENCODE (3, 6, 15, 10, 4)
#define GXF_REG_ESR_GL1         GXF_SYSREG_ENCODE (3, 6, 15, 10, 5)
#define GXF_REG_ELR_GL1         GXF_SYSREG_ENCODE (3, 6, 15, 10, 6)
#define GXF_REG_FAR_GL1         GXF_SYSREG_ENCODE (3, 6, 15, 10, 7)

typedef struct {
  uint64_t in_gl1;
  uint64_t sprr_config_el1;
  uint64_t sprr_uperm_el0;
  uint64_t sprr_perm_el1;
  uint64_t sprr_umprr_el1;
  uint64_t sprr_pmprr_el1;
  uint64_t gxf_config_el1;
  uint64_t gxf_enter_el1;
  uint64_t gxf_abort_el1;
  uint64_t tpidr_gl1;
  uint64_t vbar_gl1;
  uint64_t spsr_gl1;
  uint64_t aspsr_gl1;
  uint64_t esr_gl1;
  uint64_t elr_gl1;
  uint64_t far_gl1;
  uint64_t sp_el1_saved;
  uint64_t sp_gl1_saved;
  uint64_t pad[14];
} gxf_cpu_state_t;

_Static_assert (sizeof (gxf_cpu_state_t) == 256U, "gxf_cpu_state_t stride must match vectors.S lsl #8");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, in_gl1) == 0U, "in_gl1 offset mismatch");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, sprr_config_el1) == 8U, "sprr_config_el1 offset mismatch");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, sprr_uperm_el0) == 16U, "sprr_uperm_el0 offset mismatch");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, sprr_perm_el1) == 24U, "sprr_perm_el1 offset mismatch");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, sprr_umprr_el1) == 32U, "sprr_umprr_el1 offset mismatch");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, sprr_pmprr_el1) == 40U, "sprr_pmprr_el1 offset mismatch");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, gxf_config_el1) == 48U, "gxf_config_el1 offset mismatch");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, gxf_enter_el1) == 56U, "gxf_enter_el1 offset mismatch");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, tpidr_gl1) == 72U, "tpidr_gl1 offset mismatch");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, spsr_gl1) == 88U, "spsr_gl1 offset mismatch");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, aspsr_gl1) == 96U, "aspsr_gl1 offset mismatch");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, esr_gl1) == 104U, "esr_gl1 offset mismatch");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, elr_gl1) == 112U, "elr_gl1 offset mismatch");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, far_gl1) == 120U, "far_gl1 offset mismatch");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, sp_el1_saved) == 128U, "sp_el1_saved offset mismatch");
_Static_assert (__builtin_offsetof (gxf_cpu_state_t, sp_gl1_saved) == 136U, "sp_gl1_saved offset mismatch");

gxf_cpu_state_t g_gxf_cpus[GXF_MAX_CPUS];
uint32_t        g_gxf_enter_logs = 0U;
uint32_t        g_gxf_exit_logs  = 0U;

static inline uint32_t
gxf_cpu_index (void)
{
  uint64_t vmpidr;
  uint32_t cluster;
  uint32_t core;

  __asm__ volatile ("mrs %0, vmpidr_el2" : "=r"(vmpidr));
  cluster = (uint32_t)((vmpidr >> 8) & 0x7U);
  core    = (uint32_t)(vmpidr & 0x7U);
  return (cluster << 3) | core;
}

static inline uint64_t
read_sp_el1 (void)
{
  uint64_t val;

  __asm__ volatile ("mrs %0, sp_el1" : "=r"(val));
  return val;
}

static inline void
write_sp_el1 (uint64_t val)
{
  __asm__ volatile ("msr sp_el1, %0" : : "r"(val));
}

void
gxf_init (void)
{
  uint32_t idx;

  for (idx = 0U; idx < GXF_MAX_CPUS; idx++) {
    g_gxf_cpus[idx].in_gl1          = 0ULL;
    g_gxf_cpus[idx].sprr_config_el1 = 0ULL;
    g_gxf_cpus[idx].sprr_uperm_el0  = 0ULL;
    g_gxf_cpus[idx].sprr_perm_el1   = 0ULL;
    g_gxf_cpus[idx].sprr_umprr_el1  = 0ULL;
    g_gxf_cpus[idx].sprr_pmprr_el1  = 0ULL;
    g_gxf_cpus[idx].gxf_config_el1  = 0ULL;
    g_gxf_cpus[idx].gxf_enter_el1   = 0ULL;
    g_gxf_cpus[idx].gxf_abort_el1   = 0ULL;
    g_gxf_cpus[idx].tpidr_gl1       = 0ULL;
    g_gxf_cpus[idx].vbar_gl1        = 0ULL;
    g_gxf_cpus[idx].spsr_gl1        = 0ULL;
    g_gxf_cpus[idx].aspsr_gl1       = 0ULL;
    g_gxf_cpus[idx].esr_gl1         = 0ULL;
    g_gxf_cpus[idx].elr_gl1         = 0ULL;
    g_gxf_cpus[idx].far_gl1         = 0ULL;
    g_gxf_cpus[idx].sp_el1_saved    = 0ULL;
    g_gxf_cpus[idx].sp_gl1_saved    = 0ULL;
  }

  g_gxf_enter_logs = 0U;
  g_gxf_exit_logs  = 0U;
}

static inline gxf_cpu_state_t *
gxf_current_cpu_state (void)
{
  monitor_cpu_t *mc = monitor_current_cpu ();

  if ((mc != 0) && (mc->gxf_ptr != 0)) {
    return (gxf_cpu_state_t *)mc->gxf_ptr;
  }

  return &g_gxf_cpus[gxf_cpu_index ()];
}

void
gxf_bind_cpu_ptrs (void)
{
  uint32_t i;

  for (i = 0U; i < AC_MONITOR_MAX_CPUS; i++) {
    uint64_t vmpidr  = g_cpus[i].vmpidr;
    uint32_t cluster = (uint32_t)((vmpidr >> 8) & 0x7U);
    uint32_t core    = (uint32_t)(vmpidr & 0x7U);
    uint32_t slot    = (cluster << 3) | core;

    g_cpus[i].gxf_ptr = (void *)&g_gxf_cpus[slot];
    __asm__ volatile ("dc cvac, %0" : : "r"(&g_cpus[i].gxf_ptr) : "memory");
  }

  __asm__ volatile ("dsb sy" : : : "memory");
}

int
gxf_is_in_gl1 (void)
{
  return (gxf_current_cpu_state ()->in_gl1 != 0ULL) ? 1 : 0;
}

int
gxf_sysreg_access (uint32_t is_read, uint32_t id, uint64_t *val)
{
  gxf_cpu_state_t *cpu = gxf_current_cpu_state ();
  uint64_t        *reg = 0;

  if (id == GXF_REG_STATUS_EL1) {
    if (is_read != 0U) {
      *val = cpu->in_gl1 & 1ULL;
    }

    return 1;
  }

  switch (id) {
    case GXF_REG_SPRR_CONFIG_EL1:
      reg = &cpu->sprr_config_el1;
      break;
    case GXF_REG_CONFIG_EL1:
      reg = &cpu->gxf_config_el1;
      break;
    case GXF_REG_SPRR_UPERM_EL0:
      reg = &cpu->sprr_uperm_el0;
      break;
    case GXF_REG_SPRR_PERM_EL1:
      reg = &cpu->sprr_perm_el1;
      break;
    case GXF_REG_SPRR_UMPRR_EL1:
      reg = &cpu->sprr_umprr_el1;
      break;
    case GXF_REG_SPRR_PMPRR_EL1:
      reg = &cpu->sprr_pmprr_el1;
      break;
    case GXF_REG_ENTER_EL1:
      reg = &cpu->gxf_enter_el1;
      break;
    case GXF_REG_ABORT_EL1:
      reg = &cpu->gxf_abort_el1;
      break;
    case GXF_REG_TPIDR_GL1:
      reg = &cpu->tpidr_gl1;
      break;
    case GXF_REG_VBAR_GL1:
      reg = &cpu->vbar_gl1;
      break;
    case GXF_REG_SPSR_GL1:
      reg = &cpu->spsr_gl1;
      break;
    case GXF_REG_ASPSR_GL1:
      reg = &cpu->aspsr_gl1;
      break;
    case GXF_REG_ESR_GL1:
      reg = &cpu->esr_gl1;
      break;
    case GXF_REG_ELR_GL1:
      reg = &cpu->elr_gl1;
      break;
    case GXF_REG_FAR_GL1:
      reg = &cpu->far_gl1;
      break;
    default:
      return 0;
  }

  if (is_read != 0U) {
    *val = *reg;
  } else {
    *reg = *val;
  }

  return 1;
}

int
gxf_handle_hvc (monitor_trap_frame_t *frame, uint32_t imm16)
{
  gxf_cpu_state_t *cpu = gxf_current_cpu_state ();

  if ((imm16 >= AC_MONITOR_HVC_GXF_ENTER_BASE) && (imm16 <= (AC_MONITOR_HVC_GXF_ENTER_BASE + 0x1FU))) {
    uint32_t imm5 = imm16 - AC_MONITOR_HVC_GXF_ENTER_BASE;

    /* On HVC, ELR_EL2 already points to the instruction after HVC (PC + 4). */
    cpu->elr_gl1   = frame->elr;
    cpu->spsr_gl1  = frame->spsr;
    cpu->aspsr_gl1 = cpu->in_gl1 & 1ULL;
    cpu->esr_gl1   = (uint64_t)imm5;

    if (cpu->in_gl1 == 0ULL) {
      cpu->sp_el1_saved = read_sp_el1 ();
      write_sp_el1 (cpu->sp_gl1_saved);
    }

    cpu->in_gl1 = 1ULL;
    /* Enter GL1 with DAIF masked and EL1h (SPSel=1, M[4:0]=0x05). */
    frame->spsr = (frame->spsr & ~0x3DFULL) | 0x3C5ULL;
    frame->elr  = cpu->gxf_enter_el1;

    if (__atomic_fetch_add (&g_gxf_enter_logs, 1U, __ATOMIC_RELAXED) < 6U) {
      uart_puts ("[A64CoreMonitor] GENTER #");
      uart_put_hex64 ((uint64_t)imm5);
      uart_puts (" -> ");
      uart_put_hex64 (frame->elr);
      uart_puts (" ret=");
      uart_put_hex64 (cpu->elr_gl1);
      uart_puts ("\n");
    }

    return 1;
  }

  if (imm16 == AC_MONITOR_HVC_GXF_EXIT) {
    uint64_t next_gl1 = cpu->aspsr_gl1 & 1ULL;

    if ((cpu->in_gl1 != 0ULL) && (next_gl1 == 0ULL)) {
      cpu->sp_gl1_saved = read_sp_el1 ();
      write_sp_el1 (cpu->sp_el1_saved);
    }

    cpu->in_gl1 = next_gl1;
    frame->spsr = cpu->spsr_gl1;
    frame->elr  = cpu->elr_gl1;

    if (__atomic_fetch_add (&g_gxf_exit_logs, 1U, __ATOMIC_RELAXED) < 6U) {
      uart_puts ("[A64CoreMonitor] GEXIT -> ");
      uart_put_hex64 (frame->elr);
      uart_puts ("\n");
    }

    return 1;
  }

  return 0;
}
