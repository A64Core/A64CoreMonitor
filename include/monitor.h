/** @file
  Internal declarations for A64CoreMonitor EL2 runtime.

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#ifndef A64CORE_MONITOR_H_
#define A64CORE_MONITOR_H_

#include <stdint.h>
#include "monitor_abi.h"

#define GIC_SGI_IPI      0U
#define GIC_SGI_GDB_HALT 1U

typedef struct {
  volatile uint32_t lock;
} el2_spinlock_t;

typedef struct __attribute__ ((aligned (64))) {
  /* Hot per-CPU state accessed directly from vectors.S via TPIDR_EL2. */
  uint64_t          fast_sysregs[7];   /* +0x00 .. +0x30 */
  uint64_t          probe_fixup;       /* +0x38 */
  uint32_t          cpu_idx;           /* +0x40 */
  volatile uint32_t timer_vfiq_active; /* +0x44 */
  volatile uint32_t ipi_pending;       /* +0x48 */
  volatile uint32_t gdb_halt_req;      /* +0x4C */
  uint64_t          fast_sysreg_count; /* +0x50 */
  uint64_t          trap_count;        /* +0x58 */
  uint64_t          trap_gxf;          /* +0x60 */
  uint64_t          trap_emu;          /* +0x68 */
  uint64_t          timer_fiq_count;   /* +0x70 */
  uint64_t          ipi_rx_count;      /* +0x78 */
  uint64_t          ipi_tx_count;      /* +0x80 */
  uint64_t          hw_mpidr;          /* +0x88 */
  uint64_t          vmpidr;            /* +0x90 */
  uint64_t          gicr_base;         /* +0x98 */
  volatile uint32_t online;            /* +0xA0 */
  volatile uint32_t gdb_halted;        /* +0xA4 */
  uint64_t          ipi_cr_el1;        /* +0xA8 */
  uint64_t          last_elr;          /* +0xB0 */
  uint64_t          last_esr;          /* +0xB8 */
  uint64_t          last_far;          /* +0xC0 */
  uint64_t          halt_elr;          /* +0xC8 */
  uint64_t          halt_spsr;         /* +0xD0 */
  uint64_t          halt_sctlr_el1;    /* +0xD8 */
  void             *gxf_ptr;           /* +0xE0: per-CPU gxf_cpu_state_t* */
  uint64_t          cyc_ovrd_el1;      /* +0xE8: S3_5_C15_C5_0 fast slot */
  uint64_t          pad[2];            /* +0xF0 .. +0xFF */
} monitor_cpu_t;

_Static_assert (sizeof (monitor_cpu_t) == 0x100U, "monitor_cpu_t size mismatch");
_Static_assert (__builtin_offsetof (monitor_cpu_t, fast_sysregs) == 0x00U, "fast_sysregs offset mismatch");
_Static_assert (__builtin_offsetof (monitor_cpu_t, probe_fixup) == 0x38U, "probe_fixup offset mismatch");
_Static_assert (__builtin_offsetof (monitor_cpu_t, cpu_idx) == 0x40U, "cpu_idx offset mismatch");
_Static_assert (__builtin_offsetof (monitor_cpu_t, timer_vfiq_active) == 0x44U, "timer_vfiq_active offset mismatch");
_Static_assert (__builtin_offsetof (monitor_cpu_t, ipi_pending) == 0x48U, "ipi_pending offset mismatch");
_Static_assert (__builtin_offsetof (monitor_cpu_t, fast_sysreg_count) == 0x50U, "fast_sysreg_count offset mismatch");
_Static_assert (__builtin_offsetof (monitor_cpu_t, trap_count) == 0x58U, "trap_count offset mismatch");
_Static_assert (__builtin_offsetof (monitor_cpu_t, trap_gxf) == 0x60U, "trap_gxf offset mismatch");
_Static_assert (__builtin_offsetof (monitor_cpu_t, trap_emu) == 0x68U, "trap_emu offset mismatch");
_Static_assert (__builtin_offsetof (monitor_cpu_t, gxf_ptr) == 0xE0U, "gxf_ptr offset mismatch");
_Static_assert (__builtin_offsetof (monitor_cpu_t, cyc_ovrd_el1) == 0xE8U, "cyc_ovrd_el1 offset mismatch");

extern monitor_cpu_t g_cpus[AC_MONITOR_MAX_CPUS];

static inline monitor_cpu_t *
monitor_current_cpu (void)
{
  uint64_t ptr;

  __asm__ volatile ("mrs %0, tpidr_el2" : "=r"(ptr));
  return (ptr != 0ULL) ? (monitor_cpu_t *)(uintptr_t)ptr : &g_cpus[0];
}

int el2_mmu_is_enabled (void);

static inline void
el2_spin_lock (el2_spinlock_t *lck)
{
  uint32_t tmp;

  if (!el2_mmu_is_enabled ()) {
    return;
  }

  __asm__ volatile ("sevl\n"
                    "1: wfe\n"
                    "   ldaxr %w0, [%1]\n"
                    "   cbnz  %w0, 1b\n"
                    "   stxr  %w0, %w2, [%1]\n"
                    "   cbnz  %w0, 1b\n"
                    : "=&r"(tmp)
                    : "r"(&lck->lock), "r"(1U)
                    : "memory");
}

static inline void
el2_spin_unlock (el2_spinlock_t *lck)
{
  if (!el2_mmu_is_enabled ()) {
    return;
  }

  __asm__ volatile ("stlr wzr, [%0]\n"
                    "sev\n"
                    :
                    : "r"(&lck->lock)
                    : "memory");
}

typedef struct {
  uint64_t x[31];
  uint64_t elr;
  uint64_t spsr;
  uint64_t esr;
  uint64_t far;
} monitor_trap_frame_t;

void uart_init (uint64_t base, uint32_t type);

void uart_putc (char ch);

void uart_puts (const char *str);

void uart_put_hex64 (uint64_t val);

#define USB_CDC_PORT_GDB 0U
#define USB_CDC_PORT_LOG 1U

void el2_delay_us (uint32_t us);

int el2_smmu_bind_identity (uint64_t smmu_base, uint32_t stream_id);

int dwc3_dev_init (const ac_monitor_handoff_t *handoff);

int dwc3_dev_is_ready (void);

uint32_t dwc3_dev_get_speed (void);

void dwc3_dev_set_address (uint8_t addr);

int dwc3_dev_ep_enable (uint8_t phy_ep, uint8_t ep_type, uint16_t mps, uint8_t tx_fifo);

void dwc3_dev_ep_disable_all_non_ep0 (void);

int dwc3_dev_ep_is_busy (uint8_t phy_ep);

int dwc3_dev_ep_start_xfer (uint8_t phy_ep, uint64_t buf_pa, uint32_t len);

void dwc3_dev_set_irq_mask (int masked);

uint32_t dwc3_dev_poll (void);

void usb_cdc_init (void);

void usb_cdc_on_reset (void);

void usb_cdc_on_connect (uint32_t speed);

int usb_cdc_on_setup (const uint8_t setup[8], const uint8_t **resp_out, uint32_t *resp_len_out);

void usb_cdc_on_ep0_out_data (const uint8_t *data, uint32_t len);

void usb_cdc_on_xfer_complete (uint8_t phy_ep, uint32_t bytes_transferred);

void usb_cdc_log_putc (char ch);

int usb_cdc_is_configured (void);

int usb_cdc_gdb_has_data (void);

int usb_cdc_gdb_peek (void);

int usb_cdc_gdb_getc_nonblock (void);

uint8_t usb_cdc_gdb_getc (void);

void usb_cdc_gdb_putc (uint8_t ch);

void usb_cdc_gdb_write (const uint8_t *buf, uint32_t len);

void usb_cdc_gdb_flush (void);

void usb_cdc_get_stats (uint32_t *rx_evts, uint32_t *tx_evts);

int el2_safe_read8 (uint64_t pa, uint8_t *out);

int el2_safe_read32 (uint64_t pa, uint32_t *out);

int el2_safe_read64 (uint64_t pa, uint64_t *out);

int el2_safe_write8 (uint64_t pa, uint8_t val);

int el2_safe_write32 (uint64_t pa, uint32_t val);

int el2_safe_write64 (uint64_t pa, uint64_t val);

void gdb_stub_init (int enabled);

int gdb_stub_is_enabled (void);

void gdb_enter (monitor_trap_frame_t *frame, uint32_t signal, int send_stop_reply);

int gdb_handle_debug_trap (monitor_trap_frame_t *frame, uint32_t ec);

void gdb_poll_host_break (monitor_trap_frame_t *frame);

typedef struct {
  uint64_t fast_sysreg;
  uint64_t sysreg;
  uint64_t gxf;
  uint64_t emu;
  uint64_t mmio;
  uint64_t other;
} monitor_trap_stats_t;

extern volatile uint32_t g_vaic_irq_pending;

uint64_t monitor_get_trap_count (void);

void monitor_get_trap_stats (monitor_trap_stats_t *out);

int el2_mmu_init (void);

void el2_mmu_enable_secondary (void);

uint64_t el2_mmu_wb_alias_va (uint64_t pa, uint64_t par_el1);

uint64_t gic_get_timer_fiq_count (void);

void gic_init (uint32_t version, uint64_t gicd_base, uint64_t gicr_base, uint64_t gicr_length);

void gic_init_cpu (uint32_t cpu_idx);

void gic_send_sgi (uint64_t target_hw_mpidr, uint32_t sgi_id);

void gic_set_el2_usb_irq (uint32_t spi_num);

void gic_enable_spi (uint32_t intid);

void gic_disable_spi (uint32_t intid);

void gic_handle_el2_irq (monitor_trap_frame_t *frame);

void gic_sync_vfiq (void);

void gic_sync_virq (void);

int vaic_raise_hw_irq (uint32_t hwirq);

int vaic_has_pending_irq (void);

void smp_init (const ac_monitor_handoff_t *handoff);

uint64_t smp_get_secondary_entry_phys (void);

int32_t smp_start_cpu (uint32_t cpu_idx);

uint32_t smp_get_cpu_count (void);

uint32_t smp_get_online_mask (void);

int32_t smp_get_last_status (void);

void smp_send_fast_ipi (int is_global, uint64_t val);

void smp_halt_other_cpus (void);

void smp_resume_other_cpus (void);

void smp_check_halt (const monitor_trap_frame_t *frame);

void sysreg_init (void);

int sysreg_emulate_access (uint32_t is_read, uint32_t id, uint64_t *val_inout, uint64_t elr);

void sysreg_handle_trap (monitor_trap_frame_t *frame);

void gxf_init (void);

void gxf_bind_cpu_ptrs (void);

int gxf_is_in_gl1 (void);

int gxf_sysreg_access (uint32_t is_read, uint32_t id, uint64_t *val);

int gxf_handle_hvc (monitor_trap_frame_t *frame, uint32_t imm16);

void simd_read_q (uint32_t reg, uint64_t out[2]);

void simd_write_q (uint32_t reg, const uint64_t in[2]);

void insn_emu_init (void);

int insn_emu_handle_hvc (monitor_trap_frame_t *frame, uint32_t imm16);

int stage2_init (uint64_t vmmio_base, uint64_t vmmio_size);

void stage2_enable_secondary (void);

void mmio_init (uint64_t vmmio_base, uint64_t vmmio_size, uint32_t cpu_count);

int mmio_handle_trap (monitor_trap_frame_t *frame);

void monitor_main (const ac_monitor_handoff_t *handoff);

void monitor_secondary_main (uint32_t cpu_idx);

void monitor_handle_sync_el1 (monitor_trap_frame_t *frame);

void monitor_handle_irq_el1 (monitor_trap_frame_t *frame);

void monitor_handle_unhandled (uint64_t vector_id, monitor_trap_frame_t *frame);

void monitor_drop_to_el1 (uint64_t entry_phys, uint64_t arg0) __attribute__ ((noreturn));

extern void _secondary_entry (void);

#endif /* A64CORE_MONITOR_H_ */
