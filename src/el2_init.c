/** @file
  EL2 passthrough initialization, secondary CPU bringup, and EL1 kernel entry for A64CoreMonitor.

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#include "monitor.h"

#define HCR_EL2_VM    (1ULL << 0)
#define HCR_EL2_FMO   (1ULL << 3)
#define HCR_EL2_IMO   (1ULL << 4)
#define HCR_EL2_DC    (1ULL << 12)
#define HCR_EL2_TIDCP (1ULL << 20)
#define HCR_EL2_TACR  (1ULL << 21)
#define HCR_EL2_TVM   (1ULL << 26)
#define HCR_EL2_RW    (1ULL << 31)
#define HCR_EL2_APK   (1ULL << 40)
#define HCR_EL2_API   (1ULL << 41)

#define MDCR_EL2_TDE         (1ULL << 8)
#define SCTLR_EL1_RES1_RESET 0x30D00800ULL

static uint64_t g_saved_hcr_el2    = 0ULL;
static uint64_t g_saved_vpidr_el2  = 0ULL;
static uint32_t g_saved_mdcr_tde   = 0U;
static int      g_saved_s2_enabled = 0;

static inline uint64_t
read_current_el (void)
{
  uint64_t val;

  __asm__ volatile ("mrs %0, CurrentEL" : "=r"(val));
  return (val >> 2) & 0x3ULL;
}

static inline uint64_t
read_midr_el1 (void)
{
  uint64_t val;

  __asm__ volatile ("mrs %0, midr_el1" : "=r"(val));
  return val;
}

static inline int
cpu_has_pauth (void)
{
  uint64_t isar1;
  uint64_t isar2;

  __asm__ volatile ("mrs %0, id_aa64isar1_el1" : "=r"(isar1));
  __asm__ volatile ("mrs %0, id_aa64isar2_el1" : "=r"(isar2));

  /* Check APA/API/GPA/GPI in ID_AA64ISAR1_EL1 or APA3/GPA3 in ID_AA64ISAR2_EL1. */
  if ((((isar1 >> 4) & 0xFULL) != 0ULL) || (((isar1 >> 8) & 0xFULL) != 0ULL) || (((isar1 >> 24) & 0xFULL) != 0ULL) ||
      (((isar1 >> 28) & 0xFULL) != 0ULL) || (((isar2 >> 8) & 0xFULL) != 0ULL) || (((isar2 >> 12) & 0xFULL) != 0ULL)) {
    return 1;
  }

  return 0;
}

static void
configure_el2_passthrough_cpu (uint32_t cpu_idx)
{
  uint64_t cnthctl;
  uint64_t sctlr_el1;
  uint64_t vmpidr;

  __asm__ volatile ("msr hcr_el2, %0" : : "r"(g_saved_hcr_el2));

  /* Enable EL1 access to physical counter and physical timer, zero virtual offset. */
  cnthctl = 3ULL;
  __asm__ volatile ("msr cnthctl_el2, %0" : : "r"(cnthctl));
  __asm__ volatile ("msr cntvoff_el2, xzr");

  /* Allow EL1 FP/SIMD access without trapping to EL2. */
  __asm__ volatile ("msr cptr_el2, xzr");
  __asm__ volatile ("msr hstr_el2, xzr");

  /* Route EL1/EL0 debug exceptions to EL2 when USB GDB debug is enabled. */
  if (g_saved_mdcr_tde != 0U) {
    uint64_t mdcr;
    __asm__ volatile ("mrs %0, mdcr_el2" : "=r"(mdcr));
    mdcr |= MDCR_EL2_TDE;
    __asm__ volatile ("msr mdcr_el2, %0" : : "r"(mdcr));
  }

  /* Disable stale EL1 timers before enabling GIC routing. */
  __asm__ volatile ("msr cntv_ctl_el0, xzr\n\tmsr cntp_ctl_el0, xzr");

  /* Program VPIDR_EL2 / VMPIDR_EL2 from precomputed normalized topology. */
  vmpidr = g_cpus[cpu_idx].vmpidr;
  __asm__ volatile ("msr vpidr_el2, %0" : : "r"(g_saved_vpidr_el2));
  __asm__ volatile ("msr vmpidr_el2, %0" : : "r"(vmpidr));

  /* Reset EL1 SCTLR to clean MMU-off / cache-off state. */
  sctlr_el1 = SCTLR_EL1_RES1_RESET;
  __asm__ volatile ("msr sctlr_el1, %0" : : "r"(sctlr_el1));
  __asm__ volatile ("isb");
}

static void
configure_el2_passthrough_bsp (const ac_monitor_handoff_t *handoff, int enable_stage2)
{
  uint64_t hcr;

  hcr = HCR_EL2_RW | HCR_EL2_TIDCP | HCR_EL2_TACR;
  if (enable_stage2) {
    hcr |= HCR_EL2_VM;
  }
  if (handoff->GicdBase != 0ULL) {
    hcr |= HCR_EL2_IMO | HCR_EL2_FMO;
  }
  if (cpu_has_pauth ()) {
    hcr |= HCR_EL2_API | HCR_EL2_APK;
    uart_puts ("[A64CoreMonitor] PAC: hardware passthrough enabled (API=1, APK=1)\n");
  } else {
    uart_puts ("[A64CoreMonitor] PAC: not advertised by CPU\n");
  }

  g_saved_hcr_el2    = hcr;
  g_saved_vpidr_el2  = (handoff->VirtualMidr != 0ULL) ? handoff->VirtualMidr : read_midr_el1 ();
  g_saved_mdcr_tde   = ((handoff->UsbDbgFlags & AC_MONITOR_USBDBG_FLAG_ENABLED) != 0U) ? 1U : 0U;
  g_saved_s2_enabled = enable_stage2;

  __asm__ volatile ("dc cvac, %0\n\tdc cvac, %1\n\tdsb sy"
                    :
                    : "r"(&g_saved_hcr_el2), "r"(&g_saved_vpidr_el2)
                    : "memory");

  configure_el2_passthrough_cpu (monitor_current_cpu ()->cpu_idx);
}

void
monitor_secondary_main (uint32_t cpu_idx)
{
  if (cpu_idx >= AC_MONITOR_MAX_CPUS) {
    for (;;) {
      __asm__ volatile ("wfe");
    }
  }

  __asm__ volatile ("msr tpidr_el2, %0\n\tisb" : : "r"((uint64_t)(uintptr_t)&g_cpus[cpu_idx]) : "memory");

  if (g_saved_s2_enabled) {
    stage2_enable_secondary ();
  }

  configure_el2_passthrough_cpu (cpu_idx);

  /*
   * Keep secondary CPU memory accesses Normal Write-Back Inner-Shareable
   * (HCR_EL2.DC=1) while XNU's LowResetVectorBase runs with EL1 MMU off, so
   * loads from CpuDataEntries / cpu_data_t coherently observe BSP's caches
   * (including L3/SLC). HCR_EL2.TVM traps the first MSR SCTLR_EL1 with M=1
   * and clears both DC and TVM before EL1 Stage-1 translation takes over.
   */
  {
    uint64_t hcr;

    __asm__ volatile ("mrs %0, hcr_el2" : "=r"(hcr));
    hcr |= HCR_EL2_DC | HCR_EL2_TVM;
    __asm__ volatile ("msr hcr_el2, %0\n\tisb" : : "r"(hcr) : "memory");
  }

  gic_init_cpu (cpu_idx);

  __atomic_store_n (&g_cpus[cpu_idx].online, 1U, __ATOMIC_RELEASE);
  __asm__ volatile ("dsb ishst\n\tsev" : : : "memory");

  uart_puts ("[A64CoreMonitor] Secondary CPU online idx=");
  uart_put_hex64 ((uint64_t)cpu_idx);
  uart_puts (" vmpidr=");
  uart_put_hex64 (g_cpus[cpu_idx].vmpidr);
  uart_puts (" gicr=");
  uart_put_hex64 (g_cpus[cpu_idx].gicr_base);
  uart_puts ("\n");

  monitor_drop_to_el1 (smp_get_secondary_entry_phys (), 0ULL);
}

void
monitor_main (const ac_monitor_handoff_t *handoff)
{
  uint64_t el;
  uint64_t kernel_entry;
  uint64_t boot_args;

  if ((handoff == 0) || (handoff->Magic != AC_MONITOR_HANDOFF_MAGIC) ||
      (handoff->Version != AC_MONITOR_HANDOFF_VERSION) || (handoff->Size < AC_MONITOR_HANDOFF_SIZE)) {
    for (;;) {
      __asm__ volatile ("wfe");
    }
  }

  uart_init (handoff->SerialBase, handoff->SerialType);

  el = read_current_el ();
  uart_puts ("\n[A64CoreMonitor] EL2 entry active, CurrentEL=");
  uart_put_hex64 (el);
  uart_puts (" Mode=");
  uart_puts ((handoff->HandoffMode == AC_MONITOR_MODE_SLBOUNCE) ? "Slbounce\n" : "Direct\n");
  uart_puts ("[A64CoreMonitor] KernelEntryPhys=");
  uart_put_hex64 (handoff->KernelEntryPhys);
  uart_puts (" BootArgsPhys=");
  uart_put_hex64 (handoff->BootArgsPhys);
  uart_puts ("\n");

  if (el != 2ULL) {
    uart_puts ("[A64CoreMonitor] FATAL: expected EL2\n");
    for (;;) {
      __asm__ volatile ("wfe");
    }
  }

  if (el2_mmu_init ()) {
    uart_puts ("[A64CoreMonitor] EL2 Stage-1 MMU + D-Cache enabled (.bss.dma NC)\n");
  } else {
    uart_puts ("[A64CoreMonitor] EL2 Stage-1 MMU skipped (running uncached)\n");
  }

  smp_init (handoff);
  sysreg_init ();
  gxf_init ();
  gxf_bind_cpu_ptrs ();
  insn_emu_init ();
  mmio_init (handoff->VirtualMmioBase, AC_MONITOR_VMMIO_SIZE, handoff->CpuCount);
  {
    int s2_enabled = stage2_init (handoff->VirtualMmioBase, AC_MONITOR_VMMIO_SIZE);
    configure_el2_passthrough_bsp (handoff, s2_enabled);
  }
  gic_init (handoff->GicVersion, handoff->GicdBase, handoff->GicrBase, handoff->GicrLength);

  kernel_entry = handoff->KernelEntryPhys;
  boot_args    = handoff->BootArgsPhys;

  if (dwc3_dev_init (handoff)) {
    gdb_stub_init (1);
    if (((handoff->UsbDbgFlags & AC_MONITOR_USBDBG_FLAG_POLL_ONLY) == 0U) && (handoff->UsbDbgIrq != 0U)) {
      gic_set_el2_usb_irq (handoff->UsbDbgIrq);
    }
    if ((handoff->UsbDbgFlags & AC_MONITOR_USBDBG_FLAG_WAIT_ON_BOOT) != 0U) {
      monitor_trap_frame_t boot_frame;
      uint32_t             i;

      uart_puts ("[A64CoreMonitor] WaitOnBoot: waiting for USB CDC-ACM host and GDB attach...\n");
      while (!usb_cdc_is_configured ()) {
        (void)dwc3_dev_poll ();
        el2_delay_us (200U);
      }

      for (i = 0U; i < 31U; i++) {
        boot_frame.x[i] = 0ULL;
      }
      boot_frame.x[0] = boot_args;
      boot_frame.elr  = kernel_entry;
      boot_frame.spsr = 0x3C5ULL;
      boot_frame.esr  = 0ULL;
      boot_frame.far  = 0ULL;
      gdb_enter (&boot_frame, 5U, 0);
      kernel_entry = boot_frame.elr;
      boot_args    = boot_frame.x[0];
    }
  } else {
    gdb_stub_init (0);
  }

  uart_puts ("[A64CoreMonitor] Dropping to EL1h...\n");
  monitor_drop_to_el1 (kernel_entry, boot_args);
}
