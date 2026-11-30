/** @file
  ARM GICv2 / GICv3 SMP EL2 interrupt bridge for Virtual-FIQ (Timer + Fast IPI) and vAIC SPIs.

  Routes per-CPU EL1 virtual timer interrupts (PPI 27) and cross-CPU Fast IPI
  wakeups (SGI 0) into architectural Virtual FIQs (HCR_EL2.VF), uses SGI 1 for
  SMP GDB halt synchronization, and bridges hardware GIC SPIs (INTID 32..1019)
  1:1 to virtual AIC external interrupts delivered via Virtual IRQs (HCR_EL2.VI).

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#include "monitor.h"

#define GIC_PPI_VTIMER 27U

#define HCR_EL2_VF (1ULL << 6)
#define HCR_EL2_VI (1ULL << 7)

/* GICv2 / GICv3 Distributor offsets */
#define GICD_CTLR           0x0000U
#define GICD_TYPER          0x0004U
#define GICD_IGROUPR_BASE   0x0080U
#define GICD_ISENABLER_BASE 0x0100U
#define GICD_ISENABLER0     0x0100U
#define GICD_ICENABLER_BASE 0x0180U
#define GICD_ICENABLER0     0x0180U
#define GICD_IPRIORITYR     0x0400U
#define GICD_ITARGETSR_BASE 0x0800U
#define GICD_SGIR           0x0F00U
#define GICD_IROUTER_BASE   0x6000U

#define GICC_CTLR 0x0000U
#define GICC_PMR  0x0004U
#define GICC_IAR  0x000CU
#define GICC_EOIR 0x0010U

/* GICv3 Redistributor offsets */
#define GICR_TYPER      0x0008U
#define GICR_WAKER      0x0014U
#define GICR_SGI_OFFSET 0x10000U
#define GICR_IGROUPR0   0x0080U
#define GICR_ISENABLER0 0x0100U
#define GICR_ICENABLER0 0x0180U
#define GICR_IPRIORITYR 0x0400U

static uint32_t       g_gic_version        = 0U;
static uint32_t       g_gic_max_lines      = 0U;
static uint64_t       g_gicd_base          = 0ULL;
static uint64_t       g_gicr_base          = 0ULL;
static uint64_t       g_gicr_length        = 0ULL;
static uint64_t       g_gicc_base          = 0ULL;
static uint64_t       g_boot_cpu_aff       = 0ULL;
static uint32_t       g_el2_usb_intid      = 0U;
static uint32_t       g_el2_usb_empty_irqs = 0U;
static el2_spinlock_t g_gicd_lock          = {0U};

static inline uint32_t
mmio_read32 (uint64_t addr)
{
  return *(volatile const uint32_t *)(uintptr_t)addr;
}

static inline uint64_t
mmio_read64 (uint64_t addr)
{
  return *(volatile const uint64_t *)(uintptr_t)addr;
}

static inline void
mmio_write32 (uint64_t addr, uint32_t val)
{
  *(volatile uint32_t *)(uintptr_t)addr = val;
}

static inline void
mmio_write64 (uint64_t addr, uint64_t val)
{
  *(volatile uint64_t *)(uintptr_t)addr = val;
}

static inline uint64_t
read_hcr_el2 (void)
{
  uint64_t val;

  __asm__ volatile ("mrs %0, hcr_el2" : "=r"(val));
  return val;
}

static inline void
write_hcr_el2 (uint64_t val)
{
  __asm__ volatile ("msr hcr_el2, %0\n\tisb" : : "r"(val));
}

static inline uint64_t
read_mpidr_el1 (void)
{
  uint64_t val;

  __asm__ volatile ("mrs %0, mpidr_el1" : "=r"(val));
  return val;
}

static inline uint64_t
read_cntv_ctl_el0 (void)
{
  uint64_t val;

  __asm__ volatile ("isb\n\tmrs %0, cntv_ctl_el0" : "=r"(val));
  return val;
}

static uint64_t
gic_find_cpu_gicr (uint64_t hw_mpidr)
{
  uint32_t target_aff32;
  uint64_t addr;
  uint64_t end;

  if (g_gicr_base == 0ULL) {
    return 0ULL;
  }

  target_aff32 = (uint32_t)(((hw_mpidr >> 8) & 0xFF000000ULL) | (hw_mpidr & 0x00FFFFFFULL));
  addr         = g_gicr_base;
  end          = g_gicr_base + ((g_gicr_length != 0ULL) ? g_gicr_length : 0x00200000ULL);

  while ((addr + 0x20000ULL) <= end) {
    uint64_t typer  = mmio_read64 (addr + GICR_TYPER);
    uint32_t aff32  = (uint32_t)(typer >> 32);
    uint64_t stride = ((typer & (1ULL << 1)) != 0ULL) ? 0x40000ULL : 0x20000ULL;

    if (aff32 == target_aff32) {
      return addr;
    }

    if ((typer & (1ULL << 4)) != 0ULL) {
      break;
    }

    addr += stride;
  }

  return g_gicr_base;
}

static void
gic_enable_ppi (uint32_t intid)
{
  if (g_gic_version >= 3U) {
    uint64_t gicr = monitor_current_cpu ()->gicr_base;
    if (gicr != 0ULL) {
      mmio_write32 (gicr + GICR_SGI_OFFSET + GICR_ISENABLER0, 1U << intid);
    }
  } else if (g_gic_version == 2U) {
    mmio_write32 (g_gicd_base + GICD_ISENABLER0, 1U << intid);
  }
}

static void
gic_disable_ppi (uint32_t intid)
{
  if (g_gic_version >= 3U) {
    uint64_t gicr = monitor_current_cpu ()->gicr_base;
    if (gicr != 0ULL) {
      mmio_write32 (gicr + GICR_SGI_OFFSET + GICR_ICENABLER0, 1U << intid);
    }
  } else if (g_gic_version == 2U) {
    mmio_write32 (g_gicd_base + GICD_ICENABLER0, 1U << intid);
  }
}

void
gic_enable_spi (uint32_t intid)
{
  uint32_t word;
  uint32_t bit;
  uint32_t reg_off;
  uint32_t shift;
  uint32_t val;

  if ((g_gicd_base == 0ULL) || (intid < 32U) || (intid >= g_gic_max_lines)) {
    return;
  }

  word  = intid >> 5;
  bit   = 1U << (intid & 31U);
  shift = (intid & 3U) * 8U;

  el2_spin_lock (&g_gicd_lock);

  /* Set Non-Secure priority byte to 0x80 (consistent with PPI 27). */
  reg_off = GICD_IPRIORITYR + (intid & ~3U);
  val     = mmio_read32 (g_gicd_base + reg_off);
  val     = (val & ~(0xFFU << shift)) | (0x80U << shift);
  mmio_write32 (g_gicd_base + reg_off, val);

  if (g_gic_version >= 3U) {
    /* Assign SPI to Non-Secure Group 1 and route to boot CPU affinity. */
    val = mmio_read32 (g_gicd_base + GICD_IGROUPR_BASE + (word * 4U));
    mmio_write32 (g_gicd_base + GICD_IGROUPR_BASE + (word * 4U), val | bit);
    mmio_write64 (g_gicd_base + GICD_IROUTER_BASE + ((uint64_t)intid * 8ULL), g_boot_cpu_aff);
    mmio_write32 (g_gicd_base + GICD_ISENABLER_BASE + (word * 4U), bit);
  } else if (g_gic_version == 2U) {
    /* Target CPU 0 on GICv2. */
    reg_off = GICD_ITARGETSR_BASE + (intid & ~3U);
    val     = mmio_read32 (g_gicd_base + reg_off);
    val     = (val & ~(0xFFU << shift)) | (0x01U << shift);
    mmio_write32 (g_gicd_base + reg_off, val);
    mmio_write32 (g_gicd_base + GICD_ISENABLER_BASE + (word * 4U), bit);
  }

  __asm__ volatile ("dsb sy" : : : "memory");
  el2_spin_unlock (&g_gicd_lock);
}

void
gic_disable_spi (uint32_t intid)
{
  if ((g_gicd_base != 0ULL) && (intid >= 32U) && (intid < g_gic_max_lines)) {
    el2_spin_lock (&g_gicd_lock);
    mmio_write32 (g_gicd_base + GICD_ICENABLER_BASE + ((intid >> 5) * 4U), 1U << (intid & 31U));
    __asm__ volatile ("dsb sy" : : : "memory");
    el2_spin_unlock (&g_gicd_lock);
  }
}

void
gic_send_sgi (uint64_t target_hw_mpidr, uint32_t sgi_id)
{
  if (g_gic_version >= 3U) {
    uint64_t aff0 = target_hw_mpidr & 0xFFULL;
    uint64_t aff1 = (target_hw_mpidr >> 8) & 0xFFULL;
    uint64_t aff2 = (target_hw_mpidr >> 16) & 0xFFULL;
    uint64_t aff3 = (target_hw_mpidr >> 32) & 0xFFULL;
    uint64_t sgi1r;

    if (aff0 >= 16ULL) {
      return;
    }

    sgi1r = (1ULL << aff0) | (aff1 << 16) | (((uint64_t)(sgi_id & 0xFU)) << 24) | (aff2 << 32) | (aff3 << 48);
    __asm__ volatile ("dsb ishst\n\tmsr S3_0_C12_C11_5, %0\n\tisb" : : "r"(sgi1r) : "memory");
  } else if ((g_gic_version == 2U) && (g_gicd_base != 0ULL)) {
    uint32_t target_mask = 1U << (uint32_t)(target_hw_mpidr & 7ULL);
    mmio_write32 (g_gicd_base + GICD_SGIR, (target_mask << 16) | (sgi_id & 0xFU));
    __asm__ volatile ("dsb sy" : : : "memory");
  }
}

static uint32_t
gic_disable_all_spis (uint64_t gicd_base)
{
  uint32_t typer;
  uint32_t max_lines;
  uint32_t reg_idx;

  if (gicd_base == 0ULL) {
    return 0U;
  }

  typer     = mmio_read32 (gicd_base + GICD_TYPER);
  max_lines = ((typer & 0x1FU) + 1U) * 32U;
  if (max_lines > 1020U) {
    max_lines = 1020U;
  }

  for (reg_idx = 1U; (reg_idx * 32U) < max_lines; reg_idx++) {
    mmio_write32 (gicd_base + GICD_ICENABLER_BASE + (reg_idx * 4U), 0xFFFFFFFFU);
  }

  return max_lines;
}

void
gic_init_cpu (uint32_t cpu_idx)
{
  monitor_cpu_t *cpu;
  uint32_t       sgi_ppi_mask;
  uint32_t       prio;

  if (cpu_idx >= AC_MONITOR_MAX_CPUS) {
    return;
  }

  cpu          = &g_cpus[cpu_idx];
  sgi_ppi_mask = (1U << GIC_SGI_IPI) | (1U << GIC_SGI_GDB_HALT) | (1U << GIC_PPI_VTIMER);

  if (g_gic_version >= 3U) {
    uint64_t hw_mpidr = read_mpidr_el1 () & 0x000000FF00FFFFFFULL;
    uint64_t gicr     = gic_find_cpu_gicr (hw_mpidr);
    uint32_t waker;
    uint32_t timeout;

    cpu->gicr_base = gicr;

    /* Wake this CPU's Redistributor. */
    waker = mmio_read32 (gicr + GICR_WAKER);
    waker &= ~(1U << 1);
    mmio_write32 (gicr + GICR_WAKER, waker);
    for (timeout = 0U; timeout < 1000000U; timeout++) {
      if ((mmio_read32 (gicr + GICR_WAKER) & (1U << 2)) == 0U) {
        break;
      }
    }

    /* Mask all SGIs/PPIs left enabled by firmware, then enable SGI 0, SGI 1, and PPI 27. */
    mmio_write32 (gicr + GICR_SGI_OFFSET + GICR_ICENABLER0, 0xFFFFFFFFU);
    mmio_write32 (gicr + GICR_SGI_OFFSET + GICR_IGROUPR0,
                  mmio_read32 (gicr + GICR_SGI_OFFSET + GICR_IGROUPR0) | sgi_ppi_mask);

    /* Priority 0x80 for SGI 0 and SGI 1. */
    prio = mmio_read32 (gicr + GICR_SGI_OFFSET + GICR_IPRIORITYR + 0U);
    prio = (prio & 0xFFFF0000U) | 0x00008080U;
    mmio_write32 (gicr + GICR_SGI_OFFSET + GICR_IPRIORITYR + 0U, prio);

    /* Priority 0x80 for PPI 27. */
    prio = mmio_read32 (gicr + GICR_SGI_OFFSET + GICR_IPRIORITYR + 24U);
    prio = (prio & 0x00FFFFFFU) | 0x80000000U;
    mmio_write32 (gicr + GICR_SGI_OFFSET + GICR_IPRIORITYR + 24U, prio);

    mmio_write32 (gicr + GICR_SGI_OFFSET + GICR_ISENABLER0, sgi_ppi_mask);

    /* Enable GICv3 system register CPU interface (ICC_SRE_EL2 / ICC_SRE_EL1 / PMR / BPR1 / IGRPEN1). */
    __asm__ volatile ("msr S3_4_C12_C9_5, %0\n\tisb" : : "r"(0xFULL));
    __asm__ volatile ("msr S3_0_C12_C12_5, %0\n\tisb" : : "r"(0x7ULL));
    __asm__ volatile ("msr S3_0_C4_C6_0, %0\n\tisb" : : "r"(0xFFULL));
    __asm__ volatile ("msr S3_0_C12_C12_3, %0\n\tisb" : : "r"(0x0ULL));
    __asm__ volatile ("msr S3_0_C12_C12_7, %0\n\tisb" : : "r"(0x1ULL));
  } else if (g_gic_version == 2U) {
    mmio_write32 (g_gicd_base + GICD_ICENABLER0, 0xFFFFFFFFU);
    prio = mmio_read32 (g_gicd_base + GICD_IPRIORITYR + 0U);
    prio = (prio & 0xFFFF0000U) | 0x00008080U;
    mmio_write32 (g_gicd_base + GICD_IPRIORITYR + 0U, prio);
    prio = mmio_read32 (g_gicd_base + GICD_IPRIORITYR + 24U);
    prio = (prio & 0x00FFFFFFU) | 0x80000000U;
    mmio_write32 (g_gicd_base + GICD_IPRIORITYR + 24U, prio);
    mmio_write32 (g_gicd_base + GICD_ISENABLER0, sgi_ppi_mask);

    mmio_write32 (g_gicc_base + GICC_PMR, 0xFFU);
    mmio_write32 (g_gicc_base + GICC_CTLR, 1U);
  }
}

void
gic_init (uint32_t version, uint64_t gicd_base, uint64_t gicr_base, uint64_t gicr_length)
{
  uint32_t bsp_idx = monitor_current_cpu ()->cpu_idx;

  g_gic_version        = 0U;
  g_gic_max_lines      = 0U;
  g_gicd_base          = gicd_base;
  g_gicr_base          = gicr_base;
  g_gicr_length        = gicr_length;
  g_gicc_base          = 0ULL;
  g_boot_cpu_aff       = read_mpidr_el1 () & 0x000000FF00FFFFFFULL;
  g_el2_usb_intid      = 0U;
  g_el2_usb_empty_irqs = 0U;
  g_gicd_lock.lock     = 0U;

  if ((version >= 3U) && (gicd_base != 0ULL) && (gicr_base != 0ULL)) {
    g_gic_version = 3U;

    /* Mask all firmware-inherited SPIs before enabling Non-Secure Group 1 routing. */
    g_gic_max_lines = gic_disable_all_spis (gicd_base);

    /* Enable Non-Secure Group 1 and Affinity Routing in Distributor. */
    mmio_write32 (gicd_base + GICD_CTLR, 0x12U);

    gic_init_cpu (bsp_idx);

    uart_puts ("[A64CoreMonitor] GICv3 SMP Virtual-FIQ (timer+IPI) + vAIC SPI bridge enabled (lines=");
    uart_put_hex64 ((uint64_t)g_gic_max_lines);
    uart_puts (" gicr0=");
    uart_put_hex64 (g_cpus[bsp_idx].gicr_base);
    uart_puts (")\n");
  } else if ((version == 2U) && (gicd_base != 0ULL)) {
    g_gic_version = 2U;
    g_gicc_base   = gicd_base + 0x10000ULL;

    g_gic_max_lines = gic_disable_all_spis (gicd_base);
    mmio_write32 (gicd_base + GICD_CTLR, 1U);

    gic_init_cpu (bsp_idx);

    uart_puts ("[A64CoreMonitor] GICv2 SMP Virtual-FIQ (timer+IPI) + vAIC SPI bridge enabled (lines=");
    uart_put_hex64 ((uint64_t)g_gic_max_lines);
    uart_puts (")\n");
  }
}

void
gic_set_el2_usb_irq (uint32_t spi_num)
{
  uint32_t intid;

  if (spi_num == 0U) {
    g_el2_usb_intid = 0U;
    return;
  }

  intid = spi_num + 32U;
  if ((g_gicd_base == 0ULL) || (intid >= g_gic_max_lines)) {
    return;
  }

  g_el2_usb_intid = intid;
  gic_enable_spi (intid);
  uart_puts ("[A64CoreMonitor] EL2 USB debug SPI enabled INTID=");
  uart_put_hex64 ((uint64_t)intid);
  uart_puts ("\n");
}

void
gic_handle_el2_irq (monitor_trap_frame_t *frame)
{
  monitor_cpu_t *cpu = monitor_current_cpu ();
  uint64_t       iar;
  uint32_t       intid;
  int            check_gdb = 0;

  if (g_gic_version >= 3U) {
    __asm__ volatile ("mrs %0, S3_0_C12_C12_0" : "=r"(iar));
    intid = (uint32_t)(iar & 0xFFFFFFU);
    if (intid >= 1020U) {
      return;
    }

    if (intid == GIC_SGI_IPI) {
      __asm__ volatile ("msr S3_0_C12_C12_1, %0\n\tisb" : : "r"(iar));
      cpu->ipi_rx_count++;
      gic_sync_vfiq ();
      gic_sync_virq ();
      return;
    }

    if (intid == GIC_SGI_GDB_HALT) {
      __asm__ volatile ("msr S3_0_C12_C12_1, %0\n\tisb" : : "r"(iar));
      smp_check_halt (frame);
      gic_sync_vfiq ();
      gic_sync_virq ();
      return;
    }

    if (intid == GIC_PPI_VTIMER) {
      gic_disable_ppi (GIC_PPI_VTIMER);
      cpu->timer_vfiq_active = 1U;
      cpu->timer_fiq_count++;
      gic_sync_vfiq ();
      if ((cpu->cpu_idx == 0U) && (cpu->timer_fiq_count <= 3ULL)) {
        uart_puts ("[A64CoreMonitor] Timer PPI 27 -> Virtual FIQ #");
        uart_put_hex64 (cpu->timer_fiq_count);
        uart_puts ("\n");
      }
      /* Periodic lightweight USB poll fallback on BSP only. */
      if ((cpu->cpu_idx == 0U) && dwc3_dev_is_ready ()) {
        (void)dwc3_dev_poll ();
        check_gdb = 1;
      }
    } else if ((cpu->cpu_idx == 0U) && (g_el2_usb_intid != 0U) && (intid == g_el2_usb_intid)) {
      if (dwc3_dev_poll () == 0U) {
        g_el2_usb_empty_irqs++;
        if (g_el2_usb_empty_irqs >= 4U) {
          gic_disable_spi (g_el2_usb_intid);
          g_el2_usb_intid = 0U;
          uart_puts ("[A64CoreMonitor] EL2 USB SPI storm guarded, switched to timer poll\n");
        }
      } else {
        g_el2_usb_empty_irqs = 0U;
      }
      check_gdb = 1;
    } else if (intid < 32U) {
      gic_disable_ppi (intid);
    } else {
      /* Mask level-triggered SPI until EL1 acknowledges and unmasks via vAIC MASK_CLR. */
      gic_disable_spi (intid);
      (void)vaic_raise_hw_irq (intid - 32U);
    }

    __asm__ volatile ("msr S3_0_C12_C12_1, %0\n\tisb" : : "r"(iar));
    gic_sync_virq ();
  } else if (g_gic_version == 2U) {
    iar   = (uint64_t)mmio_read32 (g_gicc_base + GICC_IAR);
    intid = (uint32_t)(iar & 0x3FFU);
    if (intid >= 1020U) {
      return;
    }

    if (intid == GIC_SGI_IPI) {
      mmio_write32 (g_gicc_base + GICC_EOIR, (uint32_t)iar);
      cpu->ipi_rx_count++;
      gic_sync_vfiq ();
      gic_sync_virq ();
      return;
    }

    if (intid == GIC_SGI_GDB_HALT) {
      mmio_write32 (g_gicc_base + GICC_EOIR, (uint32_t)iar);
      smp_check_halt (frame);
      gic_sync_vfiq ();
      gic_sync_virq ();
      return;
    }

    if (intid == GIC_PPI_VTIMER) {
      gic_disable_ppi (GIC_PPI_VTIMER);
      cpu->timer_vfiq_active = 1U;
      cpu->timer_fiq_count++;
      gic_sync_vfiq ();
      if ((cpu->cpu_idx == 0U) && (cpu->timer_fiq_count <= 3ULL)) {
        uart_puts ("[A64CoreMonitor] Timer PPI 27 -> Virtual FIQ #");
        uart_put_hex64 (cpu->timer_fiq_count);
        uart_puts ("\n");
      }
      if ((cpu->cpu_idx == 0U) && dwc3_dev_is_ready ()) {
        (void)dwc3_dev_poll ();
        check_gdb = 1;
      }
    } else if ((cpu->cpu_idx == 0U) && (g_el2_usb_intid != 0U) && (intid == g_el2_usb_intid)) {
      if (dwc3_dev_poll () == 0U) {
        g_el2_usb_empty_irqs++;
        if (g_el2_usb_empty_irqs >= 4U) {
          gic_disable_spi (g_el2_usb_intid);
          g_el2_usb_intid = 0U;
          uart_puts ("[A64CoreMonitor] EL2 USB SPI storm guarded, switched to timer poll\n");
        }
      } else {
        g_el2_usb_empty_irqs = 0U;
      }
      check_gdb = 1;
    } else if (intid < 32U) {
      gic_disable_ppi (intid);
    } else {
      gic_disable_spi (intid);
      (void)vaic_raise_hw_irq (intid - 32U);
    }

    mmio_write32 (g_gicc_base + GICC_EOIR, (uint32_t)iar);
    gic_sync_virq ();
  }

  if (check_gdb) {
    gdb_poll_host_break (frame);
  }
}

uint64_t
gic_get_timer_fiq_count (void)
{
  uint64_t total = 0ULL;
  uint32_t i;
  uint32_t n = smp_get_cpu_count ();

  for (i = 0U; i < n; i++) {
    total += g_cpus[i].timer_fiq_count;
  }
  return total;
}

void
gic_sync_vfiq (void)
{
  monitor_cpu_t *cpu = monitor_current_cpu ();
  uint64_t       hcr;
  int            want_vf;

  if (cpu->timer_vfiq_active != 0U) {
    uint64_t ctl = read_cntv_ctl_el0 ();
    /* Deassert timer VFIQ source once EL1 has masked, disabled, or cleared ISTATUS on CNTV. */
    if (((ctl & 1ULL) == 0ULL) || ((ctl & 2ULL) != 0ULL) || ((ctl & 4ULL) == 0ULL)) {
      cpu->timer_vfiq_active = 0U;
      gic_enable_ppi (GIC_PPI_VTIMER);
    }
  }

  /* Defer Virtual FIQ while executing in GXF GL1 (SP_EL1 holds SP_GL1); re-assert on GEXIT. */
  want_vf = (!gxf_is_in_gl1 ()) &&
            ((cpu->timer_vfiq_active != 0U) || (__atomic_load_n (&cpu->ipi_pending, __ATOMIC_ACQUIRE) != 0U));
  hcr     = read_hcr_el2 ();

  if (want_vf) {
    if ((hcr & HCR_EL2_VF) == 0ULL) {
      write_hcr_el2 (hcr | HCR_EL2_VF);
    }
  } else {
    if ((hcr & HCR_EL2_VF) != 0ULL) {
      write_hcr_el2 (hcr & ~HCR_EL2_VF);
    }
  }
}

void
gic_sync_virq (void)
{
  uint64_t hcr;
  int      want_vi;

  want_vi = (!gxf_is_in_gl1 ()) && (vaic_has_pending_irq () != 0);
  hcr     = read_hcr_el2 ();

  if (want_vi) {
    if ((hcr & HCR_EL2_VI) == 0ULL) {
      write_hcr_el2 (hcr | HCR_EL2_VI);
    }
  } else {
    if ((hcr & HCR_EL2_VI) != 0ULL) {
      write_hcr_el2 (hcr & ~HCR_EL2_VI);
    }
  }
}
