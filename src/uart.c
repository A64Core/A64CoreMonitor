/** @file
  Minimal SMP-safe early MMIO UART console for A64CoreMonitor (PL011 / SBSA / 16550).

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#include "monitor.h"

static volatile uint64_t g_uart_base = 0;
static uint32_t          g_uart_type = AC_MONITOR_UART_PL011;
static el2_spinlock_t    g_uart_lock = {0U};

static inline uint32_t
mmio_read32 (uint64_t addr)
{
  return *(volatile uint32_t *)(uintptr_t)addr;
}

static inline void
mmio_write32 (uint64_t addr, uint32_t val)
{
  *(volatile uint32_t *)(uintptr_t)addr = val;
}

static void
uart_putc_unlocked (char ch)
{
  usb_cdc_log_putc (ch);

  if (g_uart_base == 0) {
    return;
  }

  if ((g_uart_type == AC_MONITOR_UART_16550) || (g_uart_type == AC_MONITOR_UART_16550_GA)) {
    while ((mmio_read32 (g_uart_base + 0x14ULL) & (1U << 5)) == 0U) {
    }

    mmio_write32 (g_uart_base, (uint32_t)(uint8_t)ch);
    return;
  }

  /* Default: ARM PL011 / SBSA Generic UART */
  while ((mmio_read32 (g_uart_base + 0x18ULL) & (1U << 5)) != 0U) {
  }

  mmio_write32 (g_uart_base, (uint32_t)(uint8_t)ch);
}

void
uart_init (uint64_t base, uint32_t type)
{
  g_uart_lock.lock = 0U;
  if ((base == 0ULL) || ((type != AC_MONITOR_UART_16550) && (type != AC_MONITOR_UART_16550_GA) &&
                         (type != AC_MONITOR_UART_PL011) && (type != AC_MONITOR_UART_SBSA))) {
    g_uart_base = 0ULL;
    g_uart_type = AC_MONITOR_UART_PL011;
    return;
  }

  g_uart_base = base;
  g_uart_type = type;
}

void
uart_putc (char ch)
{
  el2_spin_lock (&g_uart_lock);
  uart_putc_unlocked (ch);
  el2_spin_unlock (&g_uart_lock);
}

void
uart_puts (const char *str)
{
  if (str == 0) {
    return;
  }

  el2_spin_lock (&g_uart_lock);
  while (*str != '\0') {
    if (*str == '\n') {
      uart_putc_unlocked ('\r');
    }

    uart_putc_unlocked (*str++);
  }
  el2_spin_unlock (&g_uart_lock);
}

void
uart_put_hex64 (uint64_t val)
{
  static const char hex[] = "0123456789ABCDEF";
  int               shift;

  el2_spin_lock (&g_uart_lock);
  uart_putc_unlocked ('0');
  uart_putc_unlocked ('x');
  for (shift = 60; shift >= 0; shift -= 4) {
    uart_putc_unlocked (hex[(val >> (unsigned)shift) & 0xFU]);
  }
  el2_spin_unlock (&g_uart_lock);
}
