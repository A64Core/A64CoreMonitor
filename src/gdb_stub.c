/** @file
  EL2 GDB Remote Serial Protocol (RSP) stub over USB CDC-ACM Port 0.

  Provides transparent EL2 hardware/software breakpoints, watchpoints,
  single-step execution, cache-coherent VA/PA memory access with fault
  recovery, virtual time freezing (CNTVOFF_EL2), and monitor commands.

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#include "monitor.h"

#define GDB_PACKET_MAX 4096U
#define GDB_SW_BP_MAX  32U
#define GDB_HW_REG_MAX 16U

/* BRK #0xA640 (dedicated A64Core EL2 GDB software breakpoint encoding). */
#define GDB_BRK_IMM16 0xA640U
#define GDB_BRK_INSN  0xD434C800U

/* Debug Exception Classes routed to EL2 when MDCR_EL2.TDE=1. */
#define ESR_EC_BP_LOWER   0x30U
#define ESR_EC_STEP_LOWER 0x32U
#define ESR_EC_WP_LOWER   0x34U
#define ESR_EC_BRK64      0x3CU

/* MDSCR_EL1 control bits. */
#define MDSCR_SS  (1ULL << 0)
#define MDSCR_KDE (1ULL << 13)
#define MDSCR_MDE (1ULL << 15)

/* SPSR / PSTATE bits. */
#define SPSR_F_BIT      (1ULL << 6)
#define SPSR_I_BIT      (1ULL << 7)
#define SPSR_D_BIT      (1ULL << 9)
#define SPSR_BTYPE_MASK (3ULL << 10)
#define SPSR_IL_BIT     (1ULL << 20)
#define SPSR_SS_BIT     (1ULL << 21)
#define SPSR_PAN_BIT    (1ULL << 22)

/* SCTLR_EL1 control bits. */
#define SCTLR_SPAN_BIT (1ULL << 23)

/* GDB signal numbers. */
#define GDB_SIG_INT  2U
#define GDB_SIG_TRAP 5U

typedef struct {
  uint8_t  active;
  uint64_t va;
  uint64_t pa;
  uint32_t orig_insn;
} gdb_sw_bp_t;

typedef struct {
  uint8_t  active;
  uint64_t addr;
} gdb_hw_bp_t;

typedef struct {
  uint8_t  active;
  uint8_t  type; /* 2=write, 3=read, 4=access */
  uint32_t size;
  uint64_t addr;
} gdb_hw_wp_t;

static int            g_gdb_enabled     = 0;
static int            g_gdb_in_stub     = 0;
static el2_spinlock_t g_gdb_lock        = {0U};
static int            g_no_ack_mode     = 0;
static int            g_catch_all_brk   = 0;
static int            g_freeze_time     = 0;
static int            g_stepping        = 0;
static uint64_t       g_step_saved_daif = 0ULL;
static uint32_t       g_last_signal     = GDB_SIG_TRAP;
static int            g_watch_hit       = 0;
static int            g_watch_is_write  = 0;
static uint64_t       g_watch_addr      = 0ULL;
static uint32_t       g_num_hw_bps      = 0U;
static uint32_t       g_num_hw_wps      = 0U;
static gdb_sw_bp_t    g_sw_bps[GDB_SW_BP_MAX];
static gdb_hw_bp_t    g_hw_bps[GDB_HW_REG_MAX];
static gdb_hw_wp_t    g_hw_wps[GDB_HW_REG_MAX];

static char g_rx_buf[GDB_PACKET_MAX + 16U];
static char g_tx_buf[GDB_PACKET_MAX + 16U];
static char g_cmd_out[1536];

/* clang-format off */
static const char g_target_xml[] =
  "<?xml version=\"1.0\"?>"
  "<!DOCTYPE target SYSTEM \"gdb-target.dtd\">"
  "<target version=\"1.0\">"
  "<architecture>aarch64</architecture>"
  "<feature name=\"org.gnu.gdb.aarch64.core\">"
  "<reg name=\"x0\" bitsize=\"64\" regnum=\"0\"/>"
  "<reg name=\"x1\" bitsize=\"64\"/>"
  "<reg name=\"x2\" bitsize=\"64\"/>"
  "<reg name=\"x3\" bitsize=\"64\"/>"
  "<reg name=\"x4\" bitsize=\"64\"/>"
  "<reg name=\"x5\" bitsize=\"64\"/>"
  "<reg name=\"x6\" bitsize=\"64\"/>"
  "<reg name=\"x7\" bitsize=\"64\"/>"
  "<reg name=\"x8\" bitsize=\"64\"/>"
  "<reg name=\"x9\" bitsize=\"64\"/>"
  "<reg name=\"x10\" bitsize=\"64\"/>"
  "<reg name=\"x11\" bitsize=\"64\"/>"
  "<reg name=\"x12\" bitsize=\"64\"/>"
  "<reg name=\"x13\" bitsize=\"64\"/>"
  "<reg name=\"x14\" bitsize=\"64\"/>"
  "<reg name=\"x15\" bitsize=\"64\"/>"
  "<reg name=\"x16\" bitsize=\"64\"/>"
  "<reg name=\"x17\" bitsize=\"64\"/>"
  "<reg name=\"x18\" bitsize=\"64\"/>"
  "<reg name=\"x19\" bitsize=\"64\"/>"
  "<reg name=\"x20\" bitsize=\"64\"/>"
  "<reg name=\"x21\" bitsize=\"64\"/>"
  "<reg name=\"x22\" bitsize=\"64\"/>"
  "<reg name=\"x23\" bitsize=\"64\"/>"
  "<reg name=\"x24\" bitsize=\"64\"/>"
  "<reg name=\"x25\" bitsize=\"64\"/>"
  "<reg name=\"x26\" bitsize=\"64\"/>"
  "<reg name=\"x27\" bitsize=\"64\"/>"
  "<reg name=\"x28\" bitsize=\"64\"/>"
  "<reg name=\"fp\" bitsize=\"64\" type=\"data_ptr\"/>"
  "<reg name=\"lr\" bitsize=\"64\" type=\"code_ptr\"/>"
  "<reg name=\"sp\" bitsize=\"64\" type=\"data_ptr\"/>"
  "<reg name=\"pc\" bitsize=\"64\" type=\"code_ptr\"/>"
  "<reg name=\"cpsr\" bitsize=\"32\" type=\"uint32\"/>"
  "</feature>"
  "</target>";
/* clang-format on */

/* --- String & hex utilities (freestanding, zero ABS64 relocations) --- */

static uint32_t
str_len (const char *s)
{
  uint32_t n = 0U;

  while (s[n] != '\0') {
    n++;
  }
  return n;
}

static int
str_starts_with (const char *s, const char *prefix)
{
  while (*prefix != '\0') {
    if (*s++ != *prefix++) {
      return 0;
    }
  }
  return 1;
}

static int
str_eq (const char *a, const char *b)
{
  while ((*a != '\0') && (*a == *b)) {
    a++;
    b++;
  }
  return (*a == *b);
}

static char
nibble_to_hex (uint32_t v)
{
  v &= 0xFU;
  return (v < 10U) ? (char)('0' + v) : (char)('a' + (v - 10U));
}

static int
hex_to_nibble (char c)
{
  if ((c >= '0') && (c <= '9')) {
    return (int)(c - '0');
  }
  if ((c >= 'a') && (c <= 'f')) {
    return (int)(c - 'a') + 10;
  }
  if ((c >= 'A') && (c <= 'F')) {
    return (int)(c - 'A') + 10;
  }
  return -1;
}

static int
parse_hex_u64 (const char **pp, uint64_t *out)
{
  const char *p     = *pp;
  uint64_t    val   = 0ULL;
  uint32_t    count = 0U;

  if ((p[0] == '0') && ((p[1] == 'x') || (p[1] == 'X'))) {
    p += 2;
  }

  while (*p != '\0') {
    int d = hex_to_nibble (*p);
    if (d < 0) {
      break;
    }
    val = (val << 4) | (uint64_t)(uint32_t)d;
    p++;
    count++;
  }

  if (count == 0U) {
    return 0;
  }

  *pp  = p;
  *out = val;
  return 1;
}

static uint32_t
append_str (char *dst, uint32_t pos, uint32_t cap, const char *src)
{
  while ((*src != '\0') && ((pos + 1U) < cap)) {
    dst[pos++] = *src++;
  }
  dst[pos] = '\0';
  return pos;
}

static uint32_t
append_hex_u64_be (char *dst, uint32_t pos, uint32_t cap, uint64_t val, int prefix)
{
  int shift;
  int started = 0;

  if (prefix) {
    pos = append_str (dst, pos, cap, "0x");
  }

  for (shift = 60; shift >= 0; shift -= 4) {
    uint32_t nib = (uint32_t)((val >> (unsigned)shift) & 0xFU);
    if ((nib != 0U) || started || (shift == 0)) {
      started = 1;
      if ((pos + 1U) < cap) {
        dst[pos++] = nibble_to_hex (nib);
      }
    }
  }
  dst[pos] = '\0';
  return pos;
}

static uint32_t
append_hex_u64_fixed (char *dst, uint32_t pos, uint32_t cap, uint64_t val)
{
  int shift;

  pos = append_str (dst, pos, cap, "0x");
  for (shift = 60; shift >= 0; shift -= 4) {
    if ((pos + 1U) < cap) {
      dst[pos++] = nibble_to_hex ((uint32_t)((val >> (unsigned)shift) & 0xFU));
    }
  }
  dst[pos] = '\0';
  return pos;
}

static uint32_t
append_hex_le (char *dst, uint32_t pos, uint32_t cap, uint64_t val, uint32_t nbytes)
{
  uint32_t i;

  for (i = 0U; i < nbytes; i++) {
    uint8_t b = (uint8_t)((val >> (i * 8U)) & 0xFFU);
    if ((pos + 2U) < cap) {
      dst[pos++] = nibble_to_hex ((uint32_t)(b >> 4));
      dst[pos++] = nibble_to_hex ((uint32_t)(b & 0xFU));
    }
  }
  dst[pos] = '\0';
  return pos;
}

static int
parse_hex_le (const char *src, uint32_t nbytes, uint64_t *out)
{
  uint64_t val = 0ULL;
  uint32_t i;

  for (i = 0U; i < nbytes; i++) {
    int hi = hex_to_nibble (src[i * 2U]);
    int lo = hex_to_nibble (src[(i * 2U) + 1U]);
    if ((hi < 0) || (lo < 0)) {
      return 0;
    }
    val |= ((uint64_t)(uint32_t)((hi << 4) | lo)) << (i * 8U);
  }

  *out = val;
  return 1;
}

/* --- Hardware debug register accessors (switch avoids ABS64 tables) --- */

static inline uint64_t
read_mdscr_el1 (void)
{
  uint64_t v;

  __asm__ volatile ("mrs %0, mdscr_el1" : "=r"(v));
  return v;
}

static inline void
write_mdscr_el1 (uint64_t v)
{
  __asm__ volatile ("msr mdscr_el1, %0\n\tisb" : : "r"(v));
}

/* clang-format off */
#define DEFINE_DBG_SWITCH_WRITE(fn, reg_prefix) \
  static void fn (uint32_t idx, uint64_t v)     \
  {                                             \
    switch (idx) {                              \
      case 0U:                                  \
        __asm__ volatile ("msr " reg_prefix "0_el1, %0" : : "r"(v)); \
        break;                                  \
      case 1U:                                  \
        __asm__ volatile ("msr " reg_prefix "1_el1, %0" : : "r"(v)); \
        break;                                  \
      case 2U:                                  \
        __asm__ volatile ("msr " reg_prefix "2_el1, %0" : : "r"(v)); \
        break;                                  \
      case 3U:                                  \
        __asm__ volatile ("msr " reg_prefix "3_el1, %0" : : "r"(v)); \
        break;                                  \
      case 4U:                                  \
        __asm__ volatile ("msr " reg_prefix "4_el1, %0" : : "r"(v)); \
        break;                                  \
      case 5U:                                  \
        __asm__ volatile ("msr " reg_prefix "5_el1, %0" : : "r"(v)); \
        break;                                  \
      case 6U:                                  \
        __asm__ volatile ("msr " reg_prefix "6_el1, %0" : : "r"(v)); \
        break;                                  \
      case 7U:                                  \
        __asm__ volatile ("msr " reg_prefix "7_el1, %0" : : "r"(v)); \
        break;                                  \
      case 8U:                                  \
        __asm__ volatile ("msr " reg_prefix "8_el1, %0" : : "r"(v)); \
        break;                                  \
      case 9U:                                  \
        __asm__ volatile ("msr " reg_prefix "9_el1, %0" : : "r"(v)); \
        break;                                  \
      case 10U:                                 \
        __asm__ volatile ("msr " reg_prefix "10_el1, %0" : : "r"(v)); \
        break;                                  \
      case 11U:                                 \
        __asm__ volatile ("msr " reg_prefix "11_el1, %0" : : "r"(v)); \
        break;                                  \
      case 12U:                                 \
        __asm__ volatile ("msr " reg_prefix "12_el1, %0" : : "r"(v)); \
        break;                                  \
      case 13U:                                 \
        __asm__ volatile ("msr " reg_prefix "13_el1, %0" : : "r"(v)); \
        break;                                  \
      case 14U:                                 \
        __asm__ volatile ("msr " reg_prefix "14_el1, %0" : : "r"(v)); \
        break;                                  \
      case 15U:                                 \
        __asm__ volatile ("msr " reg_prefix "15_el1, %0" : : "r"(v)); \
        break;                                  \
      default:                                  \
        break;                                  \
    }                                           \
    __asm__ volatile ("isb");                   \
  }
/* clang-format on */

DEFINE_DBG_SWITCH_WRITE (write_dbgbvr, "dbgbvr")
DEFINE_DBG_SWITCH_WRITE (write_dbgbcr, "dbgbcr")
DEFINE_DBG_SWITCH_WRITE (write_dbgwvr, "dbgwvr")
DEFINE_DBG_SWITCH_WRITE (write_dbgwcr, "dbgwcr")

static inline void
unlock_debug_os_lock (void)
{
  /* Unlock ARMv8 Debug OS Lock (OSLSR_EL1.OSLK=0) so HW BP/WP and Software Step fire. */
  __asm__ volatile ("msr oslar_el1, xzr\n\tisb");
}

static void
gdb_sync_mdscr_mde (void)
{
  uint32_t i;
  int      any = 0;
  uint64_t mdscr;

  unlock_debug_os_lock ();

  for (i = 0U; i < g_num_hw_bps; i++) {
    if (g_hw_bps[i].active != 0U) {
      any = 1;
      break;
    }
  }
  if (!any) {
    for (i = 0U; i < g_num_hw_wps; i++) {
      if (g_hw_wps[i].active != 0U) {
        any = 1;
        break;
      }
    }
  }

  mdscr = read_mdscr_el1 ();
  if (any) {
    mdscr |= MDSCR_MDE | MDSCR_KDE;
  } else {
    mdscr &= ~MDSCR_MDE;
  }
  write_mdscr_el1 (mdscr);
}

/* --- Cache-coherent safe EL1/physical memory translation & access --- */

static int
el2_va_to_pa (uint64_t va, int for_write, uint64_t *pa_out, int *cacheable_out, uint64_t *par_out)
{
  uint64_t sctlr;
  uint64_t par;
  uint8_t  attr;

  __asm__ volatile ("mrs %0, sctlr_el1" : "=r"(sctlr));
  if ((sctlr & 1ULL) == 0ULL) {
    *pa_out        = va;
    *cacheable_out = 0;
    if (par_out != 0) {
      *par_out = 0ULL;
    }
    return 1;
  }

  if (for_write) {
    __asm__ volatile ("at s1e1w, %1\n\tisb\n\tmrs %0, par_el1" : "=r"(par) : "r"(va) : "memory");
    if ((par & 1ULL) != 0ULL) {
      /* Fallback to S1E1R so EL2 can patch read-only kernel code pages (e.g. __TEXT_EXEC). */
      __asm__ volatile ("at s1e1r, %1\n\tisb\n\tmrs %0, par_el1" : "=r"(par) : "r"(va) : "memory");
    }
  } else {
    __asm__ volatile ("at s1e1r, %1\n\tisb\n\tmrs %0, par_el1" : "=r"(par) : "r"(va) : "memory");
  }

  if (((par & 1ULL) != 0ULL) && (((va >> 55) & 1ULL) == 0ULL)) {
    /* Try EL0 translation for user-space addresses when PAN or EL0-only mapping applies. */
    __asm__ volatile ("at s1e0r, %1\n\tisb\n\tmrs %0, par_el1" : "=r"(par) : "r"(va) : "memory");
  }

  if (par_out != 0) {
    *par_out = par;
  }
  if ((par & 1ULL) != 0ULL) {
    return 0;
  }

  *pa_out        = (par & 0x0000FFFFFFFFF000ULL) | (va & 0xFFFULL);
  attr           = (uint8_t)((par >> 56) & 0xFFU);
  *cacheable_out = (((attr & 0xF0U) != 0U) && (attr != 0x44U)) ? 1 : 0;
  return 1;
}

static void
clean_dcache_line_pa (uint64_t pa)
{
  uint64_t line = pa & ~63ULL;

  __asm__ volatile ("dc cvac, %0\n\tdsb sy" : : "r"(line) : "memory");
}

static void
clean_inv_dcache_line_pa (uint64_t pa)
{
  uint64_t line = pa & ~63ULL;

  __asm__ volatile ("dc civac, %0\n\tdsb ish" : : "r"(line) : "memory");
}

static void
invalidate_icache_all (void)
{
  __asm__ volatile ("ic ialluis\n\tdsb ish\n\tisb" : : : "memory");
}

static int
gdb_read_va_byte (uint64_t va, uint8_t *out)
{
  uint64_t pa;
  int      cacheable;

  if (!el2_va_to_pa (va, 0, &pa, &cacheable, 0)) {
    return 0;
  }
  if (cacheable) {
    clean_dcache_line_pa (pa);
  }
  return (el2_safe_read8 (pa, out) == 0);
}

static int
gdb_write_va_byte (uint64_t va, uint8_t val)
{
  uint64_t pa;
  int      cacheable;
  int      rc;

  if (!el2_va_to_pa (va, 1, &pa, &cacheable, 0)) {
    return 0;
  }
  if (cacheable) {
    /* Flush dirty EL1 sibling bytes in the same cache line before PoC write. */
    clean_dcache_line_pa (pa);
  }
  rc = el2_safe_write8 (pa, val);
  if (rc != 0) {
    return 0;
  }
  if (cacheable) {
    clean_inv_dcache_line_pa (pa);
  }
  return 1;
}

static int
gdb_read_pa_u32 (uint64_t pa, int cacheable, uint32_t *out)
{
  if (cacheable) {
    clean_dcache_line_pa (pa);
  }
  return (el2_safe_read32 (pa, out) == 0);
}

static int
gdb_write_pa_u32 (uint64_t pa, int cacheable, uint32_t val, int sync_icache)
{
  int rc;

  if (cacheable) {
    clean_dcache_line_pa (pa);
  }
  rc = el2_safe_write32 (pa, val);
  if (rc != 0) {
    return 0;
  }
  if (cacheable) {
    clean_inv_dcache_line_pa (pa);
  }
  if (sync_icache) {
    invalidate_icache_all ();
  }
  return 1;
}

/* --- Software & Hardware Breakpoint / Watchpoint Management --- */

static int
gdb_find_sw_bp_by_va (uint64_t va)
{
  uint32_t i;

  for (i = 0U; i < GDB_SW_BP_MAX; i++) {
    if ((g_sw_bps[i].active != 0U) && (g_sw_bps[i].va == va)) {
      return (int)i;
    }
  }
  return -1;
}

static int
gdb_sw_bp_insert (uint64_t va)
{
  uint64_t pa;
  int      cacheable;
  uint32_t orig;
  uint32_t i;

  if ((va & 3ULL) != 0ULL) {
    return 0;
  }
  if (gdb_find_sw_bp_by_va (va) >= 0) {
    return 1;
  }

  for (i = 0U; i < GDB_SW_BP_MAX; i++) {
    if (g_sw_bps[i].active == 0U) {
      if (!el2_va_to_pa (va, 1, &pa, &cacheable, 0)) {
        return 0;
      }
      if (!gdb_read_pa_u32 (pa, cacheable, &orig)) {
        return 0;
      }
      if (!gdb_write_pa_u32 (pa, cacheable, GDB_BRK_INSN, 1)) {
        return 0;
      }
      g_sw_bps[i].active    = 1U;
      g_sw_bps[i].va        = va;
      g_sw_bps[i].pa        = pa;
      g_sw_bps[i].orig_insn = orig;
      return 1;
    }
  }
  return 0;
}

static int
gdb_sw_bp_remove (uint64_t va)
{
  int idx = gdb_find_sw_bp_by_va (va);

  if (idx < 0) {
    return 1;
  }

  (void)gdb_write_pa_u32 (g_sw_bps[idx].pa, 1, g_sw_bps[idx].orig_insn, 1);
  g_sw_bps[idx].active = 0U;
  return 1;
}

static int
gdb_hw_bp_insert (uint64_t addr)
{
  uint32_t i;
  uint64_t aligned = addr & ~3ULL;

  for (i = 0U; i < g_num_hw_bps; i++) {
    if ((g_hw_bps[i].active != 0U) && (g_hw_bps[i].addr == aligned)) {
      return 1;
    }
  }
  for (i = 0U; i < g_num_hw_bps; i++) {
    if (g_hw_bps[i].active == 0U) {
      /* E=1 (0), PMC=0b11 (2:1), BAS=0b1111 (8:5), HMC=1 (13) -> EL0+EL1 match. */
      uint64_t bcr = (1ULL << 0) | (3ULL << 1) | (0xFULL << 5) | (1ULL << 13);

      g_hw_bps[i].active = 1U;
      g_hw_bps[i].addr   = aligned;
      write_dbgbvr (i, aligned);
      write_dbgbcr (i, bcr);
      gdb_sync_mdscr_mde ();
      return 1;
    }
  }
  return 0;
}

static int
gdb_hw_bp_remove (uint64_t addr)
{
  uint32_t i;
  uint64_t aligned = addr & ~3ULL;

  for (i = 0U; i < g_num_hw_bps; i++) {
    if ((g_hw_bps[i].active != 0U) && (g_hw_bps[i].addr == aligned)) {
      g_hw_bps[i].active = 0U;
      write_dbgbcr (i, 0ULL);
      write_dbgbvr (i, 0ULL);
      gdb_sync_mdscr_mde ();
      return 1;
    }
  }
  return 1;
}

static int
gdb_hw_wp_insert (uint8_t type, uint64_t addr, uint32_t size)
{
  uint32_t i;
  uint32_t off;
  uint32_t bas;
  uint64_t lsc;
  uint64_t wcr;
  uint64_t aligned;

  if ((size == 0U) || (size > 8U)) {
    size = 4U;
  }

  off = (uint32_t)(addr & 7ULL);
  if ((off + size) > 8U) {
    size = 8U - off;
  }

  aligned = addr & ~7ULL;
  bas     = ((1U << size) - 1U) << off;

  if (type == 2U) {
    lsc = 2ULL; /* Store (write watchpoint) */
  } else if (type == 3U) {
    lsc = 1ULL; /* Load (read watchpoint) */
  } else {
    lsc = 3ULL; /* Load or store (access watchpoint) */
  }

  for (i = 0U; i < g_num_hw_wps; i++) {
    if ((g_hw_wps[i].active != 0U) && (g_hw_wps[i].addr == addr) && (g_hw_wps[i].type == type)) {
      return 1;
    }
  }

  for (i = 0U; i < g_num_hw_wps; i++) {
    if (g_hw_wps[i].active == 0U) {
      wcr = (1ULL << 0) | (3ULL << 1) | (lsc << 3) | ((uint64_t)(bas & 0xFFU) << 5) | (1ULL << 13);

      g_hw_wps[i].active = 1U;
      g_hw_wps[i].type   = type;
      g_hw_wps[i].size   = size;
      g_hw_wps[i].addr   = addr;
      write_dbgwvr (i, aligned);
      write_dbgwcr (i, wcr);
      gdb_sync_mdscr_mde ();
      return 1;
    }
  }
  return 0;
}

static int
gdb_hw_wp_remove (uint8_t type, uint64_t addr)
{
  uint32_t i;

  for (i = 0U; i < g_num_hw_wps; i++) {
    if ((g_hw_wps[i].active != 0U) && (g_hw_wps[i].addr == addr) && (g_hw_wps[i].type == type)) {
      g_hw_wps[i].active = 0U;
      write_dbgwcr (i, 0ULL);
      write_dbgwvr (i, 0ULL);
      gdb_sync_mdscr_mde ();
      return 1;
    }
  }
  return 1;
}

static void
gdb_remove_all_breakpoints (void)
{
  uint32_t i;

  for (i = 0U; i < GDB_SW_BP_MAX; i++) {
    if (g_sw_bps[i].active != 0U) {
      (void)gdb_write_pa_u32 (g_sw_bps[i].pa, 1, g_sw_bps[i].orig_insn, 1);
      g_sw_bps[i].active = 0U;
    }
  }
  for (i = 0U; i < g_num_hw_bps; i++) {
    g_hw_bps[i].active = 0U;
    write_dbgbcr (i, 0ULL);
    write_dbgbvr (i, 0ULL);
  }
  for (i = 0U; i < g_num_hw_wps; i++) {
    g_hw_wps[i].active = 0U;
    write_dbgwcr (i, 0ULL);
    write_dbgwvr (i, 0ULL);
  }
  gdb_sync_mdscr_mde ();
}

/* --- Register helpers (x0..x30, sp, pc, cpsr) --- */

static uint64_t
gdb_get_reg (const monitor_trap_frame_t *frame, uint32_t regno)
{
  if (regno <= 30U) {
    return frame->x[regno];
  }
  if (regno == 31U) {
    uint64_t sp_val;
    uint32_t mode = (uint32_t)(frame->spsr & 0xFU);
    if ((mode == 0U) || (mode == 4U)) {
      __asm__ volatile ("mrs %0, sp_el0" : "=r"(sp_val));
    } else {
      __asm__ volatile ("mrs %0, sp_el1" : "=r"(sp_val));
    }
    return sp_val;
  }
  if (regno == 32U) {
    return frame->elr;
  }
  if (regno == 33U) {
    return frame->spsr & 0xFFFFFFFFULL;
  }
  return 0ULL;
}

static int
gdb_set_reg (monitor_trap_frame_t *frame, uint32_t regno, uint64_t val)
{
  if (regno <= 30U) {
    frame->x[regno] = val;
    return 1;
  }
  if (regno == 31U) {
    uint32_t mode = (uint32_t)(frame->spsr & 0xFU);
    if ((mode == 0U) || (mode == 4U)) {
      __asm__ volatile ("msr sp_el0, %0" : : "r"(val));
    } else {
      __asm__ volatile ("msr sp_el1, %0" : : "r"(val));
    }
    return 1;
  }
  if (regno == 32U) {
    frame->elr = val;
    return 1;
  }
  if (regno == 33U) {
    frame->spsr = val & 0xFFFFFFFFULL;
    return 1;
  }
  return 0;
}

/* --- RSP packet framing over USB CDC Port 0 --- */

static void
gdb_send_packet (const char *payload)
{
  uint8_t  cksum = 0U;
  uint32_t i;
  uint32_t len = str_len (payload);

  for (;;) {
    cksum = 0U;
    usb_cdc_gdb_putc ((uint8_t)'$');
    for (i = 0U; i < len; i++) {
      uint8_t ch = (uint8_t)payload[i];
      cksum += ch;
      usb_cdc_gdb_putc (ch);
    }
    usb_cdc_gdb_putc ((uint8_t)'#');
    usb_cdc_gdb_putc ((uint8_t)nibble_to_hex ((uint32_t)(cksum >> 4)));
    usb_cdc_gdb_putc ((uint8_t)nibble_to_hex ((uint32_t)(cksum & 0xFU)));
    usb_cdc_gdb_flush ();

    if (g_no_ack_mode) {
      return;
    }

    /* Wait for '+' ACK or '-' NACK (retransmit on '-'). */
    for (;;) {
      uint8_t ack = usb_cdc_gdb_getc ();
      if (ack == (uint8_t)'+') {
        return;
      }
      if (ack == (uint8_t)'-') {
        break;
      }
      if (ack == (uint8_t)'$') {
        /* Host moved on without ACK; do not deadlock. */
        return;
      }
    }
  }
}

static uint32_t
gdb_recv_packet (char *buf, uint32_t max_len)
{
  for (;;) {
    uint8_t  ch;
    uint32_t len = 0U;
    uint8_t  sum = 0U;
    int      h1;
    int      h2;
    uint8_t  want;

    do {
      ch = usb_cdc_gdb_getc ();
    } while (ch != (uint8_t)'$');

    for (;;) {
      ch = usb_cdc_gdb_getc ();
      if (ch == (uint8_t)'#') {
        break;
      }
      if (ch == (uint8_t)'$') {
        len = 0U;
        sum = 0U;
        continue;
      }
      sum += ch;
      if (len < max_len) {
        buf[len++] = (char)ch;
      }
    }
    buf[len] = '\0';

    h1 = hex_to_nibble ((char)usb_cdc_gdb_getc ());
    h2 = hex_to_nibble ((char)usb_cdc_gdb_getc ());

    if (g_no_ack_mode) {
      return len;
    }

    want = (uint8_t)(((h1 & 0xF) << 4) | (h2 & 0xF));
    if ((h1 >= 0) && (h2 >= 0) && (want == sum)) {
      usb_cdc_gdb_putc ((uint8_t)'+');
      usb_cdc_gdb_flush ();
      return len;
    }

    usb_cdc_gdb_putc ((uint8_t)'-');
    usb_cdc_gdb_flush ();
  }
}

static void
gdb_send_stop_reply (uint32_t sig)
{
  uint32_t pos = 0U;

  g_tx_buf[pos++] = 'T';
  g_tx_buf[pos++] = nibble_to_hex ((sig >> 4) & 0xFU);
  g_tx_buf[pos++] = nibble_to_hex (sig & 0xFU);
  pos             = append_str (g_tx_buf, pos, sizeof (g_tx_buf), "thread:1;");

  if (g_watch_hit) {
    pos = append_str (g_tx_buf, pos, sizeof (g_tx_buf), g_watch_is_write ? "watch:" : "rwatch:");
    pos = append_hex_u64_be (g_tx_buf, pos, sizeof (g_tx_buf), g_watch_addr, 0);
    pos = append_str (g_tx_buf, pos, sizeof (g_tx_buf), ";");
  }

  g_tx_buf[pos] = '\0';
  gdb_send_packet (g_tx_buf);
}

/* --- Monitor commands (qRcmd / LLDB `process plugin packet monitor <cmd>`) --- */

static void
gdb_send_rcmd_text (const char *text)
{
  uint32_t pos = 0U;
  uint32_t i   = 0U;

  while ((text[i] != '\0') && ((pos + 2U) < sizeof (g_tx_buf))) {
    uint8_t b       = (uint8_t)text[i++];
    g_tx_buf[pos++] = nibble_to_hex ((uint32_t)(b >> 4));
    g_tx_buf[pos++] = nibble_to_hex ((uint32_t)(b & 0xFU));
  }
  g_tx_buf[pos] = '\0';
  gdb_send_packet (pos > 0U ? g_tx_buf : "OK");
}

static const char *
skip_spaces (const char *p)
{
  while ((*p == ' ') || (*p == '\t')) {
    p++;
  }
  return p;
}

static void
gdb_handle_rcmd (const char *hex_cmd, const monitor_trap_frame_t *frame)
{
  char        cmd[128];
  uint32_t    clen = 0U;
  uint32_t    pos  = 0U;
  const char *p    = hex_cmd;

  while ((p[0] != '\0') && (p[1] != '\0') && ((clen + 1U) < sizeof (cmd))) {
    int hi = hex_to_nibble (p[0]);
    int lo = hex_to_nibble (p[1]);
    if ((hi < 0) || (lo < 0)) {
      break;
    }
    cmd[clen++] = (char)((hi << 4) | lo);
    p += 2;
  }
  cmd[clen]    = '\0';
  g_cmd_out[0] = '\0';

  p = skip_spaces (cmd);

  if ((*p == '\0') || str_eq (p, "help")) {
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out),
                      "A64CoreMonitor EL2 GDB commands:\n"
                      "  regs              - Dump key EL1/EL2 system registers\n"
                      "  va2pa <va>        - Translate EL1 VA to PA and PAR_EL1\n"
                      "  pr <pa> [len]     - Safe physical memory read (hex dump, max 256B)\n"
                      "  pw <pa> <val32>   - Safe physical 32-bit write\n"
                      "  stat              - Show trap/timer/USB/breakpoint counters\n"
                      "  smp               - Dump per-CPU SMP online/PC/SCTLR/trap telemetry\n"
                      "  catchbrk [on|off] - Catch non-GDB EL1/EL0 BRK instructions\n"
                      "  freeze [on|off]   - Adjust CNTVOFF_EL2 while halted (default off)\n"
                      "  reset             - PSCI SYSTEM_RESET reboot\n");
    gdb_send_rcmd_text (g_cmd_out);
    return;
  }

  if (str_eq (p, "regs")) {
    uint64_t sctlr;
    uint64_t tcr;
    uint64_t ttbr0;
    uint64_t ttbr1;
    uint64_t vbar;
    uint64_t sp0;
    uint64_t sp1;
    uint64_t elr1;
    uint64_t spsr1;
    uint64_t esr1;
    uint64_t far1;
    uint64_t hcr2;
    uint64_t mdcr2;
    uint64_t oslsr;
    uint64_t cntvoff;
    uint64_t cntpct;

    __asm__ volatile ("mrs %0, sctlr_el1" : "=r"(sctlr));
    __asm__ volatile ("mrs %0, tcr_el1" : "=r"(tcr));
    __asm__ volatile ("mrs %0, ttbr0_el1" : "=r"(ttbr0));
    __asm__ volatile ("mrs %0, ttbr1_el1" : "=r"(ttbr1));
    __asm__ volatile ("mrs %0, vbar_el1" : "=r"(vbar));
    __asm__ volatile ("mrs %0, sp_el0" : "=r"(sp0));
    __asm__ volatile ("mrs %0, sp_el1" : "=r"(sp1));
    __asm__ volatile ("mrs %0, elr_el1" : "=r"(elr1));
    __asm__ volatile ("mrs %0, spsr_el1" : "=r"(spsr1));
    __asm__ volatile ("mrs %0, esr_el1" : "=r"(esr1));
    __asm__ volatile ("mrs %0, far_el1" : "=r"(far1));
    __asm__ volatile ("mrs %0, hcr_el2" : "=r"(hcr2));
    __asm__ volatile ("mrs %0, mdcr_el2" : "=r"(mdcr2));
    __asm__ volatile ("mrs %0, oslsr_el1" : "=r"(oslsr));
    __asm__ volatile ("mrs %0, cntvoff_el2" : "=r"(cntvoff));
    __asm__ volatile ("mrs %0, cntpct_el0" : "=r"(cntpct));

    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "ELR_EL2   = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), frame->elr);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "  SPSR_EL2  = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), frame->spsr);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "\nSCTLR_EL1 = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), sctlr);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "  TCR_EL1   = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), tcr);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "\nTTBR0_EL1 = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), ttbr0);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "  TTBR1_EL1 = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), ttbr1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "\nVBAR_EL1  = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), vbar);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "  SP_EL1    = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), sp1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "\nSP_EL0    = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), sp0);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "  ELR_EL1   = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), elr1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "\nSPSR_EL1  = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), spsr1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "  ESR_EL1   = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), esr1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "\nFAR_EL1   = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), far1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "  HCR_EL2   = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), hcr2);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "\nMDCR_EL2  = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), mdcr2);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "  MDSCR_EL1 = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), read_mdscr_el1 ());
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "\nCNTVOFF   = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), cntvoff);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "  CNTPCT    = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), cntpct);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "\nOSLSR_EL1 = ");
    pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), oslsr);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "  GXF GL1   = ");
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), gxf_is_in_gl1 () ? "1\n" : "0\n");
    gdb_send_rcmd_text (g_cmd_out);
    return;
  }

  if (str_starts_with (p, "va2pa ")) {
    uint64_t va        = 0ULL;
    uint64_t pa        = 0ULL;
    uint64_t par       = 0ULL;
    int      cacheable = 0;

    p = skip_spaces (p + 6);
    if (!parse_hex_u64 (&p, &va)) {
      gdb_send_rcmd_text ("Usage: va2pa <hex_va>\n");
      return;
    }
    if (el2_va_to_pa (va, 0, &pa, &cacheable, &par)) {
      pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "VA ");
      pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), va);
      pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " -> PA ");
      pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), pa);
      pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " PAR=");
      pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), par);
      pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), cacheable ? " (cacheable)\n" : " (device/nc)\n");
    } else {
      pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "FAULT PAR_EL1=");
      pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), par);
      pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "\n");
    }
    gdb_send_rcmd_text (g_cmd_out);
    return;
  }

  if (str_starts_with (p, "pr ")) {
    uint64_t pa  = 0ULL;
    uint64_t len = 64ULL;
    uint32_t off;

    p = skip_spaces (p + 3);
    if (!parse_hex_u64 (&p, &pa)) {
      gdb_send_rcmd_text ("Usage: pr <hex_pa> [hex_len]\n");
      return;
    }
    p = skip_spaces (p);
    if (*p != '\0') {
      (void)parse_hex_u64 (&p, &len);
    }
    if (len == 0ULL) {
      len = 4ULL;
    }
    if (len > 256ULL) {
      len = 256ULL;
    }

    for (off = 0U; off < (uint32_t)len; off += 4U) {
      uint32_t val = 0U;
      if ((off & 15U) == 0U) {
        pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), pa + (uint64_t)off);
        pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), ":");
      }
      pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " ");
      if (el2_safe_read32 (pa + (uint64_t)off, &val) == 0) {
        int s;
        for (s = 28; s >= 0; s -= 4) {
          if ((pos + 1U) < sizeof (g_cmd_out)) {
            g_cmd_out[pos++] = nibble_to_hex ((val >> (unsigned)s) & 0xFU);
          }
        }
        g_cmd_out[pos] = '\0';
      } else {
        pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "????????");
      }
      if (((off & 15U) == 12U) || ((off + 4U) >= (uint32_t)len)) {
        pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "\n");
      }
    }
    gdb_send_rcmd_text (g_cmd_out);
    return;
  }

  if (str_starts_with (p, "pw ")) {
    uint64_t pa  = 0ULL;
    uint64_t val = 0ULL;

    p = skip_spaces (p + 3);
    if (!parse_hex_u64 (&p, &pa)) {
      gdb_send_rcmd_text ("Usage: pw <hex_pa> <hex_val32>\n");
      return;
    }
    p = skip_spaces (p);
    if (!parse_hex_u64 (&p, &val)) {
      gdb_send_rcmd_text ("Usage: pw <hex_pa> <hex_val32>\n");
      return;
    }
    if (el2_safe_write32 (pa, (uint32_t)val) == 0) {
      pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "Wrote ");
      pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), val & 0xFFFFFFFFULL, 1);
      pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " -> PA ");
      pos = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), pa);
      pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "\n");
    } else {
      pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "FAULT writing PA\n");
    }
    gdb_send_rcmd_text (g_cmd_out);
    return;
  }

  if (str_eq (p, "smp")) {
    uint32_t n = smp_get_cpu_count ();
    uint32_t i;

    for (i = 0U; i < n; i++) {
      const monitor_cpu_t *c = &g_cpus[i];
      pos                    = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "cpu");
      pos                    = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), (uint64_t)i, 0);
      pos                    = append_str (g_cmd_out, pos, sizeof (g_cmd_out), ": on=");
      pos                    = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), (uint64_t)c->online, 0);
      pos                    = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " hlt=");
      pos                    = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), (uint64_t)c->gdb_halted, 0);
      pos                    = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " t=");
      pos                    = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), c->trap_count, 1);
      pos                    = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " f=");
      pos                    = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), c->fast_sysreg_count, 1);
      pos                    = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " ipi=");
      pos                    = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), c->ipi_tx_count, 0);
      pos                    = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "/");
      pos                    = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), c->ipi_rx_count, 0);
      pos                    = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " hElr=");
      pos                    = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), c->halt_elr);
      pos                    = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " sctlr=");
      pos                    = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), c->halt_sctlr_el1);
      pos                    = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " lElr=");
      pos                    = append_hex_u64_fixed (g_cmd_out, pos, sizeof (g_cmd_out), c->last_elr);
      pos                    = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " lEsr=");
      pos                    = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), c->last_esr, 1);
      pos                    = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "\n");
    }
    gdb_send_rcmd_text (g_cmd_out);
    return;
  }

  if (str_eq (p, "stat")) {
    uint32_t rx_evts = 0U;
    uint32_t tx_evts = 0U;
    uint32_t sw_cnt  = 0U;
    uint32_t hw_cnt  = 0U;
    uint32_t wp_cnt  = 0U;
    uint32_t i;

    usb_cdc_get_stats (&rx_evts, &tx_evts);
    for (i = 0U; i < GDB_SW_BP_MAX; i++) {
      sw_cnt += g_sw_bps[i].active;
    }
    for (i = 0U; i < g_num_hw_bps; i++) {
      hw_cnt += g_hw_bps[i].active;
    }
    for (i = 0U; i < g_num_hw_wps; i++) {
      wp_cnt += g_hw_wps[i].active;
    }

    monitor_trap_stats_t tstats;

    monitor_get_trap_stats (&tstats);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "traps=");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), monitor_get_trap_count (), 1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " (fast=");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), tstats.fast_sysreg, 1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " sysreg=");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), tstats.sysreg, 1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " gxf=");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), tstats.gxf, 1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " emu=");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), tstats.emu, 1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " mmio=");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), tstats.mmio, 1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), ")\ntimerFiq=");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), gic_get_timer_fiq_count (), 1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " usbRx=");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), (uint64_t)rx_evts, 1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " usbTx=");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), (uint64_t)tx_evts, 1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " el2Mmu=");
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), el2_mmu_is_enabled () ? "on" : "off");
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " smpOnline=");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), (uint64_t)smp_get_online_mask (), 1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " smpCpus=");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), (uint64_t)smp_get_cpu_count (), 1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "\nswBP=");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), (uint64_t)sw_cnt, 1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " hwBP=");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), (uint64_t)hw_cnt, 1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "/");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), (uint64_t)g_num_hw_bps, 0);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " hwWP=");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), (uint64_t)wp_cnt, 1);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), "/");
    pos = append_hex_u64_be (g_cmd_out, pos, sizeof (g_cmd_out), (uint64_t)g_num_hw_wps, 0);
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), " catchbrk=");
    pos = append_str (g_cmd_out, pos, sizeof (g_cmd_out), g_catch_all_brk ? "on\n" : "off\n");
    gdb_send_rcmd_text (g_cmd_out);
    return;
  }

  if (str_starts_with (p, "catchbrk")) {
    p = skip_spaces (p + 8);
    if (str_eq (p, "on") || str_eq (p, "1")) {
      g_catch_all_brk = 1;
    } else if (str_eq (p, "off") || str_eq (p, "0")) {
      g_catch_all_brk = 0;
    }
    gdb_send_rcmd_text (g_catch_all_brk ? "catchbrk=on\n" : "catchbrk=off\n");
    return;
  }

  if (str_starts_with (p, "freeze")) {
    p = skip_spaces (p + 6);
    if (str_eq (p, "on") || str_eq (p, "1")) {
      g_freeze_time = 1;
    } else if (str_eq (p, "off") || str_eq (p, "0")) {
      g_freeze_time = 0;
    }
    gdb_send_rcmd_text (g_freeze_time ? "freeze=on\n" : "freeze=off\n");
    return;
  }

  if (str_eq (p, "reset")) {
    register uint64_t x0 __asm__ ("x0") = 0x84000009ULL; /* PSCI_SYSTEM_RESET */
    gdb_send_rcmd_text ("Rebooting via PSCI SYSTEM_RESET...\n");
    el2_delay_us (20000U);
    __asm__ volatile ("smc #0" : "+r"(x0) : : "x1", "x2", "x3", "memory");
    return;
  }

  gdb_send_rcmd_text ("Unknown monitor command. Try: help\n");
}

/* --- Main RSP Packet Handler --- */

static void
gdb_enable_single_step (monitor_trap_frame_t *frame)
{
  uint64_t mdscr;

  unlock_debug_os_lock ();
  g_stepping        = 1;
  g_step_saved_daif = frame->spsr & (SPSR_D_BIT | SPSR_I_BIT | SPSR_F_BIT);

  /* Mask IRQ/FIQ during the single stepped instruction so step stays on the target thread. */
  frame->spsr |= (SPSR_I_BIT | SPSR_F_BIT | SPSR_SS_BIT);
  frame->spsr &= ~SPSR_D_BIT;

  mdscr = read_mdscr_el1 ();
  mdscr |= (MDSCR_SS | MDSCR_KDE);
  write_mdscr_el1 (mdscr);
}

static void
gdb_disable_single_step (monitor_trap_frame_t *frame)
{
  uint64_t mdscr;

  if (!g_stepping) {
    return;
  }
  g_stepping = 0;

  mdscr = read_mdscr_el1 ();
  mdscr &= ~MDSCR_SS;
  write_mdscr_el1 (mdscr);

  frame->spsr &= ~(SPSR_SS_BIT | SPSR_D_BIT | SPSR_I_BIT | SPSR_F_BIT);
  frame->spsr |= g_step_saved_daif;
}

static void
gdb_handle_qxfer_target_xml (const char *args)
{
  uint64_t    off = 0ULL;
  uint64_t    len = 0ULL;
  uint32_t    total;
  uint32_t    copy_len;
  uint32_t    i;
  const char *p = args;

  if (!parse_hex_u64 (&p, &off) || (*p != ',')) {
    gdb_send_packet ("E00");
    return;
  }
  p++;
  if (!parse_hex_u64 (&p, &len)) {
    gdb_send_packet ("E00");
    return;
  }

  total = str_len (g_target_xml);
  if (off >= (uint64_t)total) {
    gdb_send_packet ("l");
    return;
  }

  copy_len = total - (uint32_t)off;
  if ((uint64_t)copy_len > len) {
    copy_len = (uint32_t)len;
  }
  if (copy_len > (GDB_PACKET_MAX - 8U)) {
    copy_len = GDB_PACKET_MAX - 8U;
  }

  g_tx_buf[0] = ((off + (uint64_t)copy_len) >= (uint64_t)total) ? 'l' : 'm';
  for (i = 0U; i < copy_len; i++) {
    g_tx_buf[1U + i] = g_target_xml[(uint32_t)off + i];
  }
  g_tx_buf[1U + copy_len] = '\0';
  gdb_send_packet (g_tx_buf);
}

static void
gdb_handle_mem_read (const char *args)
{
  uint64_t    addr = 0ULL;
  uint64_t    len  = 0ULL;
  uint32_t    pos  = 0U;
  uint32_t    i;
  const char *p = args;

  if (!parse_hex_u64 (&p, &addr) || (*p != ',')) {
    gdb_send_packet ("E01");
    return;
  }
  p++;
  if (!parse_hex_u64 (&p, &len)) {
    gdb_send_packet ("E01");
    return;
  }

  if (len > ((GDB_PACKET_MAX - 8U) / 2U)) {
    len = (GDB_PACKET_MAX - 8U) / 2U;
  }

  for (i = 0U; i < (uint32_t)len; i++) {
    uint64_t cur = addr + (uint64_t)i;
    uint8_t  b   = 0U;
    uint32_t bp_i;

    if (!gdb_read_va_byte (cur, &b)) {
      if (i == 0U) {
        gdb_send_packet ("E14");
        return;
      }
      break;
    }

    /* Mask installed software breakpoints so disassembly sees original instructions. */
    for (bp_i = 0U; bp_i < GDB_SW_BP_MAX; bp_i++) {
      if ((g_sw_bps[bp_i].active != 0U) && (cur >= g_sw_bps[bp_i].va) && (cur < (g_sw_bps[bp_i].va + 4ULL))) {
        uint32_t boff = (uint32_t)(cur - g_sw_bps[bp_i].va);
        b             = (uint8_t)((g_sw_bps[bp_i].orig_insn >> (boff * 8U)) & 0xFFU);
        break;
      }
    }

    g_tx_buf[pos++] = nibble_to_hex ((uint32_t)(b >> 4));
    g_tx_buf[pos++] = nibble_to_hex ((uint32_t)(b & 0xFU));
  }
  g_tx_buf[pos] = '\0';
  gdb_send_packet (g_tx_buf);
}

static void
gdb_handle_mem_write_hex (const char *args)
{
  uint64_t    addr = 0ULL;
  uint64_t    len  = 0ULL;
  uint32_t    i;
  const char *p = args;

  if (!parse_hex_u64 (&p, &addr) || (*p != ',')) {
    gdb_send_packet ("E01");
    return;
  }
  p++;
  if (!parse_hex_u64 (&p, &len) || (*p != ':')) {
    gdb_send_packet ("E01");
    return;
  }
  p++;

  for (i = 0U; i < (uint32_t)len; i++) {
    int hi = hex_to_nibble (p[0]);
    int lo = hex_to_nibble (p[1]);
    if ((hi < 0) || (lo < 0)) {
      gdb_send_packet ("E01");
      return;
    }
    if (!gdb_write_va_byte (addr + (uint64_t)i, (uint8_t)((hi << 4) | lo))) {
      gdb_send_packet ("E14");
      return;
    }
    p += 2;
  }

  invalidate_icache_all ();
  gdb_send_packet ("OK");
}

static void
gdb_handle_mem_write_bin (const char *args, uint32_t pkt_len)
{
  uint64_t    addr = 0ULL;
  uint64_t    len  = 0ULL;
  uint32_t    written;
  const char *p   = args;
  const char *end = g_rx_buf + pkt_len;

  if (!parse_hex_u64 (&p, &addr) || (*p != ',')) {
    gdb_send_packet ("E01");
    return;
  }
  p++;
  if (!parse_hex_u64 (&p, &len) || (*p != ':')) {
    gdb_send_packet ("E01");
    return;
  }
  p++;

  for (written = 0U; (written < (uint32_t)len) && (p < end); written++) {
    uint8_t b = (uint8_t)*p++;
    if ((b == 0x7DU) && (p < end)) {
      b = (uint8_t)((uint8_t)*p++ ^ 0x20U);
    }
    if (!gdb_write_va_byte (addr + (uint64_t)written, b)) {
      gdb_send_packet ("E14");
      return;
    }
  }

  if (len > 0ULL) {
    invalidate_icache_all ();
  }
  gdb_send_packet ("OK");
}

static void
gdb_handle_bp_cmd (int insert, const char *args)
{
  uint64_t    type = 0ULL;
  uint64_t    addr = 0ULL;
  uint64_t    kind = 4ULL;
  int         ok   = 0;
  const char *p    = args;

  if (!parse_hex_u64 (&p, &type) || (*p != ',')) {
    gdb_send_packet ("E01");
    return;
  }
  p++;
  if (!parse_hex_u64 (&p, &addr)) {
    gdb_send_packet ("E01");
    return;
  }
  if (*p == ',') {
    p++;
    (void)parse_hex_u64 (&p, &kind);
  }

  if (type == 0ULL) {
    ok = insert ? gdb_sw_bp_insert (addr) : gdb_sw_bp_remove (addr);
  } else if (type == 1ULL) {
    ok = insert ? gdb_hw_bp_insert (addr) : gdb_hw_bp_remove (addr);
  } else if ((type >= 2ULL) && (type <= 4ULL)) {
    ok = insert ? gdb_hw_wp_insert ((uint8_t)type, addr, (uint32_t)kind) : gdb_hw_wp_remove ((uint8_t)type, addr);
  } else {
    gdb_send_packet ("");
    return;
  }

  gdb_send_packet (ok ? "OK" : "E0E");
}

/* --- Public Entry Points --- */

void
gdb_stub_init (int enabled)
{
  uint64_t dfr0;
  uint32_t i;

  g_gdb_enabled   = enabled ? 1 : 0;
  g_gdb_in_stub   = 0;
  g_no_ack_mode   = 0;
  g_catch_all_brk = 0;
  g_stepping      = 0;
  g_watch_hit     = 0;
  g_last_signal   = GDB_SIG_TRAP;

  __asm__ volatile ("mrs %0, id_aa64dfr0_el1" : "=r"(dfr0));
  g_num_hw_bps = (uint32_t)(((dfr0 >> 12) & 0xFULL) + 1ULL);
  g_num_hw_wps = (uint32_t)(((dfr0 >> 20) & 0xFULL) + 1ULL);
  if (g_num_hw_bps > GDB_HW_REG_MAX) {
    g_num_hw_bps = GDB_HW_REG_MAX;
  }
  if (g_num_hw_wps > GDB_HW_REG_MAX) {
    g_num_hw_wps = GDB_HW_REG_MAX;
  }

  for (i = 0U; i < GDB_SW_BP_MAX; i++) {
    g_sw_bps[i].active = 0U;
  }
  for (i = 0U; i < g_num_hw_bps; i++) {
    g_hw_bps[i].active = 0U;
    write_dbgbcr (i, 0ULL);
    write_dbgbvr (i, 0ULL);
  }
  for (i = 0U; i < g_num_hw_wps; i++) {
    g_hw_wps[i].active = 0U;
    write_dbgwcr (i, 0ULL);
    write_dbgwvr (i, 0ULL);
  }
  write_mdscr_el1 (0ULL);
  if (g_gdb_enabled) {
    unlock_debug_os_lock ();
    uart_puts ("[A64CoreMonitor] EL2 GDB stub ready (BRPs=");
    uart_put_hex64 ((uint64_t)g_num_hw_bps);
    uart_puts (" WRPs=");
    uart_put_hex64 ((uint64_t)g_num_hw_wps);
    uart_puts (")\n");
  }
}

int
gdb_stub_is_enabled (void)
{
  return g_gdb_enabled;
}

void
gdb_enter (monitor_trap_frame_t *frame, uint32_t signal, int send_stop_reply)
{
  uint64_t t_enter;
  uint64_t t_exit;
  uint64_t cntvoff;

  if (!g_gdb_enabled || !dwc3_dev_is_ready ()) {
    return;
  }

  el2_spin_lock (&g_gdb_lock);
  if (g_gdb_in_stub) {
    el2_spin_unlock (&g_gdb_lock);
    return;
  }

  g_gdb_in_stub = 1;
  g_last_signal = signal;
  smp_halt_other_cpus ();

  /* Freeze virtual timer progression while halted so XNU watchdogs do not expire. */
  __asm__ volatile ("isb\n\tmrs %0, cntpct_el0" : "=r"(t_enter));
  dwc3_dev_set_irq_mask (1);

  if (send_stop_reply) {
    gdb_send_stop_reply (signal);
  }

  for (;;) {
    uint32_t pkt_len = gdb_recv_packet (g_rx_buf, GDB_PACKET_MAX);

    if (pkt_len == 0U) {
      gdb_send_packet ("");
      continue;
    }

    if (str_eq (g_rx_buf, "?")) {
      gdb_send_stop_reply (g_last_signal);
      continue;
    }

    if (str_eq (g_rx_buf, "QStartNoAckMode")) {
      if (g_no_ack_mode) {
        /* A fresh debugger reconnected after an abrupt disconnect: send '+' ACK first. */
        usb_cdc_gdb_putc ((uint8_t)'+');
        usb_cdc_gdb_flush ();
      }
      gdb_send_packet ("OK");
      g_no_ack_mode = 1;
      continue;
    }

    if (str_starts_with (g_rx_buf, "qSupported")) {
      gdb_send_packet ("PacketSize=1000;QStartNoAckMode+;qXfer:features:read+;vContSupported+;swbreak+;hwbreak+");
      continue;
    }

    if (str_eq (g_rx_buf, "qHostInfo")) {
      /* CPU_TYPE_ARM64 = 0x0100000C = 16777228 (decimal in qHostInfo). */
      gdb_send_packet ("cputype:16777228;cpusubtype:0;ostype:macosx;vendor:apple;endian:little;ptrsize:8;");
      continue;
    }

    if (str_eq (g_rx_buf, "qProcessInfo")) {
      gdb_send_packet ("pid:1;cputype:100000c;cpusubtype:0;endian:little;ptrsize:8;ostype:macosx;vendor:apple;");
      continue;
    }

    if (str_starts_with (g_rx_buf, "qXfer:features:read:target.xml:")) {
      gdb_handle_qxfer_target_xml (g_rx_buf + 31U);
      continue;
    }

    if (str_eq (g_rx_buf, "qC")) {
      gdb_send_packet ("QC1");
      continue;
    }

    if (str_eq (g_rx_buf, "qfThreadInfo")) {
      gdb_send_packet ("m1");
      continue;
    }

    if (str_eq (g_rx_buf, "qsThreadInfo")) {
      gdb_send_packet ("l");
      continue;
    }

    if (str_eq (g_rx_buf, "qAttached")) {
      gdb_send_packet ("1");
      continue;
    }

    if ((g_rx_buf[0] == 'H') && ((g_rx_buf[1] == 'g') || (g_rx_buf[1] == 'c'))) {
      gdb_send_packet ("OK");
      continue;
    }

    if (str_starts_with (g_rx_buf, "qRcmd,")) {
      gdb_handle_rcmd (g_rx_buf + 6U, frame);
      continue;
    }

    if (str_eq (g_rx_buf, "g")) {
      uint32_t pos = 0U;
      uint32_t r;

      for (r = 0U; r <= 32U; r++) {
        pos = append_hex_le (g_tx_buf, pos, sizeof (g_tx_buf), gdb_get_reg (frame, r), 8U);
      }
      pos = append_hex_le (g_tx_buf, pos, sizeof (g_tx_buf), gdb_get_reg (frame, 33U), 4U);
      gdb_send_packet (g_tx_buf);
      continue;
    }

    if (g_rx_buf[0] == 'G') {
      const char *p = g_rx_buf + 1U;
      uint32_t    r;
      int         ok = 1;

      for (r = 0U; r <= 32U; r++) {
        uint64_t val = 0ULL;
        if (!parse_hex_le (p, 8U, &val)) {
          ok = 0;
          break;
        }
        (void)gdb_set_reg (frame, r, val);
        p += 16U;
      }
      if (ok) {
        uint64_t cpsr = 0ULL;
        if (parse_hex_le (p, 4U, &cpsr)) {
          (void)gdb_set_reg (frame, 33U, cpsr);
        } else {
          ok = 0;
        }
      }
      gdb_send_packet (ok ? "OK" : "E01");
      continue;
    }

    if (g_rx_buf[0] == 'p') {
      const char *p     = g_rx_buf + 1U;
      uint64_t    regno = 0ULL;

      if (!parse_hex_u64 (&p, &regno) || (regno > 33ULL)) {
        gdb_send_packet ("E01");
        continue;
      }
      (void)append_hex_le (g_tx_buf, 0U, sizeof (g_tx_buf), gdb_get_reg (frame, (uint32_t)regno),
                           (regno == 33ULL) ? 4U : 8U);
      gdb_send_packet (g_tx_buf);
      continue;
    }

    if (g_rx_buf[0] == 'P') {
      const char *p     = g_rx_buf + 1U;
      uint64_t    regno = 0ULL;
      uint64_t    val   = 0ULL;
      uint32_t    nb;

      if (!parse_hex_u64 (&p, &regno) || (*p != '=') || (regno > 33ULL)) {
        gdb_send_packet ("E01");
        continue;
      }
      p++;
      nb = (regno == 33ULL) ? 4U : 8U;
      if (!parse_hex_le (p, nb, &val) || !gdb_set_reg (frame, (uint32_t)regno, val)) {
        gdb_send_packet ("E01");
        continue;
      }
      gdb_send_packet ("OK");
      continue;
    }

    if (g_rx_buf[0] == 'm') {
      gdb_handle_mem_read (g_rx_buf + 1U);
      continue;
    }

    if (g_rx_buf[0] == 'M') {
      gdb_handle_mem_write_hex (g_rx_buf + 1U);
      continue;
    }

    if (g_rx_buf[0] == 'X') {
      gdb_handle_mem_write_bin (g_rx_buf + 1U, pkt_len);
      continue;
    }

    if (g_rx_buf[0] == 'Z') {
      gdb_handle_bp_cmd (1, g_rx_buf + 1U);
      continue;
    }

    if (g_rx_buf[0] == 'z') {
      gdb_handle_bp_cmd (0, g_rx_buf + 1U);
      continue;
    }

    if (str_eq (g_rx_buf, "vCont?")) {
      gdb_send_packet ("vCont;c;C;s;S");
      continue;
    }

    if ((g_rx_buf[0] == 'c') || (g_rx_buf[0] == 'C') || str_starts_with (g_rx_buf, "vCont;c") ||
        str_starts_with (g_rx_buf, "vCont;C")) {
      g_watch_hit = 0;
      break;
    }

    if ((g_rx_buf[0] == 's') || (g_rx_buf[0] == 'S') || str_starts_with (g_rx_buf, "vCont;s") ||
        str_starts_with (g_rx_buf, "vCont;S")) {
      g_watch_hit = 0;
      gdb_enable_single_step (frame);
      break;
    }

    if ((g_rx_buf[0] == 'D') || (g_rx_buf[0] == 'k')) {
      gdb_remove_all_breakpoints ();
      gdb_disable_single_step (frame);
      g_watch_hit = 0;
      gdb_send_packet ("OK");
      g_no_ack_mode = 0;
      break;
    }

    /* Unsupported optional query: empty reply per GDB RSP specification. */
    gdb_send_packet ("");
  }

  /* Optionally advance CNTVOFF_EL2 by halted duration (disabled by default to keep CNTPCT==CNTVCT monotonic). */
  if (g_freeze_time) {
    __asm__ volatile ("isb\n\tmrs %0, cntpct_el0" : "=r"(t_exit));
    __asm__ volatile ("mrs %0, cntvoff_el2" : "=r"(cntvoff));
    cntvoff += (t_exit - t_enter);
    __asm__ volatile ("msr cntvoff_el2, %0\n\tisb" : : "r"(cntvoff));
  }

  smp_resume_other_cpus ();
  g_gdb_in_stub = 0;
  el2_spin_unlock (&g_gdb_lock);
  dwc3_dev_set_irq_mask (0);
  gic_sync_vfiq ();
  gic_sync_virq ();
}

static int
gdb_reinject_brk_to_el1 (monitor_trap_frame_t *frame)
{
  uint64_t vbar_el1;
  uint64_t sctlr_el1;
  uint64_t next_spsr;
  uint32_t mode;
  uint64_t vec_off;

  __asm__ volatile ("mrs %0, vbar_el1" : "=r"(vbar_el1));
  if (vbar_el1 == 0ULL) {
    return 0;
  }

  __asm__ volatile ("mrs %0, sctlr_el1" : "=r"(sctlr_el1));

  mode = (uint32_t)(frame->spsr & 0xFU);
  if (mode == 0U) {
    vec_off = 0x400ULL; /* Lower EL AArch64 sync */
  } else if (mode == 4U) {
    vec_off = 0x000ULL; /* Current EL SP0 sync */
  } else {
    vec_off = 0x200ULL; /* Current EL SPx sync */
  }

  __asm__ volatile ("msr elr_el1, %0" : : "r"(frame->elr));
  __asm__ volatile ("msr spsr_el1, %0" : : "r"(frame->spsr));
  __asm__ volatile ("msr esr_el1, %0" : : "r"(frame->esr));
  __asm__ volatile ("isb");

  next_spsr = (frame->spsr & ~(0xFULL | SPSR_BTYPE_MASK | SPSR_IL_BIT | SPSR_SS_BIT)) | 0x3C5ULL;
  /* ARMv8.1 FEAT_PAN: exception entry to EL1 forces PAN=1 when SCTLR_EL1.SPAN==0. */
  if ((sctlr_el1 & SCTLR_SPAN_BIT) == 0ULL) {
    next_spsr |= SPSR_PAN_BIT;
  }

  frame->elr  = vbar_el1 + vec_off;
  frame->spsr = next_spsr;
  return 1;
}

int
gdb_handle_debug_trap (monitor_trap_frame_t *frame, uint32_t ec)
{
  if (!g_gdb_enabled) {
    return 0;
  }

  if (ec == ESR_EC_STEP_LOWER) {
    gdb_disable_single_step (frame);
    g_watch_hit = 0;
    gdb_enter (frame, GDB_SIG_TRAP, 1);
    return 1;
  }

  if (ec == ESR_EC_BP_LOWER) {
    gdb_disable_single_step (frame);
    g_watch_hit = 0;
    gdb_enter (frame, GDB_SIG_TRAP, 1);
    return 1;
  }

  if (ec == ESR_EC_WP_LOWER) {
    gdb_disable_single_step (frame);
    g_watch_hit      = 1;
    g_watch_is_write = ((frame->esr & (1ULL << 6)) != 0ULL) ? 1 : 0;
    g_watch_addr     = frame->far;
    gdb_enter (frame, GDB_SIG_TRAP, 1);
    return 1;
  }

  if (ec == ESR_EC_BRK64) {
    uint32_t imm16 = (uint32_t)(frame->esr & 0xFFFFU);

    if ((imm16 == GDB_BRK_IMM16) || (gdb_find_sw_bp_by_va (frame->elr) >= 0) || g_catch_all_brk) {
      gdb_disable_single_step (frame);
      g_watch_hit = 0;
      gdb_enter (frame, GDB_SIG_TRAP, 1);
      return 1;
    }

    /* Transparently forward non-GDB BRK traps (XNU panics, PAC faults, user traps) to EL1. */
    if (gdb_reinject_brk_to_el1 (frame)) {
      return 1;
    }

    gdb_enter (frame, GDB_SIG_TRAP, 1);
    return 1;
  }

  return 0;
}

void
gdb_poll_host_break (monitor_trap_frame_t *frame)
{
  int ch;

  if (!g_gdb_enabled || g_gdb_in_stub || (monitor_current_cpu ()->cpu_idx != 0U)) {
    return;
  }

  while ((ch = usb_cdc_gdb_peek ()) >= 0) {
    if (ch == 0x03) {
      /* Ctrl-C async break: consume 0x03 and immediately emit SIGINT stop reply. */
      (void)usb_cdc_gdb_getc_nonblock ();
      gdb_disable_single_step (frame);
      g_watch_hit = 0;
      gdb_enter (frame, GDB_SIG_INT, 1);
      return;
    }
    if (ch == '$') {
      /* Initial RSP packet from host debugger: keep '$' in RX ring and enter RSP loop. */
      gdb_disable_single_step (frame);
      g_watch_hit = 0;
      gdb_enter (frame, GDB_SIG_INT, 0);
      return;
    }
    /* Discard stray ACK/NACK or whitespace bytes between host sessions. */
    (void)usb_cdc_gdb_getc_nonblock ();
  }
}
