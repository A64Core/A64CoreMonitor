/** @file
  Unified EL2 instruction emulator for EL0/EL1 undefined instructions forwarded via HVC #0x5FFF.

  Provides bit-exact emulation of post-ARMv8.2 architectural extensions (FEAT_SHA3,
  FEAT_SHA512, FEAT_SB, FEAT_DIT, FEAT_SSBS, FEAT_SPECRES) directly on live Q0..Q31
  SIMD registers so both EL0 userspace and EL1 kernel/kexts run transparently on
  ARMv8.2 CPUs without modifying userspace binaries.

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#include "monitor.h"

static uint32_t g_emu_sha3_logs      = 0U;
static uint32_t g_emu_sha512_logs    = 0U;
uint32_t        g_emu_misc_logs      = 0U;
static uint32_t g_emu_unhandled_logs = 0U;

static int
el1_va_to_pa (uint64_t va, uint64_t *pa_out, uint64_t *par_out)
{
  uint64_t par;

  __asm__ volatile ("at s1e1r, %1\n\tisb\n\tmrs %0, par_el1" : "=r"(par) : "r"(va) : "memory");
  if ((par & 1ULL) != 0ULL) {
    return 0;
  }

  *pa_out = (par & 0x0000FFFFFFFFF000ULL) | (va & 0xFFFULL);
  if (par_out != 0) {
    *par_out = par;
  }
  return 1;
}

static inline void
el2_clean_inv_pa (uint64_t pa)
{
  uint64_t line = pa & ~63ULL;

  /* Fallback PoC maintenance when EL2 accesses EL1 Normal-WB memory via Device identity map. */
  __asm__ volatile ("dc civac, %0\n\tdsb sy" : : "r"(line) : "memory");
}

static int
el1_read_u64 (uint64_t va, uint64_t *val_out)
{
  uint64_t pa;
  uint64_t par;
  uint64_t wb_va;

  if (!el1_va_to_pa (va, &pa, &par)) {
    return 0;
  }

  wb_va = el2_mmu_wb_alias_va (pa, par);
  if (wb_va != 0ULL) {
    *val_out = *(const volatile uint64_t *)(uintptr_t)wb_va;
    return 1;
  }

  el2_clean_inv_pa (pa);
  *val_out = *(const volatile uint64_t *)(uintptr_t)pa;
  return 1;
}

static int
el1_write_u64 (uint64_t va, uint64_t val)
{
  uint64_t pa;
  uint64_t par;
  uint64_t wb_va;

  if (!el1_va_to_pa (va, &pa, &par)) {
    return 0;
  }

  wb_va = el2_mmu_wb_alias_va (pa, par);
  if (wb_va != 0ULL) {
    *(volatile uint64_t *)(uintptr_t)wb_va = val;
    return 1;
  }

  el2_clean_inv_pa (pa);
  *(volatile uint64_t *)(uintptr_t)pa = val;
  __asm__ volatile ("dsb sy" : : : "memory");
  el2_clean_inv_pa (pa);
  return 1;
}

static inline uint64_t
ror64 (uint64_t x, uint32_t n)
{
  return (n == 0U) ? x : ((x >> n) | (x << (64U - n)));
}

static inline uint64_t
rol64 (uint64_t x, uint32_t n)
{
  return (n == 0U) ? x : ((x << n) | (x >> (64U - n)));
}

static inline uint64_t
sha512_msigma0 (uint64_t x)
{
  return ror64 (x, 28U) ^ ror64 (x, 34U) ^ ror64 (x, 39U);
}

static inline uint64_t
sha512_msigma1 (uint64_t x)
{
  return ror64 (x, 14U) ^ ror64 (x, 18U) ^ ror64 (x, 41U);
}

static inline uint64_t
sha512_lsigma0 (uint64_t x)
{
  return ror64 (x, 1U) ^ ror64 (x, 8U) ^ (x >> 7);
}

static inline uint64_t
sha512_lsigma1 (uint64_t x)
{
  return ror64 (x, 19U) ^ ror64 (x, 61U) ^ (x >> 6);
}

static inline uint64_t
sha512_ch (uint64_t x, uint64_t y, uint64_t z)
{
  return (x & y) ^ (~x & z);
}

static inline uint64_t
sha512_maj (uint64_t x, uint64_t y, uint64_t z)
{
  return (x & y) ^ (x & z) ^ (y & z);
}

void
insn_emu_init (void)
{
  g_emu_sha3_logs      = 0U;
  g_emu_sha512_logs    = 0U;
  g_emu_misc_logs      = 0U;
  g_emu_unhandled_logs = 0U;
}

static int
emulate_instruction (uint64_t state_va, uint32_t insn)
{
  uint64_t vd[2];
  uint64_t vn[2];
  uint64_t vm[2];
  uint64_t va[2];
  uint32_t rd = insn & 0x1FU;
  uint32_t rn = (insn >> 5) & 0x1FU;
  uint32_t rm = (insn >> 16) & 0x1FU;

  /* FEAT_SHA3: EOR3 Vd.16B, Vn.16B, Vm.16B, Va.16B (0xCE000000 / 0xFFE08000) */
  if ((insn & 0xFFE08000U) == 0xCE000000U) {
    uint32_t ra = (insn >> 10) & 0x1FU;

    simd_read_q (rn, vn);
    simd_read_q (rm, vm);
    simd_read_q (ra, va);
    vd[0] = vn[0] ^ vm[0] ^ va[0];
    vd[1] = vn[1] ^ vm[1] ^ va[1];
    simd_write_q (rd, vd);
    if (g_emu_sha3_logs < 4U) {
      g_emu_sha3_logs++;
      uart_puts ("[A64CoreMonitor] emu FEAT_SHA3 insn=");
      uart_put_hex64 ((uint64_t)insn);
      uart_puts ("\n");
    }

    return 1;
  }

  /* FEAT_SHA3: BCAX Vd.16B, Vn.16B, Vm.16B, Va.16B (0xCE200000 / 0xFFE08000) */
  if ((insn & 0xFFE08000U) == 0xCE200000U) {
    uint32_t ra = (insn >> 10) & 0x1FU;

    simd_read_q (rn, vn);
    simd_read_q (rm, vm);
    simd_read_q (ra, va);
    vd[0] = vn[0] ^ (vm[0] & ~va[0]);
    vd[1] = vn[1] ^ (vm[1] & ~va[1]);
    simd_write_q (rd, vd);
    if (g_emu_sha3_logs < 4U) {
      g_emu_sha3_logs++;
      uart_puts ("[A64CoreMonitor] emu FEAT_SHA3 insn=");
      uart_put_hex64 ((uint64_t)insn);
      uart_puts ("\n");
    }

    return 1;
  }

  /* FEAT_SHA3: RAX1 Vd.2D, Vn.2D, Vm.2D (0xCE608C00 / 0xFFE0FC00) */
  if ((insn & 0xFFE0FC00U) == 0xCE608C00U) {
    simd_read_q (rn, vn);
    simd_read_q (rm, vm);
    vd[0] = vn[0] ^ rol64 (vm[0], 1U);
    vd[1] = vn[1] ^ rol64 (vm[1], 1U);
    simd_write_q (rd, vd);
    if (g_emu_sha3_logs < 4U) {
      g_emu_sha3_logs++;
      uart_puts ("[A64CoreMonitor] emu FEAT_SHA3 insn=");
      uart_put_hex64 ((uint64_t)insn);
      uart_puts ("\n");
    }

    return 1;
  }

  /* FEAT_SHA3: XAR Vd.2D, Vn.2D, Vm.2D, #imm6 (0xCE800000 / 0xFFE00000) */
  if ((insn & 0xFFE00000U) == 0xCE800000U) {
    uint32_t imm6 = (insn >> 10) & 0x3FU;

    simd_read_q (rn, vn);
    simd_read_q (rm, vm);
    vd[0] = ror64 (vn[0] ^ vm[0], imm6);
    vd[1] = ror64 (vn[1] ^ vm[1], imm6);
    simd_write_q (rd, vd);
    if (g_emu_sha3_logs < 4U) {
      g_emu_sha3_logs++;
      uart_puts ("[A64CoreMonitor] emu FEAT_SHA3 insn=");
      uart_put_hex64 ((uint64_t)insn);
      uart_puts ("\n");
    }

    return 1;
  }

  /* FEAT_SHA512: SHA512H Qd, Qn, Vm.2D (0xCE608000 / 0xFFE0FC00) */
  if ((insn & 0xFFE0FC00U) == 0xCE608000U) {
    uint64_t res[2];

    simd_read_q (rd, vd);
    simd_read_q (rn, vn);
    simd_read_q (rm, vm);
    res[1] = vd[1] + sha512_msigma1 (vm[1]) + sha512_ch (vm[1], vn[0], vn[1]);
    res[0] = vd[0] + sha512_msigma1 (res[1] + vm[0]) + sha512_ch (res[1] + vm[0], vm[1], vn[0]);
    simd_write_q (rd, res);
    if (g_emu_sha512_logs < 4U) {
      g_emu_sha512_logs++;
      uart_puts ("[A64CoreMonitor] emu FEAT_SHA512 insn=");
      uart_put_hex64 ((uint64_t)insn);
      uart_puts ("\n");
    }

    return 1;
  }

  /* FEAT_SHA512: SHA512H2 Qd, Qn, Vm.2D (0xCE608400 / 0xFFE0FC00) */
  if ((insn & 0xFFE0FC00U) == 0xCE608400U) {
    uint64_t res[2];

    simd_read_q (rd, vd);
    simd_read_q (rn, vn);
    simd_read_q (rm, vm);
    res[1] = vd[1] + sha512_msigma0 (vm[0]) + sha512_maj (vn[0], vm[1], vm[0]);
    res[0] = vd[0] + sha512_msigma0 (res[1]) + sha512_maj (res[1], vm[0], vm[1]);
    simd_write_q (rd, res);
    if (g_emu_sha512_logs < 4U) {
      g_emu_sha512_logs++;
      uart_puts ("[A64CoreMonitor] emu FEAT_SHA512 insn=");
      uart_put_hex64 ((uint64_t)insn);
      uart_puts ("\n");
    }

    return 1;
  }

  /* FEAT_SHA512: SHA512SU0 Vd.2D, Vn.2D (0xCEC08000 / 0xFFFFFC00) */
  if ((insn & 0xFFFFFC00U) == 0xCEC08000U) {
    uint64_t res[2];

    simd_read_q (rd, vd);
    simd_read_q (rn, vn);
    res[0] = vd[0] + sha512_lsigma0 (vd[1]);
    res[1] = vd[1] + sha512_lsigma0 (vn[0]);
    simd_write_q (rd, res);
    if (g_emu_sha512_logs < 4U) {
      g_emu_sha512_logs++;
      uart_puts ("[A64CoreMonitor] emu FEAT_SHA512 insn=");
      uart_put_hex64 ((uint64_t)insn);
      uart_puts ("\n");
    }

    return 1;
  }

  /* FEAT_SHA512: SHA512SU1 Vd.2D, Vn.2D, Vm.2D (0xCE608800 / 0xFFE0FC00) */
  if ((insn & 0xFFE0FC00U) == 0xCE608800U) {
    uint64_t res[2];

    simd_read_q (rd, vd);
    simd_read_q (rn, vn);
    simd_read_q (rm, vm);
    res[0] = vd[0] + sha512_lsigma1 (vn[0]) + vm[0];
    res[1] = vd[1] + sha512_lsigma1 (vn[1]) + vm[1];
    simd_write_q (rd, res);
    if (g_emu_sha512_logs < 4U) {
      g_emu_sha512_logs++;
      uart_puts ("[A64CoreMonitor] emu FEAT_SHA512 insn=");
      uart_put_hex64 ((uint64_t)insn);
      uart_puts ("\n");
    }

    return 1;
  }

  /* Barrier & PSTATE hint-like instructions missing on ARMv8.2 (SB, CFP/DVP/CPP, MSR DIT/SSBS/TCO). */
  if ((insn == 0xD50330FFU) || ((insn & 0xFFFFFF80U) == 0xD50B7380U) || ((insn & 0xFFFFF0FFU) == 0xD503405FU) ||
      ((insn & 0xFFFFFFE0U) == 0xD51B42A0U) || ((insn & 0xFFFFF0FFU) == 0xD503403FU) ||
      ((insn & 0xFFFFFFE0U) == 0xD51B42C0U) || ((insn & 0xFFFFF0FFU) == 0xD503409FU)) {
    __asm__ volatile ("isb");
    if (__atomic_fetch_add (&g_emu_misc_logs, 1U, __ATOMIC_RELAXED) < 4U) {
      uart_puts ("[A64CoreMonitor] emu barrier/pstate insn=");
      uart_put_hex64 ((uint64_t)insn);
      uart_puts ("\n");
    }

    return 1;
  }

  /* Fast-path EL0/EL1 MRS Xt, CNTVCT_ALIAS (S3_4_C15_C10_6) / CNTPCT_ALIAS (S3_4_C15_C10_5). */
  if ((insn & 0xFFFFFFE0U) == 0xD53CFAC0U) {
    uint64_t val;

    __asm__ volatile ("mrs %0, cntvct_el0" : "=r"(val));
    if (rd < 31U) {
      if ((state_va == 0ULL) || !el1_write_u64 (state_va + 8ULL + ((uint64_t)rd * 8ULL), val)) {
        return 0;
      }
    }

    return 1;
  }
  if ((insn & 0xFFFFFFE0U) == 0xD53CFAA0U) {
    uint64_t val;

    __asm__ volatile ("mrs %0, cntpct_el0" : "=r"(val));
    if (rd < 31U) {
      if ((state_va == 0ULL) || !el1_write_u64 (state_va + 8ULL + ((uint64_t)rd * 8ULL), val)) {
        return 0;
      }
    }

    return 1;
  }

  /* EL0/EL1 Apple IMPDEF system register access: MRS/MSR Xt, S3_op1_C15_CRm_op2. */
  if ((insn & 0xFFD8F000U) == 0xD518F000U) {
    uint32_t is_read = (insn >> 21) & 1U;
    uint32_t op1     = (insn >> 16) & 7U;
    uint32_t crm     = (insn >> 8) & 0xFU;
    uint32_t op2     = (insn >> 5) & 7U;
    uint32_t id      = (3U << 16) | (op1 << 12) | (15U << 8) | (crm << 4) | op2;
    uint64_t val     = 0ULL;
    uint64_t pc      = 0ULL;

    if (state_va != 0ULL) {
      if ((is_read == 0U) && (rd < 31U)) {
        if (!el1_read_u64 (state_va + 8ULL + ((uint64_t)rd * 8ULL), &val)) {
          return 0;
        }
      }
    }

    if (!sysreg_emulate_access (is_read, id, &val, pc)) {
      return 0;
    }

    if ((is_read != 0U) && (rd < 31U)) {
      if ((state_va == 0ULL) || !el1_write_u64 (state_va + 8ULL + ((uint64_t)rd * 8ULL), val)) {
        return 0;
      }
    }

    return 1;
  }

  /* MRS Xt, DIT (0xD53B42A0 / 0xFFFFFFE0) or MRS Xt, SSBS (0xD53B42C0 / 0xFFFFFFE0) -> 0. */
  if (((insn & 0xFFFFFFE0U) == 0xD53B42A0U) || ((insn & 0xFFFFFFE0U) == 0xD53B42C0U)) {
    if ((rd < 31U) && (state_va != 0ULL)) {
      /* arm_saved_state64_t: x[0..28] at +8..+232, fp at +240, lr at +248. */
      if (!el1_write_u64 (state_va + 8ULL + ((uint64_t)rd * 8ULL), 0ULL)) {
        return 0;
      }
    }

    if (__atomic_fetch_add (&g_emu_misc_logs, 1U, __ATOMIC_RELAXED) < 4U) {
      uart_puts ("[A64CoreMonitor] emu MRS DIT/SSBS insn=");
      uart_put_hex64 ((uint64_t)insn);
      uart_puts ("\n");
    }

    return 1;
  }

  return 0;
}

int
insn_emu_handle_hvc (monitor_trap_frame_t *frame, uint32_t imm16)
{
  uint64_t state_va;
  uint32_t insn;

  if (imm16 != AC_MONITOR_HVC_EMU_UNDEF) {
    return 0;
  }

  state_va = frame->x[0];
  insn     = (uint32_t)(frame->x[1] & 0xFFFFFFFFULL);
  if (emulate_instruction (state_va, insn)) {
    frame->x[0] = 1ULL;
    return 1;
  }

  if (g_emu_unhandled_logs < 16U) {
    uint64_t pc   = 0ULL;
    uint64_t cpsr = 0ULL;

    g_emu_unhandled_logs++;
    if (state_va != 0ULL) {
      (void)el1_read_u64 (state_va + 264ULL, &pc);
      (void)el1_read_u64 (state_va + 272ULL, &cpsr);
    }

    uart_puts ("[A64CoreMonitor] undef UNHANDLED insn=");
    uart_put_hex64 ((uint64_t)insn);
    uart_puts (" pc=");
    uart_put_hex64 (pc);
    uart_puts (" cpsr=");
    uart_put_hex64 (cpsr);
    uart_puts ("\n");
  }

  /* Restore XNU handle_uncategorized fallback expectations (w8 = instr, w9 = instr & ~1). */
  frame->x[0] = 0ULL;
  frame->x[8] = (uint64_t)insn;
  frame->x[9] = (uint64_t)(insn & 0xFFFFFFFEU);
  return 1;
}
