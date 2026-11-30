/* Copyright (c) 2026, A64Core Contributors. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

.macro SAVE_FRAME
  sub sp, sp, #288
  stp x0,  x1,  [sp, #0]
  stp x2,  x3,  [sp, #16]
  stp x4,  x5,  [sp, #32]
  stp x6,  x7,  [sp, #48]
  stp x8,  x9,  [sp, #64]
  stp x10, x11, [sp, #80]
  stp x12, x13, [sp, #96]
  stp x14, x15, [sp, #112]
  stp x16, x17, [sp, #128]
  stp x18, x19, [sp, #144]
  stp x20, x21, [sp, #160]
  stp x22, x23, [sp, #176]
  stp x24, x25, [sp, #192]
  stp x26, x27, [sp, #208]
  stp x28, x29, [sp, #224]
  mrs x9,  elr_el2
  stp x30, x9,  [sp, #240]
  mrs x10, spsr_el2
  mrs x11, esr_el2
  stp x10, x11, [sp, #256]
  mrs x12, far_el2
  str x12, [sp, #272]
.endm

.macro RESTORE_FRAME
  ldp x30, x9,  [sp, #240]
  msr elr_el2, x9
  ldr x10, [sp, #256]
  msr spsr_el2, x10
  ldp x0,  x1,  [sp, #0]
  ldp x2,  x3,  [sp, #16]
  ldp x4,  x5,  [sp, #32]
  ldp x6,  x7,  [sp, #48]
  ldp x8,  x9,  [sp, #64]
  ldp x10, x11, [sp, #80]
  ldp x12, x13, [sp, #96]
  ldp x14, x15, [sp, #112]
  ldp x16, x17, [sp, #128]
  ldp x18, x19, [sp, #144]
  ldp x20, x21, [sp, #160]
  ldp x22, x23, [sp, #176]
  ldp x24, x25, [sp, #192]
  ldp x26, x27, [sp, #208]
  ldp x28, x29, [sp, #224]
  add sp, sp, #288
.endm

.macro UNHANDLED_SLOT id
  .balign 0x80
  SAVE_FRAME
  mov x0, #\id
  mov x1, sp
  bl  monitor_handle_unhandled
  wfe
  b   .
.endm

.section .text, "ax"
.balign 0x800
.global el2_vectors
el2_vectors:
  /* Current EL with SP0 (0x000..0x180) */
  UNHANDLED_SLOT 0
  UNHANDLED_SLOT 1
  UNHANDLED_SLOT 2
  UNHANDLED_SLOT 3

  /* Current EL with SPx (0x200..0x380) */
  .balign 0x80
  b   el2_sync_spx_handler
  UNHANDLED_SLOT 5
  UNHANDLED_SLOT 6
  UNHANDLED_SLOT 7

  /* Lower EL using AArch64 (0x400..0x580) */
  .balign 0x80
  b   el2_sync_lower_handler

  .balign 0x80
  b   el2_irq_lower_handler

  UNHANDLED_SLOT 10
  UNHANDLED_SLOT 11

  /* Lower EL using AArch32 (0x600..0x780) */
  UNHANDLED_SLOT 12
  UNHANDLED_SLOT 13
  UNHANDLED_SLOT 14
  UNHANDLED_SLOT 15
  .balign 0x80
.global el2_vectors_end
el2_vectors_end:

el2_sync_spx_handler:
  sub  sp, sp, #16
  stp  x9, x10, [sp, #0]
  mrs  x9, tpidr_el2
  cbz  x9, 1f
  ldr  x10, [x9, #0x38]
  cbz  x10, 1f
  str  xzr, [x9, #0x38]
  msr  elr_el2, x10
  ldp  x9, x10, [sp, #0]
  add  sp, sp, #16
  eret
1:
  ldp  x9, x10, [sp, #0]
  add  sp, sp, #16
  SAVE_FRAME
  mov  x0, #4
  mov  x1, sp
  bl   monitor_handle_unhandled
  wfe
  b    .

el2_sync_lower_handler:
  sub  sp, sp, #32
  stp  x0, x1, [sp, #0]
  stp  x2, x3, [sp, #16]

  /* Zero-frame assembly fast paths for the hottest Apple system registers
   * (CNTVCT_ALIAS, CNTPCT_ALIAS, PMC0/1, SPRR, GL1 banked regs) and GENTER/GEXIT.
   * Only bail to .Lslow_sync when a pending Virtual FIQ actually needs deassertion
   * (cntv_ctl_el0 no longer asserted) or when an IRQ/boot log requires C handling.
   */
  mrs  x0, esr_el2
  bic  w1, w0, #0x3E0
  movz w2, #0x3C15
  movk w2, #0x623D, lsl #16 /* EC=0x18, IL=1, MRS S3_4_C15_C10_6 (CNTVCT_ALIAS) */
  cmp  w1, w2
  b.eq .Lfast_cntvct
  movk w2, #0x623B, lsl #16 /* EC=0x18, IL=1, MRS S3_4_C15_C10_5 (CNTPCT_ALIAS) */
  cmp  w1, w2
  b.eq .Lfast_cntpct

  /* Fast-path all Apple PMC0..PMC9 (S3_2_C15_C0..C15_0): MRS -> 0, MSR -> ignore. */
  bic  w3, w1, #0x1F
  movz w2, #0xBC00
  movk w2, #0x6230, lsl #16
  cmp  w3, w2
  b.eq .Lfast_pmc_rw

  /* Fast-path hot S3_6_C15_* (SPRR / GXF banked registers).
   * Check EC=0x18, IL=1, Op0=3, Op1=6, CRn=15 -> ((w1 >> 10) & ~0x380) == 0x00188C6F.
   */
  lsr  w3, w1, #10
  bic  w3, w3, #0x380
  movz w2, #0x8C6F
  movk w2, #0x0018, lsl #16
  cmp  w3, w2
  b.eq .Lcheck_gxf_sysreg

  /* Fast-path hot context-switch and FIQ Apple IMPDEF sysregs (shared g_fast_sysregs[]). */
  lsr  w3, w1, #26
  cmp  w3, #0x18
  b.eq .Lcheck_hot_sysreg

  /* Fast-path HVC64 GENTER (#0x4700..#0x471F), GEXIT (#0x47FF), and EMU_UNDEF (#0x5FFF). */
  bic  w1, w0, #0x1F
  movz w2, #0x4700
  movk w2, #0x5A00, lsl #16
  cmp  w1, w2
  b.eq .Lfast_genter
  movz w2, #0x47FF
  movk w2, #0x5A00, lsl #16
  cmp  w0, w2
  b.eq .Lfast_gexit
  movz w2, #0x5FFF
  movk w2, #0x5A00, lsl #16
  cmp  w0, w2
  b.eq .Lfast_emu_hvc
  b    .Lslow_sync

.Lfast_cntpct:
  mrs  x2, tpidr_el2
  ldr  w2, [x2, #0x44]
  cbz  w2, 1f
  mrs  x2, cntv_ctl_el0
  and  w2, w2, #7
  cmp  w2, #5
  b.ne .Lslow_sync
1:
  mrs  x1, cntpct_el0
  b    .Lfast_mrs_commit

.Lfast_cntvct:
  mrs  x2, tpidr_el2
  ldr  w2, [x2, #0x44]
  cbz  w2, 1f
  mrs  x2, cntv_ctl_el0
  and  w2, w2, #7
  cmp  w2, #5
  b.ne .Lslow_sync
1:
  mrs  x1, cntvct_el0
  b    .Lfast_mrs_commit

.Lfast_pmc_rw:
  mrs  x2, tpidr_el2
  ldr  w3, [x2, #0x44]
  cbz  w3, 1f
  mrs  x3, cntv_ctl_el0
  and  w3, w3, #7
  cmp  w3, #5
  b.ne .Lslow_sync
1:
  tbz  w0, #0, .Lfast_msr_advance
  mov  x1, #0
  b    .Lfast_mrs_commit

.Lcheck_gxf_sysreg:
  bic  w3, w1, #1
  movz w2, #0xBC02
  movk w2, #0x623D, lsl #16 /* S3_6_C15_C1_6: SPRR_PERM_EL1 (+24) */
  cmp  w3, w2
  b.eq .Lfast_sprr_perm
  movk w2, #0x623B, lsl #16 /* S3_6_C15_C1_5: SPRR_UPERM_EL0 (+16) */
  cmp  w3, w2
  b.eq .Lfast_sprr_uperm
  movk w2, #0x6231, lsl #16 /* S3_6_C15_C1_0: SPRR_CONFIG_EL1 (+8) */
  cmp  w3, w2
  b.eq .Lfast_sprr_config
  movk w2, #0x6235, lsl #16 /* S3_6_C15_C1_2: GXF_CONFIG_EL1 (+48) */
  cmp  w3, w2
  b.eq .Lfast_gxf_config
  movz w2, #0xBC06
  movk w2, #0x6231, lsl #16 /* S3_6_C15_C3_0: SPRR_UMPRR_EL1 (+32) */
  cmp  w3, w2
  b.eq .Lfast_sprr_umprr
  movk w2, #0x6233, lsl #16 /* S3_6_C15_C3_1: SPRR_PMPRR_EL1 (+40) */
  cmp  w3, w2
  b.eq .Lfast_sprr_pmprr
  movz w2, #0xBC11
  movk w2, #0x6231, lsl #16 /* MRS S3_6_C15_C8_0: GXF_STATUS_EL1 (+0) */
  cmp  w1, w2
  b.eq .Lfast_gxf_status
  /* S3_6_C15_C10_1..7 (TPIDR_GL1..FAR_GL1) sit contiguously at offset 64 + op2 * 8. */
  and  w3, w1, #0x1E
  cmp  w3, #0x14
  b.ne .Lslow_sync
  ubfx x2, x1, #17, #3
  cbz  x2, .Lslow_sync
  add  x2, x2, #8
  lsl  x2, x2, #3
  b    .Lfast_gxf_rw

.Lfast_sprr_config:
  mov  x2, #8
  b    .Lfast_gxf_rw

.Lfast_sprr_perm:
  mov  x2, #24
  b    .Lfast_gxf_rw

.Lfast_sprr_uperm:
  mov  x2, #16
  b    .Lfast_gxf_rw

.Lfast_sprr_umprr:
  mov  x2, #32
  b    .Lfast_gxf_rw

.Lfast_sprr_pmprr:
  mov  x2, #40
  b    .Lfast_gxf_rw

.Lfast_gxf_config:
  mov  x2, #48
  b    .Lfast_gxf_rw

.Lcheck_hot_sysreg:
  bic  w3, w1, #1
  movz w2, #0x3C02
  movk w2, #0x6239, lsl #16 /* S3_4_C15_C1_4: AMX_CONFIG_EL1 (slot 0) */
  cmp  w3, w2
  b.eq .Lfast_slot_0
  movk w2, #0x6237, lsl #16 /* S3_4_C15_C1_3: AMX_STATE_EL12 (slot 1) */
  cmp  w3, w2
  b.eq .Lfast_slot_1
  movk w2, #0x6231, lsl #16 /* S3_4_C15_C1_0: KERNKEYLO_EL1 (slot 2) */
  cmp  w3, w2
  b.eq .Lfast_slot_2
  movk w2, #0x6233, lsl #16 /* S3_4_C15_C1_1: KERNKEYHI_EL1 (slot 3) */
  cmp  w3, w2
  b.eq .Lfast_slot_3
  movz w2, #0x7C14
  movk w2, #0x6233, lsl #16 /* S3_5_C15_C10_1: HIST_TRIG (slot 4) */
  cmp  w3, w2
  b.eq .Lfast_slot_4
  movz w2, #0x7C00
  movk w2, #0x6230, lsl #16 /* S3_1_C15_C0_0: PMCR0_EL1 (slot 5) */
  cmp  w3, w2
  b.eq .Lfast_slot_5
  movz w2, #0x3C00
  movk w2, #0x6239, lsl #16 /* S3_4_C15_C0_4: APCTL_EL1 (slot 6) */
  cmp  w3, w2
  b.eq .Lfast_slot_6
  movz w2, #0x7C0A
  movk w2, #0x6231, lsl #16 /* S3_5_C15_C5_0: CYC_OVRD_EL1 (+0xE8) */
  cmp  w3, w2
  b.eq .Lfast_cyc_ovrd
  movz w2, #0x7C03
  movk w2, #0x6233, lsl #16 /* MRS S3_5_C15_C1_1: IPI_SR_EL1 */
  cmp  w1, w2
  b.eq .Lfast_ipi_sr_read
  b    .Lslow_sync

.Lfast_slot_0:
  mov  x2, #0
  b    .Lfast_sysreg_slot
.Lfast_slot_1:
  mov  x2, #8
  b    .Lfast_sysreg_slot
.Lfast_slot_2:
  mov  x2, #16
  b    .Lfast_sysreg_slot
.Lfast_slot_3:
  mov  x2, #24
  b    .Lfast_sysreg_slot
.Lfast_slot_4:
  mov  x2, #32
  b    .Lfast_sysreg_slot
.Lfast_slot_5:
  mov  x2, #40
  b    .Lfast_sysreg_slot
.Lfast_slot_6:
  mov  x2, #48
  b    .Lfast_sysreg_slot
.Lfast_cyc_ovrd:
  mov  x2, #0xE8

.Lfast_sysreg_slot:
  mrs  x1, tpidr_el2
  ldr  w3, [x1, #0x44]
  cbz  w3, 1f
  mrs  x3, cntv_ctl_el0
  and  w3, w3, #7
  cmp  w3, #5
  b.ne .Lslow_sync
1:
  add  x3, x1, x2
  tbz  w0, #0, .Lfast_gxf_msr
  ldr  x1, [x3]
  b    .Lfast_mrs_commit

.Lfast_ipi_sr_read:
  mrs  x2, tpidr_el2
  ldr  w3, [x2, #0x44]
  cbz  w3, 1f
  mrs  x3, cntv_ctl_el0
  and  w3, w3, #7
  cmp  w3, #5
  b.ne .Lslow_sync
1:
  add  x3, x2, #0x48
  ldar w1, [x3]
  cmp  w1, #0
  cset x1, ne
  b    .Lfast_mrs_commit

.Lfast_gxf_status:
  mrs  x2, tpidr_el2
  ldr  w3, [x2, #0x44]
  cbz  w3, 1f
  mrs  x3, cntv_ctl_el0
  and  w3, w3, #7
  cmp  w3, #5
  b.ne .Lslow_sync
1:
  ldr  x3, [x2, #0xE0]
  cbz  x3, .Lslow_sync
  ldr  x1, [x3, #0]
  and  x1, x1, #1
  b    .Lfast_mrs_commit

.Lfast_gxf_rw:
  mrs  x1, tpidr_el2
  ldr  w3, [x1, #0x44]
  cbz  w3, 1f
  mrs  x3, cntv_ctl_el0
  and  w3, w3, #7
  cmp  w3, #5
  b.ne .Lslow_sync
1:
  ldr  x3, [x1, #0xE0]
  cbz  x3, .Lslow_sync
  add  x3, x3, x2
  tbz  w0, #0, .Lfast_gxf_msr
  ldr  x1, [x3]
  b    .Lfast_mrs_commit

.Lfast_gxf_msr:
  ubfx x1, x0, #5, #5
  cmp  x1, #31
  b.eq .Lfast_msr_zero
  cmp  x1, #4
  b.hs .Lfast_rd_hi_reg
  ldr  x1, [sp, x1, lsl #3]
  b    .Lfast_msr_store

.Lfast_msr_zero:
  mov  x1, #0
  b    .Lfast_msr_store

.Lfast_rd_hi_reg:
  sub  x1, x1, #4
  adr  x2, .Lfast_rd_x4
  add  x2, x2, x1, lsl #3
  br   x2

.balign 4
.Lfast_rd_x4:
  mov  x1, x4
  b    .Lfast_msr_store
  mov  x1, x5
  b    .Lfast_msr_store
  mov  x1, x6
  b    .Lfast_msr_store
  mov  x1, x7
  b    .Lfast_msr_store
  mov  x1, x8
  b    .Lfast_msr_store
  mov  x1, x9
  b    .Lfast_msr_store
  mov  x1, x10
  b    .Lfast_msr_store
  mov  x1, x11
  b    .Lfast_msr_store
  mov  x1, x12
  b    .Lfast_msr_store
  mov  x1, x13
  b    .Lfast_msr_store
  mov  x1, x14
  b    .Lfast_msr_store
  mov  x1, x15
  b    .Lfast_msr_store
  mov  x1, x16
  b    .Lfast_msr_store
  mov  x1, x17
  b    .Lfast_msr_store
  mov  x1, x18
  b    .Lfast_msr_store
  mov  x1, x19
  b    .Lfast_msr_store
  mov  x1, x20
  b    .Lfast_msr_store
  mov  x1, x21
  b    .Lfast_msr_store
  mov  x1, x22
  b    .Lfast_msr_store
  mov  x1, x23
  b    .Lfast_msr_store
  mov  x1, x24
  b    .Lfast_msr_store
  mov  x1, x25
  b    .Lfast_msr_store
  mov  x1, x26
  b    .Lfast_msr_store
  mov  x1, x27
  b    .Lfast_msr_store
  mov  x1, x28
  b    .Lfast_msr_store
  mov  x1, x29
  b    .Lfast_msr_store
  mov  x1, x30
  b    .Lfast_msr_store

.Lfast_msr_store:
  str  x1, [x3]
.Lfast_msr_advance:
  mrs  x2, elr_el2
  add  x2, x2, #4
  msr  elr_el2, x2
  mrs  x2, tpidr_el2
  ldr  x3, [x2, #0x50]
  add  x3, x3, #1
  str  x3, [x2, #0x50]
  b    .Lfast_done

.Lfast_genter:
  adrp x2, g_gxf_enter_logs
  ldr  w2, [x2, :lo12:g_gxf_enter_logs]
  cmp  w2, #6
  b.lo .Lslow_sync
  mrs  x2, tpidr_el2
  ldp  w1, w3, [x2, #0x44]
  orr  w1, w1, w3
  cbnz w1, .Lslow_sync
  adrp x1, g_vaic_irq_pending
  ldr  w1, [x1, :lo12:g_vaic_irq_pending]
  cbnz w1, .Lslow_sync
  ldr  x3, [x2, #0xE0]
  cbz  x3, .Lslow_sync

  mrs  x1, elr_el2
  str  x1, [x3, #112] /* cpu->elr_gl1 */
  mrs  x1, spsr_el2
  str  x1, [x3, #88]  /* cpu->spsr_gl1 */
  and  x2, x0, #0x1F
  str  x2, [x3, #104] /* cpu->esr_gl1 = imm5 */
  ldr  x2, [x3, #0]   /* old in_gl1 */
  and  x0, x2, #1
  str  x0, [x3, #96]  /* cpu->aspsr_gl1 */
  cbnz x2, 1f
  mrs  x0, sp_el1
  str  x0, [x3, #128] /* cpu->sp_el1_saved */
  ldr  x0, [x3, #136] /* cpu->sp_gl1_saved */
  msr  sp_el1, x0
1:
  mov  x0, #1
  str  x0, [x3, #0]   /* cpu->in_gl1 = 1 */
  movz w2, #0x3DF
  bic  x1, x1, x2
  movz w2, #0x3C5
  orr  x1, x1, x2
  msr  spsr_el2, x1
  ldr  x1, [x3, #56]  /* cpu->gxf_enter_el1 */
  msr  elr_el2, x1
  b    .Lfast_gxf_count_done

.Lfast_gexit:
  adrp x2, g_gxf_exit_logs
  ldr  w2, [x2, :lo12:g_gxf_exit_logs]
  cmp  w2, #6
  b.lo .Lslow_sync
  mrs  x2, tpidr_el2
  ldp  w1, w3, [x2, #0x44]
  orr  w1, w1, w3
  cbnz w1, .Lslow_sync
  adrp x1, g_vaic_irq_pending
  ldr  w1, [x1, :lo12:g_vaic_irq_pending]
  cbnz w1, .Lslow_sync
  ldr  x3, [x2, #0xE0]
  cbz  x3, .Lslow_sync

  ldr  x1, [x3, #96]  /* cpu->aspsr_gl1 */
  and  x1, x1, #1     /* next_gl1 */
  ldr  x2, [x3, #0]   /* old in_gl1 */
  cbz  x2, 1f
  cbnz x1, 1f
  mrs  x0, sp_el1
  str  x0, [x3, #136] /* cpu->sp_gl1_saved */
  ldr  x0, [x3, #128] /* cpu->sp_el1_saved */
  msr  sp_el1, x0
1:
  str  x1, [x3, #0]   /* cpu->in_gl1 = next_gl1 */
  ldr  x0, [x3, #88]  /* cpu->spsr_gl1 */
  msr  spsr_el2, x0
  ldr  x0, [x3, #112] /* cpu->elr_gl1 */
  msr  elr_el2, x0

.Lfast_gxf_count_done:
  mrs  x1, tpidr_el2
  ldr  x2, [x1, #0x60]
  add  x2, x2, #1
  str  x2, [x1, #0x60]
  ldr  x2, [x1, #0x58]
  add  x2, x2, #1
  str  x2, [x1, #0x58]
  b    .Lfast_done

.Lfast_emu_hvc:
  /* Preserve initial boot logs for barrier/DIT/SSBS via slow C path. */
  adrp x2, g_emu_misc_logs
  ldr  w2, [x2, :lo12:g_emu_misc_logs]
  cmp  w2, #4
  b.lo .Lslow_sync
  mrs  x2, tpidr_el2
  ldr  w2, [x2, #0x44]
  cbz  w2, 1f
  mrs  x2, cntv_ctl_el0
  and  w2, w2, #7
  cmp  w2, #5
  b.ne .Lslow_sync
1:
  ldr  w1, [sp, #8]          /* insn from EL1 x1 */

  /* SB (0xD50330FF) */
  movz w2, #0x30FF
  movk w2, #0xD503, lsl #16
  cmp  w1, w2
  b.eq .Lfast_emu_nop_isb

  /* MSR DIT/SSBS/TCO #imm */
  bic  w3, w1, #0xF00
  movz w2, #0x405F
  movk w2, #0xD503, lsl #16
  cmp  w3, w2
  b.eq .Lfast_emu_nop_isb
  movz w2, #0x403F
  movk w2, #0xD503, lsl #16
  cmp  w3, w2
  b.eq .Lfast_emu_nop_isb
  movz w2, #0x409F
  movk w2, #0xD503, lsl #16
  cmp  w3, w2
  b.eq .Lfast_emu_nop_isb

  /* MSR DIT/SSBS Xt */
  bic  w3, w1, #0x1F
  movz w2, #0x42A0
  movk w2, #0xD51B, lsl #16
  cmp  w3, w2
  b.eq .Lfast_emu_nop_isb
  movz w2, #0x42C0
  movk w2, #0xD51B, lsl #16
  cmp  w3, w2
  b.eq .Lfast_emu_nop_isb

  /* MRS Xt, DIT / SSBS -> 0 */
  movz w2, #0x42A0
  movk w2, #0xD53B, lsl #16
  cmp  w3, w2
  b.eq .Lfast_emu_mrs_zero
  movz w2, #0x42C0
  movk w2, #0xD53B, lsl #16
  cmp  w3, w2
  b.eq .Lfast_emu_mrs_zero

  /* MRS Xt, CNTVCT_ALIAS / CNTPCT_ALIAS from EL0 */
  movz w2, #0xFAC0
  movk w2, #0xD53C, lsl #16
  cmp  w3, w2
  b.eq .Lfast_emu_mrs_cntvct
  movz w2, #0xFAA0
  movk w2, #0xD53C, lsl #16
  cmp  w3, w2
  b.eq .Lfast_emu_mrs_cntpct

  /* MRS Xt, SPRR_UPERM_EL0 (S3_6_C15_C1_5) from EL0 */
  movz w2, #0xF1A0
  movk w2, #0xD53E, lsl #16
  cmp  w3, w2
  b.eq .Lfast_emu_mrs_sprr_uperm

  /* CFP/DVP/CPP */
  bic  w3, w1, #0x7F
  movz w2, #0x7380
  movk w2, #0xD50B, lsl #16
  cmp  w3, w2
  b.eq .Lfast_emu_nop_isb
  b    .Lslow_sync

.Lfast_emu_mrs_zero:
  and  w0, w1, #0x1F
  mov  x1, #0
  b    .Lfast_emu_write_rd

.Lfast_emu_mrs_cntvct:
  and  w0, w1, #0x1F
  mrs  x1, cntvct_el0
  b    .Lfast_emu_write_rd

.Lfast_emu_mrs_sprr_uperm:
  and  w0, w1, #0x1F
  mrs  x2, tpidr_el2
  ldr  x2, [x2, #0xE0]
  cbz  x2, .Lslow_sync
  ldr  x1, [x2, #16]
  b    .Lfast_emu_write_rd

.Lfast_emu_mrs_cntpct:
  and  w0, w1, #0x1F
  mrs  x1, cntpct_el0

.Lfast_emu_write_rd:
  cmp  w0, #31
  b.eq .Lfast_emu_ret1
  ldr  x2, [sp, #0]          /* state_va from EL1 x0 */
  cbz  x2, .Lslow_sync
  add  x2, x2, #8
  add  x2, x2, x0, lsl #3
  at   s1e1w, x2
  isb
  mrs  x3, par_el1
  tbnz x3, #0, .Lslow_sync
  ubfx x0, x3, #62, #2
  cmp  w0, #3
  b.ne .Lslow_sync
  ubfx x0, x3, #58, #2
  cmp  w0, #3
  b.ne .Lslow_sync
  ubfx x0, x3, #7, #2
  cmp  w0, #2
  b.lo .Lslow_sync
  and  x3, x3, #0x0000FFFFFFFFF000
  and  x2, x2, #0xFFF
  orr  x3, x3, x2
  adrp x2, g_el2_wb_alias_en
  ldr  w2, [x2, :lo12:g_el2_wb_alias_en]
  cbz  w2, .Lslow_sync
  lsr  x0, x3, #30
  cmp  x0, #512
  b.hs .Lslow_sync
  adrp x2, g_el2_l1_hi
  add  x2, x2, :lo12:g_el2_l1_hi
  ldr  x2, [x2, x0, lsl #3]
  cbz  x2, .Lslow_sync
  orr  x3, x3, #0x8000000000
  str  x1, [x3]
  b    .Lfast_emu_ret1

.Lfast_emu_nop_isb:
  isb

.Lfast_emu_ret1:
  mov  x0, #1
  str  x0, [sp, #0]
  mrs  x1, tpidr_el2
  ldr  x2, [x1, #0x68]
  add  x2, x2, #1
  str  x2, [x1, #0x68]
  ldr  x2, [x1, #0x58]
  add  x2, x2, #1
  str  x2, [x1, #0x58]
  b    .Lfast_done

.Lfast_mrs_commit:
  mrs  x2, elr_el2
  add  x2, x2, #4
  msr  elr_el2, x2

  mrs  x2, tpidr_el2
  ldr  x3, [x2, #0x50]
  add  x3, x3, #1
  str  x3, [x2, #0x50]

  ubfx x0, x0, #5, #5
  cmp  x0, #31
  b.eq .Lfast_done
  cmp  x0, #4
  b.hs .Lfast_hi_reg
  str  x1, [sp, x0, lsl #3]
  b    .Lfast_done

.Lfast_hi_reg:
  sub  x0, x0, #4
  adr  x2, .Lfast_wr_x4
  add  x2, x2, x0, lsl #3
  br   x2

.balign 4
.Lfast_wr_x4:
  mov  x4,  x1
  b    .Lfast_done
  mov  x5,  x1
  b    .Lfast_done
  mov  x6,  x1
  b    .Lfast_done
  mov  x7,  x1
  b    .Lfast_done
  mov  x8,  x1
  b    .Lfast_done
  mov  x9,  x1
  b    .Lfast_done
  mov  x10, x1
  b    .Lfast_done
  mov  x11, x1
  b    .Lfast_done
  mov  x12, x1
  b    .Lfast_done
  mov  x13, x1
  b    .Lfast_done
  mov  x14, x1
  b    .Lfast_done
  mov  x15, x1
  b    .Lfast_done
  mov  x16, x1
  b    .Lfast_done
  mov  x17, x1
  b    .Lfast_done
  mov  x18, x1
  b    .Lfast_done
  mov  x19, x1
  b    .Lfast_done
  mov  x20, x1
  b    .Lfast_done
  mov  x21, x1
  b    .Lfast_done
  mov  x22, x1
  b    .Lfast_done
  mov  x23, x1
  b    .Lfast_done
  mov  x24, x1
  b    .Lfast_done
  mov  x25, x1
  b    .Lfast_done
  mov  x26, x1
  b    .Lfast_done
  mov  x27, x1
  b    .Lfast_done
  mov  x28, x1
  b    .Lfast_done
  mov  x29, x1
  b    .Lfast_done
  mov  x30, x1
  b    .Lfast_done

.Lfast_done:
  ldp  x2, x3, [sp, #16]
  ldp  x0, x1, [sp], #32
  eret

.Lslow_sync:
  ldp  x2, x3, [sp, #16]
  ldp  x0, x1, [sp], #32
  SAVE_FRAME
  mov  x0, sp
  bl   monitor_handle_sync_el1
  RESTORE_FRAME
  eret

el2_irq_lower_handler:
  SAVE_FRAME
  mov x0, sp
  bl  monitor_handle_irq_el1
  RESTORE_FRAME
  eret

.align 2
.global el2_safe_read8
el2_safe_read8:
  mrs  x9, tpidr_el2
  cbz  x9, 1f
  adr  x10, 1f
  str  x10, [x9, #0x38]
  dsb  sy
  isb
  ldrb w11, [x0]
  dsb  ld
  str  xzr, [x9, #0x38]
  strb w11, [x1]
  mov  w0, #0
  ret
1:
  mov  w0, #-1
  ret

.align 2
.global el2_safe_read32
el2_safe_read32:
  mrs  x9, tpidr_el2
  cbz  x9, 1f
  adr  x10, 1f
  str  x10, [x9, #0x38]
  dsb  sy
  isb
  ldr  w11, [x0]
  dsb  ld
  str  xzr, [x9, #0x38]
  str  w11, [x1]
  mov  w0, #0
  ret
1:
  mov  w0, #-1
  ret

.align 2
.global el2_safe_read64
el2_safe_read64:
  mrs  x9, tpidr_el2
  cbz  x9, 1f
  adr  x10, 1f
  str  x10, [x9, #0x38]
  dsb  sy
  isb
  ldr  x11, [x0]
  dsb  ld
  str  xzr, [x9, #0x38]
  str  x11, [x1]
  mov  w0, #0
  ret
1:
  mov  w0, #-1
  ret

.align 2
.global el2_safe_write8
el2_safe_write8:
  mrs  x9, tpidr_el2
  cbz  x9, 1f
  adr  x10, 1f
  str  x10, [x9, #0x38]
  dsb  sy
  isb
  strb w1, [x0]
  dsb  sy
  str  xzr, [x9, #0x38]
  mov  w0, #0
  ret
1:
  mov  w0, #-1
  ret

.align 2
.global el2_safe_write32
el2_safe_write32:
  mrs  x9, tpidr_el2
  cbz  x9, 1f
  adr  x10, 1f
  str  x10, [x9, #0x38]
  dsb  sy
  isb
  str  w1, [x0]
  dsb  sy
  str  xzr, [x9, #0x38]
  mov  w0, #0
  ret
1:
  mov  w0, #-1
  ret

.align 2
.global el2_safe_write64
el2_safe_write64:
  mrs  x9, tpidr_el2
  cbz  x9, 1f
  adr  x10, 1f
  str  x10, [x9, #0x38]
  dsb  sy
  isb
  str  x1, [x0]
  dsb  sy
  str  xzr, [x9, #0x38]
  mov  w0, #0
  ret
1:
  mov  w0, #-1
  ret

.align 2
.global monitor_drop_to_el1
monitor_drop_to_el1:
  /* x0 = entry_phys, x1 = arg0 */
  msr elr_el2, x0
  mov x2, #0x3c5 /* DAIF masked, EL1h */
  msr spsr_el2, x2
  msr sp_el1, xzr

  mov x0, x1
  mov x1,  xzr
  mov x2,  xzr
  mov x3,  xzr
  mov x4,  xzr
  mov x5,  xzr
  mov x6,  xzr
  mov x7,  xzr
  mov x8,  xzr
  mov x9,  xzr
  mov x10, xzr
  mov x11, xzr
  mov x12, xzr
  mov x13, xzr
  mov x14, xzr
  mov x15, xzr
  mov x16, xzr
  mov x17, xzr
  mov x18, xzr
  mov x19, xzr
  mov x20, xzr
  mov x21, xzr
  mov x22, xzr
  mov x23, xzr
  mov x24, xzr
  mov x25, xzr
  mov x26, xzr
  mov x27, xzr
  mov x28, xzr
  mov x29, xzr
  mov x30, xzr
  isb
  eret
