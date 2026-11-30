/* Copyright (c) 2026, A64Core Contributors. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

.section .text, "ax"

/* void simd_read_q(uint32_t reg, uint64_t out[2]) */
.align 2
.global simd_read_q
simd_read_q:
  and w0, w0, #31
  adr x2, 1f
  add x2, x2, x0, lsl #3
  br  x2
1:
  str q0,  [x1]
  ret
  str q1,  [x1]
  ret
  str q2,  [x1]
  ret
  str q3,  [x1]
  ret
  str q4,  [x1]
  ret
  str q5,  [x1]
  ret
  str q6,  [x1]
  ret
  str q7,  [x1]
  ret
  str q8,  [x1]
  ret
  str q9,  [x1]
  ret
  str q10, [x1]
  ret
  str q11, [x1]
  ret
  str q12, [x1]
  ret
  str q13, [x1]
  ret
  str q14, [x1]
  ret
  str q15, [x1]
  ret
  str q16, [x1]
  ret
  str q17, [x1]
  ret
  str q18, [x1]
  ret
  str q19, [x1]
  ret
  str q20, [x1]
  ret
  str q21, [x1]
  ret
  str q22, [x1]
  ret
  str q23, [x1]
  ret
  str q24, [x1]
  ret
  str q25, [x1]
  ret
  str q26, [x1]
  ret
  str q27, [x1]
  ret
  str q28, [x1]
  ret
  str q29, [x1]
  ret
  str q30, [x1]
  ret
  str q31, [x1]
  ret

/* void simd_write_q(uint32_t reg, const uint64_t in[2]) */
.align 2
.global simd_write_q
simd_write_q:
  and w0, w0, #31
  adr x2, 2f
  add x2, x2, x0, lsl #3
  br  x2
2:
  ldr q0,  [x1]
  ret
  ldr q1,  [x1]
  ret
  ldr q2,  [x1]
  ret
  ldr q3,  [x1]
  ret
  ldr q4,  [x1]
  ret
  ldr q5,  [x1]
  ret
  ldr q6,  [x1]
  ret
  ldr q7,  [x1]
  ret
  ldr q8,  [x1]
  ret
  ldr q9,  [x1]
  ret
  ldr q10, [x1]
  ret
  ldr q11, [x1]
  ret
  ldr q12, [x1]
  ret
  ldr q13, [x1]
  ret
  ldr q14, [x1]
  ret
  ldr q15, [x1]
  ret
  ldr q16, [x1]
  ret
  ldr q17, [x1]
  ret
  ldr q18, [x1]
  ret
  ldr q19, [x1]
  ret
  ldr q20, [x1]
  ret
  ldr q21, [x1]
  ret
  ldr q22, [x1]
  ret
  ldr q23, [x1]
  ret
  ldr q24, [x1]
  ret
  ldr q25, [x1]
  ret
  ldr q26, [x1]
  ret
  ldr q27, [x1]
  ret
  ldr q28, [x1]
  ret
  ldr q29, [x1]
  ret
  ldr q30, [x1]
  ret
  ldr q31, [x1]
  ret
