/** @file
  Shared binary ABI between A64CorePkg (UEFI) and A64CoreMonitor (EL2).

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#ifndef A64CORE_MONITOR_ABI_H_
#define A64CORE_MONITOR_ABI_H_

#define AC_MONITOR_IMAGE_MAGIC   0x324C4541U /* 'AEL2' */
#define AC_MONITOR_IMAGE_VERSION 1U
#define AC_MONITOR_HEADER_SIZE   64U

#define AC_MONITOR_HANDOFF_MAGIC   0x4D343641U /* 'A64M' */
#define AC_MONITOR_HANDOFF_VERSION 1U
#define AC_MONITOR_MAX_CPUS        16U
#define AC_MONITOR_HANDOFF_SIZE    384U

#define AC_MONITOR_MODE_DIRECT   1U
#define AC_MONITOR_MODE_SLBOUNCE 2U

#define AC_MONITOR_FLAG_PSCI_COMPLIANT (1U << 0)
#define AC_MONITOR_FLAG_PSCI_USE_HVC   (1U << 1)

#define AC_MONITOR_USBDBG_FLAG_ENABLED      (1U << 0)
#define AC_MONITOR_USBDBG_FLAG_WAIT_ON_BOOT (1U << 1)
#define AC_MONITOR_USBDBG_FLAG_QCOM_VBUS    (1U << 2)
#define AC_MONITOR_USBDBG_FLAG_POLL_ONLY    (1U << 3)

#define AC_MONITOR_MMIO_OP_WRITE   0U
#define AC_MONITOR_MMIO_OP_POLL_EQ 1U
#define AC_MONITOR_MMIO_OP_DELAY   2U
#define AC_MONITOR_MMIO_OP_SIZE    24U

#define AC_MONITOR_UART_16550    0x0000U
#define AC_MONITOR_UART_PL011    0x0003U
#define AC_MONITOR_UART_SBSA     0x000EU
#define AC_MONITOR_UART_16550_GA 0x0012U

#define AC_MONITOR_HVC_PING           0xA64C0001ULL
#define AC_MONITOR_HVC_GXF_ENTER_BASE 0x4700U       /* HVC #0x4700..#0x471F: GENTER #0..#31 */
#define AC_MONITOR_HVC_GXF_EXIT       0x47FFU       /* HVC #0x47FF: GEXIT */
#define AC_MONITOR_HVC_EMU_UNDEF      0x5FFFU       /* HVC #0x5FFF: EL0/EL1 undefined-instruction emulation */
#define AC_MONITOR_VMMIO_SIZE         0x00200000ULL /* 2 MiB virtual MMIO aperture */
#define AC_MONITOR_VSMP_OFFSET        0x001F0000ULL /* 4 KiB virtual SMP doorbell aperture */
#define AC_MONITOR_VSMP_SIZE          0x00001000ULL

#ifndef __ASSEMBLER__

#include <stdint.h>

typedef struct {
  uint32_t Magic;
  uint32_t Version;
  uint32_t HeaderSize;
  uint32_t EntryOffset;
  uint64_t ImageSize;
  uint64_t MemorySize;
  uint64_t Flags;
  uint64_t Reserved[3];
} ac_monitor_image_header_t;

typedef struct {
  uint64_t Addr;
  uint32_t Mask;
  uint32_t Value;
  uint32_t DelayUs;
  uint32_t Op;
} ac_monitor_mmio_op_t;

typedef struct {
  uint32_t Magic;
  uint32_t Version;
  uint32_t Size;
  uint32_t HandoffMode;
  uint64_t MonitorPhysBase;
  uint64_t MonitorMemorySize;
  uint64_t KernelEntryPhys;
  uint64_t BootArgsPhys;
  uint64_t AdtPhys;
  uint64_t AdtSize;
  uint64_t SerialBase;
  uint32_t SerialType;
  uint32_t GicVersion;
  uint64_t GicdBase;
  uint64_t GicrBase;
  uint32_t CpuCount;
  uint32_t Flags;
  uint64_t BootCpuMpidr;
  uint64_t VirtualMidr;
  uint64_t VirtualMmioBase;
  uint64_t UsbDbgBase;
  uint64_t UsbDbgWrapperBase;
  uint64_t UsbDbgSmmuBase;
  uint64_t UsbDbgInitOpsPhys;
  uint32_t UsbDbgInitOpsCount;
  uint32_t UsbDbgIrq;
  uint32_t UsbDbgStreamId;
  uint32_t UsbDbgFlags;
  uint64_t GicrLength;
  uint64_t SecondaryEntryPhys;
  uint64_t CpuMpidrs[AC_MONITOR_MAX_CPUS];
  uint32_t CpuAdtReg[AC_MONITOR_MAX_CPUS];
} ac_monitor_handoff_t;

_Static_assert (sizeof (ac_monitor_image_header_t) == AC_MONITOR_HEADER_SIZE, "monitor header size mismatch");
_Static_assert (sizeof (ac_monitor_mmio_op_t) == AC_MONITOR_MMIO_OP_SIZE, "monitor mmio op size mismatch");
_Static_assert (sizeof (ac_monitor_handoff_t) == AC_MONITOR_HANDOFF_SIZE, "monitor handoff size mismatch");

#endif /* !__ASSEMBLER__ */

#endif /* A64CORE_MONITOR_ABI_H_ */
