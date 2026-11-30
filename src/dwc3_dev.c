/** @file
  Minimal polling/IRQ-driven Synopsys DWC3 USB 2.0 Device Mode controller for EL2.

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#include "monitor.h"

/* DWC3 Global Registers */
#define DWC3_GCTL          0xC110U
#define DWC3_GSTS          0xC118U
#define DWC3_GSNPSID       0xC120U
#define DWC3_GHWPARAMS3    0xC14CU
#define DWC3_GUSB2PHYCFG0  0xC200U
#define DWC3_GUSB3PIPECTL0 0xC2C0U
#define DWC3_GEVNTADRLO0   0xC400U
#define DWC3_GEVNTADRHI0   0xC404U
#define DWC3_GEVNTSIZ0     0xC408U
#define DWC3_GEVNTCOUNT0   0xC40CU

#define DWC3_GCTL_DSBLCLKGTNG (1U << 0)
#define DWC3_GCTL_CORESOFTRST (1U << 11)
#define DWC3_GCTL_PRTCAP_MASK (3U << 12)
#define DWC3_GCTL_PRTCAP_DEV  (2U << 12)
#define DWC3_GUSB2_SUSPHY     (1U << 6)
#define DWC3_GUSB2_ENBLSLPM   (1U << 8)
#define DWC3_GUSB3_SUSPHY     (1U << 17)
#define DWC3_GEVNTSIZ_INTMASK (1U << 31)

/* DWC3 Device Registers */
#define DWC3_DCFG     0xC700U
#define DWC3_DCTL     0xC704U
#define DWC3_DEVTEN   0xC708U
#define DWC3_DSTS     0xC70CU
#define DWC3_DALEPENA 0xC720U

#define DWC3_DCFG_DEVSPD_MASK  0x7U
#define DWC3_DCFG_DEVSPD_HS    0U
#define DWC3_DCFG_DEVSPD_FS    1U
#define DWC3_DCFG_DEVADDR_MASK (0x7FU << 3)
#define DWC3_DCFG_DEVADDR(a)   (((uint32_t)(a) & 0x7FU) << 3)
#define DWC3_DCFG_NUMP_MASK    (0x1FU << 17)
#define DWC3_DCFG_NUMP(n)      (((uint32_t)(n) & 0x1FU) << 17)

#define DWC3_DCTL_CSFTRST  (1U << 30)
#define DWC3_DCTL_RUN_STOP (1U << 31)

#define DWC3_DEVTEN_DISCONN (1U << 0)
#define DWC3_DEVTEN_USBRST  (1U << 1)
#define DWC3_DEVTEN_CONNECT (1U << 2)

#define DWC3_DSTS_SPD_MASK   0x7U
#define DWC3_DSTS_DEVCTRLHLT (1U << 22)

/* DWC3 Physical Endpoint Command Registers */
#define DWC3_DEPCMD_BASE   0xC800U
#define DWC3_DEPCMDPAR2(p) (DWC3_DEPCMD_BASE + ((uint32_t)(p) * 0x10U) + 0x0U)
#define DWC3_DEPCMDPAR1(p) (DWC3_DEPCMD_BASE + ((uint32_t)(p) * 0x10U) + 0x4U)
#define DWC3_DEPCMDPAR0(p) (DWC3_DEPCMD_BASE + ((uint32_t)(p) * 0x10U) + 0x8U)
#define DWC3_DEPCMD(p)     (DWC3_DEPCMD_BASE + ((uint32_t)(p) * 0x10U) + 0xCU)

#define DWC3_DEPCMD_SETEPCONFIG 0x01U
#define DWC3_DEPCMD_SETXFERRSC  0x02U
#define DWC3_DEPCMD_SETSTALL    0x04U
#define DWC3_DEPCMD_CLEARSTALL  0x05U
#define DWC3_DEPCMD_STARTXFER   0x06U
#define DWC3_DEPCMD_ENDXFER     0x08U
#define DWC3_DEPCMD_STARTCFG    0x09U

#define DWC3_DEPCMD_CMDIOC        (1U << 8)
#define DWC3_DEPCMD_CMDACT        (1U << 10)
#define DWC3_DEPCMD_HIPRI_FORCERM (1U << 11)
#define DWC3_DEPCMD_PARAM_SHIFT   16U
#define DWC3_DEPCMD_RSC_MASK      0x7FU

/* DEPCFG PAR0/PAR1 bits */
#define DWC3_DEPCFG_EPTYPE(t)   (((uint32_t)(t) & 3U) << 1)
#define DWC3_DEPCFG_MPS(m)      (((uint32_t)(m) & 0x7FFU) << 3)
#define DWC3_DEPCFG_TXFIFO(f)   (((uint32_t)(f) & 0x1FU) << 17)
#define DWC3_DEPCFG_ACTION_INIT (0U << 30)
#define DWC3_DEPCFG_ACTION_MOD  (2U << 30)

#define DWC3_DEPCFG_XFER_CMPL_EN (1U << 8)
#define DWC3_DEPCFG_XFER_NRDY_EN (1U << 10)
#define DWC3_DEPCFG_EPNUM(n)     (((uint32_t)(n) & 0x1FU) << 25)

/* TRB Control Bits */
#define DWC3_TRB_HWO             (1U << 0)
#define DWC3_TRB_LST             (1U << 1)
#define DWC3_TRB_IOC             (1U << 11)
#define DWC3_TRBCTL_NORMAL       (1U << 4)
#define DWC3_TRBCTL_CTRL_SETUP   (2U << 4)
#define DWC3_TRBCTL_CTRL_STATUS2 (3U << 4)
#define DWC3_TRBCTL_CTRL_STATUS3 (4U << 4)
#define DWC3_TRBCTL_CTRL_DATA    (5U << 4)

/* Event Decoding */
#define DWC3_DEPEVT_XFERCOMPLETE 1U
#define DWC3_DEPEVT_XFERNOTREADY 3U
#define DWC3_DEPEVT_CTRL_DATA    1U
#define DWC3_DEPEVT_CTRL_STATUS  2U

#define DWC3_DEVT_DISCONN     0U
#define DWC3_DEVT_USBRST      1U
#define DWC3_DEVT_CONNECTDONE 2U

/* Qualcomm QSCRATCH wrapper offsets (used only when AC_MONITOR_USBDBG_FLAG_QCOM_VBUS is set) */
#define QSCRATCH_GENERAL_CFG     0x08U
#define QSCRATCH_HS_PHY_CTRL     0x10U
#define QSCRATCH_UTMI_CLK_SEL    (1U << 0)
#define QSCRATCH_PIPE3_PHYSTS_SW (1U << 3)
#define QSCRATCH_UTMI_CLK_DIS    (1U << 8)
#define QSCRATCH_OTG_VBUS_VALID  (1U << 20)
#define QSCRATCH_SW_SESSVLD_SEL  (1U << 28)

#define DWC3_EVT_BUF_SIZE 4096U
#define DWC3_MAX_PHY_EPS  12U
#define DWC3_EP0_MPS      64U
#define DWC3_EP0_DATA_MAX 512U

typedef struct {
  uint32_t bpl;
  uint32_t bph;
  uint32_t size;
  uint32_t ctrl;
} dwc3_trb_t;

typedef enum {
  EP0_STATE_SETUP = 0,
  EP0_STATE_DATA_IN,
  EP0_STATE_DATA_OUT,
  EP0_STATE_STATUS_WAIT_IN,
  EP0_STATE_STATUS_WAIT_OUT,
  EP0_STATE_STATUS_IN,
  EP0_STATE_STATUS_OUT
} ep0_state_t;

typedef struct {
  uint8_t  enabled;
  uint8_t  busy;
  uint8_t  rsc_idx;
  uint8_t  ep_type;
  uint16_t mps;
  uint32_t req_len;
} dwc3_ep_state_t;

/* Aligned DMA structures in Non-Cacheable EL2 .bss.dma (coherent with non-coherent DWC3 DMA). */
static uint32_t   g_evt_buf[DWC3_EVT_BUF_SIZE / 4U] __attribute__ ((section (".bss.dma"), aligned (4096)));
static dwc3_trb_t g_ep_trb[DWC3_MAX_PHY_EPS] __attribute__ ((section (".bss.dma"), aligned (64)));
static uint8_t    g_ep0_setup_buf[64] __attribute__ ((section (".bss.dma"), aligned (64)));
static uint8_t    g_ep0_data_buf[DWC3_EP0_DATA_MAX] __attribute__ ((section (".bss.dma"), aligned (64)));

static uint64_t        g_dwc3_base     = 0ULL;
static uint32_t        g_dwc3_ready    = 0U;
static uint32_t        g_dwc3_speed    = DWC3_DCFG_DEVSPD_HS;
static uint32_t        g_evt_pos       = 0U;
static uint32_t        g_num_in_eps    = 4U;
static uint32_t        g_startcfg_non0 = 0U;
static ep0_state_t     g_ep0_state     = EP0_STATE_SETUP;
static uint32_t        g_ep0_out_want  = 0U;
static uint32_t        g_ep0_3stage    = 0U;
static dwc3_ep_state_t g_eps[DWC3_MAX_PHY_EPS];

static inline uint32_t
dwc3_rd32 (uint32_t off)
{
  uint32_t v = *(volatile const uint32_t *)(uintptr_t)(g_dwc3_base + (uint64_t)off);
  __asm__ volatile ("dsb ld" : : : "memory");
  return v;
}

static inline void
dwc3_wr32 (uint32_t off, uint32_t val)
{
  *(volatile uint32_t *)(uintptr_t)(g_dwc3_base + (uint64_t)off) = val;
  __asm__ volatile ("dsb sy" : : : "memory");
}

static inline uint32_t
phys_rd32 (uint64_t addr)
{
  uint32_t v = *(volatile const uint32_t *)(uintptr_t)addr;
  __asm__ volatile ("dsb ld" : : : "memory");
  return v;
}

static inline void
phys_wr32 (uint64_t addr, uint32_t val)
{
  *(volatile uint32_t *)(uintptr_t)addr = val;
  __asm__ volatile ("dsb sy" : : : "memory");
}

static void
clean_inv_dma (const void *buf, uint64_t len)
{
  uint64_t addr = ((uint64_t)(uintptr_t)buf) & ~63ULL;
  uint64_t end  = ((uint64_t)(uintptr_t)buf) + len;

  while (addr < end) {
    __asm__ volatile ("dc civac, %0" : : "r"(addr) : "memory");
    addr += 64ULL;
  }
  __asm__ volatile ("dsb sy" : : : "memory");
}

void
el2_delay_us (uint32_t us)
{
  uint64_t freq;
  uint64_t start;
  uint64_t ticks;

  if (us == 0U) {
    return;
  }

  __asm__ volatile ("mrs %0, cntfrq_el0" : "=r"(freq));
  if (freq == 0ULL) {
    freq = 19200000ULL;
  }

  ticks = (freq * (uint64_t)us) / 1000000ULL;
  if (ticks == 0ULL) {
    ticks = 1ULL;
  }

  __asm__ volatile ("isb\n\tmrs %0, cntpct_el0" : "=r"(start));
  for (;;) {
    uint64_t now;
    __asm__ volatile ("mrs %0, cntpct_el0" : "=r"(now));
    if ((now - start) >= ticks) {
      break;
    }
  }
}

static void
dwc3_run_init_ops (uint64_t ops_phys, uint32_t count)
{
  const ac_monitor_mmio_op_t *ops;
  uint32_t                    i;

  if ((ops_phys == 0ULL) || (count == 0U)) {
    return;
  }

  ops = (const ac_monitor_mmio_op_t *)(uintptr_t)ops_phys;
  for (i = 0U; i < count; i++) {
    uint64_t addr     = ops[i].Addr;
    uint32_t mask     = ops[i].Mask;
    uint32_t val      = ops[i].Value;
    uint32_t delay_us = ops[i].DelayUs;
    uint32_t op       = ops[i].Op;

    if (op == AC_MONITOR_MMIO_OP_DELAY) {
      el2_delay_us (delay_us);
    } else if (op == AC_MONITOR_MMIO_OP_POLL_EQ) {
      uint32_t elapsed = 0U;
      uint32_t limit   = (delay_us != 0U) ? delay_us : 10000U;
      if (addr != 0ULL) {
        while (elapsed < limit) {
          if ((phys_rd32 (addr) & mask) == val) {
            break;
          }
          el2_delay_us (10U);
          elapsed += 10U;
        }
      }
    } else {
      if (addr != 0ULL) {
        if (mask == 0xFFFFFFFFU) {
          phys_wr32 (addr, val);
        } else {
          uint32_t cur = phys_rd32 (addr);
          phys_wr32 (addr, (cur & ~mask) | (val & mask));
        }
      }
      if (delay_us != 0U) {
        el2_delay_us (delay_us);
      }
    }
  }
}

static int
dwc3_send_ep_cmd (uint8_t phy_ep, uint32_t cmd, uint32_t par0, uint32_t par1, uint32_t par2, uint32_t *out_cmd)
{
  uint32_t timeout;
  uint32_t reg;

  dwc3_wr32 (DWC3_DEPCMDPAR2 (phy_ep), par2);
  dwc3_wr32 (DWC3_DEPCMDPAR1 (phy_ep), par1);
  dwc3_wr32 (DWC3_DEPCMDPAR0 (phy_ep), par0);
  dwc3_wr32 (DWC3_DEPCMD (phy_ep), cmd | DWC3_DEPCMD_CMDACT);

  for (timeout = 0U; timeout < 100000U; timeout++) {
    reg = dwc3_rd32 (DWC3_DEPCMD (phy_ep));
    if ((reg & DWC3_DEPCMD_CMDACT) == 0U) {
      if (out_cmd != 0) {
        *out_cmd = reg;
      }
      return ((reg >> 12) & 0xFU) == 0U;
    }
    el2_delay_us (1U);
  }

  return 0;
}

static int
dwc3_config_ep0 (uint32_t action, uint16_t mps)
{
  uint32_t par0;
  uint32_t par1;

  par0 = action | DWC3_DEPCFG_EPTYPE (0U) | DWC3_DEPCFG_MPS (mps);
  par1 = DWC3_DEPCFG_XFER_CMPL_EN | DWC3_DEPCFG_XFER_NRDY_EN | DWC3_DEPCFG_EPNUM (0U);
  if (!dwc3_send_ep_cmd (0U, DWC3_DEPCMD_SETEPCONFIG, par0, par1, 0U, 0)) {
    return 0;
  }

  par0 = action | DWC3_DEPCFG_EPTYPE (0U) | DWC3_DEPCFG_MPS (mps) | DWC3_DEPCFG_TXFIFO (0U);
  par1 = DWC3_DEPCFG_XFER_CMPL_EN | DWC3_DEPCFG_XFER_NRDY_EN | DWC3_DEPCFG_EPNUM (1U);
  if (!dwc3_send_ep_cmd (1U, DWC3_DEPCMD_SETEPCONFIG, par0, par1, 0U, 0)) {
    return 0;
  }

  if (action == DWC3_DEPCFG_ACTION_INIT) {
    if (!dwc3_send_ep_cmd (0U, DWC3_DEPCMD_SETXFERRSC, 1U, 0U, 0U, 0)) {
      return 0;
    }
    if (!dwc3_send_ep_cmd (1U, DWC3_DEPCMD_SETXFERRSC, 1U, 0U, 0U, 0)) {
      return 0;
    }
  }

  g_eps[0].enabled = 1U;
  g_eps[0].mps     = mps;
  g_eps[1].enabled = 1U;
  g_eps[1].mps     = mps;
  return 1;
}

static void
dwc3_ep0_submit_trb (uint8_t phy_ep, uint64_t buf_pa, uint32_t len, uint32_t trbctl)
{
  dwc3_trb_t *trb    = &g_ep_trb[phy_ep];
  uint64_t    trb_pa = (uint64_t)(uintptr_t)trb;
  uint32_t    res    = 0U;

  trb->bpl  = (uint32_t)(buf_pa & 0xFFFFFFFFULL);
  trb->bph  = (uint32_t)(buf_pa >> 32);
  trb->size = len & 0x00FFFFFFU;
  trb->ctrl = trbctl | DWC3_TRB_HWO | DWC3_TRB_LST | DWC3_TRB_IOC;
  __asm__ volatile ("dsb sy" : : : "memory");

  g_eps[phy_ep].busy    = 1U;
  g_eps[phy_ep].req_len = len;
  if (dwc3_send_ep_cmd (phy_ep, DWC3_DEPCMD_STARTXFER, (uint32_t)(trb_pa >> 32), (uint32_t)(trb_pa & 0xFFFFFFFFULL), 0U,
                        &res)) {
    g_eps[phy_ep].rsc_idx = (uint8_t)((res >> DWC3_DEPCMD_PARAM_SHIFT) & DWC3_DEPCMD_RSC_MASK);
  }
}

static void
dwc3_ep0_arm_setup (void)
{
  g_ep0_state    = EP0_STATE_SETUP;
  g_ep0_3stage   = 0U;
  g_ep0_out_want = 0U;
  dwc3_ep0_submit_trb (0U, (uint64_t)(uintptr_t)g_ep0_setup_buf, 8U, DWC3_TRBCTL_CTRL_SETUP);
}

static void
dwc3_ep0_stall_and_rearm (void)
{
  (void)dwc3_send_ep_cmd (0U, DWC3_DEPCMD_SETSTALL, 0U, 0U, 0U, 0);
  g_eps[0].busy = 0U;
  g_eps[1].busy = 0U;
  dwc3_ep0_arm_setup ();
}

static void
dwc3_ep0_handle_setup (void)
{
  const uint8_t *s     = g_ep0_setup_buf;
  uint8_t        bmReq = s[0];
  uint16_t       wLen  = (uint16_t)s[6] | ((uint16_t)s[7] << 8);
  const uint8_t *resp  = 0;
  uint32_t       rlen  = 0U;
  int            ok;

  ok = usb_cdc_on_setup (s, &resp, &rlen);
  if (!ok) {
    dwc3_ep0_stall_and_rearm ();
    return;
  }

  if (wLen == 0U) {
    g_ep0_3stage = 0U;
    g_ep0_state  = EP0_STATE_STATUS_WAIT_IN;
    return;
  }

  g_ep0_3stage = 1U;
  if ((bmReq & 0x80U) != 0U) {
    /* Control IN Data stage */
    uint32_t send_len = (rlen < (uint32_t)wLen) ? rlen : (uint32_t)wLen;
    uint32_t i;

    if (send_len > DWC3_EP0_DATA_MAX) {
      send_len = DWC3_EP0_DATA_MAX;
    }
    for (i = 0U; i < send_len; i++) {
      g_ep0_data_buf[i] = resp[i];
    }
    __asm__ volatile ("dsb sy" : : : "memory");
    g_ep0_state = EP0_STATE_DATA_IN;
    dwc3_ep0_submit_trb (1U, (uint64_t)(uintptr_t)g_ep0_data_buf, send_len, DWC3_TRBCTL_CTRL_DATA);
  } else {
    /* Control OUT Data stage: DWC3 requires OUT TRB size aligned to EP0 MPS (64B). */
    uint32_t rx_len = ((uint32_t)wLen + (DWC3_EP0_MPS - 1U)) & ~(DWC3_EP0_MPS - 1U);
    if (rx_len > DWC3_EP0_DATA_MAX) {
      dwc3_ep0_stall_and_rearm ();
      return;
    }
    g_ep0_out_want = (uint32_t)wLen;
    g_ep0_state    = EP0_STATE_DATA_OUT;
    dwc3_ep0_submit_trb (0U, (uint64_t)(uintptr_t)g_ep0_data_buf, rx_len, DWC3_TRBCTL_CTRL_DATA);
  }
}

static void
dwc3_handle_ep0_event (uint8_t phy_ep, uint32_t evt_type, uint32_t evt_status)
{
  if (evt_type == DWC3_DEPEVT_XFERCOMPLETE) {
    g_eps[phy_ep].busy = 0U;
    __asm__ volatile ("dsb ld" : : : "memory");

    if (g_ep0_state == EP0_STATE_SETUP) {
      dwc3_ep0_handle_setup ();
    } else if (g_ep0_state == EP0_STATE_DATA_IN) {
      g_ep0_state = EP0_STATE_STATUS_WAIT_OUT;
    } else if (g_ep0_state == EP0_STATE_DATA_OUT) {
      usb_cdc_on_ep0_out_data (g_ep0_data_buf, g_ep0_out_want);
      g_ep0_state = EP0_STATE_STATUS_WAIT_IN;
    } else if ((g_ep0_state == EP0_STATE_STATUS_IN) || (g_ep0_state == EP0_STATE_STATUS_OUT)) {
      dwc3_ep0_arm_setup ();
    }
  } else if (evt_type == DWC3_DEPEVT_XFERNOTREADY) {
    if (evt_status == DWC3_DEPEVT_CTRL_STATUS) {
      uint32_t ctl = (g_ep0_3stage != 0U) ? DWC3_TRBCTL_CTRL_STATUS3 : DWC3_TRBCTL_CTRL_STATUS2;
      if ((g_ep0_state == EP0_STATE_STATUS_WAIT_IN) && (phy_ep == 1U)) {
        g_ep0_state = EP0_STATE_STATUS_IN;
        dwc3_ep0_submit_trb (1U, (uint64_t)(uintptr_t)g_ep0_setup_buf, 0U, ctl);
      } else if ((g_ep0_state == EP0_STATE_STATUS_WAIT_OUT) && (phy_ep == 0U)) {
        g_ep0_state = EP0_STATE_STATUS_OUT;
        dwc3_ep0_submit_trb (0U, (uint64_t)(uintptr_t)g_ep0_setup_buf, 0U, ctl);
      }
    }
  }
}

void
dwc3_dev_set_address (uint8_t addr)
{
  uint32_t dcfg = dwc3_rd32 (DWC3_DCFG);

  dcfg = (dcfg & ~DWC3_DCFG_DEVADDR_MASK) | DWC3_DCFG_DEVADDR (addr);
  dwc3_wr32 (DWC3_DCFG, dcfg);
}

void
dwc3_dev_ep_disable_all_non_ep0 (void)
{
  uint8_t p;

  for (p = 2U; p < DWC3_MAX_PHY_EPS; p++) {
    if (g_eps[p].busy != 0U) {
      uint32_t cmd =
        DWC3_DEPCMD_ENDXFER | DWC3_DEPCMD_HIPRI_FORCERM | ((uint32_t)g_eps[p].rsc_idx << DWC3_DEPCMD_PARAM_SHIFT);
      (void)dwc3_send_ep_cmd (p, cmd, 0U, 0U, 0U, 0);
      g_eps[p].busy    = 0U;
      g_eps[p].rsc_idx = 0U;
    }
    g_eps[p].enabled = 0U;
  }

  dwc3_wr32 (DWC3_DALEPENA, 0x3U);
  g_startcfg_non0 = 0U;
}

int
dwc3_dev_ep_enable (uint8_t phy_ep, uint8_t ep_type, uint16_t mps, uint8_t tx_fifo)
{
  uint32_t par0;
  uint32_t par1;
  uint32_t dalep;
  uint8_t  fifo;

  if ((g_dwc3_ready == 0U) || (phy_ep < 2U) || (phy_ep >= DWC3_MAX_PHY_EPS)) {
    return 0;
  }

  if (g_startcfg_non0 == 0U) {
    /* Start new config at transfer resource index 2 (preserving EP0 OUT/IN). */
    if (!dwc3_send_ep_cmd (0U, DWC3_DEPCMD_STARTCFG | (2U << DWC3_DEPCMD_PARAM_SHIFT), 0U, 0U, 0U, 0)) {
      return 0;
    }
    g_startcfg_non0 = 1U;
  }

  fifo = tx_fifo;
  if (((phy_ep & 1U) != 0U) && (g_num_in_eps > 1U) && ((uint32_t)fifo >= g_num_in_eps)) {
    fifo = (uint8_t)(g_num_in_eps - 1U);
  }

  par0 = DWC3_DEPCFG_ACTION_INIT | DWC3_DEPCFG_EPTYPE (ep_type) | DWC3_DEPCFG_MPS (mps);
  if ((phy_ep & 1U) != 0U) {
    par0 |= DWC3_DEPCFG_TXFIFO (fifo);
  }
  par1 = DWC3_DEPCFG_XFER_CMPL_EN | DWC3_DEPCFG_EPNUM (phy_ep);

  if (!dwc3_send_ep_cmd (phy_ep, DWC3_DEPCMD_SETEPCONFIG, par0, par1, 0U, 0)) {
    return 0;
  }
  if (!dwc3_send_ep_cmd (phy_ep, DWC3_DEPCMD_SETXFERRSC, 1U, 0U, 0U, 0)) {
    return 0;
  }

  g_eps[phy_ep].enabled = 1U;
  g_eps[phy_ep].busy    = 0U;
  g_eps[phy_ep].ep_type = ep_type;
  g_eps[phy_ep].mps     = mps;

  dalep = dwc3_rd32 (DWC3_DALEPENA);
  dwc3_wr32 (DWC3_DALEPENA, dalep | (1U << phy_ep));
  return 1;
}

int
dwc3_dev_ep_is_busy (uint8_t phy_ep)
{
  if (phy_ep >= DWC3_MAX_PHY_EPS) {
    return 1;
  }
  return (g_eps[phy_ep].busy != 0U);
}

int
dwc3_dev_ep_start_xfer (uint8_t phy_ep, uint64_t buf_pa, uint32_t len)
{
  dwc3_trb_t *trb;
  uint64_t    trb_pa;
  uint32_t    res = 0U;

  if ((g_dwc3_ready == 0U) || (phy_ep < 2U) || (phy_ep >= DWC3_MAX_PHY_EPS)) {
    return 0;
  }
  if ((g_eps[phy_ep].enabled == 0U) || (g_eps[phy_ep].busy != 0U)) {
    return 0;
  }

  trb       = &g_ep_trb[phy_ep];
  trb_pa    = (uint64_t)(uintptr_t)trb;
  trb->bpl  = (uint32_t)(buf_pa & 0xFFFFFFFFULL);
  trb->bph  = (uint32_t)(buf_pa >> 32);
  trb->size = len & 0x00FFFFFFU;
  trb->ctrl = DWC3_TRBCTL_NORMAL | DWC3_TRB_HWO | DWC3_TRB_LST | DWC3_TRB_IOC;
  __asm__ volatile ("dsb sy" : : : "memory");

  g_eps[phy_ep].busy    = 1U;
  g_eps[phy_ep].req_len = len;
  if (!dwc3_send_ep_cmd (phy_ep, DWC3_DEPCMD_STARTXFER, (uint32_t)(trb_pa >> 32), (uint32_t)(trb_pa & 0xFFFFFFFFULL),
                         0U, &res)) {
    g_eps[phy_ep].busy = 0U;
    return 0;
  }

  g_eps[phy_ep].rsc_idx = (uint8_t)((res >> DWC3_DEPCMD_PARAM_SHIFT) & DWC3_DEPCMD_RSC_MASK);
  return 1;
}

uint32_t
dwc3_dev_get_speed (void)
{
  return g_dwc3_speed;
}

int
dwc3_dev_is_ready (void)
{
  return (g_dwc3_ready != 0U);
}

void
dwc3_dev_set_irq_mask (int masked)
{
  uint32_t val;

  if (g_dwc3_ready == 0U) {
    return;
  }

  val = DWC3_EVT_BUF_SIZE | (masked ? DWC3_GEVNTSIZ_INTMASK : 0U);
  dwc3_wr32 (DWC3_GEVNTSIZ0, val);
}

uint32_t
dwc3_dev_poll (void)
{
  uint32_t total = 0U;
  uint32_t cnt;

  if (g_dwc3_ready == 0U) {
    return 0U;
  }

  while (total < 64U) {
    cnt = dwc3_rd32 (DWC3_GEVNTCOUNT0) & 0xFFFFU;
    if (cnt < 4U) {
      break;
    }

    __asm__ volatile ("dsb ld" : : : "memory");
    while ((cnt >= 4U) && (total < 64U)) {
      uint32_t evt = g_evt_buf[g_evt_pos >> 2];

      g_evt_pos = (g_evt_pos + 4U) & (DWC3_EVT_BUF_SIZE - 1U);
      dwc3_wr32 (DWC3_GEVNTCOUNT0, 4U);
      cnt -= 4U;
      total++;

      if ((evt & 1U) != 0U) {
        /* Device-Specific Event */
        uint32_t devt = (evt >> 8) & 0xFU;
        if (devt == DWC3_DEVT_USBRST) {
          dwc3_dev_set_address (0U);
          dwc3_dev_ep_disable_all_non_ep0 ();
          if (g_ep0_state != EP0_STATE_SETUP) {
            if (g_eps[1].busy != 0U) {
              (void)dwc3_send_ep_cmd (1U,
                                      DWC3_DEPCMD_ENDXFER | DWC3_DEPCMD_HIPRI_FORCERM |
                                        ((uint32_t)g_eps[1].rsc_idx << DWC3_DEPCMD_PARAM_SHIFT),
                                      0U, 0U, 0U, 0);
              g_eps[1].busy = 0U;
            }
            if (g_eps[0].busy != 0U) {
              (void)dwc3_send_ep_cmd (0U,
                                      DWC3_DEPCMD_ENDXFER | DWC3_DEPCMD_HIPRI_FORCERM |
                                        ((uint32_t)g_eps[0].rsc_idx << DWC3_DEPCMD_PARAM_SHIFT),
                                      0U, 0U, 0U, 0);
              g_eps[0].busy = 0U;
            }
            g_ep0_state = EP0_STATE_SETUP;
          }
          usb_cdc_on_reset ();
        } else if (devt == DWC3_DEVT_CONNECTDONE) {
          uint32_t dsts = dwc3_rd32 (DWC3_DSTS);
          g_dwc3_speed  = dsts & DWC3_DSTS_SPD_MASK;
          (void)dwc3_config_ep0 (DWC3_DEPCFG_ACTION_MOD, DWC3_EP0_MPS);
          usb_cdc_on_connect (g_dwc3_speed);
          if (g_eps[0].busy == 0U) {
            dwc3_ep0_arm_setup ();
          }
        } else if (devt == DWC3_DEVT_DISCONN) {
          dwc3_dev_ep_disable_all_non_ep0 ();
          usb_cdc_on_reset ();
        }
      } else {
        /* Endpoint-Specific Event */
        uint8_t  phy_ep     = (uint8_t)((evt >> 1) & 0x1FU);
        uint32_t evt_type   = (evt >> 6) & 0xFU;
        uint32_t evt_status = (evt >> 12) & 0xFU;

        if (phy_ep <= 1U) {
          dwc3_handle_ep0_event (phy_ep, evt_type, evt_status);
        } else if ((phy_ep < DWC3_MAX_PHY_EPS) && (evt_type == DWC3_DEPEVT_XFERCOMPLETE)) {
          uint32_t rem  = g_ep_trb[phy_ep].size & 0x00FFFFFFU;
          uint32_t xfer = (g_eps[phy_ep].req_len >= rem) ? (g_eps[phy_ep].req_len - rem) : 0U;

          g_eps[phy_ep].busy = 0U;
          usb_cdc_on_xfer_complete (phy_ep, xfer);
        }
      }
    }
  }

  return total;
}

int
dwc3_dev_init (const ac_monitor_handoff_t *handoff)
{
  uint32_t snpsid;
  uint32_t hwparams3;
  uint32_t gctl;
  uint32_t phy2;
  uint32_t pipe3;
  uint32_t dcfg;
  uint32_t timeout;
  uint64_t evt_pa;
  uint32_t i;

  g_dwc3_base  = 0ULL;
  g_dwc3_ready = 0U;
  g_evt_pos    = 0U;

  if ((handoff == 0) || ((handoff->UsbDbgFlags & AC_MONITOR_USBDBG_FLAG_ENABLED) == 0U) ||
      (handoff->UsbDbgBase == 0ULL)) {
    return 0;
  }

  for (i = 0U; i < DWC3_MAX_PHY_EPS; i++) {
    g_eps[i].enabled = 0U;
    g_eps[i].busy    = 0U;
    g_eps[i].rsc_idx = 0U;
    g_eps[i].mps     = 0U;
    g_eps[i].req_len = 0U;
  }

  /* 1. Execute optional platform MMIO init sequence (clocks / HS PHY / resets). */
  dwc3_run_init_ops (handoff->UsbDbgInitOpsPhys, handoff->UsbDbgInitOpsCount);

  /* 2. Bind EL2-private identity SMMUv2 Context Bank if configured. */
  if (handoff->UsbDbgSmmuBase != 0ULL) {
    if (!el2_smmu_bind_identity (handoff->UsbDbgSmmuBase, handoff->UsbDbgStreamId)) {
      uart_puts ("[A64CoreMonitor] DWC3 USB debug aborted: SMMU bind failed\n");
      return 0;
    }
  }

  /* 3. Optional Qualcomm QSCRATCH UTMI clock select + VBUS/Session override for USB2-only Device Mode. */
  if ((handoff->UsbDbgWrapperBase != 0ULL) && ((handoff->UsbDbgFlags & AC_MONITOR_USBDBG_FLAG_QCOM_VBUS) != 0U)) {
    uint64_t wrap = handoff->UsbDbgWrapperBase;
    uint32_t gen  = phys_rd32 (wrap + QSCRATCH_GENERAL_CFG);

    phys_wr32 (wrap + QSCRATCH_GENERAL_CFG, gen | QSCRATCH_UTMI_CLK_DIS);
    el2_delay_us (100U);
    gen = phys_rd32 (wrap + QSCRATCH_GENERAL_CFG);
    phys_wr32 (wrap + QSCRATCH_GENERAL_CFG, gen | QSCRATCH_UTMI_CLK_SEL | QSCRATCH_PIPE3_PHYSTS_SW);
    el2_delay_us (100U);
    gen = phys_rd32 (wrap + QSCRATCH_GENERAL_CFG);
    phys_wr32 (wrap + QSCRATCH_GENERAL_CFG, gen & ~QSCRATCH_UTMI_CLK_DIS);
    el2_delay_us (100U);

    phys_wr32 (wrap + QSCRATCH_HS_PHY_CTRL,
               phys_rd32 (wrap + QSCRATCH_HS_PHY_CTRL) | QSCRATCH_OTG_VBUS_VALID | QSCRATCH_SW_SESSVLD_SEL);
    el2_delay_us (50U);
  }

  g_dwc3_base = handoff->UsbDbgBase;
  snpsid      = dwc3_rd32 (DWC3_GSNPSID);
  if ((snpsid == 0U) || (snpsid == 0xFFFFFFFFU)) {
    uart_puts ("[A64CoreMonitor] DWC3 USB debug: invalid GSNPSID\n");
    g_dwc3_base = 0ULL;
    return 0;
  }

  hwparams3    = dwc3_rd32 (DWC3_GHWPARAMS3);
  g_num_in_eps = (hwparams3 >> 18) & 0x1FU;
  if (g_num_in_eps < 2U) {
    g_num_in_eps = 4U;
  }

  /* 4. Select Device Mode and keep PHYs awake before Device Core Soft Reset (Synopsys Databook §8.1.1). */
  gctl = dwc3_rd32 (DWC3_GCTL);
  gctl &= ~(DWC3_GCTL_PRTCAP_MASK | DWC3_GCTL_CORESOFTRST);
  gctl |= DWC3_GCTL_PRTCAP_DEV | DWC3_GCTL_DSBLCLKGTNG;
  dwc3_wr32 (DWC3_GCTL, gctl);

  phy2 = dwc3_rd32 (DWC3_GUSB2PHYCFG0);
  phy2 &= ~(DWC3_GUSB2_SUSPHY | DWC3_GUSB2_ENBLSLPM);
  dwc3_wr32 (DWC3_GUSB2PHYCFG0, phy2);

  pipe3 = dwc3_rd32 (DWC3_GUSB3PIPECTL0);
  pipe3 &= ~DWC3_GUSB3_SUSPHY;
  dwc3_wr32 (DWC3_GUSB3PIPECTL0, pipe3);

  dwc3_wr32 (DWC3_DCTL, DWC3_DCTL_CSFTRST);
  for (timeout = 0U; timeout < 100000U; timeout++) {
    if ((dwc3_rd32 (DWC3_DCTL) & DWC3_DCTL_CSFTRST) == 0U) {
      break;
    }
    el2_delay_us (10U);
  }

  /* 5. Re-apply Global Control & PHY flags after CSFTRST. */
  gctl = dwc3_rd32 (DWC3_GCTL);
  gctl &= ~(DWC3_GCTL_PRTCAP_MASK | DWC3_GCTL_CORESOFTRST);
  gctl |= DWC3_GCTL_PRTCAP_DEV | DWC3_GCTL_DSBLCLKGTNG;
  dwc3_wr32 (DWC3_GCTL, gctl);

  phy2 = dwc3_rd32 (DWC3_GUSB2PHYCFG0);
  phy2 &= ~(DWC3_GUSB2_SUSPHY | DWC3_GUSB2_ENBLSLPM);
  dwc3_wr32 (DWC3_GUSB2PHYCFG0, phy2);

  pipe3 = dwc3_rd32 (DWC3_GUSB3PIPECTL0);
  pipe3 &= ~DWC3_GUSB3_SUSPHY;
  dwc3_wr32 (DWC3_GUSB3PIPECTL0, pipe3);

  /* 6. Clean any residual cache lines on EL2 DMA buffers and program Event Buffer 0. */
  clean_inv_dma (g_evt_buf, sizeof (g_evt_buf));
  clean_inv_dma (g_ep_trb, sizeof (g_ep_trb));
  clean_inv_dma (g_ep0_setup_buf, sizeof (g_ep0_setup_buf));
  clean_inv_dma (g_ep0_data_buf, sizeof (g_ep0_data_buf));

  evt_pa = (uint64_t)(uintptr_t)g_evt_buf;
  dwc3_wr32 (DWC3_GEVNTADRLO0, (uint32_t)(evt_pa & 0xFFFFFFFFULL));
  dwc3_wr32 (DWC3_GEVNTADRHI0, (uint32_t)(evt_pa >> 32));
  dwc3_wr32 (DWC3_GEVNTSIZ0, DWC3_EVT_BUF_SIZE);
  dwc3_wr32 (DWC3_GEVNTCOUNT0, 0U);

  /* 7. Configure Device Mode speed (USB 2.0 High-Speed), EP0, and enable events. */
  dcfg = dwc3_rd32 (DWC3_DCFG);
  dcfg &= ~(DWC3_DCFG_DEVSPD_MASK | DWC3_DCFG_DEVADDR_MASK | DWC3_DCFG_NUMP_MASK);
  dcfg |= DWC3_DCFG_DEVSPD_HS | DWC3_DCFG_NUMP (4U);
  dwc3_wr32 (DWC3_DCFG, dcfg);

  if (!dwc3_send_ep_cmd (0U, DWC3_DEPCMD_STARTCFG, 0U, 0U, 0U, 0) ||
      !dwc3_config_ep0 (DWC3_DEPCFG_ACTION_INIT, DWC3_EP0_MPS)) {
    uart_puts ("[A64CoreMonitor] DWC3 USB debug: EP0 config failed\n");
    g_dwc3_base = 0ULL;
    return 0;
  }

  dwc3_wr32 (DWC3_DALEPENA, 0x3U);
  dwc3_wr32 (DWC3_DEVTEN, DWC3_DEVTEN_DISCONN | DWC3_DEVTEN_USBRST | DWC3_DEVTEN_CONNECT);

  g_dwc3_ready = 1U;
  usb_cdc_init ();
  dwc3_ep0_arm_setup ();

  /* 8. Connect D+ pull-up so host enumerates the device. */
  dwc3_wr32 (DWC3_DCTL, dwc3_rd32 (DWC3_DCTL) | DWC3_DCTL_RUN_STOP);

  uart_puts ("[A64CoreMonitor] DWC3 USB2 CDC-ACM online GSNPSID=");
  uart_put_hex64 ((uint64_t)snpsid);
  uart_puts (" inEps=");
  uart_put_hex64 ((uint64_t)g_num_in_eps);
  uart_puts ("\n");
  return 1;
}
