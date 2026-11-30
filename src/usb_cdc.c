/** @file
  Dual-channel USB CDC-ACM (IAD Composite) protocol and ring buffers for EL2.

  Port 0 (Interface 0/1, EP1 Bulk + EP3 Intr): Dedicated GDB RSP channel.
  Port 1 (Interface 2/3, EP2 Bulk + EP4 Intr): Live EL2 log / diagnostic channel.

  Copyright (c) 2026, A64Core Contributors. All rights reserved.
  SPDX-License-Identifier: BSD-3-Clause
**/

#include "monitor.h"

/* Physical endpoint numbers (1:1 with (usb_ep << 1) | dir) */
#define PHY_EP_GDB_OUT 2U /* EP1 OUT (0x01) */
#define PHY_EP_GDB_IN  3U /* EP1 IN  (0x81), TXFIFO 1 */
#define PHY_EP_LOG_OUT 4U /* EP2 OUT (0x02) */
#define PHY_EP_LOG_IN  5U /* EP2 IN  (0x82), TXFIFO 2 */
#define PHY_EP_GDB_INT 7U /* EP3 IN  (0x83), TXFIFO 3 */
#define PHY_EP_LOG_INT 9U /* EP4 IN  (0x84), TXFIFO 4 */

#define EP_TYPE_BULK 2U
#define EP_TYPE_INTR 3U

#define USB_REQ_GET_STATUS        0x00U
#define USB_REQ_CLEAR_FEATURE     0x01U
#define USB_REQ_SET_ADDRESS       0x05U
#define USB_REQ_GET_DESCRIPTOR    0x06U
#define USB_REQ_GET_CONFIGURATION 0x08U
#define USB_REQ_SET_CONFIGURATION 0x09U
#define USB_REQ_GET_INTERFACE     0x0AU
#define USB_REQ_SET_INTERFACE     0x0BU

#define USB_DESC_DEVICE          0x01U
#define USB_DESC_CONFIGURATION   0x02U
#define USB_DESC_STRING          0x03U
#define USB_DESC_DEV_QUALIFIER   0x06U
#define USB_DESC_OTHER_SPEED_CFG 0x07U

/* CDC Class Requests */
#define CDC_REQ_SET_LINE_CODING        0x20U
#define CDC_REQ_GET_LINE_CODING        0x21U
#define CDC_REQ_SET_CONTROL_LINE_STATE 0x22U

#define CDC_TX_RING_SIZE  16384U
#define CDC_RX_RING_SIZE  4096U
#define CDC_DMA_BUF_SIZE  512U
#define CDC_CFG_TOTAL_LEN 141U

typedef struct {
  uint8_t  tx_ring[CDC_TX_RING_SIZE];
  uint32_t tx_head;
  uint32_t tx_tail;
  uint8_t  rx_ring[CDC_RX_RING_SIZE];
  uint32_t rx_head;
  uint32_t rx_tail;
  uint8_t  dtr;
  uint8_t  need_zlp;
  uint8_t  phy_out;
  uint8_t  phy_in;
  uint8_t  line_coding[7];
} cdc_port_t;

/* Aligned DMA packet buffers in Non-Cacheable EL2 .bss.dma for Bulk OUT / Bulk IN on both ports */
static uint8_t g_dma_rx_buf[2][CDC_DMA_BUF_SIZE] __attribute__ ((section (".bss.dma"), aligned (64)));
static uint8_t g_dma_tx_buf[2][CDC_DMA_BUF_SIZE] __attribute__ ((section (".bss.dma"), aligned (64)));

static cdc_port_t     g_ports[2];
static uint8_t        g_usb_configured = 0U;
static uint16_t       g_bulk_mps       = 512U;
static uint8_t        g_ep0_status_buf[2];
static uint8_t        g_ep0_str_buf[96];
static uint8_t        g_pending_line_coding_port = 0U;
static uint32_t       g_cdc_rx_events            = 0U;
static uint32_t       g_cdc_tx_events            = 0U;
static el2_spinlock_t g_cdc_log_lock             = {0U};

/* clang-format off */
static const uint8_t g_dev_desc[18] = {
  18U,          /* bLength */
  0x01U,        /* bDescriptorType: Device */
  0x00U, 0x02U, /* bcdUSB: 2.00 */
  0xEFU,        /* bDeviceClass: Misc (IAD) */
  0x02U,        /* bDeviceSubClass: Common Class */
  0x01U,        /* bDeviceProtocol: IAD */
  64U,          /* bMaxPacketSize0 */
  0x09U, 0x12U, /* idVendor: 0x1209 (generic open-source VID) */
  0x4CU, 0xA6U, /* idProduct: 0xA64C */
  0x00U, 0x01U, /* bcdDevice: 1.00 */
  1U,           /* iManufacturer */
  2U,           /* iProduct */
  3U,           /* iSerialNumber */
  1U,           /* bNumConfigurations */
};

static const uint8_t g_dev_qual_desc[10] = {
  10U,          /* bLength */
  0x06U,        /* bDescriptorType: Device Qualifier */
  0x00U, 0x02U, /* bcdUSB: 2.00 */
  0xEFU,        /* bDeviceClass */
  0x02U,        /* bDeviceSubClass */
  0x01U,        /* bDeviceProtocol */
  64U,          /* bMaxPacketSize0 */
  1U,           /* bNumConfigurations */
  0U,           /* bReserved */
};

/* Offsets of the four Bulk wMaxPacketSize fields inside g_cfg_desc */
#define CFG_OFF_GDB_OUT_MPS 65U
#define CFG_OFF_GDB_IN_MPS  72U
#define CFG_OFF_LOG_OUT_MPS 131U
#define CFG_OFF_LOG_IN_MPS  138U

static uint8_t g_cfg_desc[CDC_CFG_TOTAL_LEN] = {
  /* Configuration Descriptor (9 bytes) */
  9U, 0x02U, CDC_CFG_TOTAL_LEN, 0x00U, 4U, 1U, 0U, 0xC0U, 50U,

  /* --- Function 0: GDB RSP CDC-ACM (Interfaces 0 & 1, 66 bytes) --- */
  /* IAD (8 bytes) */
  8U, 0x0BU, 0U, 2U, 0x02U, 0x02U, 0x00U, 4U,
  /* Interface 0: CDC Control (9 bytes) */
  9U, 0x04U, 0U, 0U, 1U, 0x02U, 0x02U, 0x00U, 4U,
  /* CDC Header Functional (5 bytes) */
  5U, 0x24U, 0x00U, 0x10U, 0x01U,
  /* CDC Call Management (5 bytes): data interface = 1 */
  5U, 0x24U, 0x01U, 0x00U, 1U,
  /* CDC ACM Functional (4 bytes): supports Line Coding & Control Line State */
  4U, 0x24U, 0x02U, 0x02U,
  /* CDC Union Functional (5 bytes): master = 0, slave = 1 */
  5U, 0x24U, 0x06U, 0U, 1U,
  /* Endpoint EP3 IN: Interrupt Notification (7 bytes) */
  7U, 0x05U, 0x83U, 0x03U, 16U, 0x00U, 9U,
  /* Interface 1: CDC Data (9 bytes) */
  9U, 0x04U, 1U, 0U, 2U, 0x0AU, 0x00U, 0x00U, 0U,
  /* Endpoint EP1 OUT: Bulk (7 bytes) [MPS at 65..66] */
  7U, 0x05U, 0x01U, 0x02U, 0x00U, 0x02U, 0U,
  /* Endpoint EP1 IN: Bulk (7 bytes) [MPS at 72..73] */
  7U, 0x05U, 0x81U, 0x02U, 0x00U, 0x02U, 0U,

  /* --- Function 1: Live Log / Diag CDC-ACM (Interfaces 2 & 3, 66 bytes) --- */
  /* IAD (8 bytes) */
  8U, 0x0BU, 2U, 2U, 0x02U, 0x02U, 0x00U, 5U,
  /* Interface 2: CDC Control (9 bytes) */
  9U, 0x04U, 2U, 0U, 1U, 0x02U, 0x02U, 0x00U, 5U,
  /* CDC Header Functional (5 bytes) */
  5U, 0x24U, 0x00U, 0x10U, 0x01U,
  /* CDC Call Management (5 bytes): data interface = 3 */
  5U, 0x24U, 0x01U, 0x00U, 3U,
  /* CDC ACM Functional (4 bytes) */
  4U, 0x24U, 0x02U, 0x02U,
  /* CDC Union Functional (5 bytes): master = 2, slave = 3 */
  5U, 0x24U, 0x06U, 2U, 3U,
  /* Endpoint EP4 IN: Interrupt Notification (7 bytes) */
  7U, 0x05U, 0x84U, 0x03U, 16U, 0x00U, 9U,
  /* Interface 3: CDC Data (9 bytes) */
  9U, 0x04U, 3U, 0U, 2U, 0x0AU, 0x00U, 0x00U, 0U,
  /* Endpoint EP2 OUT: Bulk (7 bytes) [MPS at 131..132] */
  7U, 0x05U, 0x02U, 0x02U, 0x00U, 0x02U, 0U,
  /* Endpoint EP2 IN: Bulk (7 bytes) [MPS at 138..139] */
  7U, 0x05U, 0x82U, 0x02U, 0x00U, 0x02U, 0U,
};
/* clang-format on */

static void
clean_inv_buf (const void *buf, uint64_t len)
{
  uint64_t addr = ((uint64_t)(uintptr_t)buf) & ~63ULL;
  uint64_t end  = ((uint64_t)(uintptr_t)buf) + len;

  while (addr < end) {
    __asm__ volatile ("dc civac, %0" : : "r"(addr) : "memory");
    addr += 64ULL;
  }
  __asm__ volatile ("dsb sy" : : : "memory");
}

static void
cdc_patch_cfg_mps (uint16_t mps)
{
  uint8_t lo = (uint8_t)(mps & 0xFFU);
  uint8_t hi = (uint8_t)((mps >> 8) & 0xFFU);

  g_cfg_desc[CFG_OFF_GDB_OUT_MPS]      = lo;
  g_cfg_desc[CFG_OFF_GDB_OUT_MPS + 1U] = hi;
  g_cfg_desc[CFG_OFF_GDB_IN_MPS]       = lo;
  g_cfg_desc[CFG_OFF_GDB_IN_MPS + 1U]  = hi;
  g_cfg_desc[CFG_OFF_LOG_OUT_MPS]      = lo;
  g_cfg_desc[CFG_OFF_LOG_OUT_MPS + 1U] = hi;
  g_cfg_desc[CFG_OFF_LOG_IN_MPS]       = lo;
  g_cfg_desc[CFG_OFF_LOG_IN_MPS + 1U]  = hi;
}

static uint32_t
cdc_build_string_desc (uint8_t idx)
{
  const char *s;
  uint32_t    n;
  uint32_t    i;

  if (idx == 0U) {
    g_ep0_str_buf[0] = 4U;
    g_ep0_str_buf[1] = USB_DESC_STRING;
    g_ep0_str_buf[2] = 0x09U;
    g_ep0_str_buf[3] = 0x04U; /* en-US */
    return 4U;
  }

  /* Use switch (PC-relative ADRP/ADD) instead of a pointer table to avoid ABS64 relocs. */
  switch (idx) {
    case 1U:
      s = "A64Core";
      break;
    case 2U:
      s = "A64Core EL2 USB Debug";
      break;
    case 3U:
      s = "A64C01";
      break;
    case 4U:
      s = "A64Core GDB";
      break;
    case 5U:
      s = "A64Core Log";
      break;
    default:
      return 0U;
  }

  n = 0U;
  while ((s[n] != '\0') && (n < 44U)) {
    n++;
  }

  g_ep0_str_buf[0] = (uint8_t)(2U + (n * 2U));
  g_ep0_str_buf[1] = USB_DESC_STRING;
  for (i = 0U; i < n; i++) {
    g_ep0_str_buf[2U + (i * 2U)] = (uint8_t)s[i];
    g_ep0_str_buf[3U + (i * 2U)] = 0U;
  }
  return 2U + (n * 2U);
}

static uint32_t
cdc_tx_avail (const cdc_port_t *p)
{
  return (p->tx_head - p->tx_tail) & (CDC_TX_RING_SIZE - 1U);
}

static void
cdc_arm_rx (uint32_t port)
{
  cdc_port_t *p = &g_ports[port];

  if ((g_usb_configured == 0U) || dwc3_dev_ep_is_busy (p->phy_out)) {
    return;
  }

  (void)dwc3_dev_ep_start_xfer (p->phy_out, (uint64_t)(uintptr_t)g_dma_rx_buf[port], (uint32_t)g_bulk_mps);
}

static void
cdc_kick_tx (uint32_t port)
{
  cdc_port_t *p = &g_ports[port];
  uint32_t    avail;
  uint32_t    chunk;
  uint32_t    i;

  if ((g_usb_configured == 0U) || dwc3_dev_ep_is_busy (p->phy_in)) {
    return;
  }

  /* Port 1 (Live Log) holds boot logs in ring buffer until host terminal opens it (DTR=1). */
  if ((port == USB_CDC_PORT_LOG) && (p->dtr == 0U)) {
    return;
  }

  avail = cdc_tx_avail (p);
  if (avail == 0U) {
    if (p->need_zlp != 0U) {
      p->need_zlp = 0U;
      (void)dwc3_dev_ep_start_xfer (p->phy_in, (uint64_t)(uintptr_t)g_dma_tx_buf[port], 0U);
    }
    return;
  }

  chunk = (avail > (uint32_t)g_bulk_mps) ? (uint32_t)g_bulk_mps : avail;
  if (chunk > CDC_DMA_BUF_SIZE) {
    chunk = CDC_DMA_BUF_SIZE;
  }

  for (i = 0U; i < chunk; i++) {
    g_dma_tx_buf[port][i] = p->tx_ring[p->tx_tail];
    p->tx_tail            = (p->tx_tail + 1U) & (CDC_TX_RING_SIZE - 1U);
  }
  __asm__ volatile ("dsb sy" : : : "memory");

  p->need_zlp = ((chunk == (uint32_t)g_bulk_mps) && (cdc_tx_avail (p) == 0U)) ? 1U : 0U;
  (void)dwc3_dev_ep_start_xfer (p->phy_in, (uint64_t)(uintptr_t)g_dma_tx_buf[port], chunk);
}

static void
cdc_push_tx_byte (uint32_t port, uint8_t b)
{
  cdc_port_t *p    = &g_ports[port];
  uint32_t    next = (p->tx_head + 1U) & (CDC_TX_RING_SIZE - 1U);

  if (next == p->tx_tail) {
    /* Ring full: drop oldest byte so recent logs/packets are preserved. */
    p->tx_tail = (p->tx_tail + 1U) & (CDC_TX_RING_SIZE - 1U);
  }
  p->tx_ring[p->tx_head] = b;
  p->tx_head             = next;
}

static void
cdc_tx_puts (uint32_t port, const char *s)
{
  if (s == 0) {
    return;
  }
  while (*s != '\0') {
    if (*s == '\n') {
      cdc_push_tx_byte (port, (uint8_t)'\r');
    }
    cdc_push_tx_byte (port, (uint8_t)*s++);
  }
  cdc_kick_tx (port);
}

static void
cdc_tx_hex64 (uint32_t port, uint64_t val)
{
  static const char hex[] = "0123456789ABCDEF";
  int               shift;

  cdc_tx_puts (port, "0x");
  for (shift = 60; shift >= 0; shift -= 4) {
    cdc_push_tx_byte (port, (uint8_t)hex[(val >> (unsigned)shift) & 0xFU]);
  }
}

static void
cdc_handle_log_rx (const uint8_t *buf, uint32_t len)
{
  uint32_t i;

  for (i = 0U; i < len; i++) {
    uint8_t ch = buf[i];

    if ((ch == '?') || (ch == 's') || (ch == '\r') || (ch == '\n')) {
      uint64_t cnt;
      __asm__ volatile ("mrs %0, cntpct_el0" : "=r"(cnt));
      cdc_tx_puts (USB_CDC_PORT_LOG, "[A64CoreMonitor] USB2 CDC-ACM alive spd=");
      cdc_tx_hex64 (USB_CDC_PORT_LOG, (uint64_t)dwc3_dev_get_speed ());
      cdc_tx_puts (USB_CDC_PORT_LOG, " rxEvt=");
      cdc_tx_hex64 (USB_CDC_PORT_LOG, (uint64_t)g_cdc_rx_events);
      cdc_tx_puts (USB_CDC_PORT_LOG, " txEvt=");
      cdc_tx_hex64 (USB_CDC_PORT_LOG, (uint64_t)g_cdc_tx_events);
      cdc_tx_puts (USB_CDC_PORT_LOG, " cnt=");
      cdc_tx_hex64 (USB_CDC_PORT_LOG, cnt);
      cdc_tx_puts (USB_CDC_PORT_LOG, "\n");
    }
  }
  cdc_kick_tx (USB_CDC_PORT_LOG);
}

void
usb_cdc_init (void)
{
  uint32_t i;

  g_usb_configured = 0U;
  g_bulk_mps       = 512U;
  g_cdc_rx_events  = 0U;
  g_cdc_tx_events  = 0U;

  clean_inv_buf (g_dma_rx_buf, sizeof (g_dma_rx_buf));
  clean_inv_buf (g_dma_tx_buf, sizeof (g_dma_tx_buf));

  for (i = 0U; i < 2U; i++) {
    /* Preserve any early boot logs already queued into Port 1 tx_ring. */
    g_ports[i].rx_head        = 0U;
    g_ports[i].rx_tail        = 0U;
    g_ports[i].dtr            = 0U;
    g_ports[i].need_zlp       = 0U;
    g_ports[i].phy_out        = (i == 0U) ? PHY_EP_GDB_OUT : PHY_EP_LOG_OUT;
    g_ports[i].phy_in         = (i == 0U) ? PHY_EP_GDB_IN : PHY_EP_LOG_IN;
    g_ports[i].line_coding[0] = 0x00U; /* 115200 bps = 0x0001C200 */
    g_ports[i].line_coding[1] = 0xC2U;
    g_ports[i].line_coding[2] = 0x01U;
    g_ports[i].line_coding[3] = 0x00U;
    g_ports[i].line_coding[4] = 0U; /* 1 stop bit */
    g_ports[i].line_coding[5] = 0U; /* No parity */
    g_ports[i].line_coding[6] = 8U; /* 8 data bits */
  }
}

void
usb_cdc_on_reset (void)
{
  g_usb_configured = 0U;
  g_ports[0].dtr   = 0U;
  g_ports[1].dtr   = 0U;
}

void
usb_cdc_on_connect (uint32_t speed)
{
  g_bulk_mps = (speed == 0U) ? 512U : 64U;
  cdc_patch_cfg_mps (g_bulk_mps);
}

int
usb_cdc_on_setup (const uint8_t setup[8], const uint8_t **resp_out, uint32_t *resp_len_out)
{
  uint8_t  bmReq  = setup[0];
  uint8_t  bReq   = setup[1];
  uint16_t wValue = (uint16_t)setup[2] | ((uint16_t)setup[3] << 8);
  uint16_t wIndex = (uint16_t)setup[4] | ((uint16_t)setup[5] << 8);

  *resp_out     = 0;
  *resp_len_out = 0U;

  if ((bmReq & 0x60U) == 0x00U) {
    /* Standard USB Device / Interface / Endpoint requests */
    if (bReq == USB_REQ_GET_DESCRIPTOR) {
      uint8_t dtype = (uint8_t)(wValue >> 8);
      uint8_t didx  = (uint8_t)(wValue & 0xFFU);

      if (dtype == USB_DESC_DEVICE) {
        *resp_out     = g_dev_desc;
        *resp_len_out = sizeof (g_dev_desc);
        return 1;
      }
      if (dtype == USB_DESC_DEV_QUALIFIER) {
        *resp_out     = g_dev_qual_desc;
        *resp_len_out = sizeof (g_dev_qual_desc);
        return 1;
      }
      if ((dtype == USB_DESC_CONFIGURATION) || (dtype == USB_DESC_OTHER_SPEED_CFG)) {
        g_cfg_desc[1] = dtype;
        *resp_out     = g_cfg_desc;
        *resp_len_out = sizeof (g_cfg_desc);
        return 1;
      }
      if (dtype == USB_DESC_STRING) {
        uint32_t slen = cdc_build_string_desc (didx);
        if (slen == 0U) {
          return 0;
        }
        *resp_out     = g_ep0_str_buf;
        *resp_len_out = slen;
        return 1;
      }
      return 0;
    }

    if (bReq == USB_REQ_SET_ADDRESS) {
      dwc3_dev_set_address ((uint8_t)(wValue & 0x7FU));
      return 1;
    }

    if (bReq == USB_REQ_SET_CONFIGURATION) {
      uint8_t cfg = (uint8_t)(wValue & 0xFFU);

      dwc3_dev_ep_disable_all_non_ep0 ();
      g_usb_configured = 0U;
      if (cfg == 1U) {
        if (dwc3_dev_ep_enable (PHY_EP_GDB_OUT, EP_TYPE_BULK, g_bulk_mps, 0U) &&
            dwc3_dev_ep_enable (PHY_EP_GDB_IN, EP_TYPE_BULK, g_bulk_mps, 1U) &&
            dwc3_dev_ep_enable (PHY_EP_LOG_OUT, EP_TYPE_BULK, g_bulk_mps, 0U) &&
            dwc3_dev_ep_enable (PHY_EP_LOG_IN, EP_TYPE_BULK, g_bulk_mps, 2U) &&
            dwc3_dev_ep_enable (PHY_EP_GDB_INT, EP_TYPE_INTR, 16U, 3U) &&
            dwc3_dev_ep_enable (PHY_EP_LOG_INT, EP_TYPE_INTR, 16U, 4U)) {
          g_usb_configured = 1U;
          cdc_arm_rx (USB_CDC_PORT_GDB);
          cdc_arm_rx (USB_CDC_PORT_LOG);
          cdc_kick_tx (USB_CDC_PORT_GDB);
          cdc_kick_tx (USB_CDC_PORT_LOG);
        } else {
          return 0;
        }
      }
      return 1;
    }

    if (bReq == USB_REQ_GET_CONFIGURATION) {
      g_ep0_status_buf[0] = g_usb_configured;
      *resp_out           = g_ep0_status_buf;
      *resp_len_out       = 1U;
      return 1;
    }

    if (bReq == USB_REQ_GET_STATUS) {
      g_ep0_status_buf[0] = ((bmReq & 0x1FU) == 0U) ? 0x01U : 0x00U; /* Self-powered */
      g_ep0_status_buf[1] = 0x00U;
      *resp_out           = g_ep0_status_buf;
      *resp_len_out       = 2U;
      return 1;
    }

    if ((bReq == USB_REQ_GET_INTERFACE) || (bReq == USB_REQ_SET_INTERFACE) || (bReq == USB_REQ_CLEAR_FEATURE)) {
      if (bReq == USB_REQ_GET_INTERFACE) {
        g_ep0_status_buf[0] = 0U;
        *resp_out           = g_ep0_status_buf;
        *resp_len_out       = 1U;
      }
      return 1;
    }

    return 0;
  }

  if ((bmReq & 0x60U) == 0x20U) {
    /* CDC-ACM Class Interface Requests */
    uint32_t port = (wIndex >= 2U) ? USB_CDC_PORT_LOG : USB_CDC_PORT_GDB;

    if (bReq == CDC_REQ_SET_LINE_CODING) {
      g_pending_line_coding_port = (uint8_t)port;
      return 1;
    }
    if (bReq == CDC_REQ_GET_LINE_CODING) {
      *resp_out     = g_ports[port].line_coding;
      *resp_len_out = 7U;
      return 1;
    }
    if (bReq == CDC_REQ_SET_CONTROL_LINE_STATE) {
      g_ports[port].dtr = (uint8_t)(wValue & 1U);
      if (g_ports[port].dtr != 0U) {
        cdc_kick_tx (port);
      }
      return 1;
    }
    return 0;
  }

  return 0;
}

void
usb_cdc_on_ep0_out_data (const uint8_t *data, uint32_t len)
{
  uint32_t port = (g_pending_line_coding_port < 2U) ? (uint32_t)g_pending_line_coding_port : 0U;
  uint32_t i;

  if (len >= 7U) {
    for (i = 0U; i < 7U; i++) {
      g_ports[port].line_coding[i] = data[i];
    }
  }
}

void
usb_cdc_on_xfer_complete (uint8_t phy_ep, uint32_t bytes_transferred)
{
  if ((phy_ep == PHY_EP_GDB_OUT) || (phy_ep == PHY_EP_LOG_OUT)) {
    uint32_t port = (phy_ep == PHY_EP_GDB_OUT) ? USB_CDC_PORT_GDB : USB_CDC_PORT_LOG;

    g_cdc_rx_events++;
    __asm__ volatile ("dsb ld" : : : "memory");
    if (bytes_transferred > 0U) {
      cdc_port_t *p = &g_ports[port];
      uint32_t    i;
      uint32_t    n = (bytes_transferred <= CDC_DMA_BUF_SIZE) ? bytes_transferred : CDC_DMA_BUF_SIZE;

      for (i = 0U; i < n; i++) {
        uint32_t next = (p->rx_head + 1U) & (CDC_RX_RING_SIZE - 1U);
        if (next != p->rx_tail) {
          p->rx_ring[p->rx_head] = g_dma_rx_buf[port][i];
          p->rx_head             = next;
        }
      }

      if (port == USB_CDC_PORT_LOG) {
        cdc_handle_log_rx (g_dma_rx_buf[port], n);
      }
    }

    cdc_arm_rx (port);
  } else if ((phy_ep == PHY_EP_GDB_IN) || (phy_ep == PHY_EP_LOG_IN)) {
    uint32_t port = (phy_ep == PHY_EP_GDB_IN) ? USB_CDC_PORT_GDB : USB_CDC_PORT_LOG;

    g_cdc_tx_events++;
    cdc_kick_tx (port);
  }
}

void
usb_cdc_log_putc (char ch)
{
  uint32_t cpu_idx = monitor_current_cpu ()->cpu_idx;
  int      kick    = 0;

  el2_spin_lock (&g_cdc_log_lock);
  cdc_push_tx_byte (USB_CDC_PORT_LOG, (uint8_t)ch);
  if ((cpu_idx == 0U) && ((ch == '\n') || (cdc_tx_avail (&g_ports[USB_CDC_PORT_LOG]) >= 256U))) {
    kick = 1;
  }
  el2_spin_unlock (&g_cdc_log_lock);

  if (kick) {
    cdc_kick_tx (USB_CDC_PORT_LOG);
  }
}

int
usb_cdc_is_configured (void)
{
  return (g_usb_configured != 0U);
}

int
usb_cdc_gdb_has_data (void)
{
  const cdc_port_t *p = &g_ports[USB_CDC_PORT_GDB];

  return (p->rx_head != p->rx_tail);
}

int
usb_cdc_gdb_peek (void)
{
  const cdc_port_t *p = &g_ports[USB_CDC_PORT_GDB];

  if (p->rx_head == p->rx_tail) {
    return -1;
  }
  return (int)p->rx_ring[p->rx_tail];
}

int
usb_cdc_gdb_getc_nonblock (void)
{
  cdc_port_t *p = &g_ports[USB_CDC_PORT_GDB];
  uint8_t     ch;

  if (p->rx_head == p->rx_tail) {
    return -1;
  }

  ch         = p->rx_ring[p->rx_tail];
  p->rx_tail = (p->rx_tail + 1U) & (CDC_RX_RING_SIZE - 1U);
  return (int)ch;
}

uint8_t
usb_cdc_gdb_getc (void)
{
  for (;;) {
    int ch = usb_cdc_gdb_getc_nonblock ();
    if (ch >= 0) {
      return (uint8_t)ch;
    }
    (void)dwc3_dev_poll ();
  }
}

void
usb_cdc_gdb_putc (uint8_t ch)
{
  cdc_port_t *p    = &g_ports[USB_CDC_PORT_GDB];
  uint32_t    next = (p->tx_head + 1U) & (CDC_TX_RING_SIZE - 1U);

  if (next == p->tx_tail) {
    usb_cdc_gdb_flush ();
  }

  p->tx_ring[p->tx_head] = ch;
  p->tx_head             = (p->tx_head + 1U) & (CDC_TX_RING_SIZE - 1U);
}

void
usb_cdc_gdb_write (const uint8_t *buf, uint32_t len)
{
  uint32_t i;

  for (i = 0U; i < len; i++) {
    usb_cdc_gdb_putc (buf[i]);
  }
}

void
usb_cdc_gdb_flush (void)
{
  cdc_port_t *p = &g_ports[USB_CDC_PORT_GDB];
  uint32_t    spins;

  cdc_kick_tx (USB_CDC_PORT_GDB);

  /* Drain pending TX bytes and ZLP with a bounded timeout in case host disconnects. */
  for (spins = 0U; spins < 500000U; spins++) {
    (void)dwc3_dev_poll ();
    if (g_usb_configured == 0U) {
      break;
    }
    if ((cdc_tx_avail (p) == 0U) && (p->need_zlp == 0U) && !dwc3_dev_ep_is_busy (p->phy_in)) {
      break;
    }
    if (!dwc3_dev_ep_is_busy (p->phy_in)) {
      cdc_kick_tx (USB_CDC_PORT_GDB);
    }
    el2_delay_us (5U);
  }
}

void
usb_cdc_get_stats (uint32_t *rx_evts, uint32_t *tx_evts)
{
  if (rx_evts != 0) {
    *rx_evts = g_cdc_rx_events;
  }
  if (tx_evts != 0) {
    *tx_evts = g_cdc_tx_events;
  }
}
