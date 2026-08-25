// SPDX-License-Identifier: GPL-2.0
/*
 * lw_can — SocketCAN driver for the LW USB CAN-FD module.
 *
 * Data path:
 *   RX  — a bulk-IN URB streams COBS-framed packets; a byte-wise assembler collects
 *         bytes up to each 0x00 delimiter, COBS-decodes the frame, validates CRC, and
 *         dispatches frames, bus-error events and transmit confirmations.
 *   TX  — ndo_start_xmit builds a packet (header + payload + crc), COBS-encodes it
 *         with a trailing 0x00 delimiter, stores the skb in an echo slot and tags the
 *         packet with that slot as the cookie, then submits a bulk-OUT URB. The echo
 *         is completed when the device returns a matching TX_EVENT.
 *
 * Author: Leo Walker
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/usb.h>
#include <linux/netdevice.h>
#include <linux/ethtool.h>
#include <linux/crc32.h>
#include <linux/workqueue.h>

#include <linux/can.h>
#include <linux/can/dev.h>
#include <linux/can/error.h>
#include <linux/can/length.h>
#include <linux/can/skb.h>

#include "lw_can_protocol.h"

#define LW_CAN_MAX_TX_URBS  10  /* == echo_skb_max passed to alloc_candev() */
#define LW_CAN_RX_BUFFER_SZ 512

/* Per-transmit context. echo_index doubles as the echo-skb slot; ==
 * LW_CAN_MAX_TX_URBS marks the slot free. */
struct lw_can_tx_context {
	struct lw_can *priv;
	u32 echo_index;
};

struct lw_can {
	struct can_priv    can; /* MUST be first — alloc_candev()/netdev_priv() */
	struct usb_device *udev;
	struct net_device *netdev;
	__u8 ep_in;             /* bulk IN  endpoint address (device -> host) */
	__u8 ep_out;            /* bulk OUT endpoint address (host -> device) */

	struct usb_anchor rx_submitted;
	struct usb_anchor tx_submitted;

	/* Re-arms the RX URB after a transient resubmit/alloc failure so a momentary
	 * error (e.g. -ENOMEM during a bus-error flood) does not kill RX until the
	 * interface is restarted. rx_stopping tells the worker to stop self-rescheduling
	 * during teardown. */
	struct delayed_work rx_rearm_work;
	bool rx_stopping;

	/* RX byte-stream assembler (single RX URB, so no locking needed). Collects
	 * COBS-encoded bytes up to the next 0x00 delimiter. */
	u8   rx_enc[LW_CAN_MAX_ENCODED];
	u32  rx_enc_len;
	bool rx_overflow;

	struct lw_can_tx_context tx_contexts[LW_CAN_MAX_TX_URBS];
	spinlock_t tx_ctx_lock;

	char fw_version[16];    /* from GET_STATUS at probe; for ethtool -i */

	/* Transmit-confirmation tallies, dumped on TX timeout. A stalled TX queue means echo
	 * slots stopped being released, and these say why without needing a bus capture:
	 * whether confirmations arrived at all, and if so why they did not match. */
	u32 n_tx_event;           /* LW_CAN_MSG_TX_EVENT packets received */
	u32 n_tx_event_done;      /* completed an echo slot */
	u32 n_tx_event_unmatched; /* device had no matching request (cookie 0) */
	u32 n_tx_event_stale;     /* echo slot already freed */
};

/*
 * Bit-timing limits. The kernel computes brp/seg/sjw from the requested bitrate,
 * LW_CAN_CLOCK_HZ and these constants, then hands us the segments to program.
 *
 * Nominal (CINBTCFG): TSEG1 <= 256, TSEG2 <= 128, SJW <= 128, BRP <= 256.
 * Data    (CIDBTCFG): TSEG1 <= 32,  TSEG2 <= 16,  SJW <= 16,  BRP <= 256.
 */
static const struct can_bittiming_const lw_can_bittiming_const = {
	.name      = KBUILD_MODNAME,
	.tseg1_min = 2,
	.tseg1_max = 256,
	.tseg2_min = 1,
	.tseg2_max = 128,
	.sjw_max   = 128,
	.brp_min   = 1,
	.brp_max   = 256,
	.brp_inc   = 1,
};

static const struct can_bittiming_const lw_can_data_bittiming_const = {
	.name      = KBUILD_MODNAME,
	.tseg1_min = 1,
	.tseg1_max = 32,
	.tseg2_min = 1,
	.tseg2_max = 16,
	.sjw_max   = 16,
	.brp_min   = 1,
	.brp_max   = 256,
	.brp_inc   = 1,
};

/* CRC-32 (IEEE 802.3) over the decoded header+payload, matching the firmware. */
static u32 lw_can_crc(const u8 *buf, size_t len)
{
	return crc32_le(~0u, buf, len) ^ ~0u;
}

/* ---- COBS framing -------------------------------------------------------- */

/* Encode src into dst (no 0x00 bytes); caller appends the 0x00 delimiter. dst
 * must hold at least LW_CAN_MAX_ENCODED bytes. Returns the encoded length. */
static size_t lw_can_cobs_encode(const u8 *src, size_t len, u8 *dst)
{
	size_t read_idx = 0, write_idx = 1, code_idx = 0;
	u8 code = 1;

	while (read_idx < len) {
		if (src[read_idx] == 0) {
			dst[code_idx] = code;
			code = 1;
			code_idx = write_idx++;
			read_idx++;
		} else {
			dst[write_idx++] = src[read_idx++];
			if (++code == 0xFF) {
				dst[code_idx] = code;
				code = 1;
				code_idx = write_idx++;
			}
		}
	}
	dst[code_idx] = code;
	return write_idx;
}

/* Decode src (delimiter already stripped) into dst. Returns the decoded length,
 * or 0 if src is malformed (embedded zero or truncated run). */
static size_t lw_can_cobs_decode(const u8 *src, size_t len, u8 *dst)
{
	size_t read_idx = 0, write_idx = 0;

	while (read_idx < len) {
		u8 i, code = src[read_idx];

		if (code == 0)
			return 0;
		read_idx++;
		for (i = 1; i < code; i++) {
			if (read_idx >= len)
				return 0;
			dst[write_idx++] = src[read_idx++];
		}
		if (code != 0xFF && read_idx < len)
			dst[write_idx++] = 0;
	}
	return write_idx;
}

/* ---- Control transfers --------------------------------------------------- */

static int lw_can_ctrl(struct lw_can *priv, __u8 request, __u16 value,
		       const void *data, __u16 size)
{
	return usb_control_msg_send(priv->udev, 0, request,
				    USB_DIR_OUT | USB_TYPE_VENDOR | USB_RECIP_DEVICE,
				    value, 0, data, size, 1000, GFP_KERNEL);
}

static int lw_can_get_status(struct lw_can *priv, struct lw_can_status *status)
{
	return usb_control_msg_recv(priv->udev, 0, LW_CAN_REQ_GET_STATUS,
				    USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_DEVICE,
				    0, 0, status, sizeof(*status), 1000, GFP_KERNEL);
}

/*
 * Send register-level bit-timing segments to the device. The MCP251xFD encodes
 * the (actual-1) form itself; we forward the kernel-computed time-quanta counts.
 * tseg1 carries prop_seg + phase_seg1 (the controller has no separate prop seg).
 */
static int lw_can_send_bittiming(struct lw_can *priv, __u8 request,
				 const struct can_bittiming *bt)
{
	struct lw_can_bittiming payload = {
		.brp   = cpu_to_le16(bt->brp),
		.tseg1 = cpu_to_le16(bt->prop_seg + bt->phase_seg1),
		.tseg2 = bt->phase_seg2,
		.sjw   = bt->sjw,
	};

	return lw_can_ctrl(priv, request, 0, &payload, sizeof(payload));
}

static int lw_can_set_bittiming(struct net_device *netdev)
{
	struct lw_can *priv = netdev_priv(netdev);

	return lw_can_send_bittiming(priv, LW_CAN_REQ_SET_BITTIMING,
				     &priv->can.bittiming);
}

static int lw_can_set_data_bittiming(struct net_device *netdev)
{
	struct lw_can *priv = netdev_priv(netdev);

	return lw_can_send_bittiming(priv, LW_CAN_REQ_SET_DATA_BITTIMING,
				     &priv->can.fd.data_bittiming);
}

/* ---- TX context pool ----------------------------------------------------- */

static void lw_can_init_tx_contexts(struct lw_can *priv)
{
	int i;

	spin_lock_init(&priv->tx_ctx_lock);
	for (i = 0; i < LW_CAN_MAX_TX_URBS; i++) {
		priv->tx_contexts[i].priv = priv;
		priv->tx_contexts[i].echo_index = LW_CAN_MAX_TX_URBS; /* free */
	}
}

/*
 * Claim a free transmit context, stopping the queue when this claim takes the last one.
 * The stop happens under the same lock that hands contexts out, so a completion running
 * concurrently cannot wake the queue between the claim and the stop and leave it stopped
 * with slots free.
 */
static struct lw_can_tx_context *lw_can_get_tx_context(struct lw_can *priv)
{
	struct lw_can_tx_context *ctx = NULL;
	unsigned long flags;
	int i, spare = 0;

	spin_lock_irqsave(&priv->tx_ctx_lock, flags);
	for (i = 0; i < LW_CAN_MAX_TX_URBS; i++) {
		if (priv->tx_contexts[i].echo_index != LW_CAN_MAX_TX_URBS)
			continue;
		if (ctx) {
			spare++;   /* one spare is enough to know the queue can stay open */
			break;
		}
		priv->tx_contexts[i].echo_index = i;
		ctx = &priv->tx_contexts[i];
	}
	if (ctx && !spare)
		netif_stop_queue(priv->netdev);
	spin_unlock_irqrestore(&priv->tx_ctx_lock, flags);
	return ctx;
}

/* Release a context and wake the queue. The wake follows the release, so a claim racing
 * with it either sees the free slot or is woken by this. */
static void lw_can_put_tx_context(struct lw_can_tx_context *ctx)
{
	struct lw_can *priv = ctx->priv;
	unsigned long flags;

	spin_lock_irqsave(&priv->tx_ctx_lock, flags);
	ctx->echo_index = LW_CAN_MAX_TX_URBS;
	spin_unlock_irqrestore(&priv->tx_ctx_lock, flags);

	netif_wake_queue(priv->netdev);
}

/* Free echo skbs for frames delivered but never confirmed (e.g. on close). */
static void lw_can_flush_tx_contexts(struct lw_can *priv)
{
	unsigned long flags;
	int i;

	spin_lock_irqsave(&priv->tx_ctx_lock, flags);
	for (i = 0; i < LW_CAN_MAX_TX_URBS; i++) {
		if (priv->tx_contexts[i].echo_index != LW_CAN_MAX_TX_URBS) {
			can_free_echo_skb(priv->netdev, i, NULL);
			priv->tx_contexts[i].echo_index = LW_CAN_MAX_TX_URBS;
		}
	}
	spin_unlock_irqrestore(&priv->tx_ctx_lock, flags);
}

/* ---- RX path ------------------------------------------------------------- */

static void lw_can_rx_frame(struct lw_can *priv, const u8 *payload, u16 payload_len)
{
	struct net_device *netdev = priv->netdev;
	struct lw_can_frame_wire f;
	struct sk_buff *skb;
	struct canfd_frame *cfd;
	struct can_frame *cf;
	u8 wire_data_len;
	bool rtr, fd, eff;
	u32 can_id;
	u8 len;

	if (payload_len < LW_CAN_FRAME_HEADER_SIZE)
		return;
	wire_data_len = payload_len - LW_CAN_FRAME_HEADER_SIZE;
	if (wire_data_len > LW_CAN_MAX_DATA)
		return;

	/* Copy the fixed header and the present data bytes; zero the remainder so a
	 * skb len derived from dlc never exposes stale stack data. */
	memset(&f, 0, sizeof(f));
	memcpy(&f, payload, LW_CAN_FRAME_HEADER_SIZE);
	memcpy(f.data, payload + LW_CAN_FRAME_HEADER_SIZE, wire_data_len);

	rtr = f.flags & LW_CAN_FLAG_RTR;          /* classic-only remote request */
	fd = (f.flags & LW_CAN_FLAG_FDF) && !rtr;
	eff = f.flags & LW_CAN_FLAG_EFF;
	can_id = le32_to_cpu(f.id) | (eff ? CAN_EFF_FLAG : 0);

	if (fd) {
		len = can_fd_dlc2len(f.dlc);
		skb = alloc_canfd_skb(netdev, &cfd);
		if (!skb) {
			netdev->stats.rx_dropped++;
			return;
		}
		cfd->can_id = can_id;
		cfd->len = len;
		if (f.flags & LW_CAN_FLAG_BRS)
			cfd->flags |= CANFD_BRS;
		if (f.flags & LW_CAN_FLAG_ESI)
			cfd->flags |= CANFD_ESI;
		memcpy(cfd->data, f.data, len);
	} else {
		len = can_cc_dlc2len(f.dlc);
		skb = alloc_can_skb(netdev, &cf);
		if (!skb) {
			netdev->stats.rx_dropped++;
			return;
		}
		cf->can_id = can_id;
		cf->len = len;
		if (rtr)
			cf->can_id |= CAN_RTR_FLAG; /* remote frame: id + dlc, no data */
		else
			memcpy(cf->data, f.data, len);
	}

	netdev->stats.rx_packets++;
	netdev->stats.rx_bytes += len;
	netif_rx(skb);
}

static void lw_can_rx_error(struct lw_can *priv, const u8 *payload, u16 payload_len)
{
	struct net_device *netdev = priv->netdev;
	struct lw_can_error error;
	const struct lw_can_error *e = &error;
	enum can_state tx_state, rx_state;
	struct can_frame *cf;
	struct sk_buff *skb;

	if (payload_len < sizeof(error))
		return;
	memcpy(&error, payload, sizeof(error));

	if (e->bus_off) {
		tx_state = rx_state = CAN_STATE_BUS_OFF;
	} else {
		tx_state = e->tx_passive ? CAN_STATE_ERROR_PASSIVE :
			   (e->tec >= 96 ? CAN_STATE_ERROR_WARNING :
					   CAN_STATE_ERROR_ACTIVE);
		rx_state = e->rx_passive ? CAN_STATE_ERROR_PASSIVE :
			   (e->rec >= 96 ? CAN_STATE_ERROR_WARNING :
					   CAN_STATE_ERROR_ACTIVE);
	}

	skb = alloc_can_err_skb(netdev, &cf);

	if (e->bus_off) {
		if (priv->can.state != CAN_STATE_BUS_OFF) {
			if (cf)
				cf->can_id |= CAN_ERR_BUSOFF;
			can_bus_off(netdev);
		}
	} else {
		/* Updates priv->can.state, can_stats and the CAN_ERR_CRTL bits. */
		can_change_state(netdev, cf, tx_state, rx_state);
	}

	if (e->rx_overflow || e->sw_overflow) {
		netdev->stats.rx_over_errors++;
		netdev->stats.rx_errors++;
		if (cf) {
			cf->can_id |= CAN_ERR_CRTL;
			cf->data[1] |= CAN_ERR_CRTL_RX_OVERFLOW;
		}
	}

	/* CiBDIAG names the physical fault in a way TEC/REC cannot: ACK errors mean nobody is
	 * acknowledging (bitrate or peer mode), while stuff/form/CRC errors mean the bus itself
	 * is corrupting frames (bit timing, termination, wiring). */
	if (e->nack_err || e->nstuff_err || e->nform_err || e->ncrc_err ||
	    e->nbit0_err || e->nbit1_err)
		netdev_dbg(netdev,
			   "nominal bus errors: ack=%u stuff=%u form=%u crc=%u bit0=%u bit1=%u\n",
			   e->nack_err, e->nstuff_err, e->nform_err, e->ncrc_err,
			   e->nbit0_err, e->nbit1_err);

	if (e->dbit0_err || e->dbit1_err || e->dform_err || e->dstuff_err || e->dcrc_err)
		netdev_dbg(netdev,
			   "data bus errors: stuff=%u form=%u crc=%u bit0=%u bit1=%u\n",
			   e->dstuff_err, e->dform_err, e->dcrc_err,
			   e->dbit0_err, e->dbit1_err);

	if (!skb)
		return;

	/* Always report the raw error counters. */
	cf->can_id |= CAN_ERR_CNT;
	cf->data[6] = e->tec;
	cf->data[7] = e->rec;

	netif_rx(skb);
}

static void lw_can_rx_tx_event(struct lw_can *priv, const u8 *payload, u16 payload_len)
{
	struct net_device *netdev = priv->netdev;
	struct lw_can_tx_event ev;
	u32 cookie;

	if (payload_len < sizeof(ev))
		return;
	memcpy(&ev, payload, sizeof(ev));
	cookie = le32_to_cpu(ev.cookie);

	/* The device sends 0 for a transmit it cannot attribute to a request. Completing an
	 * echo slot on that would free an unrelated skb, so drop it. */
	if (cookie == 0) {
		priv->n_tx_event_unmatched++;
		return;
	}
	cookie--;

	if (cookie >= LW_CAN_MAX_TX_URBS) {
		netdev_warn_once(netdev, "TX event with bad cookie %u\n", cookie);
		return;
	}
	if (priv->tx_contexts[cookie].echo_index != cookie) {
		priv->n_tx_event_stale++;
		return; /* slot already freed (e.g. after bus-off) */
	}

	priv->n_tx_event_done++;
	netdev->stats.tx_packets++;
	netdev->stats.tx_bytes += can_get_echo_skb(netdev, cookie, NULL);
	lw_can_put_tx_context(&priv->tx_contexts[cookie]);
}

/* Validate a COBS-decoded packet (length + CRC) and dispatch by type. */
static void lw_can_handle_packet(struct lw_can *priv, const u8 *buf, size_t len)
{
	struct lw_can_packet_header hdr;
	const u8 *payload;
	u16 payload_len;
	size_t body_len;
	__le32 crc_le;

	if (len < LW_CAN_PACKET_HEADER_SIZE + LW_CAN_CRC_SIZE)
		return;

	memcpy(&hdr, buf, sizeof(hdr));
	payload_len = le16_to_cpu(hdr.payload_len);
	body_len = LW_CAN_PACKET_HEADER_SIZE + payload_len;

	/* payload_len must account for exactly header + payload + CRC. */
	if (body_len + LW_CAN_CRC_SIZE != len)
		return;

	memcpy(&crc_le, buf + body_len, LW_CAN_CRC_SIZE);
	if (lw_can_crc(buf, body_len) != le32_to_cpu(crc_le))
		return;

	payload = buf + LW_CAN_PACKET_HEADER_SIZE;

	switch (hdr.type) {
	case LW_CAN_MSG_FRAME:
		lw_can_rx_frame(priv, payload, payload_len);
		break;
	case LW_CAN_MSG_ERROR:
		lw_can_rx_error(priv, payload, payload_len);
		break;
	case LW_CAN_MSG_TX_EVENT:
		priv->n_tx_event++;
		lw_can_rx_tx_event(priv, payload, payload_len);
		break;
	default:
		break;
	}
}

/* Feed one received byte into the COBS frame assembler. On a 0x00 delimiter the
 * accumulated frame is decoded, validated and dispatched. An oversized frame is
 * dropped until the next delimiter so the stream re-syncs cleanly. */
static void lw_can_rx_byte(struct lw_can *priv, u8 b)
{
	if (b == 0x00) {
		if (!priv->rx_overflow && priv->rx_enc_len > 0) {
			u8 decoded[LW_CAN_MAX_DECODED];
			size_t n = lw_can_cobs_decode(priv->rx_enc,
						      priv->rx_enc_len, decoded);
			if (n > 0)
				lw_can_handle_packet(priv, decoded, n);
		}
		priv->rx_enc_len = 0;
		priv->rx_overflow = false;
		return;
	}

	if (priv->rx_enc_len < sizeof(priv->rx_enc))
		priv->rx_enc[priv->rx_enc_len++] = b;
	else
		priv->rx_overflow = true;
}

static void lw_can_read_bulk_callback(struct urb *urb)
{
	struct lw_can *priv = urb->context;
	struct net_device *netdev = priv->netdev;
	const u8 *buf = urb->transfer_buffer;
	u32 i;
	int err;

	switch (urb->status) {
	case 0:
		break;
	case -ENOENT:
	case -EPIPE:
	case -EPROTO:
	case -ESHUTDOWN:
		/* Unlinked / device gone: free our buffer (the core frees the URB). */
		usb_free_coherent(priv->udev, LW_CAN_RX_BUFFER_SZ,
				  urb->transfer_buffer, urb->transfer_dma);
		return;
	default:
		netdev_info(netdev, "RX urb aborted: %d\n", urb->status);
		goto resubmit;
	}

	for (i = 0; i < urb->actual_length; i++)
		lw_can_rx_byte(priv, buf[i]);

resubmit:
	usb_anchor_urb(urb, &priv->rx_submitted);
	err = usb_submit_urb(urb, GFP_ATOMIC);
	if (err) {
		usb_unanchor_urb(urb);
		/* Free the buffer; the core frees the URB after we return. */
		usb_free_coherent(priv->udev, LW_CAN_RX_BUFFER_SZ,
				  urb->transfer_buffer, urb->transfer_dma);
		if (err == -ENODEV) {
			netif_device_detach(netdev);
		} else {
			/* Transient failure (e.g. -ENOMEM): re-arm RX from process
			 * context instead of dying until the interface is restarted. */
			netdev_warn_once(netdev, "RX resubmit failed (%d); re-arming\n", err);
			schedule_delayed_work(&priv->rx_rearm_work, msecs_to_jiffies(10));
		}
	}
}

static int lw_can_start_rx(struct lw_can *priv)
{
	struct urb *urb;
	void *buf;
	int err;

	urb = usb_alloc_urb(0, GFP_KERNEL);
	if (!urb)
		return -ENOMEM;

	buf = usb_alloc_coherent(priv->udev, LW_CAN_RX_BUFFER_SZ, GFP_KERNEL,
				 &urb->transfer_dma);
	if (!buf) {
		usb_free_urb(urb);
		return -ENOMEM;
	}

	usb_fill_bulk_urb(urb, priv->udev,
			  usb_rcvbulkpipe(priv->udev, priv->ep_in),
			  buf, LW_CAN_RX_BUFFER_SZ, lw_can_read_bulk_callback, priv);
	urb->transfer_flags |= URB_NO_TRANSFER_DMA_MAP;
	usb_anchor_urb(urb, &priv->rx_submitted);

	err = usb_submit_urb(urb, GFP_KERNEL);
	if (err) {
		usb_unanchor_urb(urb);
		usb_free_coherent(priv->udev, LW_CAN_RX_BUFFER_SZ, buf,
				  urb->transfer_dma);
		usb_free_urb(urb);
		return err;
	}

	/* The URB is held by the anchor; drop our local reference. */
	usb_free_urb(urb);
	priv->rx_enc_len = 0;
	priv->rx_overflow = false;
	return 0;
}

/* Re-arm RX after a transient resubmit/alloc failure. Runs in process context
 * (workqueue), so lw_can_start_rx's GFP_KERNEL allocations are allowed. Retries with
 * back-off until it succeeds, the device is gone, or teardown sets rx_stopping. */
static void lw_can_rx_rearm(struct work_struct *work)
{
	struct lw_can *priv = container_of(to_delayed_work(work),
					   struct lw_can, rx_rearm_work);
	int err;

	if (READ_ONCE(priv->rx_stopping))
		return;

	err = lw_can_start_rx(priv);
	if (err == -ENODEV)
		netif_device_detach(priv->netdev);
	else if (err)
		schedule_delayed_work(&priv->rx_rearm_work, msecs_to_jiffies(50));
	else
		netdev_info(priv->netdev, "RX re-armed after transfer error\n");
}

/* ---- TX path ------------------------------------------------------------- */

static void lw_can_write_bulk_callback(struct urb *urb)
{
	struct lw_can_tx_context *ctx = urb->context;
	struct lw_can *priv = ctx->priv;
	struct net_device *netdev = priv->netdev;

	usb_free_coherent(urb->dev, urb->transfer_buffer_length,
			  urb->transfer_buffer, urb->transfer_dma);

	if (urb->status == 0)
		return; /* delivered to device; await TX_EVENT to complete the echo */

	/* Failed or unlinked: complete the echo now so it does not leak. */
	if (ctx->echo_index != LW_CAN_MAX_TX_URBS) {
		can_free_echo_skb(netdev, ctx->echo_index, NULL);
		lw_can_put_tx_context(ctx);
	}
}

static netdev_tx_t lw_can_start_xmit(struct sk_buff *skb,
				     struct net_device *netdev)
{
	struct lw_can *priv = netdev_priv(netdev);
	struct canfd_frame *cfd = (struct canfd_frame *)skb->data;
	struct lw_can_tx_context *ctx;
	struct urb *urb;
	u8 decoded[LW_CAN_MAX_DECODED];
	u8 encoded[LW_CAN_MAX_ENCODED];
	size_t decoded_len, enc_len;
	u8 *buf;
	bool fd, eff, rtr;
	int err;

	if (can_dev_dropped_skb(netdev, skb))
		return NETDEV_TX_OK;

	ctx = lw_can_get_tx_context(priv);
	if (!ctx) {
		/* Safety net; we stop the queue when the last slot is taken. */
		netif_stop_queue(netdev);
		return NETDEV_TX_BUSY;
	}

	fd = can_is_canfd_skb(skb);
	eff = cfd->can_id & CAN_EFF_FLAG;
	rtr = !fd && (cfd->can_id & CAN_RTR_FLAG); /* remote request: classic only */

	/* Build the decoded packet: header + frame payload + CRC. */
	{
		struct lw_can_packet_header hdr;
		struct lw_can_frame_wire wire;
		u8 data_len = rtr ? 0 : cfd->len;
		u16 payload_len = LW_CAN_FRAME_HEADER_SIZE + data_len;
		size_t body_len = LW_CAN_PACKET_HEADER_SIZE + payload_len;
		__le32 crc_le;

		hdr.type = LW_CAN_MSG_FRAME;
		hdr.timestamp_us = cpu_to_le32(ctx->echo_index + 1); /* echo cookie; 0 is reserved */
		hdr.payload_len = cpu_to_le16(payload_len);
		memcpy(decoded, &hdr, LW_CAN_PACKET_HEADER_SIZE);

		memset(&wire, 0, sizeof(wire));
		wire.id = cpu_to_le32(cfd->can_id & (eff ? CAN_EFF_MASK : CAN_SFF_MASK));
		wire.flags = eff ? LW_CAN_FLAG_EFF : 0;
		if (fd) {
			wire.flags |= LW_CAN_FLAG_FDF;
			if (cfd->flags & CANFD_BRS)
				wire.flags |= LW_CAN_FLAG_BRS;
			if (cfd->flags & CANFD_ESI)
				wire.flags |= LW_CAN_FLAG_ESI;
			wire.dlc = can_fd_len2dlc(cfd->len);
		} else {
			wire.dlc = cfd->len; /* classic: len == dlc (0-8) */
		}
		if (rtr)
			wire.flags |= LW_CAN_FLAG_RTR; /* remote frame: no data bytes */
		memcpy(decoded + LW_CAN_PACKET_HEADER_SIZE, &wire,
		       LW_CAN_FRAME_HEADER_SIZE);
		if (!rtr)
			memcpy(decoded + LW_CAN_PACKET_HEADER_SIZE + LW_CAN_FRAME_HEADER_SIZE,
			       cfd->data, data_len);

		crc_le = cpu_to_le32(lw_can_crc(decoded, body_len));
		memcpy(decoded + body_len, &crc_le, LW_CAN_CRC_SIZE);
		decoded_len = body_len + LW_CAN_CRC_SIZE;
	}

	/* COBS-encode with a trailing 0x00 delimiter. */
	enc_len = lw_can_cobs_encode(decoded, decoded_len, encoded);
	encoded[enc_len++] = 0x00;

	urb = usb_alloc_urb(0, GFP_ATOMIC);
	if (!urb)
		goto err_free_ctx;

	buf = usb_alloc_coherent(priv->udev, enc_len, GFP_ATOMIC, &urb->transfer_dma);
	if (!buf)
		goto err_free_urb;
	memcpy(buf, encoded, enc_len);

	/* Stash the skb for local echo; completed by the device's TX_EVENT. */
	can_put_echo_skb(skb, netdev, ctx->echo_index, 0);

	usb_fill_bulk_urb(urb, priv->udev,
			  usb_sndbulkpipe(priv->udev, priv->ep_out),
			  buf, enc_len, lw_can_write_bulk_callback, ctx);
	urb->transfer_flags |= URB_NO_TRANSFER_DMA_MAP;
	usb_anchor_urb(urb, &priv->tx_submitted);

	err = usb_submit_urb(urb, GFP_ATOMIC);
	if (err) {
		can_free_echo_skb(netdev, ctx->echo_index, NULL);
		usb_unanchor_urb(urb);
		usb_free_coherent(priv->udev, enc_len, buf, urb->transfer_dma);
		usb_free_urb(urb);
		lw_can_put_tx_context(ctx); /* wakes the queue: a slot freed up again */
		if (err == -ENODEV)
			netif_device_detach(netdev);
		else
			netdev_warn(netdev, "TX submit failed: %d\n", err);
		return NETDEV_TX_OK;
	}

	usb_free_urb(urb); /* held by the anchor */
	return NETDEV_TX_OK;

err_free_urb:
	usb_free_urb(urb);
err_free_ctx:
	lw_can_put_tx_context(ctx);
	dev_kfree_skb(skb);
	netdev->stats.tx_dropped++;
	return NETDEV_TX_OK;
}

/* ---- netdev ops ---------------------------------------------------------- */

static int lw_can_open(struct net_device *netdev)
{
	struct lw_can *priv = netdev_priv(netdev);
	int err;

	WRITE_ONCE(priv->rx_stopping, false);

	err = open_candev(netdev);
	if (err)
		return err;

	err = lw_can_start_rx(priv);
	if (err) {
		netdev_err(netdev, "failed to start RX: %d\n", err);
		goto err_close;
	}

	err = lw_can_ctrl(priv, LW_CAN_REQ_OPEN, 0, NULL, 0);
	if (err) {
		netdev_err(netdev, "OPEN request failed: %d\n", err);
		goto err_kill_rx;
	}

	netif_start_queue(netdev);
	return 0;

err_kill_rx:
	WRITE_ONCE(priv->rx_stopping, true);
	cancel_delayed_work_sync(&priv->rx_rearm_work);
	usb_kill_anchored_urbs(&priv->rx_submitted);
err_close:
	close_candev(netdev);
	return err;
}

static int lw_can_close(struct net_device *netdev)
{
	struct lw_can *priv = netdev_priv(netdev);

	netif_stop_queue(netdev);

	lw_can_ctrl(priv, LW_CAN_REQ_CLOSE, 0, NULL, 0);

	/* Stop the RX re-arm worker before killing URBs so it cannot resubmit afterwards. */
	WRITE_ONCE(priv->rx_stopping, true);
	cancel_delayed_work_sync(&priv->rx_rearm_work);

	usb_kill_anchored_urbs(&priv->tx_submitted);
	usb_kill_anchored_urbs(&priv->rx_submitted);
	lw_can_flush_tx_contexts(priv);

	close_candev(netdev);
	return 0;
}

/*
 * Restart after bus-off (manual `ip link ... restart`, or automatic via restart-ms).
 * The device stays bus-off until told, so command the recovery; also clear echo slots
 * stuck from the bus-off, whose TX_EVENTs the firmware dropped.
 */
static int lw_can_set_mode(struct net_device *netdev, enum can_mode mode)
{
	struct lw_can *priv = netdev_priv(netdev);
	int err;

	switch (mode) {
	case CAN_MODE_START:
		usb_kill_anchored_urbs(&priv->tx_submitted);
		lw_can_flush_tx_contexts(priv);

		err = lw_can_ctrl(priv, LW_CAN_REQ_RESTART, 0, NULL, 0);
		if (err) {
			netdev_err(netdev, "restart request failed: %d\n", err);
			return err;
		}

		priv->can.state = CAN_STATE_ERROR_ACTIVE;
		netif_wake_queue(netdev);
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

/*
 * Recovery if the TX queue stalls: a frame was delivered to the device but its
 * TX_EVENT never came back (firmware drop / TEF overflow), leaving its echo slot
 * stuck. Cancel any in-flight OUT URBs, release the stuck echo skbs, and re-open
 * the queue. Runs in process context from the netdev watchdog.
 */
static void lw_can_tx_timeout(struct net_device *netdev, unsigned int txqueue)
{
	struct lw_can *priv = netdev_priv(netdev);

	netdev_warn(netdev, "TX timeout, flushing pending transmits\n");
	netdev_warn(netdev, "tx confirmations: received=%u completed=%u unmatched=%u stale=%u\n",
		    priv->n_tx_event, priv->n_tx_event_done,
		    priv->n_tx_event_unmatched, priv->n_tx_event_stale);
	netdev->stats.tx_errors++;

	usb_kill_anchored_urbs(&priv->tx_submitted);
	lw_can_flush_tx_contexts(priv);
	netif_wake_queue(netdev);
}

static const struct net_device_ops lw_can_netdev_ops = {
	.ndo_open       = lw_can_open,
	.ndo_stop       = lw_can_close,
	.ndo_start_xmit = lw_can_start_xmit,
	.ndo_tx_timeout = lw_can_tx_timeout,
	/* MTU is handled by the CAN core; for FD, call can_set_default_mtu()
	 * after enabling CAN_CTRLMODE_FD (milestone 5). */
};

/* ---- ethtool ------------------------------------------------------------- */

static void lw_can_get_drvinfo(struct net_device *netdev,
			       struct ethtool_drvinfo *info)
{
	struct lw_can *priv = netdev_priv(netdev);

	strscpy(info->driver, KBUILD_MODNAME, sizeof(info->driver));
	strscpy(info->fw_version, priv->fw_version, sizeof(info->fw_version));
	usb_make_path(priv->udev, info->bus_info, sizeof(info->bus_info));
}

static const struct ethtool_ops lw_can_ethtool_ops = {
	.get_drvinfo = lw_can_get_drvinfo,
};

/* ---- USB probe / disconnect ---------------------------------------------- */

static int lw_can_probe(struct usb_interface *intf,
			const struct usb_device_id *id)
{
	struct lw_can_status status;
	struct usb_endpoint_descriptor *ep_in, *ep_out;
	struct net_device *netdev;
	struct lw_can *priv;
	int err;

	err = usb_find_common_endpoints(intf->cur_altsetting,
					&ep_in, &ep_out, NULL, NULL);
	if (err) {
		dev_err(&intf->dev, "bulk IN/OUT endpoints not found\n");
		return err;
	}

	netdev = alloc_candev(sizeof(struct lw_can), LW_CAN_MAX_TX_URBS);
	if (!netdev)
		return -ENOMEM;

	priv = netdev_priv(netdev);
	priv->udev   = usb_get_dev(interface_to_usbdev(intf));
	priv->netdev = netdev;
	priv->ep_in  = ep_in->bEndpointAddress;
	priv->ep_out = ep_out->bEndpointAddress;

	init_usb_anchor(&priv->rx_submitted);
	init_usb_anchor(&priv->tx_submitted);
	INIT_DELAYED_WORK(&priv->rx_rearm_work, lw_can_rx_rearm);
	lw_can_init_tx_contexts(priv);

	priv->can.clock.freq            = LW_CAN_CLOCK_HZ;
	priv->can.bittiming_const       = &lw_can_bittiming_const;
	priv->can.do_set_bittiming      = lw_can_set_bittiming;
	priv->can.fd.data_bittiming_const  = &lw_can_data_bittiming_const;
	priv->can.fd.do_set_data_bittiming = lw_can_set_data_bittiming;
	priv->can.do_set_mode           = lw_can_set_mode;
	priv->can.ctrlmode_supported    = CAN_CTRLMODE_FD;
	/* TODO: also LISTENONLY | LOOPBACK | ONE_SHOT once the firmware maps them. */

	netdev->netdev_ops = &lw_can_netdev_ops;
	netdev->ethtool_ops = &lw_can_ethtool_ops;
	netdev->watchdog_timeo = HZ;        /* recover a TX queue stalled on a lost TX_EVENT */
	netdev->flags |= IFF_ECHO;          /* enable local echo for TX path */

	SET_NETDEV_DEV(netdev, &intf->dev);
	usb_set_intfdata(intf, priv);

	/* Query device status for firmware version / termination state. */
	strscpy(priv->fw_version, "unknown", sizeof(priv->fw_version));
	if (lw_can_get_status(priv, &status) == 0) {
		scnprintf(priv->fw_version, sizeof(priv->fw_version), "%u.%u.%u",
			  status.fw_major, status.fw_minor, status.fw_patch);
		dev_info(&intf->dev, "firmware v%s, 120R termination %s\n",
			 priv->fw_version, status.termination ? "on" : "off");
		/* The device answers control requests whether or not its CAN controller came up,
		 * so without this a dead controller presents as a working interface. */
		if (status.fault != LW_CAN_FAULT_NONE)
			dev_err(&intf->dev,
				"device reports CAN controller fault %u; the bus will not carry traffic\n",
				status.fault);
	} else {
		dev_warn(&intf->dev, "GET_STATUS failed; firmware version unknown\n");
	}

	err = register_candev(netdev);
	if (err) {
		dev_err(&intf->dev, "register_candev failed: %d\n", err);
		usb_put_dev(priv->udev);
		free_candev(netdev);
		return err;
	}

	netdev_info(netdev, "lw_can registered (%s)\n", netdev->name);
	return 0;
}

static void lw_can_disconnect(struct usb_interface *intf)
{
	struct lw_can *priv = usb_get_intfdata(intf);

	usb_set_intfdata(intf, NULL);
	if (!priv)
		return;

	unregister_candev(priv->netdev);
	WRITE_ONCE(priv->rx_stopping, true);
	cancel_delayed_work_sync(&priv->rx_rearm_work);
	usb_kill_anchored_urbs(&priv->tx_submitted);
	usb_kill_anchored_urbs(&priv->rx_submitted);
	usb_put_dev(priv->udev);
	free_candev(priv->netdev);
}

static const struct usb_device_id lw_can_table[] = {
	{ USB_DEVICE(LW_CAN_VENDOR_ID, LW_CAN_PRODUCT_ID) },
	{ }
};
MODULE_DEVICE_TABLE(usb, lw_can_table);

static struct usb_driver lw_can_driver = {
	.name       = KBUILD_MODNAME,
	.probe      = lw_can_probe,
	.disconnect = lw_can_disconnect,
	.id_table   = lw_can_table,
};

module_usb_driver(lw_can_driver);

MODULE_AUTHOR("Leo Walker");
MODULE_DESCRIPTION("SocketCAN driver for the LW USB CAN-FD module");
MODULE_LICENSE("GPL");
