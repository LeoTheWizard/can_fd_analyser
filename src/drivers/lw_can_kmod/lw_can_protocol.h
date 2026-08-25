/* SPDX-License-Identifier: GPL-2.0 */
/*
 * lw_can_protocol.h — kernel-side mirror of the device wire protocol.
 *
 * This deliberately does NOT include the firmware's common/usb_can_protocol.h:
 * that header pulls in host headers (lw_mcp251xfd/can.h) and host types. We
 * redefine the same layout here with kernel fixed-width (__le32 / __u8) types.
 * The static_assert below pins the packet header size; if it fails the layout has
 * drifted from the firmware and frames will not parse.
 *
 * Keep this in sync with src/common/usb_can_protocol.h.
 */

#ifndef _LW_CAN_PROTOCOL_H_
#define _LW_CAN_PROTOCOL_H_

#include <linux/types.h>
#include <linux/build_bug.h>

/* Device identification — must match the firmware (placeholders for now). */
#define LW_CAN_VENDOR_ID  0xCAFE
#define LW_CAN_PRODUCT_ID 0x0CDA

/* MCP251xFD clock feeding the CAN bit-timing logic (see firmware fosc). */
#define LW_CAN_CLOCK_HZ 40000000

/* Vendor control requests (bmRequestType = 0x40, host-to-device, device recipient). */
#define LW_CAN_REQ_OPEN              0x01 /* no data */
#define LW_CAN_REQ_CLOSE            0x02 /* no data */
#define LW_CAN_REQ_SET_BITTIMING    0x03 /* data = struct lw_can_bittiming (nominal) */
#define LW_CAN_REQ_SET_MODE         0x04 /* wValue = mcp251xfd_opmode_t */
#define LW_CAN_REQ_SET_TERMINATION  0x05 /* wValue = 1 (on) / 0 (off) */
#define LW_CAN_REQ_SET_DATA_BITTIMING 0x06 /* data = struct lw_can_bittiming (data phase) */
#define LW_CAN_REQ_RESTART          0x07 /* recover from bus-off, resume NORMAL; no data */
#define LW_CAN_REQ_GET_STATUS       0x08 /* device-to-host: read struct lw_can_status */

/*
 * Controller failures the device latches in struct lw_can_status.fault. bus_state cannot
 * express one: a controller that never left configuration mode reads the same as a closed
 * one, so without this a failed bring-up looks like a healthy idle device.
 */
#define LW_CAN_FAULT_NONE      0
#define LW_CAN_FAULT_INIT      1 /* bring-up failed; the device cannot reach the bus */
#define LW_CAN_FAULT_OPMODE    2 /* an operating-mode change was rejected or timed out */
#define LW_CAN_FAULT_BITTIMING 3 /* segments rejected; the previous bit timing still applies */
#define LW_CAN_FAULT_RECOVERY  4 /* bus-off recovery failed; still off the bus */

/* Reply for LW_CAN_REQ_GET_STATUS (device-to-host, 8 bytes). */
struct lw_can_status {
	__u8 fw_major;
	__u8 fw_minor;
	__u8 fw_patch;
	__u8 bus_state;   /* 0=config 1=active 2=warning 3=passive 4=bus-off */
	__u8 tec;
	__u8 rec;
	__u8 termination; /* 1 if on-board 120R enabled */
	__u8 fault;       /* LW_CAN_FAULT_* — most recent controller failure */
} __packed;

/* Bulk packet type tag. */
#define LW_CAN_MSG_FRAME    0x00
#define LW_CAN_MSG_ERROR    0x01
#define LW_CAN_MSG_TX_EVENT 0x02 /* transmit confirmation (device -> host) */

/* can_frame_flags_t mirror. */
#define LW_CAN_FLAG_EFF 0x01 /* extended frame */
#define LW_CAN_FLAG_FDF 0x02 /* CAN FD */
#define LW_CAN_FLAG_BRS 0x04 /* bit-rate switch */
#define LW_CAN_FLAG_ESI 0x08 /* error state indicator */
#define LW_CAN_FLAG_RTR 0x10 /* remote request (classic only, no data) */

/*
 * Payload for LW_CAN_REQ_SET_BITTIMING / LW_CAN_REQ_SET_DATA_BITTIMING (6 bytes,
 * one CAN phase). Register-level segments (time quanta, actual counts). Maps to
 * struct can_bittiming: brp=brp, tseg1=prop_seg+phase_seg1, tseg2=phase_seg2, sjw=sjw.
 */
struct lw_can_bittiming {
	__le16 brp;
	__le16 tseg1;
	__u8   tseg2;
	__u8   sjw;
} __packed;

/*
 * CAN frame payload as carried on the wire (type == LW_CAN_MSG_FRAME). Packed and
 * variable length: only the first (payload_len - LW_CAN_FRAME_HEADER_SIZE) data
 * bytes are present. Mirrors the firmware's usb_can_frame_wire_t.
 */
struct lw_can_frame_wire {
	__le32 id;
	__u8   flags;
	__u8   dlc;
	__u8   data[64];
} __packed;

/* Bus error / state event. Mirrors the firmware's __packed usb_can_error_t. */
struct lw_can_error {
	__u8   rec;
	__u8   tec;
	__u8   error_warn;
	__u8   rx_passive;
	__u8   tx_passive;
	__u8   bus_off;
	__u8   rx_overflow;
	__u8   nominal_rx_errors;
	__u8   nominal_tx_errors;
	__u8   data_rx_errors;
	__u8   data_tx_errors;
	__le16 error_frame_count;
	__u8   nbit0_err;
	__u8   nbit1_err;
	__u8   nack_err;
	__u8   nform_err;
	__u8   nstuff_err;
	__u8   ncrc_err;
	__u8   dbit0_err;
	__u8   dbit1_err;
	__u8   dform_err;
	__u8   dstuff_err;
	__u8   dcrc_err;
	__u8   txbo_err;
	__u8   dlc_mismatch;
	__u8   sw_overflow;	/* device dropped a frame/event; software RX queue full */
} __packed;

/*
 * Transmit confirmation (device -> host, type == LW_CAN_MSG_TX_EVENT). cookie echoes the
 * packet timestamp_us the host set on the outgoing frame; the packet timestamp_us here is
 * the transmit time. Cookie 0 is reserved: the device sends it when a transmit event has
 * no matching request, so the host must offset a real echo index by one.
 */
struct lw_can_tx_event {
	__le32 cookie;
	__le32 id;
	__u8   flags;
	__u8   dlc;
} __packed;

/*
 * Fixed header prefixing every decoded bulk packet, mirroring the firmware's
 * usb_can_packet_header_t. On the wire a packet is:
 *
 *   [ header ][ payload (payload_len bytes) ][ __le32 crc ]
 *
 * crc is CRC-32 (IEEE 802.3) over the header+payload. That whole buffer is then
 * COBS-encoded and terminated with a single 0x00 delimiter byte, so the byte
 * stream is framed by splitting on 0x00 — no start-of-frame marker is needed.
 */
struct lw_can_packet_header {
	__u8   type;          /* LW_CAN_MSG_* */
	__le32 timestamp_us;  /* RX/TX timestamp; echo cookie on host TX frames */
	__le16 payload_len;   /* payload bytes following this header */
} __packed;

/* Wire-format sizes (bytes), matching src/common/usb_can_protocol.h. */
#define LW_CAN_PACKET_HEADER_SIZE 7
#define LW_CAN_FRAME_HEADER_SIZE  6  /* id(4) + flags(1) + dlc(1), before data[] */
#define LW_CAN_CRC_SIZE           4
#define LW_CAN_MAX_DATA           64
#define LW_CAN_MAX_PAYLOAD        (LW_CAN_FRAME_HEADER_SIZE + LW_CAN_MAX_DATA) /* 70 */
#define LW_CAN_MAX_DECODED \
	(LW_CAN_PACKET_HEADER_SIZE + LW_CAN_MAX_PAYLOAD + LW_CAN_CRC_SIZE) /* 81 */
/* Worst-case COBS overhead (1 byte / 254) + leading code + 0x00 delimiter. */
#define LW_CAN_MAX_ENCODED (LW_CAN_MAX_DECODED + LW_CAN_MAX_DECODED / 254 + 2) /* 83 */

static_assert(sizeof(struct lw_can_packet_header) == LW_CAN_PACKET_HEADER_SIZE,
	      "lw_can_packet_header must be 7 bytes to match the firmware wire format");

#endif /* _LW_CAN_PROTOCOL_H_ */
