/**
 * @file usb_can_protocol.h
 * @brief USB CAN-FD adapter wire protocol.
 *
 * Shared between the RP2350 firmware and host-side userspace tools (Linux, Windows).
 * All multi-byte fields are little-endian to match USB convention.
 *
 * Note: Linux kernel drivers cannot include this header directly because it
 * depends on lw_mcp251xfd/can.h. Kernel drivers should define their own
 * equivalent structs using __le32 / __u8 kernel types.
 *
 * Topology:
 *   EP0  (control) — configuration commands from host to device
 *   EP1 OUT (bulk) — host → device: CAN frames to transmit
 *   EP1 IN  (bulk) — device → host: received frames and bus events
 *
 * @author Leo Walker
 * @copyright (c) Leo Walker 2025 @ MIT License @cite MIT License
 */

#ifndef _USB_CAN_PROTOCOL_H_
#define _USB_CAN_PROTOCOL_H_

#include <stdint.h>
#include <stddef.h>
#include <lw_mcp251xfd/can.h>
#include "crc32.h"

// ---- Device identification -------------------------------------------------

/** TODO: Replace with a registered VID/PID pair before shipping. */
#define USB_CAN_VID 0xCAFE
#define USB_CAN_PID 0x0CDA

// ---- Control endpoint (EP0) ------------------------------------------------

/**
 * @brief Vendor-specific bRequest codes.
 * bmRequestType = 0x40 (vendor, host-to-device, device recipient) for all.
 */
/**
 * Open the CAN bus. No data payload. The device flushes its host→device (bulk OUT)
 * buffer on receipt so framing starts clean; the host should likewise discard any
 * buffered device→host (bulk IN) data until the first packet whose CRC validates.
 */
#define USB_CAN_REQ_OPEN 0x01
#define USB_CAN_REQ_CLOSE 0x02              /**< Close the CAN bus. No data payload. */
#define USB_CAN_REQ_SET_BITTIMING 0x03      /**< Set nominal bit timing. Data = usb_can_bittiming_t. */
#define USB_CAN_REQ_SET_MODE 0x04           /**< Set operating mode. wValue = mcp251xfd_opmode_t. */
#define USB_CAN_REQ_SET_TERMINATION 0x05    /**< Enable/disable 120Ω termination. wValue = 1 (on) or 0 (off). */
#define USB_CAN_REQ_SET_DATA_BITTIMING 0x06 /**< Set data-phase (CAN FD) bit timing. Data = usb_can_bittiming_t. */
#define USB_CAN_REQ_RESTART 0x07            /**< Recover from bus-off and resume NORMAL mode. No data payload. */
#define USB_CAN_REQ_GET_STATUS 0x08         /**< Device-to-host: read usb_can_status_t. */

/** Bus state values in usb_can_status_t.bus_state (match the device's can_bus_state_t). */
#define USB_CAN_STATE_CONFIG 0  /**< Off the bus (not yet opened). */
#define USB_CAN_STATE_ACTIVE 1  /**< Error-active (healthy). */
#define USB_CAN_STATE_WARNING 2 /**< Error-warning. */
#define USB_CAN_STATE_PASSIVE 3 /**< Error-passive. */
#define USB_CAN_STATE_BUS_OFF 4 /**< Bus-off. */

/**
 * Fault codes in usb_can_status_t.fault (match the device's can_fault_t). The device
 * latches the most recent controller failure here; bus_state alone cannot express one,
 * because a controller that never left configuration mode still reports CONFIG.
 */
#define USB_CAN_FAULT_NONE 0        /**< No controller failure recorded. */
#define USB_CAN_FAULT_INIT 1        /**< Controller bring-up failed; the device cannot reach the bus. */
#define USB_CAN_FAULT_OPMODE 2      /**< An operating-mode change was rejected or timed out. */
#define USB_CAN_FAULT_BITTIMING 3   /**< Bit-timing segments were rejected; the previous timing still applies. */
#define USB_CAN_FAULT_RECOVERY 4    /**< Bus-off recovery failed; the controller is still off the bus. */

/**
 * @brief Reply payload for USB_CAN_REQ_GET_STATUS (device-to-host, 8 bytes).
 */
typedef struct __attribute__((packed)) usb_can_status
{
    uint8_t fw_major;    /**< Firmware version major. */
    uint8_t fw_minor;    /**< Firmware version minor. */
    uint8_t fw_patch;    /**< Firmware version patch. */
    uint8_t bus_state;   /**< USB_CAN_STATE_* — current CAN bus state. */
    uint8_t tec;         /**< Transmit error counter (last known). */
    uint8_t rec;         /**< Receive error counter (last known). */
    uint8_t termination; /**< 1 if the on-board 120Ω resistor is enabled. */
    uint8_t fault;       /**< USB_CAN_FAULT_* — most recent controller failure, or NONE. */
} usb_can_status_t;

/**
 * @brief Payload for USB_CAN_REQ_SET_BITTIMING / USB_CAN_REQ_SET_DATA_BITTIMING
 *        (6 bytes, host-to-device, one CAN phase).
 *
 * These are register-level bit-timing segments (time quanta, actual counts — the
 * device encodes the (actual-1) form into NBTCFG/DBTCFG). They map directly onto
 * Linux SocketCAN's struct can_bittiming:
 *   brp   = brp
 *   tseg1 = prop_seg + phase_seg1
 *   tseg2 = phase_seg2
 *   sjw   = sjw
 * All multi-byte fields little-endian.
 */
typedef struct __attribute__((packed)) usb_can_bittiming
{
    uint16_t brp;   /**< Baud rate prescaler: 1-256. */
    uint16_t tseg1; /**< Time segment 1 (prop + phase 1): 1-256 nominal, 1-32 data. */
    uint8_t tseg2;  /**< Time segment 2 (phase 2): 1-128 nominal, 1-16 data. */
    uint8_t sjw;    /**< Sync jump width: 1-128 nominal, 1-16 data; must be <= tseg2. */
} usb_can_bittiming_t;

// ---- Bulk endpoints (EP1 IN / EP1 OUT) ------------------------------------

/**
 * @brief Message type tag in usb_can_packet_header_t.type.
 * Determines how the packet payload is interpreted.
 * Bulk OUT packets from the host are always USB_CAN_MSG_FRAME.
 */
typedef enum usb_can_msg_type
{
    USB_CAN_MSG_FRAME = 0x00,    /**< CAN data frame; payload.frame is valid. */
    USB_CAN_MSG_ERROR = 0x01,    /**< Bus error event; payload.error is valid. */
    USB_CAN_MSG_TX_EVENT = 0x02, /**< Transmit confirmation; payload.tx_event is valid (device->host only). */
} usb_can_msg_type_t;

/**
 * @brief Bus error event payload.
 * Carried as the bulk packet payload when type == USB_CAN_MSG_ERROR.
 * Fields mirror mcp251xfd_error_state_t (CiTREC) and mcp251xfd_diagnostics_t (CiBDIAG0-1).
 */
typedef struct __attribute__((packed)) usb_can_error
{
    /* Bus state — from CiTREC */
    uint8_t rec;         /**< Receive error counter (0-255). */
    uint8_t tec;         /**< Transmit error counter (0-255). */
    uint8_t error_warn;  /**< TEC or REC >= 96. */
    uint8_t rx_passive;  /**< REC >= 128 — receive error-passive. */
    uint8_t tx_passive;  /**< TEC >= 128 — transmit error-passive. */
    uint8_t bus_off;     /**< TEC > 255 — node is bus-off, no TX possible. */
    uint8_t rx_overflow; /**< RX FIFO dropped at least one frame since last read. */
    /* Diagnostic counters — from CiBDIAG0-1, cleared on read */
    uint8_t nominal_rx_errors;  /**< Nominal phase RX error count. */
    uint8_t nominal_tx_errors;  /**< Nominal phase TX error count. */
    uint8_t data_rx_errors;     /**< Data phase RX error count. */
    uint8_t data_tx_errors;     /**< Data phase TX error count. */
    uint16_t error_frame_count; /**< Total error frames detected. */
    /* Per-type error flags */
    uint8_t nbit0_err;    /**< Nominal phase: dominant bit error. */
    uint8_t nbit1_err;    /**< Nominal phase: recessive bit error. */
    uint8_t nack_err;     /**< Nominal phase: ACK error. */
    uint8_t nform_err;    /**< Nominal phase: form error. */
    uint8_t nstuff_err;   /**< Nominal phase: stuff error. */
    uint8_t ncrc_err;     /**< Nominal phase: CRC error. */
    uint8_t dbit0_err;    /**< Data phase: dominant bit error. */
    uint8_t dbit1_err;    /**< Data phase: recessive bit error. */
    uint8_t dform_err;    /**< Data phase: form error. */
    uint8_t dstuff_err;   /**< Data phase: stuff error. */
    uint8_t dcrc_err;     /**< Data phase: CRC error. */
    uint8_t txbo_err;     /**< Node entered bus-off since last read. */
    uint8_t dlc_mismatch; /**< Received DLC exceeded configured payload size. */
    uint8_t sw_overflow;  /**< Device dropped a frame/event because its software RX queue was full. */
} usb_can_error_t;

/**
 * @brief Transmit confirmation payload (device -> host, type == USB_CAN_MSG_TX_EVENT).
 *
 * Emitted once the controller has actually transmitted a frame on the bus. The
 * packet's timestamp_us holds the transmit time; cookie echoes the value the host
 * placed in the outgoing frame's timestamp_us field (use it to match the
 * transmitted frame to a pending TX request, e.g. a SocketCAN echo index).
 */
typedef struct __attribute__((packed)) usb_can_tx_event
{
    uint32_t cookie; /**< Echo of the host's timestamp_us from the matching TX frame. */
    uint32_t id;     /**< Identifier of the transmitted frame. */
    uint8_t flags;   /**< Frame flags (EFF/FDF/BRS/ESI). Use can_frame_flags_t values. */
    uint8_t dlc;     /**< Data length code of the transmitted frame. */
} usb_can_tx_event_t;

/**
 * @brief Wire framing for both bulk endpoints.
 *
 * A packet is laid out (before framing) as:
 *
 *   [ usb_can_packet_header_t ][ payload (payload_len bytes) ][ uint32_t crc ]
 *
 * crc is a CRC-32 (IEEE 802.3) over the header and payload (everything before the
 * crc). That whole buffer is then COBS-encoded and terminated with a single 0x00
 * delimiter byte (see cobs.h). Because COBS guarantees the encoded bytes contain
 * no 0x00, a receiver frames packets simply by splitting the stream on 0x00 — no
 * start-of-frame marker or re-sync scan is needed. Receivers discard a packet
 * whose decode fails or whose CRC does not match.
 *
 * Direction-specific notes:
 *   EP1 OUT (host → device): type is always USB_CAN_MSG_FRAME; timestamp_us carries
 *                            an opaque echo cookie returned in the matching TX_EVENT.
 *   EP1 IN  (device → host): type selects how to interpret the payload.
 *
 * All multi-byte fields little-endian.
 */
typedef struct __attribute__((packed)) usb_can_packet_header
{
    uint8_t  type;         /**< USB_CAN_MSG_* — selects how to interpret the payload. */
    uint32_t timestamp_us; /**< RX/TX hardware timestamp; echo cookie on host TX frames. */
    uint16_t payload_len;  /**< Number of payload bytes following this header. */
} usb_can_packet_header_t;

/**
 * @brief Wire layout of a CAN frame payload (type == USB_CAN_MSG_FRAME).
 *
 * Variable length: only the first can_frame_get_length(dlc) data bytes are sent, so
 * the payload occupies USB_CAN_FRAME_HEADER_SIZE + that length bytes (== payload_len).
 * A remote frame carries no data bytes (payload_len == USB_CAN_FRAME_HEADER_SIZE).
 */
typedef struct __attribute__((packed)) usb_can_frame_wire
{
    uint32_t id;       /**< Frame identifier. */
    uint8_t  flags;    /**< can_frame_flags_t bitfield (EFF/FDF/BRS/ESI). */
    uint8_t  dlc;      /**< Data length code. */
    uint8_t  data[64]; /**< Only the first (payload_len - 6) bytes are present on the wire. */
} usb_can_frame_wire_t;

/* Wire-format sizes, in bytes. */
#define USB_CAN_PACKET_HEADER_SIZE 7  /**< sizeof(packed usb_can_packet_header_t). */
#define USB_CAN_FRAME_HEADER_SIZE  6  /**< id(4) + flags(1) + dlc(1), before data[]. */
#define USB_CAN_CRC_SIZE           4  /**< Trailing CRC-32. */
#define USB_CAN_MAX_DATA           64 /**< Largest CAN FD payload. */

/** Largest payload: a full-length CAN FD frame. */
#define USB_CAN_MAX_PAYLOAD (USB_CAN_FRAME_HEADER_SIZE + USB_CAN_MAX_DATA) /* 70 */

/** Largest decoded packet: header + payload + CRC. */
#define USB_CAN_MAX_DECODED \
    (USB_CAN_PACKET_HEADER_SIZE + USB_CAN_MAX_PAYLOAD + USB_CAN_CRC_SIZE) /* 81 */

/**
 * Largest COBS-encoded packet including the 0x00 delimiter. Worst-case COBS adds
 * one overhead byte per 254 input bytes plus a leading code byte; then +1 delimiter.
 */
#define USB_CAN_MAX_ENCODED (USB_CAN_MAX_DECODED + USB_CAN_MAX_DECODED / 254 + 2) /* 83 */

_Static_assert(sizeof(usb_can_packet_header_t) == USB_CAN_PACKET_HEADER_SIZE,
               "usb_can_packet_header_t must be 7 bytes to match the wire format");
_Static_assert(offsetof(usb_can_frame_wire_t, data) == USB_CAN_FRAME_HEADER_SIZE,
               "usb_can_frame_wire_t data must start at offset 6");

#endif /* _USB_CAN_PROTOCOL_H_ */
