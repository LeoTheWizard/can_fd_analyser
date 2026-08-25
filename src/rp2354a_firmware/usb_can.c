/**
 * @file usb_can.c
 * @brief USB-CAN bridge implementation.
 * Runs on core 1. Drives the TinyUSB task loop and shuttles frames between
 * the USB bulk endpoints and the shared CAN TX/RX queues.
 *
 * @author Leo Walker
 * @copyright (c) Leo Walker 2025 @ MIT License @cite MIT License
 */

#include "usb_can.h"
#include "ipc.h"
#include "main.h"

#include <string.h>
#include <tusb.h>
#include <pico/multicore.h>

#include "cobs.h"

void usb_can_init(void)
{
    tusb_init();
}

// Serialise a CAN message into a decoded packet (header + payload + CRC-32).
// Returns the decoded length, or 0 if the message type is unknown.
static size_t encode_message(const can_message_t *msg, uint8_t *buf)
{
    usb_can_packet_header_t header = {
        .type         = (uint8_t)msg->type,
        .timestamp_us = (uint32_t)msg->timestamp,
    };

    uint8_t *payload = buf + USB_CAN_PACKET_HEADER_SIZE;
    uint16_t payload_len;

    switch (msg->type)
    {
    case CAN_MSG_FRAME:
    {
        uint8_t data_len = can_frame_get_length(&msg->frame);
        usb_can_frame_wire_t wire = {
            .id    = msg->frame.id,
            .flags = msg->frame.flags,
            .dlc   = msg->frame.dlc,
        };
        memcpy(payload, &wire, USB_CAN_FRAME_HEADER_SIZE);
        memcpy(payload + USB_CAN_FRAME_HEADER_SIZE, msg->frame.data, data_len);
        payload_len = USB_CAN_FRAME_HEADER_SIZE + data_len;
        break;
    }
    case CAN_MSG_ERROR:
        memcpy(payload, &msg->error, sizeof(msg->error));
        payload_len = sizeof(msg->error);
        break;
    case CAN_MSG_TX_EVENT:
        memcpy(payload, &msg->tx_event, sizeof(msg->tx_event));
        payload_len = sizeof(msg->tx_event);
        break;
    default:
        return 0;
    }

    header.payload_len = payload_len;
    memcpy(buf, &header, USB_CAN_PACKET_HEADER_SIZE);

    size_t decoded_len = USB_CAN_PACKET_HEADER_SIZE + payload_len;
    uint32_t crc = crc32_compute(buf, decoded_len);
    memcpy(buf + decoded_len, &crc, USB_CAN_CRC_SIZE);
    return decoded_len + USB_CAN_CRC_SIZE;
}

// Parse a decoded packet (already CRC- and length-checked elsewhere) and, if it is
// a CAN frame, push it onto the TX queue.
static void handle_rx_packet(const uint8_t *buf, size_t len, can_queue_t *tx_queue)
{
    if (len < USB_CAN_PACKET_HEADER_SIZE + USB_CAN_CRC_SIZE)
        return;

    usb_can_packet_header_t header;
    memcpy(&header, buf, USB_CAN_PACKET_HEADER_SIZE);

    // The payload length must account for exactly header + payload + CRC.
    if ((size_t)USB_CAN_PACKET_HEADER_SIZE + header.payload_len + USB_CAN_CRC_SIZE != len)
        return;

    size_t body_len = USB_CAN_PACKET_HEADER_SIZE + header.payload_len;
    uint32_t crc;
    memcpy(&crc, buf + body_len, USB_CAN_CRC_SIZE);
    if (crc32_compute(buf, body_len) != crc)
        return;

    // The host only ever sends frames to transmit.
    if (header.type != USB_CAN_MSG_FRAME ||
        header.payload_len < USB_CAN_FRAME_HEADER_SIZE)
        return;

    size_t data_len = header.payload_len - USB_CAN_FRAME_HEADER_SIZE;
    if (data_len > USB_CAN_MAX_DATA)
        return;

    usb_can_frame_wire_t wire;
    memcpy(&wire, buf + USB_CAN_PACKET_HEADER_SIZE, USB_CAN_FRAME_HEADER_SIZE);

    can_message_t out = {
        .timestamp = header.timestamp_us,
        .type      = CAN_MSG_FRAME,
        .frame = {
            .id    = wire.id,
            .flags = wire.flags,
            .dlc   = wire.dlc,
        },
    };
    memcpy(out.frame.data, buf + USB_CAN_PACKET_HEADER_SIZE + USB_CAN_FRAME_HEADER_SIZE,
           data_len);
    can_queue_push(tx_queue, &out);
}

// Feed one received byte into the COBS frame assembler. On a 0x00 delimiter the
// accumulated frame is decoded, validated and dispatched. An oversized frame is
// dropped until the next delimiter so the stream re-syncs cleanly.
static void rx_assemble_byte(uint8_t b, can_queue_t *tx_queue)
{
    static uint8_t encoded[USB_CAN_MAX_ENCODED];
    static size_t encoded_len;
    static bool overflow;

    if (b == 0x00)
    {
        if (!overflow && encoded_len > 0)
        {
            uint8_t decoded[USB_CAN_MAX_DECODED];
            size_t decoded_len = cobs_decode(encoded, encoded_len, decoded);
            if (decoded_len > 0)
                handle_rx_packet(decoded, decoded_len, tx_queue);
        }
        encoded_len = 0;
        overflow = false;
        return;
    }

    if (encoded_len < sizeof(encoded))
        encoded[encoded_len++] = b;
    else
        overflow = true;
}

void usb_can_task(can_queue_t *rx_queue, can_queue_t *tx_queue)
{
    tud_task();

    if (!tud_vendor_mounted())
        return;

    // Device → Host: drain the CAN RX queue, COBS-framing each packet onto bulk IN.
    can_message_t msg;
    while (tud_vendor_write_available() >= USB_CAN_MAX_ENCODED &&
           can_queue_pop(rx_queue, &msg) == 0)
    {
        uint8_t decoded[USB_CAN_MAX_DECODED];
        size_t decoded_len = encode_message(&msg, decoded);
        if (decoded_len == 0)
            continue;

        uint8_t encoded[USB_CAN_MAX_ENCODED];
        size_t encoded_len = cobs_encode(decoded, decoded_len, encoded);
        encoded[encoded_len++] = 0x00; // Frame delimiter.
        tud_vendor_write(encoded, encoded_len);
    }
    tud_vendor_write_flush();

    // Host → Device: feed the incoming byte stream through the COBS assembler.
    uint8_t chunk[64];
    uint32_t n;
    while ((n = tud_vendor_read(chunk, sizeof(chunk))) > 0)
        for (uint32_t i = 0; i < n; i++)
            rx_assemble_byte(chunk[i], tx_queue);
}

// ---- TinyUSB control request callback --------------------------------------

// Staging buffer for the SET_BITTIMING / SET_DATA_BITTIMING control data stage.
static usb_can_bittiming_t pending_bittiming;

// Post a command event to core 0. data/len carry the command payload (NULL/0 for
// payload-less commands). Drops the event only if the queue is full, which cannot
// happen in practice: core 0 drains the queue every loop and config commands are rare.
static void post_core_event(uint32_t event_id, const void *data, size_t len)
{
    core_event_t event = {.event_id = event_id};
    if (data != NULL && len > 0)
        memcpy(event.event_data, data, len);
    core_event_push(&core_event_queue_1_0, &event);
}

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage,
                                tusb_control_request_t const *request)
{
    if (request->bmRequestType_bit.type != TUSB_REQ_TYPE_VENDOR)
        return false;

    switch (request->bRequest)
    {
    case USB_CAN_REQ_OPEN:
        if (stage == CONTROL_STAGE_SETUP)
        {
            // Drop any stale host→device bytes buffered before this session so the
            // first post-open packet starts on a clean frame boundary.
            tud_vendor_read_flush();
            post_core_event(IPC_CMD_OPEN, NULL, 0);
            return tud_control_status(rhport, request);
        }
        break;

    case USB_CAN_REQ_CLOSE:
        if (stage == CONTROL_STAGE_SETUP)
        {
            post_core_event(IPC_CMD_CLOSE, NULL, 0);
            return tud_control_status(rhport, request);
        }
        break;

    case USB_CAN_REQ_SET_BITTIMING:
        if (stage == CONTROL_STAGE_SETUP)
            return tud_control_xfer(rhport, request, &pending_bittiming,
                                    sizeof(pending_bittiming));
        if (stage == CONTROL_STAGE_ACK)
            post_core_event(IPC_CMD_SET_BITTIMING, &pending_bittiming,
                            sizeof(pending_bittiming));
        break;

    case USB_CAN_REQ_SET_DATA_BITTIMING:
        if (stage == CONTROL_STAGE_SETUP)
            return tud_control_xfer(rhport, request, &pending_bittiming,
                                    sizeof(pending_bittiming));
        if (stage == CONTROL_STAGE_ACK)
            post_core_event(IPC_CMD_SET_DATA_BITTIMING, &pending_bittiming,
                            sizeof(pending_bittiming));
        break;

    case USB_CAN_REQ_SET_MODE:
        if (stage == CONTROL_STAGE_SETUP)
        {
            uint32_t mode = (uint32_t)request->wValue;
            post_core_event(IPC_CMD_SET_MODE, &mode, sizeof(mode));
            return tud_control_status(rhport, request);
        }
        break;

    case USB_CAN_REQ_SET_TERMINATION:
        if (stage == CONTROL_STAGE_SETUP)
        {
            uint32_t enable = (uint32_t)request->wValue;
            post_core_event(IPC_CMD_SET_TERMINATION, &enable, sizeof(enable));
            return tud_control_status(rhport, request);
        }
        break;

    case USB_CAN_REQ_RESTART:
        if (stage == CONTROL_STAGE_SETUP)
        {
            post_core_event(IPC_CMD_RESTART, NULL, 0);
            return tud_control_status(rhport, request);
        }
        break;

    case USB_CAN_REQ_GET_STATUS:
        // Device-to-host: return a snapshot of g_device_status (published by core 0).
        if (stage == CONTROL_STAGE_SETUP)
        {
            static usb_can_status_t status; // must persist through the data stage
            status.fw_major    = FIRMWARE_VERSION_MAJOR;
            status.fw_minor    = FIRMWARE_VERSION_MINOR;
            status.fw_patch    = FIRMWARE_VERSION_PATCH;
            status.bus_state   = g_device_status.bus_state;
            status.tec         = g_device_status.tec;
            status.rec         = g_device_status.rec;
            status.termination = g_device_status.termination;
            status.fault       = g_device_status.fault;
            return tud_control_xfer(rhport, request, &status, sizeof(status));
        }
        break;

    default:
        return false;
    }

    return true;
}

// ---- TinyUSB suspend/resume callbacks --------------------------------------

void tud_suspend_cb(bool remote_wakeup_en)
{
    (void)remote_wakeup_en;
    // The bus is deliberately left open. Suspend also fires on ordinary host autosuspend,
    // and closing here would drop frames the host still expects to be captured.
}

void tud_resume_cb(void)
{
    // Nothing to restore: suspend does not change the CAN bus state.
}
