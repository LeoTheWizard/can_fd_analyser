/**
 * @file ipc.h
 * @brief Inter-core command definitions for core 1 → core 0 communication.
 *
 * Commands are sent through the core_event_queue_1_0 lock-free queue (see main.h).
 * Each command is one core_event_t: event_id is an IPC_CMD_* value and any
 * payload is carried inline in event_data.
 *
 * Payload per command (event_data layout):
 *   IPC_CMD_OPEN              — none
 *   IPC_CMD_CLOSE             — none
 *   IPC_CMD_SET_MODE          — uint32_t opmode (mcp251xfd_opmode_t value)
 *   IPC_CMD_SET_BITTIMING     — usb_can_bittiming_t (nominal phase)
 *   IPC_CMD_SET_DATA_BITTIMING — usb_can_bittiming_t (data phase)
 *   IPC_CMD_SET_TERMINATION   — uint32_t enable (1 = on, 0 = off)
 *   IPC_CMD_RESTART           — none  (recover from bus-off, resume NORMAL)
 *
 * @author Leo Walker
 * @copyright (c) Leo Walker 2025 @ MIT License @cite MIT License
 */

#ifndef _IPC_H_
#define _IPC_H_

#include <stdint.h>

/**
 * @brief CAN bus state reported in device_status_t.bus_state and over the wire
 * (USB_CAN_STATE_* in usb_can_protocol.h share these numeric values).
 */
typedef enum can_bus_state
{
    CAN_BUS_STATE_CONFIG = 0, // Off the bus (config mode / not yet opened).
    CAN_BUS_STATE_ACTIVE,     // Error-active (healthy).
    CAN_BUS_STATE_WARNING,    // Error-warning.
    CAN_BUS_STATE_PASSIVE,    // Error-passive.
    CAN_BUS_STATE_BUS_OFF,    // Bus-off.
} can_bus_state_t;

/**
 * @brief Controller failure latched in device_status_t.fault (USB_CAN_FAULT_* mirrors these).
 * bus_state cannot express a failure on its own: a controller that never left configuration
 * mode is indistinguishable from one that is merely closed.
 */
typedef enum can_fault
{
    CAN_FAULT_NONE = 0,   // No controller failure recorded.
    CAN_FAULT_INIT,       // Controller bring-up failed; the device cannot reach the bus.
    CAN_FAULT_OPMODE,     // An operating-mode change was rejected or timed out.
    CAN_FAULT_BITTIMING,  // Bit-timing segments were rejected; the previous timing still applies.
    CAN_FAULT_RECOVERY,   // Bus-off recovery failed; the controller is still off the bus.
} can_fault_t;

/**
 * @brief Live device status, written by core 0 and read by core 1 (USB control handler).
 * Each field is a single byte so individual reads are atomic; a status snapshot can
 * tolerate momentary cross-field skew, so no lock is used.
 */
typedef struct device_status
{
    volatile uint8_t bus_state;   // can_bus_state_t value.
    volatile uint8_t tec;         // Transmit error counter (last known).
    volatile uint8_t rec;         // Receive error counter (last known).
    volatile uint8_t termination; // 1 if the on-board 120Ω resistor is enabled.
    volatile uint8_t fault;       // can_fault_t value; latched until the next successful bring-up.
} device_status_t;

extern device_status_t g_device_status;

#define IPC_CMD_OPEN              0x01U
#define IPC_CMD_CLOSE             0x02U
#define IPC_CMD_SET_MODE          0x03U
#define IPC_CMD_SET_BITTIMING     0x04U /**< Payload: two packed bit-timing words (nominal). */
#define IPC_CMD_SET_TERMINATION   0x05U /**< Payload: one word — 1 = enable, 0 = disable. */
#define IPC_CMD_SET_DATA_BITTIMING 0x06U /**< Payload: two packed bit-timing words (data phase). */
#define IPC_CMD_RESTART           0x07U /**< No payload: recover from bus-off and resume NORMAL. */

#endif /* _IPC_H_ */
