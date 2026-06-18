/**
 * @file main.h
 * @brief Global definitions for the CAN module firmware.
 */

#ifndef _MAIN_H_
#define _MAIN_H_

#include "can_queue.h"

#define FIRMWARE_VERSION "0.1.0"
#define FIRMWARE_VERSION_MAJOR 0
#define FIRMWARE_VERSION_MINOR 1
#define FIRMWARE_VERSION_PATCH 0

extern can_queue_t can_tx_queue;
extern can_queue_t can_rx_queue;

/**
 * @brief Number of slots in a core event queue.
 * @note MUST be a power of two — the index wrap uses a bitwise mask
 *       (& (capacity - 1)) instead of a modulo. One slot is reserved to
 *       distinguish full from empty, so usable depth is CAPACITY - 1.
 */
#define CORE_EVENT_QUEUE_CAPACITY 16u

/**
 * @brief Core event structure for inter-core communication.
 * event_id is an IPC_CMD_* value (see ipc.h); event_data carries the command's
 * payload (e.g. a usb_can_bittiming_t), or is unused for payload-less commands.
 */
typedef struct core_event
{
    uint32_t event_id;
    uint8_t event_data[16];
} core_event_t;

/**
 * @brief Lock-free SPSC ring buffer for inter-core events.
 * head and tail are atomic so no mutex is required: each queue has a single
 * producer (one core) and a single consumer (the other core).
 */
typedef struct core_event_queue
{
    core_event_t events[CORE_EVENT_QUEUE_CAPACITY];
    atomic_size_t head;
    atomic_size_t tail;
    size_t capacity;
} core_event_queue_t;

/**
 * @brief Static initializer for a core_event_queue_t. Use at declaration time.
 */
#define CORE_EVENT_QUEUE_STATIC_INIT \
    {.head = 0, .tail = 0, .capacity = CORE_EVENT_QUEUE_CAPACITY}

extern core_event_queue_t core_event_queue_0_1; // Queue for events from core 0 to core 1
extern core_event_queue_t core_event_queue_1_0; // Queue for events from core 1 to core 0

/**
 * @brief Push an event onto the specified core event queue.
 * @param queue Pointer to the core event queue.
 * @param event Pointer to the core event to push.
 * @return true if the event was successfully pushed, false if the queue is full.
 */
bool core_event_push(core_event_queue_t *queue, core_event_t *event);

/**
 * @brief Pop an event from the specified core event queue.
 * @param queue Pointer to the core event queue.
 * @param event Pointer to the core event structure to fill with the popped event.
 * @return true if an event was successfully popped, false if the queue is empty.
 */
bool core_event_pop(core_event_queue_t *queue, core_event_t *event);

#endif /* _MAIN_H_ */