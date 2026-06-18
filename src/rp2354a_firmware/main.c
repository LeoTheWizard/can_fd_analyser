/**
 * @file main.c
 * @author Leo Walker
 *
 * @brief Main entry point for the RP2354A firmware.
 *
 * @copyright (c) 2025 Leo Walker @ MIT License @cite MIT License
 *
 */

#include <stdlib.h>
#include <stdatomic.h>

#include <pico/stdlib.h>
#include <pico/multicore.h>

#include "core0.h"
#include "core1.h"
#include "main.h"

core_event_queue_t core_event_queue_0_1 = CORE_EVENT_QUEUE_STATIC_INIT;
core_event_queue_t core_event_queue_1_0 = CORE_EVENT_QUEUE_STATIC_INIT;

bool core_event_push(core_event_queue_t *queue, core_event_t *event)
{
    size_t tail = atomic_load_explicit(&queue->tail, memory_order_relaxed);
    size_t next_tail = (tail + 1) & (queue->capacity - 1);

    if (next_tail == atomic_load_explicit(&queue->head, memory_order_acquire))
        return false; // Queue full.

    queue->events[tail] = *event;

    atomic_store_explicit(&queue->tail, next_tail, memory_order_release);
    return true;
}

bool core_event_pop(core_event_queue_t *queue, core_event_t *event)
{
    size_t head = atomic_load_explicit(&queue->head, memory_order_relaxed);

    if (head == atomic_load_explicit(&queue->tail, memory_order_acquire))
        return false; // Queue empty.

    *event = queue->events[head];

    atomic_store_explicit(&queue->head, (head + 1) & (queue->capacity - 1), memory_order_release);
    return true;
}

int main(void)
{
    // Start core 1 program. USB Comms.
    multicore_launch_core1(core1_main);

    // Start core 0 program. CAN Bus Comms.
    core0_main();

    return EXIT_SUCCESS;
}