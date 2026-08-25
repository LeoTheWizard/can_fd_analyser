/**
 * @file core0.c
 * @brief Core 0 program — CAN bus handling.
 *
 * Owns the MCP251xFD controller over SPI.
 * Responsibilities:
 *   - Initialise SPI, MCP251xFD, GPIO.
 *   - Service the MCP251xFD interrupt: read received frames, report errors.
 *   - Drain can_tx_queue and submit frames to the MCP251xFD TX FIFO.
 *   - Service IPC commands from core 1 (open/close bus, set bitrate/mode).
 *
 * @author Leo Walker
 * @copyright (c) Leo Walker 2025 @ MIT License @cite MIT License
 */

#include "core0.h"
#include "main.h"
#include "hardware_defs.h"
#include "ipc.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <lw_mcp251xfd/mcp251xfd.h>

#include <pico/stdlib.h>
#include <pico/multicore.h>
#include <hardware/spi.h>
#include <hardware/gpio.h>

// ---- Queue storage ---------------------------------------------------------

#define CAN_QUEUE_CAPACITY 1024

// can_queue masks indices with (capacity - 1), so capacity must be a power of two.
_Static_assert((CAN_QUEUE_CAPACITY & (CAN_QUEUE_CAPACITY - 1)) == 0,
               "CAN_QUEUE_CAPACITY must be a power of two");

static can_message_t can_tx_buffer[CAN_QUEUE_CAPACITY];
can_queue_t can_tx_queue = CAN_QUEUE_STATIC_INIT(can_tx_buffer, CAN_QUEUE_CAPACITY);

static can_message_t can_rx_buffer[CAN_QUEUE_CAPACITY];
can_queue_t can_rx_queue = CAN_QUEUE_STATIC_INIT(can_rx_buffer, CAN_QUEUE_CAPACITY);

// ---- MCP251xFD FIFO assignments --------------------------------------------

#define CAN_TX_FIFO 1
#define CAN_RX_FIFO 2

#define CAN_TX_FIFO_DEPTH 8
#define CAN_TEF_DEPTH     8 // Transmit Event FIFO; >= TX FIFO depth so it never overflows.

// Time Base Counter prescaler for a 1 µs tick. The MCP2518FD SYSCLK is the 40 MHz
// oscillator (fosc), and the TBC increments every (prescaler + 1) SYSCLK periods:
// 40 MHz / 40 = 1 MHz = 1 µs.
#define CAN_TBC_PRESCALER_1US 39

// Message RAM is 2 KB. A 64-byte object costs 8 (header) + 64 (payload) bytes, plus
// 4 more when timestamps are enabled: TX = 72, RX = 76 (RX timestamps on), TEF = 12
// (TX timestamps on). Budget:
//   TX(8)x72 + RX(18)x76 + TEF(8)x12 = 576 + 1368 + 96 = 2040 bytes (<= 2048).
// The library's pre-flight RAM check covers only the FIFOs below; the TEF is enabled
// separately in initialise_can_controller(), so keep this total in mind when tuning.
static mcp251xfd_fifo_config_t can_fifo_configs[] = {
    [CAN_TX_FIFO - 1] = {.tx = true, .depth = CAN_TX_FIFO_DEPTH, .payload = MCP251XFD_PLSIZE_64},
    [CAN_RX_FIFO - 1] = {.tx = false, .depth = 18, .payload = MCP251XFD_PLSIZE_64, .timestamps = true},
};

// Pending TX echo cookies, recorded when a frame is submitted and returned when its
// TEF (transmit event) arrives. Single TX FIFO + TEF are in-order, so a plain FIFO
// keeps cookies aligned with completions. Accessed only by core 0 (no locking).
//
// A dropped cookie shifts every later one by a frame, so the FIFO must never fill: size it
// for every frame the controller can hold unconfirmed (TX FIFO plus unread TEF entries),
// plus the slot a head/tail ring reserves to tell full from empty.
#define TX_COOKIE_CAPACITY (CAN_TX_FIFO_DEPTH + CAN_TEF_DEPTH + 1)
static uint32_t tx_cookies[TX_COOKIE_CAPACITY];
static size_t   tx_cookie_head = 0;
static size_t   tx_cookie_tail = 0;

// Latched when a push to can_rx_queue is dropped because the queue is full (host too
// slow); reported to the host as an error message once the queue drains. core 0 only.
static bool rx_overflowed = false;

// ---- Module state ----------------------------------------------------------

static MCP251XFD *can_controller = NULL;

// Live status snapshot, published here by core 0 and read by core 1 for the USB
// GET_STATUS query. Declared in ipc.h.
device_status_t g_device_status = {0};

// ---- SPI platform callbacks ------------------------------------------------

static void spi_transfer_cb(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len)
{
    (void)ctx;
    spi_write_read_blocking(CAN_SPI_PORT, tx, rx, len);
}

static void spi_chip_select_cb(void *ctx, bool selected)
{
    (void)ctx;
    gpio_put(GPIO_CAN_CS, !selected);
}

static void delay_us_cb(uint32_t us)
{
    sleep_us(us);
}

// ---- Initialisation --------------------------------------------------------

static void initialise_spi(void)
{
    spi_init(CAN_SPI_PORT, CAN_SPI_BAUDRATE);
    gpio_set_function(GPIO_CAN_SCK, GPIO_FUNC_SPI);
    gpio_set_function(GPIO_CAN_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(GPIO_CAN_MISO, GPIO_FUNC_SPI);
    gpio_set_function(GPIO_CAN_CS, GPIO_FUNC_SIO);
    gpio_set_dir(GPIO_CAN_CS, GPIO_OUT);
    gpio_put(GPIO_CAN_CS, 1);
}

static void initialise_leds(void)
{
    gpio_init(GPIO_LED_ACTIVITY);
    gpio_init(GPIO_LED_GREEN);
    gpio_init(GPIO_LED_YELLOW);
    gpio_init(GPIO_LED_RED);
    gpio_set_dir(GPIO_LED_ACTIVITY, GPIO_OUT);
    gpio_set_dir(GPIO_LED_GREEN, GPIO_OUT);
    gpio_set_dir(GPIO_LED_YELLOW, GPIO_OUT);
    gpio_set_dir(GPIO_LED_RED, GPIO_OUT);
}

// A pad is function-less and output-disabled out of reset, so gpio_put() on the
// termination pin does nothing until the pin is claimed for SIO and driven out.
static void initialise_termination_gpio(void)
{
    gpio_init(GPIO_CAN_120R_ENABLE);
    gpio_set_dir(GPIO_CAN_120R_ENABLE, GPIO_OUT);
}

// Drive the on-board 120Ω termination relay and publish its state for GET_STATUS.
static void set_termination(bool enabled)
{
    gpio_put(GPIO_CAN_120R_ENABLE, enabled);
    g_device_status.termination = enabled ? 1 : 0;
}

// Record a controller failure for GET_STATUS. The earliest fault since bring-up wins:
// later ones are usually consequences of it, so the first names the real cause.
static void latch_fault(can_fault_t fault)
{
    if (g_device_status.fault == CAN_FAULT_NONE)
        g_device_status.fault = (uint8_t)fault;
}

// The controller only switches mode at the next bus idle, so the timeout must outlast the
// longest frame plus arbitration at the slowest supported bitrate.
#define CAN_OPMODE_TIMEOUT_US 100000u

// Change operating mode, latching a fault if the controller does not reach it. Callers act
// on the return: a refused change leaves the controller wherever it was.
static mcp251xfd_return_t set_opmode(mcp251xfd_opmode_t mode)
{
    mcp251xfd_return_t ret = mcp251xfd_change_opmode(can_controller, mode, CAN_OPMODE_TIMEOUT_US);
    if (ret != MCP251XFD_RETURN_OK)
        latch_fault(CAN_FAULT_OPMODE);
    return ret;
}

// ---- LED status ------------------------------------------------------------
//
// Three status LEDs show CAN bus health — exactly one is lit while the bus is open,
// all off while it is closed:
//   green  — bus open and error-active (healthy)
//   yellow — error-warning or error-passive (degraded, still communicating)
//   red    — bus-off (cannot communicate)
// A fourth LED blinks on TX/RX activity.

// Set the CAN bus state: drives the three status LEDs and publishes it for GET_STATUS.
// Error-warning and error-passive both show yellow; config/offline shows nothing.
static void set_bus_state(can_bus_state_t s)
{
    g_device_status.bus_state = (uint8_t)s;
    gpio_put(GPIO_LED_GREEN, s == CAN_BUS_STATE_ACTIVE);
    gpio_put(GPIO_LED_YELLOW, s == CAN_BUS_STATE_WARNING || s == CAN_BUS_STATE_PASSIVE);
    gpio_put(GPIO_LED_RED, s == CAN_BUS_STATE_BUS_OFF);
}

// Activity LED: pulse-stretched so a single frame is a visible blink and continuous
// traffic shows as a steady blink. Driven from the core 0 loop only (no locking).
#define ACTIVITY_ON_US 20000u  // minimum on time per blink
#define ACTIVITY_OFF_US 20000u // minimum off time between blinks

static bool activity_pending = false; // traffic seen since the last blink started
static bool activity_led_on = false;
static uint32_t activity_changed_us = 0;

static void note_activity(void)
{
    activity_pending = true;
}

static void service_activity_led(void)
{
    uint32_t now = time_us_32();

    if (activity_led_on)
    {
        if (now - activity_changed_us >= ACTIVITY_ON_US)
        {
            gpio_put(GPIO_LED_ACTIVITY, 0);
            activity_led_on = false;
            activity_changed_us = now;
        }
    }
    else if (activity_pending && now - activity_changed_us >= ACTIVITY_OFF_US)
    {
        activity_pending = false;
        gpio_put(GPIO_LED_ACTIVITY, 1);
        activity_led_on = true;
        activity_changed_us = now;
    }
}

static void initialise_can_int_gpio(void)
{
    gpio_init(GPIO_CAN_INT);
    gpio_set_dir(GPIO_CAN_INT, GPIO_IN);
    gpio_pull_up(GPIO_CAN_INT);
}

static bool configure_can_filters(void)
{
    // Accept all frames into the RX FIFO; SocketCAN filters host-side.
    return mcp251xfd_configure_filter(can_controller, 0, 0x000, 0x000, false, CAN_RX_FIFO) ==
           MCP251XFD_RETURN_OK;
}

static bool configure_can_interrupts(void)
{
    return mcp251xfd_configure_interrupts(can_controller,
                                          MCP251XFD_INT_RX |
                                              MCP251XFD_INT_TEF |
                                              MCP251XFD_INT_CAN_ERROR |
                                              MCP251XFD_INT_RX_OVFLOW |
                                              MCP251XFD_INT_INVALID) == MCP251XFD_RETURN_OK;
}

// True once the controller is configured and safe to drive. Every SPI-touching
// service is gated on it, so a failed bring-up leaves USB responsive for diagnosis.
static bool can_ready = false;

// Bring the controller up. Every step needs the previous one to have left the chip in
// configuration mode, so the first failure abandons the rest.
static bool configure_can_controller(void)
{
    mcp251xfd_config_t cfg = {
        .elapsed_us = time_us_32,
        .delay_func = delay_us_cb,
        .chip_enable = spi_chip_select_cb,
        .spi_transfer = spi_transfer_cb,
        .iface = CAN_SPI_PORT,
        .fosc = MCP251XFD_FOSC_40MHZ,
        .nominal_baud = CAN_BAUD_500KBPS,
        .data_baud = CAN_BAUD_500KBPS,
        .enable_ecc = false,
        .model = MODEL_MCP2518FD,
        .fifo_configs = can_fifo_configs,
        .fifo_count = sizeof(can_fifo_configs) / sizeof(can_fifo_configs[0]),
    };

    if (mcp251xfd_initialise(can_controller, &cfg) != MCP251XFD_RETURN_OK)
        return false;

    // FIFOs are set up by mcp251xfd_initialise from cfg; filters and interrupts are not.
    if (!configure_can_filters() || !configure_can_interrupts())
        return false;

    // Time Base Counter (1 µs tick): the single timestamp source for received frames
    // (RXTSEN) and transmit events (TEF).
    if (mcp251xfd_configure_timestamp(can_controller, true, CAN_TBC_PRESCALER_1US) !=
        MCP251XFD_RETURN_OK)
        return false;

    // Transmit Event FIFO: confirms transmitted frames back to the host, stamped from the
    // same counter as the RX path.
    mcp251xfd_tef_config_t tef_cfg = {.depth = CAN_TEF_DEPTH, .timestamps = true};
    return mcp251xfd_enable_tef(can_controller, &tef_cfg) == MCP251XFD_RETURN_OK;
}

static void initialise_can_controller(void)
{
    if (can_controller != NULL)
    {
        mcp251xfd_destroy_instance(can_controller);
        can_controller = NULL;
    }

    can_ready = false;
    g_device_status.fault = CAN_FAULT_NONE;

    can_controller = mcp251xfd_create_instance();

    if (can_controller == NULL || !configure_can_controller())
    {
        latch_fault(CAN_FAULT_INIT);
        // Red otherwise means bus-off; both mean the device cannot carry traffic.
        gpio_put(GPIO_LED_RED, 1);
        return;
    }

    set_termination(true);

    // Stay in configuration mode (off the bus) until the host opens the interface;
    // IPC_CMD_OPEN transitions to NORMAL, so the device does not drive or ACK the bus yet.
    set_bus_state(CAN_BUS_STATE_CONFIG);
    can_ready = true;
}

// ---- Helpers ---------------------------------------------------------------

// Push to the RX queue; if it is full, latch rx_overflowed so the drop is reported.
static bool rx_queue_push(const can_message_t *msg)
{
    if (can_queue_push(&can_rx_queue, msg) != 0)
    {
        rx_overflowed = true;
        return false;
    }
    return true;
}

static void tx_cookie_push(uint32_t cookie)
{
    size_t next = (tx_cookie_head + 1) % TX_COOKIE_CAPACITY;
    if (next == tx_cookie_tail)
        return; // Unreachable while the capacity above holds; dropping desyncs the rest.
    tx_cookies[tx_cookie_head] = cookie;
    tx_cookie_head = next;
}

static uint32_t tx_cookie_pop(void)
{
    if (tx_cookie_tail == tx_cookie_head)
        return 0; // Hosts reserve cookie 0 for "unmatched" (e.g. after a bus-off reset).
    uint32_t cookie = tx_cookies[tx_cookie_tail];
    tx_cookie_tail = (tx_cookie_tail + 1) % TX_COOKIE_CAPACITY;
    return cookie;
}

static void tx_cookie_reset(void)
{
    tx_cookie_head = tx_cookie_tail = 0;
}

// ---- CAN interrupt service -------------------------------------------------

// Current Time Base Counter value, for events not tied to a specific frame
// (bus errors, software overflow) so they share the RX/TX timestamp source.
static uint32_t can_now_timestamp(void)
{
    uint32_t now = 0;
    mcp251xfd_get_timestamp(can_controller, &now);
    return now;
}

static void service_can_rx(void)
{
    uint8_t pending = 0;
    if (mcp251xfd_rx_pending(can_controller, CAN_RX_FIFO, &pending) != MCP251XFD_RETURN_OK)
        return;

    while (pending > 0)
    {
        can_message_t msg = {0};
        msg.type = CAN_MSG_FRAME;

        if (mcp251xfd_get_received(can_controller, CAN_RX_FIFO, &msg.frame) != MCP251XFD_RETURN_OK)
            break;

        // Hardware timestamp captured by the controller when the frame arrived.
        msg.timestamp = msg.frame.timestamp;

        rx_queue_push(&msg);
        note_activity();
        pending--;
    }
}

// Cap how often bus-error events are sent to the host. A sustained bus fault can
// oscillate the controller between error states thousands of times a second; left
// unthrottled that floods the USB pipe and starves real frames (and can wedge the
// host RX path). Device status and the LED are refreshed every interrupt — only the
// host-bound error events are rate-limited.
#define CAN_ERROR_REPORT_MIN_INTERVAL_US 50000u // ~20 error events/sec max.

static void service_can_error(uint32_t int_flags)
{
    static uint32_t last_emit_us;
    static can_bus_state_t last_emitted_state = CAN_BUS_STATE_CONFIG;
    static bool pending_rx_overflow;

    mcp251xfd_error_state_t state = {0};
    mcp251xfd_get_error_state(can_controller, &state);

    // Keep the live device status and LED current on every interrupt (no USB cost).
    g_device_status.tec = state.tec;
    g_device_status.rec = state.rec;

    can_bus_state_t new_state;
    if (state.bus_off)
        new_state = CAN_BUS_STATE_BUS_OFF;
    else if (state.tx_passive || state.rx_passive)
        new_state = CAN_BUS_STATE_PASSIVE;
    else if (state.error_warn)
        new_state = CAN_BUS_STATE_WARNING;
    else
        new_state = CAN_BUS_STATE_ACTIVE;
    set_bus_state(new_state);

    // Clear and latch any RX overflow so the next emitted report still carries it,
    // even if this interrupt is throttled. Clearing also stops RXOVIF re-asserting.
    if (int_flags & MCP251XFD_INT_RX_OVFLOW)
    {
        bool overflowed = false;
        mcp251xfd_get_rx_overflow(can_controller, CAN_RX_FIFO, &overflowed);
        if (overflowed)
            pending_rx_overflow = true;
    }

    bool bus_off_edge = (new_state == CAN_BUS_STATE_BUS_OFF &&
                         last_emitted_state != CAN_BUS_STATE_BUS_OFF);

    // Drop pending TX cookies once, on entry to bus-off, so they don't mis-pair with
    // later transmit events. Recovery is host-controlled (IPC_CMD_RESTART) to respect
    // SocketCAN restart semantics and to avoid blocking this loop in the recovery wait.
    if (bus_off_edge)
        tx_cookie_reset();

    // Report bus-off immediately (rare, critical); otherwise emit at most one event
    // per throttle window, collapsing an error storm into a periodic summary. The
    // diagnostics read clears CiBDIAG, so each summary aggregates errors since the last.
    uint32_t now = time_us_32();
    if (!bus_off_edge && (uint32_t)(now - last_emit_us) < CAN_ERROR_REPORT_MIN_INTERVAL_US)
        return;

    can_message_t msg = {0};
    msg.type             = CAN_MSG_ERROR;
    msg.timestamp        = can_now_timestamp();
    msg.error.rec        = state.rec;
    msg.error.tec        = state.tec;
    msg.error.error_warn = state.error_warn;
    msg.error.rx_passive = state.rx_passive;
    msg.error.tx_passive = state.tx_passive;
    msg.error.bus_off    = state.bus_off;
    msg.error.rx_overflow = pending_rx_overflow;

    mcp251xfd_diagnostics_t diag = {0};
    if (mcp251xfd_read_diagnostics(can_controller, &diag) == MCP251XFD_RETURN_OK)
    {
        msg.error.nominal_rx_errors = diag.nominal_rx_errors;
        msg.error.nominal_tx_errors = diag.nominal_tx_errors;
        msg.error.data_rx_errors = diag.data_rx_errors;
        msg.error.data_tx_errors = diag.data_tx_errors;
        msg.error.error_frame_count = diag.error_frame_count;
        msg.error.nbit0_err = diag.nbit0_err;
        msg.error.nbit1_err = diag.nbit1_err;
        msg.error.nack_err = diag.nack_err;
        msg.error.nform_err = diag.nform_err;
        msg.error.nstuff_err = diag.nstuff_err;
        msg.error.ncrc_err = diag.ncrc_err;
        msg.error.dbit0_err = diag.dbit0_err;
        msg.error.dbit1_err = diag.dbit1_err;
        msg.error.dform_err = diag.dform_err;
        msg.error.dstuff_err = diag.dstuff_err;
        msg.error.dcrc_err = diag.dcrc_err;
        msg.error.txbo_err = diag.txbo_err;
        msg.error.dlc_mismatch = diag.dlc_mismatch;
    }

    rx_queue_push(&msg);
    pending_rx_overflow = false;
    last_emit_us = now;
    last_emitted_state = new_state;
}

// Drain the Transmit Event FIFO, emitting a confirmation per transmitted frame. Bounded by
// the TEF depth: the FIFO cannot hold more, so a read that keeps succeeding means the read
// pointer is not advancing and looping further would never return.
static void service_can_tef(void)
{
    mcp251xfd_tef_entry_t entry;
    for (unsigned i = 0; i < CAN_TEF_DEPTH; i++)
    {
        if (mcp251xfd_read_tef(can_controller, &entry) != MCP251XFD_RETURN_OK)
            break;

        can_message_t msg = {0};
        msg.type            = CAN_MSG_TX_EVENT;
        msg.timestamp       = entry.timestamp; // Hardware timestamp at transmission.
        msg.tx_event.cookie = tx_cookie_pop();
        msg.tx_event.id     = entry.id;
        msg.tx_event.flags  = entry.flags;
        msg.tx_event.dlc    = entry.dlc;
        rx_queue_push(&msg);
    }
}

static void service_can_interrupt(void)
{
    uint32_t flags = 0;
    if (mcp251xfd_get_interrupt_flags(can_controller, &flags) != MCP251XFD_RETURN_OK)
        return;

    if (flags & MCP251XFD_INT_RX)
        service_can_rx();

    if (flags & MCP251XFD_INT_TEF)
        service_can_tef();

    if (flags & (MCP251XFD_INT_CAN_ERROR | MCP251XFD_INT_RX_OVFLOW | MCP251XFD_INT_INVALID))
        service_can_error(flags);

    mcp251xfd_clear_interrupt_flags(can_controller, flags);
}

// ---- TX service ------------------------------------------------------------

static void service_can_tx(void)
{
    can_message_t msg;
    while (can_queue_peek(&can_tx_queue, &msg) == 0)
    {
        mcp251xfd_return_t ret = mcp251xfd_transmit(can_controller, CAN_TX_FIFO, &msg.frame);
        if (ret == MCP251XFD_RETURN_TX_FIFO_FULL)
            break; // Leave the frame in the queue; retry next iteration.

        // Record the host's echo cookie so the matching TEF event can return it.
        tx_cookie_push((uint32_t)msg.timestamp);
        can_queue_pop(&can_tx_queue, &msg);
        note_activity();
    }
}

// ---- IPC service -----------------------------------------------------------

// Timeout for the 128 x 11 recessive bits the CAN standard requires before a bus-off node
// may rejoin: ~2.8 ms at 500 kbit/s, and proportionally longer on slower buses.
#define CAN_RECOVERY_TIMEOUT_US 200000u

// Apply one phase's bit-timing segments. Registers are writable only in configuration
// mode; the controller stays there so IPC_CMD_OPEN puts it back on the bus.
static void apply_bit_timing(const uint8_t *payload, bool data_phase)
{
    usb_can_bittiming_t bt;
    memcpy(&bt, payload, sizeof(bt));

    mcp251xfd_bit_timing_t timing = {
        .brp   = bt.brp,
        .tseg1 = bt.tseg1,
        .tseg2 = bt.tseg2,
        .sjw   = bt.sjw,
    };

    if (set_opmode(MCP251XFD_OPMODE_CONFIG) != MCP251XFD_RETURN_OK)
        return;

    const mcp251xfd_bit_timing_t *nominal = data_phase ? NULL : &timing;
    const mcp251xfd_bit_timing_t *data = data_phase ? &timing : NULL;

    // A rejected timing leaves the previous registers intact, so the device keeps running at
    // a bitrate the host does not expect; the fault code is the only signal of that.
    if (mcp251xfd_set_bit_timing(can_controller, nominal, data) != MCP251XFD_RETURN_OK)
        latch_fault(CAN_FAULT_BITTIMING);
}

static void service_ipc(void)
{
    core_event_t event;
    while (core_event_pop(&core_event_queue_1_0, &event))
    {
        // Commands are drained even when the controller is unusable, so a wedged bring-up
        // cannot backlog the queue and starve later ones.
        if (!can_ready)
            continue;

        switch (event.event_id)
        {
        case IPC_CMD_OPEN:
            if (set_opmode(MCP251XFD_OPMODE_NORMAL) == MCP251XFD_RETURN_OK)
                set_bus_state(CAN_BUS_STATE_ACTIVE);
            break;

        case IPC_CMD_CLOSE:
            // Configuration mode, not sleep: it is equally off the bus but needs no wake
            // sequence, so a close/open cycle cannot strand the controller asleep.
            if (set_opmode(MCP251XFD_OPMODE_CONFIG) == MCP251XFD_RETURN_OK)
                set_bus_state(CAN_BUS_STATE_CONFIG);
            break;

        case IPC_CMD_SET_MODE:
        {
            uint32_t mode;
            memcpy(&mode, event.event_data, sizeof(mode));
            set_opmode((mcp251xfd_opmode_t)mode);
            break;
        }

        case IPC_CMD_SET_BITTIMING:
            apply_bit_timing(event.event_data, false);
            break;

        case IPC_CMD_SET_DATA_BITTIMING:
            apply_bit_timing(event.event_data, true);
            break;

        case IPC_CMD_SET_TERMINATION:
        {
            uint32_t enable;
            memcpy(&enable, event.event_data, sizeof(enable));
            set_termination(enable != 0);
            break;
        }

        case IPC_CMD_RESTART:
            // Blocks until the controller completes the CAN recovery sequence; restart is
            // rare and host-initiated, so stalling this loop is acceptable.
            if (mcp251xfd_recover_bus_off(can_controller, CAN_RECOVERY_TIMEOUT_US) !=
                MCP251XFD_RETURN_OK)
            {
                latch_fault(CAN_FAULT_RECOVERY);
                break;
            }
            tx_cookie_reset();
            g_device_status.tec = 0;
            g_device_status.rec = 0;
            set_bus_state(CAN_BUS_STATE_ACTIVE);
            break;

        default:
            break;
        }
    }
}

// If an earlier RX-queue push was dropped, retry reporting it now that the queue may
// have drained. Sends a minimal error message flagging the software overflow.
static void service_sw_overflow_report(void)
{
    if (!rx_overflowed)
        return;

    can_message_t msg = {0};
    msg.type = CAN_MSG_ERROR;
    msg.timestamp = can_now_timestamp();
    msg.error.sw_overflow = 1;

    if (can_queue_push(&can_rx_queue, &msg) == 0)
        rx_overflowed = false;
}

// ---- Entry point -----------------------------------------------------------

// Interrupts serviced per loop pass. A faulting bus re-asserts CERRIF/IVMIF as fast as it
// is cleared, and RXIF cannot be cleared at all while the RX FIFO holds frames, so an
// unbounded drain would never return to the IPC and TX work below.
#define CAN_INTERRUPTS_PER_PASS 8u

void core0_main(void)
{
    initialise_spi();
    initialise_leds();
    initialise_termination_gpio();
    initialise_can_int_gpio();
    initialise_can_controller();

    while (true)
    {
        service_ipc();

        if (can_ready)
        {
            // INT is active-low and stays asserted until all MCP251xFD flags are cleared.
            for (unsigned i = 0; i < CAN_INTERRUPTS_PER_PASS && !gpio_get(GPIO_CAN_INT); i++)
                service_can_interrupt();

            service_can_tx();
            service_sw_overflow_report();
        }

        service_activity_led();
    }
}
