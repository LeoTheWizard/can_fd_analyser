# Bring-up fixes

Findings from taking two modules from first power-on to sustained two-way traffic. Three
bench sessions, each with its own symptom; all are resolved.

| Session | Symptom | Cause |
| --- | --- | --- |
| 1 | Both nodes latch error-passive on the first frame, never recover | Termination never switched on (1); recovery blocked by an interrupt livelock (2) |
| 2 | One frame gets through, then silence | TEF register bit map wrong, so the read pointer never advanced (9) |
| 3 | Bursts of frames separated by ~1.5 s stalls | `TEFNRFNIE` never set, so the TEF interrupt never fired (13) |

Findings 3-8, 10-12 were found while investigating those and fixed alongside.

## Session 1: both nodes latching error-passive

Sending a single frame between two modules drove both into the yellow
(error-warning/passive) state, and neither recovered — including after
`ip link set canX down/up` on the host.

The symptom has two halves, and they had separate causes: something corrupted every frame
on the wire, and something else made the condition unrecoverable.

### Why the symptom looks the way it does

A CAN transmitter retries a failed frame indefinitely by default. One frame that cannot be
delivered therefore becomes an unbounded retry loop: the transmitter's TEC climbs to 128
(error-passive), while the receiver detects a malformed frame each time and its REC climbs
in parallel. Both nodes land on yellow. Once error-passive, an ACK error no longer
increments TEC, so neither node escalates to bus-off and neither recovers — the pair simply
sits there. Any per-frame corruption produces exactly this signature, which is why the
state alone did not identify the cause.

### 1. The 120 Ω termination was never switched on

`core0.c` drove `GPIO_CAN_120R_ENABLE` with `gpio_put()`, but the pin was never claimed:
no `gpio_init()`, no `gpio_set_dir(..., GPIO_OUT)`. An RP2350 pad comes out of reset with
no function selected and its output driver disabled, so the write landed in the SIO output
latch and never reached the pad. The relay stayed open on both boards.

`g_device_status.termination` was set to 1 regardless, so `GET_STATUS` and the driver's
probe message both reported termination as on. That is why inspecting the hardware did not
reveal it.

Two unterminated nodes: dominant bits drive fine, but recessive recovery has no discharge
path, so the differential voltage decays slowly and the receiver samples dominant where it
should see recessive. Stuff, form and bit errors on essentially every frame.

Fixed by adding `initialise_termination_gpio()` and routing all termination changes through
`set_termination()`, so the published status can no longer disagree with the pin.

### 2. The interrupt loop could livelock, blocking all recovery

The core 0 loop drained interrupts with an unbounded `while (!gpio_get(GPIO_CAN_INT))`,
with `service_ipc()` and `service_can_tx()` outside it. `CERRIF` and `IVMIF` re-assert as
fast as they are cleared while the bus is faulting, and `RXIF` cannot be cleared at all
while the RX FIFO holds frames — so `INT` stayed low and the loop never exited.

Core 0 then stopped reading the IPC queue entirely. `IPC_CMD_RESTART`, `IPC_CMD_CLOSE` and
everything else queued up unread, which is why the host could not bring the modules back.

Fixed by bounding the drain to `CAN_INTERRUPTS_PER_PASS` iterations per loop pass, so IPC
and TX always get a turn.

### 3. Close put the controller to sleep

`IPC_CMD_CLOSE` used `MCP251XFD_OPMODE_SLEEP`. Leaving Sleep on the MCP251xFD is not a
plain `OPMOD` write — the device needs a wake event — so a close/open cycle could strand
the controller asleep, with the subsequent `NORMAL` request timing out silently.

`tud_suspend_cb()` posted the same command, so ordinary USB autosuspend would take the CAN
bus down with no host-visible cause.

Fixed by closing into configuration mode (equally off the bus, no wake sequence needed) and
by making USB suspend leave the bus state alone.

### 4. Bring-up and command failures were silent

Every return code in `initialise_can_controller()` and `service_ipc()` was discarded, so a
device whose controller never came up still enumerated, still answered control requests and
still ACKed everything the host sent. That masks the failure and makes any subsequent
debugging misleading.

This matters beyond hygiene: `mcp251xfd_set_bit_timing()` writes *no* register when it
rejects its arguments. A rejected `SET_BITTIMING` therefore leaves the controller on the
boot-time 500 kbit/s default while the host believes it applied something else — a bitrate
mismatch, which produces the same both-nodes-yellow signature as fix 1.

Fixed by:

- Checking every step of bring-up, latching `CAN_FAULT_INIT` and lighting the red LED on
  failure. A new `can_ready` flag gates every SPI-touching service, so a failed bring-up
  leaves USB responsive for diagnosis instead of driving an unconfigured chip.
- Routing mode changes through `set_opmode()`, which latches `CAN_FAULT_OPMODE`.
- Latching `CAN_FAULT_BITTIMING` and `CAN_FAULT_RECOVERY` on their respective failures.
- Reporting the latched fault in `GET_STATUS`, and logging it at `dev_err` from the driver's
  probe.

### 5. Bus-error diagnostics were sent and then discarded

The firmware already fills in the full `CiBDIAG` breakdown on every error event, but
`lw_can_rx_error()` used only TEC/REC and dropped the rest. Those counters are what
separates the possible causes, so the driver now logs them via `netdev_dbg` (see
Verification for how to switch that on). Read them as:

- **ACK errors dominant** — nobody is acknowledging. Bitrate mismatch, or the peer is not in
  normal mode.
- **stuff / form / CRC errors dominant** — the bus itself is corrupting frames. Bit timing,
  termination or wiring.

### 6. Echo cookie 0 was ambiguous

The device sends cookie 0 when a transmit event has no matching request (for example after
a bus-off reset), but 0 was also a valid host echo index, so an unmatched event completed
echo slot 0 and freed an unrelated skb. The driver now offsets a real index by one and
treats 0 as unmatched.

### 7. Partial-word writes to message RAM (`lw_mcp251xfd`)

`mcp251xfd_transmit()` wrote `data_len` bytes into message RAM. That RAM is word-organised
and rejects partial-word writes, so any DLC that is not a multiple of four (5, 6, 7, and the
FD lengths 12 and 20) was undefined behaviour. Payload writes are now rounded up to a word
boundary.

The read path has the same shape but cannot corrupt chip state, so it was left alone — see
open items.

### 8. RX overflow interrupt was never enabled per FIFO (`lw_mcp251xfd`)

`CiINT.RXOVIF` only aggregates FIFOs whose own `RXOVIE` bit is set, and
`mcp251xfd_configure_fifo()` never set it. `MCP251XFD_INT_RX_OVFLOW` was enabled in
`CiINTE`, so the firmware's hardware-overflow reporting path looked wired up but could never
fire. Now set for every RX FIFO.

## Session 2: one frame, then silence

With termination fixed both modules stayed green, but only the first `cansend` reached
`candump`; everything after it vanished.

### 9. The TEF register bit map was wrong (`lw_mcp251xfd`)

`CiTEFCON` has the same layout as `CiFIFOCONm`, and the (correct) `CiTEFSTA` definitions
confirm the convention, but the `mcp251xfd_tefcon_bits` enum was laid out as though the
interrupt-enable bits followed FSIZE:

| Symbol | Was | Datasheet |
| --- | --- | --- |
| `UINC` | `1 << 14` | `1 << 8` |
| `FRESET` | `1 << 13` | `1 << 10` |
| `FSIZE` | `0x1F << 0` | `0x1F << 24` |
| `RXOVIE` (TEFOVIE) | `1 << 8` | `1 << 3` |
| `TEFERFFIE` (TEFFIE) | `1 << 10` | `1 << 2` |
| `TEFHRFHIE` (TEFHIE) | `1 << 11` | `1 << 1` |
| `TEFNRFNIE` (TEFNEIE) | `1 << 12` | `1 << 0` |

Three consequences, in order of severity:

1. **`mcp251xfd_read_tef()` strobed bit 14, which is unimplemented, so the TEF read pointer
   never advanced.** `TEFSTA.NVIF` stayed set, so `service_can_tef()`'s `while` loop never
   terminated. Core 0 wedged on the first transmit and never returned to `service_can_tx()`
   — hence one frame through, then nothing.
2. **FSIZE landed in the interrupt-enable bits**, so the TEF was configured one entry deep
   rather than eight, and `depth - 1 == 7` switched on the not-empty, half-full and full
   interrupt enables that were meant to stay off.
3. **FRESET was a no-op**, so the TEF was never reset when enabled.

Fixed by correcting the enum, masking the depth into FSIZE, and strobing UINC through a
single-byte write to `CiTEFCON + 1` — matching the pattern `mcp251xfd_transmit()` and
`read_rx_object()` already use, and for the same reason: a full-word write outside
configuration mode is rejected because it touches FSIZE.

The RAM budget comment in `core0.c` was already written for a depth-8 TEF (96 bytes), so it
only becomes accurate now; the total is still 2040 of 2048 bytes.

### 10. The TEF drain loop was unbounded

Fix 2 bounded the outer interrupt loop, but `service_can_tef()` looped on its own inside it,
so a stuck read pointer still wedged core 0. Now bounded by `CAN_TEF_DEPTH`: the FIFO cannot
hold more entries than that, so a read that keeps succeeding means the pointer is not
advancing and continuing would never return.

## Session 3: bursty transmission under load

Sending fast enough stalled transmission for several hundred milliseconds, then released
every queued frame back to back on the wire.

### 11. Lost wakeup between `netif_stop_queue` and the completion path

The burst is the netdev watchdog. `lw_can_tx_timeout()` fires `watchdog_timeo` (1 s) after
the last transmit, kills the in-flight OUT URBs, flushes the echo slots and wakes the queue
— at which point the whole qdisc backlog goes out at once. So the question was what stopped
the queue and left it stopped.

`lw_can_start_xmit()` gated flow control on a separate atomic counter:

```c
if (atomic_inc_return(&priv->tx_active) >= LW_CAN_MAX_TX_URBS)
        netif_stop_queue(netdev);
```

while `lw_can_rx_tx_event()`, running from the RX URB completion, did `atomic_dec()` and
`netif_wake_queue()`. If completions landed between the increment and the
`netif_stop_queue()` — which needs sustained traffic, hence "only when I send fast enough" —
their wakes were no-ops against a queue that was not yet stopped, and the stop then took
effect with slots free and no further completions pending to wake it. The queue stayed shut
until the watchdog.

The underlying flaw is that the context pool already *is* the free-slot state and is already
spinlock-protected, but the flow-control decision used an unsynchronised counter beside it.
Fixed by deleting `tx_active` and deciding from the pool: `lw_can_get_tx_context()` stops the
queue under the same lock that hands out the last context, and `lw_can_put_tx_context()`
wakes it after releasing a context. A claim racing a release then either sees the free slot
or is woken by it, in both orderings.

`lw_can_flush_tx_contexts()` also now takes the lock — it is called from the watchdog and
from `set_mode` while the RX completion path can still be freeing contexts.

### 12. TX cookie FIFO capacity was correct only by coincidence

`TX_COOKIE_CAPACITY` was 16 (15 usable, one slot reserved by the ring). The comment
justified it as "capacity >= TX FIFO depth", but the real bound is every frame the
controller can hold unconfirmed: TX FIFO depth **plus** unread TEF entries, 16 in total.
It only worked because the host caps in-flight frames at `LW_CAN_MAX_TX_URBS` (10), so the
device never actually saw 16 — raising that constant above 15 would have silently started
shifting every echo cookie by one frame. Now derived from the two depths.

### 13. `TEFNEIE` was never set, so the TEF interrupt stopped firing

Regression introduced by fix 9. `CiINT.TEFIF` is a summary flag that only asserts for a TEF
whose own `TEFNRFNIE` bit is set — exactly the way `CiINT.RXIF` is gated by a receive FIFO's
`TFNRFNIE`, which `mcp251xfd_configure_fifo()` sets explicitly. `mcp251xfd_enable_tef()`
never set it.

It worked before only by accident: with `FSIZE` wrongly at bit 0, writing `depth - 1 == 7`
set bits 0, 1 and 2, which happened to include `TEFNRFNIE` (along with two half/full
interrupt enables nothing wanted). Correcting `FSIZE` to bit 24 fixed the depth and silently
removed the interrupt enable.

With `TEFIF` never asserting, `service_can_tef()` was never reached, the TEF never drained
and no `TX_EVENT` reached the host. Every echo slot leaked, the queue stopped once all
`LW_CAN_MAX_TX_URBS` were claimed, and only the netdev watchdog reopened it — one batch of
frames per timeout, indefinitely.

Fixed by setting `TEFNRFNIE` in `mcp251xfd_enable_tef()`.

**The pattern to watch for:** every summary flag in `CiINT` is an OR over sources that each
carry their own enable bit, so enabling a bit in `CiINTE` is only half the wiring. Findings
8 and 13 are both instances. The full set as configured by `configure_can_interrupts()`:

| `CiINTE` bit | Per-source enable | Where set |
| --- | --- | --- |
| `RXIF` | per-FIFO `TFNRFNIE` | `mcp251xfd_configure_fifo()` |
| `TEFIF` | `TEFNRFNIE` | `mcp251xfd_enable_tef()` |
| `RXOVIF` | per-FIFO `RXOVIE` | `mcp251xfd_configure_fifo()` |
| `CERRIF` | none — global | — |
| `IVMIF` | none — global | — |

## Protocol change

`usb_can_status_t._reserved` became `usb_can_status_t.fault`, carrying a `USB_CAN_FAULT_*`
code. The struct is still 8 bytes and every other field is unchanged, so this is
backward-compatible on the wire — older hosts read the byte as the zero it always was.
`struct lw_can_status` in the driver mirrors it.

## Verification

Confirmed on hardware: two modules hold error-active (green) and carry sustained two-way
classic CAN traffic without TX timeouts.

Still to exercise, in order — each depends on the one before:

1. **DLCs 1-7.** Eight-byte frames avoid the partial-word write path entirely, so the
   traffic run so far does not cover finding 7.
2. **Recovery.** Force a fault (unplug one node mid-traffic), confirm the error state is
   reported, then confirm `ip link set canX down; ip link set canX up` recovers.
3. **Termination toggle.** Meter across CANH/CANL: ~120 Ω enabled, open disabled. The relay
   is known to close (finding 1), but `SET_TERMINATION` turning it back off is untested.
4. **CAN FD with BRS**, including the 12- and 20-byte lengths, which are the other
   non-word-multiple payloads.
5. **Sustained-rate ceiling.** Flood with `cangen canX -g 0 -i` and watch `tx_packets`;
   see the throughput note in open items.

### Diagnosing a future TX stall

A TX timeout now dumps the transmit-confirmation tallies beside it:

```
lw_can can0: tx confirmations: received=N completed=N unmatched=N stale=N
```

- `received=0` — no confirmations arriving at all; the device is not draining its TEF.
- `unmatched` climbing — the device is sending cookie 0, so its cookie FIFO ran empty
  against the transmit events; pushes and pops are out of step.
- `stale` climbing — cookies point at slots already freed; misalignment or double
  completion.
- `received ≈ completed` — confirmations are healthy and the stall is elsewhere.

Bus-error detail is available separately, via dynamic debug:

```sh
echo 'module lw_can +p' | sudo tee /sys/kernel/debug/dynamic_debug/control
```

## Open items

- **Error-passive has no host-side recovery path.** SocketCAN only issues a restart on
  bus-off, so a node stuck error-passive still needs a down/up cycle. That now works, but if
  automatic recovery is wanted, the firmware would need to act on the passive state itself.
- **RX reads from message RAM are still unaligned** (`mcp251xfd_read_rx_object`). Reads
  cannot corrupt chip state, unlike writes, so this was left as-is — but if RX corruption
  shows up at specific DLCs, this is the first place to look.
- **`IPC_CMD_SET_TERMINATION` is gated on `can_ready`.** The relay is independent of the
  controller, so termination could reasonably be settable on a device whose bring-up failed.
  Left uniform for a simpler invariant.
- **TX back-pressure is still missing** — a full `can_tx_queue` drops frames with no host
  signal. See `firmware_todo.md` item 4.
- **Sustained throughput is bounded by confirmation latency**, not the bitrate: an echo slot
  is held from transmit until its TX_EVENT returns, so the ceiling is
  `LW_CAN_MAX_TX_URBS` (10) divided by the USB round trip. Waiting for the device is
  deliberate — SocketCAN's local echo means "transmitted on the bus", which only the device
  knows. If it proves to be a real ceiling, the levers are more echo slots and submitting
  several RX URBs instead of the single one `lw_can_start_rx()` keeps in flight, the latter
  shortening the round trip itself.
- **The firmware has no logging channel**, which is what made findings 9 and 13 expensive to
  isolate — both were device-side, and the host can only infer them. `pico_stdio_uart` is
  already linked; a few prints on a spare UART would have answered each in one run. See
  `firmware_todo.md` item 2.
