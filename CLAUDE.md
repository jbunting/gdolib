# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

`gdolib` is an ESP-IDF component (not a standalone app) that drives Chamberlain/LiftMaster garage door openers over Security+ v1 and v2. It is statically linked into a host ESP32 project and exposes a C API in [include/gdo.h](include/gdo.h).

## Build

This repo is consumed as an ESP-IDF component, so it is built from a host project, not on its own. The example under [examples/](examples/) is the canonical host project for sanity-building the library.

```sh
# from a host project that includes this as a component (e.g. examples/)
. $IDF_PATH/export.sh        # if not already on PATH
idf.py build                 # produces build/esp-idf/gdolib/libgdolib.a
idf.py -p <PORT> flash monitor
```

There is no linter or formatter configured. Requires ESP-IDF v4.4+.

The component declares its sources in [CMakeLists.txt](CMakeLists.txt) (`gdo.c`, `gdo_utils.c`, `secplus.c`); new `.c` files must be added there or they will not be compiled.

### Host tests

```sh
make -C tests/host                    # build and run
GDO_TEST_LOG=1 make -C tests/host     # also print gdolib's ESP_LOGx output
```

[tests/host/](tests/host/) compiles the real `gdo.c` (by `#include`, so statics are reachable) against a small fake ESP-IDF in [tests/host/stubs/idf_fake.h](tests/host/stubs/idf_fake.h): byte-accurate UART RX buffers per port, FIFO queues, a log of UART writes, and a clock that fires due `esp_timer`s as it advances. Each test runs in a forked process. One binary per `test_*.c` (picked up automatically). Add a test here before changing protocol handling or the main loop.

- All but `test_multi` come from konnected-io/gdolib, which drives a single opener through globals. The shared [tests/host/harness.h](tests/host/harness.h) maps those names onto one instance (`s_gdo`) so the files stay close to upstream's. It starts the driver through the public API (setting `synced` directly, since tasks are never started), scripts timed opener traffic, and drives the unmodified `gdo_main_task()`. `test_v2` and `test_v1` cover each protocol's decode and commands, `test_api` the lifecycle/setters and door position model, `test_rx_resync` Sec+ v2 RX framing, `test_heartbeat` and `test_obst_verify` the driver's own status requests, `test_tx_queue` packet ownership and the collision check.
- `test_multi` runs three instances with their real tasks (`fake_tasks_enable()`) against three simulated openers that answer, echo and check rolling codes, on pins with TX not inverted and RX inverted. Put anything about isolation between doors, the sync task or `gdo_deinit()` here.

### Debugging the protocol against a live opener

Start with the trace callback (`gdo_set_trace_callback()`; `trace: true` in esphome-gdo), which needs no special build. [docs/live-capture-workflow.md](docs/live-capture-workflow.md) is upstream's procedure for building a debug gdolib, flashing it via ESPHome and correlating the frames.

### Syncing with upstream

This is a fork of konnected-io/gdolib (`master`). Merge it with a merge commit so the next sync has a base. Kept different on purpose: the per-instance context, `invert_tx`/`invert_rx`, the RX parser (finds frames anywhere, never flushes), 150 ms of quiet before each Sec+ v2 send, the position estimate before travel times are known, `OBST_1` flags, the trace callback, bus statistics and `gdo_poll_status()`.

## Architecture

### Three translation units, one library

- [gdo.c](gdo.c) — the entire driver: public API, state machine, packet decode/encode, FreeRTOS tasks, ISRs, timers. Almost all logic lives here.
- [gdo_utils.c](gdo_utils.c) — state-enum-to-string tables (`gdo_door_state_str[]`, etc.) referenced via `extern` in [gdo_priv.h](gdo_priv.h).
- [secplus.c](secplus.c) / [secplus.h](secplus.h) — vendored from [argilo/secplus](https://github.com/argilo/secplus). Pure encode/decode of Security+ v1, v2, and wireline frames. Do not edit unless syncing upstream.

Public surface is [include/gdo.h](include/gdo.h); internals shared between `gdo.c` and `gdo_utils.c` go in [gdo_priv.h](gdo_priv.h).

### Runtime model

The driver supports **multiple concurrent instances** — one per UART port. All per-connection state lives in a heap-allocated `gdo_ctx_t` struct (defined in [gdo_priv.h](gdo_priv.h)); `gdo_init()` allocates one and returns an opaque `gdo_handle_t`, which every other API function takes as its first argument. A pointer to the context (`ctx`) is threaded through every internal function, task, timer callback, and ISR (passed as the FreeRTOS/timer/ISR `arg`, or `args->ctx` for scheduled command/event timers). There are no file-static per-connection globals; the only file-scope statics are tuning constants and the `TAG` fallback used by the stateless helpers in `gdo_utils.c`.

Each instance runs two FreeRTOS tasks plus several ESP timers, communicating through two queues (all fields of its `gdo_ctx_t`):

- **`ctx->event_queue`** — fed by both the UART driver (raw `uart_event_t`) and our own `gdo_event_t` enum values posted from ISRs/timers/API calls. Drained by `gdo_main_task`, which decodes incoming packets, runs the state machine, and fires the user's `gdo_event_callback_t`.
- **`ctx->tx_queue`** — outbound `gdo_tx_message_t` packets. `gdo_main_task` pulls from this queue and writes to UART, respecting `ctx->tx_delay_ms` (min interval between commands).
- **`gdo_main_task`** — the long-lived event loop; receives `ctx` as its task arg.
- **`gdo_sync_task`** — short-lived; auto-detects the opener's protocol on startup, then deletes itself. See "Protocol detection" below.

`ctx->status` is protected by the per-instance `ctx->spinlock` portMUX. `gdo_get_status()` snapshots it under the spinlock; direct readers/writers inside `gdo.c` generally do not lock individual fields, so when adding fields think about whether the existing critical section in `gdo_get_status` is enough.

The `gdo_handle_t` (i.e. `ctx`) being non-NULL is the "is initialized" flag; within a live instance `ctx->tx_queue` and `ctx->main_task_handle` are used as secondary "initialized"/"started" proxies (see `gdo_start` / `gdo_sync`). `gdo_deinit()` tears down the tasks/timers/queues, removes the obstruction ISR handler, and frees the context. Every one-shot timer from `schedule_command()`/`schedule_event()` is on `ctx->scheduled` so that it can be cancelled there; don't create timers holding `ctx` that `gdo_deinit()` doesn't know about. The UART driver owns `event_queue`. TX is left driven at its idle level, which follows `invert_tx` only.

### Protocol detection (Security+ v1 vs v2)

`gdo_sync_task` decides between three protocols at runtime ([gdo.c:823](gdo.c#L823)):
1. Start UART at 1200 baud, even parity (Sec+ v1). Wait for a V1 wall panel to chatter.
2. If a panel is heard → `GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL`.
3. If silent → emulate a V1 panel by polling at 250 ms.
4. If the opener still doesn't respond → switch to 9600 baud, no parity (`GDO_PROTOCOL_SEC_PLUS_V2`) and run the v2 sync handshake (`GET_STATUS` → `GET_OPENINGS` → `GET_PAIRED_DEVICES`).

Callers can short-circuit this by calling `gdo_set_protocol()` before `gdo_start()` (sets `ctx->protocol_forced`). For Sec+ v2 they should also call `gdo_set_client_id()` and `gdo_set_rolling_code()` from persisted storage before `gdo_start()` — otherwise the rolling code starts at 0 and the opener will reject commands.

If `GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL` is explicitly selected, startup listens at the V1 UART settings without transmitting or trying either emulation path. Sync waits up to 5 seconds (`V1_SMART_PANEL_SYNC_TIMEOUT_MS`) for panel status; on timeout it logs an error and reports sync complete with `synced == false`. If the panel is heard later, `update_door_state()` completes the sync itself.

A failed sync without a forced protocol forgets the door state and starts over at V1.

### Status requests the driver makes itself (Sec+ v2)

- **Heartbeat** (`run_heartbeat()`): after 5 minutes without a packet from anyone else it asks for a status. No answer within 2 s means the opener is gone: `synced` is cleared and a new sync starts. It shares `poll_time` with `gdo_poll_status()`, and a host poll within 10 s of a status sends nothing, so a host polling every 5 minutes doesn't double the traffic.
- **Unreadable data** (`ctx->rx_damaged`): one status request, at most every 3 s, and never because of our own echo.
- **Obstructed**: every 6 s until clear, see below.

Packet sizing is protocol-dependent: `GDO_PACKET_SIZE(ctx)` ([gdo_priv.h](gdo_priv.h)) returns 19 for v2, 2 for v1.

### Obstruction sensing (two paths)

Configured via `gdo_config_t.obst_from_status`:
- `false` (default): a GPIO ISR on `obst_in_pin` counts pulses; `obst_timer` periodically classifies pulse density as obstructed/clear.
- `true`: derive obstruction from the opener's own messages; Sec+ v2 only. `OBST_1` comes on both edges. Openers that set flags in its byte2 say which edge it is and are taken at their word (`ctx->obst_has_flags`); for the rest it toggles, corrected by the `PAIR_3_RESP` markers. The status bit lags ~4.4 s and is a backstop; it reads blocked on battery power, which is ignored. While obstructed, `obst_verify_timer` asks for a status every 6 s.

`OBST_1` never changes the door state: a close can still complete after it, and the opener reports a reversal itself.

### Door position model

Position is tracked as 0–10000 (0 = open, 10000 = closed). Openers don't report position directly, so it is estimated while the door moves, using a default travel time until a full open or close has been timed. Estimates stay within 100–9900; exactly 0 or 10000 means the opener itself reported open or closed. `gdo_door_move_to_target()` integrates `open_ms` / `close_ms` (set via `gdo_set_open_duration` / `gdo_set_close_duration`) against elapsed time. If those durations aren't known, `move_to_target` fails with `ESP_ERR_INVALID_STATE`. Some openers ignore STOP while closing: 1.5 s after a partial close's STOP the driver asks for a status, and if the door is still closing it sends OPEN and stops it at the target on the way up.

`toggle_only` mode is for openers without a real status line: there is no "open" or "close" command, only a single toggle, so the driver tracks `last_move_direction` and may schedule a double-toggle to break out of a stopped state ([gdo.c:393](gdo.c#L393)).

## Conventions

- All public functions return `esp_err_t`. Return `ESP_OK` on success and a specific `ESP_ERR_*` on failure — the existing kdoc comments document the contract for each.
- New events go in both `gdo_cb_event_t` (public, in [include/gdo.h](include/gdo.h)) and `gdo_event_type_t` (internal, in [gdo_priv.h](gdo_priv.h)). Public events drive the user callback; internal events drive the queue.
- New state-string entries must be appended in the same order as the enum and to both the enum in [include/gdo.h](include/gdo.h) and the `*_str[]` array in [gdo_utils.c](gdo_utils.c) — they are indexed by enum value.
- License headers: every file is GPL-3.0-or-later. Preserve them; vendored `secplus.*` are also GPL-3.0-or-later but credit Clayton Smith.
