/* GdoLib - A library for controlling garage door openers.
 * Copyright (C) 2024  Konnected Inc.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef GDO_PRIV_H
#define GDO_PRIV_H

#ifdef __cplusplus
extern "C" {
#endif // __cplusplus

#include <esp_timer.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "gdo.h"
#include "esp_log.h"

#define RX_BUFFER_SIZE 160
// User callbacks run in the main task, on top of its own 320 byte RX buffer.
#define GDO_MAIN_TASK_STACK_SIZE 6144
// A whole V2 packet, break included, takes about 23ms at 9600 baud. A break
// older than this no longer has a packet on the way.
#define RX_PENDING_TIMEOUT_MS 60
// Bytes of one V2 packet follow each other directly, so a longer pause ends it.
#define V2_PARTIAL_TIMEOUT_MS 30
// Our own packet comes back within this long after it was sent.
#define V2_ECHO_WINDOW_MS 50
// A status this long after a poll is no longer its answer.
#define POLL_ANSWER_TIMEOUT_MS 3000
// Quiet time to leave on a V2 bus after any packet, ours or not, before sending.
// Openers can miss packets that come closer together, and nothing resends them.
#define V2_MIN_GAP_MS 150
#define GDO_PACKET_SIZE(ctx) (((ctx)->status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) ? 19UL : 2UL)

/* Fallback log tag used by the stateless helpers in gdo_utils.c. gdo.c logs
 * against the per-instance ctx->tag (which embeds the UART port number). */
static const char *TAG __attribute__((unused)) = "gdolib";

typedef enum {
    GDO_CMD_UNKNOWN = 0x000,
    GDO_CMD_GET_STATUS = 0x080,
    GDO_CMD_STATUS = 0x081,
    GDO_CMD_OBST_1 = 0x084,
    GDO_CMD_OBST_2 = 0x085,
    GDO_CMD_BATTERY_STATUS = 0x09d,
    GDO_CMD_PAIR_3 = 0x0a0,
    GDO_CMD_PAIR_3_RESP = 0x0a1,
    GDO_CMD_LEARN = 0x181,
    GDO_CMD_LOCK = 0x18c,
    GDO_CMD_DOOR_ACTION = 0x280,
    GDO_CMD_LIGHT = 0x281,
    GDO_CMD_MOTOR_ON = 0x284,
    GDO_CMD_MOTION = 0x285,
    GDO_CMD_GET_PAIRED_DEVICES = 0x307,
    GDO_CMD_PAIRED_DEVICES = 0x308,
    GDO_CMD_CLEAR_PAIRED_DEVICES = 0x30D,
    GDO_CMD_LEARN_1 = 0x391,
    GDO_CMD_PING = 0x392,
    GDO_CMD_PING_RESP = 0x393,
    GDO_CMD_PAIR_2 = 0x400,
    GDO_CMD_PAIR_2_RESP = 0x401,
    GDO_CMD_SET_TTC = 0x402,
    GDO_CMD_CANCEL_TTC = 0x408,
    GDO_CMD_TTC = 0x40a,
    GDO_CMD_GET_OPENINGS = 0x48b,
    GDO_CMD_OPENINGS = 0x48c,
    GDO_CMD_MAX,
} gdo_command_t;

typedef enum {
    V1_CMD_MIN = 0x2F,
    V1_CMD_TOGGLE_DOOR_PRESS = 0x30,
    V1_CMD_TOGGLE_DOOR_RELEASE = 0x31,
    V1_CMD_TOGGLE_LIGHT_PRESS = 0x32,
    V1_CMD_TOGGLE_LIGHT_RELEASE = 0x33,
    V1_CMD_TOGGLE_LOCK_PRESS = 0x34,
    V1_CMD_TOGGLE_LOCK_RELEASE = 0x35,
    V1_CMD_TOGGLE_MAX = 0x36,
    V1_CMD_QUERY_DOOR_STATUS_0x37 = 0x37,
    V1_CMD_QUERY_DOOR_STATUS = 0x38,
    V1_CMD_OBSTRUCTION = 0x39,
    V1_CMD_QUERY_OTHER_STATUS = 0x3A,
    V1_CMD_MAX = 0x3B,
} gdo_v1_command_t;

typedef enum {
    GDO_EVENT_TX_PENDING = UART_EVENT_MAX + 1,
    GDO_EVENT_SYNC_COMPLETE,
    GDO_EVENT_OBST,
    GDO_EVENT_DOOR_POSITION_UPDATE,
    GDO_EVENT_LIGHT_UPDATE,
    GDO_EVENT_LOCK_UPDATE,
    GDO_EVENT_MOTOR_UPDATE,
    GDO_EVENT_BUTTON_UPDATE,
    GDO_EVENT_BATTERY_UPDATE,
    GDO_EVENT_LEARN_UPDATE,
    GDO_EVENT_OPENINGS_UPDATE,
    GDO_EVENT_MOTION_UPDATE,
    GDO_EVENT_TTC_UPDATE,
    GDO_EVENT_PAIRED_DEVICES_UPDATE,
    GDO_EVENT_DOOR_OPEN_DURATION_MEASUREMENT,
    GDO_EVENT_DOOR_CLOSE_DURATION_MEASUREMENT,
    GDO_EVENT_MAX,
} gdo_event_type_t;

typedef enum {
    GDO_LIGHT_ACTION_OFF = 0,
    GDO_LIGHT_ACTION_ON,
    GDO_LIGHT_ACTION_TOGGLE,
    GDO_LIGHT_ACTION_MAX,
} gdo_light_action_t;

typedef enum {
    GDO_LOCK_ACTION_UNLOCK,
    GDO_LOCK_ACTION_LOCK,
    GDO_LOCK_ACTION_TOGGLE,
    GDO_LOCK_ACTION_MAX,
} gdo_lock_action_t;

typedef enum {
    GDO_DOOR_ACTION_CLOSE = 0,
    GDO_DOOR_ACTION_OPEN,
    GDO_DOOR_ACTION_TOGGLE,
    GDO_DOOR_ACTION_STOP,
    GDO_DOOR_ACTION_MAX,
} gdo_door_action_t;

typedef enum {
    GDO_LEARN_ACTION_DEACTIVATE = 0,
    GDO_LEARN_ACTION_ACTIVATE,
    GDO_LEARN_ACTION_MAX,
} gdo_learn_action_t;

typedef struct {
    int64_t sleep_micros;
    uint8_t count;
} gdo_obstruction_stats_t;

/* Forward declaration; full definition below. Scheduled-command/event timers
 * carry a back-pointer to the owning instance so their callbacks can operate on
 * the right context. */
struct gdo_ctx;

typedef struct {
    gdo_command_t cmd;
    uint32_t sent_ms;
    uint8_t *packet;
} gdo_tx_message_t;

/* A one-shot timer waiting to send a command or event. First member of both argument
 * structs below. gdo_ctx keeps a list of them so that gdo_deinit() can cancel them. */
typedef struct gdo_sched {
    struct gdo_ctx *ctx;
    struct gdo_sched *next;
    esp_timer_handle_t timer;
} gdo_sched_t;

typedef struct {
    gdo_sched_t sched;
    uint32_t cmd;
    bool door_cmd;
    uint8_t nibble;
    uint8_t byte1;
    uint8_t byte2;
} gdo_sched_cmd_args_t;

typedef struct {
    gdo_sched_t sched;
    gdo_event_type_t event;
} gdo_sched_evt_args_t;

typedef union {
    gdo_event_type_t gdo_event;
    uart_event_t uart_event;
} gdo_event_t;

/**
 * @brief Per-connection driver context.
 * @details Every piece of state that used to be a file-static global in gdo.c
 * lives here so multiple garage door openers (one per UART port) can be driven
 * concurrently. A pointer to this struct is the public gdo_handle_t and is
 * threaded through every internal function, task, timer and ISR.
 */
struct gdo_ctx {
    gdo_status_t status;
    gdo_config_t config;
    gdo_event_callback_t event_callback;
    void *user_cb_arg;
    gdo_trace_callback_t trace_callback;
    void *trace_cb_arg;
    bool protocol_forced;
    uint32_t door_start_moving_ms;
    uint32_t tx_delay_ms;
    TaskHandle_t main_task_handle;
    TaskHandle_t sync_task_handle;
    QueueHandle_t tx_queue;
    QueueHandle_t event_queue;
    esp_timer_handle_t motion_detect_timer;
    esp_timer_handle_t door_position_sync_timer;
    esp_timer_handle_t obst_timer;
    esp_timer_handle_t obst_verify_timer;       // only with obst_from_status
    esp_timer_handle_t close_stop_verify_timer;
    esp_timer_handle_t v1_status_timer;         // only while emulating a Sec+ 1.0 panel
    gdo_sched_t *scheduled;
    gdo_obstruction_stats_t obst_stats;
    portMUX_TYPE spinlock;
    char tag[16]; // per-instance log tag, e.g. "gdolib-1" (UART port number)

    /* State that previously lived in function-static variables; per-instance. */
    int64_t door_start_opening;
    int64_t door_start_closing;
    gdo_bus_stats_t bus_stats;
    uint32_t echo_due_time; // when we last sent a packet whose echo hasn't come back; 0 = none
    uint32_t poll_time;     // when a status poll was queued that isn't answered yet; 0 = none
    uint32_t last_v2_tx_time; // when our last packet had been sent; 0 = none yet
    bool rx_damaged;          // something unreadable came in; the main task asks for a status
    bool close_stop_verifying; // the next status tells whether a partial close obeyed STOP
    bool close_reversing;      // it didn't, so the door was told to open

    /* Heartbeat: does the opener still answer? */
    uint32_t last_rx_time;    // last valid packet from anyone else
    uint32_t last_status_time; // last status from the opener; 0 = none yet
    bool heartbeat_pending;
    uint32_t heartbeat_time;

    /* Obstruction from status */
    // Anchor for the STATUS guard: the last time obstruction state was settled.
    uint32_t last_obstruction_time;
    // Anchor for the OBST_1 edge debounce. Deliberately separate from last_obstruction_time:
    // STATUS frames arrive unrelated to beam edges, so anchoring the edge debounce to them lets
    // a routine STATUS clear swallow a genuine break edge that happens to land within
    // OBST_EDGE_DEBOUNCE_MS of it, inverting the toggle phase. Only real obstruction *edges*
    // stamp this: an OBST_1 toggle, or an authoritative 0x0e/0x09 (whose trailing clear-edge
    // OBST_1 ~471ms later must still be suppressed).
    uint32_t last_obst_edge_time;
    // Set once the opener has confirmed a *sustained* obstruction (PAIR_3_RESP 0x0e or a
    // STATUS obstructed bit). While set, OBST_1 repeats are ignored and the clear is taken
    // from PAIR_3_RESP 0x09 / the STATUS bit rather than from an OBST_1 toggle.
    bool obst_confirmed;
    // Armed by an authoritative PAIR_3_RESP 0x09 clear; consumed by the single trailing
    // clear-edge OBST_1 that follows it. One-shot and time-bounded (see
    // OBST_TRAILING_EDGE_WINDOW_MS) so it cannot swallow a later genuine obstruction.
    bool obst_trailing_edge_pending;
    bool obst_has_flags; // this opener says in OBST_1 which edge it is
    uint8_t v1_status_index;
};
typedef struct gdo_ctx gdo_ctx_t;

const char* cmd_to_string(gdo_command_t cmd);
const char* v1_cmd_to_string(gdo_v1_command_t cmd);
void print_buffer(gdo_protocol_type_t protocol, uint8_t* buf, bool is_tx);

extern const char *gdo_door_state_str[];
extern const char *gdo_light_state_str[];
extern const char *gdo_lock_state_str[];
extern const char *gdo_motion_state_str[];
extern const char *gdo_obstruction_state_str[];
extern const char *gdo_motor_state_str[];
extern const char *gdo_button_state_str[];
extern const char *gdo_battery_state_str[];
extern const char *gdo_learn_state_str[];
extern const char *gdo_paired_device_type_str[];
extern const char *gdo_light_action_str[];
extern const char *gdo_lock_action_str[];
extern const char *gdo_protocol_type_str[];

#ifdef __cplusplus
}
#endif // __cplusplus
#endif // GDO_PRIV_H
