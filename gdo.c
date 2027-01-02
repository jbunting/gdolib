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

#include "secplus.h"
#include "gdo_priv.h"
#include <string.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

#define __STDC_FORMAT_MACROS 1
#include <inttypes.h>


/***************************** LOCAL FUNCTION DECLARATIONS ****************************/
static void trace(gdo_ctx_t *ctx, const char *format, ...) __attribute__((format(printf, 2, 3)));
static void obst_isr_handler(void* arg);
static void gdo_main_task(void* arg);
static void gdo_sync_task(void* arg);
static void v1_status_timer_cb(void* arg);
static void motion_detect_timer_cb(void* arg);
static void door_position_sync_timer_cb(void* arg);
static void scheduled_cmd_timer_cb(void* arg);
static void scheduled_event_timer_cb(void* arg);
static void obst_timer_cb(void* arg);
static void obst_verify_timer_cb(void* arg);
static void close_stop_verify_timer_cb(void* arg);
static void get_paired_devices(gdo_ctx_t *ctx, gdo_paired_device_type_t type);
static void update_light_state(gdo_ctx_t *ctx, gdo_light_state_t light_state);
static void update_lock_state(gdo_ctx_t *ctx, gdo_lock_state_t lock_state);
static void update_learn_state(gdo_ctx_t *ctx, gdo_learn_state_t learn_state);
static void handle_light_action(gdo_ctx_t *ctx, gdo_light_action_t light_action);
static void update_obstruction_state(gdo_ctx_t *ctx, gdo_obstruction_state_t obs_state);
static void update_motion_state(gdo_ctx_t *ctx, gdo_motion_state_t motion_state);
static void update_motor_state(gdo_ctx_t *ctx, gdo_motor_state_t motor_state);
static void update_button_state(gdo_ctx_t *ctx, gdo_button_state_t button_state);
static void update_openings(gdo_ctx_t *ctx, uint8_t nibble, uint16_t openings);
static void update_ttc(gdo_ctx_t *ctx, uint16_t ttc_seconds);
static void update_paired_devices(gdo_ctx_t *ctx, gdo_paired_device_type_t type, uint8_t count);
static void update_battery_state(gdo_ctx_t *ctx, gdo_battery_state_t battery_state);
static void update_door_state(gdo_ctx_t *ctx, const gdo_door_state_t door_state);
static bool decode_packet(gdo_ctx_t *ctx, uint8_t *packet);
static esp_err_t get_status(gdo_ctx_t *ctx);
static esp_err_t get_openings(gdo_ctx_t *ctx);
static esp_err_t send_door_action(gdo_ctx_t *ctx, gdo_door_action_t action);
static esp_err_t transmit_packet(gdo_ctx_t *ctx, uint8_t *packet);
static esp_err_t queue_command(gdo_ctx_t *ctx, gdo_command_t command, uint8_t nibble, uint8_t byte1, uint8_t byte2);
static esp_err_t queue_v1_command(gdo_ctx_t *ctx, gdo_v1_command_t command);
static esp_err_t schedule_command(gdo_ctx_t *ctx, gdo_sched_cmd_args_t *cmd_args, uint32_t time_us);
static esp_err_t schedule_event(gdo_ctx_t *ctx, gdo_event_type_t event, uint32_t time_us);
static esp_err_t gdo_v1_toggle_cmd(gdo_ctx_t *ctx, gdo_v1_command_t cmd);
static esp_err_t queue_event(gdo_ctx_t *ctx, gdo_event_t event);
static void cancel_scheduled(gdo_ctx_t *ctx);
static void drain_tx_queue(gdo_ctx_t *ctx);
static esp_err_t request_poll(gdo_ctx_t *ctx, uint32_t now);


/******************************** GLOBAL VARIABLES ************************************/

/* Per-connection state now lives in gdo_ctx_t (see gdo_priv.h);
 * a pointer to it is threaded through every function as `ctx`. */

// Travel time assumed for the position estimate until a full open or close has been timed.
static const uint32_t DEFAULT_TRAVEL_MS = 12000;

// Closest the position estimate gets to fully open (0) or fully closed (10000), in 1/100 %.
static const int32_t PARTIAL_POSITION_MARGIN = 100;

// Empirical offset added to the move-to-target STOP delay to compensate for the
// difference between OPEN and STOP command latencies. Default 0; tune on the
// bench by observing actual landing position vs. requested target.
static const uint32_t MOVE_TO_TARGET_STOP_OFFSET_MS = 0;
// Minimum commanded motion below which the OPEN->STOP sequence is too short for
// the GDO to reliably register motion. Reject moves with shorter duration.
static const uint32_t MOVE_TO_TARGET_MIN_DURATION_MS = 800;
// If the requested target is within this many units (0.01% per unit) of the
// current position, treat the call as a no-op rather than issuing a futile move.
static const uint32_t MOVE_TO_TARGET_NEAR_THRESHOLD = 200;
// Extra latency to add to the STOP delay when the toggle-only stop-then-open
// dance is taken — that dance schedules toggles at +500ms and +1000ms before
// motion starts, so STOP needs to be pushed out to align the motor pulse.
static const uint32_t MOVE_TO_TARGET_TOGGLE_DANCE_MS = 1000;
// Some jackshaft openers ignore STOP while closing; verify it this long after sending.
static const uint32_t MOVE_TO_TARGET_CLOSE_STOP_VERIFY_MS = 1500;
// Measured STOP command-to-stop latency.
static const uint32_t MOVE_TO_TARGET_STOP_LATENCY_MS = 1050;

// Security+ 2.0 obstruction timing, measured on a live opener (see konnected-io/gdolib issue #28):
//   - each frame is retransmitted ~74ms apart (same rolling code);
//   - a genuine beam edge is >= ~1050ms from the next OBST_1;
//   - the clear-edge OBST_1 trails the PAIR_3_RESP 0x09 clear marker by ~471ms;
//   - the STATUS obstruction bit lags the beam by ~4.4s.
// One window collapses the retransmit AND suppresses the trailing clear-edge OBST_1
// that follows an authoritative 0x09/STATUS clear, while staying below the minimum
// real-edge spacing so a genuine fast edge is never swallowed.
static const uint32_t OBST_EDGE_DEBOUNCE_MS = 750;
// The STATUS obstruction bit lags the beam by ~4.4s, so a "clear" bit seen within this
// window of an obstruction event is stale and must not cancel it. Past the window the
// bit is trustworthy again, so it can repair a desynced state (the #27 stuck case).
static const uint32_t OBST_STATUS_CLEAR_GUARD_MS = 5000;
// An authoritative PAIR_3_RESP 0x09 clear is trailed by one more OBST_1 (the physical
// clear edge) which must not re-assert obstructed. Bench-measured at 471ms and 734ms on
// two runs, so OBST_EDGE_DEBOUNCE_MS alone left only 16ms of margin. Suppression is a
// *one-shot* flag rather than a wider debounce, bounded by this window so it self-expires:
// an unused flag can never swallow a later genuine trip. The window sits below the minimum
// observed real-edge spacing (~1055ms) so a genuine re-break still registers.
static const uint32_t OBST_TRAILING_EDGE_WINDOW_MS = 1000;
// Minimum spacing between GET_STATUS requests sent because received bytes were unreadable.
// Each request spends a rolling code, so a burst of line noise must not turn into a burst
// of transmissions.
static const uint32_t RX_RESYNC_STATUS_INTERVAL_MS = 3000;
// While "obstructed", poll STATUS this long after the last trip and keep polling until it
// reads clear. Every other repair path waits for a frame the opener sends unprompted, and
// the opener transmits nothing while idle -- so a desync (a dropped or coalesced OBST_1
// edge, a missing 0x09) would otherwise stick at "obstructed" until the next door move or
// a reboot. Longer than both the ~4.4s STATUS lag and OBST_STATUS_CLEAR_GUARD_MS, so the
// reply carries the current beam state and its "clear" is accepted.
static const uint32_t OBST_VERIFY_INTERVAL_MS = 6000;
// A Sec+ v2 opener is silent while idle, so probe it with GET_STATUS after this long
// without a frame, and resync if nothing arrives within the reply timeout.
static const uint32_t HEARTBEAT_INTERVAL_MS = 5 * 60 * 1000;
static const uint32_t HEARTBEAT_REPLY_TIMEOUT_MS = 2000;
// gdo_poll_status() has nothing to ask when a status arrived this recently. Keeps a host that
// polls every HEARTBEAT_INTERVAL_MS from asking again right after the heartbeat did.
static const uint32_t POLL_RECENT_STATUS_MS = 10000;

static const uint32_t V1_SMART_PANEL_SYNC_TIMEOUT_MS = 5000;


/******************************* PUBLIC API FUNCTIONS **********************************/

/**
 * @brief Initializes the GDO driver.
 * @param config The configuration for the GDO driver.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the config is invalid, ESP_ERR_NO_MEM if memory allocation fails,
 * ESP_ERR_INVALID_STATE if the driver is already initialized.
*/
esp_err_t gdo_init(const gdo_config_t *config, gdo_handle_t *handle) {
    esp_err_t err = ESP_OK;

    if (!config || !handle || config->uart_num >= UART_NUM_MAX ||
        config->uart_tx_pin >= GPIO_NUM_MAX || config->uart_rx_pin >= GPIO_NUM_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    gdo_ctx_t *ctx = (gdo_ctx_t*)calloc(1, sizeof(gdo_ctx_t));
    if (!ctx) {
        return ESP_ERR_NO_MEM;
    }

    ctx->config = *config;
    ctx->tx_delay_ms = 50;
    portMUX_INITIALIZE(&ctx->spinlock);
    snprintf(ctx->tag, sizeof(ctx->tag), "gdolib-%d", (int)config->uart_num);

    ctx->status = (gdo_status_t){
        .protocol = 0,
        .door = GDO_DOOR_STATE_UNKNOWN,
        .light = GDO_LIGHT_STATE_MAX,
        .lock = GDO_LOCK_STATE_MAX,
        .motion = GDO_MOTION_STATE_MAX,
        .obstruction = GDO_OBSTRUCTION_STATE_MAX,
        .motor = GDO_MOTOR_STATE_MAX,
        .button = GDO_BUTTON_STATE_MAX,
        .battery = GDO_BATT_STATE_UNKNOWN,
        .learn = GDO_LEARN_STATE_MAX,
        .paired_devices = {GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                           GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                           GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                           GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                           GDO_PAIRED_DEVICE_COUNT_UNKNOWN},
        .synced = false,
        .openings = 0,
        .ttc_seconds = 0,
        .open_ms = 0,
        .close_ms = 0,
        .door_position = -1,
        .door_target = -1,
        .client_id = 0x2908,
        .rolling_code = 0,
        .toggle_only = false,
        .last_move_direction = GDO_DOOR_STATE_UNKNOWN,
    };

    esp_timer_create_args_t timer_args = {
        .callback = motion_detect_timer_cb,
        .arg = ctx,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "motion_detect_timer"
    };
    err = esp_timer_create(&timer_args, &ctx->motion_detect_timer);
    if (err != ESP_OK) {
        goto fail;
    }

    timer_args.callback = door_position_sync_timer_cb;
    timer_args.arg = ctx;
    timer_args.dispatch_method = ESP_TIMER_TASK;
    timer_args.name = "door_position_sync_timer";
    err = esp_timer_create(&timer_args, &ctx->door_position_sync_timer);
    if (err != ESP_OK) {
        goto fail;
    }

    if (ctx->config.obst_in_pin >= 0 && !ctx->config.obst_from_status) {
        gpio_config_t io_conf = {0};
        io_conf.intr_type = GPIO_INTR_NEGEDGE;
        io_conf.mode = GPIO_MODE_INPUT;
        io_conf.pin_bit_mask = (1ULL<<ctx->config.obst_in_pin);
        io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io_conf.pull_up_en = GPIO_PULLUP_ENABLE;

        // The ISR service is process-global; installing it more than once (one
        // per instance) is expected, so tolerate ESP_ERR_INVALID_STATE.
        err = gpio_install_isr_service(0);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            goto fail;
        }

        // Per-pin handler; obstruction pulse counts accumulate in ctx->obst_stats.
        err = gpio_isr_handler_add(ctx->config.obst_in_pin, obst_isr_handler, (void*)ctx);
        if (err != ESP_OK) {
            goto fail;
        }

        err = gpio_config(&io_conf);
        if (err != ESP_OK) {
            goto fail;
        }

        timer_args.callback = obst_timer_cb;
        timer_args.arg = (void*)ctx;
        timer_args.dispatch_method = ESP_TIMER_TASK;
        timer_args.name = "obst_timer";
        err = esp_timer_create(&timer_args, &ctx->obst_timer);
        if (err != ESP_OK) {
            goto fail;
        }
    }

    if (ctx->config.obst_from_status) {
        timer_args.callback = obst_verify_timer_cb;
        timer_args.arg = ctx;
        timer_args.dispatch_method = ESP_TIMER_TASK;
        timer_args.name = "obst_verify_timer";
        err = esp_timer_create(&timer_args, &ctx->obst_verify_timer);
        if (err != ESP_OK) {
            goto fail;
        }
    }

    timer_args.callback = close_stop_verify_timer_cb;
    timer_args.arg = ctx;
    timer_args.dispatch_method = ESP_TIMER_TASK;
    timer_args.name = "close_stop_verify_timer";
    err = esp_timer_create(&timer_args, &ctx->close_stop_verify_timer);
    if (err != ESP_OK) {
        goto fail;
    }

    // Begin in secplus protocol v1 as its the easiest to detect.
    uart_config_t uart_config = {
        .baud_rate  = 1200,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_EVEN,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    err = uart_param_config(ctx->config.uart_num, &uart_config);
    if (err != ESP_OK) {
        goto fail;
    }

    // invert_uart is shorthand for both lines; invert_tx / invert_rx select one.
    // Interfaces with different front ends per line (e.g. an opto-isolated
    // board with a non-inverting TX and an inverting RX) need them separately.
    ctx->config.invert_tx = ctx->config.invert_tx || ctx->config.invert_uart;
    ctx->config.invert_rx = ctx->config.invert_rx || ctx->config.invert_uart;
    if (ctx->config.invert_tx || ctx->config.invert_rx) {
        err = uart_set_line_inverse(ctx->config.uart_num,
                                    (ctx->config.invert_tx ? UART_SIGNAL_TXD_INV : 0) |
                                    (ctx->config.invert_rx ? UART_SIGNAL_RXD_INV : 0));
        if (err != ESP_OK) {
            goto fail;
        }
    }

    err = uart_set_pin(ctx->config.uart_num, ctx->config.uart_tx_pin, ctx->config.uart_rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        goto fail;
    }

    ctx->tx_queue = xQueueCreate(16, sizeof(gdo_tx_message_t));
    if (!ctx->tx_queue) {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    *handle = ctx;
    ESP_LOGI(ctx->tag, "GDO initialized");
    return ESP_OK;

fail:
    if (ctx->motion_detect_timer) {
        esp_timer_delete(ctx->motion_detect_timer);
    }
    if (ctx->door_position_sync_timer) {
        esp_timer_delete(ctx->door_position_sync_timer);
    }
    if (ctx->obst_timer) {
        esp_timer_delete(ctx->obst_timer);
    }
    if (ctx->obst_verify_timer) {
        esp_timer_delete(ctx->obst_verify_timer);
    }
    if (ctx->close_stop_verify_timer) {
        esp_timer_delete(ctx->close_stop_verify_timer);
    }
    if (ctx->config.obst_in_pin >= 0 && !ctx->config.obst_from_status) {
        gpio_isr_handler_remove(ctx->config.obst_in_pin);
    }
    free(ctx);
    return err;
}

/**
 * @brief Stops and deletes the GDO driver and resets all state values to defaults.
 * The TX pin is left driven at the UART idle level so that the opener doesn't see a button press.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not initialized.
*/
esp_err_t gdo_deinit(gdo_handle_t handle) {
    esp_err_t err = ESP_OK;
    gdo_ctx_t *ctx = handle;
    if (!ctx) { // handle is the proxy for the driver being initialized
        return ESP_ERR_INVALID_STATE;
    }

    if (ctx->main_task_handle) {
        vTaskDelete(ctx->main_task_handle);
        ctx->main_task_handle = NULL;
    }

    if (ctx->sync_task_handle) {
        vTaskDelete(ctx->sync_task_handle);
        ctx->sync_task_handle = NULL;
    }

    // Timers first: their callbacks use the queues, and all of them use ctx.
    cancel_scheduled(ctx);

    if (ctx->v1_status_timer) {
        esp_timer_stop(ctx->v1_status_timer);
        esp_timer_delete(ctx->v1_status_timer);
        ctx->v1_status_timer = NULL;
    }

    if (ctx->motion_detect_timer) {
        esp_timer_stop(ctx->motion_detect_timer);
        esp_timer_delete(ctx->motion_detect_timer);
        ctx->motion_detect_timer = NULL;
    }

    if (ctx->door_position_sync_timer) {
        esp_timer_stop(ctx->door_position_sync_timer);
        esp_timer_delete(ctx->door_position_sync_timer);
        ctx->door_position_sync_timer = NULL;
    }

    if (ctx->obst_timer) {
        esp_timer_stop(ctx->obst_timer);
        esp_timer_delete(ctx->obst_timer);
        ctx->obst_timer = NULL;
    }

    if (ctx->obst_verify_timer) {
        esp_timer_stop(ctx->obst_verify_timer);
        esp_timer_delete(ctx->obst_verify_timer);
        ctx->obst_verify_timer = NULL;
    }

    if (ctx->close_stop_verify_timer) {
        esp_timer_stop(ctx->close_stop_verify_timer);
        esp_timer_delete(ctx->close_stop_verify_timer);
        ctx->close_stop_verify_timer = NULL;
    }

    if (ctx->tx_queue) {
        drain_tx_queue(ctx);
        vQueueDelete(ctx->tx_queue);
        ctx->tx_queue = NULL;
    }

    // The UART driver owns this queue and frees it in uart_driver_delete().
    ctx->event_queue = NULL;

    if (ctx->config.obst_in_pin >= 0 && !ctx->config.obst_from_status) {
        gpio_isr_handler_remove(ctx->config.obst_in_pin);
    }

    // Park TX at the UART idle level: gpio_reset_pin() would pull it up, which is a button press
    // on an inverted line. uart_driver_delete() disables the output on IDF 5.4+, so the pull
    // holds the level until TX is driven again. Only the TX line's own polarity counts here.
    uint32_t tx_idle = ctx->config.invert_tx ? 0 : 1;
    err = gpio_set_pull_mode(ctx->config.uart_tx_pin, tx_idle ? GPIO_PULLUP_ONLY : GPIO_PULLDOWN_ONLY);
    if (err != ESP_OK) {
        goto done;
    }

    err = gpio_set_level(ctx->config.uart_tx_pin, tx_idle);
    if (err != ESP_OK) {
        goto done;
    }

    err = gpio_set_direction(ctx->config.uart_tx_pin, GPIO_MODE_OUTPUT);
    if (err != ESP_OK) {
        goto done;
    }

    err = uart_driver_delete(ctx->config.uart_num);
    if (err != ESP_OK) {
        goto done;
    }

    err = gpio_set_direction(ctx->config.uart_tx_pin, GPIO_MODE_OUTPUT);
    if (err != ESP_OK) {
        goto done;
    }

    err = gpio_reset_pin(ctx->config.uart_rx_pin);

done:
    free(ctx);
    return err;
}

/**
 * @brief Starts the GDO driver and the UART.
 * @param event_callback The callback function to be called when an event occurs.
 * @param user_arg optional user argument to be passed to the callback.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, ESP_ERR_INVALID_STATE if the driver is not initialized.
*/
esp_err_t gdo_start(gdo_handle_t gdo, gdo_event_callback_t event_callback, void *user_arg) {
    gdo_ctx_t *ctx = gdo;
    if (!ctx || !ctx->tx_queue) { // using this as a proxy for the driver being initialized
        return ESP_ERR_INVALID_STATE;
    }
    ctx->user_cb_arg = user_arg;

    esp_err_t err = uart_driver_install(ctx->config.uart_num, RX_BUFFER_SIZE, 0, 32, &ctx->event_queue, 0);
    if (err != ESP_OK) {
        return err;
    }

    uart_flush(ctx->config.uart_num);

    if (xTaskCreate(gdo_main_task, "gdo_main_task", GDO_MAIN_TASK_STACK_SIZE, ctx, 15, &ctx->main_task_handle) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    err = gdo_sync(ctx);
    if (err != ESP_OK) {
        return err;
    }

    ctx->event_callback = event_callback;
    ESP_LOGI(ctx->tag, "GDO Started");
    return err;
}

/**
 * @brief Gets the current status of the GDO.
 * @param status a pointer to the status structure to be filled.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if status is NULL.
 * @note This function is performed in a critical section and should be called with caution.
*/
esp_err_t gdo_get_status(gdo_handle_t gdo, gdo_status_t *status) {
    gdo_ctx_t *ctx = gdo;
    if (!ctx || !status) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&ctx->spinlock);
    *status = ctx->status;
    portEXIT_CRITICAL(&ctx->spinlock);
    return ESP_OK;
}

/**
 * @brief Starts the task that syncs the state of the GDO with the controller.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, ESP_ERR_NOT_FINISHED if the task is already running,
 * ESP_ERR_INVALID_STATE if the driver is not started or already synced.
*/
esp_err_t gdo_sync(gdo_handle_t gdo) {
    gdo_ctx_t *ctx = gdo;
    if (!ctx || !ctx->main_task_handle || ctx->status.synced) { // using this as a proxy for the driver being started
        return ESP_ERR_INVALID_STATE;
    }

    if (!ctx->sync_task_handle) {
        if (xTaskCreate(gdo_sync_task, "gdo_task", 4096, ctx, 15, &ctx->sync_task_handle) != pdPASS) {
            return ESP_ERR_NO_MEM;
        }
    } else {
        return ESP_ERR_NOT_FINISHED;
    }
    return ESP_OK;
}

/**
 * @brief Opens the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_open(gdo_handle_t gdo) {
    gdo_ctx_t *ctx = gdo;
    ctx->status.door_target = 0;

    if (ctx->status.door == GDO_DOOR_STATE_OPENING || ctx->status.door == GDO_DOOR_STATE_OPEN) {
        return ESP_OK;
    }

    if (ctx->status.toggle_only) {
        // If the door is stopped and the last move was opening, then the toggle command will make the door close.
        // So we need to send a toggle command to stop, then toggle again to open.
        if (ctx->status.door == GDO_DOOR_STATE_STOPPED && ctx->status.last_move_direction == GDO_DOOR_STATE_OPENING) {
            gdo_sched_cmd_args_t args = {
                .cmd = (uint32_t)GDO_DOOR_ACTION_TOGGLE,
                .door_cmd = true,
            };

            esp_err_t err = schedule_command(ctx, &args, 500 * 1000);
            if (err != ESP_OK) {
                return err;
            }

            err = schedule_command(ctx, &args, 1000 * 1000);
            if (err != ESP_OK) {
                return err;
            }
        }

        return gdo_door_toggle(ctx);
    }

    return send_door_action(ctx, GDO_DOOR_ACTION_OPEN);
}

/**
 * @brief Closes the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_close(gdo_handle_t gdo) {
    gdo_ctx_t *ctx = gdo;
    ctx->status.door_target = 10000;

    if (ctx->status.door == GDO_DOOR_STATE_CLOSING || ctx->status.door == GDO_DOOR_STATE_CLOSED) {
        return ESP_OK;
    }

    if (ctx->status.toggle_only) {
        return gdo_door_toggle(ctx);
    }

    return send_door_action(ctx, GDO_DOOR_ACTION_CLOSE);
}

/**
 * @brief Stops the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_stop(gdo_handle_t gdo) {
    gdo_ctx_t *ctx = gdo;
    if (ctx->status.door == GDO_DOOR_STATE_OPENING || ctx->status.door == GDO_DOOR_STATE_CLOSING) {
        return send_door_action(ctx, GDO_DOOR_ACTION_STOP);
    }

    return ESP_OK;
}

/**
 * @brief Toggles the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_toggle(gdo_handle_t gdo) {
    gdo_ctx_t *ctx = gdo;
    if (ctx->status.door == GDO_DOOR_STATE_OPENING || ctx->status.door == GDO_DOOR_STATE_CLOSING) {
        return gdo_door_stop(ctx);
    }

    return send_door_action(ctx, GDO_DOOR_ACTION_TOGGLE);
}

/**
 * @brief Moves the door to a specific target position.
 * @param target The target position to move the door to, 0-10000.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the target is out of range, ESP_ERR_NO_MEM if the queue
 * is full, ESP_ERR_INVALID_STATE if the door position or durations are unknown or the door is moving.
*/
esp_err_t gdo_door_move_to_target(gdo_handle_t gdo, uint32_t target) {
    gdo_ctx_t *ctx = gdo;
    esp_err_t err = ESP_OK;

    if (target > 10000) {
        return ESP_ERR_INVALID_ARG;
    }

    if (target == 0) {
        return gdo_door_open(ctx);
    }

    if (target == 10000) {
        return gdo_door_close(ctx);
    }

    if (ctx->status.door_position < 0 || ctx->status.close_ms == 0 || ctx->status.open_ms == 0 ||
        ctx->status.door == GDO_DOOR_STATE_OPENING || ctx->status.door == GDO_DOOR_STATE_CLOSING) {
        ESP_LOGW(ctx->tag, "Unable to move to target, door position or durations are unknown or door is moving");
        return ESP_ERR_INVALID_STATE;
    }

    int delta = ctx->status.door_position - target;
    int abs_delta = delta < 0 ? -delta : delta;

    if ((uint32_t)abs_delta < MOVE_TO_TARGET_NEAR_THRESHOLD) {
        ESP_LOGI(ctx->tag, "Move to target %.2f%% no-op: already within %.2f%% (current %.2f%%)",
                 target / 100.0f, MOVE_TO_TARGET_NEAR_THRESHOLD / 100.0f,
                 ctx->status.door_position / 100.0f);
        ctx->status.door_target = ctx->status.door_position;
        queue_event(ctx, (gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
        return ESP_OK;
    }

    float duration_ms;
    bool opening;
    if (delta > 0) {
        opening = true;
        duration_ms = (ctx->status.open_ms / 10000.f) * delta;
    } else {
        opening = false;
        duration_ms = (ctx->status.close_ms / 10000.f) * -delta;
    }

    if (duration_ms < MOVE_TO_TARGET_MIN_DURATION_MS) {
        ESP_LOGW(ctx->tag, "Move to target %.2f%% rejected: duration %.0fms < min %" PRIu32
                 "ms (delta=%d, open_ms=%u, close_ms=%u). Resetting target to current "
                 "position %.2f%%.",
                 target / 100.0f, duration_ms, MOVE_TO_TARGET_MIN_DURATION_MS, delta,
                 ctx->status.open_ms, ctx->status.close_ms, ctx->status.door_position / 100.0f);
        // Reset the target to the current position and fire a position event so
        // the host (e.g. cover plugin) can revert any optimistic IS_OPENING /
        // IS_CLOSING state it set in anticipation of this move.
        ctx->status.door_target = ctx->status.door_position;
        queue_event(ctx, (gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
        return ESP_ERR_INVALID_ARG;
    }

    // Account for the toggle-only stop-then-open dance latency. gdo_door_open()
    // schedules toggles at +500 and +1000ms before motion actually starts when
    // the door is STOPPED with last_move_direction matching the requested
    // direction. The STOP must be pushed out by that same latency so the motor
    // sees the intended pulse width.
    uint32_t stop_delay_ms = (uint32_t)duration_ms + MOVE_TO_TARGET_STOP_OFFSET_MS;
    if (ctx->status.toggle_only && ctx->status.door == GDO_DOOR_STATE_STOPPED &&
        ((opening && ctx->status.last_move_direction == GDO_DOOR_STATE_OPENING) ||
         (!opening && ctx->status.last_move_direction == GDO_DOOR_STATE_CLOSING))) {
        stop_delay_ms += MOVE_TO_TARGET_TOGGLE_DANCE_MS;
    }

    ESP_LOGI(ctx->tag, "Move to target %.2f%% from %.2f%%: %s for %.0fms, STOP scheduled at +%" PRIu32 "ms",
             target / 100.0f, ctx->status.door_position / 100.0f,
             opening ? "OPEN" : "CLOSE", duration_ms, stop_delay_ms);

    gdo_sched_cmd_args_t args = {
        .cmd = (uint32_t)GDO_DOOR_ACTION_STOP,
        .door_cmd = true,
    };
    err = schedule_command(ctx, &args, stop_delay_ms * 1000);
    if (err != ESP_OK) {
        return err;
    }

    if (!opening && ctx->status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        esp_timer_stop(ctx->close_stop_verify_timer);
        esp_timer_start_once(ctx->close_stop_verify_timer,
                             (uint64_t)(stop_delay_ms + MOVE_TO_TARGET_CLOSE_STOP_VERIFY_MS) * 1000);
    }

    // Route through gdo_door_open()/gdo_door_close() so toggle-only / Sec+ v1
    // openers get the stop-then-open dance for free. Both primitives set
    // door_target to 0 or 10000; we override with the partial target afterward.
    // The clamp at update_door_state() only fires when target is in the
    // *opposite* direction of motion, so the partial target is preserved
    // through the OPENING/CLOSING transition.
    err = opening ? gdo_door_open(ctx) : gdo_door_close(ctx);
    if (err == ESP_OK) {
        ctx->status.door_target = target;
    }
    return err;
}

/**
 * @brief Turns the light on.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_on(gdo_handle_t gdo) {
    gdo_ctx_t *ctx = gdo;
    esp_err_t err = ESP_OK;

    if (ctx->status.light == GDO_LIGHT_STATE_ON) {
        return err;
    }

    if (ctx->status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(ctx, V1_CMD_TOGGLE_LIGHT_PRESS);
    }

    err = queue_command(ctx, GDO_CMD_LIGHT, GDO_LIGHT_ACTION_ON, 0, 0);
    if (err == ESP_OK) {
        err = get_status(ctx);
    }

    return err;
}

/**
 * @brief Turns the light off.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_off(gdo_handle_t gdo) {
    gdo_ctx_t *ctx = gdo;
    esp_err_t err = ESP_OK;

    if (ctx->status.light == GDO_LIGHT_STATE_OFF) {
        return err;
    }

    if (ctx->status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(ctx, V1_CMD_TOGGLE_LIGHT_PRESS);
    }

    err = queue_command(ctx, GDO_CMD_LIGHT, GDO_LIGHT_ACTION_OFF, 0, 0);
    if (err == ESP_OK) {
        err = get_status(ctx);
    }

    return err;
}

/**
 * @brief Toggles the light.
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if current state is unknown,
 * ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_toggle(gdo_handle_t gdo) {
    gdo_ctx_t *ctx = gdo;
    esp_err_t err = ESP_OK;

    if (ctx->status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(ctx, V1_CMD_TOGGLE_LIGHT_PRESS);
    }

    err = queue_command(ctx, GDO_CMD_LIGHT, GDO_LIGHT_ACTION_TOGGLE, 0, 0);
    if (err == ESP_OK) {
        err = get_status(ctx);
    }

    return err;
}

/**
 * @brief Locks the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_lock(gdo_handle_t gdo) {
    gdo_ctx_t *ctx = gdo;
    if (ctx->status.lock == GDO_LOCK_STATE_LOCKED) {
        return ESP_OK;
    }

    if (ctx->status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(ctx, V1_CMD_TOGGLE_LOCK_PRESS);
    }

    return queue_command(ctx, GDO_CMD_LOCK, GDO_LOCK_ACTION_LOCK, 0, 0);
}

/**
 * @brief Unlocks the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_unlock(gdo_handle_t gdo) {
    gdo_ctx_t *ctx = gdo;
    if (ctx->status.lock == GDO_LOCK_STATE_UNLOCKED) {
        return ESP_OK;
    }

    if (ctx->status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(ctx, V1_CMD_TOGGLE_LOCK_PRESS);
    }

    return queue_command(ctx, GDO_CMD_LOCK, GDO_LOCK_ACTION_UNLOCK, 0, 0);
}

/**
 * @brief Toggles the lock state of the GDO.
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if current state is unknown,
 * ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_toggle_lock(gdo_handle_t gdo) {
    gdo_ctx_t *ctx = gdo;
    if (ctx->status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(ctx, V1_CMD_TOGGLE_LOCK_PRESS);
    }

    return queue_command(ctx, GDO_CMD_LOCK, GDO_LOCK_ACTION_TOGGLE, 0, 0);
}

/**
 * @brief Activates the learn mode on the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails,
 * ESP_ERR_NOT_SUPPORTED if the protocol is secplus v1.
*/
esp_err_t gdo_activate_learn(gdo_handle_t gdo) {
    gdo_ctx_t *ctx = gdo;
    if (ctx->status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    esp_err_t err = queue_command(ctx, GDO_CMD_LEARN, GDO_LEARN_ACTION_ACTIVATE, 0, 0);
    if (err == ESP_OK) {
        err = get_status(ctx);
    }

    return err;
}

/**
 * @brief Deactivates the learn mode on the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails,
 * ESP_ERR_NOT_SUPPORTED if the protocol is secplus v1.
*/
esp_err_t gdo_deactivate_learn(gdo_handle_t gdo) {
    gdo_ctx_t *ctx = gdo;
    if (ctx->status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    esp_err_t err = queue_command(ctx, GDO_CMD_LEARN, GDO_LEARN_ACTION_DEACTIVATE, 0, 0);
    if (err == ESP_OK) {
        err = get_status(ctx);
    }

    return err;
}

/**
 * @brief Clears the paired devices from the GDO.
 * @param type The type of paired devices to clear.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the type is invalid, ESP_ERR_NO_MEM if the queue is full,
 * ESP_FAIL if the encoding fails, ESP_ERR_NOT_SUPPORTED if the protocol is secplus v1.
*/
esp_err_t gdo_clear_paired_devices(gdo_handle_t gdo, gdo_paired_device_type_t type) {
    gdo_ctx_t *ctx = gdo;
    esp_err_t err = ESP_OK;

    if (ctx->status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (type >= GDO_PAIRED_DEVICE_TYPE_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    if (type == GDO_PAIRED_DEVICE_TYPE_ALL) {
        err = queue_command(ctx, GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_REMOTE - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }

        err = queue_command(ctx, GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_KEYPAD - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }

        err = queue_command(ctx, GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_WALL_CONTROL - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }

        err = queue_command(ctx, GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_ACCESSORY - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }
    } else {
        err = queue_command(ctx, GDO_CMD_CLEAR_PAIRED_DEVICES, (type - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }
    }

    // return codes from theses do not indicate command success so skip the rc check
    get_status(ctx);
    get_paired_devices(ctx, type);
    return err;
}

/**
 * @brief Sets the Security+ V2 rolling code.
 * @param rolling_code The rolling code to set.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the GDO is already synced.
*/
esp_err_t gdo_set_rolling_code(gdo_handle_t gdo, uint32_t rolling_code) {
    gdo_ctx_t *ctx = gdo;
    if (ctx->status.synced) {
        return ESP_ERR_INVALID_STATE;
    }

    ctx->status.rolling_code = rolling_code;
    return ESP_OK;
}

/**
 * @brief Sets the Security+ V2 client id.
 * @param client_id The client id to set.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the GDO is already synced.
*/
esp_err_t gdo_set_client_id(gdo_handle_t gdo, uint32_t client_id) {
    gdo_ctx_t *ctx = gdo;
    if (ctx->status.synced) {
        return ESP_ERR_INVALID_STATE;
    }

    ctx->status.client_id = client_id;
    return ESP_OK;
}

/**
 * @brief Sets the protocol to use to communicate with the GDO.
 * @param protocol The protocol to use.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the protocol is invalid,
 * ESP_ERR_INVALID_STATE if the protocol is already set.
*/
esp_err_t gdo_set_protocol(gdo_handle_t gdo, gdo_protocol_type_t protocol) {
    gdo_ctx_t *ctx = gdo;
    if (ctx->status.protocol > 0 && ctx->status.protocol < GDO_PROTOCOL_MAX) {
        return ESP_ERR_INVALID_STATE;
    }

    if (protocol < GDO_PROTOCOL_MAX) {
        ctx->status.protocol = protocol;
        ctx->protocol_forced = protocol > 0;
        return ESP_OK;
    }
    return ESP_ERR_INVALID_ARG;
}

/**
 * @brief Sets the time the door takes to open from fully closed in milliseconds.
 * @param ms The time the door takes to open from fully closed in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the ms is invalid.
*/
esp_err_t gdo_set_open_duration(gdo_handle_t gdo, uint16_t ms) {
    gdo_ctx_t *ctx = gdo;
    if (ms < 1000 || ms > 65000) {
        return ESP_ERR_INVALID_ARG;
    }

    ctx->status.open_ms = ms;
    return ESP_OK;
}

/**
 * @brief Sets the time the door takes to close from fully open in milliseconds.
 * @param ms The time the door takes to close from fully open in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the ms is invalid.
*/
esp_err_t gdo_set_close_duration(gdo_handle_t gdo, uint16_t ms) {
    gdo_ctx_t *ctx = gdo;
    if (ms < 1000 || ms > 65000) {
        return ESP_ERR_INVALID_ARG;
    }

    ctx->status.close_ms = ms;
    return ESP_OK;
}

/**
 * @brief Sets the minimum time in milliseconds to wait between sending consecutive commands.
 * @param ms The minimum time in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the time is invalid.
*/
esp_err_t gdo_set_min_command_interval(gdo_handle_t gdo, uint32_t ms) {
    gdo_ctx_t *ctx = gdo;
    if (ms < 50) {
        ESP_LOGE(ctx->tag, "Invalid minimum command interval: %" PRIu32, ms);
        return ESP_ERR_INVALID_ARG;
    }

    ctx->tx_delay_ms = ms;
    return ESP_OK;
}

/**
 * @brief Enables or disables the toggle only mode, may be required by openers that do not have obstruction sensors connected.
 * @param toggle_only true to enable toggle only mode, false to disable.
*/
void gdo_set_toggle_only(gdo_handle_t gdo, bool toggle_only) {
    gdo_ctx_t *ctx = gdo;
    ctx->status.toggle_only = toggle_only;
}

esp_err_t gdo_set_trace_callback(gdo_handle_t gdo, gdo_trace_callback_t callback, void *user_arg) {
    gdo_ctx_t *ctx = gdo;
    if (!ctx) {
        return ESP_ERR_INVALID_ARG;
    }
    ctx->trace_cb_arg = user_arg;
    ctx->trace_callback = callback;
    return ESP_OK;
}

esp_err_t gdo_get_bus_stats(gdo_handle_t gdo, gdo_bus_stats_t *stats) {
    gdo_ctx_t *ctx = gdo;
    if (!ctx || !stats) {
        return ESP_ERR_INVALID_ARG;
    }
    *stats = ctx->bus_stats;
    return ESP_OK;
}

esp_err_t gdo_poll_status(gdo_handle_t gdo) {
    gdo_ctx_t *ctx = gdo;
    if (!ctx || !ctx->status.synced || ctx->status.protocol != GDO_PROTOCOL_SEC_PLUS_V2 ||
        ctx->status.door == GDO_DOOR_STATE_OPENING || ctx->status.door == GDO_DOOR_STATE_CLOSING ||
        uxQueueMessagesWaiting(ctx->tx_queue) > 0) {
        return ESP_ERR_INVALID_STATE;
    }

    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if (ctx->last_status_time && now - ctx->last_status_time < POLL_RECENT_STATUS_MS) {
        return ESP_OK;
    }
    return request_poll(ctx, now);
}

/************************************ LOCAL FUNCTIONS ************************************/

/**
 * @brief Asks for a status whose answer is compared with what we believe. See check_poll_answer().
*/
static esp_err_t request_poll(gdo_ctx_t *ctx, uint32_t now) {
    if (ctx->poll_time) {
        ++ctx->bus_stats.polls_unanswered;
    }
    ctx->poll_time = now | 1; // never 0
    return get_status(ctx);
}

/**
 * @brief Formats a line for the trace callback. Does nothing when tracing is off.
*/
static void trace(gdo_ctx_t *ctx, const char *format, ...) {
    if (!ctx->trace_callback) {
        return;
    }
    char message[112];
    va_list args;
    va_start(args, format);
    vsnprintf(message, sizeof(message), format, args);
    va_end(args);
    ctx->trace_callback(message, ctx->trace_cb_arg);
}

/**
 * @brief Names a command for the trace, whichever protocol is in use.
*/
static const char *trace_cmd(gdo_ctx_t *ctx, uint32_t cmd) {
    return ctx->status.protocol == GDO_PROTOCOL_SEC_PLUS_V2 ? cmd_to_string((gdo_command_t)cmd)
                                                            : v1_cmd_to_string((gdo_v1_command_t)cmd);
}

static void drain_tx_queue(gdo_ctx_t *ctx) {
    gdo_tx_message_t message;
    while (xQueueReceive(ctx->tx_queue, &message, 0) == pdTRUE) {
        free(message.packet);
    }
}

/**
 * @brief Drops everything waiting in the TX and event queues before a sync stage.
 * @details Each queued packet is sent by its own GDO_EVENT_TX_PENDING. Resetting
 * only the event queue strands packets in the TX queue: later events then send
 * those old packets first, and once the queue is full nothing is sent again.
*/
static void reset_queues(gdo_ctx_t *ctx) {
    drain_tx_queue(ctx);
    xQueueReset(ctx->event_queue);
}

/**
 * @brief Marks what the sync task asks the opener for as unknown, so that the next sync asks again.
*/
static void forget_opener_state(gdo_ctx_t *ctx) {
    ctx->status.door = GDO_DOOR_STATE_UNKNOWN;
    ctx->status.openings = 0;
    memset(&ctx->status.paired_devices, GDO_PAIRED_DEVICE_COUNT_UNKNOWN, sizeof(ctx->status.paired_devices));
}

/**
 * @brief This task stated by `gdo_sync()` to sync the state of the GDO with the controller.
 * @details This task will query the GDO for the current state of the door, and device information
 * in a loop until timeout or all information is received. Once complete an event of GDO_SYNC_COMPLETE
 * is queued and The task will then delete itself. The status of the sync is stored in ctx->status.synced.
*/
static void gdo_sync_task(void* arg) {
    gdo_ctx_t *ctx = (gdo_ctx_t*)arg;
    bool synced = true;

    if (ctx->status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        uart_set_baudrate(ctx->config.uart_num, 1200);
        uart_set_parity(ctx->config.uart_num, UART_PARITY_EVEN);
        uart_flush(ctx->config.uart_num);
        reset_queues(ctx);

        if (ctx->protocol_forced && ctx->status.protocol == GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(V1_SMART_PANEL_SYNC_TIMEOUT_MS));
            if (ctx->status.door == GDO_DOOR_STATE_UNKNOWN) {
                ESP_LOGE(ctx->tag, "Smart wall panel not detected within %" PRIu32 " ms", V1_SMART_PANEL_SYNC_TIMEOUT_MS);
                synced = false;
            } else {
                ESP_LOGI(ctx->tag, "Smart wall panel found");
            }
            goto done;
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2500));

        if (ctx->status.door == GDO_DOOR_STATE_UNKNOWN) {
            ESP_LOGW(ctx->tag, "V1 panel not found, trying emulation");
            esp_timer_create_args_t timer_args = {
                .callback = v1_status_timer_cb,
                .arg = ctx,
                .dispatch_method = ESP_TIMER_TASK,
                .name = "v1_status_timer"
            };

            if (ctx->v1_status_timer) { // left running by an earlier sync
                esp_timer_stop(ctx->v1_status_timer);
                esp_timer_delete(ctx->v1_status_timer);
                ctx->v1_status_timer = NULL;
            }

            if (esp_timer_create(&timer_args, &ctx->v1_status_timer) != ESP_OK) {
                ESP_LOGE(ctx->tag, "Failed to create V1 status timer");
                synced = false;
                goto done;
            } else {
                uart_flush(ctx->config.uart_num);
                reset_queues(ctx);
                esp_timer_start_periodic(ctx->v1_status_timer, 250 * 1000);
            }

            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5000));

            if (ctx->status.door == GDO_DOOR_STATE_UNKNOWN && !ctx->protocol_forced) {
                ESP_LOGW(ctx->tag, "secplus V1 panel emulation failed, trying secplus V2 panel emulation");
                esp_timer_stop(ctx->v1_status_timer);
                esp_timer_delete(ctx->v1_status_timer);
                ctx->v1_status_timer = NULL;
            } else {
                goto done;
            }
        } else {
            ESP_LOGI(ctx->tag, "V1 panel found");
            ctx->status.protocol = GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL;
            goto done;
        }
    }

    uint32_t timeout = esp_timer_get_time() / 1000 + 5000;
    uint8_t sync_stage = 0;
    ctx->status.protocol = GDO_PROTOCOL_SEC_PLUS_V2;
    uart_set_baudrate(ctx->config.uart_num, 9600);
    uart_set_parity(ctx->config.uart_num, UART_PARITY_DISABLE);
    uart_flush(ctx->config.uart_num);
    reset_queues(ctx);

    for (;;) {
        if ((esp_timer_get_time() / 1000) > timeout) {
            synced = false;
            break;
        }

        vTaskDelay(pdMS_TO_TICKS((ctx->tx_delay_ms * 2 > 250) ? ctx->tx_delay_ms * 2 : 250));

        if (ctx->status.door == GDO_DOOR_STATE_UNKNOWN) {
            ESP_LOGV(ctx->tag, "SYNC TASK: Getting status");
            get_status(ctx);
            continue;
        } else if (sync_stage < 1) {
            sync_stage = 1;
            timeout += 1000;
        }

        if (ctx->status.openings == 0) {
            ESP_LOGI(ctx->tag, "SYNC TASK: Getting openings");
            get_openings(ctx);
            continue;
        } else if (sync_stage < 2) {
            sync_stage = 2;
            timeout += 1000;
        }

        if (ctx->status.paired_devices.total_all == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            ESP_LOGI(ctx->tag, "SYNC TASK: Getting all paired devices");
            get_paired_devices(ctx, GDO_PAIRED_DEVICE_TYPE_ALL);
            continue;
        } else if (sync_stage < 3) {
            sync_stage = 3;
            timeout += 1000;
        }

        if (ctx->status.paired_devices.total_remotes == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            ESP_LOGI(ctx->tag, "SYNC TASK: Getting remotes");
            get_paired_devices(ctx, GDO_PAIRED_DEVICE_TYPE_REMOTE);
            continue;
        } else if (sync_stage < 4) {
            sync_stage = 4;
            timeout += 1000;
        }

        if (ctx->status.paired_devices.total_keypads == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            ESP_LOGI(ctx->tag, "SYNC TASK: Getting keypads");
            get_paired_devices(ctx, GDO_PAIRED_DEVICE_TYPE_KEYPAD);
            continue;
        } else if (sync_stage < 5) {
            sync_stage = 5;
            timeout += 1000;
        }

        if (ctx->status.paired_devices.total_wall_controls == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            ESP_LOGI(ctx->tag, "SYNC TASK: Getting wall controls");
            get_paired_devices(ctx, GDO_PAIRED_DEVICE_TYPE_WALL_CONTROL);
            continue;
        } else if (sync_stage < 6) {
            sync_stage = 6;
            timeout += 1000;
        }

        if (ctx->status.paired_devices.total_accessories == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            ESP_LOGI(ctx->tag, "SYNC TASK: Getting accessories");
            get_paired_devices(ctx, GDO_PAIRED_DEVICE_TYPE_ACCESSORY);
            continue;
        }

        queue_event(ctx, (gdo_event_t){GDO_EVENT_PAIRED_DEVICES_UPDATE});
        break;
    }

done:
    ctx->status.synced = synced;

    if (synced) {
        if (ctx->status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
            ctx->status.toggle_only = true;
        }
    } else if (!ctx->protocol_forced) {
        ctx->status.protocol = 0;
        // Detection restarts at 1.0 next time, where a known door state means a V1 panel was heard.
        forget_opener_state(ctx);
    }

    // Clear the handle before announcing completion. The main task can run the
    // callback on the other core straight away, and a gdo_sync() retry from there
    // fails with ESP_ERR_NOT_FINISHED while the handle is still set.
    ctx->sync_task_handle = NULL;
    queue_event(ctx, (gdo_event_t){GDO_EVENT_SYNC_COMPLETE});
    vTaskDelete(NULL);
}

/**
 * @brief Handles the obstruction interrupt and increments the count in the stats struct.
*/
static void IRAM_ATTR obst_isr_handler(void* arg) {
    gdo_ctx_t *ctx = (gdo_ctx_t*)arg;
    ++ctx->obst_stats.count;
}

/******************************* TIMER CALLBACKS ************************************/

/**
 * @brief Runs every ~50ms and checks the count of obstruction interrupts.
 * @details 3 or more interrupts in 50ms is considered clear, 0 with the pin low is asleep,
 * and 0 with the pin high is obstructed.
 * When the obstruction state changes an event of GDO_EVENT_OBST is queued.
*/
static void obst_timer_cb(void* arg) {
    gdo_ctx_t *ctx = (gdo_ctx_t*)arg;
    gdo_obstruction_stats_t *stats = &ctx->obst_stats;
    int64_t micros_now = esp_timer_get_time();
    gdo_obstruction_state_t obs_state = GDO_OBSTRUCTION_STATE_MAX;

    if (stats->count > 3) {
        stats->sleep_micros = 0;
        obs_state = GDO_OBSTRUCTION_STATE_CLEAR;
    } else if (stats->count == 0) {
        if (!gpio_get_level(ctx->config.obst_in_pin)) {
            stats->sleep_micros = micros_now;
            obs_state = GDO_OBSTRUCTION_STATE_CLEAR;
        } else if (micros_now - stats->sleep_micros > 700000) {
            obs_state = GDO_OBSTRUCTION_STATE_OBSTRUCTED;
        }
    }

    stats->count = 0;

    if (obs_state != GDO_OBSTRUCTION_STATE_MAX) {
        // update_obstruction_state() already no-ops on an unchanged state and queues
        // GDO_EVENT_OBST itself; the caller must not queue a second one (double callback).
        update_obstruction_state(ctx, obs_state);
    }
}

/**
 * @brief If we received a motion detection from the GDO it started a timer that will call this
 * after 3 seconds unless reset. This will clear the motion detected state if not reset.
*/
static void motion_detect_timer_cb(void* arg) {
    gdo_ctx_t *ctx = (gdo_ctx_t*)arg;
    update_motion_state(ctx, GDO_MOTION_STATE_CLEAR);
}

/**
 * @brief Started when obstruction (from status) goes to obstructed. While still obstructed,
 * requests a STATUS every OBST_VERIFY_INTERVAL_MS so a desynced "obstructed" is repaired
 * even when the opener is idle and sending nothing. decode_packet applies the reply.
*/
static void obst_verify_timer_cb(void* arg) {
    gdo_ctx_t *ctx = (gdo_ctx_t*)arg;
    if (ctx->status.obstruction != GDO_OBSTRUCTION_STATE_OBSTRUCTED ||
        ctx->status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return;
    }

    ESP_LOGD(ctx->tag, "Obstruction still set, requesting status to verify");
    get_status(ctx);
    esp_timer_start_once(ctx->obst_verify_timer, OBST_VERIFY_INTERVAL_MS * 1000);
}

static int32_t clamp_partial_position(int32_t position) {
    if (position < PARTIAL_POSITION_MARGIN) {
        return PARTIAL_POSITION_MARGIN;
    }
    if (position > 10000 - PARTIAL_POSITION_MARGIN) {
        return 10000 - PARTIAL_POSITION_MARGIN;
    }
    return position;
}

/**
 * @brief The travel time to assume: that of the current direction, else that of the other
 * direction, else a typical one.
*/
static uint32_t travel_ms(gdo_ctx_t *ctx) {
    bool opening = ctx->status.door == GDO_DOOR_STATE_OPENING;
    uint32_t ms = opening ? ctx->status.open_ms : ctx->status.close_ms;
    if (ms == 0) {
        ms = opening ? ctx->status.close_ms : ctx->status.open_ms;
    }
    return ms ? ms : DEFAULT_TRAVEL_MS;
}

/**
 * @brief Advances the position estimate by the time moved since the last update.
 * @details The estimate never reaches fully open or closed: only the opener's status can say
 * that, and a door stopped just short of closed must not be reported as closed.
*/
static void update_position_estimate(gdo_ctx_t *ctx) {
    uint32_t duration = (uint32_t)(esp_timer_get_time() / 1000) - ctx->door_start_moving_ms;
    int32_t delta = (int32_t)(((uint64_t)duration * 10000) / travel_ms(ctx));
    bool opening = ctx->status.door == GDO_DOOR_STATE_OPENING;

    ctx->status.door_position = clamp_partial_position(ctx->status.door_position + (opening ? -delta : delta));
    ctx->door_start_moving_ms += duration;
}

/**
 * @brief For a partial-target move, clamps the estimate at the target once it is reached.
 * The motor keeps running until the scheduled STOP fires; letting the estimate sail past the
 * target is what makes a small physical overshoot look like 10%.
 * @return true if the target has been reached.
*/
static bool clamp_to_partial_target(gdo_ctx_t *ctx) {
    bool reached =
        (ctx->status.door == GDO_DOOR_STATE_OPENING &&
         ctx->status.door_target > 0 && ctx->status.door_position <= ctx->status.door_target) ||
        (ctx->status.door == GDO_DOOR_STATE_CLOSING &&
         ctx->status.door_target < 10000 && ctx->status.door_position >= ctx->status.door_target);

    if (reached) {
        // Wind the time base back by the overshoot, so a reversal of a close the opener
        // would not stop (see update_door_state) still knows how far past the target it went.
        int32_t overshoot = ctx->status.door_position - ctx->status.door_target;
        ctx->door_start_moving_ms -= (uint32_t)(((uint64_t)(overshoot < 0 ? -overshoot : overshoot) * travel_ms(ctx)) / 10000);
        ctx->status.door_position = ctx->status.door_target;
    }

    return reached;
}

/**
 * @brief Started after a partial close's STOP. If the door still reads as closing, ask the
 * opener; decode_packet() reverses the door if the reply confirms it.
*/
static void close_stop_verify_timer_cb(void* arg) {
    gdo_ctx_t *ctx = (gdo_ctx_t*)arg;
    if (ctx->status.door != GDO_DOOR_STATE_CLOSING || ctx->status.door_target >= 10000) {
        return;
    }

    ctx->close_stop_verifying = true;
    get_status(ctx);
}

/**
 * @brief This timer is started when the door starts moving and will queue an event of
 * `GDO_EVENT_DOOR_POSITION_UPDATE` every 500ms until the door stops.
*/
static void door_position_sync_timer_cb(void* arg) {
    gdo_ctx_t *ctx = (gdo_ctx_t*)arg;
    update_position_estimate(ctx);
    bool partial_target_reached = clamp_to_partial_target(ctx);

    bool end_reached = ctx->status.door == GDO_DOOR_STATE_OPENING
                           ? ctx->status.door_position <= PARTIAL_POSITION_MARGIN
                           : ctx->status.door_position >= 10000 - PARTIAL_POSITION_MARGIN;

    if (end_reached || partial_target_reached) {
        esp_timer_stop(ctx->door_position_sync_timer);
    }

    queue_event(ctx, (gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
}

/**
 * @brief Takes a one-shot timer off the list of those gdo_deinit() has to cancel.
*/
static void forget_scheduled(gdo_ctx_t *ctx, gdo_sched_t *sched) {
    portENTER_CRITICAL(&ctx->spinlock);
    gdo_sched_t **link = &ctx->scheduled;
    while (*link && *link != sched) {
        link = &(*link)->next;
    }
    if (*link) {
        *link = sched->next;
    }
    portEXIT_CRITICAL(&ctx->spinlock);
}

/**
 * @brief Creates and starts a one-shot timer for a command or event.
 * @param sched First member of the callback's argument. Freed here if the timer can't be started.
*/
static esp_err_t start_scheduled(gdo_ctx_t *ctx, gdo_sched_t *sched, esp_timer_cb_t callback, const char *name,
                                 uint32_t time_us) {
    sched->ctx = ctx;
    esp_timer_create_args_t timer_args = {
        .callback = callback,
        .arg = sched,
        .dispatch_method = ESP_TIMER_TASK,
        .name = name
    };

    esp_err_t err = esp_timer_create(&timer_args, &sched->timer);
    if (err != ESP_OK) {
        free(sched);
        return err;
    }

    // List it before it starts: it can fire before esp_timer_start_once() returns.
    portENTER_CRITICAL(&ctx->spinlock);
    sched->next = ctx->scheduled;
    ctx->scheduled = sched;
    portEXIT_CRITICAL(&ctx->spinlock);

    err = esp_timer_start_once(sched->timer, time_us);
    if (err != ESP_OK) {
        forget_scheduled(ctx, sched);
        esp_timer_delete(sched->timer);
        free(sched);
    }
    return err;
}

/**
 * @brief Cancels every command and event that is still scheduled. Their timers point to ctx, so
 * none may be left when it is freed.
*/
static void cancel_scheduled(gdo_ctx_t *ctx) {
    for (;;) {
        portENTER_CRITICAL(&ctx->spinlock);
        gdo_sched_t *sched = ctx->scheduled;
        if (sched) {
            ctx->scheduled = sched->next;
        }
        portEXIT_CRITICAL(&ctx->spinlock);
        if (!sched) {
            return;
        }
        esp_timer_stop(sched->timer);
        esp_timer_delete(sched->timer);
        free(sched);
    }
}

/**
 * @brief This timer is started when a command is scheduled to be sent at a specific time.
 * When the timer expires it will send the command to the GDO.
*/
static void scheduled_cmd_timer_cb(void* arg) {
    gdo_sched_cmd_args_t *args = (gdo_sched_cmd_args_t*)arg;
    gdo_ctx_t *ctx = args->sched.ctx;
    forget_scheduled(ctx, &args->sched);

    if (args->door_cmd) {
        ESP_LOGI(ctx->tag, "Scheduled door action %" PRIu32 " firing at %.2f%%",
                 args->cmd, ctx->status.door_position / 100.0f);
        send_door_action(ctx, (gdo_door_action_t)args->cmd);
    } else {
        queue_command(ctx, (gdo_command_t)args->cmd, args->nibble, args->byte1, args->byte2);
    }

    // Command timers are one-shot, delete the timer and free the args.
    esp_timer_delete(args->sched.timer);
    free(args);
}

/**
 * @brief This timer is started when the GDO is in secplus v1 protocol and will send a status request
 * every 250ms if no wall panel is detected.
*/
static void v1_status_timer_cb(void* arg) {
    gdo_ctx_t *ctx = (gdo_ctx_t*)arg;
    const char secplus1_cmds[] = { 0x35, 0x35, 0x35, 0x35, 0x33, 0x33, 0x53, 0x53, 0x38,
                                   0x3A, 0x3A, 0x3A, 0x39, 0x38, 0x3A, 0x38, 0x3A, 0x39, 0x3A };
    queue_v1_command(ctx, (gdo_v1_command_t)secplus1_cmds[ctx->v1_status_index++]);
    if (ctx->v1_status_index == 18) {
        ctx->v1_status_index = 15;
    }
}

/**
 * @brief This timer is started when an event is scheduled to be sent at a specific time.
 * When the timer expires it will send the event to the main event queue.
*/
static void scheduled_event_timer_cb(void* arg) {
    gdo_sched_evt_args_t *args = (gdo_sched_evt_args_t*)arg;
    gdo_ctx_t *ctx = args->sched.ctx;
    forget_scheduled(ctx, &args->sched);
    if (queue_event(ctx, (gdo_event_t){args->event}) != ESP_OK) {
        ESP_LOGE(ctx->tag, "Failed to queue scheduled event");
    }

    // Event timers are one-shot, delete the timer and free the args.
    esp_timer_delete(args->sched.timer);
    free(arg);
}

/******************************* COMMAND FUNCTIONS ************************************/

/**
 * @brief Creates a timer to send a command at a specific time.
 * @param cmd_args A structure containing the command and arguments to send to the GDO.
 * @param time_us The time in microseconds to send the command, must be more than 50 microseconds.
*/
static esp_err_t schedule_command(gdo_ctx_t *ctx, gdo_sched_cmd_args_t *cmd_args, uint32_t time_us) {
    if (!cmd_args || time_us < 50) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Allocate the memory for the args and copy the data into it.
     * This is freed in the scheduled_cmd_timer_cb function.
    */
    gdo_sched_cmd_args_t *args = (gdo_sched_cmd_args_t*)malloc(sizeof(gdo_sched_cmd_args_t));
    if (!args) {
        return ESP_ERR_NO_MEM;
    }

    *args = *cmd_args;
    return start_scheduled(ctx, &args->sched, scheduled_cmd_timer_cb, "scheduled_cmd_timer", time_us);
}

/**
 * @brief Creates a timer to send an event at a specific time.
 * @param event The event to send to the main event queue.
 * @param time_us The time in microseconds to send the event, must be more than 50 microseconds.
*/
static esp_err_t schedule_event(gdo_ctx_t *ctx, gdo_event_type_t event, uint32_t time_us) {
    if (time_us < 50) {
        return ESP_ERR_INVALID_ARG;
    }

    gdo_sched_evt_args_t *event_arg = (gdo_sched_evt_args_t*)malloc(sizeof(gdo_sched_evt_args_t));
    if (!event_arg) {
        return ESP_ERR_NO_MEM;
    }

    event_arg->event = event;
    return start_scheduled(ctx, &event_arg->sched, scheduled_event_timer_cb, "scheduled_event_timer", time_us);
}

/**
 * @brief Secplus V1 only has toggle commands, this function will send a press and schedule a release command
 * @param cmd The command to send to the GDO.
 * @param time_us The time in microseconds to send the command, must be more than 50 microseconds.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full.
*/
static esp_err_t gdo_v1_toggle_cmd(gdo_ctx_t *ctx, gdo_v1_command_t cmd) {
    esp_err_t err = queue_v1_command(ctx, cmd);
    if (err == ESP_OK) {
        gdo_sched_cmd_args_t args = {
            .cmd = (uint32_t)cmd + 1, // release is always 1 higher than press
            .door_cmd = false,
        };
        return schedule_command(ctx, &args, ctx->tx_delay_ms * 1000);
    }

    return err;
}

/**
 * @brief Wrapper for sending secplus v1 commands
 * @param command The command to send to the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full.
*/
static esp_err_t queue_v1_command(gdo_ctx_t *ctx, gdo_v1_command_t command) {
    return queue_command(ctx, (gdo_command_t)command, 0, 0, 0);
}

/**
 * @brief Encodes and queues a command to be sent to the GDO.
 * @param command The command to send to the GDO.
 * @param nibble The nibble of the command.
 * @param byte1 The first byte of the command.
 * @param byte2 The second byte of the command.
 * @details The command is encoded into a packet and queued to be sent to the GDO.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not initialized,
 *  ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
static esp_err_t queue_command(gdo_ctx_t *ctx, gdo_command_t command, uint8_t nibble, uint8_t byte1, uint8_t byte2) {
    if (!ctx->tx_queue) {
        return ESP_ERR_INVALID_STATE;
    }

    gdo_tx_message_t message;
    message.cmd = command;
    message.sent_ms = esp_timer_get_time() / 1000;
    message.packet = (uint8_t*)malloc(19); // will be freed in the gdo_main_task
    if (!message.packet) {
        return ESP_ERR_NO_MEM;
    }

    // if we are here without a protocol defined then V1 testing failed, proceed with v2
    if (ctx->status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        uint64_t cmd = command;
        uint64_t fixed = ((cmd & ~0xff) << 24) | ctx->status.client_id;
        uint32_t data = (byte2 << 24) | (byte1 << 16) | (nibble << 8) | (cmd & 0xff);

        if (encode_wireline(ctx->status.rolling_code, fixed, data, message.packet) != 0) {
            free(message.packet);
            return ESP_FAIL;
        }

        ctx->status.rolling_code++;
    } else {
        *message.packet = command;
    }

    print_buffer(ctx->status.protocol, message.packet, true);
    trace(ctx, "queued %s, next code %" PRIu32, trace_cmd(ctx, command), ctx->status.rolling_code);
    if (xQueueSendToBack(ctx->tx_queue, &message, 0) == pdFALSE) {
        trace(ctx, "dropped %s: send queue full", trace_cmd(ctx, command));
        free(message.packet);
        return ESP_ERR_NO_MEM;
    }

    return queue_event(ctx, (gdo_event_t){GDO_EVENT_TX_PENDING});
}

/**
 * @brief Transmits a packet to the GDO from the UART.
 * @param packet The packet to send to the GDO.
 * @return ESP_OK on success, other non-zero errors from the UART driver.
*/
static esp_err_t transmit_packet(gdo_ctx_t *ctx, uint8_t *packet) {
    esp_err_t err = ESP_OK;

    if (ctx->status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        // The packet transmission needs to start with a break, which is a low signal for approximately 13 bit times.
        // Since the UART driver does not support a break signal, we set the baud rate to 6900  and write a single
        // byte of 0x00 to simulate the break. 8 data bits + 1 start bit = ~1305us of low time, then 144us time high for the stop.
        // This is close enough to the 13 bit times required for a break.
        err = uart_set_baudrate(ctx->config.uart_num, 6900);
        if (err != ESP_OK) {
            return err;
        }

        uint8_t start = 0x0;
        if (uart_write_bytes(ctx->config.uart_num, &start, 1) < 0) {
            return ESP_FAIL;
        }

        // wait until sent then revert to 9600 baud to send the packet
        err = uart_wait_tx_done(ctx->config.uart_num, portMAX_DELAY);
        if (err != ESP_OK) {
            return err;
        }

        err = uart_set_baudrate(ctx->config.uart_num, 9600);
        if (err != ESP_OK) {
            return err;
        }

        if (uart_write_bytes(ctx->config.uart_num, packet, GDO_PACKET_SIZE(ctx)) < 0) {
            return ESP_FAIL;
        }

        // make sure to finish this packet before returning incase there is another in the queue
        // so we don't change the baud rate in the middle of this packet
        err = uart_wait_tx_done(ctx->config.uart_num, portMAX_DELAY);
        if (err != ESP_OK) {
            return err;
        }

        // Don't flush our echo: a packet from the opener could be right behind it. The echo is
        // recognized by its client id.
        ctx->last_v2_tx_time = (uint32_t)(esp_timer_get_time() / 1000);
        ctx->echo_due_time = ctx->last_v2_tx_time | 1;
    } else { // secplus v1, just send the byte
        if (uart_write_bytes(ctx->config.uart_num, packet, 1) < 0) {
            return ESP_FAIL;
        }
    }

    return err;
}

/**
 * @brief Decodes a packet received from the GDO and updates the status.
 * @param packet The packet received from the GDO.
*/
static void decode_v1_packet(gdo_ctx_t *ctx, uint8_t *packet) {
    gdo_v1_command_t cmd = (gdo_v1_command_t)packet[0];
    uint8_t resp = packet[1];

    if (cmd == V1_CMD_QUERY_DOOR_STATUS) {
        gdo_door_state_t door_state = GDO_DOOR_STATE_UNKNOWN;
        uint8_t val = resp & 0x7;

        if (val == 0x2) {
            door_state = GDO_DOOR_STATE_OPEN;
        } else if (val == 0x5) {
            door_state = GDO_DOOR_STATE_CLOSED;
        } else if (val == 0x0 || val == 0x6) {
            door_state = GDO_DOOR_STATE_STOPPED;
        } else if (val == 0x1) {
            door_state = GDO_DOOR_STATE_OPENING;
        } else if (val == 0x4) {
            door_state = GDO_DOOR_STATE_CLOSING;
        }
        update_door_state(ctx, door_state);
    } else if (cmd == V1_CMD_QUERY_DOOR_STATUS_0x37) {
        queue_v1_command(ctx, V1_CMD_QUERY_OTHER_STATUS);
    } else if (cmd == V1_CMD_QUERY_OTHER_STATUS) {
        update_light_state(ctx, (gdo_light_state_t)((resp >> 2) & 1));
        update_lock_state(ctx, (gdo_lock_state_t)((~resp >> 3) & 1));
    } else if (cmd == V1_CMD_OBSTRUCTION) {
        update_obstruction_state(ctx, resp == 0 ? GDO_OBSTRUCTION_STATE_CLEAR : GDO_OBSTRUCTION_STATE_OBSTRUCTED);
    } else if (cmd == V1_CMD_TOGGLE_DOOR_PRESS) {
        update_button_state(ctx, GDO_BUTTON_STATE_PRESSED);
    } else if (cmd == V1_CMD_TOGGLE_DOOR_RELEASE ) {
        update_button_state(ctx, GDO_BUTTON_STATE_RELEASED);
    } else {
        ESP_LOGD(ctx->tag, "Unhandled command: %02x, resp: %02x", cmd, resp);
    }
}

/**
 * @brief Handles the obstruction bit of a STATUS (byte1 bit 6, active-low: 1 = clear).
 * @details The bit lags the beam by ~4.4s (issue #28), so it is a backstop, not a fast path.
*/
static void handle_obst_status(gdo_ctx_t *ctx, uint8_t byte1, uint32_t now) {
    bool guarded = now - ctx->last_obstruction_time <= OBST_STATUS_CLEAR_GUARD_MS;

    if (!(byte1 & 0x40)) {
        // The bit also reads obstructed the whole time the opener runs on its battery (bit 4).
        // And an opener that says in OBST_1 that the beam cleared is more up to date than the bit.
        if ((byte1 & 0x10) || (ctx->obst_has_flags && guarded)) {
            return;
        }
        // Otherwise trust "obstructed" immediately (fail-safe).
        ctx->obst_confirmed = true;
        ctx->last_obstruction_time = now;
        update_obstruction_state(ctx, GDO_OBSTRUCTION_STATE_OBSTRUCTED);
    } else if (ctx->obst_confirmed || ctx->status.obstruction == GDO_OBSTRUCTION_STATE_MAX || !guarded) {
        // Only accept "clear" once a sustained obstruction has been confirmed, on the first
        // frame after boot, or once enough time has passed that the bit is no longer racing a
        // fresh OBST_1 trip -- that last case lets a stale bit repair a desynced state without
        // cancelling a real trip.
        ctx->obst_confirmed = false;
        ctx->last_obstruction_time = now;
        update_obstruction_state(ctx, GDO_OBSTRUCTION_STATE_CLEAR);
    }
}

/**
 * @brief Handles OBST_1, sent on both the trip and the clear edge.
 * @details It is the only signal for brief/intermittent obstructions -- the STATUS bit and
 * PAIR_3_RESP only track *continuous* obstruction (issue #28).
 *
 * Some openers say which edge it is: byte2 has 0x08 and/or 0x01 set while obstructed. Once one
 * has done so its flags are used as they are. The others send the same payload for both, so we
 * toggle, guarded three ways: OBST_EDGE_DEBOUNCE_MS collapses the ~74ms retransmit; a one-shot
 * flag absorbs the clear edge trailing an authoritative 0x09 (so it cannot re-assert obstructed);
 * and once a sustained obstruction is confirmed we stop toggling entirely -- the clear then comes
 * from 0x09/STATUS, not an OBST_1.
*/
static void handle_obst_event(gdo_ctx_t *ctx, uint8_t byte2, uint32_t now) {
    bool flagged = byte2 & 0x09;
    if (flagged || ctx->obst_has_flags) {
        ctx->obst_has_flags = true;
        ctx->obst_confirmed = false;
        ctx->last_obstruction_time = now;
        update_obstruction_state(ctx, flagged ? GDO_OBSTRUCTION_STATE_OBSTRUCTED : GDO_OBSTRUCTION_STATE_CLEAR);
        return;
    }

    if (ctx->obst_trailing_edge_pending && now - ctx->last_obst_edge_time < OBST_TRAILING_EDGE_WINDOW_MS) {
        // The clear edge for an obstruction already cleared by 0x09. Absorb it once,
        // and re-anchor the debounce so this edge's own ~74ms retransmits fall inside
        // it -- otherwise the retransmit would fall through and toggle obstructed back on.
        ctx->obst_trailing_edge_pending = false;
        ctx->last_obst_edge_time = now;
    } else if (!ctx->obst_confirmed && now - ctx->last_obst_edge_time > OBST_EDGE_DEBOUNCE_MS) {
        ctx->obst_trailing_edge_pending = false;
        update_obstruction_state(ctx, ctx->status.obstruction == GDO_OBSTRUCTION_STATE_OBSTRUCTED ?
                                 GDO_OBSTRUCTION_STATE_CLEAR : GDO_OBSTRUCTION_STATE_OBSTRUCTED);
        ctx->last_obst_edge_time = now;
        // Also arm the STATUS stale-clear guard: the STATUS bit trails the beam by
        // ~4.4s, so without this a stale "clear" bit would cancel a fresh OBST_1 trip.
        ctx->last_obstruction_time = now;
    }
}

/**
 * @brief Handles PAIR_3_RESP, the opener's markers for a *sustained* obstruction.
 * @details Sent ~3.7s after the physical edge (issue #28). Authoritative for openers without
 * flags in OBST_1: they also repair a toggle desync. 0x0e is obstructed and 0x09 clear. With the
 * auto-close timer on, an obstruction sends 0x0d instead; it has other causes too, so it only
 * confirms one that is already known.
*/
static void handle_obst_marker(gdo_ctx_t *ctx, uint8_t byte1, uint32_t now) {
    if (ctx->obst_has_flags) {
        return;
    }

    if (byte1 == 0x0e || (byte1 == 0x0d && ctx->status.obstruction == GDO_OBSTRUCTION_STATE_OBSTRUCTED)) {
        ESP_LOGI(ctx->tag, "Long duration obstruction detected");
        ctx->obst_confirmed = true;
        ctx->last_obstruction_time = now;
        ctx->last_obst_edge_time = now;
        update_obstruction_state(ctx, GDO_OBSTRUCTION_STATE_OBSTRUCTED);
    } else if (byte1 == 0x09) {
        ESP_LOGI(ctx->tag, "Long duration obstruction cleared");
        ctx->obst_confirmed = false;
        ctx->last_obstruction_time = now;
        // Anchor and arm the one-shot suppression of the physical clear edge that
        // trails this marker (bench-measured 471ms and 734ms), so it cannot toggle
        // obstructed straight back on.
        ctx->last_obst_edge_time = now;
        ctx->obst_trailing_edge_pending = true;
        update_obstruction_state(ctx, GDO_OBSTRUCTION_STATE_CLEAR);
    }
}

/**
 * @brief Compares the answer to a poll with what we believe, before it is applied.
 * @details Every change should have been announced, so a difference means we missed that message.
 * A change in the same second as the poll can be counted by mistake.
*/
static void check_poll_answer(gdo_ctx_t *ctx, uint8_t door, uint8_t light, uint8_t lock, uint32_t now) {
    if (!ctx->poll_time) {
        return;
    }
    bool answered = now - ctx->poll_time < POLL_ANSWER_TIMEOUT_MS;
    ctx->poll_time = 0;
    if (!answered) {
        ++ctx->bus_stats.polls_unanswered;
        return;
    }

    bool door_differs = door != GDO_DOOR_STATE_UNKNOWN && ctx->status.door != GDO_DOOR_STATE_UNKNOWN &&
                        door != ctx->status.door;
    bool light_differs = ctx->status.light != GDO_LIGHT_STATE_MAX && light != ctx->status.light;
    bool lock_differs = ctx->status.lock != GDO_LOCK_STATE_MAX && lock != ctx->status.lock;
    if (door_differs || light_differs || lock_differs) {
        ++ctx->bus_stats.missed;
        trace(ctx, "missed a message about the%s%s%s", door_differs ? " door" : "", light_differs ? " light" : "",
              lock_differs ? " lock" : "");
    }
}

/**
 * @brief Counts bytes that could not be read, apart from our own packet coming back.
 * @param received_ms When the bytes arrived.
*/
static void count_unreadable(gdo_ctx_t *ctx, const uint8_t *bytes, uint16_t length, uint32_t received_ms) {
    // Unsigned, so bytes that came before we sent are not recent either.
    bool sent_recently = ctx->last_v2_tx_time && received_ms - ctx->last_v2_tx_time < V2_ECHO_WINDOW_MS;
    bool echo = ctx->echo_due_time && sent_recently;
    if (echo) {
        ++ctx->bus_stats.echo_lost;
        ctx->echo_due_time = 0;
    } else {
        ++ctx->bus_stats.garbled;
        // Not right after our own packet: what broke may be the rest of its echo, and asking
        // would send another one.
        if (!sent_recently) {
            ctx->rx_damaged = true;
        }
    }

    if (ctx->trace_callback) {
        char hex[2 * 40 + 1] = "";
        for (uint16_t i = 0; i < length && i < 40; ++i) {
            snprintf(hex + 2 * i, 3, "%02x", bytes[i]);
        }
        trace(ctx, "%s unreadable, %u: %s", echo ? "our echo" : "received", length, hex);
    }
}

/**
 * @brief Decodes every V2 packet in the buffer, wherever it starts.
 * @details Chunks from the UART driver don't line up with packets: a break can show up as a 0 byte,
 * and one chunk can hold two packets.
 * @return How many bytes were kept at the start of the buffer: the beginning of an unfinished packet.
*/
static uint16_t parse_v2_bytes(gdo_ctx_t *ctx, uint8_t *buffer, uint16_t length) {
    static const uint8_t start[3] = {0x55, 0x01, 0x00};
    uint16_t pos = 0;
    uint16_t junk = 0;

    while (pos < length) {
        uint16_t left = length - pos;
        if (memcmp(buffer + pos, start, left < sizeof(start) ? left : sizeof(start)) != 0) {
            junk += buffer[pos] != 0; // a 0 is a break
            ++pos;
            continue;
        }
        if (left < 19) {
            break;
        }
        uint8_t packet[19];
        memcpy(packet, buffer + pos, sizeof(packet));
        print_buffer(ctx->status.protocol, packet, false);
        if (decode_packet(ctx, packet)) {
            pos += sizeof(packet);
        } else {
            junk += sizeof(start);
            pos += sizeof(start);
        }
    }

    // One or two stray bytes are noise at the edge of a packet, not a lost one.
    if (junk > 2) {
        count_unreadable(ctx, buffer, length, esp_timer_get_time() / 1000);
    }

    memmove(buffer, buffer + pos, length - pos);
    return length - pos;
}

/**
 * @brief Decodes a packet received from the GDO and updates the status.
 * @param packet The packet received from the GDO.
 * @return true if the packet was a valid frame, ours or from another device on the bus.
*/
static bool decode_packet(gdo_ctx_t *ctx, uint8_t *packet) {
    uint32_t rolling = 0;
    uint64_t fixed = 0;
    uint32_t data = 0;
    uint32_t time_now = esp_timer_get_time() / 1000;

    if (decode_wireline(packet, &rolling, &fixed, &data) != 0) {
        return false;
    }

    data &= ~0xf000;

    if ((fixed & 0xFFFFFFFF) == ctx->status.client_id) { // my commands
        ctx->echo_due_time = 0;
        trace(ctx, "heard our own packet");
        ESP_LOGD(ctx->tag, "received mine: rolling=%07" PRIx32 " fixed=%010" PRIx64 " data=%08" PRIx32, rolling, fixed, data);
        return true;
    } else {
        ESP_LOGI(ctx->tag, "received rolling=%07" PRIx32 " fixed=%010" PRIx64 " data=%08" PRIx32, rolling, fixed, data);
    }

    // Only what others send shows that the opener is still there.
    ctx->last_rx_time = time_now;
    ctx->heartbeat_pending = false;

    gdo_command_t cmd = ((fixed >> 24) & 0xf00) | (data & 0xff);
    uint8_t nibble = (data >> 8) & 0xff;
    uint8_t byte1 = (data >> 16) & 0xff;
    uint8_t byte2 = (data >> 24) & 0xff;

    trace(ctx, "received %s (%03x) from %08" PRIx32 " data=%08" PRIx32 " code=%" PRIu32, cmd_to_string(cmd), cmd,
          (uint32_t)fixed, data, rolling);
    ESP_LOGI(ctx->tag, "cmd=%03x (%s) byte2=%02x byte1=%02x nibble=%01x", cmd, cmd_to_string(cmd), byte2, byte1, nibble);

    if (cmd == GDO_CMD_STATUS) {
        ctx->last_status_time = time_now | 1; // never 0
        check_poll_answer(ctx, nibble, (byte2 >> 1) & 1, byte2 & 1, time_now);
        if (ctx->close_stop_verifying && nibble == GDO_DOOR_STATE_CLOSING && ctx->status.door_target < 10000) {
            ESP_LOGW(ctx->tag, "Opener ignored STOP while closing; reversing to stop at %.2f%% on the way up",
                     ctx->status.door_target / 100.0f);
            trace(ctx, "STOP ignored while closing, reversing");
            ctx->close_reversing = true;
            send_door_action(ctx, ctx->status.toggle_only ? GDO_DOOR_ACTION_TOGGLE : GDO_DOOR_ACTION_OPEN);
        }
        ctx->close_stop_verifying = false;
        update_door_state(ctx, (gdo_door_state_t)nibble);
        update_light_state(ctx, (gdo_light_state_t)((byte2 >> 1) & 1));
        update_lock_state(ctx, (gdo_lock_state_t)(byte2 & 1));
        update_learn_state(ctx, (gdo_learn_state_t)((byte2 >> 5) & 1));
        if (ctx->config.obst_from_status) {
            handle_obst_status(ctx, byte1, time_now);
        }
    } else if (cmd == GDO_CMD_LIGHT) {
        handle_light_action(ctx, (gdo_light_action_t)nibble);
    } else if (cmd == GDO_CMD_DOOR_ACTION) {
        update_button_state(ctx, (gdo_button_state_t)((byte1 & 1) == 1) ?
                             GDO_BUTTON_STATE_PRESSED : GDO_BUTTON_STATE_RELEASED);
    } else if (cmd == GDO_CMD_MOTION) {
        update_motion_state(ctx, GDO_MOTION_STATE_DETECTED);
    } else if (cmd == GDO_CMD_OPENINGS) {
        update_openings(ctx, nibble, ((byte1 << 8) | byte2));
    } else if (cmd == GDO_CMD_SET_TTC) {
        update_ttc(ctx, (byte1 << 8) | byte2);
    } else if (cmd == GDO_CMD_PAIRED_DEVICES) {
        update_paired_devices(ctx, nibble, byte2);
    } else if (cmd == GDO_CMD_BATTERY_STATUS) {
        update_battery_state(ctx, byte1);
    } else if (cmd == GDO_CMD_OBST_1) {
        // The door state is left to the opener: a close can still complete after the beam trips.
        if (ctx->config.obst_from_status) {
            handle_obst_event(ctx, byte2, time_now);
        }
    } else if (ctx->config.obst_from_status && cmd == GDO_CMD_PAIR_3_RESP) {
        handle_obst_marker(ctx, byte1, time_now);
    } else {
        ESP_LOGD(ctx->tag, "Unhandled command: %03x (%s)", cmd, cmd_to_string(cmd));
    }
    return true;
}

/**
 * @brief Sec+ 2.0 only: checks that the opener is still there when it has been silent for long,
 * and starts a new sync when it doesn't answer.
 * @return How long the main task may wait for the next event before calling this again.
*/
static TickType_t run_heartbeat(gdo_ctx_t *ctx) {
    if (!ctx->status.synced || ctx->status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        ctx->heartbeat_pending = false;
        return portMAX_DELAY;
    }

    uint32_t now = esp_timer_get_time() / 1000;
    if (!ctx->heartbeat_pending && now - ctx->last_rx_time >= HEARTBEAT_INTERVAL_MS) {
        ctx->heartbeat_pending = true;
        ctx->heartbeat_time = now;
        // A poll from gdo_poll_status() that is still waiting for its answer serves as well.
        // It can be stamped up to 1 ms ahead of now, hence the signed comparison.
        bool poll_waiting = ctx->poll_time && (int32_t)(now - ctx->poll_time) < (int32_t)HEARTBEAT_REPLY_TIMEOUT_MS;
        if (!poll_waiting) {
            ESP_LOGI(ctx->tag, "Opener idle for %" PRIu32 "s, requesting status", (now - ctx->last_rx_time) / 1000);
            trace(ctx, "heartbeat");
            esp_err_t err = request_poll(ctx, now);
            if (err != ESP_OK) {
                ESP_LOGE(ctx->tag, "Failed to request heartbeat status: %s", esp_err_to_name(err));
            }
        }
    }

    if (ctx->heartbeat_pending && now - ctx->heartbeat_time >= HEARTBEAT_REPLY_TIMEOUT_MS) {
        ESP_LOGE(ctx->tag, "No reply from the opener, resyncing");
        trace(ctx, "no answer to the heartbeat, syncing again");
        ctx->heartbeat_pending = false;
        if (ctx->poll_time) {
            ++ctx->bus_stats.polls_unanswered;
            ctx->poll_time = 0;
        }
        ctx->status.synced = false;
        forget_opener_state(ctx);
        esp_err_t err = gdo_sync(ctx);
        if (err != ESP_OK) {
            ESP_LOGE(ctx->tag, "Failed to start resync: %s", esp_err_to_name(err));
        }
        return portMAX_DELAY;
    }

    uint32_t due = ctx->heartbeat_pending ? ctx->heartbeat_time + HEARTBEAT_REPLY_TIMEOUT_MS
                                          : ctx->last_rx_time + HEARTBEAT_INTERVAL_MS;
    // Absolute deadlines, since a disconnected line reads as busy and the probe's
    // 150ms collision retries keep the queue from ever going quiet. +1 so a
    // sub-tick remainder doesn't spin on a zero timeout.
    return pdMS_TO_TICKS(due - now) + 1;
}

/**
 * @brief Main task that handles all the events from the UART and other tasks.
*/
static void gdo_main_task(void* arg) {
    gdo_ctx_t *ctx = (gdo_ctx_t*)arg;
    uint8_t rx_buffer[RX_BUFFER_SIZE * 2]; // double the size to prevent overflow
    uint16_t rx_buf_index = 0;
    uint8_t rx_pending = 0;
    uint32_t last_break_time = 0;
    gdo_tx_message_t tx_message = {};
    gdo_event_t event = {};
    gdo_cb_event_t cb_event = GDO_CB_EVENT_MAX;
    esp_err_t err = ESP_OK;
    uint32_t last_data_time = 0;
    uint32_t last_packet_time = 0; // last packet sent, or on V2 also received

    uint32_t last_damage_status_ms = 0;
    ctx->last_rx_time = esp_timer_get_time() / 1000;

    for (;;) {
        // Something unreadable may have been an announcement; the opener normally repeats it, but
        // ask for status in case it didn't. Rate-limited since each request spends a rolling
        // code, and skipped before sync since the sync task is already querying the opener.
        if (ctx->rx_damaged) {
            ctx->rx_damaged = false;
            uint32_t now = esp_timer_get_time() / 1000;
            if (ctx->status.synced && now - last_damage_status_ms >= RX_RESYNC_STATUS_INTERVAL_MS) {
                ESP_LOGW(ctx->tag, "Received unreadable data, requesting status");
                err = get_status(ctx);
                if (err == ESP_OK) {
                    last_damage_status_ms = now;
                } else {
                    ESP_LOGE(ctx->tag, "Failed to request status: %s", esp_err_to_name(err));
                }
            }
        }

        if (xQueueReceive(ctx->event_queue, (void*)&event, run_heartbeat(ctx))) {
            cb_event = GDO_CB_EVENT_MAX;

            switch ((int)event.gdo_event) {
            case UART_BREAK:
                // All messages from the GDO start with a break if using V2 protocol.
                if (ctx->status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
                    ++rx_pending;
                    last_break_time = esp_timer_get_time() / 1000;
                }
                break;
            case UART_DATA: {
                uint16_t rx_packet_size = event.uart_event.size;
                if (!ctx->status.protocol) {
                    if (rx_packet_size == 2) {
                        ESP_LOGD(ctx->tag, "Received 2 bytes, using protocol V1");
                        ctx->status.protocol = GDO_PROTOCOL_SEC_PLUS_V1;
                    } else if (rx_packet_size == 20 || rx_packet_size == 19 || rx_pending) {
                        ESP_LOGD(ctx->tag, "Received %u bytes, using protocol V2", rx_packet_size);
                        ctx->status.protocol = GDO_PROTOCOL_SEC_PLUS_V2;
                    } else {
                        ESP_LOGD(ctx->tag, "Received %u bytes, unknown protocol", rx_packet_size);
                        uart_flush(ctx->config.uart_num);
                    }
                }

                if (ctx->status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
                    uint32_t now = esp_timer_get_time() / 1000;
                    if (rx_buf_index && now - last_data_time > V2_PARTIAL_TIMEOUT_MS) {
                        if (rx_buf_index > 2) {
                            count_unreadable(ctx, rx_buffer, rx_buf_index, last_data_time);
                        }
                        rx_buf_index = 0;
                    }
                    last_data_time = now;
                    last_packet_time = now;
                    rx_pending = 0;

                    // Take all there is, not just this event's share: an event can get lost when the
                    // queue is full, but its bytes don't. Later events then find nothing, which is fine.
                    int bytes_read;
                    while ((bytes_read = uart_read_bytes(ctx->config.uart_num, rx_buffer + rx_buf_index,
                                                         sizeof(rx_buffer) - rx_buf_index, 0)) > 0) {
                        rx_buf_index = parse_v2_bytes(ctx, rx_buffer, rx_buf_index + bytes_read);
                    }
                } else if (ctx->status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
                    ESP_LOGV(ctx->tag, "RX Secplus V1 data packet; %u bytes", rx_packet_size);
                    int bytes_read = uart_read_bytes(ctx->config.uart_num, rx_buffer + rx_buf_index, rx_packet_size, 0);
                    if (bytes_read < 0) {
                        ESP_LOGE(ctx->tag, "RX buffer read error");
                        rx_buf_index = 0;
                        break;
                    }

                    rx_buf_index += bytes_read;

                    uint16_t i = 0;
                    while (i < rx_buf_index) {
                        uint8_t pkt[2] = {rx_buffer[i], 0};
                        if (pkt[0] <= V1_CMD_MIN || pkt[0] >= V1_CMD_MAX) {
                            i++;
                            continue;
                        }

                        if (pkt[0] > V1_CMD_TOGGLE_MAX) { // Process command with response (two byte)
                            if (i + 1 < rx_buf_index) {
                                pkt[1] = rx_buffer[++i];
                            } else { // Incomplete packet, stop here and wait for more data
                                break;
                            }
                        }

                        i++;
                        print_buffer(ctx->status.protocol, pkt, false);
                        decode_v1_packet(ctx, pkt);
                    }

                    if (i < rx_buf_index) { // There are still unprocessed bytes in the buffer
                        memmove(rx_buffer, &rx_buffer[i], rx_buf_index - i);
                        rx_buf_index -= i;
                    } else {
                        rx_buf_index = 0;
                    }
                }

                break;
            }
            case UART_PARITY_ERR:
                ESP_LOGD(ctx->tag, "Parity error, check wiring?");
                uart_flush_input(ctx->config.uart_num);
                rx_buf_index = 0;
                break;
            case UART_BUFFER_FULL:
                // Keep the event queue: it also holds our own events, and a packet waiting in the
                // TX queue is only sent when its event arrives.
                ++ctx->bus_stats.garbled;
                ctx->rx_damaged = true;
                trace(ctx, "receive overflow");
                ESP_LOGE(ctx->tag, "RX buffer full, flushing.");
                uart_flush_input(ctx->config.uart_num);
                rx_buf_index = 0;
                break;
            case UART_FIFO_OVF:
                // Keep the event queue: it also holds our own events, and a packet waiting in the
                // TX queue is only sent when its event arrives.
                ++ctx->bus_stats.garbled;
                ctx->rx_damaged = true;
                trace(ctx, "receive overflow");
                ESP_LOGE(ctx->tag, "RX FIFO overflow, flushing.");
                uart_flush_input(ctx->config.uart_num);
                rx_buf_index = 0;
                break;
            case GDO_EVENT_TX_PENDING: {
                uint32_t now = esp_timer_get_time() / 1000;
                uint32_t gap_ms = ctx->tx_delay_ms;
                if (ctx->status.protocol == GDO_PROTOCOL_SEC_PLUS_V2 && gap_ms < V2_MIN_GAP_MS) {
                    gap_ms = V2_MIN_GAP_MS;
                }

                uint32_t quiet_ms = now - last_packet_time;
                if (quiet_ms < gap_ms) {
                    ESP_LOGD(ctx->tag, "TX pending, waiting, %" PRIu32 "ms since last packet", quiet_ms);
                    err = schedule_event(ctx, GDO_EVENT_TX_PENDING, (gap_ms - quiet_ms) * 1000);
                    if (err != ESP_OK) {
                        ESP_LOGE(ctx->tag, "Failed to schedule TX pending event, %s", esp_err_to_name(err));
                    }
                    break;
                }

                // A break announces a packet, but the packet doesn't always follow: the
                // echo of our own break is counted here while transmit_packet() flushes
                // the echoed bytes, and a packet too distorted to read never arrives.
                // Without this, rx_pending then stays set until the next good packet and
                // every TX in between is dropped (unsynced) or requeued (synced).
                if (rx_pending && now - last_break_time > RX_PENDING_TIMEOUT_MS) {
                    ESP_LOGD(ctx->tag, "Clearing %u stale pending message(s)", rx_pending);
                    rx_pending = 0;
                }

                // The bus is busy when the RX pin is away from its idle level.
                // A UART line idles high (mark), so the raw pin idles low when
                // RX is inverted and high when it is not.
                if (rx_pending || gpio_get_level(ctx->config.uart_rx_pin) == (ctx->config.invert_rx ? 1 : 0)) {
                    trace(ctx, "bus busy (packets due %u, rx pin %d), %s", rx_pending,
                          gpio_get_level(ctx->config.uart_rx_pin),
                          ctx->status.synced ? "retry in 150 ms" : "dropped");
                    // If not synced yet just delete the message as the sync loop will resend it
                    if (!ctx->status.synced) {
                        if (xQueueReceive(ctx->tx_queue, &tx_message, 0) == pdTRUE) {
                            free(tx_message.packet);
                        }
                        break;
                    }

                    ESP_LOGD(ctx->tag, "Collision detected, requeuing command");
                    // Wait 150ms for the collision to clear
                    if (schedule_event(ctx, GDO_EVENT_TX_PENDING, 150 * 1000) != ESP_OK) {
                        ESP_LOGE(ctx->tag, "Failed to requeue command");
                    }
                    break;
                }

                if (ctx->echo_due_time) {
                    ++ctx->bus_stats.echo_lost;
                    ctx->echo_due_time = 0;
                    trace(ctx, "our last packet did not come back");
                }

                err = ESP_OK;
                if (xQueueReceive(ctx->tx_queue, &tx_message, 0) == pdTRUE) {
                    if (now - tx_message.sent_ms > 3000) {
                        err = ESP_ERR_TIMEOUT;
                    } else {
                        uint8_t retry_count = 2;
                        do {
                            err = transmit_packet(ctx, tx_message.packet);
                        } while (err != ESP_OK && --retry_count);
                    }

                    free(tx_message.packet);
                } else {
                    ESP_LOGE(ctx->tag, "TX queue empty, no message to send.");
                    err = ESP_ERR_INVALID_ARG;
                }

                if (err == ESP_ERR_INVALID_ARG) {
                    trace(ctx, "nothing left to send");
                } else {
                    trace(ctx, "%s %s, %" PRIu32 " ms after queueing: %s", err == ESP_OK ? "sent" : "NOT sent",
                          trace_cmd(ctx, tx_message.cmd), now - tx_message.sent_ms, esp_err_to_name(err));
                }

                if (err != ESP_OK) {
                    ESP_LOGE(ctx->tag, "Failed to TX message: %s - %s", ctx->status.protocol == GDO_PROTOCOL_SEC_PLUS_V2 ?
                             cmd_to_string(tx_message.cmd) : v1_cmd_to_string(tx_message.cmd), esp_err_to_name(err));
                    // TODO: send message to app about the failure
                } else {
                    ESP_LOGD(ctx->tag, "Sent command: %s", ctx->status.protocol == GDO_PROTOCOL_SEC_PLUS_V2 ?
                             cmd_to_string(tx_message.cmd) : v1_cmd_to_string(tx_message.cmd));
                    last_packet_time = esp_timer_get_time() / 1000;
                }

                break;
            }
            case GDO_EVENT_SYNC_COMPLETE:
                cb_event = GDO_CB_EVENT_SYNCED;
                break;
            case GDO_EVENT_OBST:
                cb_event = GDO_CB_EVENT_OBSTRUCTION;
                break;
            case GDO_EVENT_DOOR_POSITION_UPDATE:
                cb_event = GDO_CB_EVENT_DOOR_POSITION;
                break;
            case GDO_EVENT_LIGHT_UPDATE:
                cb_event = GDO_CB_EVENT_LIGHT;
                break;
            case GDO_EVENT_LOCK_UPDATE:
                cb_event = GDO_CB_EVENT_LOCK;
                break;
            case GDO_EVENT_MOTOR_UPDATE:
                cb_event = GDO_CB_EVENT_MOTOR;
                break;
            case GDO_EVENT_BUTTON_UPDATE:
                cb_event = GDO_CB_EVENT_BUTTON;
                break;
            case GDO_EVENT_BATTERY_UPDATE:
                cb_event = GDO_CB_EVENT_BATTERY;
                break;
            case GDO_EVENT_LEARN_UPDATE:
                cb_event = GDO_CB_EVENT_LEARN;
                break;
            case GDO_EVENT_OPENINGS_UPDATE:
                cb_event = GDO_CB_EVENT_OPENINGS;
                break;
            case GDO_EVENT_MOTION_UPDATE:
                cb_event = GDO_CB_EVENT_MOTION;
                break;
            case GDO_EVENT_TTC_UPDATE:
                cb_event = GDO_CB_EVENT_TTC;
                break;
            case GDO_EVENT_PAIRED_DEVICES_UPDATE:
                cb_event = GDO_CB_EVENT_PAIRED_DEVICES;
                break;
            case GDO_EVENT_DOOR_OPEN_DURATION_MEASUREMENT:
                cb_event = GDO_CB_EVENT_OPEN_DURATION_MEASUREMENT;
                break;
            case GDO_EVENT_DOOR_CLOSE_DURATION_MEASUREMENT:
                cb_event = GDO_CB_EVENT_CLOSE_DURATION_MEASUREMENT;
                break;
            default:
                ESP_LOGD(ctx->tag, "Unhandled gdo event: %d", event.gdo_event);
                break;
            }

            if (cb_event < GDO_CB_EVENT_MAX && ctx->event_callback) {
                ctx->event_callback(&ctx->status, cb_event, ctx->user_cb_arg);
            }
        }
    }

    vTaskDelete(NULL);
}

/******************************* STATUS FUNCTIONS ************************************/

static void update_door_state(gdo_ctx_t *ctx, const gdo_door_state_t door_state) {
    if (door_state >= GDO_DOOR_STATE_MAX) {
        ESP_LOGE(ctx->tag, "Invalid door state %d; requesting status", door_state);
        get_status(ctx);
        return;
    }

    if (door_state == ctx->status.door) {
        return;
    }

    if (door_state == GDO_DOOR_STATE_UNKNOWN) {
        // The opener is about to close with a warning. It announces what comes next, so
        // don't ask again: it would answer the same until then.
        ESP_LOGD(ctx->tag, "No door state");
        return;
    }

    bool was_door_unknown = ctx->status.door == GDO_DOOR_STATE_UNKNOWN;

    ESP_LOGD(ctx->tag, "Door state: %s", gdo_door_state_to_string(door_state));

    bool close_reversed = ctx->close_reversing && door_state == GDO_DOOR_STATE_OPENING;
    ctx->close_reversing = false;
    if (door_state != GDO_DOOR_STATE_CLOSING) {
        esp_timer_stop(ctx->close_stop_verify_timer);
        ctx->close_stop_verifying = false;
    }

    if (!ctx->status.open_ms) {
        // Only an uninterrupted move from fully closed gives a valid measurement.
        if (door_state == GDO_DOOR_STATE_OPENING) {
            ctx->door_start_opening = ctx->status.door == GDO_DOOR_STATE_CLOSED ? esp_timer_get_time() : 0;
        }
        if (door_state == GDO_DOOR_STATE_OPEN && ctx->status.door == GDO_DOOR_STATE_OPENING && ctx->door_start_opening != 0) {
            ctx->status.open_ms = (uint16_t)((esp_timer_get_time() - ctx->door_start_opening) / 1000ULL);
            ESP_LOGV(ctx->tag, "Open time: %u", ctx->status.open_ms);
            queue_event(ctx, (gdo_event_t){GDO_EVENT_DOOR_OPEN_DURATION_MEASUREMENT});
        }
    }

    if (!ctx->status.close_ms) {
        // Only an uninterrupted move from fully open gives a valid measurement.
        if (door_state == GDO_DOOR_STATE_CLOSING) {
            ctx->door_start_closing = ctx->status.door == GDO_DOOR_STATE_OPEN ? esp_timer_get_time() : 0;
        }
        if (door_state == GDO_DOOR_STATE_CLOSED && ctx->status.door == GDO_DOOR_STATE_CLOSING && ctx->door_start_closing != 0) {
            ctx->status.close_ms = (uint16_t)((esp_timer_get_time() - ctx->door_start_closing) / 1000ULL);
            ESP_LOGV(ctx->tag, "Close time: %u", ctx->status.close_ms);
            queue_event(ctx, (gdo_event_t){GDO_EVENT_DOOR_CLOSE_DURATION_MEASUREMENT});
        }
    }

    // Count the travel since the last 500ms tick while status.door still holds the old direction.
    // Also after the timer stopped itself at a partial target, which the door may have passed.
    esp_timer_stop(ctx->door_position_sync_timer);
    if (ctx->door_start_moving_ms &&
        (ctx->status.door == GDO_DOOR_STATE_OPENING || ctx->status.door == GDO_DOOR_STATE_CLOSING)) {
        update_position_estimate(ctx);
        if (door_state == GDO_DOOR_STATE_STOPPED) {
            clamp_to_partial_target(ctx);
        }
    }

    if (door_state == GDO_DOOR_STATE_OPENING || door_state == GDO_DOOR_STATE_CLOSING) {
        update_motor_state(ctx, GDO_MOTOR_STATE_ON);
        if (ctx->status.door_position >= 0) {
            ctx->door_start_moving_ms = (uint32_t)(esp_timer_get_time() / 1000);
            if (esp_timer_start_periodic(ctx->door_position_sync_timer, 500 * 1000) != ESP_OK) {
                ESP_LOGE(ctx->tag, "Failed to start door position sync timer");
            }
        }

        if (door_state == GDO_DOOR_STATE_OPENING && ctx->status.door_target >= ctx->status.door_position) {
            ctx->status.door_target = 0;
        } else if (door_state == GDO_DOOR_STATE_CLOSING && ctx->status.door_target <= ctx->status.door_position) {
            ctx->status.door_target = 10000;
        }

        if (close_reversed && ctx->status.door_target > 0 && ctx->status.door_target < ctx->status.door_position) {
            uint32_t up_ms = (uint32_t)((ctx->status.door_position - ctx->status.door_target) / 10000.0f * ctx->status.open_ms);
            uint32_t stop_delay_ms = up_ms > MOVE_TO_TARGET_STOP_LATENCY_MS ? up_ms - MOVE_TO_TARGET_STOP_LATENCY_MS : 1;
            ESP_LOGI(ctx->tag, "Reversed at %.2f%%: STOP scheduled at +%" PRIu32 "ms",
                     ctx->status.door_position / 100.0f, stop_delay_ms);
            gdo_sched_cmd_args_t args = {
                .cmd = (uint32_t)GDO_DOOR_ACTION_STOP,
                .door_cmd = true,
            };
            if (schedule_command(ctx, &args, stop_delay_ms * 1000) != ESP_OK) {
                ESP_LOGE(ctx->tag, "Failed to schedule STOP after reversing");
            }
        }

        ctx->status.last_move_direction = door_state;
    } else {
        if (door_state == GDO_DOOR_STATE_STOPPED) {
            if (ctx->status.door_position < 0) {
                ESP_LOGW(ctx->tag, "Unknown door position");
            } else {
                // Also covers a stop without a tracked move, e.g. a missed status packet.
                ctx->status.door_position = clamp_partial_position(ctx->status.door_position);
            }
        } else if (door_state == GDO_DOOR_STATE_OPEN) {
            ctx->status.door_position = 0;
        } else if (door_state == GDO_DOOR_STATE_CLOSED) {
            ctx->status.door_position = 10000;
            if (ctx->status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
                gdo_sched_cmd_args_t args = {
                    .cmd = (uint32_t)GDO_CMD_GET_OPENINGS,
                };
                esp_err_t err = schedule_command(ctx, &args, 250 * 1000);
                if (err != ESP_OK) {
                    ESP_LOGE(ctx->tag, "Failed to schedule openings refresh: %s", esp_err_to_name(err));
                }
            }
        }

        ctx->door_start_moving_ms = 0;
        update_motor_state(ctx, GDO_MOTOR_STATE_OFF);
        ctx->status.door_target = ctx->status.door_position;
    }

    ctx->status.door = door_state;

    if (was_door_unknown && ctx->status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        if (ctx->sync_task_handle) {
            xTaskNotifyGive(ctx->sync_task_handle);
        } else if (ctx->protocol_forced &&
                   ctx->status.protocol == GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL &&
                   !ctx->status.synced) {
            // The panel came up after the sync task gave up, and nothing else retries
            ESP_LOGI(ctx->tag, "Smart wall panel found after sync timeout");
            ctx->status.synced = true;
            ctx->status.toggle_only = true;
            queue_event(ctx, (gdo_event_t){GDO_EVENT_SYNC_COMPLETE});
        }
    }

    queue_event(ctx, (gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
}

/**
 * @brief Gets the total number of paired devices with the GDO for the specified type.
 * @param type The type of paired devices to get the total for.
*/
static void get_paired_devices(gdo_ctx_t *ctx, gdo_paired_device_type_t type) {
    if (type >= GDO_PAIRED_DEVICE_TYPE_MAX) {
        ESP_LOGE(ctx->tag, "Invalid paired device type");
        return;
    }

    queue_command(ctx, GDO_CMD_GET_PAIRED_DEVICES, type, 0, 0);
}

/************************************ INLINE UTILITIES **********************************/

/**
 * @brief Gets the current status of the GDO.
*/
inline static esp_err_t get_status(gdo_ctx_t *ctx) {
    // Security+ 1.0 has no status request: the wall panel (or the emulation timer) polls
    // status. Like learn and clear-paired, this is a Security+ 2.0-only command.
    if (ctx->status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    return queue_command(ctx, GDO_CMD_GET_STATUS, 0, 0, 0);
}

/**
 * @brief Gets the current total openings of the GDO.
*/
inline static esp_err_t get_openings(gdo_ctx_t *ctx) {
    return queue_command(ctx, GDO_CMD_GET_OPENINGS,0, 0, 0);
}

/**
 * @brief Sends a door action command to the GDO.
 * @param action The action to send to the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
inline static esp_err_t send_door_action(gdo_ctx_t *ctx, gdo_door_action_t action) {
    esp_err_t err = ESP_OK;
    if (ctx->status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(ctx, V1_CMD_TOGGLE_DOOR_PRESS);
    } else {
        err = queue_command(ctx, GDO_CMD_DOOR_ACTION, action, 1, 1);
        if (err == ESP_OK) {
            --ctx->status.rolling_code; // only increment after the second command
            err = queue_command(ctx, GDO_CMD_DOOR_ACTION, action, 0, 1);
        }
    }

    return err;
}

/**
 * @brief Updates the local light state and queues an event if it has changed.
 * @param light_state The new light state to update to.
*/
inline static void update_light_state(gdo_ctx_t *ctx, gdo_light_state_t light_state) {
    if (light_state == ctx->status.light) {
        return;
    }

    ESP_LOGD(ctx->tag, "Light state: %s", gdo_light_state_to_string(light_state));
    ctx->status.light = light_state;
    queue_event(ctx, (gdo_event_t){GDO_EVENT_LIGHT_UPDATE});
}

/**
 * @brief Updates the local lock state and queues an event if it has changed.
 * @param lock_state The new lock state to update to.
*/
inline static void update_lock_state(gdo_ctx_t *ctx, gdo_lock_state_t lock_state) {
    if (lock_state == ctx->status.lock) {
        return;
    }

    ESP_LOGD(ctx->tag, "Lock state: %s", gdo_lock_state_to_string(lock_state));
    ctx->status.lock = lock_state;
    queue_event(ctx, (gdo_event_t){GDO_EVENT_LOCK_UPDATE});
}

/**
 * @brief Updates the local obstruction state and queues an event if it has changed.
 * @param obstruction_state The new obstruction state to update to.
*/
inline static void update_obstruction_state(gdo_ctx_t *ctx, gdo_obstruction_state_t obstruction_state) {
    if (obstruction_state == ctx->status.obstruction) {
        return;
    }

    ESP_LOGD(ctx->tag, "Obstruction state: %s", gdo_obstruction_state_to_string(obstruction_state));
    ctx->status.obstruction = obstruction_state;
    queue_event(ctx, (gdo_event_t){GDO_EVENT_OBST});

    // (Re)start the verify poll from this trip, so its first STATUS lands past the lag.
    if (obstruction_state == GDO_OBSTRUCTION_STATE_OBSTRUCTED && ctx->obst_verify_timer) {
        esp_timer_stop(ctx->obst_verify_timer);
        esp_timer_start_once(ctx->obst_verify_timer, OBST_VERIFY_INTERVAL_MS * 1000);
    }
}

/**
 * @brief Updates the local learn state and queues an event if it has changed.
 * Also gets the total paired devices if the learn state changed to inactive to check for new paired devices.
 * @param learn_state The new learn state to update to.
*/
inline static void update_learn_state(gdo_ctx_t *ctx, gdo_learn_state_t learn_state) {
    if (learn_state == ctx->status.learn) {
        return;
    }

    ESP_LOGD(ctx->tag, "Learn state: %s", gdo_learn_state_to_string(learn_state));
    ctx->status.learn = learn_state;
    queue_event(ctx, (gdo_event_t){GDO_EVENT_LEARN_UPDATE});
    if (learn_state == GDO_LEARN_STATE_INACTIVE && ctx->status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        get_paired_devices(ctx, GDO_PAIRED_DEVICE_TYPE_ALL);
    }
}

/**
 * @brief Handles the light state when it was changed by a command from the GDO.
 * @param light_action The action the GDO sent to change the light state.
*/
inline static void handle_light_action(gdo_ctx_t *ctx, gdo_light_action_t light_action) {
    gdo_light_state_t light_state = ctx->status.light;
    switch(light_action) {
    case GDO_LIGHT_ACTION_OFF:
        light_state = GDO_LIGHT_STATE_OFF;
        break;
    case GDO_LIGHT_ACTION_ON:
        light_state = GDO_LIGHT_STATE_ON;
        break;
    case GDO_LIGHT_ACTION_TOGGLE:
        if (light_state < GDO_LIGHT_STATE_MAX) {
            light_state = light_state == GDO_LIGHT_STATE_OFF ? GDO_LIGHT_STATE_ON : GDO_LIGHT_STATE_OFF;
        }
        break;
    default:
        light_state = GDO_LIGHT_STATE_MAX;
        break;
    }

    update_light_state(ctx, light_state);
}

/**
 * @brief Handles the lock state when it was changed by a command from the GDO.
 * @param lock_action The action the GDO sent to change the lock state.
*/
inline static void handle_lock_action(gdo_ctx_t *ctx, gdo_lock_action_t lock_action) {
    gdo_lock_state_t lock_state = ctx->status.lock;
    switch(lock_action) {
    case GDO_LOCK_ACTION_LOCK:
        lock_state = GDO_LOCK_STATE_LOCKED;
        break;
    case GDO_LOCK_ACTION_UNLOCK:
        lock_state = GDO_LOCK_STATE_UNLOCKED;
        break;
    case GDO_LOCK_ACTION_TOGGLE:
        if (lock_state < GDO_LOCK_STATE_MAX) {
            lock_state = lock_state == GDO_LOCK_STATE_LOCKED ? GDO_LOCK_STATE_UNLOCKED : GDO_LOCK_STATE_LOCKED;
        }
        break;
    default:
        lock_state = GDO_LOCK_STATE_MAX;
        break;
    }

    update_lock_state(ctx, lock_state);
}

/**
 * @brief Updates the local motor state and queues an event if it has changed.
 * @param motor_state The new motor state to update to.
*/
inline static void update_motor_state(gdo_ctx_t *ctx, gdo_motor_state_t motor_state) {
    ESP_LOGD(ctx->tag, "Motor state: %s", gdo_motor_state_to_string(motor_state));
    if (motor_state != ctx->status.motor) {
        ctx->status.motor = motor_state;
        queue_event(ctx, (gdo_event_t){GDO_EVENT_MOTOR_UPDATE});
    }
}

/**
 * @brief Updates the local button state and queues an event if it has changed.
 * @param button_state The new button state to update to.
*/
inline static void update_button_state(gdo_ctx_t *ctx, gdo_button_state_t button_state) {
    ESP_LOGD(ctx->tag, "Button state: %s", gdo_button_state_to_string(button_state));
    if (button_state == GDO_BUTTON_STATE_RELEASED) {
        get_status(ctx);
    }

    if (button_state != ctx->status.button) {
        ctx->status.button = button_state;
        queue_event(ctx, (gdo_event_t){GDO_EVENT_BUTTON_UPDATE});
    }
}

/**
 * @brief Updates the local motion state and queues an event if it has changed.
 * Also starts a timer to clear the motion state if not reset.
 * @param motion_state The new motion state to update to.
 * @details Motion is a Security+ 2.0 only concept. `gdo_sync_task()` probes for a V2
 * opener by optimistically setting the protocol to V2 and running the V2 decoder against
 * a bus that may still turn out to be V1, so the protocol alone does not prove we are
 * talking to a V2 opener; only a completed sync does. Without the `synced` check a
 * corrupt V1 frame that happens to satisfy the wireline signature and parity checks can
 * decode as GDO_CMD_MOTION and publish a motion event on an opener that has no motion
 * sensor at all.
*/
inline static void update_motion_state(gdo_ctx_t *ctx, gdo_motion_state_t motion_state) {
    if (ctx->status.protocol != GDO_PROTOCOL_SEC_PLUS_V2 || !ctx->status.synced) {
        ESP_LOGD(ctx->tag, "Ignoring motion state on unsynced or non-secplus-v2 opener");
        return;
    }

    ESP_LOGD(ctx->tag, "Motion state: %s", gdo_motion_state_to_string(motion_state));
    if (motion_state == GDO_MOTION_STATE_DETECTED) {
        esp_timer_stop(ctx->motion_detect_timer);
        esp_timer_start_once(ctx->motion_detect_timer, 3000 * 1000);
    }

    if (ctx->status.motion != motion_state) {
        ctx->status.motion = motion_state;
        queue_event(ctx, (gdo_event_t){GDO_EVENT_MOTION_UPDATE});
    }

    get_status(ctx);
}

/**
 * @brief Updates the local openings count and queues an event if it has changed.
 * @param flag The flag from the GDO to indicate if the openings count is from our request.
 * @param count The new openings count to update to.
*/
inline static void update_openings(gdo_ctx_t *ctx, uint8_t flag, uint16_t count) {
    ESP_LOGD(ctx->tag, "Openings: %u", count);
    if (flag == 0 || ctx->status.openings != 0) {
        if (ctx->status.openings != count) {
            ctx->status.openings = count;
            queue_event(ctx, (gdo_event_t){GDO_EVENT_OPENINGS_UPDATE});
        }
    }
    // Ignoring openings, not from our request
}

/**
 * @brief Updates the local TTC and queues an event if it has changed.
 * @param ttc The new TTC to update to.
*/
inline static void update_ttc(gdo_ctx_t *ctx, uint16_t ttc) {
    ESP_LOGD(ctx->tag, "TTC: %u", ttc);
    if (ctx->status.ttc_seconds != ttc) {
        ctx->status.ttc_seconds = ttc;
        queue_event(ctx, (gdo_event_t){GDO_EVENT_TTC_UPDATE});
    }
}

/**
 * @brief Updates the local paired devices count and queues an event if it has changed.
 * @param type The type of paired devices to update.
*/
inline static void update_paired_devices(gdo_ctx_t *ctx, gdo_paired_device_type_t type, uint8_t count) {
    ESP_LOGD(ctx->tag, "Paired devices: %u", count);
    bool changed = false;
    if (type == GDO_PAIRED_DEVICE_TYPE_ALL && ctx->status.paired_devices.total_all != count) {
        changed = true;
        ctx->status.paired_devices.total_all = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_REMOTE && ctx->status.paired_devices.total_remotes != count) {
        changed = true;
        ctx->status.paired_devices.total_remotes = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_KEYPAD && ctx->status.paired_devices.total_keypads != count) {
        changed = true;
        ctx->status.paired_devices.total_keypads = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_WALL_CONTROL && ctx->status.paired_devices.total_wall_controls != count) {
        changed = true;
        ctx->status.paired_devices.total_wall_controls = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_ACCESSORY && ctx->status.paired_devices.total_accessories != count) {
        changed = true;
        ctx->status.paired_devices.total_accessories = count;
    }

    if (ctx->status.synced && changed) {
        queue_event(ctx, (gdo_event_t){GDO_EVENT_PAIRED_DEVICES_UPDATE});
    }
}

/**
 * @brief Updates the local battery state and queues an event if it has changed.
 * @param battery_state The new battery state to update to.
*/
inline static void update_battery_state(gdo_ctx_t *ctx, gdo_battery_state_t battery_state) {
    ESP_LOGD(ctx->tag, "Battery state: %s", gdo_battery_state_to_string(battery_state));
    if (battery_state != ctx->status.battery) {
        ctx->status.battery = battery_state;
        queue_event(ctx, (gdo_event_t){GDO_EVENT_BATTERY_UPDATE});
    }
}

/**
 * @brief Queues an event to the event queue.
 * @param event The event to queue.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the gdo event queue hasn't been created yet,
 * ESP_ERR_NO_MEM if the queue is full.
*/
inline static esp_err_t queue_event(gdo_ctx_t *ctx, gdo_event_t event) {
    if (!ctx->event_queue) {
        ESP_LOGE(ctx->tag, "Event Queue not created!");
        return ESP_ERR_INVALID_STATE;
    }

    if (xQueueSend(ctx->event_queue, &event, 0) == pdFALSE) {
        ESP_LOGE(ctx->tag, "Event Queue Full!");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
