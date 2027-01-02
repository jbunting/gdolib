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

#ifndef GDO_H
#define GDO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <driver/uart.h>
#include <driver/gpio.h>

typedef enum {
    GDO_DOOR_STATE_UNKNOWN = 0,
    GDO_DOOR_STATE_OPEN,
    GDO_DOOR_STATE_CLOSED,
    GDO_DOOR_STATE_STOPPED,
    GDO_DOOR_STATE_OPENING,
    GDO_DOOR_STATE_CLOSING,
    GDO_DOOR_STATE_MAX,
} gdo_door_state_t;

typedef enum {
    GDO_LIGHT_STATE_OFF = 0,
    GDO_LIGHT_STATE_ON,
    GDO_LIGHT_STATE_MAX,
} gdo_light_state_t;

typedef enum {
    GDO_LOCK_STATE_UNLOCKED = 0,
    GDO_LOCK_STATE_LOCKED,
    GDO_LOCK_STATE_MAX,
} gdo_lock_state_t;

typedef enum {
    GDO_MOTION_STATE_CLEAR = 0,
    GDO_MOTION_STATE_DETECTED,
    GDO_MOTION_STATE_MAX,
} gdo_motion_state_t;

typedef enum {
    GDO_OBSTRUCTION_STATE_OBSTRUCTED = 0,
    GDO_OBSTRUCTION_STATE_CLEAR,
    GDO_OBSTRUCTION_STATE_MAX,
} gdo_obstruction_state_t;

typedef enum {
    GDO_MOTOR_STATE_OFF = 0,
    GDO_MOTOR_STATE_ON,
    GDO_MOTOR_STATE_MAX,
} gdo_motor_state_t;

typedef enum {
    GDO_BUTTON_STATE_PRESSED = 0,
    GDO_BUTTON_STATE_RELEASED,
    GDO_BUTTON_STATE_MAX,
} gdo_button_state_t;

typedef enum {
    GDO_BATT_STATE_UNKNOWN = 0,
    GDO_BATT_STATE_CHARGING = 0x6,
    GDO_BATT_STATE_FULL = 0x8,
    GDO_BATT_STATE_MAX = 0xff,
} gdo_battery_state_t;

typedef enum {
    GDO_LEARN_STATE_INACTIVE = 0,
    GDO_LEARN_STATE_ACTIVE,
    GDO_LEARN_STATE_MAX,
} gdo_learn_state_t;

typedef enum {
    GDO_PAIRED_DEVICE_TYPE_ALL = 0,
    GDO_PAIRED_DEVICE_TYPE_REMOTE,
    GDO_PAIRED_DEVICE_TYPE_KEYPAD,
    GDO_PAIRED_DEVICE_TYPE_WALL_CONTROL,
    GDO_PAIRED_DEVICE_TYPE_ACCESSORY,
    GDO_PAIRED_DEVICE_TYPE_MAX,
} gdo_paired_device_type_t;

typedef enum {
    GDO_PROTOCOL_UNKNOWN = 0,
    GDO_PROTOCOL_SEC_PLUS_V1,
    GDO_PROTOCOL_SEC_PLUS_V2,
    GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL,
    GDO_PROTOCOL_MAX,
} gdo_protocol_type_t;

typedef enum {
    GDO_CB_EVENT_SYNCED = 0,
    GDO_CB_EVENT_OBSTRUCTION,
    GDO_CB_EVENT_DOOR_POSITION,
    GDO_CB_EVENT_LIGHT,
    GDO_CB_EVENT_LOCK,
    GDO_CB_EVENT_MOTOR,
    GDO_CB_EVENT_BUTTON,
    GDO_CB_EVENT_BATTERY,
    GDO_CB_EVENT_LEARN,
    GDO_CB_EVENT_OPENINGS,
    GDO_CB_EVENT_MOTION,
    GDO_CB_EVENT_TTC,
    GDO_CB_EVENT_PAIRED_DEVICES,
    GDO_CB_EVENT_OPEN_DURATION_MEASUREMENT,
    GDO_CB_EVENT_CLOSE_DURATION_MEASUREMENT,
    GDO_CB_EVENT_MAX,
} gdo_cb_event_t;

typedef struct {
    uint8_t total_remotes;
    uint8_t total_keypads;
    uint8_t total_wall_controls;
    uint8_t total_accessories;
    uint8_t total_all;
} gdo_paired_device_t;

typedef struct {
    gdo_protocol_type_t protocol; // Protocol type
    gdo_door_state_t door; // Door state
    gdo_light_state_t light; // Light state
    gdo_lock_state_t lock; // Lock state
    gdo_motion_state_t motion; // Motion state
    gdo_obstruction_state_t obstruction; // Obstruction state
    gdo_motor_state_t motor; // Motor state
    gdo_button_state_t button; // Button state
    gdo_battery_state_t battery; // Battery state
    gdo_learn_state_t learn; // Learn state
    gdo_paired_device_t paired_devices; // Paired devices
    bool synced; // Synced state
    uint16_t openings; // Number of openings
    uint16_t ttc_seconds; // Time to close in seconds
    uint16_t open_ms; // Time door takes to open from fully closed in milliseconds
    uint16_t close_ms; // Time door takes to close from fully open in milliseconds
    int32_t door_position; // Door position in percentage (0-10000) [OPEN-CLOSED]
    int32_t door_target; // Door target position in percentage (0-10000) [OPEN-CLOSED]
    uint32_t client_id; // Client ID
    uint32_t rolling_code; // Rolling code
    bool toggle_only; // Used when the door opener only supports the toggle command.
    gdo_door_state_t last_move_direction; // Last move direction
} gdo_status_t;

typedef struct {
    uart_port_t uart_num; // UART port number
    bool obst_from_status; // Use obstruction status from status message
    bool invert_uart; // Invert both UART lines (TX and RX); same as setting invert_tx and invert_rx
    gpio_num_t uart_tx_pin; // UART TX pin
    gpio_num_t uart_rx_pin; // UART RX pin
    gpio_num_t obst_in_pin; // Obstruction input pin
    bool invert_tx; // Invert the UART TX line only (ORed with invert_uart)
    bool invert_rx; // Invert the UART RX line only (ORed with invert_uart)
} gdo_config_t;

#define GDO_PAIRED_DEVICE_COUNT_UNKNOWN 0xff

/**
 * @brief Callback function for GDO events.
 * @param status The current status of the GDO.
 * @param event The event that occurred.
 * @param user_arg optional user argument to be passed to the callback.
*/
typedef void (*gdo_event_callback_t)(const gdo_status_t *status, gdo_cb_event_t event, void *user_arg);

/**
 * @brief Receives one line of text per step of the bus traffic. See gdo_set_trace_callback().
*/
typedef void (*gdo_trace_callback_t)(const char *message, void *user_arg);

/**
 * @brief Opaque handle to a single GDO connection (one per UART port).
 * @details Obtained from gdo_init() and passed to every other API function.
 * Multiple handles may be created and driven concurrently, one per UART port.
 */
typedef struct gdo_ctx *gdo_handle_t;

/**
 * @brief Initializes a GDO driver instance.
 * @param config The configuration for the GDO driver.
 * @param handle Output; receives the handle for the newly created instance on success.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the config/handle is invalid,
 * ESP_ERR_NO_MEM if memory allocation fails.
*/
esp_err_t gdo_init(const gdo_config_t *config, gdo_handle_t *handle);

/**
 * @brief Stops and deletes the GDO driver instance and frees its resources.
 * The TX pin is left driven at the UART idle level so that the opener doesn't see a button press.
 * @param handle The GDO instance handle.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not initialized.
*/
esp_err_t gdo_deinit(gdo_handle_t handle);

/**
 * @brief Starts the GDO driver and the UART.
 * @param handle The GDO instance handle.
 * @param event_callback The callback function to be called when an event occurs.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, other non-zero errors.
*/
esp_err_t gdo_start(gdo_handle_t handle, gdo_event_callback_t event_callback, void *user_arg);

/**
 * @brief Gets the current status of the GDO.
 * @param handle The GDO instance handle.
 * @param status a pointer to the status structure to be filled.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if status is NULL.
 * @note This function is perfomred in a critical section and should be called with caution.
*/
esp_err_t gdo_get_status(gdo_handle_t handle, gdo_status_t *status);

/**
 * @brief Starts the task that syncs the state of the GDO with the controller.
 * @param handle The GDO instance handle.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, ESP_ERR_NOT_FINISHED if the task is already running.
*/
esp_err_t gdo_sync(gdo_handle_t handle);

/**
 * @brief Counters for bus messages that were lost. Security+ 2.0 only.
*/
typedef struct {
    uint32_t missed;          /**< Polls that found a state nobody had announced */
    uint32_t garbled;         /**< Received packets, or pieces of one, that could not be read, other than our own */
    uint32_t echo_lost;       /**< Packets of ours that did not come back intact. The opener may still have read them. */
    uint32_t polls_unanswered; /**< Polls the opener did not answer */
} gdo_bus_stats_t;

/**
 * @brief Reads the counters of lost bus messages.
 * @param handle The GDO instance handle.
 * @param stats a pointer to the structure to be filled.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if an argument is NULL.
*/
esp_err_t gdo_get_bus_stats(gdo_handle_t handle, gdo_bus_stats_t *stats);

/**
 * @brief Asks the opener for its status, to catch a change whose announcement was missed.
 * @details Openers announce changes themselves, so this is a safety net; every few minutes is enough.
 * Nothing is sent when a status arrived within the last 10 seconds, for example the answer to the
 * driver's own check of an opener that has been silent for 5 minutes.
 * @param handle The GDO instance handle.
 * @return ESP_OK if the request was queued or not needed, ESP_ERR_INVALID_STATE if not synced, not on Security+ 2.0,
 * the door is moving or another command is waiting. Try again later.
*/
esp_err_t gdo_poll_status(gdo_handle_t handle);

/**
 * @brief Opens the door.
 * @param handle The GDO instance handle.
 * @return ESP_OK on success, other non-zero errors.
*/
esp_err_t gdo_door_open(gdo_handle_t handle);

/**
 * @brief Closes the door.
 * @param handle The GDO instance handle.
 * @return ESP_OK on success, other non-zero errors.
*/
esp_err_t gdo_door_close(gdo_handle_t handle);

/**
 * @brief Stops the door.
 * @param handle The GDO instance handle.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_stop(gdo_handle_t handle);

/**
 * @brief Toggles the door.
 * @param handle The GDO instance handle.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_toggle(gdo_handle_t handle);

/**
 * @brief Moves the door to a specific target.
 * @param handle The GDO instance handle.
 * @param target The target position to move the door to.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_move_to_target(gdo_handle_t handle, uint32_t target);

/**
 * @brief Turns the light on.
 * @param handle The GDO instance handle.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_on(gdo_handle_t handle);

/**
 * @brief Turns the light off.
 * @param handle The GDO instance handle.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_off(gdo_handle_t handle);

/**
 * @brief Toggles the light.
 * @param handle The GDO instance handle.
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if current state is unknown,
 * ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_toggle(gdo_handle_t handle);

/**
 * @brief Locks the door.
 * @param handle The GDO instance handle.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_lock(gdo_handle_t handle);

/**
 * @brief Unlocks the door.
 * @param handle The GDO instance handle.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_unlock(gdo_handle_t handle);

/**
 * @brief Toggles the lock.
 * @param handle The GDO instance handle.
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if current state is unknown,
 * ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_toggle_lock(gdo_handle_t handle);

/**
 * @brief Activates the learn mode.
 * @param handle The GDO instance handle.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_activate_learn(gdo_handle_t handle);

/**
 * @brief Deactivates the learn mode.
 * @param handle The GDO instance handle.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_deactivate_learn(gdo_handle_t handle);

/**
 * @brief Clears the paired devices.
 * @param handle The GDO instance handle.
 * @param type The type of paired devices to clear.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_clear_paired_devices(gdo_handle_t handle, gdo_paired_device_type_t type);

/**
 * @brief Get the door state as a string.
 * @param state The door state.
 * @return The door state as a string.
*/
const char *gdo_door_state_to_string(gdo_door_state_t state);

/**
 * @brief Get the light state as a string.
 * @param state The light state.
 * @return The light state as a string.
*/
const char *gdo_light_state_to_string(gdo_light_state_t state);

/**
 * @brief Get the lock state as a string.
 * @param state The lock state.
 * @return The lock state as a string.
*/
const char *gdo_lock_state_to_string(gdo_lock_state_t state);

/**
 * @brief Get the motion state as a string.
 * @param state The motion state.
 * @return The motion state as a string.
*/
const char *gdo_motion_state_to_string(gdo_motion_state_t state);

/**
 * @brief Get the obstruction state as a string.
 * @param state The obstruction state.
 * @return The obstruction state as a string.
*/
const char *gdo_obstruction_state_to_string(gdo_obstruction_state_t state);

/**
 * @brief Get the motor state as a string.
 * @param state The motor state.
 * @return The motor state as a string.
*/
const char *gdo_motor_state_to_string(gdo_motor_state_t state);

/**
 * @brief Get the button state as a string.
 * @param state The button state.
 * @return The button state as a string.
*/
const char *gdo_button_state_to_string(gdo_button_state_t state);

/**
 * @brief Get the battery state as a string.
 * @param state The battery state.
 * @return The battery state as a string.
*/
const char *gdo_battery_state_to_string(gdo_battery_state_t state);

/**
 * @brief Get the learn state as a string.
 * @param state The learn state.
 * @return The learn state as a string.
*/
const char *gdo_learn_state_to_string(gdo_learn_state_t state);

/**
 * @brief Get the paired device type as a string.
 * @param type The paired device type.
 * @return The paired device type as a string.
*/
const char *gdo_paired_device_type_to_string(gdo_paired_device_type_t type);

/**
 * @brief Get the protocol type as a string.
 * @param type The protocol type.
 * @return The protocol type as a string.
*/
const char *gdo_protocol_type_to_string(gdo_protocol_type_t type);

/**
 * @brief Sets the Security+ V2 rolling code.
 * @param handle The GDO instance handle.
 * @param rolling_code The rolling code to set.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the GDO is already synced.
*/
esp_err_t gdo_set_rolling_code(gdo_handle_t handle, uint32_t rolling_code);

/**
 * @brief Sets the Security+ V2 client id.
 * @param handle The GDO instance handle.
 * @param client_id The client id to set.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the GDO is already synced.
*/
esp_err_t gdo_set_client_id(gdo_handle_t handle, uint32_t client_id);

/**
 * @brief Sets the protocol to use to communicate with the GDO.
 * @param handle The GDO instance handle.
 * @param protocol The protocol to use.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the protocol is invalid,
 * ESP_ERR_INVALID_STATE if the protocol is already set.
*/
esp_err_t gdo_set_protocol(gdo_handle_t handle, gdo_protocol_type_t protocol);

/**
 * @brief Sets the time the door takes to open from fully closed in milliseconds.
 * @param handle The GDO instance handle.
 * @param ms The time the door takes to open from fully closed in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the ms is invalid.
*/
esp_err_t gdo_set_open_duration(gdo_handle_t handle, uint16_t ms);

/**
 * @brief Sets the time the door takes to close from fully open in milliseconds.
 * @param handle The GDO instance handle.
 * @param ms The time the door takes to close from fully open in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the ms is invalid.
*/
esp_err_t gdo_set_close_duration(gdo_handle_t handle, uint16_t ms);

/**
 * @brief Sets the minimum time in milliseconds to wait between sending consecutive commands.
 * @param handle The GDO instance handle.
 * @param ms The minimum time in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the time is invalid.
*/
esp_err_t gdo_set_min_command_interval(gdo_handle_t handle, uint32_t ms);

/**
 * @brief Enables or disables the toggle only mode, may be required by openers that do not have obstruction sensors connected.
 * @param handle The GDO instance handle.
 * @param toggle_only true to enable toggle only mode, false to disable.
 */
void gdo_set_toggle_only(gdo_handle_t handle, bool toggle_only);

/**
 * @brief Reports every command queued, sent, held back or dropped, and every packet received.
 * @details For hosts that compile out or filter ESP-IDF logs. The callback runs in whichever
 * task did the work (the driver's own tasks, the esp_timer task or the caller's), so it must be
 * quick. The message is only valid during the call.
 * @param handle The GDO instance handle.
 * @param callback The function to call, or NULL to turn tracing off. Set it before gdo_start().
 * @param user_arg Optional argument passed to the callback.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the handle is NULL.
 */
esp_err_t gdo_set_trace_callback(gdo_handle_t handle, gdo_trace_callback_t callback, void *user_arg);

#ifdef __cplusplus
}
#endif // __cplusplus
#endif // GDO_H
