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

#include "esp_log.h"
#include "gdo.h"

static const char *TAG = "test_main";

static void gdo_event_handler(const gdo_status_t* status, gdo_cb_event_t event, void *arg)
{
    // The handle is passed through as the user_arg to gdo_start() so the
    // callback can re-enter the API for this instance.
    gdo_handle_t gdo = (gdo_handle_t)arg;

    switch (event) {
    case GDO_CB_EVENT_SYNCED:
        ESP_LOGI(TAG, "Synced: %s, protocol: %s", status->synced ? "true" : "false", gdo_protocol_type_to_string(status->protocol));
        if (status->protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
            ESP_LOGI(TAG, "Client ID: %" PRIu32 ", Rolling code: %" PRIu32, status->client_id, status->rolling_code);
        }

        if (!status->synced) {
            if (gdo_set_rolling_code(gdo, status->rolling_code + 100) != ESP_OK) {
                ESP_LOGE(TAG, "Failed to set rolling code");
            } else {
                ESP_LOGI(TAG, "Rolling code set to %" PRIu32 ", retryng sync", status->rolling_code);
                gdo_sync(gdo);
            }
        }
        break;
    case GDO_CB_EVENT_LIGHT:
        ESP_LOGI(TAG, "Light: %s", gdo_light_state_to_string(status->light));
        break;
    case GDO_CB_EVENT_LOCK:
        ESP_LOGI(TAG, "Lock: %s", gdo_lock_state_to_string(status->lock));
        break;
    case GDO_CB_EVENT_DOOR_POSITION:
        ESP_LOGI(TAG, "Door: %s, %.2f%%, target: %.2f%%", gdo_door_state_to_string(status->door),
                 (float)status->door_position, (float)status->door_target);
        break;
    case GDO_CB_EVENT_LEARN:
        ESP_LOGI(TAG, "Learn: %s", gdo_learn_state_to_string(status->learn));
        break;
    case GDO_CB_EVENT_OBSTRUCTION:
        ESP_LOGI(TAG, "Obstruction: %s", gdo_obstruction_state_to_string(status->obstruction));
        break;
    case GDO_CB_EVENT_MOTION:
        ESP_LOGI(TAG, "Motion: %s", gdo_motion_state_to_string(status->motion));
        break;
    case GDO_CB_EVENT_BATTERY:
        ESP_LOGI(TAG, "Battery: %s", gdo_battery_state_to_string(status->battery));
        break;
    case GDO_CB_EVENT_BUTTON:
        ESP_LOGI(TAG, "Button: %s", gdo_button_state_to_string(status->button));
        break;
    case GDO_CB_EVENT_MOTOR:
        ESP_LOGI(TAG, "Motor: %s", gdo_motor_state_to_string(status->motor));
        break;
    case GDO_CB_EVENT_OPENINGS:
        ESP_LOGI(TAG, "Openings: %d", status->openings);
        break;
    case GDO_CB_EVENT_TTC:
        ESP_LOGI(TAG, "Time to close: %d", status->ttc_seconds);
        break;
    case GDO_CB_EVENT_PAIRED_DEVICES:
        ESP_LOGI(TAG, "Paired devices: %d remotes, %d keypads, %d wall controls, %d accessories, %d total",
                 status->paired_devices.total_remotes, status->paired_devices.total_keypads,
                 status->paired_devices.total_wall_controls, status->paired_devices.total_accessories,
                 status->paired_devices.total_all);
        break;
    default:
        ESP_LOGI(TAG, "Unknown event: %d", event);
        break;
    }
}

void app_main(void)
{
    // One config per garage door opener. Each instance owns a distinct UART
    // port (and its own TX/RX/obstruction pins); they run concurrently.
    static const gdo_config_t gdo_confs[] = {
        {
            .invert_uart = true,
            .obst_from_status = true,
            .uart_num = UART_NUM_1,
            .uart_tx_pin = 1,
            .uart_rx_pin = 2,
            .obst_in_pin = 5,
        },
        {
            .invert_uart = true,
            .obst_from_status = true,
            .uart_num = UART_NUM_2,
            .uart_tx_pin = 6,
            .uart_rx_pin = 7,
            .obst_in_pin = 8,
        },
        {
            .invert_uart = true,
            .obst_from_status = true,
            .uart_num = UART_NUM_0,
            .uart_tx_pin = 9,
            .uart_rx_pin = 10,
            .obst_in_pin = 11,
        },
    };

    for (size_t i = 0; i < sizeof(gdo_confs) / sizeof(gdo_confs[0]); i++) {
        gdo_handle_t gdo = NULL;
        esp_err_t err = gdo_init(&gdo_confs[i], &gdo);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "gdo_init failed for UART %d: %s", gdo_confs[i].uart_num, esp_err_to_name(err));
            continue;
        }

        // Pass the handle as the user_arg so the callback can act on this instance.
        err = gdo_start(gdo, gdo_event_handler, gdo);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "gdo_start failed for UART %d: %s", gdo_confs[i].uart_num, esp_err_to_name(err));
            gdo_deinit(gdo);
            continue;
        }

        ESP_LOGI(TAG, "GDO on UART %d started!", gdo_confs[i].uart_num);
    }
}
