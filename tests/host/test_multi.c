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

/*
 * Three instances at once, each with its own simulated Security+ 2.0 opener. Unlike the other
 * tests this one runs the real tasks, the sync task included, and sends our own bytes back to
 * us like the shared wire does. The pins and polarities are those of an optically isolated
 * board: TX not inverted, RX inverted.
 */

#include "harness.h"

#define DOORS 3
#define MINUTE (60 * 1000)

typedef struct {
    // the opener
    uint64_t id;
    gdo_door_state_t door;
    bool light;
    uint16_t openings;
    uint32_t newest_code; // ignores anything older
    uint32_t travel_ms;
    bool dead;
    bool ignores_stop_while_closing;
    uint8_t status_byte1;
    uint32_t sends_code;
    // what it was asked
    int status_requests, openings_requests, door_commands, light_commands, old_codes;
    uint32_t last_sent_ms, last_heard_ms; // on the wire
    uint32_t smallest_gap_ms;
    // the host driving it
    gdo_handle_t gdo;
    int synced_events, failed_syncs;
    uint32_t last_poll_ms;
    bool no_retry;
} door_t;

static door_t s_doors[DOORS];
static const int k_tx_pins[DOORS] = {4, 32, 33};
static const int k_rx_pins[DOORS] = {36, 39, 35};

/* ---------------------------------------------------------------- the wire */

typedef struct {
    int port;
    uint8_t bytes[2 * FRAME_SIZE];
    size_t len;
    bool is_break;
    bool from_opener;
    esp_timer_handle_t timer;
} delivery_t;

static void deliver_cb(void *arg) {
    delivery_t *d = arg;
    if (d->is_break) {
        fake_uart_post(d->port, UART_BREAK, 0);
    } else {
        if (d->from_opener) {
            s_doors[d->port].last_sent_ms = esp_timer_get_time() / 1000;
        }
        fake_uart_rx(d->port, d->bytes, d->len);
        fake_uart_post(d->port, UART_DATA, d->len);
    }
    esp_timer_delete(d->timer);
    (free)(d);
}

static void deliver(int port, const uint8_t *bytes, size_t len, bool is_break, bool from_opener, uint32_t delay_ms) {
    delivery_t *d = calloc(1, sizeof(*d));
    d->port = port;
    d->len = len;
    d->is_break = is_break;
    d->from_opener = from_opener;
    if (bytes) {
        memcpy(d->bytes, bytes, len);
    }
    esp_timer_create_args_t args = {.callback = deliver_cb, .arg = d};
    if (esp_timer_create(&args, &d->timer) != ESP_OK) {
        printf("out of timers\n");
        exit(2);
    }
    esp_timer_start_once(d->timer, (uint64_t)delay_ms * 1000);
}

static void build_frame(door_t *o, uint8_t out[FRAME_SIZE], gdo_command_t cmd, uint8_t nibble, uint8_t byte1,
                        uint8_t byte2) {
    uint32_t data = ((uint32_t)byte2 << 24) | ((uint32_t)byte1 << 16) | ((uint32_t)nibble << 8) | (cmd & 0xff);
    encode_wireline(o->sends_code++, ((uint64_t)(cmd & ~0xff) << 24) | o->id, data, out);
}

static void opener_says(int i, uint32_t delay_ms, gdo_command_t cmd, uint8_t nibble, uint8_t byte1, uint8_t byte2) {
    uint8_t frame[FRAME_SIZE];
    build_frame(&s_doors[i], frame, cmd, nibble, byte1, byte2);
    deliver(i, NULL, 0, true, true, delay_ms);
    deliver(i, frame, FRAME_SIZE, false, true, delay_ms + 20);
}

static void opener_status(int i, uint32_t delay_ms) {
    door_t *o = &s_doors[i];
    opener_says(i, delay_ms, GDO_CMD_STATUS, o->door, o->status_byte1, o->light ? 0x02 : 0);
}

static void travel_done_cb(void *arg) {
    int i = (int)(intptr_t)arg;
    door_t *o = &s_doors[i];
    if (o->door == GDO_DOOR_STATE_OPENING || o->door == GDO_DOOR_STATE_CLOSING) {
        o->door = o->door == GDO_DOOR_STATE_OPENING ? GDO_DOOR_STATE_OPEN : GDO_DOOR_STATE_CLOSED;
        opener_status(i, 1);
    }
}

static esp_timer_handle_t s_travel[DOORS];

static void opener_moves(int i, gdo_door_state_t state) {
    s_doors[i].door = state;
    esp_timer_stop(s_travel[i]);
    if (state != GDO_DOOR_STATE_STOPPED) {
        esp_timer_start_once(s_travel[i], (uint64_t)s_doors[i].travel_ms * 1000);
    }
    opener_status(i, 200);
}

static void opener_hears(int i, const uint8_t *bytes) {
    door_t *o = &s_doors[i];
    uint32_t code = 0, data = 0;
    uint64_t fixed = 0;
    CHECK_EQ(decode_wireline(bytes, &code, &fixed, &data), 0);
    if (code < o->newest_code) {
        o->old_codes++;
        return;
    }
    o->newest_code = code;
    uint32_t cmd = ((fixed >> 24) & 0xf00) | (data & 0xff);
    uint8_t nibble = (data >> 8) & 0xf, byte1 = (data >> 16) & 0xff;

    switch (cmd) {
    case GDO_CMD_GET_STATUS:
        o->status_requests++;
        opener_status(i, 80);
        break;
    case GDO_CMD_GET_OPENINGS:
        o->openings_requests++;
        opener_says(i, 80, GDO_CMD_OPENINGS, 0, o->openings >> 8, o->openings & 0xff);
        break;
    case GDO_CMD_GET_PAIRED_DEVICES:
        opener_says(i, 80, GDO_CMD_PAIRED_DEVICES, nibble, 0, 10 * i + nibble);
        break;
    case GDO_CMD_LIGHT:
        o->light_commands++;
        o->light = nibble == GDO_LIGHT_ACTION_TOGGLE ? !o->light : nibble;
        break;
    case GDO_CMD_DOOR_ACTION:
        if (byte1) { // acts on the press
            o->door_commands++;
            if (nibble == GDO_DOOR_ACTION_OPEN && o->door != GDO_DOOR_STATE_OPEN) {
                opener_moves(i, GDO_DOOR_STATE_OPENING);
            } else if (nibble == GDO_DOOR_ACTION_CLOSE && o->door != GDO_DOOR_STATE_CLOSED) {
                opener_moves(i, GDO_DOOR_STATE_CLOSING);
            } else if (nibble == GDO_DOOR_ACTION_STOP &&
                       !(o->ignores_stop_while_closing && o->door == GDO_DOOR_STATE_CLOSING)) {
                opener_moves(i, GDO_DOOR_STATE_STOPPED);
            }
        }
        break;
    default:
        break;
    }
}

static void on_write(uart_port_t port, const uint8_t *bytes, size_t len, uint32_t done_ms) {
    uint32_t now = esp_timer_get_time() / 1000;
    door_t *o = &s_doors[port];
    // Our own bytes come back whether or not an opener is there.
    deliver(port, bytes, len, len == 1, false, done_ms - now);
    if (len != FRAME_SIZE) {
        uint32_t last = o->last_sent_ms > o->last_heard_ms ? o->last_sent_ms : o->last_heard_ms;
        if (last && now - last < o->smallest_gap_ms) {
            o->smallest_gap_ms = now - last;
        }
        return;
    }
    o->last_heard_ms = done_ms;
    if (!o->dead) {
        opener_hears(port, bytes);
    }
}

/* ---------------------------------------------------------------- the host */

static void host_cb(const gdo_status_t *status, gdo_cb_event_t event, void *arg) {
    door_t *d = arg;
    if (event != GDO_CB_EVENT_SYNCED) {
        return;
    }
    d->synced_events++;
    if (!status->synced) {
        d->failed_syncs++;
        if (!d->no_retry) { // like esphome-gdo: skip ahead and try again from the callback
            CHECK_EQ((gdo_set_rolling_code)(d->gdo, status->rolling_code + 100), ESP_OK);
            CHECK_EQ((gdo_sync)(d->gdo), ESP_OK);
        }
    }
}

static void start_door(int i) {
    gdo_config_t config = {
        .uart_num = i,
        .obst_from_status = true,
        .uart_tx_pin = k_tx_pins[i],
        .uart_rx_pin = k_rx_pins[i],
        .obst_in_pin = -1,
        .invert_rx = true,
    };
    CHECK_EQ((gdo_init)(&config, &s_doors[i].gdo), ESP_OK);
    CHECK_EQ((gdo_set_protocol)(s_doors[i].gdo, GDO_PROTOCOL_SEC_PLUS_V2), ESP_OK);
    CHECK_EQ((gdo_start)(s_doors[i].gdo, host_cb, &s_doors[i]), ESP_OK);
}

static void setup_openers(void) {
    fake_reset();
    fake_set_time_ms(t0());
    fake_tasks_enable();
    fake_on_uart_write = on_write;
    for (int i = 0; i < DOORS; i++) {
        s_doors[i] = (door_t){
            .id = 0x00ABCDEF10ULL + i,
            .door = i == 1 ? GDO_DOOR_STATE_OPEN : GDO_DOOR_STATE_CLOSED,
            .openings = 100 * (i + 1),
            .travel_ms = 10000 + 1000 * i,
            .status_byte1 = 0x40,
            .sends_code = 0x1000 * (i + 1),
            .smallest_gap_ms = UINT32_MAX,
        };
        esp_timer_create_args_t args = {.callback = travel_done_cb, .arg = (void *)(intptr_t)i};
        CHECK_EQ(esp_timer_create(&args, &s_travel[i]), ESP_OK);
    }
}

static void after(uint32_t ms) {
    fake_tasks_run_until(t0() + ms);
}

static void start_all(void) {
    setup_openers();
    for (int i = 0; i < DOORS; i++) {
        start_door(i);
    }
    after(15000);
}

static gdo_status_t status_of(int i) {
    gdo_status_t status;
    CHECK_EQ((gdo_get_status)(s_doors[i].gdo, &status), ESP_OK);
    return status;
}

/* ---------------------------------------------------------------- tests */

static void test_each_door_syncs_with_its_own_opener(void) {
    start_all();
    for (int i = 0; i < DOORS; i++) {
        gdo_status_t s = status_of(i);
        CHECK(s.synced);
        CHECK_EQ(s.door, i == 1 ? GDO_DOOR_STATE_OPEN : GDO_DOOR_STATE_CLOSED);
        CHECK_EQ(s.openings, 100 * (i + 1));
        CHECK_EQ(s.paired_devices.total_all, 10 * i + GDO_PAIRED_DEVICE_TYPE_ALL);
        CHECK_EQ(s.paired_devices.total_keypads, 10 * i + GDO_PAIRED_DEVICE_TYPE_KEYPAD);
        CHECK_EQ(s_doors[i].synced_events, 1);
        CHECK_EQ(s_doors[i].door_commands, 0); // starting up moves no door
        CHECK_EQ(s_doors[i].light_commands, 0);
    }
}

static void test_commands_reach_only_their_own_opener(void) {
    start_all();
    CHECK_EQ((gdo_door_open)(s_doors[0].gdo), ESP_OK);
    CHECK_EQ((gdo_door_close)(s_doors[1].gdo), ESP_OK);
    CHECK_EQ((gdo_light_on)(s_doors[2].gdo), ESP_OK);
    after(20000);

    CHECK_EQ(status_of(0).door, GDO_DOOR_STATE_OPENING);
    CHECK_EQ(status_of(1).door, GDO_DOOR_STATE_CLOSING);
    CHECK_EQ(status_of(2).door, GDO_DOOR_STATE_CLOSED);
    CHECK_EQ(status_of(0).light, GDO_LIGHT_STATE_OFF);
    CHECK_EQ(status_of(2).light, GDO_LIGHT_STATE_ON);
    CHECK_EQ(status_of(2).door_position, 10000);
    CHECK(status_of(0).door_position > 1000 && status_of(0).door_position < 9000);
    CHECK_EQ(status_of(0).motor, GDO_MOTOR_STATE_ON);
    CHECK_EQ(status_of(2).motor, GDO_MOTOR_STATE_OFF);

    CHECK_EQ((gdo_door_stop)(s_doors[0].gdo), ESP_OK);
    after(40000);
    CHECK_EQ(status_of(0).door, GDO_DOOR_STATE_STOPPED);
    CHECK_EQ(status_of(1).door, GDO_DOOR_STATE_CLOSED);
    CHECK_EQ(s_doors[0].door_commands, 2);
    CHECK_EQ(s_doors[1].door_commands, 1);
    CHECK_EQ(s_doors[2].door_commands, 0);
    CHECK_EQ(s_doors[2].light_commands, 1);

    // Partly open, before any travel time was measured: not reported as closed, and it can close.
    CHECK(status_of(0).door_position > 100 && status_of(0).door_position < 9900);
    CHECK_EQ((gdo_door_close)(s_doors[0].gdo), ESP_OK);
    after(60000);
    CHECK_EQ(status_of(0).door, GDO_DOOR_STATE_CLOSED);
}

static void test_bus_stays_quiet_before_each_send(void) {
    start_all();
    for (int i = 0; i < DOORS; i++) {
        CHECK_EQ((gdo_light_toggle)(s_doors[i].gdo), ESP_OK);
        CHECK_EQ((gdo_light_toggle)(s_doors[i].gdo), ESP_OK);
    }
    after(20000);
    for (int i = 0; i < DOORS; i++) {
        CHECK_EQ(s_doors[i].light_commands, 2);
        CHECK(s_doors[i].smallest_gap_ms >= V2_MIN_GAP_MS);
    }
}

/* A packet that arrives while we are still sending must not be thrown away with our echo. */
static void test_packet_right_behind_our_own_is_kept(void) {
    start_all();
    uint32_t sent = s_doors[0].last_heard_ms;
    CHECK_EQ((gdo_light_toggle)(s_doors[0].gdo), ESP_OK);
    uint32_t now = 15000;
    while (s_doors[0].last_heard_ms == sent) { // written, still going out
        after(++now);
    }
    // Just before the end, so that it is in the buffer when transmit_packet() goes on.
    uint32_t left = s_doors[0].last_heard_ms - (t0() + now) - 1;
    uint8_t frame[FRAME_SIZE];
    build_frame(&s_doors[0], frame, GDO_CMD_BATTERY_STATUS, 0, GDO_BATT_STATE_FULL, 0);
    deliver(0, frame, FRAME_SIZE, false, true, left);
    after(now + left + 5);
    CHECK_EQ(status_of(0).battery, GDO_BATT_STATE_FULL);
}

static void test_silent_opener_resyncs_alone_and_recovers(void) {
    start_all();
    s_doors[1].dead = true;
    after(7 * MINUTE);
    CHECK(status_of(0).synced);
    CHECK(!status_of(1).synced);
    CHECK(status_of(2).synced);
    CHECK_EQ(s_doors[0].synced_events, 1);
    CHECK_EQ(s_doors[2].synced_events, 1);
    CHECK(s_doors[1].failed_syncs > 1); // each retry came from the callback

    s_doors[1].dead = false;
    s_doors[1].door = GDO_DOOR_STATE_CLOSED; // someone moved it meanwhile
    after(8 * MINUTE);
    CHECK(status_of(1).synced);
    CHECK_EQ(status_of(1).door, GDO_DOOR_STATE_CLOSED);
    for (int i = 0; i < DOORS; i++) {
        CHECK_EQ(s_doors[i].door_commands, 0);
    }
}

/* An opener that has seen a higher rolling code ignores us until the retries have passed it. */
static void test_sync_recovers_from_a_stale_rolling_code(void) {
    setup_openers();
    s_doors[2].newest_code = 250;
    for (int i = 0; i < DOORS; i++) {
        start_door(i);
    }
    after(60000);
    CHECK(s_doors[2].old_codes > 0);
    CHECK(s_doors[2].failed_syncs > 0);
    CHECK_EQ(s_doors[0].failed_syncs, 0);
    for (int i = 0; i < DOORS; i++) {
        CHECK(status_of(i).synced);
    }
}

/* ESPHome's 5 minute poll and the driver's own heartbeat must not both ask. */
static void test_host_poll_and_heartbeat_share_one_request(void) {
    start_all();
    int before[DOORS];
    for (int i = 0; i < DOORS; i++) {
        before[i] = s_doors[i].status_requests;
        s_doors[i].last_poll_ms = 15000 - 100000 * i; // spread, as esphome-gdo does
    }
    const uint32_t hour = 60 * MINUTE;
    for (uint32_t t = 15000; t <= 15000 + hour; t += 5007) { // the hub looks about every 5 s, so its polls drift
        after(t);
        for (int i = 0; i < DOORS; i++) {
            if (t - s_doors[i].last_poll_ms >= 5 * MINUTE && (gdo_poll_status)(s_doors[i].gdo) == ESP_OK) {
                s_doors[i].last_poll_ms = t;
            }
        }
    }
    for (int i = 0; i < DOORS; i++) {
        int asked = s_doors[i].status_requests - before[i];
        CHECK(asked >= 11 && asked <= 13);
        gdo_bus_stats_t stats;
        CHECK_EQ((gdo_get_bus_stats)(s_doors[i].gdo, &stats), ESP_OK);
        CHECK_EQ(stats.missed, 0);
        CHECK_EQ(stats.polls_unanswered, 0);
        CHECK_EQ(stats.garbled, 0);
        CHECK_EQ(stats.echo_lost, 0);
        CHECK_EQ(s_doors[i].synced_events, 1);
    }
}

static void test_heartbeat_finds_a_missed_change(void) {
    start_all();
    s_doors[2].light = true; // and says nothing
    after(6 * MINUTE);
    CHECK_EQ(status_of(2).light, GDO_LIGHT_STATE_ON);
    gdo_bus_stats_t stats;
    CHECK_EQ((gdo_get_bus_stats)(s_doors[2].gdo, &stats), ESP_OK);
    CHECK_EQ(stats.missed, 1);
}

static void test_damaged_data_asks_only_that_opener(void) {
    start_all();
    after(30000);
    int before[DOORS];
    for (int i = 0; i < DOORS; i++) {
        before[i] = s_doors[i].status_requests;
    }
    static const uint8_t junk[] = {0xde, 0xad, 0xbe, 0xef, 0x13};
    deliver(1, junk, sizeof(junk), false, false, 1);
    after(32000);
    CHECK_EQ(s_doors[0].status_requests, before[0]);
    CHECK_EQ(s_doors[1].status_requests, before[1] + 1);
    CHECK_EQ(s_doors[2].status_requests, before[2]);
}

/* Some of our own packets come back unreadable. Asking for a status because of that would send
 * another packet, and so on. */
static void test_unreadable_echo_does_not_cause_more_sends(void) {
    start_all();
    after(30000);
    int before = s_doors[0].status_requests;
    s_doors[0].gdo->last_v2_tx_time = t0() + 30000;
    s_doors[0].gdo->echo_due_time = (t0() + 30000) | 1;
    static const uint8_t broken[] = {0x55, 0x01, 0x80, 0xc0, 0xff, 0x13, 0x37};
    deliver(0, broken, sizeof(broken), false, false, 5);
    deliver(0, broken, sizeof(broken), false, false, 15);
    after(40000);
    CHECK_EQ(s_doors[0].status_requests, before);
}

/* One opener says in OBST_1 which edge it is, the others just toggle. */
static void test_obstruction_is_per_door(void) {
    start_all();
    after(30000);
    opener_says(0, 1, GDO_CMD_OBST_1, 0, 0, 0x08); // flags: blocked
    opener_says(1, 1, GDO_CMD_OBST_1, 0, 0, 0);    // no flags: toggles
    s_doors[0].status_byte1 = s_doors[1].status_byte1 = 0x00;
    after(34000);
    opener_says(0, 1, GDO_CMD_OBST_1, 0, 0, 0x09); // repeated while blocked: still blocked
    after(34100);
    CHECK_EQ(status_of(0).obstruction, GDO_OBSTRUCTION_STATE_OBSTRUCTED);
    CHECK_EQ(status_of(1).obstruction, GDO_OBSTRUCTION_STATE_OBSTRUCTED);
    CHECK_EQ(status_of(2).obstruction, GDO_OBSTRUCTION_STATE_CLEAR);

    after(50000); // several verify polls later it still is
    CHECK_EQ(status_of(0).obstruction, GDO_OBSTRUCTION_STATE_OBSTRUCTED);
    opener_says(0, 1, GDO_CMD_OBST_1, 0, 0, 0);
    opener_status(0, 1000); // its bit still lags, and must not bring the obstruction back
    after(52000);
    CHECK_EQ(status_of(0).obstruction, GDO_OBSTRUCTION_STATE_CLEAR);
    CHECK_EQ(status_of(1).obstruction, GDO_OBSTRUCTION_STATE_OBSTRUCTED);

    s_doors[1].status_byte1 = 0x40; // its clear edge got lost; a verify poll finds out
    after(60000);
    CHECK_EQ(status_of(1).obstruction, GDO_OBSTRUCTION_STATE_CLEAR);
}

static void test_battery_power_is_not_an_obstruction(void) {
    start_all();
    s_doors[0].status_byte1 = 0x10; // on battery, the beam bit always reads blocked
    opener_status(0, 1);
    after(16000);
    CHECK_EQ(status_of(0).obstruction, GDO_OBSTRUCTION_STATE_CLEAR);
}

static void test_ignored_stop_reverses_only_that_door(void) {
    setup_openers();
    s_doors[1].ignores_stop_while_closing = true;
    for (int i = 0; i < DOORS; i++) {
        start_door(i);
        CHECK_EQ((gdo_set_open_duration)(s_doors[i].gdo, s_doors[i].travel_ms), ESP_OK);
        CHECK_EQ((gdo_set_close_duration)(s_doors[i].gdo, s_doors[i].travel_ms), ESP_OK);
    }
    s_doors[2].door = GDO_DOOR_STATE_OPEN;
    after(15000);
    CHECK_EQ((gdo_door_move_to_target)(s_doors[1].gdo, 4000), ESP_OK);
    CHECK_EQ((gdo_door_move_to_target)(s_doors[2].gdo, 4000), ESP_OK);
    after(40000);
    CHECK_EQ(s_doors[1].door, GDO_DOOR_STATE_STOPPED);
    CHECK_EQ(s_doors[1].door_commands, 4); // close, stop, open, stop
    CHECK_EQ(s_doors[2].door, GDO_DOOR_STATE_STOPPED);
    CHECK_EQ(s_doors[2].door_commands, 2); // close, stop
    CHECK_EQ(s_doors[0].door_commands, 0);
}

/* esphome-gdo calls gdo_deinit() before every restart and update. */
static void test_deinit_leaves_lines_idle_and_other_doors_running(void) {
    setup_openers();
    int changes[DOORS];
    for (int i = 0; i < DOORS; i++) {
        start_door(i);
        CHECK_EQ(fake_gpio[k_tx_pins[i]].pad, 1); // released, the optocoupler is off
        changes[i] = fake_gpio[k_tx_pins[i]].pad_changes;
    }
    after(15000);

    // Leave something pending of every kind: a scheduled STOP, the openings refresh, a command.
    gdo_handle_t gone = s_doors[1].gdo;
    CHECK_EQ((gdo_set_open_duration)(gone, 11000), ESP_OK);
    CHECK_EQ((gdo_set_close_duration)(gone, 11000), ESP_OK);
    CHECK_EQ((gdo_door_move_to_target)(gone, 5000), ESP_OK);
    after(15600);
    CHECK_EQ((gdo_light_toggle)(gone), ESP_OK);
    CHECK(gone->scheduled != NULL);
    CHECK_EQ((gdo_deinit)(gone), ESP_OK); // the sanitizer catches any timer that outlives it
    int commands = s_doors[1].door_commands + s_doors[1].light_commands;

    CHECK_EQ((gdo_door_open)(s_doors[0].gdo), ESP_OK);
    after(40000);
    CHECK_EQ(status_of(0).door, GDO_DOOR_STATE_OPEN);
    CHECK(status_of(2).synced);
    CHECK_EQ(s_doors[1].door_commands + s_doors[1].light_commands, commands);

    CHECK_EQ((gdo_deinit)(s_doors[0].gdo), ESP_OK);
    CHECK_EQ((gdo_deinit)(s_doors[2].gdo), ESP_OK);
    for (int i = 0; i < DOORS; i++) {
        const fake_gpio_t *tx = &fake_gpio[k_tx_pins[i]];
        CHECK_EQ(tx->pad, 1);
        CHECK_EQ(tx->pad_changes, changes[i]);
        CHECK_EQ(tx->pull, GPIO_PULLUP_ONLY);
    }
}

RUN_TESTS(
    TEST(test_each_door_syncs_with_its_own_opener),
    TEST(test_commands_reach_only_their_own_opener),
    TEST(test_bus_stays_quiet_before_each_send),
    TEST(test_packet_right_behind_our_own_is_kept),
    TEST(test_silent_opener_resyncs_alone_and_recovers),
    TEST(test_sync_recovers_from_a_stale_rolling_code),
    TEST(test_host_poll_and_heartbeat_share_one_request),
    TEST(test_heartbeat_finds_a_missed_change),
    TEST(test_damaged_data_asks_only_that_opener),
    TEST(test_unreadable_echo_does_not_cause_more_sends),
    TEST(test_obstruction_is_per_door),
    TEST(test_battery_power_is_not_an_obstruction),
    TEST(test_ignored_stop_reverses_only_that_door),
    TEST(test_deinit_leaves_lines_idle_and_other_doors_running)
)
