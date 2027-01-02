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

#include "idf_fake.h"

#include <pthread.h>
#include <setjmp.h>
#include <string.h>

bool fake_log_enabled;
int fake_uart_flush_count;
void (*fake_on_uart_write)(uart_port_t num, const uint8_t *bytes, size_t len, uint32_t done_ms);
void (*fake_on_queue_send)(QueueHandle_t q, const void *item);
fake_idle_t (*fake_on_idle)(uint32_t until_ms);

static uint32_t s_time_ms;
static jmp_buf s_idle_jmp;
static bool s_running;

#define FAKE_RX_CAP 4096
typedef struct {
    uint8_t rx[FAKE_RX_CAP];
    size_t rx_head, rx_len;
    bool installed;
    QueueHandle_t queue;
    bool has_tx_pin;
    int tx_pin;
    bool tx_inverted;
    uint32_t baud;
    uint32_t tx_done_ms;
} fake_uart_t;
static fake_uart_t s_uart[UART_NUM_MAX];

static bool in_task(void);
static void block_task(QueueHandle_t q, bool notify, uint32_t until);

const char *esp_err_to_name(esp_err_t err) {
    switch (err) {
    case ESP_OK: return "ESP_OK";
    case ESP_FAIL: return "ESP_FAIL";
    case ESP_ERR_NO_MEM: return "ESP_ERR_NO_MEM";
    case ESP_ERR_INVALID_ARG: return "ESP_ERR_INVALID_ARG";
    case ESP_ERR_INVALID_STATE: return "ESP_ERR_INVALID_STATE";
    case ESP_ERR_TIMEOUT: return "ESP_ERR_TIMEOUT";
    default: return "ESP_ERR_?";
    }
}

/* ---- queues ---- */
struct fake_queue {
    uint32_t length, item_size, head, count;
    uint8_t *items;
};

QueueHandle_t xQueueCreate(uint32_t length, uint32_t item_size) {
    QueueHandle_t q = calloc(1, sizeof(*q));
    q->length = length;
    q->item_size = item_size;
    q->items = calloc(length, item_size);
    return q;
}

void vQueueDelete(QueueHandle_t q) {
    if (q) {
        free(q->items);
        free(q);
    }
}

BaseType_t xQueueSendToBack(QueueHandle_t q, const void *item, TickType_t ticks) {
    (void)ticks;
    if (q->count == q->length) {
        return pdFALSE;
    }
    memcpy(q->items + ((q->head + q->count) % q->length) * q->item_size, item, q->item_size);
    q->count++;
    if (fake_on_queue_send) {
        fake_on_queue_send(q, item);
    }
    return pdTRUE;
}

BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t ticks) {
    return xQueueSendToBack(q, item, ticks);
}

BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t ticks) {
    uint32_t until = ticks == portMAX_DELAY ? UINT32_MAX : s_time_ms + ticks;
    while (q->count == 0) {
        if (ticks && in_task()) {
            block_task(q, false, until);
            if (q->count == 0 && s_time_ms >= until) {
                return pdFALSE;
            }
            continue;
        }
        if (ticks == 0 || !s_running) {
            return pdFALSE;
        }
        fake_idle_t idle = fake_on_idle ? fake_on_idle(until) : FAKE_IDLE_DONE;
        if (idle == FAKE_IDLE_DONE) {
            longjmp(s_idle_jmp, 1);
        }
        if (idle == FAKE_IDLE_NOT_YET) {
            fake_advance_to(until);
        }
        // Like FreeRTOS, only report a timeout once the full wait has elapsed.
        if (q->count == 0 && s_time_ms >= until) {
            return pdFALSE;
        }
    }
    memcpy(item, q->items + q->head * q->item_size, q->item_size);
    q->head = (q->head + 1) % q->length;
    q->count--;
    return pdTRUE;
}

BaseType_t xQueueReset(QueueHandle_t q) {
    q->head = q->count = 0;
    return pdPASS;
}

uint32_t uxQueueMessagesWaiting(QueueHandle_t q) { return q->count; }

void fake_run_until_idle(void (*fn)(void *), void *arg) {
    if (setjmp(s_idle_jmp) == 0) {
        s_running = true;
        fn(arg);
    }
    s_running = false;
}

/* ---- tasks: only started after fake_tasks_enable() ---- */
#define FAKE_MAX_TASKS 64
typedef struct {
    pthread_t thread;
    void (*fn)(void *);
    void *arg;
    bool dead;
    bool wants_notify, notified;
    QueueHandle_t queue;
    uint32_t until;
} fake_task_t;

// One thread per task, but only the one whose turn it is runs. NULL is the test itself.
static bool s_tasks_enabled;
static fake_task_t *s_tasks[FAKE_MAX_TASKS];
static int s_task_count;
static fake_task_t *s_turn;
static pthread_mutex_t s_turn_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t s_turn_changed = PTHREAD_COND_INITIALIZER;
static _Thread_local fake_task_t *s_self;

static bool in_task(void) { return s_self != NULL; }

static void give_turn(fake_task_t *to) {
    pthread_mutex_lock(&s_turn_lock);
    s_turn = to;
    pthread_cond_broadcast(&s_turn_changed);
    while (s_turn != s_self) {
        pthread_cond_wait(&s_turn_changed, &s_turn_lock);
    }
    pthread_mutex_unlock(&s_turn_lock);
}

static void block_task(QueueHandle_t q, bool notify, uint32_t until) {
    s_self->queue = q;
    s_self->wants_notify = notify;
    s_self->until = until;
    give_turn(NULL);
}

static void *task_thread(void *arg) {
    s_self = arg;
    pthread_mutex_lock(&s_turn_lock);
    while (s_turn != s_self) {
        pthread_cond_wait(&s_turn_changed, &s_turn_lock);
    }
    pthread_mutex_unlock(&s_turn_lock);
    s_self->fn(s_self->arg);
    abort(); // like FreeRTOS, a task function must not return
}

void fake_tasks_enable(void) { s_tasks_enabled = true; }

void fake_tasks_run_until(uint32_t ms) {
    for (;;) {
        bool ran = false;
        uint32_t next = ms;
        for (int i = 0; i < s_task_count; i++) {
            fake_task_t *t = s_tasks[i];
            if (t->dead) {
                continue;
            }
            if (t->until <= s_time_ms || (t->queue && t->queue->count) || (t->wants_notify && t->notified)) {
                give_turn(t);
                ran = true;
            } else if (t->until < next) {
                next = t->until;
            }
        }
        if (ran || fake_fire_next_timer(next)) {
            continue;
        }
        s_time_ms = next;
        if (next == ms) {
            bool due = false;
            for (int i = 0; i < s_task_count; i++) {
                due |= !s_tasks[i]->dead && s_tasks[i]->until <= ms;
            }
            if (!due) {
                return;
            }
        }
    }
}

BaseType_t xTaskCreate(void (*fn)(void *), const char *name, uint32_t stack, void *arg,
                       uint32_t prio, TaskHandle_t *handle) {
    (void)name; (void)stack; (void)prio;
    TaskHandle_t created = (TaskHandle_t)1;
    if (s_tasks_enabled) {
        if (s_task_count == FAKE_MAX_TASKS) {
            return pdFALSE;
        }
        fake_task_t *t = calloc(1, sizeof(*t));
        t->fn = fn;
        t->arg = arg;
        s_tasks[s_task_count++] = t;
        pthread_create(&t->thread, NULL, task_thread, t);
        created = t;
    }
    if (handle) {
        *handle = created;
    }
    return pdPASS;
}

void vTaskDelete(TaskHandle_t task) {
    if (!s_tasks_enabled) {
        return;
    }
    fake_task_t *t = task ? task : s_self;
    t->dead = true;
    if (t == s_self) {
        give_turn(NULL); // never comes back
    }
}

void vTaskDelay(TickType_t ticks) {
    if (in_task()) {
        block_task(NULL, false, s_time_ms + ticks);
    } else {
        fake_advance_to(s_time_ms + ticks);
    }
}

BaseType_t xTaskNotifyGive(TaskHandle_t task) {
    if (s_tasks_enabled) {
        ((fake_task_t *)task)->notified = true;
    }
    return pdPASS;
}

TickType_t fake_last_notify_timeout;
uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t ticks) {
    (void)clear;
    fake_last_notify_timeout = ticks;
    if (!in_task()) {
        return 0;
    }
    if (!s_self->notified) {
        block_task(NULL, true, ticks == portMAX_DELAY ? UINT32_MAX : s_time_ms + ticks);
    }
    uint32_t taken = s_self->notified;
    s_self->notified = false;
    return taken;
}

/* ---- timers: fired only by fake_advance_to() ---- */
#define FAKE_MAX_TIMERS 128
struct fake_timer {
    void (*callback)(void *arg);
    void *arg;
    bool armed;
    uint32_t deadline_ms;
    uint32_t period_ms; // 0 = one-shot
};
// Deleted timers are disarmed but never freed, so a callback that deletes its own timer
// (gdolib's scheduled commands do) can't leave fake_advance_to() holding a dangling pointer.
// Their slots are reused by later creates.
static struct fake_timer *s_timers[FAKE_MAX_TIMERS];
static int s_timer_count;

int64_t esp_timer_get_time(void) { return (int64_t)s_time_ms * 1000; }

esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *out) {
    struct fake_timer *t = NULL;
    for (int i = 0; i < s_timer_count && !t; i++) {
        if (!s_timers[i]->callback) {
            t = s_timers[i];
        }
    }
    if (!t) {
        if (s_timer_count == FAKE_MAX_TIMERS) {
            return ESP_ERR_NO_MEM;
        }
        t = calloc(1, sizeof(*t));
        s_timers[s_timer_count++] = t;
    }
    memset(t, 0, sizeof(*t));
    t->callback = args->callback;
    t->arg = args->arg;
    *out = t;
    return ESP_OK;
}

// Like ESP-IDF, a NULL handle is rejected rather than dereferenced.
static esp_err_t timer_start(esp_timer_handle_t t, uint64_t us, bool periodic) {
    if (!t) {
        return ESP_ERR_INVALID_ARG;
    }
    if (t->armed) {
        return ESP_ERR_INVALID_STATE;
    }
    t->armed = true;
    t->deadline_ms = s_time_ms + (uint32_t)(us / 1000);
    t->period_ms = periodic ? (uint32_t)(us / 1000) : 0;
    return ESP_OK;
}

esp_err_t esp_timer_start_once(esp_timer_handle_t t, uint64_t us) { return timer_start(t, us, false); }
esp_err_t esp_timer_start_periodic(esp_timer_handle_t t, uint64_t us) { return timer_start(t, us, true); }

esp_err_t esp_timer_stop(esp_timer_handle_t t) {
    if (!t) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!t->armed) {
        return ESP_ERR_INVALID_STATE;
    }
    t->armed = false;
    return ESP_OK;
}

esp_err_t esp_timer_delete(esp_timer_handle_t t) {
    if (!t) {
        return ESP_ERR_INVALID_ARG;
    }
    t->armed = false;
    t->callback = NULL;
    return ESP_OK;
}

bool fake_fire_next_timer(uint32_t until_ms) {
    struct fake_timer *next = NULL;
    for (int i = 0; i < s_timer_count; i++) {
        struct fake_timer *t = s_timers[i];
        if (t->armed && t->deadline_ms <= until_ms && (!next || t->deadline_ms < next->deadline_ms)) {
            next = t;
        }
    }
    if (!next) {
        return false;
    }
    if (next->deadline_ms > s_time_ms) {
        s_time_ms = next->deadline_ms;
    }
    if (next->period_ms) {
        next->deadline_ms += next->period_ms;
    } else {
        next->armed = false;
    }
    next->callback(next->arg);
    return true;
}

void fake_advance_to(uint32_t ms) {
    while (fake_fire_next_timer(ms)) {
    }
    if (ms > s_time_ms) {
        s_time_ms = ms;
    }
}

bool fake_timer_armed(esp_timer_handle_t t) { return t && t->armed; }

/* ---- gpio ---- */
esp_err_t gpio_config(const gpio_config_t *cfg) { (void)cfg; return ESP_OK; }
fake_gpio_t fake_gpio[GPIO_NUM_MAX];

bool fake_uart_delete_keeps_pins;

static bool tx_idle_level(gpio_num_t pin) {
    for (int i = 0; i < UART_NUM_MAX; i++) {
        if (s_uart[i].has_tx_pin && s_uart[i].tx_pin == pin) {
            return !s_uart[i].tx_inverted;
        }
    }
    return true;
}

/* Recompute what the pad is at after a change to it; an idle UART drives its idle level. */
static void update_pad(gpio_num_t pin) {
    fake_gpio_t *g = &fake_gpio[pin];
    int pad = -1;
    if (g->mode & GPIO_MODE_OUTPUT) {
        pad = g->uart_tx ? tx_idle_level(pin) : g->level;
    } else if (g->pull == GPIO_PULLUP_ONLY) {
        pad = 1;
    } else if (g->pull == GPIO_PULLDOWN_ONLY) {
        pad = 0;
    }
    if (pad != g->pad) {
        g->pad = pad;
        g->pad_changes++;
    }
}

esp_err_t gpio_reset_pin(gpio_num_t pin) {
    fake_gpio[pin].mode = GPIO_MODE_DISABLE;
    fake_gpio[pin].pull = GPIO_PULLUP_ONLY;
    update_pad(pin);
    return ESP_OK;
}
int fake_gpio_level;
int gpio_get_level(gpio_num_t pin) { return fake_gpio[pin].input_set ? fake_gpio[pin].input : fake_gpio_level; }
esp_err_t gpio_set_level(gpio_num_t pin, uint32_t level) {
    fake_gpio[pin].level = (int)level;
    update_pad(pin);
    return ESP_OK;
}
esp_err_t gpio_set_direction(gpio_num_t pin, gpio_mode_t mode) {
    fake_gpio[pin].mode = mode;
    if (mode & GPIO_MODE_OUTPUT) {
        fake_gpio[pin].uart_tx = false;
    }
    update_pad(pin);
    return ESP_OK;
}
esp_err_t gpio_set_pull_mode(gpio_num_t pin, gpio_pull_mode_t pull) {
    fake_gpio[pin].pull = pull;
    update_pad(pin);
    return ESP_OK;
}
esp_err_t gpio_install_isr_service(int flags) { (void)flags; return ESP_OK; }
esp_err_t gpio_isr_handler_add(gpio_num_t pin, void (*isr)(void *), void *arg) {
    (void)pin; (void)isr; (void)arg;
    return ESP_OK;
}
esp_err_t gpio_isr_handler_remove(gpio_num_t pin) { (void)pin; return ESP_OK; }

/* ---- uart ---- */
esp_err_t uart_param_config(uart_port_t num, const uart_config_t *cfg) {
    s_uart[num].baud = cfg->baud_rate;
    return ESP_OK;
}
esp_err_t uart_set_pin(uart_port_t num, int tx, int rx, int rts, int cts) {
    (void)rx; (void)rts; (void)cts;
    if (tx >= 0) {
        s_uart[num].has_tx_pin = true;
        s_uart[num].tx_pin = tx;
        fake_gpio[tx].mode = GPIO_MODE_OUTPUT;
        fake_gpio[tx].uart_tx = true;
        update_pad(tx);
    }
    return ESP_OK;
}
esp_err_t uart_set_line_inverse(uart_port_t num, uint32_t mask) {
    s_uart[num].tx_inverted = mask & UART_SIGNAL_TXD_INV;
    if (s_uart[num].has_tx_pin) {
        update_pad(s_uart[num].tx_pin);
    }
    return ESP_OK;
}
esp_err_t uart_driver_install(uart_port_t num, int rx_size, int tx_size, int queue_size,
                              QueueHandle_t *queue, int flags) {
    (void)rx_size; (void)tx_size; (void)flags;
    s_uart[num].installed = true;
    s_uart[num].queue = xQueueCreate(queue_size, sizeof(uart_event_t));
    if (queue) {
        *queue = s_uart[num].queue;
    }
    return ESP_OK;
}
esp_err_t uart_driver_delete(uart_port_t num) {
    fake_uart_t *u = &s_uart[num];
    if (!u->installed) {
        return ESP_OK;
    }
    bool had_pin = u->has_tx_pin;
    if (had_pin && !fake_uart_delete_keeps_pins) {
        fake_gpio[u->tx_pin].mode = (gpio_mode_t)(fake_gpio[u->tx_pin].mode & ~GPIO_MODE_OUTPUT);
        update_pad(u->tx_pin);
        u->has_tx_pin = false;
    }
    u->tx_inverted = false; // the peripheral is reset
    if (had_pin) {
        update_pad(u->tx_pin);
    }
    vQueueDelete(u->queue); // the driver owns its event queue
    u->queue = NULL;
    u->installed = false;
    return ESP_OK;
}
esp_err_t uart_set_baudrate(uart_port_t num, uint32_t baud) { s_uart[num].baud = baud; return ESP_OK; }
esp_err_t uart_set_parity(uart_port_t num, uart_parity_t parity) { (void)num; (void)parity; return ESP_OK; }
esp_err_t uart_wait_tx_done(uart_port_t num, TickType_t ticks) {
    (void)ticks;
    if (in_task() && s_uart[num].tx_done_ms > s_time_ms) {
        block_task(NULL, false, s_uart[num].tx_done_ms);
    }
    return ESP_OK;
}
fake_tx_t fake_tx_log[FAKE_TX_LOG_MAX];
int fake_tx_count;

int uart_write_bytes(uart_port_t num, const void *buf, size_t len) {
    if (fake_tx_count < FAKE_TX_LOG_MAX && len <= sizeof(fake_tx_log[0].bytes)) {
        fake_tx_t *tx = &fake_tx_log[fake_tx_count++];
        memcpy(tx->bytes, buf, len);
        tx->len = len;
        tx->at_ms = s_time_ms;
        tx->num = num;
    }
    uint32_t baud = s_uart[num].baud ? s_uart[num].baud : 9600;
    s_uart[num].tx_done_ms = s_time_ms + (uint32_t)((len * 10 * 1000 + baud - 1) / baud);
    if (fake_on_uart_write) {
        fake_on_uart_write(num, buf, len, s_uart[num].tx_done_ms);
    }
    return (int)len;
}

int uart_read_bytes(uart_port_t num, void *buf, uint32_t len, TickType_t ticks) {
    (void)ticks;
    fake_uart_t *u = &s_uart[num];
    size_t n = len < u->rx_len ? len : u->rx_len;
    for (size_t i = 0; i < n; i++) {
        ((uint8_t *)buf)[i] = u->rx[(u->rx_head + i) % FAKE_RX_CAP];
    }
    u->rx_head = (u->rx_head + n) % FAKE_RX_CAP;
    u->rx_len -= n;
    return (int)n;
}

esp_err_t uart_flush_input(uart_port_t num) {
    s_uart[num].rx_head = s_uart[num].rx_len = 0;
    fake_uart_flush_count++;
    return ESP_OK;
}

esp_err_t uart_flush(uart_port_t num) { return uart_flush_input(num); }

/* ---- test controls ---- */
void fake_reset(void) {
    memset(s_uart, 0, sizeof(s_uart));
    fake_uart_flush_count = 0;
    fake_tx_count = 0;
    fake_last_notify_timeout = 0;
    fake_on_queue_send = NULL;
    fake_on_uart_write = NULL;
    fake_on_idle = NULL;
    for (int i = 0; i < GPIO_NUM_MAX; i++) {
        fake_gpio[i] = (fake_gpio_t){.level = -1, .pull = GPIO_FLOATING, .pad = -1};
    }
    fake_uart_delete_keeps_pins = false;
}

void fake_set_time_ms(uint32_t ms) { s_time_ms = ms; }

void fake_uart_rx(uart_port_t num, const uint8_t *bytes, size_t len) {
    fake_uart_t *u = &s_uart[num];
    for (size_t i = 0; i < len && u->rx_len < FAKE_RX_CAP; i++) {
        u->rx[(u->rx_head + u->rx_len) % FAKE_RX_CAP] = bytes[i];
        u->rx_len++;
    }
}

size_t fake_uart_rx_available(uart_port_t num) { return s_uart[num].rx_len; }

void fake_uart_post(uart_port_t num, uart_event_type_t type, size_t size) {
    if (s_uart[num].queue) {
        uart_event_t ev = {.type = type, .size = size};
        xQueueSend(s_uart[num].queue, &ev, 0);
    }
}

uint32_t fake_queue_depth(QueueHandle_t q) { return q->count; }
