#include "events.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"

#include "proto.h"

#define TAG "event"

static event_t s_ring[EVENTS_KEEP];
static uint32_t s_last;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

// The last EVENTS_KEPT_MAX warnings and errors of the Bluetooth link, kept in NVS (one blob, rewritten when one
// happens) so that a reboot does not take the evidence with it.
#define KEPT_NS         "nogps_ev"
#define KEPT_KEY        "kept"
#define KEPT_MAX_AGE    3       // boots a kept event is brought back after
#define KEPT_WRITES_MAX 16      // blob writes per boot: a phone in a retry loop must not wear the flash

typedef struct {
    char    level;
    uint8_t age;                // boots since it happened
    char    code[24];
    char    text[72];
} kept_t;

static kept_t s_kept[EVENTS_KEPT_MAX];     // oldest first, count in s_kept_n
static int s_kept_n;
static int s_kept_writes;
static bool s_kept_ready;
static portMUX_TYPE s_kept_lock = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_kept_mutex;    // snapshot and write of the blob as one step: two tasks must not write out of order

static void vadd(char level, const char *code, const char *fmt, va_list ap)
{
    event_t ev = {
        .t_ms = (uint32_t)(esp_timer_get_time() / 1000),
        .level = level,
    };
    strlcpy(ev.code, code, sizeof(ev.code));
    vsnprintf(ev.text, sizeof(ev.text), fmt, ap);
    proto_clean_text(ev.text);

    taskENTER_CRITICAL(&s_lock);
    ev.num = ++s_last;
    s_ring[ev.num % EVENTS_KEEP] = ev;
    taskEXIT_CRITICAL(&s_lock);

    if (level == 'E') {
        ESP_LOGE(TAG, "#%lu %s %s", (unsigned long)ev.num, ev.code, ev.text);
    } else if (level == 'W') {
        ESP_LOGW(TAG, "#%lu %s %s", (unsigned long)ev.num, ev.code, ev.text);
    } else {
        ESP_LOGI(TAG, "#%lu %s %s", (unsigned long)ev.num, ev.code, ev.text);
    }
}

void events_add(char level, const char *code, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vadd(level, code, fmt, ap);
    va_end(ap);
}

static void kept_store(void)
{
    kept_t copy[EVENTS_KEPT_MAX];
    portENTER_CRITICAL(&s_kept_lock);
    int n = s_kept_n;
    memcpy(copy, s_kept, sizeof(copy));
    portEXIT_CRITICAL(&s_kept_lock);
    nvs_handle_t h;
    if (nvs_open(KEPT_NS, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    if (n == 0) {
        nvs_erase_key(h, KEPT_KEY);
    } else {
        nvs_set_blob(h, KEPT_KEY, copy, n * sizeof(kept_t));
    }
    nvs_commit(h);
    nvs_close(h);
}

void events_add_kept(char level, const char *code, const char *fmt, ...)
{
    char text[sizeof(((event_t *)0)->text)];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof(text), fmt, ap);
    va_end(ap);
    events_add(level, code, "%s", text);
    if (!s_kept_ready || (level != 'W' && level != 'E')) {
        return;
    }
    proto_clean_text(text);
    kept_t k = {.level = level};
    strlcpy(k.code, code, sizeof(k.code));
    strlcpy(k.text, text, sizeof(k.text));
    bool write = false;
    xSemaphoreTake(s_kept_mutex, portMAX_DELAY);
    portENTER_CRITICAL(&s_kept_lock);
    // The same event again and again says nothing new.
    bool same = s_kept_n > 0 && s_kept[s_kept_n - 1].age == 0 && strcmp(s_kept[s_kept_n - 1].code, k.code) == 0 &&
                strcmp(s_kept[s_kept_n - 1].text, k.text) == 0;
    if (!same && s_kept_writes < KEPT_WRITES_MAX) {
        if (s_kept_n == EVENTS_KEPT_MAX) {
            memmove(&s_kept[0], &s_kept[1], (EVENTS_KEPT_MAX - 1) * sizeof(kept_t));
            s_kept_n--;
        }
        s_kept[s_kept_n++] = k;
        s_kept_writes++;
        write = true;
    }
    portEXIT_CRITICAL(&s_kept_lock);
    if (write) {
        kept_store();
    }
    xSemaphoreGive(s_kept_mutex);
}

void events_restore(void)
{
    nvs_handle_t h;
    kept_t all[EVENTS_KEPT_MAX];
    size_t size = sizeof(all);
    if (nvs_open(KEPT_NS, NVS_READWRITE, &h) == ESP_OK) {
        if (nvs_get_blob(h, KEPT_KEY, all, &size) != ESP_OK || size % sizeof(kept_t) != 0) {
            size = 0;
        }
        nvs_close(h);
    } else {
        size = 0;
    }
    int n = (int)(size / sizeof(kept_t));
    int kept = 0;
    for (int i = 0; i < n; i++) {
        if (all[i].age >= KEPT_MAX_AGE) {
            continue;
        }
        char text[sizeof(((event_t *)0)->text)];
        snprintf(text, sizeof(text), "prev boot %.61s", all[i].text);
        events_add(all[i].level, all[i].code, "%s", text);
        all[i].age++;
        s_kept[kept++] = all[i];
    }
    s_kept_n = kept;
    s_kept_mutex = xSemaphoreCreateMutex();
    s_kept_ready = true;
    if (kept != n || kept > 0) {
        kept_store();
    }
}

uint32_t events_last(void)
{
    taskENTER_CRITICAL(&s_lock);
    uint32_t n = s_last;
    taskEXIT_CRITICAL(&s_lock);
    return n;
}

bool events_get(uint32_t num, event_t *out)
{
    bool ok = false;
    taskENTER_CRITICAL(&s_lock);
    if (num >= 1 && num <= s_last && s_last - num < EVENTS_KEEP) {
        *out = s_ring[num % EVENTS_KEEP];
        ok = true;
    }
    taskEXIT_CRITICAL(&s_lock);
    return ok;
}
