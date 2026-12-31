#include "muse_history.h"

#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"

static const char *TAG = "muse_history";

/* One PSRAM block: MUSE_HISTORY_MAX slots of MUSE_HISTORY_TEXT_MAX bytes.
 * Internal RAM cost is just these pointers plus the mutex. */
static char *s_slots;
static int s_head;   /* next slot to write */
static int s_count;
static SemaphoreHandle_t s_lock;

static bool ensure(void)
{
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) {
            return false;
        }
    }
    if (!s_slots) {
        s_slots = heap_caps_calloc(MUSE_HISTORY_MAX, MUSE_HISTORY_TEXT_MAX,
                                   MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_slots) {
            ESP_LOGW(TAG, "no PSRAM for history");
            return false;
        }
        /* Restore across reboots: a crash/OOM restart otherwise leaves
         * only the newest reply in the ring. */
        nvs_handle_t h;
        if (nvs_open("muse_hist", NVS_READONLY, &h) == ESP_OK) {
            int32_t head = 0, count = 0;
            size_t blob = (size_t)MUSE_HISTORY_MAX * MUSE_HISTORY_TEXT_MAX;
            if (nvs_get_i32(h, "head", &head) == ESP_OK &&
                nvs_get_i32(h, "count", &count) == ESP_OK &&
                head >= 0 && head < MUSE_HISTORY_MAX &&
                count >= 0 && count <= MUSE_HISTORY_MAX &&
                nvs_get_blob(h, "slots", s_slots, &blob) == ESP_OK &&
                blob == (size_t)MUSE_HISTORY_MAX * MUSE_HISTORY_TEXT_MAX) {
                s_head = head;
                s_count = count;
            }
            nvs_close(h);
        }
        ESP_LOGI(TAG, "history ready: %d x %d B in PSRAM, count=%d",
                 MUSE_HISTORY_MAX, MUSE_HISTORY_TEXT_MAX, s_count);
    }
    return true;
}

void muse_history_add(const char *text)
{
    if (!text || !text[0] || !ensure()) {
        return;
    }
    /* Drop widget markers and anything after them: not reply text. */
    const char *marker = strstr(text, "[[hatch_widget:");
    size_t len = marker ? (size_t)(marker - text) : strlen(text);
    while (len > 0 && (text[len - 1] == ' ' || text[len - 1] == '\n')) {
        len--;
    }
    if (len == 0) {
        return;
    }
    if (len >= MUSE_HISTORY_TEXT_MAX) {
        len = MUSE_HISTORY_TEXT_MAX - 1;
        /* Back off to a UTF-8 boundary. */
        while (len > 0 && ((unsigned char)text[len] & 0xC0) == 0x80) {
            len--;
        }
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    char *slot = s_slots + (size_t)s_head * MUSE_HISTORY_TEXT_MAX;
    /* Skip a duplicate of the newest entry (streamed final repeats). */
    if (s_count > 0) {
        const char *newest = s_slots + (size_t)((s_head + MUSE_HISTORY_MAX - 1) % MUSE_HISTORY_MAX)
                             * MUSE_HISTORY_TEXT_MAX;
        if (strlen(newest) == len && memcmp(newest, text, len) == 0) {
            xSemaphoreGive(s_lock);
            return;
        }
    }
    memcpy(slot, text, len);
    slot[len] = '\0';
    s_head = (s_head + 1) % MUSE_HISTORY_MAX;
    if (s_count < MUSE_HISTORY_MAX) {
        s_count++;
    }
    ESP_LOGI(TAG, "history add: count=%d len=%u", s_count, (unsigned)len);
    /* Snapshot under the lock, commit outside it: an NVS flash commit
     * can take long enough that holding the lock through it stalls the
     * UI task's history reads (the screen froze after a long reply). */
    static char *snap;
    if (!snap) {
        snap = heap_caps_malloc((size_t)MUSE_HISTORY_MAX * MUSE_HISTORY_TEXT_MAX,
                                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    int head = s_head, count = s_count;
    if (snap) {
        memcpy(snap, s_slots, (size_t)MUSE_HISTORY_MAX * MUSE_HISTORY_TEXT_MAX);
    }
    xSemaphoreGive(s_lock);
    if (snap) {
        nvs_handle_t h;
        if (nvs_open("muse_hist", NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_i32(h, "head", head);
            nvs_set_i32(h, "count", count);
            nvs_set_blob(h, "slots", snap,
                         (size_t)MUSE_HISTORY_MAX * MUSE_HISTORY_TEXT_MAX);
            nvs_commit(h);
            nvs_close(h);
        }
    }
}

int muse_history_count(void)
{
    ensure();
    return s_count;
}

bool muse_history_get(int index, char *out, size_t cap)
{
    if (!out || cap == 0 || index < 0 || !s_slots || !s_lock) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool ok = index < s_count;
    if (ok) {
        int slot = (s_head + MUSE_HISTORY_MAX - 1 - index) % MUSE_HISTORY_MAX;
        strlcpy(out, s_slots + (size_t)slot * MUSE_HISTORY_TEXT_MAX, cap);
    }
    xSemaphoreGive(s_lock);
    return ok;
}
