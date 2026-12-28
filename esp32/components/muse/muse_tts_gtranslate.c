/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * Google Translate TTS (tl=ko) provider for muse_tts.h. See the header.
 *
 * Memory: internal RAM is the bottleneck on the target board, so the
 * text copy, the MP3 ring and the URL all live in PSRAM (allocated once,
 * on first use). The only internal RAM a request takes is the worker
 * task's stack (8 KB, for the TLS handshake; mbedTLS itself allocates
 * from PSRAM with CONFIG_MBEDTLS_EXTERNAL_MEM_ALLOC) plus the HTTP
 * client's small buffers. The worker exists only while a reply is being
 * fetched.
 *
 * The endpoint takes at most ~200 characters per request, so the reply
 * is split into chunks of at most CHUNK_BYTES UTF-8 bytes, preferring
 * sentence ends, then spaces, and never splitting a UTF-8 sequence.
 * Chunks are fetched one at a time, in order, and their MP3 bytes are
 * concatenated in the ring: the session's decoder treats the result as
 * one stream.
 */

#include "muse_tts_gtranslate.h"

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "muse_tts.h"

static const char *TAG = "muse_tts_gt";

#define TEXT_CAP     8192   /* cleaned reply copy, PSRAM */
#define SPOKEN_MAX   4500   /* bytes of text actually spoken (~1500 Hangul) */
#define CHUNK_BYTES  150    /* per request; the endpoint's limit is ~200 chars */
#define RING_SIZE    (96 * 1024)
#define URL_CAP      1024
#define WORKER_STACK 8192
#define HTTP_TIMEOUT_MS 15000

static char *s_text;            /* PSRAM, TEXT_CAP */
static uint8_t *s_ring;         /* PSRAM, RING_SIZE */
static char *s_url;             /* PSRAM, URL_CAP */
static atomic_uint s_head;      /* worker writes here */
static atomic_uint s_tail;      /* session reads here */
static atomic_int s_state;      /* muse_tts_state_t */
static atomic_uint s_gen;       /* bumped by start()/cancel() */
static atomic_bool s_active;    /* a worker task is running */
static size_t s_total;          /* MP3 bytes fetched for this request (worker) */
static bool s_http_bad;         /* non-200 seen for the current chunk (worker) */

static bool ensure_buffers(void)
{
    if (!s_text) {
        s_text = heap_caps_malloc(TEXT_CAP, MALLOC_CAP_SPIRAM);
    }
    if (!s_ring) {
        s_ring = heap_caps_malloc(RING_SIZE, MALLOC_CAP_SPIRAM);
    }
    if (!s_url) {
        s_url = heap_caps_malloc(URL_CAP, MALLOC_CAP_SPIRAM);
    }
    return s_text && s_ring && s_url;
}

/* Copies `in` into s_text, dropping what should not be read aloud:
 * markdown markers, URLs, emoji (4-byte UTF-8) and control characters.
 * Hangul and other 2-3 byte UTF-8 pass through untouched. Returns the
 * cleaned length, truncated at SPOKEN_MAX on a UTF-8 boundary. */
static size_t clean_text(const char *in)
{
    size_t out = 0;
    bool space = true; /* also trims leading whitespace */
    for (size_t i = 0; in[i] && out < SPOKEN_MAX; ) {
        unsigned char c = (unsigned char)in[i];
        if (c >= 0xf0) { /* emoji and other 4-byte sequences */
            i += 4;
            continue;
        }
        if (c >= 0x80) { /* 2-3 byte UTF-8: copy whole */
            size_t n = c >= 0xe0 ? 3 : 2;
            if (out + n > SPOKEN_MAX) {
                break;
            }
            memcpy(s_text + out, in + i, n);
            out += n;
            i += n;
            space = false;
            continue;
        }
        i++;
        if ((c == 'h' && strncmp(in + i - 1, "http://", 7) == 0) ||
            (c == 'h' && strncmp(in + i - 1, "https://", 8) == 0)) {
            while (in[i] && in[i] != ' ' && in[i] != '\n') {
                i++;
            }
            continue;
        }
        if (c == '*' || c == '#' || c == '`' || c == '>' || c == '_' ||
            c == '[' || c == ']' || c == '(' || c == ')') {
            continue;
        }
        if (c <= ' ') {
            if (!space && out < SPOKEN_MAX) {
                s_text[out++] = ' ';
                space = true;
            }
            continue;
        }
        s_text[out++] = (char)c;
        space = false;
    }
    while (out && s_text[out - 1] == ' ') {
        out--;
    }
    s_text[out] = '\0';
    return out;
}

/* Length of the next chunk of s_text starting at `pos` (total `len`):
 * at most CHUNK_BYTES, preferring a sentence end, then a space, and
 * never splitting a UTF-8 sequence. 0 at the end. */
static size_t next_chunk(size_t pos, size_t len)
{
    if (pos >= len) {
        return 0;
    }
    size_t max = len - pos < CHUNK_BYTES ? len - pos : CHUNK_BYTES;
    if (pos + max == len) {
        return max;
    }
    size_t best = 0;
    for (size_t i = 0; i < max; i++) {
        char c = s_text[pos + i];
        if (c == '.' || c == '!' || c == '?' || c == '\n') {
            if (i + 1 >= 30) {
                best = i + 1;
            }
        }
    }
    if (best) {
        return best;
    }
    for (size_t i = max; i > 30; i--) {
        if (s_text[pos + i - 1] == ' ' || s_text[pos + i - 1] == ',') {
            return i;
        }
    }
    /* Back off to a UTF-8 boundary. */
    while (max > 0 && ((unsigned char)s_text[pos + max] & 0xc0) == 0x80) {
        max--;
    }
    return max;
}

/* True if the chunk has anything worth speaking (a letter, digit or
 * non-ASCII character), so punctuation-only chunks are skipped. */
static bool speakable(size_t pos, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        unsigned char c = (unsigned char)s_text[pos + i];
        if (c >= 0x80 || (c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') ||
            (c >= 'A' && c <= 'Z')) {
            return true;
        }
    }
    return false;
}

static void build_url(size_t pos, size_t n)
{
    static const char hex[] = "0123456789ABCDEF";
    const char *base = "https://translate.google.com/translate_tts"
                       "?ie=UTF-8&client=tw-ob&tl=ko&q=";
    size_t out = strlen(base);
    memcpy(s_url, base, out);
    for (size_t i = 0; i < n && out + 4 < URL_CAP; i++) {
        unsigned char c = (unsigned char)s_text[pos + i];
        bool unreserved = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                          (c >= '0' && c <= '9') || c == '-' || c == '_' ||
                          c == '.' || c == '~';
        if (unreserved) {
            s_url[out++] = (char)c;
        } else {
            s_url[out++] = '%';
            s_url[out++] = hex[c >> 4];
            s_url[out++] = hex[c & 0xf];
        }
    }
    s_url[out] = '\0';
}

/* Pushes MP3 bytes into the ring, waiting for the session to drain it.
 * False if the request was cancelled meanwhile. */
static bool ring_push(const uint8_t *data, size_t len, unsigned gen)
{
    size_t done = 0;
    while (done < len) {
        if (atomic_load(&s_gen) != gen) {
            return false;
        }
        unsigned head = atomic_load(&s_head);
        unsigned tail = atomic_load(&s_tail);
        unsigned used = (head + RING_SIZE - tail) % RING_SIZE;
        unsigned room = RING_SIZE - 1 - used;
        if (!room) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        size_t take = len - done < room ? len - done : room;
        size_t first = RING_SIZE - head < take ? RING_SIZE - head : take;
        memcpy(s_ring + head, data + done, first);
        if (take > first) {
            memcpy(s_ring, data + done + first, take - first);
        }
        atomic_store(&s_head, (head + take) % RING_SIZE);
        done += take;
        s_total += take;
    }
    return true;
}

static esp_err_t on_http(esp_http_client_event_t *evt)
{
    unsigned gen = (unsigned)(uintptr_t)evt->user_data;
    if (evt->event_id != HTTP_EVENT_ON_DATA) {
        return ESP_OK;
    }
    if (esp_http_client_get_status_code(evt->client) != 200) {
        s_http_bad = true;
        return ESP_FAIL;
    }
    return ring_push(evt->data, evt->data_len, gen) ? ESP_OK : ESP_FAIL;
}

/* Fetches one chunk. True on a clean 200. */
static bool fetch_chunk(size_t pos, size_t n, unsigned gen)
{
    build_url(pos, n);
    s_http_bad = false;
    esp_http_client_config_t cfg = {
        .url = s_url,
        .timeout_ms = HTTP_TIMEOUT_MS,
        .buffer_size = 2048,
        .buffer_size_tx = 1024,
        .event_handler = on_http,
        .user_data = (void *)(uintptr_t)gen,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .user_agent = "Mozilla/5.0",
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) {
        ESP_LOGW(TAG, "http client init failed (internal free %u)",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        return false;
    }
    esp_http_client_set_header(c, "Referer", "https://translate.google.com/");
    esp_err_t err = esp_http_client_perform(c);
    int status = esp_http_client_get_status_code(c);
    esp_http_client_cleanup(c);
    if (atomic_load(&s_gen) != gen) {
        return false;
    }
    if (err != ESP_OK || status != 200 || s_http_bad) {
        ESP_LOGW(TAG, "chunk fetch failed: err %s status %d", esp_err_to_name(err), status);
        return false;
    }
    return true;
}

static void worker(void *arg)
{
    unsigned gen = (unsigned)(uintptr_t)arg;
    size_t len = strlen(s_text);
    size_t pos = 0;
    int chunks = 0;
    bool ok = true;
    while (pos < len && atomic_load(&s_gen) == gen) {
        size_t n = next_chunk(pos, len);
        if (!n) {
            break;
        }
        if (speakable(pos, n)) {
            if (!fetch_chunk(pos, n, gen)) {
                /* One retry, but only while no audio has arrived yet:
                 * a mid-reply failure keeps what was already fetched
                 * instead of restarting (which would repeat speech). */
                if (s_total > 0) {
                    break;
                }
                if (atomic_load(&s_gen) != gen || !fetch_chunk(pos, n, gen)) {
                    ok = false;
                    break;
                }
            }
            chunks++;
        }
        pos += n;
        while (pos < len && s_text[pos] == ' ') {
            pos++;
        }
    }
    if (atomic_load(&s_gen) == gen) {
        if (ok && s_total > 0) {
            ESP_LOGI(TAG, "fetched %u MP3 bytes in %d chunks", (unsigned)s_total, chunks);
            atomic_store(&s_state, MUSE_TTS_DONE);
        } else {
            ESP_LOGW(TAG, "speech fetch failed after %u bytes", (unsigned)s_total);
            atomic_store(&s_state, MUSE_TTS_FAILED);
        }
    }
    atomic_store(&s_active, false);
    vTaskDelete(NULL);
}

static bool gt_start(const char *text)
{
    if (!text || !text[0] || !ensure_buffers()) {
        return false;
    }
    if (atomic_load(&s_active)) {
        /* The previous request is still being dropped; show this one in
         * silence rather than racing its worker on the ring. */
        ESP_LOGW(TAG, "previous speech still active; skipping");
        return false;
    }
    if (!clean_text(text)) {
        return false;
    }
    atomic_store(&s_head, 0);
    atomic_store(&s_tail, 0);
    s_total = 0;
    unsigned gen = atomic_fetch_add(&s_gen, 1) + 1;
    atomic_store(&s_state, MUSE_TTS_RUNNING);
    atomic_store(&s_active, true);
    if (xTaskCreate(worker, "tts_gt", WORKER_STACK, (void *)(uintptr_t)gen, 4, NULL) != pdPASS) {
        ESP_LOGW(TAG, "worker task failed (internal free %u)",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        atomic_store(&s_active, false);
        atomic_store(&s_state, MUSE_TTS_IDLE);
        return false;
    }
    return true;
}

static size_t gt_read(uint8_t *buf, size_t len)
{
    unsigned head = atomic_load(&s_head);
    unsigned tail = atomic_load(&s_tail);
    unsigned avail = (head + RING_SIZE - tail) % RING_SIZE;
    size_t take = len < avail ? len : avail;
    size_t first = RING_SIZE - tail < take ? RING_SIZE - tail : take;
    memcpy(buf, s_ring + tail, first);
    if (take > first) {
        memcpy(buf + first, s_ring, take - first);
    }
    atomic_store(&s_tail, (tail + take) % RING_SIZE);
    return take;
}

static muse_tts_state_t gt_state(void)
{
    return (muse_tts_state_t)atomic_load(&s_state);
}

static void gt_cancel(void)
{
    atomic_fetch_add(&s_gen, 1);
    atomic_store(&s_state, MUSE_TTS_IDLE);
}

void muse_tts_gtranslate_register(void)
{
    static const muse_tts_provider_t provider = {
        .start = gt_start,
        .read = gt_read,
        .state = gt_state,
        .cancel = gt_cancel,
    };
    muse_tts_set_provider(&provider);
    ESP_LOGI(TAG, "Google Translate TTS (ko) provider registered");
}
