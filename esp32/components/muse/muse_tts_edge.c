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
 * Microsoft Edge read-aloud TTS provider (ko-KR-SunHiNeural) for
 * muse_tts.h, with Google Translate TTS (tl=ko) as a fallback when Edge
 * fails before any audio arrives. See the header.
 *
 * Edge protocol (as used by the Edge browser's read-aloud, and by the
 * open-source edge-tts client): a WSS connection to
 * speech.platform.bing.com with a TrustedClientToken and a Sec-MS-GEC
 * token derived from the current time, then a speech.config message
 * and one SSML message per chunk; MP3 (24 kHz mono, 48 kbps) comes
 * back in binary frames with a small text header (Path:audio), ending
 * with a turn.end text frame. The Sec-MS-GEC v2 token is a custom
 * SHA-256 variant plus a CS64 digest over "<windows ticks><token>";
 * the implementation below follows the edge-tts client's drm module
 * and was verified against it on the host. It needs the system clock
 * to be roughly right. Nothing in this board profile sets the
 * system clock (SNTP only runs with device-key auth / daily-wake,
 * muse_clock_set only on a phone's BLE set_unix_time), so the
 * worker starts SNTP itself and waits briefly for the sync before
 * giving up on Edge and using the Google fallback.
 *
 * Power: on the target board, loud playback at high volume right
 * after the fetch shut the board down completely (PMU protection,
 * PWR needed to restart); lowering the volume avoided it. So TTS
 * playback is volume-guarded: the codec volume starts low, ramps
 * up as MP3 is read, and is capped at TTS_VOL_CAP for the reply,
 * then restored to the Settings volume afterwards.
 *
 * Memory: internal RAM is the bottleneck on the target board, so the
 * text copy, the MP3 ring, URLs and SSML all live in PSRAM. Internal
 * RAM per request is the worker task stack (8 KB), the websocket
 * client's own task/buffers, and small HTTP buffers on the fallback
 * path (mbedTLS allocates from PSRAM with
 * CONFIG_MBEDTLS_EXTERNAL_MEM_ALLOC).
 */

#include "muse_tts_edge.h"

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_netif_sntp.h"
#include "esp_sntp.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_websocket_client.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "muse_audio.h"
#include "muse_clock.h"
#include "muse_settings.h"
#include "muse_tts.h"

static const char *TAG = "muse_tts_edge";

#define TEXT_CAP     8192   /* cleaned reply copy, PSRAM */
#define SPOKEN_MAX   4500   /* bytes of text actually spoken (~1500 Hangul) */
#define EDGE_CHUNK   1200   /* bytes of text per Edge SSML request */
#define GT_CHUNK     150    /* bytes per Google request (its limit ~200 chars) */
#define RING_SIZE    (96 * 1024)
#define URL_CAP      1024
#define SSML_CAP     4096
#define WORKER_STACK 8192
#define HTTP_TIMEOUT_MS 15000
#define EDGE_TIMEOUT_MS 30000
#define CLOCK_WAIT_MS   10000  /* first wait for SNTP sync before Edge */
#define CLOCK_WAIT_LATER_MS 2000  /* later replies: SNTP may land meanwhile */
#define CLOCK_FLOOR     1700000000  /* 2023-11: below this, not synced */
#define TTS_VOL_CAP     55     /* max codec volume while a reply plays */
#define TTS_VOL_START   25     /* codec volume at reply start (ramp) */
#define TTS_RAMP_BYTES  8192   /* MP3 bytes read to ramp start -> cap */

static char *s_text;            /* PSRAM, TEXT_CAP */
static uint8_t *s_ring;         /* PSRAM, RING_SIZE */
static char *s_url;             /* PSRAM, URL_CAP */
static char *s_ssml;            /* PSRAM, SSML_CAP */
static atomic_uint s_head;      /* worker writes here */
static atomic_uint s_tail;      /* session reads here */
static atomic_int s_state;      /* muse_tts_state_t */
static atomic_uint s_gen;       /* bumped by start()/cancel() */
static atomic_bool s_active;    /* a worker task is running */
static size_t s_total;          /* MP3 bytes fetched for this request (worker) */
static bool s_http_bad;         /* non-200 seen for the current chunk (worker) */
static bool s_clock_waited;      /* already did the long SNTP wait this boot */
static bool s_sntp_started;      /* we started the SNTP client */
static int s_vol_saved = -1;     /* Settings volume before the guard, -1: off */
static int s_vol_target;         /* capped volume this reply ramps to */
static int s_vol_applied = -1;   /* last volume the guard set */
static size_t s_read_total;      /* MP3 bytes read this reply (ramp) */
static esp_timer_handle_t s_vol_timer;  /* restores volume after playback */

/* Ends the volume guard: back to the current Settings volume (which
 * respects a volume change the user made during playback). */
static void vol_guard_end(void)
{
    if (s_vol_saved < 0) {
        return;
    }
    s_vol_saved = -1;
    s_vol_applied = -1;
    muse_audio_set_volume(muse_settings_volume());
}

static void vol_restore_cb(void *arg)
{
    (void)arg;
    vol_guard_end();
}

/* Starts the volume guard for a reply: codec volume drops to
 * TTS_VOL_START (or the Settings volume if lower) and edge_read()
 * ramps it up to min(Settings, TTS_VOL_CAP). */
static void vol_guard_begin(void)
{
    if (s_vol_timer) {
        esp_timer_stop(s_vol_timer);
    }
    int vol = muse_settings_volume();
    s_vol_saved = vol;
    s_vol_target = vol > TTS_VOL_CAP ? TTS_VOL_CAP : vol;
    s_read_total = 0;
    int start = vol > TTS_VOL_START ? TTS_VOL_START : vol;
    s_vol_applied = start;
    muse_audio_set_volume(start);
    if (vol > TTS_VOL_CAP) {
        ESP_LOGI(TAG, "TTS volume capped %d -> %d (ramp from %d)",
                 vol, s_vol_target, start);
    }
}

/* Schedules the volume restore for when playback should be over:
 * the fetched MP3 at ~48 kbps plus slack. A new reply or a cancel
 * stops the timer and re-guards/restores immediately. */
static void vol_guard_schedule_restore(void)
{
    if (s_vol_saved < 0) {
        return;
    }
    if (!s_vol_timer) {
        const esp_timer_create_args_t args = {
            .callback = vol_restore_cb,
            .name = "tts_vol",
        };
        if (esp_timer_create(&args, &s_vol_timer) != ESP_OK) {
            vol_guard_end();
            return;
        }
    }
    uint64_t secs = (uint64_t)s_total * 8 / 48000 + 3;
    esp_timer_stop(s_vol_timer);
    esp_timer_start_once(s_vol_timer, secs * 1000000);
}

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
    if (!s_ssml) {
        s_ssml = heap_caps_malloc(SSML_CAP, MALLOC_CAP_SPIRAM);
    }
    return s_text && s_ring && s_url && s_ssml;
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
 * at most `cap` bytes, preferring a sentence end, then a space, and
 * never splitting a UTF-8 sequence. 0 at the end. */
static size_t next_chunk(size_t pos, size_t len, size_t cap)
{
    if (pos >= len) {
        return 0;
    }
    size_t max = len - pos < cap ? len - pos : cap;
    if (pos + max == len) {
        return max;
    }
    size_t best = 0;
    for (size_t i = 0; i < max; i++) {
        char c = s_text[pos + i];
        if (c == '.' || c == '!' || c == '?') {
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
    while (max > 0 && ((unsigned char)s_text[pos + max] & 0xc0) == 0x80) {
        max--;
    }
    return max;
}

/* True if the chunk has anything worth speaking. */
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

/* ---- Sec-MS-GEC v2 token (Edge read-aloud DRM) ---------------------- */
/* Ported from the edge-tts client's drm module; verified against it. */

#define EDGE_TOKEN "6A5AA1D4EAFF4E9FB37E23D68491D6F4"
#define EDGE_GEC_VERSION "2-143.0.3650.75"

static const uint32_t K256[64] = {
    0x428A2F98,0x71374491,0xB5C0FBCF,0xE9B5DBA5,0x3956C25B,0x59F111F1,0x923F82A4,0xAB1C5ED5,
    0xD807AA98,0x12835B01,0x243185BE,0x550C7DC3,0x72BE5D74,0x80DEB1FE,0x9BDC06A7,0xC19BF174,
    0xE49B69C1,0xEFBE4786,0x0FC19DC6,0x240CA1CC,0x2DE92C6F,0x4A7484AA,0x5CB0A9DC,0x76F988DA,
    0x983E5152,0xA831C66D,0xB00327C8,0xBF597FC7,0xC6E00BF3,0xD5A79147,0x06CA6351,0x14292967,
    0x27B70A85,0x2E1B2138,0x4D2C6DFC,0x53380D13,0x650A7354,0x766A0ABB,0x81C2C92E,0x92722C85,
    0xA2BFE8A1,0xA81A664B,0xC24B8B70,0xC76C51A3,0xD192E819,0xD6990624,0xF40E3585,0x106AA070,
    0x19A4C116,0x1E376C08,0x2748774C,0x34B0BCB5,0x391C0CB3,0x4ED8AA4A,0x5B9CCA4F,0x682E6FF3,
    0x748F82EE,0x78A5636F,0x84C87814,0x8CC70208,0x90BEFFFA,0xA4506CEB,0xBEF9A3F7,0xC67178F2};
static const uint32_t H_INIT[8] = {0x6A09E667,0xBB67AE85,0x3C6EF372,0xA54FF53A,
                                   0x510E527F,0x9B05688C,0x1F83D9AB,0x5BE0CD19};
static const uint32_t H_STATE[8] = {0xFD9FBEA2,0x91243CE7,0xBE499094,0xCD2E1E0A,
                                    0x6C006F49,0x04BD35AB,0xFEB0A7E4,0x03EFFBD2};
static const uint32_t SCHED[14] = {0xEB24BF9E,0x1558691F,0xA0C09EE2,0x0CFA32BA,0xA622EE8C,
                                   0xD1DD9491,0xC0DD25A0,0xF9E70AB6,0xF0C31573,0x7058CE4E,
                                   0x7188E606,0x00E5AB33,0xD258B060,0x72766564};
#define DRM_ADJ 0xC9DC06A7u

static uint32_t rotr32(uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }
static uint32_t rol16(uint32_t x) { return (x << 16) | (x >> 16); }
static uint32_t sigma0(uint32_t x) { return rotr32(x, 7) ^ rotr32(x, 18) ^ (x >> 3); }
static uint32_t sigma1(uint32_t x) { return rotr32(x, 17) ^ rotr32(x, 19) ^ (x >> 10); }

static void sha_expand(uint32_t w[64], int first)
{
    for (int i = first; i < 64; i++) {
        w[i] = sigma1(w[i - 2]) + w[i - 7] + sigma0(w[i - 15]) + w[i - 16];
    }
}

static void sha_rounds(const uint32_t st[8], const uint32_t w[64], int first,
                       bool block_consts, uint32_t out[8])
{
    uint32_t a = st[0], b = st[1], c = st[2], d = st[3];
    uint32_t e = st[4], f = st[5], g = st[6], h = st[7];
    for (int i = first; i < 64; i++) {
        uint32_t k = (block_consts && i == 14) ? DRM_ADJ : K256[i];
        uint32_t t1 = h + (rotr32(e, 6) ^ rotr32(e, 11) ^ rotr32(e, 25)) +
                      (g ^ (e & (f ^ g))) + k + w[i];
        uint32_t t2 = (rotr32(a, 2) ^ rotr32(a, 13) ^ rotr32(a, 22)) +
                      ((a & b) | (c & (a | b)));
        h = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
    }
    out[0] = a; out[1] = b; out[2] = c; out[3] = d;
    out[4] = e; out[5] = f; out[6] = g; out[7] = h;
}

static void drm_digest(const uint8_t *data, size_t len, uint8_t out[32])
{
    uint32_t w[64] = {0};
    w[14] = ((uint32_t)data[0] << 16) | ((uint32_t)data[1] << 8) | data[2];
    w[15] = ((uint32_t)data[3] << 24) | ((uint32_t)data[4] << 16) |
            ((uint32_t)data[5] << 8) | data[6];
    for (int i = 16; i < 30; i++) {
        uint32_t v = SCHED[i - 16];
        if (i - 2 >= 14) {
            v += (i == 16) ? (sigma1(w[i - 2]) ^ 0x000B92C0u) : sigma1(w[i - 2]);
        }
        if (i - 7 >= 14) {
            v += w[i - 7];
        }
        if (i - 15 >= 14) {
            v += (i == 29) ? (sigma0(w[i - 15]) ^ 0x059C0B80u) : sigma0(w[i - 15]);
        }
        w[i] = v;
    }
    w[30] = sigma1(w[28]) + w[23] + sigma0(w[15]) + w[14] + DRM_ADJ - K256[14];
    sha_expand(w, 31);
    uint32_t state[8], work[8];
    sha_rounds(H_STATE, w, 14, true, work);
    for (int i = 0; i < 8; i++) {
        state[i] = H_INIT[i] + work[i];
    }
    /* Remaining bytes (data[7:]) with SHA-256 padding for a virtual
     * message of 57 + len bytes. */
    uint8_t padded[128];
    size_t plen = len - 7;
    memcpy(padded, data + 7, plen);
    padded[plen++] = 0x80;
    size_t zeros = (64 - ((plen + 8) % 64)) % 64;
    memset(padded + plen, 0, zeros);
    plen += zeros;
    uint64_t bits = (uint64_t)(57 + len) * 8;
    for (int i = 7; i >= 0; i--) {
        padded[plen++] = (uint8_t)(bits >> (8 * i));
    }
    for (size_t off = 0; off < plen; off += 64) {
        for (int i = 0; i < 16; i++) {
            const uint8_t *p = padded + off + 4 * i;
            w[i] = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
                   ((uint32_t)p[2] << 8) | p[3];
        }
        sha_expand(w, 16);
        sha_rounds(state, w, 0, false, work);
        for (int i = 0; i < 8; i++) {
            state[i] += work[i];
        }
    }
    for (int i = 0; i < 8; i++) {
        out[4 * i] = (uint8_t)(state[i] >> 24);
        out[4 * i + 1] = (uint8_t)(state[i] >> 16);
        out[4 * i + 2] = (uint8_t)(state[i] >> 8);
        out[4 * i + 3] = (uint8_t)state[i];
    }
}

static const uint32_t CS64_COEF[14][2] = {
    {0xE82E91B1,0xB32700D0},{0x44DE24C6,0x88DFF51D},{0x3BEB65BC,0x29514038},
    {0xC89C5933,0xB328CBDF},{0x8D1EC211,0xD405B4D5},{0x314EF5D5,0x26E55F3C},
    {0xE92491B1,0x607801C6},{0xF0A5B9D5,0x82B2C1FB},{0x06064CF3,0xFA51A3DA},
    {0xDA79FA60,0x207CC464},{0xBED20560,0x3C3C74F3},{0x89F9C9F8,0xD2D14B61},
    {0x35FA38C6,0xBB04A2C1},{0xCB49E3C6,0xC5626167}};

static void drm_cs64(const uint8_t *data, size_t len, const uint8_t digest[32],
                     uint32_t out[2])
{
    uint32_t key_a, key_b;
    memcpy(&key_a, digest, 4);      /* little-endian (ESP32-S3) */
    memcpy(&key_b, digest + 4, 4);
    key_a |= 1;
    key_b |= 1;
    uint32_t factors[2] = {key_a * 0x82893933u, key_b * 0x82893933u};
    uint32_t terms[64], offsets[64];
    int n = 0;
    for (int i = 0; i < 14; i++) {
        terms[n] = CS64_COEF[i][0] * factors[i % 2];
        offsets[n] = CS64_COEF[i][1];
        n++;
    }
    uint8_t buf[128] = {0};
    memcpy(buf + 1, data, len);
    size_t padded = ((len + 1 + 3) / 4) * 4;
    int words = (int)(padded / 4);
    if (words % 2) {
        words++;
    }
    for (int i = 0; i < words; i++) {
        uint32_t word;
        memcpy(&word, buf + 4 * i, 4);
        uint32_t term = word * (i % 2 == 0 ? key_a : key_b);
        uint32_t offset = rol16(word) * (i % 2 == 0 ? 0xEF0569FBu : 0xC31713DBu);
        if (i == 0) {
            term += 0xF2F90B1Au * factors[0];
            offset += 0x0B1A0000u;
        }
        terms[n] = term;
        offsets[n] = offset;
        n++;
    }
    uint32_t swap_acc = 0, swap_last = 0, state = 0, acc = 0;
    for (int i = 0; i < n; i += 2) {
        uint32_t x = terms[i], y = terms[i + 1];
        uint32_t q = rol16(offsets[i] + x) * 0x76F50F34u;
        swap_acc += rol16(q) * 0xC3EFEA97u + q;
        q = rol16(offsets[i + 1] + y) * 0x1881CE3Cu;
        swap_last = rol16(q) * 0x35BD1EC9u + q;
        swap_acc += swap_last;
        state = state * key_a + x;
        state = rol16(state) * 0xCF98B111u;
        state = rol16(state) * 0x87085B9Fu;
        state = rol16(state) * 0x12CEB96Du;
        state = rol16(state) * 0x257E1D83u;
        acc += state;
        uint32_t t = state * key_b + y;
        t = rol16(t) * 0xA27416F5u;
        t = rol16(t) * 0xD38396FFu;
        state = rol16(rol16(t) * 0x7C932B89u) * 0xBFA49F69u;
        acc += state;
    }
    out[0] = swap_last ^ state;
    out[1] = swap_acc ^ acc;
}

/* Writes "<16 hex>-<64 hex>" Sec-MS-GEC for the given unix time.
 * Split out so the host test (tests/test_sec_ms_gec.py) can compare
 * against the edge-tts Python implementation at fixed timestamps. */
static bool sec_ms_gec_at(time_t now, char *out, size_t cap)
{
    if (now < 1700000000) { /* clock not synced yet */
        return false;
    }
    int64_t ticks = (int64_t)now + 11644473600LL;
    ticks -= ticks % 300;
    ticks *= 10000000LL;
    char data[64];
    int len = snprintf(data, sizeof data, "%lld%s", (long long)ticks, EDGE_TOKEN);
    uint8_t dig[32];
    drm_digest((const uint8_t *)data, (size_t)len, dig);
    uint32_t cs[2];
    drm_cs64((const uint8_t *)data, (size_t)len, dig, cs);
    uint8_t csb[8];
    memcpy(csb, cs, 8);
    char *p = out;
    for (int i = 0; i < 8; i++) {
        p += snprintf(p, cap - (size_t)(p - out), "%02X", csb[i]);
    }
    *p++ = '-';
    for (int i = 0; i < 32; i++) {
        p += snprintf(p, cap - (size_t)(p - out), "%02X", dig[i]);
    }
    return true;
}

static bool sec_ms_gec(char *out, size_t cap)
{
    return sec_ms_gec_at(time(NULL), out, cap);
}

static void random_hex(char *out, size_t hex_chars)
{
    static const char hex[] = "0123456789abcdef";
    for (size_t i = 0; i < hex_chars; i += 8) {
        uint32_t r = esp_random();
        for (int j = 0; j < 8 && i + (size_t)j < hex_chars; j++) {
            out[i + j] = hex[(r >> (4 * j)) & 0xf];
        }
    }
    out[hex_chars] = '\0';
}

/* ---- Edge websocket fetch ------------------------------------------- */

#define EV_CONNECTED BIT0
#define EV_DONE      BIT1   /* turn.end seen */
#define EV_FAILED    BIT2

typedef struct {
    unsigned gen;
    EventGroupHandle_t events;
    /* Current binary frame reassembly (header then MP3). */
    size_t frame_pos;       /* bytes of this frame seen so far */
    size_t header_len;      /* valid once frame_pos >= 2 */
    char header[256];
    bool is_audio;
    bool failed;
} edge_ctx_t;

static void edge_on_data(edge_ctx_t *ctx, esp_websocket_event_data_t *d)
{
    if (d->op_code == 0x01) { /* text frame */
        /* Text frames are small; look for turn.end in this chunk. */
        char buf[512];
        size_t n = d->data_len < (int)sizeof buf - 1 ? (size_t)d->data_len
                                                     : sizeof buf - 1;
        memcpy(buf, d->data_ptr, n);
        buf[n] = '\0';
        if (strstr(buf, "Path:turn.end")) {
            xEventGroupSetBits(ctx->events, EV_DONE);
        }
        return;
    }
    if (d->op_code != 0x02) { /* not binary: ignore ping/pong/close */
        return;
    }
    const uint8_t *p = (const uint8_t *)d->data_ptr;
    size_t left = (size_t)d->data_len;
    if (d->payload_offset == 0) {
        ctx->frame_pos = 0;
        ctx->header_len = 0;
        ctx->is_audio = false;
    }
    while (left > 0) {
        if (ctx->frame_pos < 2) {
            size_t take = 2 - ctx->frame_pos < left ? 2 - ctx->frame_pos : left;
            if (ctx->frame_pos == 0 && take >= 1) {
                ctx->header_len = (size_t)p[0] << 8;
            }
            if (ctx->frame_pos + take >= 2) {
                ctx->header_len |= p[1 - ctx->frame_pos];
            }
            ctx->frame_pos += take;
            p += take;
            left -= take;
        } else if (ctx->frame_pos < 2 + ctx->header_len) {
            size_t want = 2 + ctx->header_len - ctx->frame_pos;
            size_t take = want < left ? want : left;
            size_t hoff = ctx->frame_pos - 2;
            if (hoff < sizeof ctx->header - 1) {
                size_t copy = take < sizeof ctx->header - 1 - hoff
                                  ? take : sizeof ctx->header - 1 - hoff;
                memcpy(ctx->header + hoff, p, copy);
                ctx->header[hoff + copy] = '\0';
            }
            ctx->frame_pos += take;
            p += take;
            left -= take;
            if (ctx->frame_pos == 2 + ctx->header_len) {
                ctx->is_audio = strstr(ctx->header, "Path:audio") != NULL;
            }
        } else {
            if (ctx->is_audio && !ring_push(p, left, ctx->gen)) {
                ctx->failed = true;
                xEventGroupSetBits(ctx->events, EV_FAILED);
            }
            ctx->frame_pos += left;
            left = 0;
        }
    }
}

static void edge_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)base;
    edge_ctx_t *ctx = arg;
    esp_websocket_event_data_t *d = data;
    switch (id) {
    case WEBSOCKET_EVENT_CONNECTED:
        xEventGroupSetBits(ctx->events, EV_CONNECTED);
        break;
    case WEBSOCKET_EVENT_DATA:
        edge_on_data(ctx, d);
        break;
    case WEBSOCKET_EVENT_DISCONNECTED:
    case WEBSOCKET_EVENT_CLOSED:
    case WEBSOCKET_EVENT_ERROR:
        xEventGroupSetBits(ctx->events, EV_FAILED);
        break;
    default:
        break;
    }
}

/* Builds the SSML request message for s_text[pos..pos+n) into s_ssml,
 * XML-escaping the text. Returns its length, 0 on overflow. */
static size_t build_ssml(size_t pos, size_t n, const char *req_id,
                         const char *timestamp)
{
    int head = snprintf(s_ssml, SSML_CAP,
        "X-RequestId:%s\r\n"
        "Content-Type:application/ssml+xml\r\n"
        "X-Timestamp:%sZ\r\n"
        "Path:ssml\r\n\r\n"
        "<speak version='1.0' xmlns='http://www.w3.org/2001/10/synthesis' "
        "xml:lang='ko-KR'><voice name='ko-KR-SunHiNeural'>"
        "<prosody pitch='+0Hz' rate='+0%%' volume='+0%%'>",
        req_id, timestamp);
    if (head < 0 || head >= SSML_CAP) {
        return 0;
    }
    size_t out = (size_t)head;
    for (size_t i = 0; i < n; i++) {
        char c = s_text[pos + i];
        const char *esc = c == '&' ? "&amp;" : c == '<' ? "&lt;" :
                          c == '>' ? "&gt;" : c == '"' ? "&quot;" :
                          c == '\'' ? "&apos;" : NULL;
        size_t elen = esc ? strlen(esc) : 1;
        if (out + elen + 64 >= SSML_CAP) {
            return 0;
        }
        if (esc) {
            memcpy(s_ssml + out, esc, elen);
        } else {
            s_ssml[out] = c;
        }
        out += elen;
    }
    int tail = snprintf(s_ssml + out, SSML_CAP - out,
                        "</prosody></voice></speak>");
    if (tail < 0) {
        return 0;
    }
    return out + (size_t)tail;
}

/* Fetches one chunk from Edge. True when turn.end arrived. */
static bool edge_fetch_chunk(size_t pos, size_t n, unsigned gen)
{
    char gec[96];
    if (!sec_ms_gec(gec, sizeof gec)) {
        ESP_LOGW(TAG, "clock not synced; skipping Edge");
        return false;
    }
    char conn_id[33], req_id[33], muid[33];
    random_hex(conn_id, 32);
    random_hex(req_id, 32);
    random_hex(muid, 32);
    for (int i = 0; muid[i]; i++) {
        if (muid[i] >= 'a' && muid[i] <= 'f') {
            muid[i] -= 'a' - 'A';
        }
    }
    snprintf(s_url, URL_CAP,
        "wss://speech.platform.bing.com/consumer/speech/synthesize/"
        "readaloud/edge/v1?TrustedClientToken=%s&ConnectionId=%s"
        "&Sec-MS-GEC=%s&Sec-MS-GEC-Version=%s",
        EDGE_TOKEN, conn_id, gec, EDGE_GEC_VERSION);
    /* No User-Agent here: esp_websocket_client always sends its own
     * User-Agent header first (cfg.user_agent below), and the Edge
     * endpoint rejects the handshake with 400 when a second,
     * different User-Agent follows in the custom headers (verified
     * on the host: duplicate differing UA -> 400, single Edge UA
     * -> 101). */
    char headers[640];
    snprintf(headers, sizeof headers,
        "Pragma: no-cache\r\n"
        "Cache-Control: no-cache\r\n"
        "Origin: chrome-extension://jdiccldimpdaibmpdkjnbmckianbfold\r\n"
        "Accept-Encoding: gzip, deflate, br, zstd\r\n"
        "Accept-Language: en-US,en;q=0.9\r\n"
        "Cookie: muid=%s;\r\n",
        muid);

    edge_ctx_t ctx = { .gen = gen };
    ctx.events = xEventGroupCreate();
    if (!ctx.events) {
        return false;
    }
    esp_websocket_client_config_t cfg = {
        .uri = s_url,
        .user_agent = "Mozilla/5.0 (Windows NT 10.0; Win64; x64) "
                      "AppleWebKit/537.36 (KHTML, like Gecko) "
                      "Chrome/143.0.0.0 Safari/537.36 Edg/143.0.0.0",
        .headers = headers,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .buffer_size = 4096,
        .task_stack = 8192,
        .task_prio = 5,
        .network_timeout_ms = 10000,
        .reconnect_timeout_ms = 1000,
        .disable_auto_reconnect = true,
    };
    esp_websocket_client_handle_t client = esp_websocket_client_init(&cfg);
    bool ok = false;
    if (client) {
        esp_websocket_register_events(client, WEBSOCKET_EVENT_ANY,
                                      edge_event, &ctx);
        if (esp_websocket_client_start(client) == ESP_OK) {
            EventBits_t bits = xEventGroupWaitBits(
                ctx.events, EV_CONNECTED | EV_FAILED, pdFALSE, pdFALSE,
                pdMS_TO_TICKS(15000));
            if ((bits & EV_CONNECTED) && atomic_load(&s_gen) == gen) {
                char ts[80];
                time_t now = time(NULL);
                struct tm tmv;
                gmtime_r(&now, &tmv);
                strftime(ts, sizeof ts,
                         "%a %b %d %Y %H:%M:%S GMT+0000 "
                         "(Coordinated Universal Time)", &tmv);
                char config[512];
                int clen = snprintf(config, sizeof config,
                    "X-Timestamp:%s\r\n"
                    "Content-Type:application/json; charset=utf-8\r\n"
                    "Path:speech.config\r\n\r\n"
                    "{\"context\":{\"synthesis\":{\"audio\":"
                    "{\"metadataoptions\":{\"sentenceBoundaryEnabled\":"
                    "\"false\",\"wordBoundaryEnabled\":\"false\"},"
                    "\"outputFormat\":\"audio-24khz-48kbitrate-mono-mp3\""
                    "}}}}\r\n", ts);
                size_t slen = build_ssml(pos, n, req_id, ts);
                if (slen &&
                    esp_websocket_client_send_text(client, config, clen,
                                                   pdMS_TO_TICKS(5000)) >= 0 &&
                    esp_websocket_client_send_text(client, s_ssml, (int)slen,
                                                   pdMS_TO_TICKS(5000)) >= 0) {
                    /* Wait for turn.end, polling so a cancel stops us. */
                    int waited = 0;
                    while (waited < EDGE_TIMEOUT_MS &&
                           atomic_load(&s_gen) == gen) {
                        bits = xEventGroupWaitBits(
                            ctx.events, EV_DONE | EV_FAILED, pdFALSE,
                            pdFALSE, pdMS_TO_TICKS(250));
                        if (bits & EV_DONE) {
                            ok = true;
                            break;
                        }
                        if (bits & EV_FAILED) {
                            break;
                        }
                        waited += 250;
                    }
                }
            }
        }
        esp_websocket_client_stop(client);
        esp_websocket_client_destroy(client);
    } else {
        ESP_LOGW(TAG, "websocket init failed (internal free %u)",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    }
    vEventGroupDelete(ctx.events);
    if (!ok) {
        ESP_LOGW(TAG, "Edge chunk failed (audio so far %u bytes)",
                 (unsigned)s_total);
    }
    return ok;
}

/* ---- Google Translate fallback -------------------------------------- */

static void build_gt_url(size_t pos, size_t n)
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

static bool gt_fetch_chunk(size_t pos, size_t n, unsigned gen)
{
    build_gt_url(pos, n);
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
        return false;
    }
    esp_http_client_set_header(c, "Referer", "https://translate.google.com/");
    esp_err_t err = esp_http_client_perform(c);
    int status = esp_http_client_get_status_code(c);
    esp_http_client_cleanup(c);
    if (atomic_load(&s_gen) != gen) {
        return false;
    }
    return err == ESP_OK && status == 200 && !s_http_bad;
}

/* Speaks the whole cleaned text via Google chunks. */
static bool gt_speak_all(unsigned gen)
{
    size_t len = strlen(s_text);
    size_t pos = 0;
    while (pos < len && atomic_load(&s_gen) == gen) {
        size_t n = next_chunk(pos, len, GT_CHUNK);
        if (!n) {
            break;
        }
        if (speakable(pos, n) && !gt_fetch_chunk(pos, n, gen)) {
            if (s_total > 0) {
                break; /* keep what already arrived */
            }
            if (atomic_load(&s_gen) != gen || !gt_fetch_chunk(pos, n, gen)) {
                return false;
            }
        }
        pos += n;
        while (pos < len && s_text[pos] == ' ') {
            pos++;
        }
    }
    return s_total > 0;
}

/* Speaks the whole cleaned text via Edge chunks. */
static bool edge_speak_all(unsigned gen)
{
    size_t len = strlen(s_text);
    size_t pos = 0;
    int chunks = 0;
    while (pos < len && atomic_load(&s_gen) == gen) {
        size_t n = next_chunk(pos, len, EDGE_CHUNK);
        if (!n) {
            break;
        }
        if (speakable(pos, n)) {
            if (!edge_fetch_chunk(pos, n, gen)) {
                return false;
            }
            chunks++;
        }
        pos += n;
        while (pos < len && s_text[pos] == ' ') {
            pos++;
        }
    }
    if (chunks > 0 && s_total > 0) {
        ESP_LOGI(TAG, "Edge fetched %u MP3 bytes in %d chunks",
                 (unsigned)s_total, chunks);
        return true;
    }
    return false;
}

static bool clock_synced(void)
{
    if (time(NULL) >= CLOCK_FLOOR) {
        return true;
    }
    int64_t ms = INT64_MIN;
    int16_t off;
    uint8_t flags;
    muse_clock_get(&ms, &off, &flags);  /* no NULLs: it writes all three */
    return ms >= (int64_t)CLOCK_FLOOR * 1000;
}

/* Nothing in this board profile sets the system clock: SNTP only
 * runs with device-key auth or the daily-wake profile, and
 * muse_clock_set() only happens on a phone's BLE set_unix_time.
 * Seen on device: still unsynced 26 s after boot, so Edge was
 * always skipped for the Google fallback. Start SNTP ourselves
 * (guarded like daily_wake.c: ESP-NETIF has one SNTP client, and
 * another module may have started it first). */
static void start_sntp_once(void)
{
    if (s_sntp_started) {
        return;
    }
    s_sntp_started = true;
    if (esp_sntp_enabled()) {
        ESP_LOGI(TAG, "SNTP already running; following it");
        return;
    }
    esp_sntp_config_t cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    esp_err_t err = esp_netif_sntp_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SNTP start failed: %s", esp_err_to_name(err));
        s_sntp_started = false;  /* retry on the next reply */
    } else {
        ESP_LOGI(TAG, "SNTP started (pool.ntp.org) for Edge clock");
    }
}

/* Edge needs a roughly-right clock for its token (minutes of error
 * are fine). Start SNTP and wait for the sync: long on the first
 * reply, short afterwards so a network that blocks NTP only adds
 * a small delay before the Google fallback. Captions follow the
 * audio, so the turn simply starts speaking later. */
static bool wait_for_clock(unsigned gen)
{
    if (clock_synced()) {
        return true;
    }
    start_sntp_once();
    int budget = s_clock_waited ? CLOCK_WAIT_LATER_MS : CLOCK_WAIT_MS;
    s_clock_waited = true;
    ESP_LOGI(TAG, "clock not synced; waiting up to %d ms for SNTP", budget);
    for (int waited = 0; waited < budget; waited += 250) {
        if (atomic_load(&s_gen) != gen) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(250));
        if (clock_synced()) {
            ESP_LOGI(TAG, "clock synced after %d ms", waited + 250);
            return true;
        }
    }
    ESP_LOGW(TAG, "clock still not synced after %d ms", budget);
    return false;
}

static void worker(void *arg)
{
    unsigned gen = (unsigned)(uintptr_t)arg;
    bool ok = wait_for_clock(gen) && edge_speak_all(gen);
    if (!ok && s_total == 0 && atomic_load(&s_gen) == gen) {
        ESP_LOGW(TAG, "Edge failed before audio; falling back to Google TTS");
        ok = gt_speak_all(gen);
        if (ok) {
            ESP_LOGI(TAG, "Google fallback fetched %u MP3 bytes",
                     (unsigned)s_total);
        }
    }
    if (atomic_load(&s_gen) == gen) {
        if (ok && s_total > 0) {
            atomic_store(&s_state, MUSE_TTS_DONE);
        } else {
            ESP_LOGW(TAG, "speech fetch failed after %u bytes",
                     (unsigned)s_total);
            atomic_store(&s_state, s_total > 0 ? MUSE_TTS_DONE
                                               : MUSE_TTS_FAILED);
        }
    }
    if (atomic_load(&s_gen) == gen) {
        vol_guard_schedule_restore();
    }
    atomic_store(&s_active, false);
    vTaskDelete(NULL);
}

static bool edge_start(const char *text)
{
    if (!text || !text[0] || !ensure_buffers()) {
        return false;
    }
    if (atomic_load(&s_active)) {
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
    vol_guard_begin();
    if (xTaskCreate(worker, "tts_edge", WORKER_STACK,
                    (void *)(uintptr_t)gen, 4, NULL) != pdPASS) {
        ESP_LOGW(TAG, "worker task failed (internal free %u)",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        atomic_store(&s_active, false);
        atomic_store(&s_state, MUSE_TTS_IDLE);
        vol_guard_end();
        return false;
    }
    return true;
}

static size_t edge_read(uint8_t *buf, size_t len)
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
    if (s_vol_saved >= 0 && take) {
        s_read_total += take;
        size_t r = s_read_total > TTS_RAMP_BYTES ? TTS_RAMP_BYTES
                                                 : s_read_total;
        int start = s_vol_saved > TTS_VOL_START ? TTS_VOL_START
                                                : s_vol_saved;
        int vol = start + (s_vol_target - start) * (int)r / TTS_RAMP_BYTES;
        if (vol != s_vol_applied) {
            s_vol_applied = vol;
            muse_audio_set_volume(vol);
        }
    }
    return take;
}

static muse_tts_state_t edge_state(void)
{
    return (muse_tts_state_t)atomic_load(&s_state);
}

static void edge_cancel(void)
{
    atomic_fetch_add(&s_gen, 1);
    atomic_store(&s_state, MUSE_TTS_IDLE);
    if (s_vol_timer) {
        esp_timer_stop(s_vol_timer);
    }
    vol_guard_end();
}

void muse_tts_edge_register(void)
{
    static const muse_tts_provider_t provider = {
        .start = edge_start,
        .read = edge_read,
        .state = edge_state,
        .cancel = edge_cancel,
    };
    muse_tts_set_provider(&provider);
    ESP_LOGI(TAG, "Edge TTS (ko-KR-SunHiNeural) provider registered");
}
