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
 * The Waveshare ESP32-S3-Touch-LCD-3.5-C's OV5640 on 8-bit DVP, through
 * esp_video. The sensor gives UYVY (CbYCrY) only, and the S3 has neither a
 * JPEG encoder nor a PPA, so esp_new_jpeg compresses the frame in software.
 * Pins follow xiaozhi-esp32's board config
 * (main/boards/waveshare/esp32-s3-touch-lcd-3.5); PWDN and RESET are not
 * wired, and SCCB shares the board's I2C bus. The sensor is awake, and
 * esp_video holds its buffers, only while a capture runs.
 */
#include "s3lcd35_camera.h"
#include "camera.h"

#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_jpeg_enc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_video_device.h"
#include "esp_video_init.h"
#include "esp_video_ioctl.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "linux/videodev2.h"
#include "mbedtls/base64.h"
#include "muse_chat.h"
#include "muse_audio.h"
#include "muse_state.h"
#include "muse_voice.h"
#if CONFIG_MUSE_S3LCD35_SDCARD
#include "s3lcd35_sdcard.h"
#endif
#if CONFIG_MUSE_AVATAR_ANIMATIONS
#include "muse_avatar_motion.h"
#endif

static const gpio_num_t DATA[8] = {
    GPIO_NUM_45, GPIO_NUM_47, GPIO_NUM_48, GPIO_NUM_46,
    GPIO_NUM_42, GPIO_NUM_40, GPIO_NUM_39, GPIO_NUM_21,
};
#define VSYNC GPIO_NUM_17
#define DE    GPIO_NUM_18   /* HREF */
#define PCLK  GPIO_NUM_41
#define XCLK  GPIO_NUM_38
/* esp_cam_sensor's OV5640 tables assume a 24 MHz input clock (the DVP
 * format is named "..._24M input"); xiaozhi-esp32 runs this board at
 * 12 MHz with its own sensor setup. Match the tables: 24 MHz. */
#define XCLK_FREQ 24000000

#define BUFFERS       1   /* PSRAM is tight: one 960 KB frame buffer */
#define SETTLE_US     1500000  /* auto exposure and white balance catch up */
#define FRAME_WAIT_S  9        /* whole frames are rare (short RX frames are
                               * dropped in the driver, never delivered), so
                               * one DQBUF must outlast GRAB_LIMIT_US */
#define GRAB_LIMIT_US (SETTLE_US + 7000000)   /* broken frames are intermittent:
                                               * a whole one can take ~11 frames,
                                               * so keep grabbing well past settle */
/* The JPEG has to fit in this: a 380 KB one, about 510 KB as base64, made
 * Muse time out (see mosaico_camera.c). */
#define JPEG_MAX_BYTES (150 * 1024)
/* Output buffer, allocated AFTER the frame buffer: during a voice turn
 * the largest PSRAM block is ~950 KB-1.01 MB and the 960 KB frame buffer
 * nearly fills it, so preallocating the JPEG buffer first (214 KB) made
 * REQBUFS fail, while allocating 214 KB after the frame also failed
 * (only ~192 KB contiguous left). 160 KB fits after the frame with
 * margin, still covers the 150 KB cap plus overshoot detection, and
 * real JPEGs here run 60-92 KB. If even that does not fit, smaller
 * buffers are tried and the acceptance cap shrinks with them. */
#define JPEG_BUF_BYTES (160 * 1024)
static const int QUALITIES[] = { 90, 80, 70, 60, 50, 40, 30, 20, 15, 10 };

static const char *TAG = "s3lcd35.camera";
static i2c_master_bus_handle_t s_bus;
static int s_fd = -1;
static uint8_t *s_buf[BUFFERS];
static size_t s_buf_len[BUFFERS];
static int s_w, s_h;
/* esp_video could not be torn down: its buffers stay. */
static bool s_stuck;

/* Only esp_video_deinit frees the frame buffers. */
static void close_camera(void)
{
    for (int i = 0; i < BUFFERS; i++) {
        if (s_buf[i]) {
            munmap(s_buf[i], s_buf_len[i]);
            s_buf[i] = NULL;
        }
    }
    if (s_fd >= 0) {
        close(s_fd);
        s_fd = -1;
    }
    /* Removing the SCCB device fails while another transaction holds the
     * bus, which the board's own devices share. */
    esp_err_t err = esp_video_deinit();
    for (int i = 0; err == ESP_ERR_INVALID_STATE && i < 20; i++) {
        vTaskDelay(pdMS_TO_TICKS(5));
        err = esp_video_deinit();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_video deinit: %s", esp_err_to_name(err));
        s_stuck = true;
    }
}


/* esp_cam_sensor's OV5640 table targets a dark stable range
 * (0x3a0f/0x3a10 = 0x30/0x28) and AEC/AGC are automatic (0x3503=0),
 * but the sensor is opened fresh per capture, so early frames are
 * underexposed. Raise the AEC stable/fast-zone targets ~50% via SCCB
 * after sensor init; failure is non-fatal. */
static void brighten_aec(void)
{
    i2c_device_config_t c = { .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                              .device_address = 0x3c, .scl_speed_hz = 100000 };
    i2c_master_dev_handle_t dev = NULL;
    if (i2c_master_bus_add_device(s_bus, &c, &dev) != ESP_OK) return;
    static const uint8_t regs[][3] = {
        {0x3a, 0x0f, 0x48}, {0x3a, 0x10, 0x3c},
        {0x3a, 0x1b, 0x48}, {0x3a, 0x1e, 0x3c},
    };
    for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
        i2c_master_transmit(dev, regs[i], 3, 100);
    }
    i2c_master_bus_rm_device(dev);
    ESP_LOGI(TAG, "AEC target raised");
}

static esp_err_t open_camera(int want_w, int want_h)
{
    esp_video_init_dvp_config_t dvp = {
        .sccb_config = { .init_sccb = false, .i2c_handle = s_bus, .freq = 100000 },
        .reset_pin = GPIO_NUM_NC,
        .pwdn_pin = GPIO_NUM_NC,
        .dvp_pin = {
            .data_width = CAM_CTLR_DATA_WIDTH_8,
            .data_io = { DATA[0], DATA[1], DATA[2], DATA[3], DATA[4], DATA[5], DATA[6], DATA[7] },
            .vsync_io = VSYNC,
            .de_io = DE,
            .pclk_io = PCLK,
            .xclk_io = XCLK,
        },
        .xclk_freq = XCLK_FREQ,
    };
    esp_video_init_config_t cfg = { .dvp = &dvp };
    esp_err_t ret = esp_video_init_with_flags(&cfg, ESP_VIDEO_INIT_FLAGS_DVP);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_video init: %s", esp_err_to_name(ret));
        return ret;
    }
    ret = ESP_FAIL;
    /* Without a sensor esp_video_init succeeds but registers no device. */
    s_fd = open(ESP_VIDEO_DVP_DEVICE_NAME, O_RDONLY);
    ESP_GOTO_ON_FALSE(s_fd >= 0, ESP_ERR_NOT_FOUND, fail, TAG, "no camera sensor");
    struct timeval wait = { .tv_sec = FRAME_WAIT_S };
    struct v4l2_format fmt = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE };
    ESP_GOTO_ON_FALSE(ioctl(s_fd, VIDIOC_S_DQBUF_TIMEOUT, &wait) == 0, ESP_FAIL, fail, TAG, "DQBUF timeout");
    ESP_GOTO_ON_FALSE(ioctl(s_fd, VIDIOC_G_FMT, &fmt) == 0, ESP_FAIL, fail, TAG, "G_FMT");
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
    if (want_w > 0 && want_h > 0) {
        fmt.fmt.pix.width = want_w;
        fmt.fmt.pix.height = want_h;
    }
    ESP_GOTO_ON_FALSE(ioctl(s_fd, VIDIOC_S_FMT, &fmt) == 0, ESP_FAIL, fail, TAG, "S_FMT");
    ESP_GOTO_ON_FALSE(fmt.fmt.pix.pixelformat == V4L2_PIX_FMT_YUYV && fmt.fmt.pix.width % 2 == 0,
                      ESP_ERR_NOT_SUPPORTED, fail, TAG, "no YUYV");
    s_w = fmt.fmt.pix.width;
    s_h = fmt.fmt.pix.height;
    struct v4l2_requestbuffers req = {
        .count = BUFFERS, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP,
    };
    ESP_GOTO_ON_FALSE(ioctl(s_fd, VIDIOC_REQBUFS, &req) == 0, ESP_FAIL, fail, TAG, "REQBUFS");
    for (int i = 0; i < BUFFERS; i++) {
        struct v4l2_buffer b = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP, .index = i };
        ESP_GOTO_ON_FALSE(ioctl(s_fd, VIDIOC_QUERYBUF, &b) == 0, ESP_FAIL, fail, TAG, "QUERYBUF");
        /* esp_video's MAP_FAILED is NULL */
        s_buf_len[i] = b.length;
        s_buf[i] = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, s_fd, b.m.offset);
        ESP_GOTO_ON_FALSE(s_buf[i], ESP_ERR_NO_MEM, fail, TAG, "mmap");
    }
    ESP_LOGI(TAG, "%dx%d YUYV", s_w, s_h);
    return ESP_OK;
fail:
    close_camera();
    return ret;
}

/* Two short noise bursts, like a shutter, at the kept-frame moment. */
static void shutter_click(void)
{
    int16_t *pcm = heap_caps_malloc(1600 * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!pcm) {
        return;
    }
    uint32_t rng = 0x12345678;
    for (int i = 0; i < 1600; i++) {
        rng = rng * 1664525 + 1013904223;
        int burst = (i < 240) || (i >= 800 && i < 1040);
        int env = burst ? (240 - (i % 800)) : 0;
        pcm[i] = burst ? (int16_t)(((int)(rng >> 16) - 32768) * env / 240 / 4) : 0;
    }
    muse_audio_write(pcm, 1600);
    muse_audio_write_end();
    free(pcm);
}

/* The first whole frame after SETTLE_US. */
static esp_err_t grab(struct v4l2_buffer *b)
{
    int64_t start = esp_timer_get_time(), until = start + SETTLE_US;
    int whole_frames = 0;
    for (int frames = 0;; frames++) {
        if (ioctl(s_fd, VIDIOC_DQBUF, b) != 0 || esp_timer_get_time() - start > GRAB_LIMIT_US) {
            ESP_LOGW(TAG, "grab gave up after %d frames (%d whole) in %lld ms",
                     frames, whole_frames,
                     (long long)((esp_timer_get_time() - start) / 1000));
            return ESP_ERR_TIMEOUT;
        }
        bool whole = !(b->flags & V4L2_BUF_FLAG_ERROR) && b->bytesused;
        whole_frames += whole ? 1 : 0;
        /* Whole frames are scarce (2 in 9 s on a bad run, both before
         * settle): discarding every one before settle and then waiting
         * for another is how captures timed out with whole frames
         * already seen. Keep the second whole frame whenever it comes;
         * a slightly unsettled exposure beats no photo. */
        if (whole && (esp_timer_get_time() >= until || whole_frames >= 2)) {
            ESP_LOGI(TAG, "kept frame %d after %lld ms", frames,
                     (long long)((esp_timer_get_time() - start) / 1000));
            muse_state_set_hint_for("TAKING A PHOTO", 1200);
            shutter_click();
            return ESP_OK;
        }
        if (ioctl(s_fd, VIDIOC_QBUF, b) != 0) {
            return ESP_FAIL;
        }
    }
}

/* At the first of QUALITIES that fits the cap. esp_new_jpeg wants its
 * input 16-byte aligned, so the frame is copied into an aligned PSRAM
 * buffer first; the JPEG lands in PSRAM too. Internal RAM stays out of it:
 * this board runs with only ~21 KB of it free. */
#define OUT_W 480   /* rotated+scaled: full 600x800 needs a second 960 KB */
#define OUT_H 640   /* buffer, which no longer fits beside the TTS buffers */
static uint8_t *rotate_frame(const uint8_t *yuyv, int out_w, int out_h)
{
    /* esp_new_jpeg rotation only fires for YCbYCr+420 with both sides a
     * multiple of 16 (600 is not), so rotate by hand: YUYV 800x600 ->
     * YUYV 600x800, 90 deg CCW. Output pairs
     * are vertical neighbours in the input; chroma is their average. */
    size_t in_len = (size_t)out_w * out_h * 2;
    uint8_t *rot = heap_caps_aligned_alloc(16, in_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!rot) {
        return NULL;
    }
    for (int oy = 0; oy < out_h; oy++) {
        int ry = oy * s_w / out_h;              /* rotated row = input x from right */
        uint8_t *orow = rot + (size_t)oy * out_w * 2;
        for (int ox = 0; ox < out_w; ox += 2) {
            int rx0 = ox * s_h / out_w;         /* rotated col = input y */
            int rx1 = (ox + 1) * s_h / out_w;
            const uint8_t *a = yuyv + ((size_t)rx0 * s_w + (s_w - 1 - ry)) * 2;
            const uint8_t *b = yuyv + ((size_t)rx1 * s_w + (s_w - 1 - ry)) * 2;
            const uint8_t *pa = a - ((s_w - 1 - ry) % 2) * 2;
            const uint8_t *pb = b - ((s_w - 1 - ry) % 2) * 2;
            uint8_t *o = orow + ox * 2;
            o[0] = a[0];
            o[1] = (uint8_t)((pa[1] + pb[1]) / 2);
            o[2] = b[0];
            o[3] = (uint8_t)((pa[3] + pb[3]) / 2);
        }
    }
    return rot;
}

/* Encode after the camera is closed, so the 960 KB frame buffer is back
 * in the pool before the JPEG buffer is allocated. */
static esp_err_t encode_rotated(uint8_t *rot, int out_w, int out_h, uint8_t **jpeg, uint32_t *len)
{
    size_t in_len = (size_t)out_w * out_h * 2;
    /* esp_new_jpeg does not honour outbuf_size: on device it wrote
     * 103077 bytes into a 96 KB buffer and corrupted the heap. Give
     * it guard space past the size we pass, and detect oversize
     * from out_len instead of trusting the bound. */
    *jpeg = heap_caps_malloc(JPEG_BUF_BYTES + 64 * 1024, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!*jpeg) {
        *jpeg = heap_caps_malloc(JPEG_BUF_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (!*jpeg) {
        return ESP_ERR_NO_MEM;
    }
    esp_err_t err = ESP_ERR_INVALID_SIZE;
    for (int i = 0; i < sizeof(QUALITIES) / sizeof(QUALITIES[0]); i++) {
        jpeg_enc_config_t cfg = DEFAULT_JPEG_ENC_CONFIG();
        cfg.width = out_w;
        cfg.height = out_h;
        cfg.src_type = JPEG_PIXEL_FORMAT_YCbYCr;   /* YUYV */
        cfg.subsampling = JPEG_SUBSAMPLE_422;
        cfg.quality = QUALITIES[i];
        jpeg_enc_handle_t enc = NULL;
        if (jpeg_enc_open(&cfg, &enc) != JPEG_ERR_OK) {
            err = ESP_FAIL;
            break;
        }
        int out_len = 0;
        jpeg_error_t e = jpeg_enc_process(enc, rot, (int)in_len, *jpeg, JPEG_BUF_BYTES, &out_len);
        jpeg_enc_close(enc);
        if (e != JPEG_ERR_OK) {
            ESP_LOGW(TAG, "JPEG encode quality %d: %d (oversize?), retry lower",
                     QUALITIES[i], (int)e);
            err = ESP_ERR_INVALID_SIZE;
            continue;
        }
        *len = out_len;
        ESP_LOGI(TAG, "JPEG quality %d: %u bytes", QUALITIES[i], (unsigned)*len);
        if (*len <= JPEG_MAX_BYTES) {
            err = ESP_OK;
            break;
        }
    }
    return err;
}

/* One rotated output row (same mapping as rotate_frame). */
static void rotate_row(const uint8_t *yuyv, int out_w, int out_h, int oy, uint8_t *orow)
{
    int ry = oy * s_w / out_h;
    for (int ox = 0; ox < out_w; ox += 2) {
        int rx0 = ox * s_h / out_w;
        int rx1 = (ox + 1) * s_h / out_w;
        const uint8_t *a = yuyv + ((size_t)rx0 * s_w + (s_w - 1 - ry)) * 2;
        const uint8_t *b = yuyv + ((size_t)rx1 * s_w + (s_w - 1 - ry)) * 2;
        const uint8_t *pa = a - ((s_w - 1 - ry) % 2) * 2;
        const uint8_t *pb = b - ((s_w - 1 - ry) % 2) * 2;
        uint8_t *o = orow + ox * 2;
        o[0] = a[0];
        o[1] = (uint8_t)((pa[1] + pb[1]) / 2);
        o[2] = b[0];
        o[3] = (uint8_t)((pa[3] + pb[3]) / 2);
    }
}

/* Rotate+encode straight from the frame buffer in encoder blocks, so no
 * second full-frame buffer is needed. The old path allocated a 960 KB
 * (full-res) or 614 KB (480x640 fallback) rotated copy beside the 960 KB
 * frame buffer; during a voice turn only ~645 KB of PSRAM is free and
 * fragmented, so both allocations failed with ESP_ERR_NO_MEM even though
 * the avatar had yielded. Here the extra cost is the JPEG buffer plus
 * one encoder block and one output row. The camera must be stopped
 * (STREAMOFF) but not closed while this runs. */
/* The JPEG buffer is allocated here, after the frame buffer exists
 * (see JPEG_BUF_BYTES): frame first is the only order that works in a
 * voice turn, and the buffer is sized to the ~192 KB contiguous block
 * the frame leaves behind. Ownership of *jpeg passes to the caller. */
static esp_err_t encode_from_frame(const uint8_t *yuyv, int out_w, int out_h,
                                   uint8_t **jpeg, uint32_t *len)
{
    size_t in_len = (size_t)out_w * out_h * 2;
    size_t row_len = (size_t)out_w * 2;
    static const int buf_sizes[] = { JPEG_BUF_BYTES, 128 * 1024, 96 * 1024,
                                     80 * 1024, 64 * 1024, 48 * 1024 };
    int jpeg_cap = 0;
    *jpeg = NULL;
    for (size_t i = 0; i < sizeof(buf_sizes) / sizeof(buf_sizes[0]) && !*jpeg; i++) {
        *jpeg = heap_caps_malloc(buf_sizes[i], MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (*jpeg) {
            jpeg_cap = buf_sizes[i];
        }
    }
    if (!*jpeg) {
        ESP_LOGE(TAG, "encode alloc jpeg failed psram_free=%u largest=%u",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
        return ESP_ERR_NO_MEM;
    }
    /* esp_new_jpeg does not honour outbuf_size: on device a q90
     * encode wrote 103077 bytes into the 96 KB buffer, corrupting
     * heap metadata; the next heap_caps_get_largest_free_block()
     * panicked in tlsf_walk_pool. So the last 16 KB of the
     * allocation is guard space the encoder may spill into, the
     * acceptance cap sits below it, feeding aborts as soon as the
     * cumulative out_len crosses the cap (per-block output is a
     * few KB, well inside the guard), and small buffers start at
     * a lower quality so the first pass is unlikely to spill. */
    int alloc_cap = jpeg_cap;
    jpeg_cap -= 16 * 1024;
    int accept_cap = jpeg_cap;
    if (accept_cap > JPEG_MAX_BYTES) {
        accept_cap = JPEG_MAX_BYTES;
    }
    /* Guard included: a 64 KB alloc accepts 48 KB at q50, a 48 KB
     * alloc accepts 32 KB at q40 (oversize abort steps down to q10).
     * Seen on device: largest=83968 after the frame, so the 96 KB
     * floor still failed; 80 KB fits that block. */
    int q_start = alloc_cap >= JPEG_BUF_BYTES ? 0
                : alloc_cap >= 128 * 1024 ? 1
                : alloc_cap >= 96 * 1024 ? 2
                : alloc_cap >= 80 * 1024 ? 3
                : alloc_cap >= 64 * 1024 ? 4 : 5;
    uint8_t *row = heap_caps_malloc(row_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!row) {
        ESP_LOGE(TAG, "encode alloc row failed psram_free=%u largest=%u",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
        free(*jpeg);
        *jpeg = NULL;
        return ESP_ERR_NO_MEM;
    }
    esp_err_t err = ESP_ERR_INVALID_SIZE;
    for (int i = q_start; i < sizeof(QUALITIES) / sizeof(QUALITIES[0]); i++) {
        jpeg_enc_config_t cfg = DEFAULT_JPEG_ENC_CONFIG();
        cfg.width = out_w;
        cfg.height = out_h;
        cfg.src_type = JPEG_PIXEL_FORMAT_YCbYCr;
        cfg.subsampling = JPEG_SUBSAMPLE_422;
        cfg.quality = QUALITIES[i];
        jpeg_enc_handle_t enc = NULL;
        if (jpeg_enc_open(&cfg, &enc) != JPEG_ERR_OK) {
            err = ESP_FAIL;
            break;
        }
        int block = jpeg_enc_get_block_size(enc);
        /* No heap walk here: this log runs between quality passes,
         * exactly where a spilled encode would have corrupted the
         * heap and turned the diagnostic into the panic. */
        ESP_LOGI(TAG, "block encode %dx%d block=%d cap=%d accept=%d",
                 out_w, out_h, block, jpeg_cap, accept_cap);
        uint8_t *blk = block > 0
            ? heap_caps_aligned_alloc(16, block, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
            : NULL;
        if (!blk) {
            ESP_LOGE(TAG, "block alloc %d failed psram_free=%u largest=%u",
                     block, (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                     (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
            jpeg_enc_close(enc);
            err = ESP_ERR_NO_MEM;
            break;
        }
        /* Feed the rotated image sequentially, generating rows on demand. */
        size_t fed = 0;
        int oy = 0;
        size_t row_off = row_len;   /* forces first row generation */
        jpeg_error_t e = JPEG_ERR_OK;
        int out_len = 0;
        while (fed < in_len) {
            size_t chunk = in_len - fed < (size_t)block ? in_len - fed : (size_t)block;
            size_t filled = 0;
            while (filled < chunk) {
                if (row_off >= row_len) {
                    rotate_row(yuyv, out_w, out_h, oy++, row);
                    row_off = 0;
                }
                size_t n = row_len - row_off < chunk - filled
                         ? row_len - row_off : chunk - filled;
                memcpy(blk + filled, row + row_off, n);
                filled += n;
                row_off += n;
            }
            e = jpeg_enc_process_with_block(enc, blk, (int)chunk, *jpeg,
                                            jpeg_cap, &out_len);
            if (e < JPEG_ERR_OK) {
                break;
            }
            fed += chunk;
            if (out_len > accept_cap && fed < in_len) {
                /* Already over the cap with input left: stop feeding
                 * before the spill reaches past the guard space. */
                ESP_LOGW(TAG, "JPEG oversize abort q%d out=%d cap=%d fed=%u/%u",
                         QUALITIES[i], out_len, accept_cap,
                         (unsigned)fed, (unsigned)in_len);
                e = JPEG_ERR_FAIL;
                break;
            }
        }
        free(blk);
        jpeg_enc_close(enc);
        if (e < JPEG_ERR_OK) {
            /* Output did not fit the buffer at this quality: that is
             * an oversize result, not a dead encoder. Step down. */
            ESP_LOGW(TAG, "JPEG block encode quality %d: %d (oversize?), retry lower",
                     QUALITIES[i], (int)e);
            err = ESP_ERR_INVALID_SIZE;
            continue;
        }
        *len = out_len;
        ESP_LOGI(TAG, "JPEG quality %d: %u bytes (cap %d)", QUALITIES[i],
                 (unsigned)*len, accept_cap);
        if ((int)*len <= accept_cap) {
            err = ESP_OK;
            break;
        }
    }
    free(row);
    if (err != ESP_OK) {
        free(*jpeg);
        *jpeg = NULL;
    }
    return err;
}

static esp_err_t capture_inner(camera_frame_t *out)
{
    if (s_stuck) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (!s_bus) {
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "heap: psram free %u largest %u, internal free %u largest %u",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    /* Frame buffer first (see JPEG_BUF_BYTES). If the 960 KB frame
     * does not fit the largest contiguous block a voice turn leaves
     * (~950 KB worst case), fall back to a 640x480 sensor format
     * (614 KB frame, 480x640 photo) instead of failing outright. */
    esp_err_t open_err = open_camera(0, 0);
    if (open_err != ESP_OK && !s_stuck) {
        ESP_LOGW(TAG, "open 800x600 failed (%s), retry 640x480 psram largest=%u",
                 esp_err_to_name(open_err),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
        open_err = open_camera(640, 480);
    }
    if (open_err != ESP_OK) {
        return open_err;
    }
    brighten_aec();
    /* Muse can ask for a photo at any time: wake the screen and say so. */
    muse_state_set_asleep(false);
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    esp_err_t err = ESP_OK;
    for (int i = 0; i < BUFFERS && err == ESP_OK; i++) {
        struct v4l2_buffer b = { .type = type, .memory = V4L2_MEMORY_MMAP, .index = i };
        err = ioctl(s_fd, VIDIOC_QBUF, &b) == 0 ? ESP_OK : ESP_FAIL;
    }
    int out_w = s_h;   /* 600x800: proven on device with block encode */
    int out_h = s_w;
    bool streaming = err == ESP_OK && ioctl(s_fd, VIDIOC_STREAMON, &type) == 0;
    uint8_t *jpeg = NULL;
    uint32_t len = 0;
    if (!streaming) {
        err = ESP_FAIL;
    } else {
        /* Let AEC/AGC converge in the sensor before grabbing: whole
         * frames are scarce, so the kept one can otherwise be the
         * second frame, taken before exposure settles (dark photos).
         * Frames produced meanwhile are dropped by the driver. */
        vTaskDelay(pdMS_TO_TICKS(1500));
        struct v4l2_buffer b = { .type = type, .memory = V4L2_MEMORY_MMAP };
        err = grab(&b);
        if (ioctl(s_fd, VIDIOC_STREAMOFF, &type) != 0 && ioctl(s_fd, VIDIOC_STREAMOFF, &type) != 0) {
            s_stuck = true;
            err = ESP_ERR_INVALID_RESPONSE;
        }
        if (err == ESP_OK && !s_stuck) {
            /* Encode from the still-mapped frame buffer, block by block;
             * only then close the camera and release the 960 KB. */
            err = encode_from_frame(s_buf[b.index], out_w, out_h, &jpeg, &len);
            if (err != ESP_OK) {
                /* Smaller block encode before the whole-buffer path:
                 * rotate_row scales, so this needs no extra buffer. */
                ESP_LOGW(TAG, "block encode %dx%d failed (%s), retry %dx%d",
                         out_w, out_h, esp_err_to_name(err), OUT_W, OUT_H);
                out_w = OUT_W;
                out_h = OUT_H;
                err = encode_from_frame(s_buf[b.index], out_w, out_h, &jpeg, &len);
            }
            if (err == ESP_FAIL) {
                /* Block API refused: old whole-buffer path as a last
                 * resort (works when PSRAM is plentiful, e.g. PWR). */
                uint8_t *rot = rotate_frame(s_buf[b.index], OUT_W, OUT_H);
                jpeg = NULL;
                if (rot) {
                    out_w = OUT_W;
                    out_h = OUT_H;
                    err = encode_rotated(rot, out_w, out_h, &jpeg, &len);
                    free(rot);
                }
            }
        }
    }
    if (!s_stuck) {
        close_camera();
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "capture failed: %s", esp_err_to_name(err));
        free(jpeg);
        return err;
    }
    *out = (camera_frame_t){ .jpeg = jpeg, .len = len, .width = out_w, .height = out_h, .priv = jpeg };
    return ESP_OK;
}

/* With the TF card mounted, frames arrive short (RX:960000-348000): the
 * SDMMC/FATFS resident internal RAM leaves the DVP bounce-buffer task too
 * little slack and chunks are dropped. Unmount for the capture (unless SD
 * playback/download is in flight) and retry once on a short frame. */
static esp_err_t capture(camera_frame_t *out)
{
#if CONFIG_MUSE_S3LCD35_SDCARD
    bool suspended = s3lcd35_sdcard_suspend_for_capture();
#else
    bool suspended = false;
#endif
    esp_err_t err = ESP_ERR_TIMEOUT;
    for (int attempt = 1; attempt <= 3 && err == ESP_ERR_TIMEOUT; attempt++) {
        if (attempt > 1) {
            ESP_LOGW(TAG, "capture retry %d/3 after timeout (sd_suspended=%d)",
                     attempt, (int)suspended);
            vTaskDelay(pdMS_TO_TICKS(300));
        }
        err = capture_inner(out);
    }
#if CONFIG_MUSE_S3LCD35_SDCARD
    s3lcd35_sdcard_resume_after_capture(suspended);
#endif
    (void)suspended;
    return err;
}

static void release(camera_frame_t *frame)
{
    free(frame->priv);
}

static const camera_driver_t s_driver = {
    .name = "OV5640 (Waveshare ESP32-S3-Touch-LCD-3.5-C)",
    .max_width = 800,
    .max_height = 600,
    .capture = capture,
    .release = release,
};

void s3lcd35_camera_register(i2c_master_bus_handle_t bus)
{
    s_bus = bus;
    if (!s_bus) {
        ESP_LOGW(TAG, "no I2C bus: no camera");
    }
    camera_register(&s_driver);
}

static bool capture_base64(char **jpeg_base64, const char **error)
{
    *jpeg_base64 = NULL;
    camera_frame_t frame;
    esp_err_t err = camera_capture(&frame);
    if (err != ESP_OK) {
        *error = err == ESP_ERR_NO_MEM ? "camera memory allocation failed"
               : err == ESP_ERR_INVALID_STATE ? "camera busy"
               : err == ESP_ERR_NOT_FOUND ? "no camera"
               : err == ESP_ERR_NOT_SUPPORTED ? "camera has no YUYV format"
               : err == ESP_ERR_TIMEOUT ? "camera sent no frame"
               : err == ESP_ERR_INVALID_SIZE ? "frame over 150 KB even at low quality"
               : err == ESP_ERR_INVALID_RESPONSE ? "camera stuck: restart the device"
                                                 : "camera capture failed";
        return false;
    }
    size_t cap = (frame.len + 2) / 3 * 4 + 1, len = 0;
    *jpeg_base64 = heap_caps_malloc(cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (*jpeg_base64 && mbedtls_base64_encode((unsigned char *)*jpeg_base64, cap, &len,
                                              frame.jpeg, frame.len) != 0) {
        free(*jpeg_base64);
        *jpeg_base64 = NULL;
    }
    camera_release(&frame);
    *error = *jpeg_base64 ? NULL : "camera memory allocation failed";
    return *jpeg_base64 != NULL;
}

/* Both capture paths (camera.capture and the PWR photo) come through here.
 * The avatar clip worker holds a 6 KiB internal-RAM stack plus the pack,
 * decoder and frames in PSRAM, and this board's capture allocations sit
 * right at the internal-RAM edge, so stop the worker for the duration;
 * the UI tick restarts it once the yield lifts. The published frame is
 * kept on purpose: dropping it makes the UI fall back to the built-in
 * pixel avatar for the whole capture. Keeping it costs one 192x192
 * RGB565 frame (~73 KiB PSRAM), which the block-encode capture path
 * can afford now that no full-size rotation buffer is allocated. */
/* A camera.capture that lands while a reply is playing (or ending) runs
 * into the TTS path's internal-RAM footprint: the DVP DMA buffer needs an
 * 8,000-byte contiguous internal block, and during playback the largest
 * free block has been seen at 6,144. Defer the command capture until the
 * reply finishes and the block is back, bounded so a stuck turn cannot
 * hold the command forever. The PWR photo does not defer: the user pressed
 * for a photo now, and its own turn starts after the capture. */
static void capture_defer_until_quiet(void)
{
    int64_t start = esp_timer_get_time();
    bool logged = false;
    while (esp_timer_get_time() - start < 20 * 1000000LL) {
        muse_voice_view_t view = muse_voice_call_view();
        bool speaking = view == MUSE_VOICE_VIEW_SPEAKING ||
                        view == MUSE_VOICE_VIEW_ENDING;
        size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
        if (!speaking && largest >= 9000)
            break;
        if (!logged) {
            ESP_LOGI(TAG, "capture deferred: view=%d int_largest=%u",
                     (int)view, (unsigned)largest);
            logged = true;
        }
        vTaskDelay(pdMS_TO_TICKS(250));
    }
    if (logged)
        ESP_LOGI(TAG, "capture defer done after %lld ms (int_largest=%u)",
                 (long long)((esp_timer_get_time() - start) / 1000),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
}

static bool capture_entry(char **jpeg_base64, const char **error, bool defer)
{
    if (defer)
        capture_defer_until_quiet();
    /* Show the capture state for the whole yield, not just at the shutter
     * moment; the kept frame stays behind it instead of the built-in
     * avatar. The shutter refreshes this with a shorter stay. */
    muse_state_set_hint_for("[o] TAKING A PHOTO", 8000);
#if CONFIG_MUSE_AVATAR_ANIMATIONS
    bool stopped = muse_avatar_motion_yield(true);
    /* The worker's stack is reclaimed by the idle task after it deletes
     * itself; give it a moment so the 6 KiB is actually back. */
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_LOGI(TAG, "avatar yielded for capture (stopped=%d frame_kept=1 "
                  "int_free=%u psram_free=%u)",
             (int)stopped,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    bool ok = capture_base64(jpeg_base64, error);
    muse_avatar_motion_yield(false);
    ESP_LOGI(TAG, "avatar yield lifted after capture (ok=%d)", (int)ok);
    return ok;
#else
    return capture_base64(jpeg_base64, error);
#endif
}

bool s3lcd35_camera_capture(char **jpeg_base64, const char **error)
{
    return capture_entry(jpeg_base64, error, true);
}

/* PWR short press: shoot now and send the photo as its own message, instead
 * of waiting for a voice request to round-trip into camera.capture. The
 * photo rides a minimal voice note (the only image path the chat layer
 * has): begin, attach, a spoken "photo", end. */
/* "사진" spoken, 16 kHz mono PCM: the PWR photo note needs speech
 * the ASR accepts, or the turn fails and the photo is dropped. */
static const int16_t PWR_PHOTO_PCM[] = {
    -2,-1,0,-2,-1,-1,-1,-2,-3,-2,0,-1,
    0,0,-1,0,0,0,-1,0,0,0,1,-1,
    -2,0,0,0,0,-1,1,1,1,0,1,1,
    2,2,3,3,3,3,2,2,2,3,1,1,
    1,0,1,2,2,2,0,0,0,-1,0,-1,
    1,1,0,-1,-1,0,1,0,0,-1,0,0,
    -1,-2,-1,0,0,0,0,1,-1,-1,-1,0,
    1,0,0,0,0,0,-1,-1,-1,-1,-2,-1,
    0,0,-2,-1,-1,-1,-1,-1,-1,-1,0,-1,
    0,1,0,0,0,-1,0,-1,-1,0,-1,0,
    0,1,0,0,0,-1,-1,-1,0,0,-1,0,
    0,0,0,-1,0,-1,0,-1,-1,0,-1,0,
    1,0,1,2,1,0,0,0,0,1,0,0,
    0,0,1,0,0,0,1,0,0,0,0,1,
    0,1,0,-1,0,-1,-1,0,0,0,0,1,
    1,0,0,1,1,0,-1,-1,-1,0,0,0,
    0,-1,0,0,0,-1,0,0,1,0,0,1,
    0,0,0,1,1,1,0,-1,0,0,0,0,
    0,0,0,0,0,0,0,-1,0,0,1,1,
    0,0,0,0,-1,-1,0,0,1,0,0,0,
    0,1,-1,-1,0,1,-1,0,-1,0,0,0,
    1,0,0,-1,0,0,-1,0,0,-1,0,1,
    0,0,-1,0,0,-1,0,-1,0,0,0,1,
    0,-1,1,0,0,0,0,0,0,0,0,0,
    0,1,0,0,1,-2,-1,0,-1,1,0,0,
    1,0,0,1,1,1,2,1,1,0,-1,2,
    0,0,0,-2,-1,-1,1,2,2,-1,0,-2,
    -1,-1,-1,0,-1,0,-1,-1,1,0,-1,-1,
    2,1,1,1,0,0,-2,3,1,-2,0,1,
    1,1,0,1,-1,0,0,-1,-2,-2,-1,0,
    2,0,1,1,0,1,-1,-1,4,4,1,0,
    1,1,0,-1,0,1,2,-1,-1,2,0,0,
    -2,2,0,1,3,-1,1,1,1,-2,1,1,
    0,1,0,1,0,-2,0,-2,0,-1,0,0,
    -3,1,3,-2,-3,0,-1,0,1,0,1,-2,
    -3,1,2,-2,-1,1,-1,1,-2,0,-2,-4,
    -1,0,1,-1,-1,0,-4,-2,0,1,-4,0,
    0,-1,4,1,0,-1,1,0,-1,1,1,0,
    -1,-2,1,3,-1,-2,-1,6,3,0,3,1,
    2,3,2,4,4,3,2,-2,1,1,2,-1,
    2,0,1,0,3,5,-2,-2,7,0,-1,0,
    -4,4,-2,2,1,-3,-1,-1,-1,0,1,-2,
    1,2,-4,-2,-5,-5,-6,-3,3,1,-1,3,
    -3,-2,-2,-6,0,-1,-3,0,1,0,2,2,
    0,5,1,6,3,4,9,4,3,12,0,3,
    7,2,5,6,5,7,4,2,-1,3,5,4,
    -2,6,6,-3,-1,-4,-5,0,-8,0,-1,-5,
    -6,-10,-10,-14,-6,-9,-7,-2,-9,-7,-12,-12,
    -12,-14,-11,0,1,-6,1,-3,-5,-9,-10,-3,
    -4,-8,-9,-4,-1,-4,-12,-15,-12,-7,-15,-8,
    1,3,1,-8,-2,4,-1,4,3,8,14,13,
    11,32,7,-1,20,-18,-11,15,-6,33,29,3,
    13,-12,-11,-19,-5,44,20,4,62,-43,-17,20,
    -16,40,48,-7,45,48,-14,44,-9,-23,-17,48,
    -14,12,80,-46,-10,48,-52,13,16,13,-19,49,
    19,4,-23,-41,22,-71,-5,16,-14,22,-13,-28,
    -5,18,-59,-18,18,-71,3,72,-19,54,-16,-28,
    -22,20,22,-76,54,-84,89,-15,24,66,-67,-68,
    4,96,-46,66,0,-6,-37,5,-28,-94,44,-64,
    23,71,24,26,-93,-33,34,-82,101,38,-35,95,
    -100,48,-15,-12,7,14,19,25,-35,-43,-24,-106,
    50,-15,2,-3,16,-170,133,-114,-61,101,-138,99,
    -75,-9,42,-45,42,-32,104,-65,45,31,-48,14,
    -61,69,-139,204,-52,1,-4,38,-65,55,-29,-82,
    186,-221,49,238,-213,132,-83,39,-22,142,-97,135,
    -144,208,-61,-122,208,-96,49,-102,287,-208,179,64,
    -73,59,-4,140,-123,141,-12,-110,88,101,-113,-73,
    188,-271,-104,147,-227,103,8,-71,-100,-71,104,-264,
    12,71,-1,-117,180,-40,161,-115,43,-39,34,119,
    -64,25,163,-178,109,-160,-25,235,-356,156,-8,45,
    -105,31,-153,143,-187,4,198,-301,205,2,-196,92,
    -46,-168,155,-39,19,37,40,147,27,-231,45,215,
    -143,253,-151,162,-168,24,-202,263,-220,2,211,-47,
    115,-131,103,-152,-104,262,-177,115,-112,338,-313,41,
    76,55,-76,-53,203,-73,-7,320,-436,324,146,-335,
    295,12,-51,58,94,-240,283,-196,-415,463,-452,-95,
    178,-326,-16,399,-263,-175,401,-426,457,-246,123,8,
    103,-78,-9,296,12,-75,107,-122,174,213,-359,377,
    -164,45,90,-370,583,-560,311,-197,-219,619,-639,136,
    -1,104,-209,73,-11,-41,212,-286,-36,228,-76,-208,
    405,-384,346,229,-752,517,50,-524,390,-156,-194,238,
    -147,-86,138,-275,-43,192,-383,248,-384,276,-287,45,
    -114,315,-372,230,-12,-279,323,-100,-59,-7,69,103,
    17,96,-223,696,-927,687,63,-526,716,-401,-237,342,
    -291,-36,163,-85,326,-318,40,409,-404,221,131,-52,
    -195,404,17,0,-232,533,-404,155,294,-370,720,-877,
    606,56,-870,1088,-839,108,254,-212,-431,675,-406,-420,
    676,-504,195,165,261,-963,1238,-1223,557,-191,-374,569,
    -245,-39,-93,469,-391,-94,413,-419,299,214,-526,815,
    -614,401,-198,-165,617,-355,-33,243,-504,346,-357,113,
    -364,795,-676,173,578,-604,421,-260,259,-465,565,-175,
    -39,65,388,-507,-40,515,-570,439,-102,267,-16,-248,
    839,-799,334,350,-601,228,664,-927,441,69,-455,-9,
    147,-574,360,-341,-73,273,-732,928,-1066,969,-392,-90,
    269,8,-445,340,-278,24,97,-294,765,-1285,1210,-679,
    1,425,-14,-563,863,-830,567,9,-988,1371,-1046,406,
    -311,1070,-1754,1420,-103,-1577,2291,-1381,193,615,-670,542,
    -1,-989,1599,-908,-285,1033,-492,-261,822,-499,174,-399,
    1036,-1209,-93,1560,-2206,1176,37,-897,949,-577,54,-5,
    -9,9,-241,307,-180,524,-827,641,29,-345,153,514,
    -742,612,123,-425,451,-317,201,-152,109,-56,427,-1019,
    1238,-1046,442,-344,389,5,-1138,1680,-895,-628,1660,-1248,
    108,702,-976,977,-517,-254,1025,-1244,572,707,-1338,785,
    206,-460,-312,1095,-1382,776,124,-769,1196,-1122,1025,-695,
    187,118,-276,339,-320,-214,1304,-1627,1267,-475,-608,1303,
    -1916,1758,-875,28,506,-769,385,185,-449,429,-556,891,
    -1101,683,-118,-359,674,-1002,1306,-822,639,-177,252,-518,
    139,385,-898,723,18,-525,446,18,-196,-191,341,-468,
    445,-325,276,-89,-113,477,-1195,1633,-1654,1158,-601,283,
    154,204,-688,847,-785,242,75,-870,1236,-785,-70,645,
    -808,454,-80,-11,-196,943,-1279,1112,-321,-366,960,-939,
    1150,-1488,1688,-907,-225,1574,-2185,1630,-570,-604,1255,-887,
    -18,907,-1561,1449,-890,505,-798,752,-439,-522,856,-892,
    830,-883,972,-350,-92,585,-588,226,-568,763,-606,66,
    757,-769,-34,580,-740,655,-862,897,-648,356,-287,-38,
    10,29,-525,395,70,-525,1099,-584,-41,534,-265,-561,
    982,-346,-353,860,-633,293,33,-149,-137,-724,1085,-691,
    316,645,-798,373,14,-757,553,373,-1026,490,642,-1108,
    1083,-305,-1170,1682,-1651,993,287,-813,1130,-644,114,-257,
    936,-1657,1885,-1497,857,368,-1054,1746,-2049,1547,-852,448,
    -145,192,430,-1453,2039,-2396,1911,-1047,-189,700,-1030,507,
    -173,204,-470,674,-475,-244,628,-1012,853,-979,464,101,
    -643,1021,-694,930,-968,1050,-554,658,-612,937,-891,354,
    577,-1477,1625,-560,-632,1384,-1219,620,528,-1475,1087,-288,
    287,-1174,2052,-2199,1219,-248,3,-303,749,-379,-647,1780,
    -1817,1217,-6,-1026,1332,-1132,815,-632,527,-632,233,-237,
    186,48,-676,1022,-1218,475,68,-220,-257,543,-211,-868,
    1508,-1424,571,282,-222,-54,744,-851,1136,-936,475,176,
    -517,289,362,-1211,1269,-773,-531,738,-694,-281,1146,-1196,
    1188,-655,-96,687,-1652,1599,-819,-463,1709,-1088,166,545,
    -918,-125,1561,-2465,2158,-527,-1142,2826,-3030,2483,-1097,28,
    289,-212,279,576,-807,407,-462,610,-1621,1568,-249,-773,
    1154,-48,-682,963,-72,-1245,1103,-81,-1283,1985,-2452,2621,
    -2248,1116,959,-2225,2735,-2366,1839,-1453,737,188,-98,-1053,
    2577,-3269,2233,-718,-1015,1445,-582,-32,84,1006,-1634,822,
    498,-1526,451,885,-2077,1077,-26,-754,71,697,-971,784,
    -486,690,-554,-64,1163,-1536,1487,-793,-587,1348,-1453,1017,
    320,-332,-909,2693,-3354,2293,-118,-1796,2316,-2437,1736,-388,
    -913,2163,-2528,1293,407,-1633,2352,-1387,588,627,-478,116,
    115,-9,-1492,2122,-1651,508,757,-927,814,-1238,1640,-1037,
    103,340,184,-680,847,-323,-22,770,-687,-234,1431,-2568,
    3046,-1667,-323,1086,-800,259,-1389,1760,-907,-675,948,1344,
    -3726,4213,-1944,-811,1365,38,-1285,969,409,-653,-10,570,
    -501,-821,2063,-1879,199,768,-656,931,-1628,1844,-1463,700,
    -508,54,383,-834,509,-661,-465,1328,-1036,537,194,-818,
    1834,-1978,842,124,195,-1355,1708,-1012,523,-706,1087,-110,
    -1053,2867,-2427,1293,672,-1518,170,-135,754,-1418,168,1591,
    -3121,2262,-178,-2103,2351,-1995,32,1551,-1576,801,950,-1790,
    1986,-2060,1178,136,-2043,2813,-1770,79,1768,-2655,1236,1059,
    -3048,3135,-1977,969,1734,-4507,5684,-3590,396,2126,-2575,2331,
    -2273,1908,-1917,1292,-400,-486,-320,957,-41,-1271,2203,-1604,
    -410,1517,-1248,-313,1985,-1412,-789,2903,-2590,809,701,-1289,
    1120,-985,2424,-4531,5039,-4075,1864,-900,1206,163,-1558,2986,
    -3293,1943,-978,414,-861,809,223,-1949,2629,-2627,959,278,
    -873,167,1492,-2705,2727,-1535,-1246,3534,-3740,1665,648,-2412,
    3041,-2250,657,1551,-2371,2226,37,-477,1808,-1722,536,354,
    -1346,457,990,-2018,2828,-2078,1631,-217,-317,898,219,-1453,
    2674,-2735,1785,317,-1715,2792,-3246,2157,-1370,-511,1546,-1837,
    754,-993,1165,-1524,176,1247,-2081,1126,-27,-345,-247,1874,
    -3060,2506,169,-1182,2114,-1361,1820,-1340,1211,-173,-1010,2440,
    -3493,4045,-3754,2034,-690,-1350,2180,-1601,696,-692,640,-2056,
    2688,-3512,1880,173,-1302,572,478,-28,-891,737,914,-2884,
    3456,-3624,1735,-327,-1779,50,-480,217,-1262,2151,-2439,1575,
    774,-990,926,-423,1256,-1131,1072,533,60,65,-135,1619,
    -3129,3806,-2304,299,1652,-1742,-194,1297,-1230,-672,1547,-1953,
    814,-798,350,-411,145,-627,-524,1367,-48,-780,761,1809,
    -2659,2300,-172,-2380,3909,-4178,2062,1147,-354,1137,-825,-136,
    -420,-1430,1912,-647,8,2116,-2505,874,-376,218,-2353,762,
    714,-1943,2618,-636,-627,1121,-1526,323,2335,-1418,1602,-381,
    -1491,1320,345,-290,239,-199,-324,800,-427,106,-41,-985,
    864,-1943,2521,-51,-948,359,-512,961,-489,438,-272,-139,
    436,-1133,1111,868,-262,-806,1541,-491,846,1580,-1976,1999,
    -425,-896,1811,-915,270,-306,-140,1161,-1033,77,-374,-758,
    150,-1543,735,769,-287,-412,-801,1230,-2435,491,566,-1372,
    1402,240,-861,1948,-1083,-419,-373,321,443,770,99,321,
    621,-1917,277,1143,-1389,17,1318,-1343,-686,1347,-2825,1205,
    -336,-1549,991,245,269,-719,761,-843,579,212,-211,665,
    -261,-449,-329,1682,-790,-1158,1114,-1367,-1478,1972,-565,-624,
    3272,-3106,737,1143,-3043,-1555,265,-1283,-163,1700,-821,968,
    -504,-821,354,141,1564,-1527,2122,-632,4,753,-851,695,
    -1127,1020,-1757,1723,-1066,-853,364,-1974,-147,-675,-334,-757,
    1559,410,1230,1195,-832,-912,223,-1158,-265,889,-434,-1331,
    1136,-490,12,556,-237,-238,2063,798,162,2798,-857,-230,
    70,29,188,771,977,-364,691,713,-1326,420,989,-615,
    -55,1772,-597,635,470,-1241,-736,-1289,172,-598,1076,-221,
    -309,-113,-211,59,-741,1099,-1257,136,389,1227,549,946,
    -589,-425,251,-674,1140,533,345,531,449,262,54,-95,
    -1106,-337,-155,451,438,1,-809,-955,26,132,1004,705,
    109,365,426,737,100,-137,-436,-1122,65,712,807,216,
    206,960,188,481,-195,-633,-851,-256,169,788,873,-691,
    -895,-669,-131,-605,-681,-405,-359,-296,-340,1259,107,20,
    -356,-558,-242,246,425,315,944,587,13,-259,344,-767,
    -624,7,327,1013,272,15,-285,-1334,-952,-242,-634,-45,
    282,118,71,214,-310,-272,-589,-409,192,1008,1188,-306,
    451,-612,-317,-631,601,877,265,-133,-468,9,-63,-275,
    -434,129,2,-189,583,1103,527,-323,-1116,-230,-744,-152,
    709,266,427,-199,-291,-1242,-58,-256,-41,532,372,692,
    -314,-330,-1345,-192,-181,-293,807,10,18,-1281,-679,189,
    312,-507,-810,-406,-789,-847,-84,415,-221,-1234,-232,360,
    315,-109,-655,430,-33,-208,-200,198,-516,-568,-150,240,
    469,-936,-326,757,844,387,409,778,-454,-988,-225,438,
    1010,534,600,1378,1132,106,-948,-625,-1013,-992,302,1815,
    1404,553,-173,-430,232,-185,-325,607,-304,-172,-262,684,
    605,55,-469,-546,265,187,1321,630,356,68,-856,-1177,
    -1597,-834,-843,617,735,1890,991,-201,-1050,-189,693,12,
    104,1058,917,229,578,568,-458,-1571,-1647,-102,1368,1314,
    606,305,-1255,-2049,-1742,-44,1304,1381,1691,1798,137,-1127,
    -1178,-398,68,384,1537,114,729,-150,-165,-138,-1603,-2464,
    -2384,-13,242,919,264,347,-601,-1073,1063,1749,809,-1479,
    -967,-820,-88,-898,-706,1092,-138,742,1597,2459,1483,-621,
    -1700,-1722,-626,-470,1,776,1854,545,208,892,606,-447,
    -863,-852,266,833,298,-445,561,17,379,1726,3145,1992,
    -1854,-2281,-2500,-1655,-1982,-892,330,117,-291,547,2305,750,
    -321,-660,225,563,-227,734,1068,430,-1391,-1293,351,-125,
    -1208,339,1458,-1297,-1943,-884,-316,-1226,-2387,-926,3650,3676,
    1425,1595,-28,-1907,-4709,-3928,-1289,1085,1258,3016,2247,1901,
    724,-527,-791,-1641,-1513,-3031,212,2070,2165,14,-2252,-2737,
    -495,1493,2343,3232,463,-862,-1718,-1117,-1895,-1250,1099,907,
    817,1472,2034,814,-391,-1211,-1686,-1642,-1666,607,2356,1885,
    2509,950,-1658,-3312,-3564,-1196,943,817,3073,2731,706,-1185,
    -628,801,987,2160,1953,1010,989,-1177,-2514,-1974,-2714,-3623,
    -2523,-172,2222,3047,1517,1250,-806,-255,1504,313,393,-495,
    -849,-985,993,3553,1092,47,-212,-1946,-2384,-1478,-1262,-1974,
    -971,-713,517,597,2138,2135,1153,836,-933,373,533,405,
    -3300,-2874,-2105,-1503,777,1514,2994,603,276,496,1501,551,
    -84,-1475,-1684,-1247,1231,4651,3414,-1414,-5532,-5594,-4443,-1887,
    2712,5322,2830,1510,2512,2437,720,-90,-1987,-2795,-4139,-1321,
    872,2559,2225,-431,-1890,-3113,-1526,1542,2991,1224,757,-720,
    1227,-1047,-426,1255,306,-289,-956,1006,1822,1559,-809,-1256,
    -1629,-396,405,-201,1819,1387,365,2586,1870,-406,-3629,-4994,
    -5491,-2562,433,2522,3579,1992,650,-1623,-2188,-904,-702,-181,
    1419,3440,2183,2894,1304,-2574,-3607,-4296,-2851,-351,3793,4908,
    2640,-106,-2793,-2720,-3431,-1368,302,1183,606,3561,4668,3451,
    1720,-1354,-745,-3140,-4495,-1666,2063,1808,1370,1356,1850,-869,
    12,-665,-1578,1443,621,-286,172,2063,-267,-1442,-519,-492,
    523,1739,2988,1280,-1072,-2377,-5900,-5055,-4,3532,3742,5015,
    4345,-691,-2413,-4997,-2122,-1898,-2510,-2221,1247,4310,1014,-70,
    1613,690,-2398,-2572,-3038,-552,933,1275,466,1224,-446,-695,
    808,2799,-346,-488,-1073,-4238,-4949,-2467,2348,283,2153,2552,
    3071,2530,2225,-673,-2459,-2402,-4662,-3801,425,1919,330,-163,
    1907,1620,-784,29,-566,-1490,-2291,-1239,918,2722,1460,235,
    -522,112,-851,-643,71,375,178,342,1609,2682,1501,-520,
    -582,590,402,329,1081,-857,-1126,-2638,-2800,-781,2989,3694,
    3565,3942,2382,1289,-1948,-4348,-4849,-1470,692,2552,2872,2101,
    958,-2284,-2593,-975,1069,1144,910,354,-183,31,403,-133,
    -206,-752,-2006,-535,307,-564,-70,-1534,-177,2764,3789,2871,
    2309,-1264,-2697,-2745,-555,225,-1460,-1853,-352,2667,2514,3180,
    2608,-337,-1099,-1710,-1292,2145,2045,-1067,-3870,-4122,-2683,-25,
    1153,2726,3365,2391,4240,3340,1735,-1043,-4425,-3867,-896,2070,
    1564,885,1677,484,-611,-295,-629,-1324,-1194,-2695,-1079,2402,
    1701,-1794,-1875,-3535,-5086,-2694,612,4304,3814,2236,-995,-4087,
    -5163,-6713,-4920,-1397,356,1556,3105,2352,-130,-2379,-2608,-2818,
    -3183,-2006,1123,1993,544,-1536,-3226,-2426,-947,732,1084,2438,
    435,88,2051,3868,1815,-720,-4685,-5205,-3091,-356,3083,2834,
    2712,1066,965,2077,4510,3184,1269,-3067,-2571,-864,3663,4730,
    2721,812,-1884,-2826,-444,3926,3994,2168,-810,-78,2953,3884,
    5494,4397,862,-1358,-4666,-2536,860,1948,630,40,-2585,-1611,
    1910,3246,6172,5146,1396,-196,-275,-955,-731,-1441,-3803,-2993,
    -1999,-227,3147,4020,3073,531,-1723,-2608,-2387,-1833,-663,2081,
    1781,627,-1194,-2570,-4633,-3404,-2392,-1660,-556,-176,-180,550,
    86,-1326,-527,-667,-1062,-1855,-1749,-3968,-2432,-1589,-1308,337,
    180,-1635,-2096,45,818,1190,388,-2873,-4047,-3292,485,1000,
    1478,673,-3089,-3447,547,3150,3934,3716,-240,-5089,-3586,-3343,
    -340,2185,973,-1686,-1140,2263,3209,4167,4389,2575,-941,-1537,
    -1806,29,2218,2687,663,955,316,359,1351,3524,3470,2690,
    2298,601,1155,1519,2887,2565,1128,1119,1141,1605,3019,1366,
    855,553,1478,2602,3178,3663,1877,252,-1327,491,827,-103,
    -1473,-3380,-3200,-3482,-2436,-1443,-545,132,436,532,546,884,
    -2541,-3642,-4086,-4875,-3476,-1666,-1289,-2039,-2506,-1277,-1765,-431,
    645,-2170,-1956,-2004,-2526,-2068,-1243,-3094,-3395,-3081,-3190,-1618,
    -193,2076,1550,64,-1487,-1691,-1888,-774,994,1335,353,-1376,
    -2323,-1354,-157,-1584,-250,-1844,-2844,-1295,618,1238,3511,3242,
    1931,648,-1022,-1064,-1301,-279,-1539,-1267,789,2741,3721,4677,
    4211,3013,2301,3212,1896,2580,2550,-392,-1131,-204,1663,3826,
    6091,4638,6661,5283,2121,243,-76,49,485,2656,3099,5264,
    5134,4202,3652,2838,1268,633,-77,375,-314,-25,-247,-2237,
    -2390,-1856,-1535,-181,1949,-710,-1464,-2810,-4820,-5019,-4226,-5249,
    -5184,-2061,-1310,764,2037,349,-1169,-2473,-3233,-3715,-3569,-2361,
    -2074,-1522,-1009,-1130,-1655,-2453,-3686,-3466,-3058,-4093,-2345,-703,
    -288,1799,1518,1320,429,-803,-2676,-2710,-2133,-2838,-1360,-683,
    214,-1175,-391,396,-608,213,-354,-108,-576,-455,-593,-1520,
    -1404,-1438,-2077,869,1972,2239,2266,2392,2285,2009,4375,4319,
    3362,2802,2973,2783,5096,7046,6154,6737,5252,2641,3559,3206,
    3871,3721,2516,2004,1899,1984,872,-431,-2291,-2631,-2507,-795,
    1053,1122,1900,772,-653,-1843,-2830,-2718,-1836,-1853,-2466,-1678,
    -1510,-1958,-1394,-845,-1027,-2081,-3408,-3725,-2839,-2163,-2495,-2875,
    -3233,-2605,-2077,-1671,-1522,-1531,-2746,-3537,-2997,-1861,-1184,-812,
    -625,-1144,-995,-845,-1310,-1011,-1489,-2462,-1975,-1543,-788,-88,
    -485,-966,-1124,-721,-201,194,-311,-140,275,-219,664,1527,
    1329,590,279,742,1697,3185,3678,3769,3508,2537,1035,1436,
    3198,4562,4597,6599,6915,5426,7356,9376,10424,10621,10566,7159,
    4714,3863,2185,461,-287,-3935,-5381,-4820,-4280,-3176,-1868,-1113,
    -2432,-1994,-516,446,812,550,-1440,-3304,-4143,-3532,-2773,-1471,
    -1662,-2027,-2520,-2779,-2477,-2435,-2763,-3513,-3595,-3854,-3683,-2914,
    -2678,-3036,-3095,-2812,-2567,-2376,-1160,-845,-1576,-2001,-1859,-2374,
    -2529,-2198,-1721,-1713,-1945,-1544,-1984,-1636,-1392,-1557,-1541,-1358,
    -838,-396,-701,51,-828,-889,-573,-718,522,780,544,81,
    1212,1537,2093,3122,1872,1108,1134,935,1086,2450,3253,2933,
    4838,5446,6227,7013,8368,9065,8560,12946,13398,11984,11746,8582,
    3230,-2097,-4491,-9304,-9951,-9311,-9002,-5786,-2498,101,1462,2842,
    2877,587,-434,-1455,-2208,-2054,-1434,-1071,-1306,-611,-982,-1407,
    -1754,-2491,-3253,-3574,-3531,-3547,-3252,-2887,-2821,-2775,-2724,-2528,
    -2136,-1790,-1920,-1820,-1593,-1556,-1740,-1899,-2300,-2521,-2424,-1892,
    -1600,-1986,-2003,-2639,-3219,-2884,-2371,-1967,-1717,-1443,-1264,-927,
    -553,-335,-373,-425,-557,-316,521,1181,1725,2067,2396,2342,
    1984,2199,2360,2376,2879,2884,3708,4175,4567,4491,4615,6312,
    6664,9331,11626,13031,15588,16410,17263,16239,12094,4700,-3642,-9977,
    -15733,-17913,-17757,-16178,-11658,-5965,-85,5142,8168,7926,5250,2676,
    -283,-1912,-2687,-2391,-1568,-816,534,835,569,-633,-3186,-5401,
    -6813,-7903,-7418,-5724,-3760,-2037,-1017,-917,-1142,-1347,-1793,-2165,
    -2869,-3574,-3860,-3646,-2700,-1980,-1939,-1939,-2444,-3040,-3231,-2922,
    -2945,-2979,-2753,-2364,-1688,-970,-813,-1246,-1677,-2345,-2528,-2116,
    -969,-110,545,1776,2404,3464,3751,3901,3918,3485,4061,3654,
    4220,4568,4750,5471,4858,5796,6845,8765,12394,16079,20992,23393,
    25242,23778,10951,-1900,-15499,-26029,-28402,-27278,-23807,-15597,-6636,2599,
    10628,18223,17940,13097,6159,-79,-4807,-6135,-3607,-1191,1457,2176,
    2809,2159,528,-1973,-6418,-10495,-13616,-13677,-10738,-6505,-2071,519,
    2566,3003,2653,2209,1255,149,-1331,-2436,-3117,-2901,-2581,-2998,
    -3785,-5493,-7319,-7764,-6725,-4746,-2456,-53,1513,1902,1878,1018,
    -632,-2219,-4069,-5259,-5422,-4561,-2931,-985,1019,2449,4066,4994,
    5460,6000,6230,5663,5139,5121,5066,4767,4784,5569,6051,6809,
    8007,11062,15999,21859,27256,23788,11887,1424,-10670,-23477,-26367,-27905,
    -23953,-17318,-8547,1799,11370,19334,18135,13373,7335,-1666,-6740,-6383,
    -2570,1576,5112,6775,6090,4471,1165,-3426,-8623,-15103,-19821,-18776,
    -13225,-6312,296,4351,4908,4553,3549,2581,1706,278,-1459,-2303,
    -1416,-14,639,46,-2587,-6545,-9906,-11661,-11724,-9721,-6322,-3161,
    -518,1375,2875,3151,2077,71,-2521,-4355,-5199,-4654,-2837,-1308,
    3,1338,2373,3302,3777,4409,4680,4815,5381,6127,6480,7012,
    7093,7214,7172,8253,10142,11766,15599,19449,20208,21064,13638,-2501,
    -13824,-22651,-27657,-25217,-20267,-12731,-3714,2531,9268,14430,15643,9918,
    2139,-1479,-4857,-3498,1569,6363,9449,9011,7011,3073,-1260,-6267,
    -12681,-17159,-19691,-17354,-11145,-3554,3315,5773,5685,3636,1363,89,
    -537,59,335,1489,2709,3576,4410,3005,-1487,-7327,-12788,-15190,
    -14784,-11862,-7380,-3047,988,3443,4934,4530,2851,93,-3015,-5344,
    -5623,-4533,-2298,-385,575,809,352,358,222,1194,1942,3255,
    5455,7500,8821,9003,7734,6294,4890,4869,5605,7551,10581,15831,
    19476,24656,23447,12209,-498,-13832,-23816,-28807,-27187,-21920,-15091,-5937,
    1366,10387,15709,13917,9868,3741,-1510,-4247,-1241,4238,8369,10603,
    9435,7354,3194,-1128,-6219,-12659,-17361,-19677,-17263,-11038,-4393,1552,
    3629,3338,2003,160,-404,-284,914,2745,4247,6920,8412,7965,
    5284,-869,-8213,-14383,-17054,-16900,-13996,-9391,-5530,-1952,766,2216,
    2644,1280,-471,-2276,-3525,-2877,-1461,-57,514,530,402,-335,
    -7,540,1406,3019,4198,5966,7199,7601,7607,6108,4879,3899,
    4336,7048,10162,13236,17895,21648,20991,21773,15544,305,-14817,-24985,
    -28335,-26324,-20316,-10921,-3375,2762,6807,10492,11583,6712,1614,-3294,
    -4755,-1740,3745,9877,13738,13356,10051,4537,-1417,-7500,-12441,-15875,
    -17543,-16059,-12032,-5913,-451,2184,2388,324,-1742,-2815,-2540,-530,
    1881,4794,7034,8430,8495,6083,1797,-3872,-9039,-12828,-14057,-12736,
    -10285,-7434,-5208,-3743,-2752,-2658,-2734,-3125,-3087,-2286,-1107,657,
    1808,2532,2031,958,-216,-1125,-1073,-264,1698,3729,5273,6687,
    7422,7640,6689,5820,4920,4125,5896,7785,9849,14183,17456,19592,
    21379,20278,10991,-4164,-13070,-21995,-23483,-20249,-17413,-8767,-4412,-398,
    4589,5685,3643,-1694,-3625,-4602,-3063,3131,8574,13666,14919,12804,
    10611,5675,527,-4758,-9266,-11918,-12384,-10859,-8511,-5519,-4127,-5110,
    -6584,-7847,-8017,-6692,-3916,-160,3464,7069,9660,10572,9820,7142,
    2410,-2250,-5735,-7944,-8527,-7783,-6584,-5864,-5983,-6286,-6728,-7441,
    -7731,-7146,-6214,-4289,-1793,159,1762,2225,2410,1561,1556,870,
    1128,1924,2321,3553,4804,4950,6131,6668,7398,7334,7166,6477,
    6177,7005,8764,11257,15105,16930,18468,21415,12010,720,-7646,-15502,
    -18805,-17982,-14427,-9935,-5076,-3495,98,3084,-768,-4141,-7599,-7621,
    -4424,172,7367,12199,14533,14407,11490,9337,4484,-786,-5617,-7941,
    -7697,-7226,-5188,-3290,-3104,-5213,-8413,-10782,-12043,-11786,-9619,-5688,
    -878,3149,5929,7930,8214,6612,4037,1202,-969,-2013,-2293,-1278,
    -729,-1063,-2798,-5554,-7639,-9227,-10900,-10934,-9472,-7550,-5340,-2924,
    -1085,-499,-484,-454,207,1995,2906,4658,5676,6082,6415,5394,
    5146,5866,5488,6299,6734,7305,9068,7957,9415,10529,11796,13532,
    16686,19240,18450,10448,-2115,-7025,-13868,-16615,-13959,-13506,-8431,-6206,
    -5387,-151,36,-4410,-8913,-11345,-10100,-6218,-1172,5093,10832,11334,
    11676,11774,10130,7386,2267,-1736,-2113,-2147,-1464,-104,879,-1050,
    -4644,-7922,-10282,-11921,-13175,-12715,-9973,-6085,-2080,975,3643,4109,
    2305,836,240,0,142,668,2242,3861,3819,2552,-142,-3594,
    -6753,-8724,-9409,-8417,-7610,-6985,-6126,-5302,-4628,-4050,-3830,-3594,
    -2576,-838,1787,4005,4974,5036,4175,4317,4441,5221,5989,6697,
    7297,8343,10228,11414,11349,11698,13503,16588,17483,17446,14177,10918,
    4011,-6689,-6630,-7418,-11543,-6798,-8999,-5887,-2746,-6455,-6435,-6721,
    -11175,-15153,-13248,-9611,-6234,-2603,788,5565,6821,6881,7592,7676,
    6444,3102,2461,3768,5388,5622,5432,6185,4480,1336,-1854,-4057,
    -5684,-8583,-9875,-9251,-7402,-6419,-6587,-6067,-5887,-5934,-7395,-7415,
    -5240,-4456,-3537,-1500,437,2099,2054,1401,1201,603,-555,-1313,
    -940,-650,-927,-1512,-1216,-936,-1400,-1577,-1453,-662,-36,-133,
    622,1025,996,553,393,831,1225,1353,1665,2846,3886,5096,
    6472,7586,8707,9721,11213,12723,15396,14784,10878,9386,5642,2078,
    1035,141,1002,1033,52,856,1551,224,-2704,-5255,-7829,-10340,
    -11202,-10230,-8061,-6699,-5977,-5193,-4095,-3261,-3688,-3708,-3214,-3322,
    -3066,-1667,752,2483,3247,3547,3649,3202,2117,971,511,215,
    -428,-569,-29,527,670,504,404,-52,-825,-1541,-1862,-2104,
    -1944,-1776,-1384,-450,-150,-111,-190,-518,-966,-1580,-1837,-1836,
    -1783,-1463,-1092,-485,-19,53,-68,-313,-503,-847,-932,-809,
    -816,-783,-868,-971,-1174,-1303,-1577,-2071,-2149,-2258,-2353,-2082,
    -1606,-1367,-1032,-636,-184,265,687,1172,1765,2242,2822,3269,
    3773,4324,4353,4356,4255,4019,3912,3466,3240,3176,3017,3003,
    2873,2843,2645,2368,2215,2072,1837,1891,1825,1951,2035,2056,
    2029,1820,1589,1033,576,143,-304,-582,-902,-1184,-1560,-1837,
    -2072,-2462,-2609,-2892,-3034,-3167,-3241,-3185,-3183,-3033,-3088,-3057,
    -2930,-2984,-2963,-3042,-3072,-3084,-3196,-3190,-3208,-3138,-3124,-3072,
    -2738,-2302,-1850,-1406,-923,-616,-362,-7,306,688,943,1034,
    1134,1315,1390,1346,1334,1126,845,676,515,480,404,222,
    52,-99,-206,-289,-190,-78,99,292,550,887,1111,1299,
    1391,1432,1473,1491,1718,1944,2224,2462,2575,2658,2691,2642,
    2645,2699,2771,2895,3073,3253,3436,3544,3622,3595,3446,3172,
    2853,2538,2168,1846,1507,1136,672,220,-160,-539,-904,-1274,
    -1581,-1867,-2045,-2177,-2281,-2333,-2394,-2449,-2500,-2595,-2724,-2773,
    -2805,-2911,-2943,-2950,-2953,-2926,-2940,-2919,-2936,-2957,-2974,-3007,
    -2933,-2847,-2733,-2541,-2272,-2003,-1752,-1439,-1116,-708,-399,-42,
    293,502,754,899,1099,1238,1218,1200,1174,1047,943,816,
    752,586,363,178,23,-35,-60,-84,-47,17,91,130,
    218,247,197,182,144,115,141,206,310,478,638,845,
    1005,1154,1247,1322,1368,1468,1564,1607,1727,1803,1884,1952,
    1940,1859,1750,1571,1514,1524,1622,1708,1771,1858,1837,1873,
    1871,1817,1756,1663,1569,1474,1363,1357,1281,1173,1112,911,
    648,281,-150,-568,-964,-1254,-1487,-1689,-1848,-1973,-2071,-2183,
    -2333,-2556,-2792,-3058,-3157,-3176,-3127,-2993,-2807,-2569,-2383,-2146,
    -1938,-1821,-1717,-1647,-1519,-1339,-1143,-951,-791,-698,-634,-577,
    -579,-555,-507,-431,-327,-132,7,124,176,222,206,192,
    240,293,370,477,628,777,833,863,867,825,747,662,
    627,579,623,541,453,432,279,194,90,17,-22,-9,
    8,58,113,130,118,28,43,5,-110,-38,-33,37,
    110,246,397,516,646,723,892,1076,1190,1437,1640,1882,
    2091,2319,2525,2642,2730,2790,2745,2685,2550,2389,2228,2036,
    1781,1474,1194,900,610,379,186,-52,-249,-424,-664,-873,
    -1009,-1216,-1327,-1434,-1506,-1514,-1536,-1565,-1539,-1507,-1598,-1584,
    -1608,-1646,-1689,-1741,-1711,-1690,-1633,-1549,-1484,-1444,-1322,-1284,
    -1220,-1034,-1026,-918,-845,-789,-707,-638,-591,-539,-462,-438,
    -409,-361,-257,-215,-150,-47,31,161,300,385,447,477,
    388,373,423,399,389,388,282,190,114,71,-352,-379,
    -617,-1114,-1346,-1081,-742,-1922,-1176,-1121,-1506,-706,-348,-815,
    -305,58,-379,142,471,465,623,623,644,617,508,356,
    332,342,193,132,430,666,389,388,616,535,548,867,
    962,1010,1219,1300,1310,1426,1574,1428,1458,1543,1543,1639,
    1576,1652,1646,1526,1559,1496,1599,1618,1530,1596,1524,1486,
    1395,1261,1120,969,842,539,441,217,-7,-162,-407,-541,
    -642,-824,-949,-974,-1136,-1150,-1200,-1193,-1053,-996,-895,-912,
    -682,-825,-837,-609,-1064,-766,-928,-1234,-607,-1392,-1284,-540,
    -2157,-831,-1356,-1474,-1401,-922,-1603,-1569,-492,-2168,-797,-675,
    -1409,-1210,312,-1809,-285,-325,-874,-427,-335,-190,-1032,424,
    -777,-468,-7,-580,-100,489,-715,1218,-144,212,1075,-409,
    694,705,-574,852,470,-681,1329,-419,594,100,438,-175,
    332,-172,237,72,-421,647,-412,231,479,143,128,796,
    36,535,329,240,938,-487,1401,-827,693,413,-1197,1348,
    -874,63,388,156,-124,683,1002,-593,1165,715,-508,1498,
    335,849,1392,513,2191,511,1158,2067,355,1269,2138,29,
    2002,1609,684,1451,1561,936,1231,1033,1142,1029,979,1126,
    586,874,321,601,351,-306,887,-1302,777,-926,-272,861,
    -2102,1092,-1138,-339,-381,-365,-1351,-45,-331,-1624,396,-1726,
    208,-891,-1421,215,-1981,-629,-1083,-1180,-1434,-648,-1468,-1211,
    -619,-1346,-1314,-361,-2118,27,-2084,-1252,-645,-1822,-1378,-1016,
    -308,-1761,-625,-691,-541,-1307,224,-147,-1246,570,-412,96,
    -1480,1693,-1606,-457,1005,-553,-618,334,-34,-819,731,1158,
    -1350,234,1625,-2148,1234,234,-16,-438,2482,-1446,91,2642,
    -2507,471,699,-1018,-639,3369,-3088,3217,-396,-714,1763,-893,
    801,-298,-17,-1117,2103,-1426,-290,2203,-1339,1186,-732,-612,
    1149,-75,-921,1768,-931,448,1130,-791,363,1164,-900,984,
    -281,100,1757,-776,972,872,365,1546,-905,3020,-1335,3030,
    3,1253,3439,-1604,4035,119,1755,-459,3234,-957,974,2126,
    1102,-1349,4089,-1925,2095,655,181,753,1211,614,-516,2001,
    -168,-923,2075,-398,-1475,2536,-2206,879,-554,382,-1661,1034,
    -1958,765,-1938,-532,-324,-2088,-11,-2005,-886,-2072,1389,-3661,
    547,-1054,-2611,1498,-3194,-165,-1240,-1140,-1108,-2842,3091,-4994,
    1151,688,-3907,1104,-956,-2158,1228,-1372,-672,591,-1454,-18,
    885,-1297,-2439,3727,-5137,2269,-299,-1970,2690,-4895,6340,-6416,
    3863,-1375,-45,-1344,1844,-1232,-144,2259,-392,-1927,4485,-3509,
    1710,571,-1130,3132,-2852,3699,-3480,2369,-976,-260,-562,2008,
    -5141,5710,-3977,1204,331,118,548,-299,512,1132,-926,1105,
    -267,-114,1153,1019,-1627,548,3050,-4573,4055,-1816,228,512,
    -227,-2245,3597,-2757,-848,2048,-625,-3066,5972,-4365,79,3458,
    -2583,1248,1855,-2095,3682,-1398,520,621,1874,-2370,4141,-2086,
    1399,1154,-573,2666,-2285,2608,182,666,0,2235,1822,-3406,
    6261,-3545,3379,487,613,1799,-21,931,1706,-1210,3024,724,
    -1016,1463,2525,-3474,3081,12,-889,2248,-2698,3180,-2128,1210,
    -168,-2213,1064,-897,-1991,1416,-1157,-1524,-334,258,-3372,466,
    -470,-2078,-223,83,-3428,1282,-1508,-2218,1798,-2248,-2991,4489,
    -4681,-510,1941,-693,-3774,1463,1204,-5805,5009,-6633,1903,-2493,
    -1061,2019,-5508,3517,71,-3404,-474,6784,-9416,3525,5070,-11989,
    9616,-3301,-4805,7835,-7857,5059,-2940,-2054,6607,-8903,4363,2213,
    -5854,3443,-478,-989,1149,716,-3229,1466,4481,-7799,9277,-9200,
    7086,-3204,350,4,1004,-1827,-959,3567,-3237,-254,7898,-10594,
    7058,-2353,1674,-886,-3053,9432,-10090,3716,6016,-10071,3906,7405,
    -5796,-3617,8048,-956,-3342,3228,1694,-2272,-766,4921,-3775,-1288,
    7613,-3716,-4972,9897,-4775,-630,2767,1062,-1606,1883,1783,-5110,
    7309,-1721,-4292,5907,143,-914,1500,4525,-4347,1334,3632,1726,
    -6921,8967,2813,-9688,11819,-7608,9958,-5969,5909,-736,2135,-460,
    2674,1778,-3922,7633,-1379,-3694,6185,-1514,1216,-1705,1404,3878,
    -7021,6836,-3726,769,3366,-6423,678,2581,-3919,-1598,2573,-5520,
    1761,-2223,-1214,-2353,1647,-3991,37,-1147,-4546,4777,-6602,1622,
    -2544,434,-1470,-1520,-2516,871,-3558,-27,-1688,-2610,4304,-5778,
    1798,-1722,-3202,1617,-1025,-2351,-918,2798,-2537,-840,-933,2148,
    -4600,1006,3026,-6707,6276,-5598,887,-1853,2266,-751,-5612,6106,
    -4182,-1517,5395,-4412,393,1205,-2210,615,204,2192,-4582,3611,
    -1227,-1569,5436,-7187,6148,-2089,-2917,4428,-44,-4645,4341,2072,
    -8218,4359,8058,-14242,13432,-6657,1814,2047,532,1856,-5587,10511,
    -6070,-2801,6329,-1047,-4639,9318,-6246,1289,7316,-8239,2330,5260,
    -1864,-3119,2608,3743,-6138,7628,-1203,-3844,5514,-2024,1963,-1585,
    4611,-1079,-731,1675,419,2558,-701,-559,2134,-295,5461,2101,
    -2232,8050,-1177,628,2131,6096,2557,-967,2310,6059,-1176,1820,
    5651,-1148,1593,2726,2618,0,1754,3489,-2960,-388,3555,-1057,
    -1708,2935,115,-4757,998,-2321,-384,-3921,1299,-3663,-2548,-575,
    -2882,-3606,-3639,684,-6811,144,-2665,-1763,-3683,-1551,-3376,-2530,
    -244,-2178,-919,-2030,-1100,-1133,-1454,-1924,1914,-2257,-2094,669,
    -1977,404,-12,-739,-3824,3033,-2099,-954,1142,-1499,1121,-3410,
    -1471,1932,-1492,502,-609,-1086,-1276,-1546,3716,-3332,-2413,2266,
    432,-4201,525,2152,-1885,-3247,1701,-258,-2291,2973,-1444,-1100,
    -1270,3583,-3581,757,3965,-5167,3348,-2033,961,412,1406,-2044,
    604,-971,2481,1155,-3041,1300,2666,-4445,2101,251,2471,-4581,
    979,3369,-3976,1997,2485,-1013,-1932,2436,1449,-2769,3418,1845,
    -2272,1415,3453,-1637,3011,-98,565,2368,3389,-2501,4681,1910,
    -1812,3173,1961,3158,79,3019,504,4109,2946,1973,2419,2434,
    4037,1990,5403,4528,4020,3785,1667,4640,5295,4559,630,3760,
    5135,1551,3593,2939,1654,2381,455,-1350,3096,1057,-788,-1646,
    -2512,-1489,-734,-4213,-4200,-2850,-3277,-5415,-4594,-2531,-4944,-4105,
    -5544,-5120,-2828,-2244,-5643,-2456,-2554,-3392,-1943,-3304,-792,-2136,
    -270,-2635,-563,-978,-99,-574,-1878,663,-1097,-122,-948,-309,
    -80,-1149,-1136,-413,-1461,-664,427,-2419,-544,-1436,-1275,-2306,
    252,-2125,-1677,-508,-2098,-366,-1950,-1619,-173,-2103,79,-1014,
    -2012,1011,-2140,-1482,-452,576,-464,-2255,895,-734,-1520,1049,
    -236,-1368,88,265,-1037,375,-82,-290,-1480,-721,2310,-1904,
    1868,-703,-1569,741,-124,901,-1195,2569,2083,-3999,2843,1620,
    167,-2122,2772,1095,-1699,5022,-727,789,1633,605,1317,1274,
    3084,2547,-274,1765,4037,2432,573,3340,2778,2150,2422,2882,
    3638,4127,1689,3118,4069,6511,5014,3516,3644,6800,6814,6412,
    7427,6554,3992,2570,3755,5901,7334,4995,3616,1359,2200,2390,
    320,566,140,-281,-1290,-1764,-2393,-3309,-4829,-6614,-6036,-4449,
    -4352,-5451,-6681,-7908,-7767,-6770,-5682,-5912,-4795,-4434,-5267,-4706,
    -3535,-3284,-2456,-3008,-1333,-314,182,538,-45,-868,104,1346,
    1255,1927,1853,711,-322,219,639,776,352,-161,-446,-409,
    -763,-961,-1566,-1847,-1017,-1762,-1466,-1177,-1745,-2361,-2546,-2528,
    -2049,-1319,-1852,-1950,-2421,-1523,-1580,-1814,-1711,-1228,-1283,-1414,
    -445,-1451,-972,-1124,-1374,-1029,-599,-739,-593,-887,-734,-822,
    -590,-261,-1170,390,-967,-94,-590,6,-366,-525,106,-671,
    199,202,1015,-1837,1738,28,169,1616,1219,-414,1324,1554,
    893,900,2630,2404,822,2023,3407,1835,1769,4899,1730,3429,
    2672,2700,3402,2799,3945,3883,4088,5316,5959,4919,3705,5349,
    5685,7718,7816,8818,9290,8892,3247,3168,4187,7195,7815,7297,
    4684,2314,1124,907,368,1712,2504,183,-2992,-3369,-2604,-4434,
    -5304,-6742,-5477,-5636,-5745,-6368,-7721,-8361,-8679,-7621,-6258,-5221,
    -4277,-5742,-6600,-5489,-4010,-2361,-1988,-1673,-1152,-379,-385,-20,
    478,1117,1791,2096,2542,2164,1927,1536,1090,1387,2568,2041,
    1130,670,-258,-450,-199,-315,-424,-1071,-1338,-2186,-2217,-2341,
    -2649,-2775,-2864,-3011,-2830,-3166,-3466,-3677,-3916,-3515,-2859,-2630,
    -2299,-3033,-3521,-3110,-2388,-1767,-1442,-1704,-1890,-2250,-1485,-1332,
    -1114,-1186,-1038,-1452,-960,-461,-520,-596,-668,-1062,-510,-431,
    -164,-818,-197,-744,-39,-202,70,-43,-77,30,162,678,
    722,707,331,1266,1235,1747,1567,1819,1387,2575,2104,2804,
    2561,3276,3243,3610,3829,4130,3381,3573,3500,3966,4968,4736,
    4888,4120,4896,4474,5911,6032,5690,6420,6808,7163,8066,10108,
    11082,7239,4453,1173,4132,7934,10808,6709,2260,-457,-115,1186,
    1911,1896,930,-1925,-4621,-5728,-3868,-3796,-5167,-6942,-7909,-6897,
    -6623,-7756,-9573,-9076,-7202,-5569,-5495,-6076,-6487,-6692,-6390,-4323,
    -2208,-573,-1267,-2659,-2457,-1271,541,1561,1537,1629,1786,2023,
    1688,1848,2021,2014,2075,1758,2101,1675,646,-129,-429,243,
    732,521,-180,-1238,-1958,-2402,-2153,-1761,-1441,-1997,-2863,-3415,
    -3538,-3505,-3162,-3136,-2907,-2659,-2586,-2729,-2913,-2736,-2542,-1969,
    -1554,-1469,-1497,-1851,-2062,-1677,-1516,-1028,-468,-777,-1184,-1477,
    -1467,-915,-1080,-873,-1458,-1682,-1440,-1545,-1631,-1848,-1708,-1860,
    -1349,-1136,-982,-1105,-1248,-1137,-772,43,-190,-123,-136,508,
    371,1261,1189,1643,1851,2176,2877,2991,3303,3206,3243,3413,
    3867,3523,4302,3866,4158,3833,3759,3474,3963,3853,4449,4545,
    3946,3767,3271,4160,4015,5456,4102,4772,3296,7649,10558,10237,
    8049,5279,4805,6712,7882,8498,5821,5133,4561,2478,1587,1594,
    1796,1768,-443,-970,-1157,-2348,-4841,-6453,-5686,-5058,-5153,-6374,
    -8664,-9274,-7733,-6664,-5974,-5326,-5372,-5938,-5543,-5294,-3807,-3069,
    -2890,-2385,-1596,-557,-1015,-1657,-970,-444,1308,1873,943,235,
    -471,-891,-899,-180,151,-332,-1245,-1946,-1820,-1555,-1327,-1457,
    -1363,-1260,-1057,-1508,-1907,-2053,-1287,-634,-270,-171,-493,-871,
    -586,137,862,1073,802,204,-155,-40,469,402,352,-182,
    -154,-280,-477,-356,-741,-1003,-758,-1129,-1125,-1475,-2188,-2541,
    -2618,-2600,-2337,-2739,-2890,-3246,-3373,-3267,-3163,-2941,-2808,-2971,
    -3069,-3176,-2817,-2744,-2264,-2195,-1875,-1686,-1465,-1466,-977,-668,
    -320,-41,189,503,564,783,1019,1634,2042,2682,2414,2767,
    2633,3059,3235,3493,3349,3556,2920,2985,2958,3256,3506,3371,
    3191,3104,3007,3401,3198,2812,3281,3199,3699,3682,3793,3472,
    4560,4936,5617,6015,6367,8394,9067,9294,11401,10272,9518,6321,
    5209,6756,8878,9704,6350,1255,-175,356,2065,2221,594,-1293,
    -4404,-5939,-6235,-5264,-4654,-6435,-8396,-9023,-8744,-7770,-7839,-7992,
    -7386,-5909,-5131,-5449,-5443,-5361,-4446,-3337,-2097,-1072,-1373,-2238,
    -2648,-1569,391,1234,814,-85,-869,-901,-719,-602,-592,-739,
    -1559,-2326,-2556,-2342,-2228,-2297,-2237,-1991,-1770,-1857,-2122,-1998,
    -1580,-1200,-912,-778,-593,-464,-383,-218,346,897,1161,1001,
    880,814,940,898,818,731,552,374,14,-151,-64,263,
    119,137,-250,-81,-164,-375,-446,-737,-829,-880,-1277,-1479,
    -1569,-1651,-1902,-2089,-2008,-2123,-2249,-2567,-2691,-2536,-2539,-2629,
    -2908,-2814,-2658,-2535,-2477,-2383,-2394,-2180,-2241,-2142,-1768,-1458,
    -1293,-1194,-898,-497,-111,362,478,739,1044,1418,1651,1973,
    2259,2447,2513,2647,2744,3003,3323,3365,3430,3495,3490,3814,
    3305,3625,3470,3540,3583,3306,3479,3724,3855,4311,4246,4305,
    4517,4402,4768,4319,5215,5172,5866,6285,6040,7222,7934,8206,
    11204,11512,10381,6656,3147,4282,5773,8548,5750,1382,-1869,-2577,
    -1888,-745,-739,-1796,-4373,-6555,-8049,-7263,-6532,-6979,-8152,-8683,
    -7863,-7922,-7788,-7718,-6985,-4472,-3245,-3322,-3395,-3828,-3661,-3176,
    -1482,168,542,-487,-1901,-2004,-422,1043,996,554,-137,-1156,
    -1760,-2082,-1937,-1648,-2052,-2718,-3151,-3075,-2962,-3101,-2968,-2110,
    -1582,-1334,-1951,-2429,-2212,-1454,-796,-57,264,107,-52,-175,
    626,1563,1827,1757,1214,979,1065,792,923,947,871,747,
    517,290,470,354,266,229,362,695,433,1,-222,-183,
    -46,121,5,-132,-468,-624,-789,-725,-804,-1087,-1513,-1764,
    -1881,-2021,-2435,-2710,-2912,-3004,-3121,-3387,-3655,-3842,-3872,-3957,
    -3870,-3805,-3705,-3633,-3480,-3081,-2688,-2364,-2000,-1672,-1248,-731,
    -283,150,635,1072,1403,1855,2278,2658,3159,3316,3427,3637,
    3825,3981,4033,4139,3969,3969,3870,3877,3769,3730,3660,3571,
    3673,3648,3585,3582,3680,3843,3933,3671,3893,3739,3939,3822,
    3792,4370,4197,3518,3824,3407,3794,4436,3850,4592,5193,4421,
    6670,6529,9674,5811,1940,1239,1282,5259,5155,-82,-2055,-3253,
    -1905,-1195,-2810,-1669,-3705,-4169,-5399,-5826,-4520,-4717,-7201,-7157,
    -5860,-3975,-3992,-5482,-6045,-4366,-2487,-1828,-1869,-1761,-2380,-3501,
    -3207,-1593,-11,71,-1564,-2243,-1000,-74,-434,-1109,-1139,-888,
    -1136,-1746,-1705,-1703,-1888,-2561,-2510,-752,-158,-954,-1923,-2278,
    -1049,-344,-268,-283,-314,-77,-342,-215,665,1079,924,679,
    732,1292,1355,711,316,411,831,862,780,560,157,-129,
    -73,246,711,569,-52,-623,-756,-567,-248,-4,-140,-341,
    -516,-597,-514,-552,-554,-620,-608,-446,-608,-912,-1193,-1408,
    -1371,-1354,-1304,-1605,-2000,-2373,-2777,-3013,-3152,-3382,-3466,-3540,
    -3645,-3702,-3690,-3468,-3206,-2857,-2523,-2157,-1787,-1431,-1134,-748,
    -380,68,305,630,1105,1362,1666,1703,1924,2226,2421,2609,
    2722,2686,2841,2738,2765,2881,2978,2974,3038,3025,3092,2981,
    2880,2698,2526,2671,2680,2738,2668,2452,2236,2084,2379,2315,
    2619,2902,2508,2335,2238,1848,2144,2300,2260,2525,2206,2495,
    1854,2156,1972,2810,3009,4295,4191,3712,4904,5306,5952,6179,
    3732,2622,2675,2191,2704,1230,1151,-138,-1487,-1987,-2759,-2363,
    -2162,-3918,-3930,-4180,-4280,-4961,-6204,-6062,-5286,-4315,-3782,-3934,
    -3685,-3761,-4024,-3296,-2021,-1099,-976,-1806,-1974,-1437,-1008,-560,
    -555,-62,179,-255,-304,-228,-301,-375,-924,-871,-450,-591,
    -928,-1645,-1659,-1431,-1295,-1000,-917,-990,-1101,-1572,-1422,-998,
    -636,-393,-517,-397,-225,-213,-155,-163,-11,305,348,486,
    374,154,-121,-349,-154,91,326,230,-65,-171,-324,-286,
    -198,-143,20,35,-49,-48,-106,74,64,161,403,493,
    627,432,224,216,249,334,314,268,411,140,-25,-220,
    -470,-490,-839,-1110,-1321,-1697,-2039,-2400,-2749,-2825,-2987,-3110,
    -3080,-3045,-2960,-2831,-2866,-2594,-2332,-2132,-1795,-1581,-1255,-983,
    -866,-559,-389,-87,166,312,676,778,979,1031,1073,1296,
    1436,1604,1847,1890,1966,2101,2002,2171,2121,2123,2204,2071,
    2253,2284,2226,2340,2108,2257,2385,2259,2686,2380,2490,2263,
    2309,2376,2550,2514,2637,2297,2469,1985,2123,2034,2014,2226,
    1806,1872,1645,1469,1412,1395,1466,1624,1498,1758,1755,2061,
    2577,2793,3344,4055,4484,3478,2926,1221,1257,1163,1196,1214,
    913,85,-803,-2432,-2285,-2499,-2286,-2313,-2997,-2756,-3213,-4131,
    -4874,-5121,-4259,-3614,-3030,-2374,-2393,-2435,-3108,-3177,-2266,-1317,
    -770,-654,-750,-696,-895,-933,-832,-307,291,418,430,335,
    -123,-752,-1303,-1388,-923,-395,-406,-697,-1139,-1410,-1694,-1670,
    -1328,-898,-649,-710,-783,-760,-704,-756,-793,-459,114,543,
    716,587,493,260,79,143,391,669,718,511,345,267,
    151,8,-57,13,169,216,111,-28,-191,-366,-534,-497,
    -330,-157,-137,-214,-341,-413,-514,-622,-640,-527,-428,-415,
    -368,-401,-425,-465,-481,-398,-209,-55,19,-43,-66,-154,
    -217,-177,-134,-68,-46,-200,-325,-432,-603,-773,-840,-885,
    -902,-879,-960,-1051,-1112,-1237,-1284,-1273,-1189,-1061,-1042,-971,
    -931,-941,-862,-855,-791,-691,-598,-457,-332,-254,-199,-127,
    -12,106,238,363,570,725,885,1036,1140,1254,1419,1471,
    1676,1817,1897,2013,2081,2201,2255,2229,2212,2194,2179,2197,
    2172,2131,2088,1966,1867,1798,1731,1651,1516,1416,1254,1079,
    1010,923,874,825,840,620,607,538,356,399,513,372,
    474,548,558,564,629,715,784,933,1200,1409,1816,2153,
    2291,2456,2211,1899,1588,1287,1159,1092,1088,1061,871,547,
    185,-67,-312,-536,-646,-871,-1156,-1407,-1712,-2034,-2178,-2278,
    -2387,-2319,-2185,-2086,-2024,-1946,-2080,-2133,-2119,-2150,-2111,-1951,
    -1803,-1693,-1543,-1428,-1369,-1267,-1219,-1221,-1101,-958,-913,-883,
    -833,-853,-852,-818,-790,-734,-630,-597,-531,-391,-293,-323,
    -356,-366,-391,-327,-222,-121,-9,59,81,98,138,187,
    185,164,159,129,144,128,82,78,61,28,-20,-24,
    -36,-41,-81,-98,-93,-91,-118,-127,-101,-70,-59,-3,
    47,98,136,140,131,125,132,129,150,172,177,137,
    129,107,97,98,91,49,5,-37,-115,-189,-206,-271,
    -348,-381,-428,-468,-521,-565,-604,-641,-655,-698,-765,-820,
    -866,-908,-880,-858,-882,-914,-982,-1027,-1009,-972,-924,-891,
    -886,-898,-902,-859,-793,-730,-651,-565,-488,-374,-237,-123,
    6,137,249,400,553,699,828,963,1108,1238,1366,1468,
    1517,1591,1661,1729,1828,1879,1897,1873,1859,1856,1847,1856,
    1836,1773,1718,1656,1600,1539,1463,1370,1273,1179,1109,1037,
    953,870,757,657,579,518,431,351,272,213,172,150,
    124,99,98,109,148,213,272,294,296,321,362,426,
    545,634,691,780,837,923,1131,1336,1507,1674,1724,1606,
    1489,1335,1119,1011,1036,1034,995,950,773,481,265,85,
    -112,-273,-518,-883,-1237,-1501,-1667,-1723,-1738,-1853,-2030,-2160,
    -2257,-2274,-2209,-2163,-2191,-2254,-2281,-2242,-2138,-1979,-1831,-1684,
    -1533,-1375,-1229,-1112,-1047,-1034,-1020,-942,-862,-801,-747,-734,
    -730,-679,-593,-544,-510,-540,-610,-624,-582,-542,-488,-454,
    -471,-453,-403,-311,-221,-145,-116,-119,-100,-70,-48,-46,
    -87,-111,-116,-78,2,67,90,113,118,125,179,233,
    249,272,310,332,393,466,497,531,565,580,607,647,
    676,687,690,673,648,628,606,562,534,509,466,404,
    358,295,187,83,-6,-134,-240,-306,-406,-500,-540,-606,
    -721,-781,-839,-965,-1060,-1101,-1187,-1258,-1251,-1271,-1290,-1236,
    -1219,-1223,-1169,-1125,-1103,-1038,-950,-898,-816,-726,-644,-551,
    -453,-349,-244,-139,-21,102,238,350,469,586,675,793,
    903,1018,1125,1195,1293,1379,1434,1517,1567,1596,1617,1656,
    1688,1702,1720,1731,1707,1692,1685,1669,1652,1633,1584,1536,
    1503,1448,1354,1286,1178,1022,959,909,773,718,651,468,
    377,350,248,194,147,22,-92,-90,-188,-241,-180,-245,
    -422,-344,-323,-399,-278,-162,-255,-243,-226,-301,-292,-232,
    -320,-313,-184,-159,-51,274,431,510,694,779,700,769,
    914,989,1136,1363,1419,1348,1251,1100,951,912,941,893,
    773,599,365,149,49,-63,-266,-493,-762,-1055,-1241,-1316,
    -1366,-1430,-1511,-1624,-1729,-1798,-1817,-1808,-1789,-1760,-1697,-1643,
    -1603,-1537,-1491,-1431,-1302,-1155,-1076,-988,-885,-856,-824,-709,
    -632,-626,-620,-632,-659,-645,-606,-564,-533,-557,-591,-606,
    -619,-626,-618,-622,-645,-650,-642,-643,-631,-623,-601,-547,
    -496,-442,-367,-306,-260,-179,-80,-2,63,115,148,176,
    219,298,393,458,520,583,610,647,700,729,746,768,
    768,775,788,799,821,828,783,744,697,614,540,493,
    451,420,383,312,234,134,4,-113,-202,-298,-389,-478,
    -565,-637,-705,-768,-820,-886,-967,-1009,-1039,-1054,-1034,-1013,
    -1012,-1000,-976,-954,-918,-879,-832,-767,-689,-594,-489,-411,
    -365,-305,-248,-185,-89,17,96,184,295,389,486,584,
    650,682,722,781,865,953,1018,1062,1089,1092,1115,1164,
    1197,1231,1262,1288,1325,1354,1369,1370,1349,1315,1313,1322,
    1298,1273,1256,1217,1182,1186,1162,1114,1043,942,851,804,
    743,660,587,468,350,305,268,207,155,53,-94,-170,
    -210,-289,-330,-354,-417,-466,-434,-436,-443,-465,-525,-560,
    -493,-468,-414,-360,-363,-392,-390,-340,-301,-314,-285,-253,
    -245,-212,-145,-73,-36,78,242,322,422,540,768,1126,
    1477,1865,2096,1895,1507,1213,987,992,1199,1393,1375,1201,
    937,680,525,371,127,-138,-474,-810,-1003,-1136,-1260,-1321,
    -1417,-1543,-1646,-1785,-1943,-1978,-1954,-1900,-1775,-1709,-1802,-1910,
    -1956,-1889,-1687,-1437,-1247,-1160,-1138,-1139,-1060,-928,-860,-847,
    -889,-955,-947,-853,-738,-618,-559,-567,-592,-616,-639,-657,
    -645,-617,-579,-510,-471,-466,-451,-438,-396,-304,-207,-153,
    -106,-57,10,134,253,325,354,336,321,367,467,568,
    641,681,706,768,841,889,930,950,920,908,939,957,
    957,945,895,830,767,693,638,597,521,457,393,298,
    197,102,19,-61,-119,-182,-249,-308,-370,-437,-481,-523,
    -569,-612,-652,-688,-704,-700,-689,-683,-690,-683,-660,-617,
    -557,-488,-443,-411,-362,-309,-243,-167,-93,-33,7,29,
    52,89,123,147,178,205,214,239,269,291,342,402,
    449,470,480,479,487,507,534,571,624,670,708,765,
    818,863,905,934,941,934,930,930,932,945,951,936,
    902,861,826,796,770,751,708,649,576,492,425,371,
    319,278,246,176,87,26,-16,-71,-83,-91,-129,-149,
    -162,-219,-265,-291,-316,-332,-274,-250,-233,-221,-262,-333,
    -286,-307,-334,-308,-311,-340,-302,-249,-210,-224,-176,-166,
    -117,-43,4,42,49,5,54,110,169,217,265,348,
    426,521,698,780,800,962,1243,1583,1907,2048,1914,1602,
    1288,1032,1007,1115,1101,1007,894,689,499,382,214,-30,
    -283,-589,-894,-1107,-1298,-1417,-1420,-1450,-1478,-1504,-1649,-1837,
    -1910,-1881,-1775,-1654,-1604,-1713,-1842,-1890,-1813,-1578,-1348,-1228,
    -1152,-1126,-1107,-1023,-908,-829,-824,-867,-913,-915,-874,-831,
    -756,-668,-640,-619,-600,-646,-696,-717,-692,-603,-481,-393,
    -330,-280,-251,-201,-96,9,69,103,133,168,234,318,
    395,452,493,540,597,630,657,706,746,773,813,846,
    857,868,865,875,895,880,855,846,805,744,693,619,
    521,437,366,287,233,167,98,72,36,-36,-95,-170,
    -272,-364,-416,-443,-473,-510,-547,-597,-647,-689,-713,-727,
    -731,-733,-714,-680,-628,-569,-500,-454,-436,-402,-366,-335,
    -272,-167,-90,-8,87,165,207,266,311,334,376,434,
    485,522,565,602,647,683,733,781,804,794,800,801,
    816,869,922,938,962,928,872,850,847,853,929,984,
    962,930,901,813,776,768,713,698,653,537,538,530,
    410,380,363,191,97,111,23,-71,-46,-128,-190,-141,
    -193,-253,-226,-321,-439,-418,-440,-522,-481,-442,-479,-463,
    -440,-488,-478,-483,-516,-461,-424,-462,-435,-396,-465,-453,
    -343,-348,-328,-234,-234,-262,-171,-130,-117,-54,-59,-115,
    -104,-79,-54,32,93,82,76,55,21,46,88,153,
    226,261,270,312,324,380,517,634,744,835,880,909,
    960,1038,1185,1341,1433,1486,1423,1259,1117,1008,882,852,
    855,734,590,452,226,15,-112,-264,-414,-513,-688,-879,
    -995,-1127,-1242,-1282,-1336,-1424,-1488,-1566,-1629,-1631,-1640,-1630,
    -1571,-1548,-1566,-1516,-1494,-1490,-1391,-1302,-1246,-1156,-1095,-1096,
    -1061,-1002,-970,-887,-785,-741,-701,-648,-623,-569,-458,-401,
    -342,-282,-285,-270,-181,-91,-1,117,185,215,264,301,
    352,415,459,496,551,575,598,648,659,669,691,683,
    682,693,665,635,646,631,610,615,585,532,518,506,
    460,447,452,397,337,324,281,229,213,191,161,141,
    90,26,-29,-71,-112,-125,-132,-188,-210,-236,-283,-299,
    -314,-343,-362,-373,-393,-396,-383,-401,-393,-362,-373,-380,
    -342,-329,-302,-224,-167,-123,-53,-6,39,122,204,245,
    303,363,355,369,424,414,434,515,511,521,567,523,
    472,491,454,428,506,518,484,489,502,459,446,510,
    499,464,476,488,484,485,496,433,336,304,238,184,
    235,206,137,133,84,28,23,-25,-111,-136,-187,-248,
    -221,-225,-232,-204,-197,-200,-220,-253,-301,-322,-304,-289,
    -245,-209,-216,-234,-217,-178,-157,-135,-113,-99,-105,-89,
    -49,-23,-20,-8,41,58,77,119,141,150,196,249,
    259,270,242,201,223,281,316,341,325,250,220,204,
    171,177,150,96,66,55,37,9,-26,-58,-62,-61,
    -68,-84,-127,-185,-216,-228,-226,-209,-207,-224,-238,-235,
    -248,-273,-285,-302,-331,-306,-308,-311,-163,-109,-157,-67,
    -37,-128,-112,16,11,-51,96,111,78,201,310,349,
    409,415,388,337,309,250,242,319,332,274,272,260,
    128,111,149,98,29,-17,-93,-164,-197,-215,-246,-280,
    -327,-362,-376,-373,-379,-403,-423,-443,-471,-492,-516,-571,
    -599,-575,-522,-471,-403,-383,-405,-435,-437,-415,-394,-404,
    -411,-431,-431,-401,-354,-315,-294,-277,-263,-281,-315,-329,
    -328,-305,-241,-176,-148,-164,-190,-179,-137,-81,-12,39,
    60,85,127,188,232,260,289,313,343,383,432,465,
    483,499,522,541,524,506,494,470,472,500,509,487,
    463,434,400,388,377,336,302,265,192,157,139,87,
    51,24,-34,-99,-150,-202,-247,-275,-299,-320,-343,-362,
    -384,-404,-414,-420,-431,-423,-425,-427,-422,-414,-404,-384,
    -370,-367,-362,-369,-371,-347,-325,-284,-222,-177,-147,-118,
    -110,-94,-49,-1,49,88,112,119,134,179,234,270,
    307,331,327,354,395,410,443,475,482,515,541,540,
    556,572,591,630,654,647,628,592,575,588,595,595,
    568,526,500,465,438,431,387,336,343,349,322,292,
    248,174,133,144,143,121,86,35,6,11,20,-5,
    -55,-117,-192,-219,-179,-163,-174,-164,-162,-189,-210,-220,
    -241,-244,-225,-202,-214,-261,-315,-332,-290,-231,-178,-159,
    -206,-271,-295,-301,-267,-194,-158,-154,-125,-112,-134,-106,
    -61,-46,-1,52,56,58,103,144,198,268,299,275,
    264,281,299,345,412,421,378,347,299,237,214,201,
    170,161,149,89,31,-25,-98,-145,-166,-206,-271,-330,
    -386,-419,-414,-397,-404,-427,-461,-505,-531,-525,-513,-505,
    -492,-489,-484,-476,-461,-447,-443,-445,-448,-457,-464,-462,
    -447,-437,-420,-412,-424,-444,-460,-479,-468,-429,-407,-381,
    -352,-352,-372,-375,-378,-357,-324,-296,-261,-226,-228,-200,
    -143,-116,-97,-83,-99,-85,-35,9,70,128,137,152,
    181,188,196,204,190,212,270,309,342,365,347,322,
    350,378,397,411,403,392,397,408,417,412,389,359,
    339,346,343,327,327,328,320,316,308,262,201,173,
    162,171,195,199,179,167,135,116,114,103,93,95,
    117,130,138,147,143,125,114,108,95,81,59,31,
    16,20,21,39,55,32,-1,-30,-68,-84,-74,-71,
    -72,-63,-61,-53,-22,0,-1,-14,-28,-28,0,38,
    67,91,104,96,101,107,92,80,68,84,113,109,
    101,89,69,76,107,124,112,89,65,49,91,138,
    136,118,103,67,60,99,111,105,105,81,56,76,
    64,19,16,24,13,36,49,14,-14,-41,-67,-40,
    -36,-93,-114,-85,-75,-67,-19,-41,-115,-136,-129,-98,
    -39,-23,-52,-76,-98,-134,-115,-75,-97,-126,-116,-127,
    -153,-128,-102,-113,-105,-102,-149,-184,-203,-232,-211,-162,
    -148,-137,-131,-144,-156,-133,-127,-145,-137,-115,-118,-96,
    -57,-41,-29,-12,-20,-31,-18,-16,8,53,63,48,
    35,18,-3,3,36,55,55,50,32,18,39,62,
    83,89,75,35,6,-7,-14,0,27,52,60,49,
    21,-24,-63,-65,-37,-1,24,22,-1,-29,-45,-42,
    -25,-3,5,12,16,16,15,4,-31,-64,-68,-57,
    -58,-67,-75,-72,-76,-80,-72,-75,-105,-126,-139,-141,
    -141,-157,-167,-143,-130,-135,-130,-143,-168,-175,-161,-142,
    -126,-124,-128,-115,-97,-74,-49,-20,-7,4,21,25,
    30,34,39,58,69,86,100,105,111,124,138,130,
    121,115,108,107,117,117,100,85,88,101,101,89,
    94,89,64,53,55,53,44,48,64,68,70,66,
    68,72,68,68,65,59,51,60,72,72,75,78,
    75,70,67,67,53,33,9,-1,11,23,40,52,
    46,26,13,0,4,20,20,5,12,6,-10,-38,
    -60,-64,-94,-124,-114,-89,-77,-85,-83,-119,-327,-636,
    -662,-346,-304,-266,-78,109,57,-20,-87,-70,5,-12,
    34,227,393,341,253,272,307,264,259,280,345,419,
    400,371,335,308,211,85,85,159,206,153,109,131,
    144,81,-23,-101,-87,-44,-22,19,60,57,45,-4,
    -61,-78,-44,-38,-21,29,42,-4,-78,-154,-208,-206,
    -202,-209,-160,-108,-100,-107,-98,-138,-157,-154,-159,-105,
    -28,18,33,33,19,-27,-43,-24,-28,32,93,140,
    134,110,82,52,18,-44,12,69,89,102,108,92,
    38,-2,-14,-46,-8,30,63,68,52,15,-43,-70,
    -74,-90,-52,-24,-1,9,0,-33,-84,-95,-107,-120,
    -79,-29,-11,-13,-36,-74,-95,-111,-121,-110,-79,-47,
    -27,-32,-58,-97,-106,-116,-115,-103,-83,-58,-33,-34,
    -63,-81,-79,-84,-71,-42,-17,-3,15,-8,-13,-26,
    -37,-45,-33,-7,5,11,9,4,-13,-28,-36,-34,
    -28,-9,3,11,14,3,-9,-18,-20,-15,-2,9,
    19,22,21,13,-1,-6,-8,-1,7,15,24,24,
    19,13,7,3,4,11,15,25,30,30,27,21,
    16,15,16,18,24,27,28,25,22,19,16,15,
    15,18,20,20,20,19,18,15,14,15,15,18,
    19,18,18,17,16,16,15,16,17,18,21,19,
    18,17,18,17,16,15,16,17,14,15,14,12,
    11,11,11,10,9,9,9,8,9,8,7,7,
    6,5,6,7,5,7,8,7,6,6,5,3,
    4,5,5,4,2,2,3,2,2,1,2,1,
    2,1,1,1,1,1,0,1,1,2,1,1,
    0,-1,0,1,1,0,0,0,0,-1,-1,-1,
    0,0,0,-1,-2,-1,-1,0,0,-1,-1,-3,
    -1,-1,-2,-2,-2,-2,-1,-2,-2,-1,-1,-2,
    -2,-1,-1,-1,-1,-1,0,0,0,-1,-2,-2,
    -1,-1,-1,-1,-1,-1,-1,-2,-2,-1,-1,-1,
    0,0,-1,0,-1,-1,0,0,0,1,0,-1,
    0,0,1,1,0,0,1,0,0,0,-1,0,
    0,-1,0,-1,-1,0,0,-2,0,0,-1,-1,
    -1,0,0,-1,0,-1,-1,0,0,0,0,0,
    0,0,-1,-2,0,0,0,-1,0,0,-1,-1,
    0,0,0,0,0,0,0,0,0,0,0,-1,
    1,0,-1,0,0,0,0,0,1,1,0,0,
    0,0,0,0,0,0,0,1,1,0,0,1,
    0,0,0,0,0,1,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,-1,-1,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,1,1,1,1,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,0,0,0,0,
    0,0,0,0,0,0,0,0,
};

#if CONFIG_MUSE_S3LCD35_SDCARD
#include <stdio.h>
#include <sys/stat.h>
/* Optional PWR-photo archive: if /sdcard/pwr_save exists (and does not
 * start with '0'), each PWR capture is also written to
 * /sdcard/photos/pwr-<uptime_s>.jpg. Toggle with sd.write pwr_save. */
static void pwr_save_to_sd(const char *jpeg_b64)
{
    FILE *marker = fopen("/sdcard/pwr_save", "rb");
    if (!marker) return;
    int first = fgetc(marker);
    fclose(marker);
    if (first == '0') return;
    size_t cap = strlen(jpeg_b64) * 3 / 4 + 4;
    uint8_t *buf = heap_caps_malloc(cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) return;
    size_t n = 0;
    if (mbedtls_base64_decode(buf, cap, &n,
            (const unsigned char *)jpeg_b64, strlen(jpeg_b64)) == 0) {
        mkdir("/sdcard/photos", 0777);
        char path[64];
        snprintf(path, sizeof(path), "/sdcard/photos/pwr-%lld.jpg",
                 (long long)(esp_timer_get_time() / 1000000));
        FILE *f = fopen(path, "wb");
        if (f) {
            size_t w = fwrite(buf, 1, n, f);
            fclose(f);
            ESP_LOGI(TAG, "PWR photo saved to %s (%u bytes)", path, (unsigned)w);
            (void)w;
        }
    }
    free(buf);
}
#endif

static void pwr_photo_task(void *arg)
{
    (void)arg;
    char *jpeg = NULL;
    if (!muse_chat_ready() || muse_chat_incoming() || muse_chat_reply_waiting()) {
        ESP_LOGW(TAG, "PWR photo: chat busy or not ready");
        vTaskDelete(NULL);
        return;
    }
    muse_chat_turn_begin();
    uint32_t note = muse_chat_note_id();
    const char *error = NULL;
    bool ok = capture_entry(&jpeg, &error, false);
    if (ok) {
#if CONFIG_MUSE_S3LCD35_SDCARD
        pwr_save_to_sd(jpeg);
#endif
        ok = muse_chat_attach_jpeg(jpeg, strlen(jpeg), note);
    }
    muse_chat_turn_audio(PWR_PHOTO_PCM, sizeof(PWR_PHOTO_PCM) / sizeof(PWR_PHOTO_PCM[0]));
    if (ok) {
        muse_chat_turn_end();
        ESP_LOGI(TAG, "PWR photo sent");
        /* The voice task only shows replies for turns it started, so this
         * task drains the reply events and puts the caption up itself. */
        char text[512];
        char shown[512] = "";
        int64_t reply_start = 0;
        int64_t last_change = 0;
        bool done_seen = false;
        for (int i = 0; i < 900; i++) {
            muse_chat_ev_t ev = muse_chat_turn_event(text, sizeof(text));
            if (ev == MUSE_CHAT_EV_REPLY && text[0] && !reply_start) {
                reply_start = esp_timer_get_time();
                last_change = reply_start;
            }
            if (ev == MUSE_CHAT_EV_DONE) {
                done_seen = true;
            }
            if (reply_start) {
                /* Page the caption at speaking pace, as the voice task does. */
                size_t played = (size_t)((esp_timer_get_time() - reply_start) / 1000) * 16;
                char page[512];
                if (muse_chat_turn_caption(played, page, sizeof(page)) && page[0] &&
                    strcmp(page, shown) != 0) {
                    strlcpy(shown, page, sizeof(shown));
                    last_change = esp_timer_get_time();
                    muse_state_set_asleep(false);
                    muse_state_set_mode(MUSE_MODE_SPEAKING);
                    muse_state_set_caption("%s", page);
                }
            }
            if (ev == MUSE_CHAT_EV_ERROR) {
                break;
            }
            if (reply_start && ((esp_timer_get_time() - last_change > 4000000 &&
                esp_timer_get_time() - reply_start > 6000000) ||
                esp_timer_get_time() - reply_start > 30000000)) {
                ESP_LOGI(TAG, "reply caption done (done_seen=%d)", (int)done_seen);
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        /* caption clear: back to idle, or the reply stays on screen */
        muse_state_set_caption("%s", "");
        muse_state_set_mode(MUSE_MODE_IDLE);
    } else {
        muse_chat_turn_cancel();
        ESP_LOGW(TAG, "PWR photo failed: %s", error ? error : "attach");
    }
    vTaskDelete(NULL);
}

void s3lcd35_camera_pwr_photo(void)
{
    /* Capture + encode needs the same stack headroom as camera.capture. */
    if (xTaskCreate(pwr_photo_task, "pwr_photo", 8192, NULL, 5, NULL) != pdPASS) {
        ESP_LOGW(TAG, "PWR photo: no task");
    }
}

