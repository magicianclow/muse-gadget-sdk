/* TF (microSD) support for the Waveshare ESP32-S3-Touch-LCD-3.5(-C).
 * SDMMC peripheral in 1-bit mode: CLK=GPIO11, CMD=GPIO10, D0=GPIO9,
 * per Waveshare's demo code (SD_MMC.setPins) and schematic; DAT1/DAT2
 * are unconnected and DAT3/CD are board lines with no GPIO, so there
 * is no card-detect or power switch to drive. Mount is lazy and
 * failure-tolerant: no card simply leaves /sdcard unmounted.
 * FATFS work buffers follow CONFIG_FATFS_* (see the sdkconfig overlay:
 * LFN on heap, which the SPIRAM malloc preference puts in PSRAM). */
#include "s3lcd35_sdcard.h"

#include <string.h>
#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdmmc_cmd.h"
#include "ff.h"

static const char *TAG = "s3lcd35.sdcard";
static sdmmc_card_t *s_card;
static SemaphoreHandle_t s_lock;
static volatile int s_activity;

void s3lcd35_sdcard_activity_begin(void) { s_activity++; }
void s3lcd35_sdcard_activity_end(void) { if (s_activity > 0) s_activity--; }

/* Caller holds s_lock. */
static esp_err_t mount_locked(void)
{
    if (s_card) return ESP_OK;
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.max_freq_khz = SDMMC_FREQ_DEFAULT;   /* 20 MHz, Waveshare demo */
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 1;
    slot.clk = GPIO_NUM_11;
    slot.cmd = GPIO_NUM_10;
    slot.d0 = GPIO_NUM_9;
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
    const esp_vfs_fat_sdmmc_mount_config_t config = {
        .format_if_mount_failed = false,
        .max_files = 2,   /* play/download + one save; FIL buffers are resident */
        .allocation_unit_size = 16 * 1024,
    };
    esp_err_t err = esp_vfs_fat_sdmmc_mount(S3LCD35_SD_MOUNT, &host, &slot,
                                            &config, &s_card);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "SD card mounted at %s (%s, %llu MB)", S3LCD35_SD_MOUNT,
                 s_card->cid.name,
                 (unsigned long long)s_card->csd.capacity *
                     s_card->csd.sector_size / (1024 * 1024));
    } else {
        s_card = NULL;
        ESP_LOGW(TAG, "SD mount failed: %s (no card, or not FAT32)",
                 esp_err_to_name(err));
    }
    return err;
}

esp_err_t s3lcd35_sdcard_ensure(void)
{
    if (!s_lock) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_err_t err = mount_locked();
    xSemaphoreGive(s_lock);
    return err;
}

bool s3lcd35_sdcard_suspend_for_capture(void)
{
    if (!s_lock || !s_card || s_activity > 0) return false;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(2000)) != pdTRUE) return false;
    if (!s_card || s_activity > 0) {
        xSemaphoreGive(s_lock);
        return false;
    }
    esp_err_t err = esp_vfs_fat_sdcard_unmount(S3LCD35_SD_MOUNT, s_card);
    s_card = NULL;
    /* Unmount deinits the SDMMC host, but the GPIO matrix routing and
     * internal pullups on CLK/CMD/D0 stay. Disconnect them too, so a
     * capture after SD use sees the same pin state as before any mount. */
    gpio_reset_pin(GPIO_NUM_11);
    gpio_reset_pin(GPIO_NUM_10);
    gpio_reset_pin(GPIO_NUM_9);
    ESP_LOGI(TAG, "SD suspended for capture (%s): internal free %u largest %u",
             esp_err_to_name(err),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    return true;   /* lock stays held until resume */
}

void s3lcd35_sdcard_resume_after_capture(bool suspended)
{
    if (!suspended) return;
    esp_err_t err = mount_locked();
    ESP_LOGI(TAG, "SD resumed after capture: %s", esp_err_to_name(err));
    xSemaphoreGive(s_lock);
}

bool s3lcd35_sdcard_mounted(void) { return s_card != NULL; }

void s3lcd35_sdcard_info(uint64_t *total_bytes, uint64_t *free_bytes,
                         char *name, size_t name_len)
{
    if (total_bytes) *total_bytes = 0;
    if (free_bytes) *free_bytes = 0;
    if (name && name_len) name[0] = '\0';
    if (!s_card) return;
    if (total_bytes)
        *total_bytes = (uint64_t)s_card->csd.capacity * s_card->csd.sector_size;
    if (name && name_len) {
        strncpy(name, s_card->cid.name, name_len - 1);
        name[name_len - 1] = '\0';
    }
    FATFS *fs = NULL;
    DWORD free_clusters = 0;
    if (free_bytes && f_getfree("0:", &free_clusters, &fs) == FR_OK && fs)
        *free_bytes = (uint64_t)free_clusters * fs->csize * 512;
}

void s3lcd35_sdcard_init(void)
{
    if (s_lock) return;
    s_lock = xSemaphoreCreateMutex();
    /* No boot mount: the SDMMC host, FATFS buffers and pin routing stay
     * untouched until the first sd.* command (or a photo save), so a
     * capture before any SD use runs in the pre-SD condition. Mounting
     * at boot left DVP frames short (RX:960000-348000) even after the
     * capture-time unmount returned the internal RAM. */
}
