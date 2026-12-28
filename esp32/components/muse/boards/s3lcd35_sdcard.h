#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* TF slot on the Waveshare ESP32-S3-Touch-LCD-3.5(-C): SDMMC 1-bit,
 * CLK=GPIO11 CMD=GPIO10 D0=GPIO9 (Waveshare demo/schematic). Mounted
 * lazily at /sdcard; absence or failure never blocks the board. */
#define S3LCD35_SD_MOUNT "/sdcard"

void s3lcd35_sdcard_init(void);          /* spawn a low-prio mount attempt */
esp_err_t s3lcd35_sdcard_ensure(void);   /* mount if needed (blocking, ~1s) */
bool s3lcd35_sdcard_mounted(void);
/* Long SD users (sd.play / sd.download tasks) bracket their file use with
 * these so a capture never unmounts the card under an open file. */
void s3lcd35_sdcard_activity_begin(void);
void s3lcd35_sdcard_activity_end(void);
/* Unmount for a camera capture and hold the mount lock until resume, so
 * the SDMMC/FATFS resident internal RAM is back in the pool while the DVP
 * DMA bounce buffer and task run. Returns true when it unmounted (the
 * caller must then call resume); false when there was nothing to unmount
 * or SD activity is in flight (capture proceeds with the card mounted). */
bool s3lcd35_sdcard_suspend_for_capture(void);
void s3lcd35_sdcard_resume_after_capture(bool suspended);
void s3lcd35_sdcard_info(uint64_t *total_bytes, uint64_t *free_bytes,
                         char *name, size_t name_len);

#ifdef __cplusplus
}
#endif
