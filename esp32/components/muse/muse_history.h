#pragma once

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MUSE_HISTORY_MAX 8
#define MUSE_HISTORY_TEXT_MAX 512

/* Recent assistant replies, newest first, in PSRAM until reboot.
 * Nothing is written to flash. Safe to call from any task. */
void muse_history_add(const char *text);
int muse_history_count(void);
/* Copies entry `index` (0 = newest) into `out`; false if out of range. */
bool muse_history_get(int index, char *out, size_t cap);

#ifdef __cplusplus
}
#endif
