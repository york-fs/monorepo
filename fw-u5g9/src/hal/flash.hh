/* Internal flash writes for small persistent records. The caller owns the
 * page (normally reserved by the linker script) and the record format. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
#define FLASH_PAGE_BYTES 8192u
#define FLASH_QUAD_WORD 16u /* smallest program unit */

/* Erases the 8 KiB page and programs quad_words x 16 bytes from its start,
 * then reads them back. Only pages inside the linker's persistent region
 * (_persistent_start.._persistent_end, in bank 2) with the banks unswapped
 * are accepted. Returns false on a range, bank or flash error. */
bool flash_write_page(const void *page, const uint32_t *words, unsigned quad_words);
#ifdef __cplusplus
}
#endif
