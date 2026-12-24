/* RTC calendar (LSE) and TAMP backup registers. Both live in the backup
 * domain: they survive resets, but not power loss without VBAT. Clock
 * initialisation enables LSE and backup-domain write access. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
/* Two-digit BCD year (0-99), weekday 1 = Monday. */
struct calendar {
    unsigned year, month, day, weekday, hour, minute, second;
};
/* LSE running and the calendar shadow registers synchronised. */
bool calendar_ready(void);
bool calendar_read(struct calendar *value);
bool calendar_set(const struct calendar *value);

#define BACKUP_REGISTERS 32u
/* In use: 0 rtc_clock's valid marker, and these left by the previous boot. */
#define BACKUP_CLOCK_FAULT 1u /* BACKUP_CLOCK_FAULT_MAGIC | failed clock_init stage */
#define BACKUP_HARD_FAULT 2u  /* address of the faulting instruction */
#define BACKUP_CLOCK_FAULT_MAGIC 0xc10cf000u
/* Out-of-range indexes read 0. Writes fail without backup-domain access. */
uint32_t backup_read(unsigned index);
bool backup_write(unsigned index, uint32_t value);
#ifdef __cplusplus
}
#endif
