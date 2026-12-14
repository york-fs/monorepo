// Link check for ROADMAP 3C: the common modules (HAL, display, input and
// shared) must build and link with only a board, without any charger-monitor
// header or source, FatFs, the ESP32 link or a scheduler. CMake links every
// object of those libraries, so a hidden call into monitor code fails here.
// This is not an application and is never flashed.
#include "board.hh"

#include <sys/stat.h>

uint32_t uptime_ms() {
    return 0;
}
uint32_t board_pwm_period() {
    return 1;
}
void board_pwm_set(uint32_t) {}
void board_panel_enable(uint16_t *) {}
void panel_swap(uint16_t *) {}
bool board_pressed(unsigned) {
    return false;
}
uint16_t board_encoder(unsigned) {
    return 0;
}

void app_main() {}

// Newlib's system calls, which a product supplies (the monitor's syscalls.c).
extern "C" {
void _exit(int) {
    for (;;) {
    }
}
int _close(int) {
    return -1;
}
int _lseek(int, int, int) {
    return 0;
}
int _read(int, char *, int) {
    return 0;
}
int _write(int, char *, int len) {
    return len;
}
int _fstat(int, struct stat *) {
    return -1;
}
int _isatty(int) {
    return 1;
}
int _kill(int, int) {
    return -1;
}
int _getpid() {
    return 1;
}
void *_sbrk(int) {
    return reinterpret_cast<void *>(-1);
}
}
