/* newlib-nano uses a small arena for stdio. Keep it bounded and
 * independent of the LVGL pool. _write is provided by link_uart.cc. */
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/stat.h>

void *_sbrk(ptrdiff_t size)
{
    static _Alignas(8) uint8_t pool[4096];
    static ptrdiff_t used;
    if (size < -used || size > (ptrdiff_t)sizeof pool - used) {
        errno = ENOMEM;
        return (void *)-1;
    }
    void *prev = pool + used;
    used += size;
    return prev;
}

int _isatty(int fd) { (void)fd; return 1; }
int _fstat(int fd, struct stat *s) { (void)fd; s->st_mode = S_IFCHR; return 0; }
int _close(int fd) { (void)fd; return -1; }
int _lseek(int fd, int offset, int whence) { (void)fd; (void)offset; (void)whence; return 0; }
int _read(int fd, char *buf, int len) { (void)fd; (void)buf; (void)len; return 0; }
int _getpid(void) { return 1; }
int _kill(int pid, int sig) { (void)pid; (void)sig; errno = EINVAL; return -1; }
void _exit(int code) { (void)code; for (;;) {} }
