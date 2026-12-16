// Minimal newlib stubs (no file I/O on this board; all output goes through uart_write()).
// They replace libnosys so the linker does not warn about unimplemented system calls.
#include <errno.h>
#include <stddef.h>
#include <sys/stat.h>

int _close(int fd) { (void)fd; return -1; }
int _fstat(int fd, struct stat *st) { (void)fd; st->st_mode = S_IFCHR; return 0; }
int _isatty(int fd) { (void)fd; return 1; }
int _lseek(int fd, int off, int dir) { (void)fd; (void)off; (void)dir; return 0; }
int _read(int fd, char *p, int n) { (void)fd; (void)p; (void)n; return 0; }
int _write(int fd, const char *p, int n) { (void)fd; (void)p; return n; }
int _getpid(void) { return 1; }
int _kill(int pid, int sig) { (void)pid; (void)sig; errno = EINVAL; return -1; }
void _exit(int status) { (void)status; for (;;) {} }

void *_sbrk(ptrdiff_t incr)
{
    extern char end;            // from the linker script
    static char *heap;
    if (!heap) heap = &end;
    char *prev = heap;
    heap += incr;
    return prev;
}
