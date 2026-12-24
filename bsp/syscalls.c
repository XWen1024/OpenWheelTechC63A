#include <sys/stat.h>
#include <errno.h>
#include <stdint.h>

extern char _end;
extern char _estack;

void *_sbrk(int incr) {
    static char *heap_end = NULL;
    if (heap_end == NULL) {
        heap_end = &_end;
    }
    char *prev = heap_end;
    /* Reserve at least 4 KB for MSP stack */
    if ((uintptr_t)(heap_end + incr) >= ((uintptr_t)&_estack - 4096U)) {
        errno = ENOMEM;
        return (void *)-1;
    }
    heap_end += incr;
    return (void *)prev;
}

int _close(int file) { (void)file; return -1; }
int _fstat(int file, struct stat *st) { (void)file; st->st_mode = S_IFCHR; return 0; }
int _isatty(int file) { (void)file; return 1; }
int _lseek(int file, int ptr, int dir) { (void)file; (void)ptr; (void)dir; return 0; }
int _read(int file, char *ptr, int len) { (void)file; (void)ptr; (void)len; return 0; }
int _write(int file, char *ptr, int len) { (void)file; (void)ptr; return len; }
int _getpid(void) { return 1; }
int _kill(int pid, int sig) { (void)pid; (void)sig; errno = EINVAL; return -1; }
void _exit(int status) { (void)status; while (1) {} }
