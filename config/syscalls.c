/**
 * @file    syscalls.c
 * @brief   Minimal Newlib-nano system call stubs for bare-metal / FreeRTOS builds.
 */

#include <errno.h>
#include <stdint.h>
#include <sys/stat.h>

extern char end;   /* Defined by linker script at end of .bss */
extern char _estack;

static char *s_heap_end = NULL;

void *_sbrk(ptrdiff_t incr)
{
    char *prev_heap_end;

    if (s_heap_end == NULL) {
        s_heap_end = &end;
    }

    /* Guard against colliding with the MSP stack region */
    if ((s_heap_end + incr) >= (&_estack - 0x800)) {
        errno = ENOMEM;
        return (void *)-1;
    }

    prev_heap_end = s_heap_end;
    s_heap_end += incr;
    return prev_heap_end;
}

int _close(int file)
{
    (void)file;
    return -1;
}

int _fstat(int file, struct stat *st)
{
    (void)file;
    st->st_mode = S_IFCHR;
    return 0;
}

int _isatty(int file)
{
    (void)file;
    return 1;
}

int _lseek(int file, int ptr, int dir)
{
    (void)file;
    (void)ptr;
    (void)dir;
    return 0;
}

int _read(int file, char *ptr, int len)
{
    (void)file;
    (void)ptr;
    (void)len;
    return 0;
}

int _write(int file, char *ptr, int len)
{
    (void)file;
    (void)ptr;
    return len;
}

int _kill(int pid, int sig)
{
    (void)pid;
    (void)sig;
    errno = EINVAL;
    return -1;
}

int _getpid(void)
{
    return 1;
}
