// What newlib needs on bare metal. The heap ends below the stack, so running
// out of memory fails in malloc instead of corrupting anything.
#include <errno.h>
#include <stddef.h>
#include <sys/stat.h>

#include "stm32g0xx.h"

extern char _heap_start, _heap_end;

void* _sbrk(ptrdiff_t n) {
  static char* top = &_heap_start;
  if (n > &_heap_end - top) {
    errno = ENOMEM;
    return (void*)-1;
  }
  char* old = top;
  top += n;
  return old;
}

// A reset puts every pin into high impedance.
void _exit(int status) {
  (void)status;
  NVIC_SystemReset();
}
void HardFault_Handler(void) { NVIC_SystemReset(); }

int _kill(int pid, int sig) { (void)pid; (void)sig; return -1; }
int _getpid(void) { return 1; }
int _close(int f) { (void)f; return -1; }
int _fstat(int f, struct stat* st) { (void)f; st->st_mode = S_IFCHR; return 0; }
int _isatty(int f) { (void)f; return 1; }
int _lseek(int f, int p, int d) { (void)f; (void)p; (void)d; return 0; }
int _read(int f, char* b, int n) { (void)f; (void)b; (void)n; return 0; }
int _write(int f, char* b, int n) { (void)f; (void)b; return n; }
void _init(void) {}
void _fini(void) {}
