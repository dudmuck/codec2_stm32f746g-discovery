#include <stdlib.h>
#define SYS_REBOOT_COLD 0
static inline void sys_reboot(int t) { (void)t; exit(0); }
