/*
 * Symbols the open-source xnu-12377 tree references but only Apple's internal sources define.
 * Added for this port so the kernel links without Apple's non-open-source pieces.
 */
#include <mach/boolean.h>
#include <kern/ast.h>
#include <stdbool.h>
#include <stdint.h>

/* The C++ static destructors in the kernel never run. */
int
__cxa_atexit(void (*func)(void *), void *arg, void *dso)
{
	(void)func; (void)arg; (void)dso;
	return 0;
}

/* Same test as _pmap_pending_preemption_real in osfmk/arm/pmap/pmap.h, minus the scheduler hygiene accounting. */
bool
pmap_pending_preemption(void)
{
	return !!(*((volatile ast_t *)ast_pending()) & AST_URGENT);
}

#if XNU_TARGET_OS_OSX
/* The macOS-target kernel keeps the syscall table entry but the open-source tree only implements it for !XNU_TARGET_OS_OSX. */
int
pid_hibernate(void *p, void *args, int *ret)
{
	(void)p; (void)args;
	*ret = 45; /* ENOTSUP */
	return 45;
}
#endif

/* Bring-up breadcrumb: the last boot step reached, read from the host with rig-dmesg.py --peek port_crumb. */
volatile unsigned long long port_crumb;
