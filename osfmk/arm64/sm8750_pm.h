/*
 * piano (k27 0061): CPU idle through PSCI CPU_SUSPEND, for the native k27 on the Xiaomi Pad 8 Pro (SM8750, EL1 under Gunyah).
 * UniXNU-piano docs/power.md has the design, the facts it rests on and the test plan; nothing here runs unless sm8750-cpuidle
 * (or sm8750-pm-probe) is set.
 */
#ifndef _ARM64_SM8750_PM_H_
#define _ARM64_SM8750_PM_H_

#include <sys/cdefs.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef MACH_KERNEL_PRIVATE
#include <arm/cpu_data_internal.h>

/* The idle loop's hook (cpu_idle, interrupts masked) in place of its WFI, when sm8750_cpuidle_on. */
extern bool sm8750_cpuidle_on;
void sm8750_cpuidle_enter(cpu_data_t *cdp);
/* arm_init_idle_cpu: a CPU back through the reset vector after a power-down CPU_SUSPEND (sm8750-cpuidle-pd=1). */
void sm8750_cpuidle_reset_resume(cpu_data_t *cdp);
#endif /* MACH_KERNEL_PRIVATE */

__BEGIN_DECLS
/* machdep.sm8750_cpuidle (string) and machdep.sm8750_cpuidle_level (int, read-write up to the boot argument's level) */
size_t sm8750_cpuidle_format(char *buf, size_t len);
int sm8750_cpuidle_level(void);
int sm8750_cpuidle_set_level(int level);
/*
 * An exit-latency hold: while held, no idle state slower than MAX_EXIT_US to leave is entered (ErhaiTouch's DMA reads: 2000,
 * which keeps the CPU subsystem out of ss3 and its 4400 us exit). Returns a handle for the release, -1 when the 8 slots are
 * taken. Thread or interrupt context; cheap. Native kexts link it by name (the KC builder resolves kernel symbols).
 */
int sm8750_cpuidle_latency_hold(uint32_t max_exit_us);
void sm8750_cpuidle_latency_release(int handle);
__END_DECLS

#endif /* _ARM64_SM8750_PM_H_ */
