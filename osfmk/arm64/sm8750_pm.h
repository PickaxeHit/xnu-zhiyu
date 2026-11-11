/*
 * piano (k27 0061, 0062): CPU idle through PSCI CPU_SUSPEND, and system sleep as suspend-to-idle, for the native k27 on the
 * Xiaomi Pad 8 Pro (SM8750, EL1 under Gunyah). UniXNU-piano docs/power.md has the design, the facts it rests on and the test
 * plan; nothing here runs unless sm8750-cpuidle, sm8750-sleep (or sm8750-pm-probe) is set. k27 0063 adds the watchdog's owner and
 * the boot guard (machine_routines.c, UniXNU-piano docs/boot-guard.md).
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

/* k27 0062: sm8750-sleep=1. machdep.sm8750_sleep (string). */
size_t sm8750_sleep_format(char *buf, size_t len);
bool sm8750_sleep_enabled(void);
/* IOCPUSleepKernel's suspend-to-idle; QUIESCE/ACTIVE are the kQueueQuiesce/kQueueActive platform actions. A SM8750_WAKE_*. */
int sm8750_s2idle_enter(void (*quiesce)(void), void (*active)(void));
const char *sm8750_s2idle_reason_name(int reason);
int sm8750_s2idle_last_reason(void);
/* clock_wakeup_calendar: the wall time at wake (the calendar plus the time suspended), once after each suspend. */
bool sm8750_s2idle_take_wake_utc(unsigned long *secs, unsigned int *usecs);
/* IOPMrootDomain, once boot completed and after every wake: the park threads, sm8750-sleep-test's next request. */
void sm8750_sleep_system_up(void (*request_sleep)(void));

/*
 * k27 0063: the Gunyah watchdog's one owner (machine_routines.c). WHO is a SM8750_WDT_* of sm8750_guard_policy.h; the first holder
 * enables it (bite 32 s after the last ping), the last one out disables it. hold returns whether it is enabled; ping is a
 * no-op while it is off and safe with interrupts masked. Native only (the SMC conduit).
 */
bool sm8750_watchdog_hold(uint32_t who);
void sm8750_watchdog_release(uint32_t who);
void sm8750_watchdog_ping(void);
bool sm8750_watchdog_enabled(void);
uint32_t sm8750_watchdog_holders(void);
/* k27 0063: erhai-boot-guard. kern_exec's hook for its milestone (every exec's p_comm); machdep.erhai_boot_guard (string). */
void erhai_boot_guard_exec(const char *comm);
size_t erhai_boot_guard_format(char *buf, size_t len);
__END_DECLS

#define SM8750_WAKE_NONE         0
#define SM8750_WAKE_ABORTED      1   /* a CPU did not park within 1 s: nothing was suspended */
#define SM8750_WAKE_POWER_KEY    2
#define SM8750_WAKE_LID          3   /* the cover opened (hall gpio80 high) */
#define SM8750_WAKE_USB          4   /* a USB-C attach or detach */
#define SM8750_WAKE_VOLUME_DOWN  5
#define SM8750_WAKE_TIMER        6   /* sm8750-sleep-max */
#define SM8750_WAKE_IRQ          7   /* an interrupt other than the poll timer was pending */
#define SM8750_WAKE_KEYBOARD     8   /* the keyboard's status line (gpio95, latched by ErhaiKeyboard) */

#endif /* _ARM64_SM8750_PM_H_ */
