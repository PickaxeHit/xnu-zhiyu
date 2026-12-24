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
#include <stdarg.h>

#ifdef MACH_KERNEL_PRIVATE
#include <arm/cpu_data_internal.h>

/* The idle loop's hook (cpu_idle, interrupts masked) in place of its WFI, when sm8750_cpuidle_on. */
extern bool sm8750_cpuidle_on;
void sm8750_cpuidle_enter(cpu_data_t *cdp);
/* arm_init_idle_cpu: a CPU back through the reset vector after a power-down CPU_SUSPEND (sm8750-cpuidle-pd=1). */
void sm8750_cpuidle_reset_resume(cpu_data_t *cdp);

/* sleh_irq: when each CPU last entered and left an interrupt (counter ticks), for sm8750_stuck_dump on another CPU. */
struct sm8750_irq_crumb {
	volatile uint64_t in, out;
} __attribute__((aligned(128)));
extern struct sm8750_irq_crumb sm8750_irq_crumbs[MAX_CPUS];

static inline void
sm8750_irq_crumb_in(unsigned int cpu)
{
	sm8750_irq_crumbs[cpu].in = __builtin_arm_rsr64("CNTVCT_EL0");
}

static inline void
sm8750_irq_crumb_out(unsigned int cpu)
{
	sm8750_irq_crumbs[cpu].out = __builtin_arm_rsr64("CNTVCT_EL0");
}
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
/* A sleep ends at this second of wall time at the latest (0 none), for whoever serves the root domain's wake-by-date setting. */
void sm8750_sleep_alarm(uint32_t utc);
/* IOCPUSleepKernel's suspend-to-idle; QUIESCE/ACTIVE are the kQueueQuiesce/kQueueActive platform actions. A SM8750_WAKE_*. */
int sm8750_s2idle_enter(void (*quiesce)(void), void (*active)(void));
const char *sm8750_s2idle_reason_name(int reason);
int sm8750_s2idle_last_reason(void);
/* clock_wakeup_calendar: the wall time at wake (the calendar plus the time suspended), once after each suspend. */
bool sm8750_s2idle_take_wake_utc(unsigned long *secs, unsigned int *usecs);
/* IOPMrootDomain, once boot completed and after every wake: the park threads, sm8750-sleep-test's next request. */
void sm8750_sleep_system_up(void (*request_sleep)(void));
/*
 * k27 0064: a driver's cancel of the suspend in progress (arm64/sm8750_s2idle_policy.h). During its kOff or
 * its PreSleep platform action; thread context. WHO / WHY (copied, at most 31 / 95 bytes) go to the console. Returns 0 when this
 * suspend will not happen (asked now or before), 1 refused (no sm8750-sleep: the sleep goes on), 2 no
 * system sleep in progress, 3 too late. Kexts that must not depend on this kernel ask IOPMrootDomain's callPlatformFunction(
 * "sm8750-sleep-cancel", false, who, why, NULL, NULL) instead (kIOReturnSuccess, kIOReturnUnsupported, kIOReturnNotReady,
 * kIOReturnBusy; an older kernel answers kIOReturnUnsupported).
 */
int sm8750_s2idle_cancel(const char *who, const char *why);
/* IOPMrootDomain (FRESH: the drivers about to go down) and IOCPUSleepKernel (before PreSleep): the window for the next suspend. */
void sm8750_s2idle_cancel_window(bool fresh, bool lid_sleep);
/* The root domain received a lid-open notification during the current attempt. */
void sm8750_s2idle_lid_opened(void);
/* IOCPUSleepKernel: sm8750-sleep-cancel-test names the suspend about to happen. */
bool sm8750_s2idle_cancel_test_due(void);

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
/*
 * k27 0069: an explicit restart or power-off has begun (WHO for the log; WAIT: the caller writes a restart reason of its own next):
 * the boot guard never writes the restart reason again. PEHaltRestart's entry (IOPlatformExpert.cpp) and
 * machdep.sm8750_restart_started=1 (Sm8750Dwc3's console reset) call it; sm8750_restart_started() answers whether one has.
 */
void sm8750_restart_begin(const char *who, int wait);
int sm8750_restart_started(void);
void sm8750_reboot_begin(int halt, int panic);
/* k27 0069: erhai-psci-halt, PE_halt_restart through PSCI; machdep.erhai_psci_halt (get 0/1; set 0 done, -1/-2/-3 refused). */
int erhai_psci_halt_get(void);
int erhai_psci_halt_set(int on);
/* Serialized SPMI EE0 PMIC SDAM read/write helpers (defined in machine_routines.c). */
int sm8750_sdam_read8(uint16_t ppid, uint8_t reg, uint8_t *val);
int sm8750_sdam_write8(uint16_t ppid, uint8_t reg, uint8_t val);
/* The bits of MASK only, the others kept, for a byte two users share. */
int sm8750_sdam_update8(uint16_t ppid, uint8_t reg, uint8_t mask, uint8_t val);
/* The same for a path that resets the tablet next: a bounded wait for the SPMI lock, no mapping; -8 when it gave up. */
int sm8750_sdam_update8_now(uint16_t ppid, uint8_t reg, uint8_t mask, uint8_t val);
int sm8750_sdam_write8_now(uint16_t ppid, uint8_t reg, uint8_t val);
/* How the last session ended (erhai_reset_cause.h): a reset path's cause just before its reset; machdep.sm8750_last_reset. */
void erhai_reset_cause_set(uint8_t cause);
size_t erhai_reset_cause_format(char *buf, size_t len);
/* The panic string kept across the reset (erhai-panic-record): written from the panic flow, read into a line for the sysctl. */
void erhai_panic_record_write(unsigned long caller, const char *fmt, va_list *args);
size_t erhai_panic_record_format(char *buf, size_t len);
size_t erhai_panic_area_format(char *buf, size_t len);
const char *erhai_panic_console(uint32_t *len);
/*
 * A CPU that stopped answering (sm8750-sleep's park, the boot guard's check): for each CPU in MASK, what memory says without its
 * help, as "sm8750-stuck:" lines. POKE: each gets a nop IPI first and its interrupts are counted across 20 ms. Thread context.
 */
void sm8750_stuck_dump(const char *who, uint32_t mask, bool poke);
__END_DECLS

#define SM8750_WAKE_NONE         0
#define SM8750_WAKE_ABORTED      1   /* a CPU did not park within 1 s: nothing was suspended */
#define SM8750_WAKE_POWER_KEY    2
#define SM8750_WAKE_LID          3   /* the cover opened (hall gpio80 high) */
#define SM8750_WAKE_USB          4   /* power came in at the USB-C port, or stopped going out */
#define SM8750_WAKE_VOLUME_DOWN  5
#define SM8750_WAKE_TIMER        6   /* sm8750-sleep-max */
#define SM8750_WAKE_IRQ          7   /* an interrupt other than the poll timer was pending */
#define SM8750_WAKE_KEYBOARD     8   /* the keyboard's status line (gpio95, latched by ErhaiKeyboard) */
#define SM8750_WAKE_CANCELLED    9   /* k27 0064: driver veto or stale lid sleep; nothing was suspended */

#endif /* _ARM64_SM8750_PM_H_ */
