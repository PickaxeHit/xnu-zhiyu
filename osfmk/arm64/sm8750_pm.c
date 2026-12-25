/*
 * Copyright (c) 2026 the UniXNU-piano authors. Modifications to XNU under the Apple Public Source License 2.0.
 *
 * k27 0061: sm8750-cpuidle=N, the idle loop through PSCI CPU_SUSPEND (UniXNU-piano docs/power.md §2).
 *
 * Why: under Gunyah (the hypervisor the HLOS runs under at EL1 on SM8750), the HLOS's WFI is trapped (HCR_EL2.TWI) and blocks
 * the vCPU; the physical CPU then idles in Gunyah's idle thread, which executes a plain WFI (clock gating) and calls the
 * firmware's CPU_SUSPEND only when no vCPU of that CPU is active, and a vCPU blocked in WFI counts as active. So XNU's WFI never
 * reaches a retention or power-collapse state. A vCPU that calls PSCI CPU_SUSPEND votes for a state instead, and Gunyah takes
 * the votes to the firmware. (gunyah-hypervisor, BSD-3-Clause, read as the specification: hyp/vm/vcpu/aarch64/src/wfi.c,
 * hyp/core/idle, hyp/vm/psci*.)
 *
 * The states are piano's (its Linux DT, cpus/idle-states and domain-idle-states, read as data), extended StateID format,
 * StateType (bit 30) clear in all of them: retention states, CPU_SUSPEND returns to the caller with the context intact
 * (Gunyah returns SUCCESS; Linux calls them without saving anything); no local-timer-stop, so the arch timer wakes them.
 *
 *   level  name  power_state  cores 0-5 (E) entry/exit/min-residency us    cores 6-7 (P)
 *   1      ret   0x00000004   93 / 129 / 560                                 172 / 130 / 686
 *   2      cl5   0x01000054   2150 / 1983 / 9144 (a cluster's domain)
 *   3      ss3   0x0200c354   2800 / 4400 / 10150 (the CPU subsystem; with no APPS vote left and the LLCC island
 *                                                   reserved, the SoC goes on to CX collapse and DDR self-refresh)
 *
 * The domain states go to PSCI as Linux sends them (cpuidle-psci-domain, read as the specification): a cluster's state only
 * from the last CPU of the cluster to idle, the system's only from the last CPU of all, the domain's param in place of the
 * CPU's (not ORed), in OS-initiated mode, which Linux switches to at boot when PSCI_FEATURES(CPU_SUSPEND) has bit 0 (Gunyah's
 * HLOS gets 3). Here: OSI is set at boot (PSCI_SET_SUSPEND_MODE from the boot CPU before any CPU_SUSPEND) for N >= 2 unless
 * sm8750-cpuidle-pc=1; this CPU's next timer deadline and its cluster's (or every CPU's) must leave the state's min-residency;
 * a DENIED (another CPU woke) falls back to the CPU state at once. Level 3 needs the LLCC island slice reserved
 * (sm8750_llcc_island_ok). A state PSCI rejects as INVALID_PARAMETERS is disabled for that CPU (sm8750_pm_level_off).
 *
 * Choice: the deepest enabled level up to sm8750-cpuidle=N whose min-residency fits before the CPU's next timer deadline
 * (cpu_data rtcPop, what XNU programmed the decrementer with) and whose exit latency fits every latency hold
 * (sm8750_cpuidle_latency_hold: ErhaiTouch's DMA reads, 2000 us), else WFI.
 *
 * sm8750-cpuidle-pd=1 (experimental) asks for the CPU state as a power-down (StateType set). Gunyah then restarts the vCPU at the
 * entry point with the MMU off (vcpu_warm_reset): the reset vector, resume_idle_cpu, start_cpu and arm_init_idle_cpu, XNU's path
 * for power-gated idle, bring it back to cpu_idle_exit(TRUE); sm8750_cpuidle_reset_resume() restores what ArmCpu set up once (the
 * GIC CPU interface) and the decrementer. The test of that path, not a saving: the DT offers no power-down state.
 *
 * Counters per CPU and state (entries, time in the state, in counter ticks) in machdep.sm8750_cpuidle, with the AOP's RPMh sleep
 * counters (aosd, cxsd, ddr: the proof of CX collapse and DDR self-refresh); a line per CPU and the RPMh line on the console
 * every sm8750-cpuidle-period seconds (60; 0 off). machdep.sm8750_cpuidle_level changes the level at run time, up to N.
 */
#include <kern/startup.h>
#include <kern/thread_call.h>
#include <kern/clock.h>
#include <kern/cpu_number.h>
#include <kern/simple_lock.h>
#include <kern/misc_protos.h>
#include <arm/cpu_data_internal.h>
#include <arm/cpu_topology.h>
#include <arm/machine_routines.h>
#include <arm/rtclock.h>
#include <arm64/proc_reg.h>
#include <pexpert/pexpert.h>
#include <vm/pmap.h>
#include <machine/atomic.h>
#include <sys/errno.h>
#include <string.h>
#include <arm64/sm8750_pm.h>
#include <arm64/sm8750_pm_policy.h>
#include <arm64/sm8750_s2idle_policy.h>   /* k27 0064 */
#include <arm64/sm8750_pm_blockers.h>
#include <console/serial_protos.h>
#include <arm64/sm8750_rpmh.h>
#include <arm64/sm8750_pdc.h>
#include <IOKit/IOReturn.h>
#include <arm64/sm8750_ipcc.h>
#include <arm64/erhai_reset_cause.h>   /* the wake-reason byte's high half */

_Static_assert(SM8750_PRINTF_LINE_MAX == SERIAL_CONS_BUF_SIZE - 2u,
    "printf line limit must match XNU SERIAL_CONS_BUF_SIZE");

/* drivers/nvmem/qcom-spmi-sdam.c: PMK8550 SDAM2 (0x40..0x7f); default 0x68 from boards/erhai/board.toml. */
#define SM8750_SDAM2_PPID 0x071u
#ifndef SM8750_SLEEP_SDAM_OFFSET
#define SM8750_SLEEP_SDAM_OFFSET 0x68u
#endif

static bool sm8750_sdam2_ready;

struct sm8750_irq_crumb sm8750_irq_crumbs[MAX_CPUS];

static bool
sm8750_sdam2_ensure_ready(void)
{
	if (!sm8750_sdam2_ready) {
		uint8_t probe = 0u;
		sm8750_sdam2_ready = sm8750_sdam_read8(SM8750_SDAM2_PPID, (uint8_t)SM8750_SLEEP_SDAM_OFFSET, &probe) == 0;
	}
	return sm8750_sdam2_ready;
}

extern kern_return_t armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *),
    void *context, uint32_t *readback, uint64_t *router);
extern kern_return_t armcpu_spi_set_enabled(uint32_t intid, bool enabled);

#if defined(XNU_VM_GUEST)

extern uint32_t ml_psci_conduit;          /* k27 0053: 1 HVC, 2 SMC (the ADT's /psci method) */
#define SM8750_CONDUIT_SMC       2

#define PSCI_VERSION            0x84000000ULL
#define PSCI_CPU_SUSPEND64      0xC4000001ULL
#define PSCI_CPU_OFF            0x84000002ULL
#define PSCI_FEATURES           0x8400000AULL
#define PSCI_SYSTEM_SUSPEND64   0xC400000EULL
#define PSCI_SET_SUSPEND_MODE   0x8400000FULL
#define PSCI_STAT_COUNT64       0xC4000011ULL
#define PSCI_E_DENIED           (-3)

/* A PSCI or vendor-hypervisor call through the conduit; SMCCC lets the callee clobber x0-x17. */
static uint64_t
sm8750_pm_call(uint64_t fn, uint64_t a1, uint64_t a2, uint64_t a3)
{
	register uint64_t x0 __asm__("x0") = fn;
	register uint64_t x1 __asm__("x1") = a1;
	register uint64_t x2 __asm__("x2") = a2;
	register uint64_t x3 __asm__("x3") = a3;
	if (ml_psci_conduit == SM8750_CONDUIT_SMC) {
		__asm__ volatile ("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) : : "x4", "x5", "x6", "x7", "x8", "x9", "x10",
		    "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
	} else {
		__asm__ volatile ("hvc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) : : "x4", "x5", "x6", "x7", "x8", "x9", "x10",
		    "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
	}
	return x0;
}

/* The architected counter (19.2 MHz): what the idle statistics count in, unaffected by the timebase scaling and by k27 0062's
 * move of mach_absolute_time() across a suspend. */
static inline uint64_t
sm8750_counter(void)
{
	__builtin_arm_isb(ISB_SY);
	return __builtin_arm_rsr64("CNTVCT_EL0");
}

#define SM8750_IDLE_LEVELS       SM8750_PM_LEVELS
#define sm8750_idle_e            sm8750_pm_states_e

struct sm8750_idle_cpu {
	const struct sm8750_pm_state *table;
	uint32_t cluster_mask;                  /* the CPUs of this CPU's cluster */
	uint64_t residency_abs[SM8750_IDLE_LEVELS];
	uint64_t entries[SM8750_IDLE_LEVELS];
	uint64_t ticks[SM8750_IDLE_LEVELS];      /* time in the state, counter ticks */
	uint64_t rejected[SM8750_IDLE_LEVELS];
	uint64_t denied[SM8750_IDLE_LEVELS];
	uint8_t  disabled[SM8750_IDLE_LEVELS];
	int64_t  last_error;
	uint64_t reset_resumes;
	/* the summary's previous sample */
	uint64_t seen_ticks[SM8750_IDLE_LEVELS], seen_entries[SM8750_IDLE_LEVELS], seen_at;
	/* power-down (sm8750-cpuidle-pd): what the reset path restores, and the entry being accounted */
	volatile uint32_t pd_pending;
	uint32_t pd_level;
	uint64_t pd_t0;
	uint64_t icc_pmr, icc_bpr1, icc_ctlr, icc_igrpen1, icc_sre;
	bool     ready;
	/* the last idle entry and exit (counter ticks) and the PSCI answer, for sm8750_stuck_dump on another CPU */
	volatile uint64_t crumb_in, crumb_out;
	volatile uint32_t crumb_param;
	volatile int32_t crumb_level, crumb_ret;
} __attribute__((aligned(128)));

static struct sm8750_idle_cpu sm8750_idle[MAX_CPUS];

bool sm8750_cpuidle_on;                     /* the idle loop calls sm8750_cpuidle_enter() */
static int sm8750_cpuidle_max;              /* sm8750-cpuidle=N: the deepest level allowed */
static _Atomic int sm8750_cpuidle_cur;      /* the level in force (machdep.sm8750_cpuidle_level) */
static bool sm8750_cpuidle_pd;              /* sm8750-cpuidle-pd=1 */
static uint32_t sm8750_cpuidle_period = 60; /* sm8750-cpuidle-period=S */
static uint64_t sm8750_resume_pa;           /* the entry point for a power-down: the reset vector */
static thread_call_t sm8750_cpuidle_call;

/* The domains: the CPUs in a PSCI state (or about to enter one), their next deadlines, and the CPUs of each cluster. */
static _Atomic uint32_t sm8750_idle_mask;
static uint64_t sm8750_idle_until[MAX_CPUS];
static uint32_t sm8750_all_mask;
static _Atomic uint32_t sm8750_up_mask;     /* the CPUs that have been idle once */
static bool sm8750_osi_wanted;              /* a domain state is allowed and the firmware has the mode */
static bool sm8750_osi;                     /* OS-initiated mode in force */

/* Exit-latency holds (sm8750_cpuidle_latency_hold): the tightest one, in us. */
#define SM8750_LATENCY_SLOTS     8
static uint32_t sm8750_latency_slot[SM8750_LATENCY_SLOTS];
static _Atomic uint32_t sm8750_latency_us = UINT32_MAX;
static SIMPLE_LOCK_DECLARE(sm8750_latency_lock, 0);

/* What PSCI and Gunyah said at boot (docs/power.md: the probe line). */
static int64_t sm8750_psci_version = -1, sm8750_psci_suspend_features = -1, sm8750_psci_system_suspend = -1,
    sm8750_psci_set_mode = -1, sm8750_psci_cpu_off = -1, sm8750_psci_stat = -1;

#define ICC_PMR_EL1     "S3_0_C4_C6_0"
#define ICC_BPR1_EL1    "S3_0_C12_C12_3"
#define ICC_CTLR_EL1    "S3_0_C12_C12_4"
#define ICC_SRE_EL1     "S3_0_C12_C12_5"
#define ICC_IGRPEN1_EL1 "S3_0_C12_C12_7"

/* ---- the hardware this reads (read only): the AOP's RPMh sleep counters, the APPS RSC, the LLCC island slice ---- */

/*
 * The RPMh sleep statistics in AOP message RAM (piano's Linux DT sram@c3f0000, qcom,rpmh-stats; the record layout of Linux's
 * qcom_stats, read as data): three 32-byte records from 0x48, {u32 name ("aosd", "cxsd", "ddr"), u32 count, u64 last entered,
 * u64 last exited, u64 accumulated}, the times in 19.2 MHz ticks. cxsd and ddr accumulating as fast as the time asleep is
 * what CX collapse and DDR self-refresh look like (Ubuntu's pass criterion).
 */
#define SM8750_RPMH_STATS        0x0C3F0000ULL
#define SM8750_RPMH_RECORDS      0x48
#define SM8750_APPS_RSC_DRV2     0x16520000ULL

static volatile uint32_t *sm8750_rpmh_stats;
static const volatile uint32_t *sm8750_smem;

/* Unified DRV2 transport, cache, and R1 readback state (Linux rpmh-rsc.c / rpmh.c). */
#define SM8750_RPMH_LOCK_TAG     0x584E5532u /* "XNU2" */
uint32_t sm8750_rpmh_drv2_owner = 0;

static volatile uint8_t *sm8750_rsc_drv2;
static volatile uint8_t *sm8750_gcc_disp_ahb;
static volatile uint8_t *sm8750_dispcc_gate;
static volatile uint8_t *sm8750_disp_rsc;
static volatile uint32_t *sm8750_soccp_dstate_reg;   /* TCSR SoCCP D-state (SM8750_SOCCP_DSTATE_PA) */
static uint32_t sm8750_soccp_parked_at;              /* the suspend whose entry first read D3, 0 before */
static uint32_t sm8750_rpmh_ncpt = SM8750_RPMH_MAX_NCPT;
static struct sm8750_rpmh_cache sm8750_rpmh_cache;
static uint32_t sm8750_rpmh_init_state; /* 0: uninit, 1: initing, 2: ready */
static bool sm8750_rpmh_tcs_stuck[SM8750_RPMH_ACTIVE_TCS_CNT];
static uint32_t sm8750_rpmh_tx_count;
static uint32_t sm8750_rpmh_tx_err;
static uint32_t sm8750_rpmh_max_waited_us;
static uint32_t sm8750_rpmh_flush_count;
static uint32_t sm8750_rpmh_flush_busy;
static uint32_t sm8750_rpmh_flush_err;
static uint32_t sm8750_rpmh_last_sleep_cmds;
static uint32_t sm8750_rpmh_last_wake_cmds;
static bool sm8750_rpmh_first_logged;
static bool sm8750_rpmh_first_ok;
static uint32_t sm8750_rpmh_first_tcs;
static uint32_t sm8750_rpmh_first_addr;
static uint32_t sm8750_rpmh_first_data;
static uint32_t sm8750_rpmh_first_rb_addr;
static uint32_t sm8750_rpmh_first_rb_data;
static uint32_t sm8750_rpmh_first_waited_us;
static uint32_t sm8750_rpmh_first_cmd_status;

static inline uint32_t
sm8750_rsc_rd32(uint32_t off)
{
	return *(const volatile uint32_t *)(const volatile void *)(sm8750_rsc_drv2 + off);
}

static inline void
sm8750_rsc_wr32(uint32_t off, uint32_t val)
{
	*(volatile uint32_t *)(volatile void *)(sm8750_rsc_drv2 + off) = val;
	__builtin_arm_dsb(DSB_SY);
}

static uint32_t
sm8750_gcc_disp_ahb_rd32(void *ctx __unused, uint32_t off)
{
	return *(const volatile uint32_t *)(const volatile void *)(sm8750_gcc_disp_ahb + off);
}

static uint32_t
sm8750_dispcc_gate_rd32(void *ctx __unused, uint32_t off)
{
	return *(const volatile uint32_t *)(const volatile void *)(sm8750_dispcc_gate + off);
}

static uint32_t
sm8750_disp_rsc_rd32(void *ctx __unused, uint32_t off)
{
	return *(const volatile uint32_t *)(const volatile void *)(sm8750_disp_rsc + off);
}

static inline uint32_t
sm8750_tcs_off(uint32_t tcs_id, uint32_t reg)
{
	return SM8750_RPMH_TCS_OFFSET + SM8750_RSC_TCS_STRIDE * tcs_id + reg;
}

static inline uint32_t
sm8750_tcs_cmd_off(uint32_t tcs_id, uint32_t cmd_id, uint32_t reg)
{
	return sm8750_tcs_off(tcs_id, reg) + SM8750_RSC_CMD_STRIDE * cmd_id;
}

static void
sm8750_tcs_wr32_sync(uint32_t off, uint32_t val)
{
	sm8750_rsc_wr32(off, val);
	for (uint32_t i = 0; i < 1000u; i++) {
		if (sm8750_rsc_rd32(off) == val) {
			return;
		}
		/* Linux drivers/soc/qcom/rpmh-rsc.c write_tcs_reg_sync */
		delay(1);
	}
}

static void sm8750_rpmh_emit_printf(void *ctx, const char *line);

static void
sm8750_rpmh_ensure_init(void)
{
	if (os_atomic_load(&sm8750_rpmh_init_state, acquire) == 2u) {
		return;
	}
	uint32_t expected = 0u;
	if (!os_atomic_cmpxchg(&sm8750_rpmh_init_state, expected, 1u, acq_rel)) {
		/* Peer thread is mapping DRV2 / seeding cmd-db during early boot. */
		while (os_atomic_load(&sm8750_rpmh_init_state, acquire) == 1u) {
			__builtin_arm_yield();
		}
		return;
	}
	volatile uint8_t *drv2 = (volatile uint8_t *)ml_io_map(SM8750_RPMH_DRV2_PA, SM8750_RPMH_DRV2_SIZE);
	if (drv2 != NULL) {
		sm8750_rsc_drv2 = drv2;
		uint32_t cfg = sm8750_rsc_rd32(SM8750_RSC_DRV_PRNT_CHLD_CFG);
		uint32_t ncpt = (cfg >> SM8750_RSC_NCPT_SHIFT) & SM8750_RSC_NCPT_MASK;
		if (ncpt >= 1u && ncpt <= SM8750_RPMH_MAX_NCPT) {
			sm8750_rpmh_ncpt = ncpt;
		}
	}
	sm8750_gcc_disp_ahb = (volatile uint8_t *)ml_io_map(SM8750_GCC_DISP_AHB_PA, SM8750_GCC_DISP_AHB_SIZE);
	sm8750_dispcc_gate = (volatile uint8_t *)ml_io_map(SM8750_DISPCC_GATE_PA, SM8750_DISPCC_GATE_SIZE);
	sm8750_disp_rsc = (volatile uint8_t *)ml_io_map(SM8750_DISP_RSC_PA, SM8750_DISP_RSC_SIZE);
	sm8750_soccp_dstate_reg = (volatile uint32_t *)ml_io_map(SM8750_SOCCP_DSTATE_PA, 0x1000);
	/* Linux drivers/soc/qcom/cmd-db.c: MEMREMAP_WC on aop-cmd-db@81c60000; map RO unmappable once, then release. */
	const void *cmddb = (const void *)io_map(SM8750_CMD_DB_PA, SM8750_CMD_DB_SIZE, VM_WIMG_WCOMB, VM_PROT_READ, true);
	if (cmddb != NULL) {
		(void)sm8750_rpmh_seed_from_cmddb(&sm8750_rpmh_cache, cmddb, SM8750_CMD_DB_SIZE);
		ml_io_unmap((vm_offset_t)(uintptr_t)cmddb, SM8750_CMD_DB_SIZE);
	}
	if (sm8750_rsc_drv2 != NULL) {
		for (uint32_t t = 0; t < SM8750_RPMH_TOTAL_TCS; t++) {
			uint32_t en = sm8750_rsc_rd32(sm8750_tcs_off(t, SM8750_RSC_TCS_CMD_ENABLE));
			if (t < SM8750_RPMH_ACTIVE_TCS_CNT) {
				/* The boot chain's completed transfers: CMD_ENABLE is cleared, its bus votes stand. */
				for (uint32_t c = 0; c < sm8750_rpmh_ncpt; c++) {
					uint32_t a = sm8750_rsc_rd32(sm8750_tcs_cmd_off(t, c, SM8750_RSC_TCS_CMD_ADDR));
					uint32_t d = sm8750_rsc_rd32(sm8750_tcs_cmd_off(t, c, SM8750_RSC_TCS_CMD_DATA));
					if (sm8750_rpmh_seed_boot_word(&sm8750_rpmh_cache, a, d)) {
						en &= ~(1u << c);
					}
				}
			}
			if (en == 0u) {
				continue;
			}
			uint32_t state = SM8750_RPMH_STATE_ACTIVE;
			if (t >= SM8750_RPMH_SLEEP_TCS_BASE && t < SM8750_RPMH_SLEEP_TCS_BASE + SM8750_RPMH_SLEEP_TCS_CNT) {
				state = SM8750_RPMH_STATE_SLEEP;
			} else if (t >= SM8750_RPMH_WAKE_TCS_BASE) {
				state = SM8750_RPMH_STATE_WAKE;
			}
			for (uint32_t c = 0; c < sm8750_rpmh_ncpt; c++) {
				if ((en & (1u << c)) == 0u) {
					continue;
				}
				uint32_t a = sm8750_rsc_rd32(sm8750_tcs_cmd_off(t, c, SM8750_RSC_TCS_CMD_ADDR));
				uint32_t d = sm8750_rsc_rd32(sm8750_tcs_cmd_off(t, c, SM8750_RSC_TCS_CMD_DATA));
				sm8750_rpmh_seed_tcs_slot(&sm8750_rpmh_cache, state, a, d);
			}
		}
	}
	/*
	 * Hardware limit (Linux sm8750.dtsi RPMHPD_MMCX: dispcc/mdss_mdp/dsi0/dsi1/dp0):
	 * display pipeline registers live under MMCX and XNU relies on UEFI state across
	 * s2idle rather than re-initializing DPU/DSI/PHY on resume; drop once resume re-init exists.
	 */
	sm8750_rpmh_preserve_mmcx_sleep(&sm8750_rpmh_cache);
	printf("sm8750-rpmh: mmcx.lvl preserved across sleep (display pipeline state)\n");
	sm8750_rpmh_emit_boot_votes(&sm8750_rpmh_cache, sm8750_rpmh_emit_printf, NULL);
	const uint32_t dstate = sm8750_soccp_dstate_reg != NULL ? *sm8750_soccp_dstate_reg : UINT32_MAX;
	printf("sm8750-soccp: D-state %#x (%s) at the RPMh init: until a suspend's entry reads D3, its sleep set holds the SoCCP's "
	    "path vote and keeps the boot chain's bus votes\n", dstate, sm8750_soccp_dstate_name(dstate));
	os_atomic_store(&sm8750_rpmh_init_state, 2u, release);
}

static bool
sm8750_rpmh_lock_acquire(boolean_t *istate_out)
{
	boolean_t istate = ml_set_interrupts_enabled(FALSE);
	/* Linux drivers/soc/qcom/rpmh.c / Sm8750Dwc3.cpp 2s DRV-2 busy wait under interrupt lock. */
	for (uint32_t n = 0; n <= 200000u; n++) {
		uint32_t expected = 0u;
		if (__atomic_compare_exchange_n(&sm8750_rpmh_drv2_owner, &expected, SM8750_RPMH_LOCK_TAG,
		    false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
			*istate_out = istate;
			return true;
		}
		if (n == 200000u) {
			break;
		}
		/* Linux drivers/soc/qcom/rpmh.c 2s DRV-2 lock busy wait under interrupt lock */
		delay(10);
	}
	ml_set_interrupts_enabled(istate);
	return false;
}

static void
sm8750_rpmh_lock_release(boolean_t istate)
{
	uint32_t expected = SM8750_RPMH_LOCK_TAG;
	__atomic_compare_exchange_n(&sm8750_rpmh_drv2_owner, &expected, 0u,
	    false, __ATOMIC_RELEASE, __ATOMIC_RELAXED);
	ml_set_interrupts_enabled(istate);
}

static uint32_t
sm8750_rpmh_io_rd32(void *ctx __unused, uint32_t off)
{
	return sm8750_rsc_rd32(off);
}

static void
sm8750_rpmh_io_wr32(void *ctx __unused, uint32_t off, uint32_t val)
{
	sm8750_rsc_wr32(off, val);
}

static void
sm8750_rpmh_io_delay_us(void *ctx __unused, uint32_t us)
{
	delay(us);
}

static kern_return_t
sm8750_rpmh_amc_send_chunk_locked(const struct sm8750_rpmh_cmd *cmds, uint32_t chunk,
    struct sm8750_rpmh_tx_diag *diag)
{
	const struct sm8750_rpmh_io io = {
		.rd32 = sm8750_rpmh_io_rd32,
		.wr32 = sm8750_rpmh_io_wr32,
		.delay_us = sm8750_rpmh_io_delay_us,
		.ctx = NULL,
	};
	return sm8750_rpmh_amc_send_chunk(&io, sm8750_rpmh_tcs_stuck, cmds, chunk, diag);
}

kern_return_t
sm8750_rpmh_write_batch(uint32_t state, const struct sm8750_rpmh_cmd *cmds, uint32_t count)
{
	if (cmds == NULL || count == 0u || state > SM8750_RPMH_STATE_SLEEP) {
		return KERN_INVALID_ARGUMENT;
	}
	sm8750_rpmh_ensure_init();
	if (sm8750_rsc_drv2 == NULL) {
		return KERN_FAILURE;
	}

	boolean_t istate = FALSE;
	if (!sm8750_rpmh_lock_acquire(&istate)) {
		return KERN_OPERATION_TIMED_OUT;
	}

	kern_return_t kr = KERN_SUCCESS;
	bool log_first = false;
	struct sm8750_rpmh_tx_diag first_diag = { 0 };
	uint32_t first_a = cmds[0].addr, first_d = cmds[0].data;

	if (state == SM8750_RPMH_STATE_ACTIVE) {
		uint32_t off = 0u;
		while (off < count) {
			uint32_t chunk = count - off;
			if (chunk > sm8750_rpmh_ncpt) {
				chunk = sm8750_rpmh_ncpt;
			}
			bool rec = (off == 0u && !sm8750_rpmh_first_logged);
			struct sm8750_rpmh_tx_diag diag = { 0 };
			kr = sm8750_rpmh_amc_send_chunk_locked(&cmds[off], chunk, &diag);
			if (kr != KERN_SUCCESS) {
				sm8750_rpmh_tx_err++;
				break;
			}
			if (diag.waited_us > sm8750_rpmh_max_waited_us) {
				sm8750_rpmh_max_waited_us = diag.waited_us;
			}
			for (uint32_t c = 0; c < chunk; c++) {
				(void)sm8750_rpmh_cache_update(&sm8750_rpmh_cache, SM8750_RPMH_STATE_ACTIVE,
				    cmds[off + c].addr, cmds[off + c].data);
			}
			sm8750_rpmh_tx_count += chunk;
			if (rec) {
				sm8750_rpmh_first_logged = true;
				sm8750_rpmh_first_tcs = diag.tcs;
				sm8750_rpmh_first_addr = first_a;
				sm8750_rpmh_first_data = first_d;
				sm8750_rpmh_first_rb_addr = diag.rb_addr;
				sm8750_rpmh_first_rb_data = diag.rb_data;
				sm8750_rpmh_first_waited_us = diag.waited_us;
				sm8750_rpmh_first_cmd_status = diag.cmd0_status;
				sm8750_rpmh_first_ok = (diag.rb_addr == first_a && diag.rb_data == first_d);
				first_diag = diag;
				log_first = true;
			}
			off += chunk;
		}
	} else {
		for (uint32_t c = 0; c < count; c++) {
			(void)sm8750_rpmh_cache_update(&sm8750_rpmh_cache, state, cmds[c].addr, cmds[c].data);
		}
	}

	sm8750_rpmh_lock_release(istate);
	if (log_first) {
		printf("sm8750-rpmh: first write tcs%u addr %#x data %#x readback %#x/%#x (%s) wait %u us cmd0 %#x\n",
		    first_diag.tcs, first_a, first_d, first_diag.rb_addr, first_diag.rb_data,
		    sm8750_rpmh_first_ok ? "ok" : "mismatch", first_diag.waited_us, first_diag.cmd0_status);
	}
	return kr;
}

kern_return_t
sm8750_rpmh_write(uint32_t state, uint32_t addr, uint32_t data)
{
	const struct sm8750_rpmh_cmd cmd = {
		.addr = addr,
		.data = data,
		/* Linux include/soc/qcom/tcs.h struct tcs_cmd */
		.wait = 1u,
	};
	return sm8750_rpmh_write_batch(state, &cmd, 1u);
}

/* The SoCCP's D-state register as it reads now (UINT32_MAX: not mapped); Sm8750Power reads it while it starts the SoCCP. */
uint32_t
sm8750_soccp_dstate(void)
{
	sm8750_rpmh_ensure_init();
	return sm8750_soccp_dstate_reg != NULL ? *sm8750_soccp_dstate_reg : UINT32_MAX;
}

/*
 * A remote processor's proxy vote on an ARC while it starts (Linux's proxy power domains): level at least, over the
 * HLOS's own vote, then (level UINT32_MAX) that vote again; neither enters the cache (sm8750_rpmh_proxy_word).
 */
kern_return_t
sm8750_rpmh_proxy_arc(uint32_t addr, uint32_t level)
{
	sm8750_rpmh_ensure_init();
	if (sm8750_rsc_drv2 == NULL) {
		return KERN_FAILURE;
	}
	boolean_t istate = FALSE;
	if (!sm8750_rpmh_lock_acquire(&istate)) {
		return KERN_OPERATION_TIMED_OUT;
	}
	const struct sm8750_rpmh_cmd cmd = {
		.addr = addr,
		.data = sm8750_rpmh_proxy_word(&sm8750_rpmh_cache, addr, level),
		.wait = 1u,
	};
	struct sm8750_rpmh_tx_diag diag = { 0 };
	const kern_return_t kr = sm8750_rpmh_amc_send_chunk_locked(&cmd, 1u, &diag);
	if (kr != KERN_SUCCESS) {
		sm8750_rpmh_tx_err++;
	} else {
		sm8750_rpmh_tx_count++;
	}
	sm8750_rpmh_lock_release(istate);
	return kr;
}

/*
 * At a suspend's entry, with interrupts on, the one place the gate is set (sm8750_rpmh_soccp_gate): the SoCCP's D-state
 * decides whether this sleep set holds its path vote and the boot chain's bus votes. One line says which.
 */
static void
sm8750_soccp_gate_entry(uint32_t n)
{
	const uint32_t dstate = sm8750_soccp_dstate();
	boolean_t istate = FALSE;
	if (!sm8750_rpmh_lock_acquire(&istate)) {
		printf("sm8750-sleep: suspend %u: SoCCP %s (TCSR %#x); the RPMh lock was busy: the gate stays as it was (%s)\n", n,
		    sm8750_soccp_dstate_name(dstate), dstate, sm8750_rpmh_cache.soccp_parked ? "votes withdrawn" : "votes held");
		return;
	}
	if (sm8750_rpmh_soccp_gate(&sm8750_rpmh_cache, dstate)) {
		sm8750_soccp_parked_at = n;
	}
	const bool parked = sm8750_rpmh_cache.soccp_parked;
	sm8750_rpmh_lock_release(istate);
	if (parked) {
		printf("sm8750-sleep: suspend %u: SoCCP %s (TCSR %#x): votes withdrawn (its image parked in D3 at suspend %u): the boot "
		    "chain's bus votes are 0 asleep (back at the wake), no SoCCP path vote\n", n, sm8750_soccp_dstate_name(dstate), dstate,
		    sm8750_soccp_parked_at);
	} else {
		printf("sm8750-sleep: suspend %u: SoCCP %s (TCSR %#x): votes held: the SoCCP's path vote and the boot chain's bus votes "
		    "stand asleep, so CX stays up this sleep\n", n, sm8750_soccp_dstate_name(dstate), dstate);
	}
}

void
sm8750_rpmh_adsp_handover(void)
{
	sm8750_rpmh_ensure_init();
	boolean_t istate = FALSE;
	if (!sm8750_rpmh_lock_acquire(&istate)) {
		return;
	}
	sm8750_rpmh_mark_adsp_handover(&sm8750_rpmh_cache);
	sm8750_rpmh_lock_release(istate);
}

static void
sm8750_rpmh_write_ctrl_tcs(uint32_t tcs_id, const struct sm8750_rpmh_tcs_batch *b)
{
	if (b->count == 0u) {
		return;
	}
	for (uint32_t c = 0; c < b->count; c++) {
		uint32_t msgid = SM8750_RSC_CMD_MSGID_LEN | SM8750_RSC_CMD_MSGID_WRITE |
		    (b->resp_req[c] ? SM8750_RSC_CMD_MSGID_RESP : 0u);
		sm8750_rsc_wr32(sm8750_tcs_cmd_off(tcs_id, c, SM8750_RSC_TCS_CMD_MSGID), msgid);
		sm8750_rsc_wr32(sm8750_tcs_cmd_off(tcs_id, c, SM8750_RSC_TCS_CMD_ADDR), b->cmds[c].addr);
		sm8750_rsc_wr32(sm8750_tcs_cmd_off(tcs_id, c, SM8750_RSC_TCS_CMD_DATA), b->cmds[c].data);
	}
	uint32_t mask = (b->count == 32u) ? 0xFFFFFFFFu : ((1u << b->count) - 1u);
	sm8750_rsc_wr32(sm8750_tcs_off(tcs_id, SM8750_RSC_TCS_CMD_ENABLE), mask);
}

/* Flush cached sleep/wake TCSes on the last CPU with IRQs masked (Linux rpmh_flush). */
static void
sm8750_rpmh_flush_irqs_off(void)
{
	if (sm8750_rsc_drv2 == NULL || !sm8750_rpmh_cache.dirty) {
		return;
	}
	if (__atomic_load_n(&sm8750_rpmh_drv2_owner, __ATOMIC_ACQUIRE) != 0u) {
		sm8750_rpmh_flush_busy++;
		return;
	}
	for (uint32_t t = 0; t < SM8750_RPMH_ACTIVE_TCS_CNT; t++) {
		if ((sm8750_rsc_rd32(sm8750_tcs_off(t, SM8750_RSC_TCS_STATUS)) & 1u) == 0u ||
		    sm8750_rsc_rd32(sm8750_tcs_off(t, SM8750_RSC_TCS_CMD_ENABLE)) != 0u) {
			sm8750_rpmh_flush_busy++;
			return;
		}
	}
	struct sm8750_rpmh_flush_plan plan;
	if (sm8750_rpmh_plan_flush(&sm8750_rpmh_cache, sm8750_rpmh_ncpt, &plan) != KERN_SUCCESS) {
		sm8750_rpmh_flush_err++;
		return;
	}
	/* Linux rpmh-rsc.c rpmh_rsc_invalidate: clear CMD_ENABLE on SLEEP (3..4) and WAKE (5..6) TCSes. */
	for (uint32_t t = SM8750_RPMH_SLEEP_TCS_BASE; t < SM8750_RPMH_TOTAL_TCS; t++) {
		sm8750_tcs_wr32_sync(sm8750_tcs_off(t, SM8750_RSC_TCS_CMD_ENABLE), 0u);
		sm8750_rsc_wr32(sm8750_tcs_off(t, SM8750_RSC_TCS_CONTROL), 0u);
	}
	for (uint32_t b = 0; b < SM8750_RPMH_SLEEP_TCS_CNT; b++) {
		sm8750_rpmh_write_ctrl_tcs(SM8750_RPMH_SLEEP_TCS_BASE + b, &plan.sleep[b]);
	}
	for (uint32_t b = 0; b < SM8750_RPMH_WAKE_TCS_CNT; b++) {
		sm8750_rpmh_write_ctrl_tcs(SM8750_RPMH_WAKE_TCS_BASE + b, &plan.wake[b]);
	}
	sm8750_rpmh_cache.dirty = false;
	sm8750_rpmh_flush_count++;
	sm8750_rpmh_last_sleep_cmds = plan.total_sleep_cmds;
	sm8750_rpmh_last_wake_cmds = plan.total_wake_cmds;
}

static struct sm8750_rpmh_suspend_snap sm8750_rpmh_snap;
static struct sm8750_disp_rsc_snap sm8750_disp_rsc_snap;
static struct sm8750_ddr_stats_snap sm8750_ddr_stats_entry, sm8750_ddr_stats_wake;
static bool sm8750_smem_absent_logged;

/* Read back actual APPS DRV2 SLEEP/WAKE TCS slots (sm8750.dtsi apps_rsc@16500000 drv-2) with IRQs off. */
static void
sm8750_rpmh_capture_snap_irqs_off(void)
{
	sm8750_rpmh_snap.sleep_count = 0u;
	sm8750_rpmh_snap.wake_count = 0u;
	sm8750_rpmh_snap.cache_count = 0u;
	if (sm8750_rsc_drv2 != NULL) {
		for (uint32_t t = SM8750_RPMH_SLEEP_TCS_BASE; t < SM8750_RPMH_TOTAL_TCS; t++) {
			const uint32_t en = sm8750_rsc_rd32(sm8750_tcs_off(t, SM8750_RSC_TCS_CMD_ENABLE));
			if (en == 0u) {
				continue;
			}
			const bool is_sleep = t < SM8750_RPMH_WAKE_TCS_BASE;
			for (uint32_t idx = 0u; idx < sm8750_rpmh_ncpt; idx++) {
				if ((en & (1u << idx)) == 0u) {
					continue;
				}
				const uint32_t a = sm8750_rsc_rd32(sm8750_tcs_cmd_off(t, idx, SM8750_RSC_TCS_CMD_ADDR));
				const uint32_t d = sm8750_rsc_rd32(sm8750_tcs_cmd_off(t, idx, SM8750_RSC_TCS_CMD_DATA));
				if (is_sleep && sm8750_rpmh_snap.sleep_count < SM8750_RPMH_SLEEP_SLOTS_MAX) {
					sm8750_rpmh_snap.sleep_slots[sm8750_rpmh_snap.sleep_count++] =
					    (struct sm8750_rpmh_tcs_slot_snap){ (uint8_t)t, (uint8_t)idx, a, d };
				} else if (!is_sleep && sm8750_rpmh_snap.wake_count < SM8750_RPMH_WAKE_TCS_CNT * SM8750_RPMH_MAX_NCPT) {
					sm8750_rpmh_snap.wake_slots[sm8750_rpmh_snap.wake_count++] =
					    (struct sm8750_rpmh_tcs_slot_snap){ (uint8_t)t, (uint8_t)idx, a, d };
				}
			}
		}
	}
	for (uint32_t i = 0u; i < sm8750_rpmh_cache.count && sm8750_rpmh_snap.cache_count < SM8750_RPMH_MAX_CACHE; i++) {
		const struct sm8750_rpmh_cache_entry *e = &sm8750_rpmh_cache.entries[i];
		if (e->wake_val != UINT32_MAX || e->sleep_val != UINT32_MAX) {
			sm8750_rpmh_snap.cache[sm8750_rpmh_snap.cache_count++] =
			    (struct sm8750_rpmh_cache_snap){ e->addr, e->wake_val, e->sleep_val };
		}
	}
	if (sm8750_gcc_disp_ahb != NULL && sm8750_dispcc_gate != NULL && sm8750_disp_rsc != NULL) {
		sm8750_disp_rsc_capture(sm8750_gcc_disp_ahb_rd32, sm8750_dispcc_gate_rd32,
		    sm8750_disp_rsc_rd32, NULL, &sm8750_disp_rsc_snap);
	} else {
		sm8750_disp_rsc_capture(NULL, NULL, NULL, NULL, &sm8750_disp_rsc_snap);
	}
	sm8750_ddr_stats_capture(sm8750_rpmh_stats, &sm8750_ddr_stats_entry);
}

static void
sm8750_rpmh_emit_printf(void *ctx __unused, const char *line)
{
	printf("%s\n", line);
}

static void
sm8750_rpmh_log_tcs_snap(uint32_t n)
{
	sm8750_rpmh_format_tcs_snap(&sm8750_rpmh_cache, &sm8750_rpmh_snap, n, sm8750_rpmh_emit_printf, NULL);
	sm8750_disp_rsc_format_snap(&sm8750_rpmh_cache, &sm8750_disp_rsc_snap, n, sm8750_rpmh_emit_printf, NULL);
	sm8750_ddr_stats_capture(sm8750_rpmh_stats, &sm8750_ddr_stats_wake);
	sm8750_ddr_stats_format_delta(&sm8750_ddr_stats_entry, &sm8750_ddr_stats_wake, n, sm8750_rpmh_emit_printf, NULL);
}

static inline void
sm8750_append_fmt(size_t *pos, size_t len, int rc)
{
	if (rc <= 0 || len == 0) {
		return;
	}
	const size_t add = (size_t)rc;
	if (*pos + add < len) {
		*pos += add;
	} else {
		*pos = len - 1;
	}
}

static uint64_t
sm8750_rd64(volatile uint32_t *p)
{
	uint32_t hi, lo;
	do {
		hi = p[1];
		lo = p[0];
	} while (p[1] != hi);
	return ((uint64_t)hi << 32) | lo;
}

static size_t
sm8750_rpmh_line(char *buf, size_t len)
{
	if (sm8750_rpmh_stats == NULL) {
		return (size_t)snprintf(buf, len, "not mapped");
	}
	size_t n = 0;
	for (int r = 0; r < 3; r++) {
		volatile uint32_t *rec = sm8750_rpmh_stats + (SM8750_RPMH_RECORDS + 32 * r) / 4;
		uint32_t name = rec[0], count = rec[1];
		uint64_t acc = sm8750_rd64(rec + 6);
		uint64_t ms = acc / 19200;
		char tag[5];
		for (int c = 0; c < 4; c++) {
			char ch = (char)((name >> (8 * c)) & 0xff);
			tag[c] = ch >= 0x20 && ch < 0x7f ? ch : '.';
		}
		tag[4] = 0;
		n += (size_t)snprintf(buf + n, len > n ? len - n : 0, "%s%s %u entries %llu.%03llu s", r ? ", " : "", tag, count,
		    ms / 1000, ms % 1000);
	}
	return n;
}

/*
 * SMEM subsystem sleep stats (Linux drivers/soc/qcom/qcom_stats.c and drivers/soc/qcom/smem.c):
 * prints each present subsystem as "<name> <count>/<sec>.<ms>s[*]", where "*" marks a subsystem
 * currently in sleep (last_entered_at > last_exited_at, accumulated adjusted by now - entered).
 */
static size_t
sm8750_smem_sleep_line(char *buf, size_t len)
{
	if (sm8750_smem == NULL) {
		size_t n = 0;
		sm8750_append_fmt(&n, len, snprintf(buf, len, "not mapped"));
		return n;
	}
	const uint64_t now = sm8750_counter();
	size_t n = 0;
	unsigned shown = 0;
	for (size_t i = 0; i < SM8750_SMEM_SUBSYS_COUNT; i++) {
		const struct sm8750_smem_subsys_desc *d = &sm8750_smem_subsystems[i];
		struct sm8750_smem_sleep_stat st;
		if (!sm8750_smem_read_sleep_stat(sm8750_smem, SM8750_SMEM_SIZE, d->pid, d->item, now, &st)) {
			continue;
		}
		const uint64_t ms = st.accumulated / 19200ULL;
		sm8750_append_fmt(&n, len, snprintf(buf + n, len > n ? len - n : 0, "%s%s %u/%llu.%03llus%s",
		    shown ? " " : "", d->name, st.count, ms / 1000ULL, ms % 1000ULL, st.in_sleep ? "*" : ""));
		shown++;
	}
	if (shown == 0) {
		struct sm8750_smem_part gpart;
		const bool has_toc = sm8750_smem_find_partition(sm8750_smem, SM8750_SMEM_SIZE,
		    SM8750_SMEM_GLOBAL_HOST, SM8750_SMEM_GLOBAL_HOST, &gpart);
		sm8750_append_fmt(&n, len, snprintf(buf, len, "%s", has_toc ? "none" : "no-toc"));
	}
	return n;
}

/*
 * The LLCC island check, before any ss3. Ubuntu on this tablet found that with the island slice's ways only as bonus ways (the
 * upstream SM8750 table), every system sleep that reached CX collapse reset the SoC (PS_HOLD), and that reserving them (the
 * downstream table) cured it (UniXNU-piano docs/ubuntu-history/kernel.md §2.2; the facts of its llcc-qcom change, GPL, read
 * as data only). Natively nothing programs the LLCC slices, so the boot chain's table applies. LLCC v6 (SM8750): slice n's
 * TRP_ATTR0 (reserved ways) at 0x41000 + 64 n and TRP_ATTR1 (bonus ways) at +8, through the broadcast base 0x26800000;
 * ISLAND1 is SCID 12 and needs reserved ways 0x7fffffff and no bonus ways. Read only.
 */
#define SM8750_LLCC_BROADCAST    0x26800000ULL
#define SM8750_LLCC_TRP_ATTR     0x41000ULL
#define SM8750_LLCC_ISLAND1      12

static int sm8750_llcc_island = -1;   /* -1 not read, 0 not reserved, 1 reserved */
static uint32_t sm8750_llcc_res, sm8750_llcc_bonus;
static uint32_t sm8750_llcc_override;  /* sm8750-llcc-island-ok=1: ss3 even so (an experiment that may reset the SoC) */
static uint32_t sm8750_llcc_early = 1; /* pre-ADSP SCID 12 reservation at EARLY_BOOT; sm8750-llcc-early=0 skips it */
static bool sm8750_llcc_early_programmed;
static volatile uint32_t *sm8750_llcc_trp;   /* k27 0064: the TRP_ATTR page, kept for the readings at each decision */

/*
 * Pre-ADSP LLCC ISLAND1 (SCID 12) reservation at EARLY_BOOT (unless sm8750-llcc-early=0), before any
 * kext starts ADSP PAS, matching Linux CONFIG_QCOM_LLCC=y probe order (drivers/soc/qcom/llcc-qcom.c
 * sm8750_data / _qcom_llcc_cfg_program_v6, arch/arm64/boot/dts/qcom/sm8750.dtsi): writes and ATTR0..3
 * go through the broadcast OR view, num_banks comes from bank0 COMMON_STATUS0, and TRP_STATUS uses
 * the broadcast AND view.
 */
static void
sm8750_llcc_early_program(volatile uint32_t *trp)
{
	const volatile uint32_t *hw_page = (const volatile uint32_t *)io_map(
	    SM8750_LLCC_BCAST_OR_PA + SM8750_LLCC_V6_HW_INFO_OFF, 0x1000, VM_WIMG_IO, VM_PROT_READ, true);
	const volatile uint32_t *stat_page = (const volatile uint32_t *)io_map(
	    SM8750_LLCC_BCAST_AND_PA + (SM8750_LLCC_ISLAND1_STAT & ~0xfffu), 0x1000, VM_WIMG_IO, VM_PROT_READ, true);
	const volatile uint32_t *bank0_page = (const volatile uint32_t *)io_map(
	    SM8750_LLCC_BANK0_PA + (SM8750_LLCC_V6_STATUS0_OFF & ~0xfffu), 0x1000, VM_WIMG_IO, VM_PROT_READ, true);
	if (hw_page == NULL || stat_page == NULL || bank0_page == NULL) {
		printf("sm8750-pm: LLCC ISLAND1 (SCID 12) sm8750-llcc-early=1: auxiliary windows failed to map; nothing written\n");
		goto out_unmap;
	}
	const uint32_t attr_base = (SM8750_LLCC_ISLAND1 * 64u) / 4u;
	const uint32_t hw_info = hw_page[0];
	const uint32_t status0 = bank0_page[(SM8750_LLCC_V6_STATUS0_OFF & 0xfffu) / 4u];
	const uint32_t trp_stat = stat_page[(SM8750_LLCC_ISLAND1_STAT & 0xfffu) / 4u];
	const uint32_t or_attr0 = trp[attr_base + 0u];
	const uint32_t or_attr1 = trp[attr_base + 2u];
	const uint32_t or_attr2 = trp[attr_base + 4u];
	const uint32_t or_attr3 = trp[attr_base + 5u];
	const struct sm8750_llcc_plan plan = sm8750_llcc_plan_island1(
	    hw_info, status0, trp_stat, or_attr0, or_attr1, or_attr2, or_attr3);
	printf("sm8750-pm: LLCC ISLAND1 (SCID 12) sm8750-llcc-early=1: pre-ADSP hw-info %#x, status0 %#x (%u banks), "
	    "trp_status(AND) %#x, ATTR0 %#x, ATTR1 %#x, ATTR2 %#x, ATTR3 %#x\n",
	    hw_info, status0, plan.banks, trp_stat, or_attr0, or_attr1, or_attr2, or_attr3);
	if (plan.status == SM8750_LLCC_PLAN_ALREADY_RESERVED) {
		printf("sm8750-pm: LLCC ISLAND1 (SCID 12) sm8750-llcc-early=1: already reserved; nothing written\n");
		goto out_unmap;
	}
	if (plan.status != SM8750_LLCC_PLAN_PROGRAM) {
		const char *why = plan.status == SM8750_LLCC_PLAN_ACTIVE ? "SCID 12 active" :
		    plan.status == SM8750_LLCC_PLAN_BAD_BANKS ? "invalid bank count" : "LLCC v6 not accessible";
		printf("sm8750-pm: LLCC ISLAND1 (SCID 12) sm8750-llcc-early=1: refused (%s); nothing written\n", why);
		goto out_unmap;
	}
	trp[attr_base + 0u] = plan.attr0_want;
	__builtin_arm_dsb(DSB_SY);
	trp[attr_base + 2u] = plan.attr1_want;
	__builtin_arm_dsb(DSB_SY);
	if (plan.write_attr2) {
		trp[attr_base + 4u] = plan.attr2_want;
		__builtin_arm_dsb(DSB_SY);
	}
	if (plan.write_attr3) {
		trp[attr_base + 5u] = plan.attr3_want;
		__builtin_arm_dsb(DSB_SY);
	}
	const uint32_t rb_or0 = trp[attr_base + 0u];
	const uint32_t rb_or1 = trp[attr_base + 2u];
	const uint32_t rb_or2 = trp[attr_base + 4u];
	const uint32_t rb_or3 = trp[attr_base + 5u];
	if (sm8750_llcc_verify_island1(&plan, rb_or0, rb_or1, rb_or2, rb_or3)) {
		sm8750_llcc_early_programmed = true;
		printf("sm8750-pm: LLCC ISLAND1 (SCID 12) sm8750-llcc-early=1: programmed and verified: "
		    "ATTR0 %#x, ATTR1 %#x, ATTR2 %#x, ATTR3 %#x\n",
		    rb_or0, rb_or1, rb_or2, rb_or3);
		goto out_unmap;
	}
	printf("sm8750-pm: LLCC ISLAND1 (SCID 12) sm8750-llcc-early=1: readback mismatch "
	    "(ATTR0 %#x, ATTR1 %#x, ATTR2 %#x, ATTR3 %#x); restoring\n",
	    rb_or0, rb_or1, rb_or2, rb_or3);
	if (plan.write_attr3) {
		trp[attr_base + 5u] = or_attr3;
		__builtin_arm_dsb(DSB_SY);
	}
	if (plan.write_attr2) {
		trp[attr_base + 4u] = or_attr2;
		__builtin_arm_dsb(DSB_SY);
	}
	trp[attr_base + 2u] = or_attr1;
	__builtin_arm_dsb(DSB_SY);
	trp[attr_base + 0u] = or_attr0;
	__builtin_arm_dsb(DSB_SY);
out_unmap:
	if (bank0_page != NULL) {
		ml_io_unmap((vm_offset_t)(uintptr_t)bank0_page, 0x1000);
	}
	if (stat_page != NULL) {
		ml_io_unmap((vm_offset_t)(uintptr_t)stat_page, 0x1000);
	}
	if (hw_page != NULL) {
		ml_io_unmap((vm_offset_t)(uintptr_t)hw_page, 0x1000);
	}
}

/*
 * The slices of llcc-qcom.c sm8750_data that something here uses: those Linux activates at probe, and the GPU's two. Until a
 * slice is active its traffic goes to the DRAM uncached, and nothing before the kernel activates one.
 */
static const struct {
	const char *name;
	uint32_t id, kib;
	bool fixed, write_scid, write_cacheable;
} sm8750_llcc_slices[] = {
	{ "CPUSS", 1, 5120, .write_scid = true },
	{ "GPU", 9, 5632, .fixed = true, .write_scid = true, .write_cacheable = true },
	{ "GPUHTW", 11, 512, .fixed = true },
	{ "MMUHWT", 18, 768, .fixed = true },
	{ "WRCACHE", 31, 512, .fixed = true },
};

static void
sm8750_llcc_activate(void)
{
	const volatile uint32_t *bank0 = (const volatile uint32_t *)io_map(
	    SM8750_LLCC_BANK0_PA + (SM8750_LLCC_V6_STATUS0_OFF & ~0xfffu), 0x1000, VM_WIMG_IO, VM_PROT_READ, true);
	const volatile uint32_t *every = (const volatile uint32_t *)io_map(
	    SM8750_LLCC_BCAST_AND_PA, 0x20000, VM_WIMG_IO, VM_PROT_READ, true);
	volatile uint32_t *any = (volatile uint32_t *)io_map(
	    SM8750_LLCC_BCAST_OR_PA, 0x43000, VM_WIMG_IO, VM_PROT_READ | VM_PROT_WRITE, true);
	const uint32_t banks = bank0[(SM8750_LLCC_V6_STATUS0_OFF & 0xfffu) / 4u] >> 28;

	for (size_t i = 0; banks != 0 && i < sizeof(sm8750_llcc_slices) / sizeof(sm8750_llcc_slices[0]); i++) {
		const uint32_t id = sm8750_llcc_slices[i].id;
		volatile uint32_t *attr = any + (0x41000u + 64u * id) / 4u, *control = any + id * 0x1000u / 4u;
		const uint32_t found = control[1];
		uint32_t us = 0;

		attr[0] = 0;                                                    /* reserved ways */
		attr[2] = 0xffffffffu;                                          /* bonus ways */
		attr[4] = (sm8750_llcc_slices[i].fixed ? 1u << 8 : 0u) | 1u << 12;      /* fixed size, priority 1 */
		attr[5] = sm8750_llcc_slices[i].kib * 1024u / banks / 64u;
		if (sm8750_llcc_slices[i].write_scid) {
			any[0x42080u / 4u] |= 1u << id;
		}
		if (sm8750_llcc_slices[i].write_cacheable) {
			any[0x42088u / 4u] |= 1u << id;
		}
		__builtin_arm_dsb(DSB_SY);
		control[0] = 1u << 1 | 1u << 0;                                 /* activate, trigger */
		__builtin_arm_dsb(DSB_SY);
		control[0] = 1u << 1;
		__builtin_arm_dsb(DSB_SY);
		/* Complete on every bank, inactive on none. */
		while ((!(every[id * 0x1000u / 4u + 1] & 1u << 4) || (control[1] & 1u << 1)) && us++ < 100) {
			delay(1);
		}
		printf("sm8750-pm: LLCC %s (SCID %u) %u KiB: status %#x -> %#x after %u us\n", sm8750_llcc_slices[i].name, id,
		    sm8750_llcc_slices[i].kib, found, control[1], us);
		control[2] = 1;                                                 /* clear the completion */
		__builtin_arm_dsb(DSB_SY);
	}
	ml_io_unmap((vm_offset_t)any, 0x43000);
	ml_io_unmap((vm_offset_t)every, 0x20000);
	ml_io_unmap((vm_offset_t)bank0, 0x1000);
}

/* The boot reading (thread context: the first call maps the window and logs it). */
static bool
sm8750_llcc_island_ok(void)
{
	if (sm8750_llcc_island < 0) {
		PE_parse_boot_argn("sm8750-llcc-early", &sm8750_llcc_early, sizeof(sm8750_llcc_early));
		volatile uint32_t *trp = sm8750_llcc_early == 1 ?
		    (volatile uint32_t *)ml_io_map(SM8750_LLCC_BROADCAST + SM8750_LLCC_TRP_ATTR, 0x1000) :
		    (volatile uint32_t *)ml_io_map_with_prot(SM8750_LLCC_BROADCAST + SM8750_LLCC_TRP_ATTR, 0x1000, VM_PROT_READ);
		sm8750_llcc_trp = trp;
		if (trp == NULL) {
			sm8750_llcc_island = 0;
			printf("sm8750-pm: the LLCC broadcast window does not map: the island slice is not known to be reserved\n");
		} else {
			if (sm8750_llcc_early == 1) {
				sm8750_llcc_early_program(trp);
				sm8750_llcc_activate();
			}
			sm8750_llcc_res = trp[(SM8750_LLCC_ISLAND1 * 64) / 4];
			sm8750_llcc_bonus = trp[(SM8750_LLCC_ISLAND1 * 64 + 8) / 4];
			sm8750_llcc_island = sm8750_pm_llcc_island_ok(sm8750_llcc_res, sm8750_llcc_bonus);
			printf("sm8750-pm: LLCC ISLAND1 (SCID 12): reserved ways %#x, bonus ways %#x: %s\n", sm8750_llcc_res, sm8750_llcc_bonus,
			    sm8750_llcc_island ? "reserved, as CX collapse needs" :
			    "NOT reserved: a CX collapse in sleep would reset the SoC (as Ubuntu found); ss3 stays off");
		}
		PE_parse_boot_argn("sm8750-llcc-island-ok", &sm8750_llcc_override, sizeof(sm8750_llcc_override));
	}
	return sm8750_llcc_island == 1 || sm8750_llcc_override == 1;
}

/* ==== k27 0064 begin: the LLCC island at each decision ==== */
/*
 * sm8750-llcc-island-live=1: ss3 is decided on the two words read at that decision, not on the boot reading above (which comes
 * before any kext, so a slice Sm8750Gpu programs later, sm8750-llcc-island=1, stayed "NOT reserved" here). The idle loop reads
 * them only when every other condition of ss3 holds (sm8750_s2idle_policy.h sm8750_pm_pick_domain_island), a suspend at its entry.
 * Read only, the same two loads as the boot reading, through the window it mapped. Off (the default): the boot reading, as 0061.
 */
static uint32_t sm8750_llcc_live;                  /* sm8750-llcc-island-live=1 */
static _Atomic uint64_t sm8750_llcc_live_reads, sm8750_llcc_live_reserved;
static _Atomic uint32_t sm8750_llcc_live_res, sm8750_llcc_live_bonus;
static _Atomic int sm8750_llcc_live_seen = -1;     /* the last reading's verdict: -1 none, 0 not reserved, 1 reserved */
static int sm8750_llcc_live_said = -1;             /* the verdict last put on the console */

/* The two words now (any context, interrupts masked included: two loads); the verdict for ss3. */
static bool
sm8750_llcc_island_now(void)
{
	volatile uint32_t *trp = sm8750_llcc_trp;
	uint32_t res = 0, bonus = 0;
	if (trp != NULL) {
		res = trp[(SM8750_LLCC_ISLAND1 * 64) / 4];
		bonus = trp[(SM8750_LLCC_ISLAND1 * 64 + 8) / 4];
	}
	const bool reserved = trp != NULL && sm8750_pm_llcc_island_ok(res, bonus);
	os_atomic_inc(&sm8750_llcc_live_reads, relaxed);
	if (reserved) {
		os_atomic_inc(&sm8750_llcc_live_reserved, relaxed);
	}
	os_atomic_store(&sm8750_llcc_live_res, res, relaxed);
	os_atomic_store(&sm8750_llcc_live_bonus, bonus, relaxed);
	os_atomic_store(&sm8750_llcc_live_seen, reserved ? 1 : 0, relaxed);
	return sm8750_llcc_ss3_verdict(sm8750_llcc_override == 1, trp != NULL, res, bonus);
}

static bool
sm8750_llcc_island_cb(void *ctx __unused)
{
	return sm8750_llcc_island_now();
}

/* ss3's island condition for a decision in thread context (a suspend's level): live, the reading now; else the boot reading. */
static bool
sm8750_llcc_ss3_ok(void)
{
	if (sm8750_llcc_live) {
		(void)sm8750_llcc_island_ok();      /* the window (mapped once, with the boot line) */
		return sm8750_llcc_island_now();
	}
	return sm8750_llcc_island_ok();
}

/* Boot: the argument (1 only), and the window mapped first, while that is still allowed (the idle loop cannot map). */
static void
sm8750_llcc_live_init(void)
{
	uint32_t on = 0;
	if (sm8750_llcc_live || !PE_parse_boot_argn("sm8750-llcc-island-live", &on, sizeof(on)) || on != 1) {
		return;
	}
	(void)sm8750_llcc_island_ok();
	sm8750_llcc_live = 1;
	printf("sm8750-pm: LLCC ISLAND1 read again at each ss3 decision (sm8750-llcc-island-live=1): ss3 follows the slice as it is "
	    "then (a programming by Sm8750Gpu counts), not the boot reading above%s\n", sm8750_llcc_trp ? "" : "; the window did not map: never");
}

/* Thread context (the cpuidle summary, a suspend's entry): a line when the live verdict changed since the last one. */
static void
sm8750_llcc_live_log(const char *who)
{
	if (!sm8750_llcc_live) {
		return;
	}
	const int seen = os_atomic_load(&sm8750_llcc_live_seen, relaxed);
	if (!sm8750_llcc_live_due(seen, &sm8750_llcc_live_said)) {
		return;
	}
	printf("%s: LLCC ISLAND1 (SCID 12) now %s: reserved ways %#x, bonus ways %#x (read at an ss3 decision; %llu reads, %llu of them "
	    "reserved): %s\n", who, seen ? "reserved" : "NOT reserved", os_atomic_load(&sm8750_llcc_live_res, relaxed),
	    os_atomic_load(&sm8750_llcc_live_bonus, relaxed), os_atomic_load(&sm8750_llcc_live_reads, relaxed),
	    os_atomic_load(&sm8750_llcc_live_reserved, relaxed), seen ? "ss3 allowed" : "ss3 stays off until it is");
}

static size_t
sm8750_llcc_line(char *buf, size_t len)
{
	if (!sm8750_llcc_live) {
		return (size_t)snprintf(buf, len, "LLCC island %s", sm8750_llcc_island < 0 ? "not read" :
		           sm8750_llcc_island ? "reserved" : "not reserved");
	}
	const int seen = os_atomic_load(&sm8750_llcc_live_seen, relaxed);
	return (size_t)snprintf(buf, len, "LLCC island %s (live: %llu reads, %llu reserved, last %#x/%#x; boot %s)", seen < 0 ?
	           "not read yet" : seen ? "reserved" : "not reserved", os_atomic_load(&sm8750_llcc_live_reads, relaxed),
	           os_atomic_load(&sm8750_llcc_live_reserved, relaxed), os_atomic_load(&sm8750_llcc_live_res, relaxed),
	           os_atomic_load(&sm8750_llcc_live_bonus, relaxed), sm8750_llcc_island < 0 ? "not read" : sm8750_llcc_island ? "reserved" :
	           "not reserved");
}
/* ==== k27 0064 end ==== */

static void
sm8750_pm_probe(void)
{
	if (sm8750_psci_version >= 0) {
		return;
	}
	sm8750_psci_version = (int64_t)(int32_t)sm8750_pm_call(PSCI_VERSION, 0, 0, 0);   /* SMC32 calls: an int32 in w0 */
	sm8750_psci_suspend_features = (int64_t)(int32_t)sm8750_pm_call(PSCI_FEATURES, PSCI_CPU_SUSPEND64, 0, 0);
	sm8750_psci_system_suspend = (int64_t)(int32_t)sm8750_pm_call(PSCI_FEATURES, PSCI_SYSTEM_SUSPEND64, 0, 0);
	sm8750_psci_set_mode = (int64_t)(int32_t)sm8750_pm_call(PSCI_FEATURES, PSCI_SET_SUSPEND_MODE, 0, 0);
	sm8750_psci_cpu_off = (int64_t)(int32_t)sm8750_pm_call(PSCI_FEATURES, PSCI_CPU_OFF, 0, 0);
	sm8750_psci_stat = (int64_t)(int32_t)sm8750_pm_call(PSCI_FEATURES, PSCI_STAT_COUNT64, 0, 0);
	printf("sm8750-pm: PSCI version %#llx; FEATURES: CPU_SUSPEND %lld (%s StateID%s), SYSTEM_SUSPEND %lld, SET_SUSPEND_MODE %lld, "
	    "CPU_OFF %lld, STAT_COUNT %lld\n", sm8750_psci_version, sm8750_psci_suspend_features,
	    sm8750_psci_suspend_features >= 0 && (sm8750_psci_suspend_features & 2) ? "extended" : "original",
	    sm8750_psci_suspend_features >= 0 && (sm8750_psci_suspend_features & 1) ? ", OS-initiated mode supported" : "",
	    sm8750_psci_system_suspend, sm8750_psci_set_mode, sm8750_psci_cpu_off, sm8750_psci_stat);
	sm8750_rpmh_ensure_init();
	const volatile uint32_t *rsc = (const volatile uint32_t *)(const volatile void *)sm8750_rsc_drv2;
	sm8750_rpmh_stats = (volatile uint32_t *)ml_io_map(SM8750_RPMH_STATS, 0x1000);
	sm8750_smem = (const volatile uint32_t *)ml_io_map_with_prot(SM8750_SMEM_PA, SM8750_SMEM_SIZE, VM_PROT_READ);
	char line[160], smem_line[384];
	sm8750_rpmh_line(line, sizeof(line));
	printf("sm8750-pm: APPS RSC DRV2 id %#x, solver config %#x (hardware solver %s); RPMh sleep: %s\n", rsc ? rsc[0] : 0,
	    rsc ? rsc[1] : 0, rsc && (rsc[1] & (1u << 24)) ? "on" : "off", line);
	sm8750_smem_sleep_line(smem_line, sizeof(smem_line));
	printf("sm8750-pm: sleep blockers at boot: smem %s\n", smem_line);
}

/* ---- the choice ---- */

/*
 * The last CPU to come up allows the PSCI states. The firmware can lose the wakeup of a CPU that is suspended while another one
 * is powered on: that CPU never runs again. Linux registers its PSCI idle states after every CPU is up as well.
 */
static void
sm8750_idle_all_up(void)
{
	sm8750_osi = sm8750_osi_wanted && (int32_t)sm8750_pm_call(PSCI_SET_SUSPEND_MODE, 1, 0, 0) == 0;
	os_atomic_store(&sm8750_cpuidle_cur, sm8750_cpuidle_max, release);
}

static void
sm8750_idle_cpu_setup(cpu_data_t *cdp, struct sm8750_idle_cpu *pc)
{
	pc->table = cdp->cpu_cluster_type == CLUSTER_TYPE_P ? sm8750_pm_states_p : sm8750_pm_states_e;
	for (int l = 0; l < SM8750_IDLE_LEVELS; l++) {
		nanoseconds_to_absolutetime((uint64_t)pc->table[l].residency_us * NSEC_PER_USEC, &pc->residency_abs[l]);
	}
	const ml_topology_info_t *t = ml_get_topology_info();
	pc->cluster_mask = 0;
	for (unsigned i = 0; i < t->num_cpus; i++) {
		if (t->cpus[i].cluster_id == cdp->cpu_cluster_id && t->cpus[i].cpu_id < MAX_CPUS) {
			pc->cluster_mask |= 1u << t->cpus[i].cpu_id;
		}
	}
	pc->seen_at = sm8750_counter();
	pc->ready = true;
	if (os_atomic_or(&sm8750_up_mask, 1u << cdp->cpu_number, acq_rel) == sm8750_all_mask) {
		sm8750_idle_all_up();
	}
}

/* The earliest deadline of the CPUs in MASK (all in the idle mask); acquire after reading the mask. */
static uint64_t
sm8750_domain_until(uint32_t mask)
{
	uint64_t until = UINT64_MAX;
	for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
		if ((mask & (1u << cpu)) && os_atomic_load(&sm8750_idle_until[cpu], relaxed) < until) {
			until = os_atomic_load(&sm8750_idle_until[cpu], relaxed);
		}
	}
	return until;
}

/*
 * The level for CPU, idle until UNTIL (abs), at most MAX; 0 is WFI (sm8750_pm_policy.h decides). With a level >= 1 the CPU's bit
 * is set in the idle mask (sm8750_idle_do clears it after CPU_SUSPEND) and *param is the power_state.
 */
static int
sm8750_idle_pick(struct sm8750_idle_cpu *pc, int cpu, int max, uint64_t now, uint64_t until, uint32_t *param)
{
	struct sm8750_pm_pick p = {
		.table = pc->table, .residency = pc->residency_abs, .disabled = pc->disabled, .max = max, .now = now, .until = until,
		.latency_us = os_atomic_load(&sm8750_latency_us, relaxed), .cluster_mask = pc->cluster_mask, .all_mask = sm8750_all_mask,
		.ss3_ok = sm8750_llcc_island == 1 || sm8750_llcc_override == 1,
	};
	if (sm8750_pm_pick_cpu(&p) == 0) {
		return 0;
	}
	os_atomic_store(&sm8750_idle_until[cpu], until, relaxed);
	p.idle = os_atomic_or_orig(&sm8750_idle_mask, 1u << cpu, acq_rel) | (1u << cpu);
	if (max >= 2 && (p.idle & p.cluster_mask) == p.cluster_mask) {
		p.cluster_until = sm8750_domain_until(p.cluster_mask);
		if (max >= 3 && (p.idle & p.all_mask) == p.all_mask) {
			p.all_until = sm8750_domain_until(p.all_mask);
		}
	}
	if (max >= 3 && sm8750_llcc_live) {
		/* k27 0064: the island read at the ss3 decision itself, and only there */
		return sm8750_pm_pick_domain_island(&p, param, sm8750_llcc_island_cb, NULL);
	}
	return sm8750_pm_pick_domain(&p, param);
}

static inline void
sm8750_idle_crumb(struct sm8750_idle_cpu *pc, int level, uint32_t param)
{
	pc->crumb_level = level;
	pc->crumb_param = param;
	pc->crumb_ret = 0;
	pc->crumb_in = sm8750_counter();
}

/*
 * Enter LEVEL (0: WFI) with interrupts masked, POWER_STATE its param; T0 the counter when the idle period started. Returns the
 * level that was in force. ALLOW_PD: the idle loop only (a power-down comes back through cpu_idle_exit, into the idle thread).
 */
static int
sm8750_idle_do(cpu_data_t *cdp, struct sm8750_idle_cpu *pc, int level, uint32_t power_state, uint64_t t0, bool allow_pd)
{
	const int cpu = cdp->cpu_number;
	if (level > 0) {
		uint32_t param = power_state;
		if (allow_pd && sm8750_cpuidle_pd && level == 1) {
			param |= SM8750_PM_POWER_DOWN;
			pc->icc_pmr = __builtin_arm_rsr64(ICC_PMR_EL1);
			pc->icc_bpr1 = __builtin_arm_rsr64(ICC_BPR1_EL1);
			pc->icc_ctlr = __builtin_arm_rsr64(ICC_CTLR_EL1);
			pc->icc_igrpen1 = __builtin_arm_rsr64(ICC_IGRPEN1_EL1);
			pc->icc_sre = __builtin_arm_rsr64(ICC_SRE_EL1);
			pc->pd_level = (uint32_t)level;
			pc->pd_t0 = t0;
			pc->pd_pending = 1;
			__builtin_arm_dsb(DSB_SY);
		}
		sm8750_idle_crumb(pc, level, param);
		int64_t r = (int64_t)sm8750_pm_call(PSCI_CPU_SUSPEND64, param, sm8750_resume_pa, (uint64_t)cpu);
		if (r == PSCI_E_DENIED && level >= 2) {
			/* OSI: a CPU of the domain was not suspended after all; this CPU's own state instead */
			pc->denied[level]++;
			level = 1;
			sm8750_idle_crumb(pc, level, pc->table[1].param);
			r = (int64_t)sm8750_pm_call(PSCI_CPU_SUSPEND64, pc->table[1].param, sm8750_resume_pa, (uint64_t)cpu);
		}
		pc->crumb_ret = (int32_t)r;
		pc->pd_pending = 0;
		os_atomic_andnot(&sm8750_idle_mask, 1u << cpu, release);
		if (r != 0) {
			pc->rejected[level]++;
			pc->last_error = r;
			if (sm8750_pm_level_off(r)) {
				pc->disabled[level] = 1;
			}
			__builtin_arm_dsb(DSB_SY);
			__builtin_arm_wfi();
			level = 0;
		}
	} else {
		sm8750_idle_crumb(pc, 0, 0);
		__builtin_arm_dsb(DSB_SY);
		__builtin_arm_wfi();
	}
	const uint64_t now = sm8750_counter();
	pc->crumb_out = now;
	pc->entries[level]++;
	pc->ticks[level] += now - t0;
	return level;
}

void
sm8750_cpuidle_enter(cpu_data_t *cdp)
{
	struct sm8750_idle_cpu *pc = &sm8750_idle[cdp->cpu_number];
	if (__improbable(!pc->ready)) {
		sm8750_idle_cpu_setup(cdp, pc);
	}
	const uint64_t t0 = sm8750_counter();
	uint32_t param = 0;
	int level = sm8750_idle_pick(pc, cdp->cpu_number, os_atomic_load(&sm8750_cpuidle_cur, relaxed), mach_absolute_time(),
	    cdp->rtcPop, &param);
	(void)sm8750_idle_do(cdp, pc, level, param, t0, true);
}

/* arm_init_idle_cpu, before cpu_idle_exit(TRUE): interrupts masked, the MMU and the stack back (start_cpu). */
void
sm8750_cpuidle_reset_resume(cpu_data_t *cdp)
{
	struct sm8750_idle_cpu *pc = &sm8750_idle[cdp->cpu_number];
	if (!pc->pd_pending) {
		return;
	}
	/* The GIC CPU interface as ArmCpu's initCPU left it; the timer was enabled again by fiq_context_init(). */
	__builtin_arm_wsr64(ICC_SRE_EL1, pc->icc_sre);
	__builtin_arm_isb(ISB_SY);
	__builtin_arm_wsr64(ICC_PMR_EL1, pc->icc_pmr);
	__builtin_arm_wsr64(ICC_BPR1_EL1, pc->icc_bpr1);
	__builtin_arm_wsr64(ICC_CTLR_EL1, pc->icc_ctlr);
	__builtin_arm_wsr64(ICC_IGRPEN1_EL1, pc->icc_igrpen1);
	__builtin_arm_isb(ISB_SY);
	ClearIdlePop(FALSE);   /* the decrementer again: its compare value did not survive the reset */
	pc->pd_pending = 0;
	os_atomic_andnot(&sm8750_idle_mask, 1u << cdp->cpu_number, release);
	const uint64_t now = sm8750_counter();
	pc->crumb_out = now;
	pc->reset_resumes++;
	pc->entries[pc->pd_level]++;
	pc->ticks[pc->pd_level] += now - pc->pd_t0;
}

/* ---- latency holds ---- */

int
sm8750_cpuidle_latency_hold(uint32_t max_exit_us)
{
	int handle = -1;
	simple_lock(&sm8750_latency_lock, LCK_GRP_NULL);
	uint32_t tightest = UINT32_MAX;
	for (int i = 0; i < SM8750_LATENCY_SLOTS; i++) {
		if (handle < 0 && sm8750_latency_slot[i] == 0) {
			sm8750_latency_slot[i] = max_exit_us ? max_exit_us : 1;
			handle = i;
		}
		if (sm8750_latency_slot[i] != 0 && sm8750_latency_slot[i] < tightest) {
			tightest = sm8750_latency_slot[i];
		}
	}
	os_atomic_store(&sm8750_latency_us, tightest, release);
	simple_unlock(&sm8750_latency_lock);
	return handle;
}

void
sm8750_cpuidle_latency_release(int handle)
{
	if (handle < 0 || handle >= SM8750_LATENCY_SLOTS) {
		return;
	}
	simple_lock(&sm8750_latency_lock, LCK_GRP_NULL);
	sm8750_latency_slot[handle] = 0;
	uint32_t tightest = UINT32_MAX;
	for (int i = 0; i < SM8750_LATENCY_SLOTS; i++) {
		if (sm8750_latency_slot[i] != 0 && sm8750_latency_slot[i] < tightest) {
			tightest = sm8750_latency_slot[i];
		}
	}
	os_atomic_store(&sm8750_latency_us, tightest, release);
	simple_unlock(&sm8750_latency_lock);
}

/* ---- the report ---- */

static int sm8750_sleep_visible_level(void);

static size_t
sm8750_cpuidle_line(char *buf, size_t len, unsigned cpu, bool since_last)
{
	struct sm8750_idle_cpu *pc = &sm8750_idle[cpu];
	uint64_t now = sm8750_counter();
	uint64_t span = since_last ? now - pc->seen_at : now;
	size_t n = 0;
	if (!pc->ready || span == 0) {
		return (size_t)snprintf(buf, len, "cpu%u not idle yet", cpu);
	}
	n += (size_t)snprintf(buf + n, len > n ? len - n : 0, "cpu%u", cpu);
	int top = sm8750_cpuidle_max > 1 ? sm8750_cpuidle_max : 1;
	const int sleep_top = sm8750_sleep_visible_level();
	if (sleep_top > top) {
		top = sleep_top;
	}
	if (top < SM8750_IDLE_LEVELS - 1 &&
	    (pc->entries[SM8750_IDLE_LEVELS - 1] != 0 || pc->rejected[SM8750_IDLE_LEVELS - 1] != 0 ||
	     pc->denied[SM8750_IDLE_LEVELS - 1] != 0)) {
		top = SM8750_IDLE_LEVELS - 1;
	}
	if (top >= SM8750_IDLE_LEVELS) {
		top = SM8750_IDLE_LEVELS - 1;
	}
	for (int l = 0; l <= top && l < SM8750_IDLE_LEVELS; l++) {
		uint64_t t = pc->ticks[l] - (since_last ? pc->seen_ticks[l] : 0);
		uint64_t e = pc->entries[l] - (since_last ? pc->seen_entries[l] : 0);
		uint64_t permille = t * 1000 / span;
		n += (size_t)snprintf(buf + n, len > n ? len - n : 0, "%s state %s entries %llu residency %llu.%llu%%",
		    l ? "," : "", pc->table[l].name, e, permille / 10, permille % 10);
		if (since_last) {
			pc->seen_ticks[l] = pc->ticks[l];
			pc->seen_entries[l] = pc->entries[l];
		}
	}
	uint64_t rejected = 0, denied = 0;
	for (int l = 1; l < SM8750_IDLE_LEVELS; l++) {
		rejected += pc->rejected[l];
		denied += pc->denied[l];
	}
	n += (size_t)snprintf(buf + n, len > n ? len - n : 0, " (denied %llu, rejected %llu, last error %lld%s%s%s", denied, rejected,
	    pc->last_error, pc->disabled[1] ? ", ret off" : "", pc->disabled[2] ? ", cl5 off" : "", pc->disabled[3] ? ", ss3 off" : "");
	if (pc->reset_resumes) {
		n += (size_t)snprintf(buf + n, len > n ? len - n : 0, ", %llu through the reset vector", pc->reset_resumes);
	}
	n += (size_t)snprintf(buf + n, len > n ? len - n : 0, ")");
	if (since_last) {
		pc->seen_at = now;
	}
	return n;
}

static void
sm8750_cpuidle_tick(thread_call_param_t p0 __unused, thread_call_param_t p1 __unused)
{
	char line[480];
	unsigned max = (unsigned)ml_get_max_cpu_number();
	for (unsigned cpu = 0; cpu <= max && cpu < MAX_CPUS; cpu++) {
		sm8750_cpuidle_line(line, sizeof(line), cpu, true);
		printf("sm8750-cpuidle: %s\n", line);
	}
	sm8750_rpmh_line(line, sizeof(line));
	printf("sm8750-cpuidle: level %d, %s; RPMh sleep %s\n", os_atomic_load(&sm8750_cpuidle_cur, relaxed), sm8750_osi ?
	    "OS-initiated" : "platform-coordinated", line);
	sm8750_llcc_live_log("sm8750-cpuidle");   /* k27 0064 */
	uint64_t deadline;
	clock_interval_to_deadline(sm8750_cpuidle_period, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(sm8750_cpuidle_call, deadline);
}

size_t
sm8750_cpuidle_format(char *buf, size_t len)
{
	size_t n = (size_t)snprintf(buf, len, "level %d of %d, %s mode%s, latency limit %u us; psci version %#llx, CPU_SUSPEND "
	    "features %lld\n", os_atomic_load(&sm8750_cpuidle_cur, relaxed), sm8750_cpuidle_max, sm8750_osi ? "OS-initiated" :
	    "platform-coordinated", sm8750_cpuidle_pd ? ", ret as power-down" : "", os_atomic_load(&sm8750_latency_us, relaxed),
	    sm8750_psci_version, sm8750_psci_suspend_features);
	unsigned max = (unsigned)ml_get_max_cpu_number();
	for (unsigned cpu = 0; cpu <= max && cpu < MAX_CPUS && n + 1 < len; cpu++) {
		n += sm8750_cpuidle_line(buf + n, len - n, cpu, false);
		n += (size_t)snprintf(buf + n, len > n ? len - n : 0, "\n");
	}
	if (n + 1 < len) {
		n += (size_t)snprintf(buf + n, len - n, "rpmh ");
		n += sm8750_rpmh_line(buf + n, len > n ? len - n : 0);
		n += (size_t)snprintf(buf + n, len > n ? len - n : 0, "\n");
	}
	if (n + 1 < len && (sm8750_cpuidle_max >= 3 || sm8750_sleep_visible_level() >= 3)) {   /* k27 0064 */
		n += sm8750_llcc_line(buf + n, len - n);
		n += (size_t)snprintf(buf + n, len > n ? len - n : 0, "\n");
	}
	return n < len ? n : len - 1;
}

int
sm8750_cpuidle_level(void)
{
	return os_atomic_load(&sm8750_cpuidle_cur, relaxed);
}

int
sm8750_cpuidle_set_level(int level)
{
	if (!sm8750_cpuidle_on || level < 0 || level > sm8750_cpuidle_max) {
		return EINVAL;
	}
	os_atomic_store(&sm8750_cpuidle_cur, level, relaxed);
	printf("sm8750-cpuidle: level %d (machdep.sm8750_cpuidle_level)\n", level);
	return 0;
}

/* ---- boot ---- */

/* The domain bookkeeping: from the boot CPU, before any other CPU runs (EARLY_BOOT). */
static void
sm8750_pm_domains_setup(int deepest)
{
	const ml_topology_info_t *t = ml_get_topology_info();
	sm8750_all_mask = 0;
	for (unsigned i = 0; i < t->num_cpus; i++) {
		if (t->cpus[i].cpu_id < MAX_CPUS) {
			sm8750_all_mask |= 1u << t->cpus[i].cpu_id;
		}
	}
	sm8750_resume_pa = ml_static_vtop((vm_offset_t)&LowResetVectorBase);
	uint32_t pc_mode = 0;
	PE_parse_boot_argn("sm8750-cpuidle-pc", &pc_mode, sizeof(pc_mode));
	if (deepest < 2 || pc_mode == 1) {
		return;
	}
	if (!sm8750_pm_osi_supported(sm8750_psci_suspend_features) || sm8750_psci_set_mode < 0) {
		printf("sm8750-pm: no OS-initiated mode (FEATURES %lld, SET_SUSPEND_MODE %lld): domain states as platform-coordinated votes\n",
		    sm8750_psci_suspend_features, sm8750_psci_set_mode);
		return;
	}
	sm8750_osi_wanted = true;
}

static void
sm8750_cpuidle_init(void)
{
	uint32_t level = 0, probe = 0, pd = 0;
	PE_parse_boot_argn("sm8750-cpuidle", &level, sizeof(level));
	PE_parse_boot_argn("sm8750-pm-probe", &probe, sizeof(probe));
	if (level == 0 && probe == 0) {
		return;
	}
	if (ml_psci_conduit != SM8750_CONDUIT_SMC) {
		printf("sm8750-pm: PSCI is not through SMC (ADT /psci): native only, sm8750-cpuidle stays off\n");
		return;
	}
	sm8750_pm_probe();
	if (probe != 0 || level >= 3) {
		(void)sm8750_llcc_island_ok();
	}
	sm8750_llcc_live_init();   /* k27 0064 */
	if (level == 0) {
		return;
	}
	if (sm8750_psci_suspend_features < 0) {
		printf("sm8750-cpuidle: PSCI_FEATURES(CPU_SUSPEND) = %lld: no CPU_SUSPEND, WFI as before\n", sm8750_psci_suspend_features);
		return;
	}
	if (level > SM8750_IDLE_LEVELS - 1) {
		level = SM8750_IDLE_LEVELS - 1;
	}
	if (level == 3 && !sm8750_llcc_island_ok()) {
		if (sm8750_llcc_live) {
			printf("sm8750-cpuidle: level 3 with the LLCC island slice not reserved now: ss3 waits for it (read at each ss3 decision, "
			    "sm8750-llcc-island-live=1)\n");
		} else {
			level = 2;
			printf("sm8750-cpuidle: level 3 refused (the LLCC island slice is not reserved): level 2\n");
		}
	}
	PE_parse_boot_argn("sm8750-cpuidle-pd", &pd, sizeof(pd));
	PE_parse_boot_argn("sm8750-cpuidle-period", &sm8750_cpuidle_period, sizeof(sm8750_cpuidle_period));
	sm8750_cpuidle_pd = pd == 1;
	sm8750_pm_domains_setup((int)level);
	sm8750_cpuidle_max = (int)level;
	printf("sm8750-cpuidle: level %u (%s%s%s) once every CPU is up, the deepest state that fits before the next timer, else WFI%s; "
	    "summary every %u s\n", level, "ret", level >= 2 ? ", cl5" : "", level >= 3 ? ", ss3" : "",
	    sm8750_cpuidle_pd ? "; ret requested as power-down (sm8750-cpuidle-pd=1)" : "", sm8750_cpuidle_period);
	__builtin_arm_dmb(DMB_ISH);
	sm8750_cpuidle_on = true;
	if (sm8750_cpuidle_period != 0) {
		sm8750_cpuidle_call = thread_call_allocate_with_options(sm8750_cpuidle_tick, NULL, THREAD_CALL_PRIORITY_KERNEL,
		    THREAD_CALL_OPTIONS_ONCE);
		uint64_t deadline;
		clock_interval_to_deadline(sm8750_cpuidle_period, NSEC_PER_SEC, &deadline);
		thread_call_enter_delayed(sm8750_cpuidle_call, deadline);
	}
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, sm8750_cpuidle_init);

/* ==== k27 0062 begin ==== */
/*
 * k27 0062: sm8750-sleep=1, macOS's system sleep as suspend-to-idle (UniXNU-piano docs/power.md §3).
 *
 * The platform cannot do the sleep XNU's arm64 path expects (IOCPUSleepKernel: ArmCpu's haltCPU spins in WFI on the caller,
 * initCPU(false) panics, and this board's arm64_prepare_for_sleep is a WFI loop that only a SoC power cycle would leave), and
 * Gunyah offers SYSTEM_SUSPEND only with every other vCPU in CPU_OFF, which ArmCpu cannot undo. So, as Linux's s2idle on this
 * tablet does: after IOPMrootDomain has taken every driver down (setPowerState through the power tree) and IOCPUSleepKernel's
 * platform actions ran, sm8750_s2idle_enter()
 *   1. parks the other CPUs: a kernel thread bound to each, preemption off and interrupts masked, its virtual timer masked,
 *      in the sleep state's PSCI CPU_SUSPEND vote (or WFI) until released; it takes pending IPIs while the others park;
 *   2. freezes: every parked CPU acknowledges that it takes no more interrupts (a handshake IPI), so nothing else runs and
 *      nothing stamps a time any more; every polling thread stops (all piano drivers poll; nothing can wake them);
 *   3. loops on the boot CPU in the same state (the last CPU of all: the deepest domain state allowed), its virtual timer the
 *      poll clock (sm8750-sleep-poll ms), and reads the wake sources between polls (no driver code runs): the power key and
 *      volume-down (PMK8550 PON INT_RT_STS through the SPMI observer channel), the cover opening (TLMM gpio80 level), the
 *      keyboard's status line (TLMM gpio95, latched by its owner), the USB-C port's power (the charger PMIC's Type-C block),
 *      sm8750-sleep-max seconds, or a peripheral interrupt;
 *   4. on wake: the power key's release, mach_absolute_time() moved back by the time asleep (it does not count sleep, as on a
 *      Mac; the calendar is advanced by clock_wakeup_calendar through sm8750_s2idle_take_wake_utc), the others released and
 *      their timers resynced, and IOPMrootDomain's normal wake (drivers up, a full wake for a user wake source).
 * The Gunyah watchdog (32 s bite) is armed from entry, pinged by the loop every 5 s, and kept for 240 s after wake: a hang
 * anywhere in that path resets the tablet instead of leaving it dark (sm8750-sleep-wdt=0 turns this off). Since k27 0063 the
 * watchdog has one owner (machine_routines.c sm8750_watchdog_*): this path holds it from the entry to the end of the wake
 * window, and the loop pings it whoever holds it (0056's erhai-reset-after, 0063's erhai-boot-guard), as their thread calls
 * are frozen with everything else.
 *
 * What this does not do: the RPMh sleep votes. CX collapse and DDR self-refresh need every APPS vote dropped by its driver
 * before the system state (the RSC replays its sleep set only when the CPU subsystem goes down), and the LLCC island slice
 * reserved (else the SoC resets); the drivers' side is UniXNU-piano package/include/Sm8750PowerContract.h. The RPMh counters
 * before and after each suspend say whether CX and DDR got there.
 */
#include <kern/sched_prim.h>
#include <kern/processor.h>
#include <kern/thread.h>
#include <kern/timer_queue.h>
#include <arm/cpu_internal.h>
#include <arm/commpage/commpage.h>
#include <arm64/sm8750_guard_policy.h>
#include <mach/resource_monitors.h>   /* MAXCOMLEN */
#include <arm64/sm8750_stuck_policy.h>

#define ICC_IAR1_EL1            "S3_0_C12_C12_0"
#define ICC_EOIR1_EL1           "S3_0_C12_C12_1"
#define ICC_HPPIR1_EL1          "S3_0_C12_C12_2"
#define SM8750_INTID_VTIMER      27
#define SM8750_INTID_SPI_IPI     1008       /* ArmCpu's armcpu-spi-ipi: SPI 1008 + core */

#define SPMI_ARB_CORE           0x0C400000ULL
#define SPMI_ARB_CNFG           0x0C42D000ULL
#define SPMI_ARB_OBSV           0x0C440000ULL
#define SM8750_PON_PPID          0x013u
#define SM8750_PON_RT_STS        0x10
#define SM8750_TLMM              0x0F100000ULL
#define SM8750_GPIO_HALL         80
#define SM8750_GPIO_KBD_STATUS   95

static bool sm8750_sleep_on;
static uint32_t sm8750_sleep_state = 1;            /* sm8750-sleep-state: the deepest level while suspended (0 WFI .. 3 ss3) */

static int
sm8750_sleep_visible_level(void)
{
	return sm8750_sleep_on ? (int)sm8750_sleep_state : 0;
}
static uint32_t sm8750_sleep_poll_ms = 100;        /* sm8750-sleep-poll */
static uint32_t sm8750_sleep_wake = SM8750_SRC_POWER; /* sm8750-sleep-wake */
static uint32_t sm8750_sleep_max_s;                /* sm8750-sleep-max: wake after S s (0 never) */
static uint32_t sm8750_sleep_alarm_utc;            /* the scheduled wake, a second of wall time (0 none) */
static uint32_t sm8750_sleep_timer_s;              /* this suspend: the earlier of the two, from its start (0 never) */
static uint32_t sm8750_sleep_wdt = 1;              /* sm8750-sleep-wdt */
static uint32_t sm8750_sleep_test_s, sm8750_sleep_test_count = 1;
static uint32_t sm8750_gpio_hall = SM8750_GPIO_HALL, sm8750_gpio_kbd_status = SM8750_GPIO_KBD_STATUS;

static volatile uint32_t *sm8750_spmi_core, *sm8750_spmi_cnfg, *sm8750_spmi_obsv;
static volatile uint32_t *sm8750_spmi_intr, *sm8750_pon_chnl, *sm8750_rtc_alarm_chnl, *sm8750_ipcc;
static volatile uint8_t *sm8750_pdc_base;
static volatile uint32_t *sm8750_pdc_spicfg;
static uint32_t sm8750_spmi_count;
static int sm8750_pon_apid = -1, sm8750_typec_apid = -1;
static int sm8750_rtc_read_apid = -1, sm8750_rtc_alarm_apid = -1;
static volatile uint32_t *erhai_hall, *sm8750_kbd_status;   /* TLMM pin pages: +0 CTL, +4 IO, +8 INTR_CFG, +0xc INTR_STATUS */
static bool sm8750_sleep_hw_ready;

/* Unified PDC wakeup state (Linux drivers/irqchip/qcom-pdc.c, spmi-pmic-arb.c, rtc-pm8xxx.c). */
static uint32_t sm8750_pdc_version;
static bool sm8750_pdc_ok;
static bool sm8750_pdc_hall_attached, sm8750_pdc_spmi_attached;
static bool sm8750_pdc_hall_armed, sm8750_pdc_pon_armed, sm8750_pdc_rtc_armed;
static uint32_t sm8750_pdc_hall_irqs, sm8750_pdc_pon_irqs, sm8750_pdc_rtc_irqs, sm8750_pdc_foreign_spmi;

static void
sm8750_pdc_spi_handler(void *ctx __unused)
{
	/* Captured by sm8750_take_pending while s2idle IRQs are masked; fallback handler when unmasked. */
}

static inline uint32_t
sm8750_pdc_rd32(uint32_t off)
{
	return *(const volatile uint32_t *)(const volatile void *)(sm8750_pdc_base + off);
}

static inline void
sm8750_pdc_wr32(uint32_t off, uint32_t val)
{
	*(volatile uint32_t *)(volatile void *)(sm8750_pdc_base + off) = val;
	__builtin_arm_dsb(DSB_SY);
}

static thread_t sm8750_park_thread[MAX_CPUS];
static uint32_t sm8750_park_want;                  /* the CPUs that park for this suspend */
static _Atomic uint32_t sm8750_parked;             /* the CPUs parked now */
static _Atomic uint32_t sm8750_frozen_ack;         /* the parked CPUs that take no more interrupts */
static _Atomic uint32_t sm8750_park_gen;
static volatile uint32_t sm8750_park_release;
static volatile uint32_t sm8750_park_frozen;
static int sm8750_park_level;
static uint64_t sm8750_park_windows[MAX_CPUS], sm8750_park_swallowed[MAX_CPUS];
/* Where each park thread is (sm8750_stuck_dump) and the generation it last took */
enum { SM8750_PARK_NONE, SM8750_PARK_WAITING, SM8750_PARK_WOKEN, SM8750_PARK_PARKED, SM8750_PARK_LEAVING };
static volatile uint8_t sm8750_park_phase[MAX_CPUS];
static volatile uint32_t sm8750_park_seen[MAX_CPUS];

static uint32_t sm8750_sleep_count, sm8750_sleep_aborts, sm8750_sleep_last_irq = 1023;
static int sm8750_sleep_last_reason;
static uint64_t sm8750_sleep_last_ms, sm8750_sleep_total_ms, sm8750_sleep_last_polls, sm8750_sleep_last_spurious,
    sm8750_sleep_last_ipis, sm8750_sleep_last_ipcc;
static uint64_t sm8750_sleep_reasons[10];
static uint64_t sm8750_slept_abs;                  /* for the calendar at wake */
static bool sm8750_slept_pending;
static bool sm8750_wdt_on;
static uint64_t sm8750_wdt_until;
static thread_call_t sm8750_wdt_call, sm8750_test_call;
static void (*sm8750_sleep_request)(void);
static uint32_t sm8750_sleep_tests;

_Static_assert(SM8750_WAKE_POWER_KEY == SM8750_PM_WAKE_POWER_KEY && SM8750_WAKE_LID == SM8750_PM_WAKE_LID &&
    SM8750_WAKE_USB == SM8750_PM_WAKE_USB && SM8750_WAKE_VOLUME_DOWN == SM8750_PM_WAKE_VOLUME_DOWN &&
    SM8750_WAKE_KEYBOARD == SM8750_PM_WAKE_KEYBOARD, "sm8750_pm.h and sm8750_pm_policy.h name the wake reasons alike");

static const char *const sm8750_wake_names[] = {
	"none", "aborted", "power-key", "lid", "usb", "volume-down", "timer", "irq", "keyboard", "cancelled",
};
_Static_assert(sizeof(sm8750_wake_names) / sizeof(sm8750_wake_names[0]) == SM8750_WAKE_CANCELLED + 1 &&
    SM8750_WAKE_CANCELLED < 10, "a name and a counter (sm8750_sleep_reasons) per wake reason");

const char *
sm8750_s2idle_reason_name(int reason)
{
	if (reason < 0 || reason >= (int)(sizeof(sm8750_wake_names) / sizeof(sm8750_wake_names[0]))) {
		return "unknown";
	}
	return sm8750_wake_names[reason];
}

void
sm8750_sleep_alarm(uint32_t utc)
{
	os_atomic_store(&sm8750_sleep_alarm_utc, utc, relaxed);
}

bool
sm8750_sleep_enabled(void)
{
	return sm8750_sleep_on;
}

int
sm8750_s2idle_last_reason(void)
{
	return sm8750_sleep_last_reason;
}

/* ---- the wake sources: SPMI observer reads (as k27 0057/0060) and TLMM levels; read only ---- */

static bool
sm8750_spmi_done(volatile uint32_t *status, int spins)
{
	for (int i = 0; i < spins; i++) {
		uint32_t st = status[0];
		if (st & 1) {
			return (st & 0xe) == 0;
		}
	}
	return false;
}

static int
sm8750_spmi_read(int apid, uint8_t reg, uint8_t *value, unsigned n)
{
	if (apid < 0 || sm8750_spmi_obsv == NULL || n == 0 || n > 8) {
		return -1;
	}
	volatile uint32_t *ch = sm8750_spmi_obsv + (0x20 >> 2) * (uint32_t)apid;
	/* A command another reader (ErhaiButtons, Sm8750Power) had in flight when its thread stopped finishes first. */
	(void)sm8750_spmi_done(&ch[2], 2000);
	ch[0] = (1u << 27) | ((uint32_t)reg << 4) | (n - 1);
	if (!sm8750_spmi_done(&ch[2], 100000)) {
		return -1;
	}
	uint32_t lo = ch[6], hi = n > 4 ? ch[7] : 0;
	for (unsigned b = 0; b < n; b++) {
		value[b] = (uint8_t)((b < 4 ? lo : hi) >> (8 * (b & 3)));
	}
	return 0;
}

static int
sm8750_spmi_write(volatile uint32_t *chnl, uint8_t reg, const uint8_t *value, unsigned n)
{
	if (chnl == NULL || n == 0u || n > 8u) {
		return -1;
	}
	/* Linux drivers/spmi/spmi-pmic-arb.c pmic_arb_wait_for_done */
	(void)sm8750_spmi_done(&chnl[2], 2000);
	uint32_t lo = 0u, hi = 0u;
	for (unsigned b = 0u; b < n; b++) {
		if (b < 4u) {
			lo |= (uint32_t)value[b] << (8u * b);
		} else {
			hi |= (uint32_t)value[b] << (8u * (b - 4u));
		}
	}
	chnl[4] = lo; /* PMIC_ARB_WDATA0 (+0x10) */
	if (n > 4u) {
		chnl[5] = hi; /* PMIC_ARB_WDATA1 (+0x14) */
	}
	__builtin_arm_dsb(DSB_SY);
	/* PMIC_ARB_OP_EXT_WRITEL = 0 */
	chnl[0] = ((uint32_t)reg << 4) | (n - 1u);
	return sm8750_spmi_done(&chnl[2], 100000) ? 0 : -1;
}

static volatile uint32_t *
sm8750_spmi_map_ee0_chnl(int apid)
{
	if (apid < 0 || sm8750_spmi_cnfg == NULL || (sm8750_spmi_cnfg[apid] & 7u) != 0u) {
		return NULL;
	}
	return (volatile uint32_t *)ml_io_map(
	    SM8750_SPMI_CHNLS_PA + (uint64_t)(uint32_t)apid * SM8750_SPMI_CHNL_STRIDE, 0x1000);
}

static bool
sm8750_rtc_read_raw(uint32_t *secs_out)
{
	if (sm8750_rtc_read_apid < 0) {
		return false;
	}
	uint8_t val[4] = { 0, 0, 0, 0 };
	uint8_t lsb2 = 0u;
	if (sm8750_spmi_read(sm8750_rtc_read_apid, SM8750_RTC_READ_OFF, val, 4u) != 0 ||
	    sm8750_spmi_read(sm8750_rtc_read_apid, SM8750_RTC_READ_OFF, &lsb2, 1u) != 0) {
		return false;
	}
	if (sm8750_rtc_needs_retry(val, lsb2)) {
		if (sm8750_spmi_read(sm8750_rtc_read_apid, SM8750_RTC_READ_OFF, val, 4u) != 0) {
			return false;
		}
	}
	*secs_out = sm8750_rtc_le32(val);
	return true;
}

static int
sm8750_qpnpint_config_edge_rising(int apid, volatile uint32_t *chnl, uint8_t irq_bit)
{
	if (apid < 0 || chnl == NULL) {
		return -1;
	}
	uint8_t t[3] = { 0, 0, 0 };
	if (sm8750_spmi_read(apid, SM8750_QPNPINT_SET_TYPE, t, 3u) != 0) {
		return -1;
	}
	t[0] |= irq_bit;
	t[1] |= irq_bit;
	t[2] &= (uint8_t)~irq_bit;
	return sm8750_spmi_write(chnl, SM8750_QPNPINT_SET_TYPE, t, 3u);
}

static void
sm8750_qpnpint_unmask(int apid, volatile uint32_t *chnl, uint8_t irq_bit)
{
	if (apid < 0 || chnl == NULL) {
		return;
	}
	chnl[SM8750_SPMI_PIC_ACC_ENABLE >> 2] = SM8750_SPMI_PIC_ACC_EN_BIT;
	chnl[SM8750_SPMI_PIC_IRQ_CLEAR >> 2] = irq_bit;
	__builtin_arm_dsb(DSB_SY);
	uint8_t en = 0u;
	if (sm8750_spmi_read(apid, SM8750_QPNPINT_EN_SET, &en, 1u) != 0 || (en & irq_bit) == 0u) {
		const uint8_t pair[2] = { irq_bit, irq_bit }; /* LATCHED_CLR then EN_SET */
		(void)sm8750_spmi_write(chnl, SM8750_QPNPINT_LATCHED_CLR, pair, 2u);
	} else {
		(void)sm8750_spmi_write(chnl, SM8750_QPNPINT_LATCHED_CLR, &irq_bit, 1u);
	}
}

static void
sm8750_qpnpint_mask_clear(volatile uint32_t *chnl, uint8_t irq_bit)
{
	if (chnl == NULL) {
		return;
	}
	(void)sm8750_spmi_write(chnl, SM8750_QPNPINT_EN_CLR, &irq_bit, 1u);
	(void)sm8750_spmi_write(chnl, SM8750_QPNPINT_LATCHED_CLR, &irq_bit, 1u);
	chnl[SM8750_SPMI_PIC_IRQ_CLEAR >> 2] = irq_bit;
	__builtin_arm_dsb(DSB_SY);
}

static void
sm8750_pdc_set_spi_level(uint32_t intid, bool level)
{
	uint32_t off = 0u, mask = 0u;
	if (sm8750_pdc_spicfg == NULL || !sm8750_pdc_spi_cfg_pos(intid, &off, &mask)) {
		return;
	}
	uint32_t v = sm8750_pdc_spicfg[off >> 2];
	if (level) {
		v |= mask;
	} else {
		v &= ~mask;
	}
	sm8750_pdc_spicfg[off >> 2] = v;
	__builtin_arm_dsb(DSB_SY);
}

/* The APID of a PPID; one owned by EE 0 wins (observer reads need no ownership). */
static int
sm8750_spmi_apid(uint32_t ppid)
{
	int found = -1;
	uint32_t owner = 8;
	for (uint32_t i = 0; i < sm8750_spmi_count; i++) {
		uint32_t map = sm8750_spmi_core[(0x2000 >> 2) + i];
		if (map == 0 || ((map >> 8) & 0xfff) != ppid) {
			continue;
		}
		uint32_t o = sm8750_spmi_cnfg[i] & 7;
		if (found < 0 || (o == 0 && owner != 0)) {
			found = (int)i;
			owner = o;
		}
	}
	return found;
}

/* The charger PMIC's Type-C block (UniXNU-piano package/Sm8750Power/ChargerPmic.h): SID 7, the lowest TYPE 0x02 block with
 * SUBTYPE 0x7f, 0xa8 or 0xba is the charger, Type-C is 0x600 above it (0x900 for SUBTYPE 0xba..0xc4); +0x0b bit 0 attached. */
static int
sm8750_typec_find(void)
{
	bool have = false;
	uint16_t best = 0;
	uint8_t subtype = 0;
	for (uint32_t i = 0; i < sm8750_spmi_count; i++) {
		uint32_t map = sm8750_spmi_core[(0x2000 >> 2) + i];
		uint32_t ppid = (map >> 8) & 0xfff;
		if (map == 0 || (ppid >> 8) != 7) {
			continue;
		}
		uint16_t address = (uint16_t)((ppid & 0xff) << 8);
		if (have && address >= best) {
			continue;
		}
		uint8_t kind[2] = { 0, 0 };
		if (sm8750_spmi_read((int)i, 4, kind, 2) != 0 || !sm8750_pm_charger_kind(kind[0], kind[1])) {
			continue;
		}
		best = address;
		subtype = kind[1];
		have = true;
	}
	if (!have) {
		return -1;
	}
	uint16_t typec = sm8750_pm_typec_address(best, subtype);
	return sm8750_spmi_apid((7u << 8) | (typec >> 8));
}

/*
 * A driver's handler may have the line while the system is awake (ErhaiButtons: the PMIC arbiter's). A suspend enables the line
 * itself and takes its interrupts by hand, whoever attached it; the driver sets it up again at its wake.
 */
static bool
sm8750_pdc_line_take(uint32_t intid, bool edge)
{
	const kern_return_t kr = armcpu_spi_attach(intid, edge, sm8750_pdc_spi_handler, NULL, NULL, NULL);
	if (kr != KERN_SUCCESS && kr != kIOReturnExclusiveAccess) {
		return false;
	}
	(void)armcpu_spi_set_enabled(intid, false);
	return true;
}

static void
sm8750_sleep_hw_setup(void)
{
	if (sm8750_sleep_hw_ready) {
		return;
	}
	sm8750_sleep_hw_ready = true;
	sm8750_spmi_core = (volatile uint32_t *)ml_io_map(SPMI_ARB_CORE, 0x3000);
	sm8750_spmi_cnfg = (volatile uint32_t *)ml_io_map(SPMI_ARB_CNFG, 0x1000);
	sm8750_spmi_obsv = (volatile uint32_t *)ml_io_map(SPMI_ARB_OBSV, 0x20 * 1024);
	if (sm8750_spmi_core != NULL && sm8750_spmi_cnfg != NULL && sm8750_spmi_obsv != NULL) {
		uint32_t version = sm8750_spmi_core[0], count = sm8750_spmi_core[1] & 0x7ff;
		if ((version >> 28) == 7 && count != 0 && count <= 1024) {
			sm8750_spmi_count = count;
			sm8750_pon_apid = sm8750_spmi_apid(SM8750_PON_PPID);
			sm8750_rtc_read_apid = sm8750_spmi_apid(SM8750_PPID_RTC_READ);
			sm8750_rtc_alarm_apid = sm8750_spmi_apid(SM8750_PPID_RTC_ALARM);
			sm8750_pon_chnl = sm8750_spmi_map_ee0_chnl(sm8750_pon_apid);
			sm8750_rtc_alarm_chnl = sm8750_spmi_map_ee0_chnl(sm8750_rtc_alarm_apid);
			if (sm8750_sleep_wake & SM8750_SRC_USB) {
				sm8750_typec_apid = sm8750_typec_find();
			}
		} else {
			printf("sm8750-sleep: SPMI arbiter version %#x, %u APIDs: not v7, no power key wake\n", version, count);
		}
	}
	erhai_hall = (volatile uint32_t *)ml_io_map(SM8750_TLMM + (uint64_t)sm8750_gpio_hall * 0x1000ULL, 0x1000);
	sm8750_kbd_status = (volatile uint32_t *)ml_io_map(SM8750_TLMM + (uint64_t)sm8750_gpio_kbd_status * 0x1000ULL, 0x1000);
	sm8750_pdc_base = (volatile uint8_t *)ml_io_map(SM8750_PDC_BASE_PA, SM8750_PDC_SIZE);
	sm8750_pdc_spicfg = (volatile uint32_t *)ml_io_map(SM8750_PDC_SPI_CFG_PAGE_PA, 0x1000);
	sm8750_spmi_intr = (volatile uint32_t *)ml_io_map(SM8750_SPMI_INTR_PA, 0x1000);
	sm8750_ipcc = (volatile uint32_t *)ml_io_map(SM8750_IPCC_PHYS, SM8750_IPCC_SIZE);
	if (sm8750_pdc_base != NULL) {
		sm8750_pdc_version = sm8750_pdc_rd32(SM8750_PDC_VERSION_REG);
		sm8750_pdc_ok = sm8750_pdc_version != 0xffffffffu && sm8750_pdc_version >= SM8750_PDC_MIN_VERSION &&
		    sm8750_pdc_spicfg != NULL;
	}
	if (sm8750_pdc_ok) {
		uint32_t hall_pin = sm8750_tlmm_gpio_to_pdc_pin(sm8750_gpio_hall);
		if (hall_pin != 0u && sm8750_pdc_pin_to_intid(hall_pin) == SM8750_PDC_HALL_INTID && erhai_hall != NULL) {
			sm8750_pdc_hall_attached = sm8750_pdc_line_take(SM8750_PDC_HALL_INTID, true);
		}
		if (sm8750_spmi_intr != NULL && sm8750_pdc_pin_to_intid(SM8750_PDC_SPMI_PIN) == SM8750_PDC_SPMI_INTID) {
			sm8750_pdc_spmi_attached = sm8750_pdc_line_take(SM8750_PDC_SPMI_INTID, false);
		}
	}
	/* Pre-map SPMI SDAM2 channel while VM/MMU allocation is still legal (before s2idle masks IRQs). */
	(void)sm8750_sdam2_ensure_ready();
	printf("sm8750-sleep: wake sources: PON APID %d (ee0 %d), RTC r/a APID %d/%d (ee0 %d), cover gpio%u IO %#x, "
	    "keyboard gpio%u INTR_CFG %#x, Type-C APID %d, PDC v%#x (%s, spi hall:%d spmi:%d)\n",
	    sm8750_pon_apid, sm8750_pon_chnl != NULL ? 1 : 0, sm8750_rtc_read_apid, sm8750_rtc_alarm_apid,
	    sm8750_rtc_alarm_chnl != NULL ? 1 : 0, sm8750_gpio_hall, erhai_hall ? erhai_hall[1] : 0,
	    sm8750_gpio_kbd_status, sm8750_kbd_status ? sm8750_kbd_status[2] : 0, sm8750_typec_apid,
	    sm8750_pdc_version, sm8750_pdc_ok ? "v3.2+" : "refused",
	    sm8750_pdc_hall_attached ? 1 : 0, sm8750_pdc_spmi_attached ? 1 : 0);
}

static uint32_t sm8750_rtc_final_s;   /* the RTC second of sm8750-sleep-max's wake; 0: none */
#define SM8750_RTC_FEED_S 10u          /* the Gunyah watchdog's feed (bark 30 s, bite 32 s): as the loop's vtimer feed */
#define SM8750_RTC_FEED   (-1)         /* sm8750_handle_spmi_irq: a feed alarm, the suspend goes on */

/* Program the alarm for the next feed or the final wake, whichever is first; true when armed. */
static bool
sm8750_rtc_alarm_next(uint32_t now_s)
{
	const uint32_t target_s = sm8750_s2idle_rtc_target(now_s, sm8750_rtc_final_s, sm8750_wdt_on, SM8750_RTC_FEED_S);
	if (target_s == 0u) {
		return false;
	}
	const uint8_t target_le[4] = {
		(uint8_t)(target_s & 0xffu),
		(uint8_t)((target_s >> 8) & 0xffu),
		(uint8_t)((target_s >> 16) & 0xffu),
		(uint8_t)((target_s >> 24) & 0xffu),
	};
	uint8_t ctrl = 0u, ctrl2 = 0u;
	if (sm8750_spmi_read(sm8750_rtc_alarm_apid, SM8750_RTC_ALARM_CTRL_OFF, &ctrl, 1u) != 0 ||
	    sm8750_spmi_read(sm8750_rtc_alarm_apid, SM8750_RTC_ALARM_CTRL2_OFF, &ctrl2, 1u) != 0 ||
	    sm8750_spmi_write(sm8750_rtc_alarm_chnl, SM8750_RTC_ALARM_RW_OFF, target_le, 4u) != 0) {
		return false;
	}
	ctrl2 &= (uint8_t)~SM8750_RTC_ALARM_CLR_BIT;
	ctrl |= SM8750_RTC_ALARM_EN_BIT;
	(void)sm8750_spmi_write(sm8750_rtc_alarm_chnl, SM8750_RTC_ALARM_CTRL2_OFF, &ctrl2, 1u);
	if (sm8750_spmi_write(sm8750_rtc_alarm_chnl, SM8750_RTC_ALARM_CTRL_OFF, &ctrl, 1u) != 0) {
		return false;
	}
	sm8750_qpnpint_unmask(sm8750_rtc_alarm_apid, sm8750_rtc_alarm_chnl, SM8750_RTC_ALARM_IRQ_BIT);
	return true;
}

static void
sm8750_pdc_arm_s2idle(const struct sm8750_pm_wake *b)
{
	sm8750_pdc_hall_armed = false;
	sm8750_pdc_pon_armed = false;
	sm8750_pdc_rtc_armed = false;
	if (!sm8750_pdc_ok) {
		return;
	}
	if ((b->src & SM8750_SRC_LID) != 0u && sm8750_pdc_hall_attached && erhai_hall != NULL) {
		uint32_t cfg = erhai_hall[SM8750_TLMM_INTR_CFG_OFF >> 2];
		erhai_hall[SM8750_TLMM_INTR_CFG_OFF >> 2] = sm8750_tlmm_intr_cfg_arm(cfg, true);
		erhai_hall[SM8750_TLMM_INTR_STS_OFF >> 2] = 1u;
		__builtin_arm_dsb(DSB_SY);
		uint32_t pin = sm8750_tlmm_gpio_to_pdc_pin(sm8750_gpio_hall);
		uint32_t pcfg = sm8750_pdc_rd32(SM8750_PDC_IRQ_CFG_BASE + 4u * pin);
		sm8750_pdc_wr32(SM8750_PDC_IRQ_CFG_BASE + 4u * pin,
		    sm8750_pdc_irq_cfg_arm(pcfg, SM8750_PDC_EDGE_DUAL, true));
		sm8750_pdc_set_spi_level(SM8750_PDC_HALL_INTID, false);
		if (armcpu_spi_set_enabled(SM8750_PDC_HALL_INTID, true) == KERN_SUCCESS) {
			sm8750_pdc_hall_armed = true;
		}
	}
	if (sm8750_pdc_spmi_attached) {
		if ((b->src & SM8750_SRC_POWER) != 0u && sm8750_pon_chnl != NULL &&
		    sm8750_qpnpint_config_edge_rising(sm8750_pon_apid, sm8750_pon_chnl, SM8750_PON_PWRKEY_IRQ_BIT) == 0) {
			sm8750_qpnpint_unmask(sm8750_pon_apid, sm8750_pon_chnl, SM8750_PON_PWRKEY_IRQ_BIT);
			sm8750_pdc_pon_armed = true;
		}
		/*
		 * The PMIC RTC alarm through the PDC is the timed wake that survives CX collapse; the vtimer (a
		 * CPU timer PPI) does not reach a collapsed SoC. It is armed for sm8750-sleep-max and, while the
		 * Gunyah watchdog is on for the suspend, for each 10 s feed before that (Linux stops the watchdog
		 * instead, gunyah_wdt_suspend; here it stays the backstop of a suspend that never comes back).
		 */
		sm8750_rtc_final_s = 0u;
		if ((sm8750_sleep_timer_s != 0u || sm8750_wdt_on) && sm8750_rtc_alarm_chnl != NULL && sm8750_rtc_read_apid >= 0) {
			uint32_t now_s = 0u;
			if (sm8750_rtc_read_raw(&now_s) &&
			    sm8750_qpnpint_config_edge_rising(sm8750_rtc_alarm_apid, sm8750_rtc_alarm_chnl,
			    SM8750_RTC_ALARM_IRQ_BIT) == 0) {
				sm8750_rtc_final_s = sm8750_sleep_timer_s != 0u ? now_s + sm8750_sleep_timer_s : 0u;
				sm8750_pdc_rtc_armed = sm8750_rtc_alarm_next(now_s);
			}
		}
		if (sm8750_pdc_pon_armed || sm8750_pdc_rtc_armed) {
			uint32_t pcfg = sm8750_pdc_rd32(SM8750_PDC_IRQ_CFG_BASE + 4u * SM8750_PDC_SPMI_PIN);
			sm8750_pdc_wr32(SM8750_PDC_IRQ_CFG_BASE + 4u * SM8750_PDC_SPMI_PIN,
			    sm8750_pdc_irq_cfg_arm(pcfg, SM8750_PDC_LEVEL_HIGH, false));
			sm8750_pdc_set_spi_level(SM8750_PDC_SPMI_INTID, true);
			if (armcpu_spi_set_enabled(SM8750_PDC_SPMI_INTID, true) != KERN_SUCCESS) {
				sm8750_pdc_pon_armed = false;
				sm8750_pdc_rtc_armed = false;
			}
		}
	}
}

static void
sm8750_rtc_alarm_disarm(void)
{
	if (sm8750_rtc_alarm_chnl == NULL || sm8750_rtc_alarm_apid < 0) {
		return;
	}
	uint8_t ctrl = 0u, ctrl2 = 0u;
	if (sm8750_spmi_read(sm8750_rtc_alarm_apid, SM8750_RTC_ALARM_CTRL_OFF, &ctrl, 1u) == 0) {
		ctrl &= (uint8_t)~SM8750_RTC_ALARM_EN_BIT;
		(void)sm8750_spmi_write(sm8750_rtc_alarm_chnl, SM8750_RTC_ALARM_CTRL_OFF, &ctrl, 1u);
	}
	if (sm8750_spmi_read(sm8750_rtc_alarm_apid, SM8750_RTC_ALARM_CTRL2_OFF, &ctrl2, 1u) == 0) {
		ctrl2 &= (uint8_t)~SM8750_RTC_ALARM_CLR_BIT;
		(void)sm8750_spmi_write(sm8750_rtc_alarm_chnl, SM8750_RTC_ALARM_CTRL2_OFF, &ctrl2, 1u);
	}
	sm8750_qpnpint_mask_clear(sm8750_rtc_alarm_chnl, SM8750_RTC_ALARM_IRQ_BIT);
}

static void
sm8750_pdc_disarm_s2idle(void)
{
	if (sm8750_pdc_hall_attached) {
		(void)armcpu_spi_set_enabled(SM8750_PDC_HALL_INTID, false);
		uint32_t pin = sm8750_tlmm_gpio_to_pdc_pin(sm8750_gpio_hall);
		if (sm8750_pdc_ok && pin != 0u) {
			uint32_t pcfg = sm8750_pdc_rd32(SM8750_PDC_IRQ_CFG_BASE + 4u * pin);
			sm8750_pdc_wr32(SM8750_PDC_IRQ_CFG_BASE + 4u * pin, sm8750_pdc_irq_cfg_disarm(pcfg, true));
		}
		if (erhai_hall != NULL && sm8750_pdc_hall_armed) {
			uint32_t cfg = erhai_hall[SM8750_TLMM_INTR_CFG_OFF >> 2];
			erhai_hall[SM8750_TLMM_INTR_CFG_OFF >> 2] = sm8750_tlmm_intr_cfg_disarm(cfg);
			erhai_hall[SM8750_TLMM_INTR_STS_OFF >> 2] = 1u;
			__builtin_arm_dsb(DSB_SY);
		}
	}
	if (sm8750_pdc_spmi_attached) {
		(void)armcpu_spi_set_enabled(SM8750_PDC_SPMI_INTID, false);
		if (sm8750_pdc_ok) {
			uint32_t pcfg = sm8750_pdc_rd32(SM8750_PDC_IRQ_CFG_BASE + 4u * SM8750_PDC_SPMI_PIN);
			sm8750_pdc_wr32(SM8750_PDC_IRQ_CFG_BASE + 4u * SM8750_PDC_SPMI_PIN,
			    sm8750_pdc_irq_cfg_disarm(pcfg, false));
		}
		if (sm8750_pdc_pon_armed) {
			sm8750_qpnpint_mask_clear(sm8750_pon_chnl, SM8750_PON_PWRKEY_IRQ_BIT);
		}
		if (sm8750_pdc_rtc_armed) {
			sm8750_rtc_alarm_disarm();
		}
	}
	sm8750_pdc_hall_armed = false;
	sm8750_pdc_pon_armed = false;
	sm8750_pdc_rtc_armed = false;
}

/* What the sources read before the suspend (thread context, interrupts on): an edge from there wakes. */
static void
sm8750_wake_baseline(struct sm8750_pm_wake *b)
{
	uint8_t pon = 0, misc = 0;
	bool pon_ok = sm8750_pon_apid >= 0 && sm8750_spmi_read(sm8750_pon_apid, SM8750_PON_RT_STS, &pon, 1) == 0;
	bool usb_ok = sm8750_typec_apid >= 0 && sm8750_spmi_read(sm8750_typec_apid, 0x0b, &misc, 1) == 0;
	sm8750_pm_wake_arm(b, sm8750_sleep_wake, sm8750_pon_apid >= 0, pon_ok, pon, erhai_hall != NULL, erhai_hall ? erhai_hall[1] : 0,
	    sm8750_kbd_status != NULL, sm8750_kbd_status ? sm8750_kbd_status[2] : 0, usb_ok, misc);
	if (sm8750_kbd_status != NULL && (b->src & SM8750_SRC_KEYBOARD) != 0u) {
		/* SM8750 TLMM INTR_STATUS (+0x0c) clears on writing 0 (Linux pinctrl-msm.c / pinctrl-sm8750.c). */
		sm8750_kbd_status[3] = 0u;
		__builtin_arm_dsb(DSB_SY);
	}
}

/* One look at the armed sources, interrupts masked (only those not armed in PDC are polled): a SM8750_WAKE_* reason, or 0. */
static int
sm8750_wake_poll(struct sm8750_pm_wake *b)
{
	uint8_t pon = 0, misc = 0;
	bool poll_pon = ((b->src & SM8750_SRC_POWER) != 0u && !sm8750_pdc_pon_armed) ||
	    (b->src & SM8750_SRC_VOLUME_DOWN) != 0u;
	bool pon_ok = poll_pon && sm8750_spmi_read(sm8750_pon_apid, SM8750_PON_RT_STS, &pon, 1) == 0;
	bool usb_ok = (b->src & SM8750_SRC_USB) && sm8750_spmi_read(sm8750_typec_apid, 0x0b, &misc, 1) == 0;
	return sm8750_pm_wake_check(b, pon_ok, pon,
	    ((b->src & SM8750_SRC_LID) && !sm8750_pdc_hall_armed) ? erhai_hall[1] : !b->closed,
	    (b->src & SM8750_SRC_KEYBOARD) ? sm8750_kbd_status[3] : 0, usb_ok, misc);
}

/* ---- the Gunyah watchdog across the suspend: a holder of k27 0063's owner (machine_routines.c sm8750_watchdog_*) ---- */

/* At the entry: this path's hold (unless sm8750-sleep-wdt=0); the watchdog is on for the suspend when anyone holds it. */
static void
sm8750_wdt_arm(void)
{
	if (sm8750_sleep_wdt) {
		(void)sm8750_watchdog_hold(SM8750_WDT_SLEEP);
	}
	sm8750_wdt_on = sm8750_watchdog_enabled();
}

/* Any context (the loop pings with interrupts masked); a no-op while nobody holds it. */
static inline void
sm8750_wdt_ping(void)
{
	sm8750_watchdog_ping();
}

/* After a wake: pinged every 10 s for 240 s, then this path's hold ends; the watchdog stays on while 0056 or the guard hold it. */
static void
sm8750_wdt_tick(thread_call_param_t p0 __unused, thread_call_param_t p1 __unused)
{
	sm8750_wdt_ping();
	if (mach_absolute_time() < sm8750_wdt_until) {
		uint64_t deadline;
		clock_interval_to_deadline(10, NSEC_PER_SEC, &deadline);
		thread_call_enter_delayed(sm8750_wdt_call, deadline);
		return;
	}
	if (sm8750_wdt_on) {
		sm8750_watchdog_release(SM8750_WDT_SLEEP);
		sm8750_wdt_on = false;
		printf("sm8750-sleep: the wake went through: %s\n", sm8750_watchdog_enabled() ?
		    "the Gunyah watchdog stays on (held by erhai-reset-after or erhai-boot-guard)" : "the Gunyah watchdog is off again");
	}
}

static void
sm8750_wdt_window(void)
{
	if (!sm8750_wdt_on) {
		return;
	}
	clock_interval_to_deadline(240, NSEC_PER_SEC, &sm8750_wdt_until);   /* past IOPMrootDomain's 180 s wake watchdog panic */
	sm8750_wdt_tick(NULL, NULL);
}

/* ---- the park ---- */

/* A long masked or non-preemptible stretch is the point here: no scheduler-hygiene timeout for it (DEVELOPMENT kernels). */
static inline void
sm8750_masked_forget(void)
{
#if SCHED_HYGIENE_DEBUG
	ml_spin_debug_clear_self();
#endif
}

/* An interrupt taken by hand while frozen (an IPI sent before the freeze): acknowledged and ended, XNU's signal bits stay set
 * and are handled after the release. Returns the INTID, 1023 when nothing was pending. */
static uint32_t
sm8750_swallow_pending(void)
{
	uint32_t id = (uint32_t)(__builtin_arm_rsr64(ICC_IAR1_EL1) & 0xffffff);
	if (id < 1020) {
		__builtin_arm_wsr64(ICC_EOIR1_EL1, id);
		__builtin_arm_isb(ISB_SY);
	}
	return id;
}

static void
sm8750_park_here(int cpu)
{
	if (sm8750_park_release) {
		return;
	}
	cpu_data_t *cdp = getCpuDatap();
	struct sm8750_idle_cpu *pc = &sm8750_idle[cpu];
	if (!pc->ready) {
		sm8750_idle_cpu_setup(cdp, pc);
	}
	bool swallowed = false;
	disable_preemption();
	boolean_t istate = ml_set_interrupts_enabled(FALSE);
	uint64_t ctl = __builtin_arm_rsr64("CNTV_CTL_EL0");
	__builtin_arm_wsr64("CNTV_CTL_EL0", ctl | CNTV_CTL_EL0_IMASKED);   /* this CPU's timer cannot wake it */
	__builtin_arm_isb(ISB_SY);
	os_atomic_or(&sm8750_parked, 1u << cpu, release);
	sm8750_park_phase[cpu] = SM8750_PARK_PARKED;
	for (;;) {
		if (sm8750_park_release) {
			break;
		}
		const bool frozen = sm8750_park_frozen != 0;
		if (frozen) {
			os_atomic_or(&sm8750_frozen_ack, 1u << cpu, release);   /* from here on no XNU code runs on this CPU */
		}
		uint32_t param = 0;
		int level = sm8750_idle_pick(pc, cpu, sm8750_park_level, mach_absolute_time(), UINT64_MAX, &param);
		(void)sm8750_idle_do(cdp, pc, level, param, sm8750_counter(), false);
		if (sm8750_park_release) {
			break;
		}
		if (__builtin_arm_rsr64("ISR_EL1") != 0) {
			if (!frozen) {
				/* An IPI (the peripherals' SPIs go to the boot CPU) from a CPU that is not parked yet: taken here, with the
				 * timer still masked and preemption off, so a sender waiting for it is not held up. */
				sm8750_park_windows[cpu]++;
				sm8750_masked_forget();
				ml_set_interrupts_enabled(TRUE);
				ml_set_interrupts_enabled(FALSE);
			} else if (sm8750_swallow_pending() < 1020) {
				sm8750_park_swallowed[cpu]++;
				swallowed = true;
			}
		}
	}
	sm8750_park_phase[cpu] = SM8750_PARK_LEAVING;
	__builtin_arm_wsr64("CNTV_CTL_EL0", ctl);
	__builtin_arm_isb(ISB_SY);
	timer_resync_deadlines();
	ClearIdlePop(FALSE);                       /* the decrementer from this CPU's deadlines, after the timebase moved */
	os_atomic_andnot(&sm8750_parked, 1u << cpu, release);
	sm8750_masked_forget();
	abandon_preemption_disable_measurement();
	ml_set_interrupts_enabled(istate);
	enable_preemption();
	if (swallowed) {
		(void)cpu_signal(cdp, SIGPnop, NULL, NULL);   /* the signals of the IPIs taken by hand */
	}
}

__attribute__((noreturn))
static void
sm8750_park_main(void *arg, wait_result_t wr __unused)
{
	int cpu = (int)(uintptr_t)arg;
	uint32_t seen = 0;
	thread_bind(cpu_to_processor(cpu));
	thread_block(THREAD_CONTINUE_NULL);
	for (;;) {
		sm8750_park_phase[cpu] = SM8750_PARK_WAITING;
		assert_wait((event_t)&sm8750_park_gen, THREAD_UNINT);
		if (os_atomic_load(&sm8750_park_gen, acquire) != seen) {
			clear_wait(current_thread(), THREAD_AWAKENED);
		} else {
			thread_block(THREAD_CONTINUE_NULL);
		}
		uint32_t gen = os_atomic_load(&sm8750_park_gen, acquire);
		if (gen == seen) {
			continue;
		}
		seen = gen;
		sm8750_park_seen[cpu] = gen;
		sm8750_park_phase[cpu] = SM8750_PARK_WOKEN;
		if ((sm8750_park_want & (1u << cpu)) != 0 && cpu_number() == cpu) {
			sm8750_park_here(cpu);
		}
	}
}

static void
sm8750_park_setup(void)
{
	int boot = ml_get_boot_cpu_number();
	int max = ml_get_max_cpu_number();
	for (int cpu = 0; cpu <= max && cpu < MAX_CPUS; cpu++) {
		if (cpu == boot || sm8750_park_thread[cpu] != THREAD_NULL || cpu_datap(cpu) == NULL) {
			continue;
		}
		thread_t t = THREAD_NULL;
		if (kernel_thread_start_priority(sm8750_park_main, (void *)(uintptr_t)cpu, MAXPRI_KERNEL, &t) == KERN_SUCCESS) {
			thread_set_thread_name(t, "sm8750-sleep-park");
			sm8750_park_thread[cpu] = t;
		}
	}
}

static void
sm8750_park_signal(uint32_t mask)
{
	__builtin_arm_dsb(DSB_ISH);
	for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
		if (mask & (1u << cpu)) {
			(void)cpu_signal(cpu_datap(cpu), SIGPnop, NULL, NULL);
		}
	}
}

/* ---- what a CPU that stopped answering was doing, from memory alone ---- */

#define PSCI_AFFINITY_INFO64    0xC4000004ULL

extern const char *proc_name_address(void *p);

static const char *const sm8750_park_phase_names[] = { "none", "waiting", "woken", "parked", "leaving" };
static const char *const sm8750_processor_state_names[PROCESSOR_STATE_LEN] = {
	"off-line", "?", "start", "pending-off-line", "idle", "dispatching", "running",
};

/* mach_absolute_time() THEN as microseconds before NOW, negative when it is ahead. */
static long long
sm8750_abs_us(uint64_t now, uint64_t then)
{
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(then <= now ? now - then : then - now, &ns);
	return then <= now ? (long long)(ns / NSEC_PER_USEC) : -(long long)(ns / NSEC_PER_USEC);
}

static void
sm8750_stuck_thread(int cpu, const char *what, thread_t t, uint64_t now_abs)
{
	if (t == THREAD_NULL || !ml_validate_nofault((vm_offset_t)t, sizeof(*t))) {
		printf("sm8750-stuck: cpu%d %s %p unreadable\n", cpu, what, t);
		return;
	}
	char name[MAXTHREADNAMESIZE] = "";
	thread_get_thread_name(t, name);
	char comm[MAXCOMLEN + 1] = "?";
	int pid = -1;
	task_t task = get_threadtask(t);
	if (task != TASK_NULL && ml_validate_nofault((vm_offset_t)task, sizeof(*task))) {
		pid = task_pid(task);
		void *proc = get_bsdtask_info(task);
		if (proc != NULL && ml_nofault_copy((vm_offset_t)proc_name_address(proc), (vm_offset_t)comm, MAXCOMLEN) != MAXCOMLEN) {
			strlcpy(comm, "?", sizeof(comm));
		}
		comm[MAXCOMLEN] = '\0';
	}
	processor_t runq = os_atomic_load(&t->__runq.runq, relaxed), bound = t->bound_processor, last = t->last_processor;
	printf("sm8750-stuck: cpu%d %s tid=%llu name=%.32s proc=%s pid=%d state=%#x pri=%d preempt=%u bound=%d runq=%d last=%d "
	    "made-runnable=%lldus on-park-gen=%d\n", cpu, what, thread_tid(t), name, comm, pid, t->state, t->sched_pri,
	    t->machine.preemption_count, bound != PROCESSOR_NULL ? bound->cpu_id : -1, runq != PROCESSOR_NULL ? runq->cpu_id : -1,
	    last != PROCESSOR_NULL ? last->cpu_id : -1, t->last_made_runnable_time ? sm8750_abs_us(now_abs, t->last_made_runnable_time) : -1,
	    t->wait_event == CAST_EVENT64_T(&sm8750_park_gen));
}

void
sm8750_stuck_dump(const char *who, uint32_t mask, bool poke)
{
	const uint64_t frq = __builtin_arm_rsr64("CNTFRQ_EL0");
	uint32_t irq0[MAX_CPUS] = { 0 };
	kern_return_t poked[MAX_CPUS] = { 0 };
	if (poke) {
		for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
			cpu_data_t *cdp = (mask & (1u << cpu)) ? cpu_datap(cpu) : NULL;
			if (cdp != NULL) {
				irq0[cpu] = (uint32_t)os_atomic_load(&cdp->cpu_stat.irq_ex_cnt, relaxed);
				poked[cpu] = cpu_signal(cdp, SIGPnop, NULL, NULL);
			}
		}
		/* 4 times the slowest exit: ss3's exit-latency-us 4400 (Linux sm8750.dtsi domain-idle-states) */
		delay(20000);
	}
	const uint64_t now = sm8750_counter(), now_abs = mach_absolute_time();
	uint64_t up_ns = 0;
	absolutetime_to_nanoseconds(now_abs, &up_ns);
	printf("sm8750-stuck: %s: CPUs %#x, seen from cpu%d at %llu ms: idle mask %#x, parked %#x, frozen %#x, park generation %u\n",
	    who, mask, cpu_number(), up_ns / NSEC_PER_MSEC, os_atomic_load(&sm8750_idle_mask, relaxed),
	    os_atomic_load(&sm8750_parked, relaxed), os_atomic_load(&sm8750_frozen_ack, relaxed),
	    os_atomic_load(&sm8750_park_gen, relaxed));
	for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
		cpu_data_t *cdp = (mask & (1u << cpu)) ? cpu_datap(cpu) : NULL;
		if (cdp == NULL) {
			continue;
		}
		const struct sm8750_idle_cpu *pc = &sm8750_idle[cpu];
		const uint32_t irqs = (uint32_t)os_atomic_load(&cdp->cpu_stat.irq_ex_cnt, relaxed);
		const arm_saved_state_t *st = (const arm_saved_state_t *)cdp->cpu_int_state;
		const struct sm8750_stuck_view v = {
			.idle_in = pc->crumb_in, .idle_out = pc->crumb_out,
			.irq_in = sm8750_irq_crumbs[cpu].in, .irq_out = sm8750_irq_crumbs[cpu].out,
			.in_irq = st != NULL, .poked = poke && poked[cpu] == KERN_SUCCESS, .poke_irqs = irqs - irq0[cpu],
		};
		const int level = pc->crumb_level;
		const int32_t affinity = (int32_t)sm8750_pm_call(PSCI_AFFINITY_INFO64, cdp->cpu_phys_id, 0, 0);
		printf("sm8750-stuck: cpu%d verdict=%s idle=%s param=%#x entered=%lldus left=%lldus psci=%d affinity=%d signal=%#x ast=%#x "
		    "pop=%lldus\n", cpu, sm8750_stuck_verdict_name(sm8750_stuck_verdict(&v)),
		    v.idle_in == 0 ? "never" : sm8750_idle_e[level >= 0 && level < SM8750_IDLE_LEVELS ? level : 0].name, pc->crumb_param,
		    sm8750_stuck_ago_us(now, v.idle_in, frq), v.idle_out >= v.idle_in ? sm8750_stuck_ago_us(now, v.idle_out, frq) : -1,
		    pc->crumb_ret, affinity, cdp->cpu_signal, cdp->cpu_pending_ast,
		    cdp->rtcPop == EndOfAllTime ? -1 : sm8750_abs_us(now_abs, cdp->rtcPop));

		char poke_text[32] = "-";
		if (v.poked) {
			(void)snprintf(poke_text, sizeof(poke_text), "+%u/20ms", v.poke_irqs);
		} else if (poke) {
			(void)snprintf(poke_text, sizeof(poke_text), "refused(%d)", poked[cpu]);
		}
		printf("sm8750-stuck: cpu%d irq=%u ipi=%llu timer=%llu poke=%s irq-entered=%lldus irq-left=%lldus in-irq=%#llx/%#llx/%#x\n",
		    cpu, irqs, cdp->cpu_stat.ipi_cnt, cdp->cpu_stat.timer_cnt, poke_text, sm8750_stuck_ago_us(now, v.irq_in, frq),
		    v.irq_out >= v.irq_in ? sm8750_stuck_ago_us(now, v.irq_out, frq) : -1,
		    st != NULL ? (unsigned long long)VM_KERNEL_UNSLIDE(get_saved_state_pc(st)) : 0ULL,
		    st != NULL ? (unsigned long long)VM_KERNEL_UNSLIDE(get_saved_state_lr(st)) : 0ULL,
		    st != NULL ? get_saved_state_cpsr(st) : 0u);

		processor_t proc = cpu_to_processor(cpu);
		if (proc != PROCESSOR_NULL) {
			printf("sm8750-stuck: cpu%d processor=%s running-since=%lldus idle-thread=%d\n", cpu,
			    (unsigned)proc->state < PROCESSOR_STATE_LEN ? sm8750_processor_state_names[proc->state] : "?",
			    sm8750_abs_us(now_abs, proc->last_dispatch), cdp->cpu_active_thread == proc->idle_thread);
		}
		sm8750_stuck_thread(cpu, "thread", cdp->cpu_active_thread, now_abs);
		if (sm8750_park_thread[cpu] != THREAD_NULL) {
			const uint8_t phase = sm8750_park_phase[cpu];
			char what[40];
			(void)snprintf(what, sizeof(what), "park phase=%s seen=%u",
			    phase < sizeof(sm8750_park_phase_names) / sizeof(sm8750_park_phase_names[0]) ? sm8750_park_phase_names[phase] : "?",
			    sm8750_park_seen[cpu]);
			sm8750_stuck_thread(cpu, what, sm8750_park_thread[cpu], now_abs);
		}
	}
}

/* ---- the boot CPU's loop ---- */

static uint32_t
sm8750_sleep_level(void)
{
	uint32_t level = sm8750_sleep_state < SM8750_IDLE_LEVELS ? sm8750_sleep_state : SM8750_IDLE_LEVELS - 1;
	if (level == 3 && !sm8750_llcc_ss3_ok()) {   /* k27 0064: live, the island as it is now */
		level = 2;
	}
	if (level > 0 && sm8750_psci_suspend_features < 0) {
		level = 0;
	}
	return level;
}

/* Arm the virtual timer TICKS from now (counter ticks), unmasked: CPU_SUSPEND or WFI returns when it fires. */
static inline void
sm8750_timer_in(uint64_t ticks)
{
	__builtin_arm_wsr64("CNTV_TVAL_EL0", ticks);
	__builtin_arm_wsr64("CNTV_CTL_EL0", CNTV_CTL_EL0_ENABLE);
	__builtin_arm_isb(ISB_SY);
}

static inline bool
sm8750_intid_ipi(uint32_t id)
{
	return id < 16 || (id >= SM8750_INTID_SPI_IPI && id < SM8750_INTID_SPI_IPI + 8);
}

/* The pending interrupt after a wake from the state (the highest one, ICC_HPPIR1): the poll timer is acknowledged and quietened
 * here (XNU never sees it) and an IPI acknowledged (its signal bits wait for the release); a peripheral's SPI (every SPI goes
 * to the boot CPU) is left pending, so its driver's handler takes it after the wake. 1023: none. */
static uint32_t
sm8750_take_pending(bool *ipi)
{
	uint32_t id = (uint32_t)(__builtin_arm_rsr64(ICC_HPPIR1_EL1) & 0xffffff);
	const bool pdc_spi = (id == SM8750_PDC_HALL_INTID && sm8750_pdc_hall_armed) ||
	    (id == SM8750_PDC_SPMI_INTID && (sm8750_pdc_pon_armed || sm8750_pdc_rtc_armed)) ||
	    (id == SM8750_IPCC_INTID && sm8750_ipcc != NULL);
	if (id >= 1020 || (id != SM8750_INTID_VTIMER && !sm8750_intid_ipi(id) && !pdc_spi)) {
		return id;
	}
	id = (uint32_t)(__builtin_arm_rsr64(ICC_IAR1_EL1) & 0xffffff);
	if (id >= 1020) {
		return id;
	}
	if (id == SM8750_INTID_VTIMER) {
		__builtin_arm_wsr64("CNTV_CTL_EL0", CNTV_CTL_EL0_ENABLE | CNTV_CTL_EL0_IMASKED);
		__builtin_arm_isb(ISB_SY);
	}
	if (id != SM8750_PDC_SPMI_INTID && !(id == SM8750_IPCC_INTID && sm8750_ipcc != NULL)) {
		/* Level-triggered SPMI and IPCC SPIs are EOI'd only after their latches clear. */
		__builtin_arm_wsr64(ICC_EOIR1_EL1, id);
		__builtin_arm_isb(ISB_SY);
	}
	if (sm8750_intid_ipi(id)) {
		*ipi = true;
	}
	/* (an SPI that overtook the timer between the two reads is acknowledged here: a level line asserts again) */
	return id;
}

static uint32_t
sm8750_ipcc_mmio_rd(void *ctx, uint32_t off)
{
	volatile uint32_t *base = (volatile uint32_t *)ctx;
	return base[off >> 2];
}

static void
sm8750_ipcc_mmio_wr(void *ctx, uint32_t off, uint32_t val)
{
	volatile uint32_t *base = (volatile uint32_t *)ctx;
	base[off >> 2] = val;
}

/*
 * IPCC SPI 229 (INTID 261) is not a system wakeup source: clear pending doorbell
 * signals in place following Linux drivers/mailbox/qcom-ipcc.c (qcom_ipcc_irq_fn),
 * count them, and return to s2idle. ErhaiAdsp drains the GLINK FIFO unconditionally
 * on wake so no messages are lost.
 */
static void
sm8750_handle_ipcc_irq(void)
{
	uint32_t cleared = sm8750_ipcc_drain_signals(sm8750_ipcc_mmio_rd, sm8750_ipcc_mmio_wr, (void *)(uintptr_t)sm8750_ipcc);
	sm8750_sleep_last_ipcc += cleared ? cleared : 1u;
	__builtin_arm_wsr64(ICC_EOIR1_EL1, SM8750_IPCC_INTID);
	__builtin_arm_isb(ISB_SY);
}

/* Either edge, or none: the PDC may report one as it is armed (Linux qcom-pdc.c). The line decides. */
static int
sm8750_handle_hall_irq(struct sm8750_pm_wake *b)
{
	sm8750_pdc_hall_irqs++;
	if (erhai_hall != NULL) {
		erhai_hall[SM8750_TLMM_INTR_STS_OFF >> 2] = 1u;
		__builtin_arm_dsb(DSB_SY);
	}
	uint32_t pin = sm8750_tlmm_gpio_to_pdc_pin(sm8750_gpio_hall);
	if (sm8750_pdc_ok && pin != 0u) {
		uint32_t pcfg = sm8750_pdc_rd32(SM8750_PDC_IRQ_CFG_BASE + 4u * pin);
		sm8750_pdc_wr32(SM8750_PDC_IRQ_CFG_BASE + 4u * pin,
		    sm8750_pdc_irq_cfg_arm(pcfg, SM8750_PDC_EDGE_DUAL, true));
	}
	/* Hall switch contact bounce filter (drivers/input/keyboard/gpio_keys.c: 5 ms debounce). */
	delay(ERHAI_HALL_DEBOUNCE_US);
	return erhai_hall != NULL && sm8750_pm_wake_cover(b, erhai_hall[1]) ? SM8750_WAKE_LID : 0;
}

static int
sm8750_handle_spmi_irq(void)
{
	uint32_t words[SM8750_SPMI_MAX_WORDS];
	uint32_t nwords = (sm8750_spmi_count + 31u) / 32u;
	if (nwords > SM8750_SPMI_MAX_WORDS) {
		nwords = SM8750_SPMI_MAX_WORDS;
	}
	for (uint32_t i = 0u; i < nwords; i++) {
		words[i] = sm8750_spmi_intr != NULL ? sm8750_spmi_intr[i] : 0u;
	}
	uint32_t rtc_sts = sm8750_rtc_alarm_chnl != NULL ?
	    sm8750_rtc_alarm_chnl[SM8750_SPMI_PIC_IRQ_STATUS >> 2] : 0u;
	uint32_t pon_sts = sm8750_pon_chnl != NULL ?
	    sm8750_pon_chnl[SM8750_SPMI_PIC_IRQ_STATUS >> 2] : 0u;
	bool rtc_hit = false, pon_hit = false, foreign = false;
	sm8750_spmi_dispatch_owned(words, nwords,
	    sm8750_pdc_rtc_armed ? sm8750_rtc_alarm_apid : -1, rtc_sts,
	    sm8750_pdc_pon_armed ? sm8750_pon_apid : -1, pon_sts,
	    &rtc_hit, &pon_hit, &foreign);
	if (rtc_hit) {
		sm8750_pdc_rtc_irqs++;
		sm8750_rtc_alarm_disarm();
		uint32_t now_s = 0u;
		const bool feed = sm8750_wdt_on && sm8750_rtc_read_raw(&now_s) &&
		    sm8750_s2idle_rtc_is_feed(now_s, sm8750_rtc_final_s, sm8750_wdt_on) && sm8750_rtc_alarm_next(now_s);
		__builtin_arm_wsr64(ICC_EOIR1_EL1, SM8750_PDC_SPMI_INTID);
		__builtin_arm_isb(ISB_SY);
		return feed ? SM8750_RTC_FEED : SM8750_WAKE_TIMER;
	}
	if (pon_hit) {
		sm8750_pdc_pon_irqs++;
		sm8750_qpnpint_mask_clear(sm8750_pon_chnl, SM8750_PON_PWRKEY_IRQ_BIT);
		__builtin_arm_wsr64(ICC_EOIR1_EL1, SM8750_PDC_SPMI_INTID);
		__builtin_arm_isb(ISB_SY);
		return SM8750_WAKE_POWER_KEY;
	}
	/* Foreign SPMI APID: never clear or misattribute; disable our line before EOI to prevent a level storm. */
	sm8750_pdc_foreign_spmi++;
	(void)armcpu_spi_set_enabled(SM8750_PDC_SPMI_INTID, false);
	__builtin_arm_wsr64(ICC_EOIR1_EL1, SM8750_PDC_SPMI_INTID);
	__builtin_arm_isb(ISB_SY);
	(void)foreign;
	return SM8750_WAKE_IRQ;
}

static void
sm8750_rpmh_read_counts(uint32_t out[3])
{
	out[0] = 0u;
	out[1] = 0u;
	out[2] = 0u;
	if (sm8750_rpmh_stats == NULL) {
		return;
	}
	for (int r = 0; r < 3; r++) {
		const volatile uint32_t *rec = sm8750_rpmh_stats + (SM8750_RPMH_RECORDS + 32 * r) / 4;
		const uint32_t name = rec[0];
		const uint32_t count = rec[1];
		if (name == 0x64736f61u) {        /* "aosd" */
			out[0] = count;
		} else if (name == 0x64737863u) { /* "cxsd" */
			out[1] = count;
		} else if ((name & 0x00ffffffu) == 0x00726464u) { /* "ddr" */
			out[2] = count;
		}
	}
}

static uint8_t
sm8750_sdam2_collapse_flags(const uint32_t rpmh0[3], bool exited)
{
	uint32_t rpmh1[3] = { 0u, 0u, 0u };
	sm8750_rpmh_read_counts(rpmh1);
	uint8_t flags = 0x10u; /* v1 packed layout in existing 0x68..0x6f slot */
	if (rpmh1[1] > rpmh0[1]) {
		flags |= 0x01u; /* cxsd_inc */
	}
	if (rpmh1[2] > rpmh0[2]) {
		flags |= 0x02u; /* ddr_inc */
	}
	if (rpmh1[0] > rpmh0[0]) {
		flags |= 0x04u; /* aosd_inc */
	}
	if (exited) {
		flags |= 0x08u; /* clean loop exit */
	}
	return flags;
}

static void
sm8750_sdam2_write_forensics(uint32_t elapsed_s, uint32_t poll_count, uint32_t wake_irq, int reason, uint8_t flags)
{
	if (!sm8750_sdam2_ready) {
		return;
	}
	const uint16_t e16 = elapsed_s > 0xffffu ? 0xffffu : (uint16_t)elapsed_s;
	const uint16_t p16 = poll_count > 0xffffu ? 0xffffu : (uint16_t)poll_count;
	const uint16_t q16 = wake_irq > 0xffffu ? 0xffffu : (uint16_t)wake_irq;
	const uint8_t r8 = reason > 0 && reason <= (uint8_t)~ERHAI_RESET_MASK ? (uint8_t)reason : 0u;
	const uint8_t buf[8] = {
		(uint8_t)(e16 & 0xffu),
		(uint8_t)((e16 >> 8) & 0xffu),
		(uint8_t)(p16 & 0xffu),
		(uint8_t)((p16 >> 8) & 0xffu),
		(uint8_t)(q16 & 0xffu),
		(uint8_t)((q16 >> 8) & 0xffu),
		r8,
		flags,
	};
	/* drivers/nvmem/qcom-spmi-sdam.c: persist packed v1 forensics in SDAM2 0x68..0x6f across reset. The wake reason takes the
	 * low half of its byte: the high half is how the last session ended (erhai_reset_cause.h), which this does not touch. */
	_Static_assert(SM8750_WAKE_CANCELLED <= (uint8_t)~ERHAI_RESET_MASK, "a wake reason fits the low half of its byte");
	for (unsigned i = 0; i < sizeof(buf); i++) {
		const uint8_t reg = (uint8_t)(SM8750_SLEEP_SDAM_OFFSET + i);
		(void)(i == 6 ? sm8750_sdam_update8(SM8750_SDAM2_PPID, reg, (uint8_t)~ERHAI_RESET_MASK, buf[i]) :
		    sm8750_sdam_write8(SM8750_SDAM2_PPID, reg, buf[i]));
	}
}

static int
sm8750_s2idle_loop(struct sm8750_pm_wake *b, cpu_data_t *cdp, struct sm8750_idle_cpu *pc, int level, uint64_t start, bool *ipi)
{
	const uint64_t frq = __builtin_arm_rsr64("CNTFRQ_EL0");
	/* drivers/base/power/main.c / machine_routines.c: GH_WDT_SET_TIME(30000, 32000) -> 10 s feed margin (matches sm8750_wdt_tick). */
	const uint64_t poll = frq / 1000 * sm8750_sleep_poll_ms;
	const uint64_t wdt_ticks = 10u * frq;
	const uint64_t limit = (uint64_t)sm8750_sleep_timer_s * frq;
	uint64_t poll_abs = 0;
	nanoseconds_to_absolutetime((uint64_t)sm8750_sleep_poll_ms * NSEC_PER_MSEC, &poll_abs);
	/* machine_routines.c: Gunyah WDT bark 30 s / bite 32 s -> 10 s idle feed cadence. */
	uint64_t wdt_abs = 0;
	nanoseconds_to_absolutetime(10u * NSEC_PER_SEC, &wdt_abs);
	/* The USB-C port's power is looked at when the loop runs anyway, for the watchdog: a charger may take 10 s to be seen. */
	const bool need_fast_poll = (b->src & (SM8750_SRC_KEYBOARD | SM8750_SRC_VOLUME_DOWN)) != 0u ||
	    ((b->src & SM8750_SRC_POWER) != 0u && !sm8750_pdc_pon_armed) ||
	    ((b->src & SM8750_SRC_LID) != 0u && !sm8750_pdc_hall_armed);
	uint32_t rpmh0[3] = { 0u, 0u, 0u };
	sm8750_rpmh_read_counts(rpmh0);
	uint64_t pinged = start;
	uint8_t came_back = 0u;
	int reason = 0;
	sm8750_sleep_last_polls = sm8750_sleep_last_spurious = sm8750_sleep_last_ipis = sm8750_sleep_last_ipcc = 0;
	sm8750_sdam2_write_forensics(0u, 0u, 0u, 0, sm8750_sdam2_collapse_flags(rpmh0, false));
	for (;;) {
		int r = sm8750_wake_poll(b);
		if (r != 0) {
			reason = r;
			break;
		}
		uint64_t now = sm8750_counter();
		if (limit != 0 && now - start >= limit) {
			reason = SM8750_WAKE_TIMER;
			break;
		}
		if (now - pinged >= wdt_ticks) {
			sm8750_wdt_ping();
			pinged = now;
			sm8750_sdam2_write_forensics((uint32_t)((now - start) / frq), (uint32_t)sm8750_sleep_last_polls,
			    0u, 0, sm8750_sdam2_collapse_flags(rpmh0, false) | came_back);
		}
		/* PDC-armed wakeups idle until the 10 s Gunyah WDT feed instead of polling every 100 ms. */
		uint64_t step_ticks = need_fast_poll ? poll : wdt_ticks - (now - pinged);
		uint64_t step_abs = need_fast_poll ? poll_abs : wdt_abs;
		if (limit != 0 && now - start + step_ticks > limit) {
			step_ticks = limit - (now - start);
			uint64_t rem_ns = (step_ticks * NSEC_PER_SEC) / frq;
			nanoseconds_to_absolutetime(rem_ns ? rem_ns : 1ULL, &step_abs);
		}
		sm8750_timer_in(step_ticks);
		uint32_t param = 0;
		uint64_t abs = mach_absolute_time();
		int l = sm8750_idle_pick(pc, cdp->cpu_number, level, abs, abs + step_abs, &param);
		(void)sm8750_idle_do(cdp, pc, l, param, sm8750_counter(), false);
		if (!came_back) {
			/* SDAM2 0x6f bit 5: the first idle of the loop returned; a reset without it never came back from it. */
			came_back = 0x20u;
			sm8750_sdam2_write_forensics((uint32_t)((sm8750_counter() - start) / frq), (uint32_t)sm8750_sleep_last_polls,
			    0u, 0, sm8750_sdam2_collapse_flags(rpmh0, false) | came_back);
		}
		uint32_t id = sm8750_take_pending(ipi);
		if (id == SM8750_INTID_VTIMER) {
			sm8750_sleep_last_polls++;
		} else if (id >= 1020) {
			sm8750_sleep_last_spurious++;
		} else if (sm8750_intid_ipi(id)) {
			sm8750_sleep_last_ipis++;
		} else if (id == SM8750_PDC_HALL_INTID && sm8750_pdc_hall_armed) {
			int wr = sm8750_handle_hall_irq(b);
			if (wr != 0) {
				reason = wr;
				break;
			}
		} else if (id == SM8750_PDC_SPMI_INTID && (sm8750_pdc_pon_armed || sm8750_pdc_rtc_armed)) {
			int wr = sm8750_handle_spmi_irq();
			if (wr == SM8750_RTC_FEED) {
				/* The feed the vtimer cannot bring while CX is collapsed: counted as a poll. */
				sm8750_sleep_last_polls++;
				sm8750_wdt_ping();
				pinged = sm8750_counter();
				sm8750_sdam2_write_forensics((uint32_t)((pinged - start) / frq), (uint32_t)sm8750_sleep_last_polls,
				    0u, 0, sm8750_sdam2_collapse_flags(rpmh0, false) | came_back);
				continue;
			}
			if (wr == SM8750_WAKE_IRQ) {
				sm8750_sleep_last_irq = id;
			}
			reason = wr;
			break;
		} else if (id == SM8750_IPCC_INTID && sm8750_ipcc != NULL) {
			sm8750_handle_ipcc_irq();
		} else {
			sm8750_sleep_last_irq = id;
			reason = SM8750_WAKE_IRQ;
			break;
		}
	}
	const uint32_t exit_irq = (reason == SM8750_WAKE_IRQ) ? sm8750_sleep_last_irq : 0u;
	sm8750_sdam2_write_forensics((uint32_t)((sm8750_counter() - start) / frq), (uint32_t)sm8750_sleep_last_polls,
	    exit_irq, reason, sm8750_sdam2_collapse_flags(rpmh0, true) | came_back);
	return reason;
}

/* After a power key wake: until the key is up (at most 3 s), so that ErhaiButtons sees no press and macOS no sleep request. */
static void
sm8750_wait_power_release(bool *ipi)
{
	const uint64_t step = __builtin_arm_rsr64("CNTFRQ_EL0") / 50;   /* 20 ms */
	for (int i = 0; i < 150; i++) {
		uint8_t pon = 0;
		if (sm8750_spmi_read(sm8750_pon_apid, SM8750_PON_RT_STS, &pon, 1) != 0 || (pon & SM8750_PON_KPDPWR) == 0) {
			return;
		}
		sm8750_timer_in(step);
		__builtin_arm_dsb(DSB_SY);
		__builtin_arm_wfi();
		(void)sm8750_take_pending(ipi);
	}
}

/* ==== k27 0064 begin: a driver's cancel of the suspend in progress ==== */
/*
 * A driver that cannot take part in this sleep (its hardware would not go down, or not come back) asks
 * sm8750_s2idle_cancel(who, why), or IOPMrootDomain's callPlatformFunction("sm8750-sleep-cancel", who, why) without linking this
 * kernel, during its kOff (setPowerState) or its PreSleep platform action. The suspend then does not happen: it returns before
 * the park (or abandons the park, as for a CPU that does not park), the platform wake actions run, every driver is taken up
 * again and the wake reason is "erhai_board.cancelled". The window (sm8750_s2idle_policy.h) opens when the root domain starts taking
 * the drivers down and shuts at the freeze; outside it the request is refused, logged, and the sleep goes on as before. sm8750-sleep-cancel-test=N: the kernel itself asks, as a driver would, at PreSleep of suspend N.
 */
static uint32_t sm8750_sleep_cancel_test;          /* sm8750-sleep-cancel-test=N */
static struct sm8750_cancel sm8750_cancel;
static SIMPLE_LOCK_DECLARE(sm8750_cancel_lock, 0);

static boolean_t
sm8750_cancel_lock_take(void)
{
	boolean_t istate = ml_set_interrupts_enabled(FALSE);
	simple_lock(&sm8750_cancel_lock, LCK_GRP_NULL);
	return istate;
}

static void
sm8750_cancel_lock_drop(boolean_t istate)
{
	simple_unlock(&sm8750_cancel_lock);
	ml_set_interrupts_enabled(istate);
}

void
sm8750_s2idle_cancel_window(bool fresh, bool lid_sleep)
{
	if (!sm8750_sleep_on) {
		return;
	}
	boolean_t istate = sm8750_cancel_lock_take();
	sm8750_cancel_open(&sm8750_cancel, sm8750_sleep_count + 1, fresh, lid_sleep && (sm8750_sleep_wake & SM8750_SRC_LID));
	sm8750_cancel_lock_drop(istate);
}

void
sm8750_s2idle_lid_opened(void)
{
	if (!sm8750_sleep_on) {
		return;
	}
	boolean_t istate = sm8750_cancel_lock_take();
	sm8750_cancel_lid_opened(&sm8750_cancel);
	sm8750_cancel_lock_drop(istate);
}

bool
sm8750_s2idle_cancel_test_due(void)
{
	return sm8750_sleep_on && sm8750_cancel_test_due(sm8750_sleep_cancel_test, sm8750_sleep_count + 1);
}

int
sm8750_s2idle_cancel(const char *who, const char *why)
{
	char w[SM8750_CANCEL_WHO], y[SM8750_CANCEL_WHY], first[SM8750_CANCEL_WHO], first_why[SM8750_CANCEL_WHY];
	sm8750_cancel_copy(w, sizeof(w), who);
	sm8750_cancel_copy(y, sizeof(y), why);
	if (!sm8750_sleep_on) {
		return SM8750_CANCEL_OFF;
	}
	boolean_t istate = sm8750_cancel_lock_take();
	const int r = sm8750_cancel_request(&sm8750_cancel, true, w, y);
	const uint32_t attempt = sm8750_cancel.attempt, callers = sm8750_cancel.callers;
	const uint64_t refused = sm8750_cancel.refused;
	memcpy(first, sm8750_cancel.who, sizeof(first));
	memcpy(first_why, sm8750_cancel.why, sizeof(first_why));
	sm8750_cancel_lock_drop(istate);
	if (r == SM8750_CANCEL_TAKEN) {
		if (callers == 1) {
			printf("sm8750-sleep: suspend %u cancelled by %s: %s: nothing is suspended, the system wakes\n",
			    attempt, first, first_why);
		} else {
			printf("sm8750-sleep: suspend %u: %s also asks to cancel (%s); already cancelled by %s\n", attempt, w, y, first);
		}
	} else if (sm8750_cancel_refusal_logged(refused)) {
		printf("sm8750-sleep: %s asks to cancel the suspend (%s): %s (refusal %llu)\n", w, y, r == SM8750_CANCEL_OFF ?
		    "not honoured: the sleep goes on" : r == SM8750_CANCEL_LATE ? "too late (the CPUs are frozen)" :
		    "no system sleep in progress", refused);
	}
	return r;
}

/* The park wait polls without consuming the veto. The abort path consumes it at the freeze boundary. */
static bool
sm8750_cancel_is_pending(void)
{
	boolean_t istate = sm8750_cancel_lock_take();
	const bool pending = sm8750_cancel_pending(&sm8750_cancel);
	sm8750_cancel_lock_drop(istate);
	return pending;
}

/* Consume a veto and copy the first caller's name and reason. At FREEZE, shut the window even without a veto. */
static bool
sm8750_cancel_take(bool freeze, char *who, char *why)
{
	boolean_t istate = sm8750_cancel_lock_take();
	const bool cancelled = sm8750_cancel_consume(&sm8750_cancel, freeze);
	if (cancelled) {
		memcpy(who, sm8750_cancel.who, SM8750_CANCEL_WHO);
		memcpy(why, sm8750_cancel.why, SM8750_CANCEL_WHY);
	}
	sm8750_cancel_lock_drop(istate);
	return cancelled;
}

static void
sm8750_cancel_end(void)
{
	boolean_t istate = sm8750_cancel_lock_take();
	sm8750_cancel_close(&sm8750_cancel);
	sm8750_cancel_lock_drop(istate);
}
/* ==== k27 0064 end ==== */

static void
sm8750_rpmh_log(const char *when, uint32_t n)
{
	char rpmh[160];
	sm8750_rpmh_line(rpmh, sizeof(rpmh));

	char item_buf[SM8750_SMEM_SUBSYS_COUNT][48];
	const char *items[SM8750_SMEM_SUBSYS_COUNT];
	const char *absent[SM8750_SMEM_SUBSYS_COUNT];
	uint32_t item_cnt = 0u;
	uint32_t absent_cnt = 0u;
	const char *fallback = "not mapped";

	if (sm8750_smem != NULL) {
		const uint64_t now = sm8750_counter();
		for (size_t i = 0; i < SM8750_SMEM_SUBSYS_COUNT; i++) {
			const struct sm8750_smem_subsys_desc *d = &sm8750_smem_subsystems[i];
			struct sm8750_smem_sleep_stat st;
			if (!sm8750_smem_read_sleep_stat(sm8750_smem, SM8750_SMEM_SIZE, d->pid, d->item, now, &st)) {
				absent[absent_cnt++] = d->name;
				continue;
			}
			const uint64_t ms = st.accumulated / 19200ULL;
			snprintf(item_buf[item_cnt], sizeof(item_buf[item_cnt]), "%s %u/%llu.%03llus%s",
			    d->name, st.count, ms / 1000ULL, ms % 1000ULL, st.in_sleep ? "*" : "");
			items[item_cnt] = item_buf[item_cnt];
			item_cnt++;
		}
		if (item_cnt == 0u) {
			struct sm8750_smem_part gpart;
			const bool has_toc = sm8750_smem_find_partition(sm8750_smem, SM8750_SMEM_SIZE,
			    SM8750_SMEM_GLOBAL_HOST, SM8750_SMEM_GLOBAL_HOST, &gpart);
			fallback = has_toc ? "none" : "no-toc";
		}
	}

	sm8750_rpmh_emit_sleep_status(n, when, rpmh, items, item_cnt, fallback, sm8750_rpmh_emit_printf, NULL);
	if (!sm8750_smem_absent_logged) {
		sm8750_smem_absent_logged = true;
		sm8750_rpmh_emit_smem_absent(absent, absent_cnt, sm8750_smem != NULL, sm8750_rpmh_emit_printf, NULL);
	}
}

int
sm8750_s2idle_enter(void (*quiesce)(void), void (*active)(void))
{
	if (!sm8750_sleep_on) {
		return SM8750_WAKE_ABORTED;
	}
	sm8750_sleep_hw_setup();
	sm8750_park_setup();
	processor_t prev = thread_bind(master_processor);
	thread_block(THREAD_CONTINUE_NULL);
	const int boot = cpu_number();
	const uint32_t n = ++sm8750_sleep_count;
	/* k27 0064: consume any kOff or PreSleep veto. Otherwise leave the window open for the park. */
	char cancel_who[SM8750_CANCEL_WHO], cancel_why[SM8750_CANCEL_WHY];
	if (sm8750_cancel_take(false, cancel_who, cancel_why)) {
		sm8750_sleep_last_ms = 0;
		sm8750_sleep_last_reason = SM8750_WAKE_CANCELLED;
		sm8750_sleep_reasons[SM8750_WAKE_CANCELLED]++;
		printf("sm8750-sleep: suspend %u cancelled before the park by %s (%s): nothing suspended, a normal wake follows\n", n,
		    cancel_who, cancel_why);
		sm8750_cancel_end();
		thread_bind(prev);
		thread_block(THREAD_CONTINUE_NULL);
		return SM8750_WAKE_CANCELLED;
	}
	const int level = (int)sm8750_sleep_level();
	if (sm8750_llcc_live) {
		/* k27 0064: the island as this suspend found it (read for its level with sm8750-sleep-state=3, else read now) */
		if (sm8750_sleep_state < 3) {
			(void)sm8750_llcc_island_now();
		}
		const bool reserved = os_atomic_load(&sm8750_llcc_live_seen, relaxed) == 1;
		printf("sm8750-sleep: suspend %u: LLCC ISLAND1 read at the entry: reserved ways %#x, bonus ways %#x: %s (boot reading: %s)\n",
		    n, os_atomic_load(&sm8750_llcc_live_res, relaxed), os_atomic_load(&sm8750_llcc_live_bonus, relaxed),
		    sm8750_sleep_state < 3 ? (reserved ? "reserved (sm8750-sleep-state < 3: ss3 not asked)" : "NOT reserved") :
		    level == 3 ? (reserved ? "reserved: ss3 allowed" : "NOT reserved (sm8750-llcc-island-ok=1: ss3 anyway)") :
		    reserved ? "reserved (no CPU_SUSPEND: WFI)" : "NOT reserved: cl5 at most", sm8750_llcc_island < 0 ? "not read" :
		    sm8750_llcc_island ? "reserved" : "NOT reserved");
		sm8750_llcc_live_log("sm8750-sleep");
	}
	struct sm8750_pm_wake base;
	sm8750_wake_baseline(&base);
	/* An open raw Hall baseline can precede the debounced notification.
	 * After a closed baseline, the normal lid wake detector stays armed. */
	if (erhai_hall != NULL && !base.closed) {
		sm8750_s2idle_lid_opened();
	}
	sm8750_wdt_arm();
	clock_sec_t now_utc;
	clock_usec_t now_us;
	clock_get_calendar_microtime(&now_utc, &now_us);
	sm8750_sleep_timer_s = sm8750_pm_timer(sm8750_sleep_max_s, os_atomic_load(&sm8750_sleep_alarm_utc, relaxed), now_utc);
	printf("sm8750-sleep: suspend %u: CPUs down to %s, wake on%s%s%s%s%s%s, poll %u ms, watchdog %s\n", n,
	    sm8750_idle_e[level].name, base.src & SM8750_SRC_POWER ? " power-key" : "", base.src & SM8750_SRC_LID ? " cover-open" : "",
	    base.src & SM8750_SRC_KEYBOARD ? " keyboard" : "", base.src & SM8750_SRC_USB ? " usb" : "",
	    base.src & SM8750_SRC_VOLUME_DOWN ? " volume-down" : "", sm8750_sleep_timer_s ? " timer" : "", sm8750_sleep_poll_ms,
	    sm8750_wdt_on ? "armed (32 s bite)" : "off");
	if (sm8750_sleep_timer_s) {
		printf("sm8750-sleep: automatic wake after %u s (%s)\n", sm8750_sleep_timer_s,
		    sm8750_sleep_timer_s == sm8750_sleep_max_s ? "sm8750-sleep-max" : "scheduled");
	}
	sm8750_soccp_gate_entry(n);
	sm8750_rpmh_log("entry", n);

	/* 1. park the others */
	uint32_t want = 0;
	for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
		if (cpu != boot && sm8750_park_thread[cpu] != THREAD_NULL && cpu_to_processor(cpu) != PROCESSOR_NULL &&
		    cpu_to_processor(cpu)->state != PROCESSOR_OFF_LINE) {
			want |= 1u << cpu;
		}
	}
	sm8750_park_release = 0;
	sm8750_park_frozen = 0;
	sm8750_park_level = level;
	sm8750_park_want = want;
	os_atomic_store(&sm8750_parked, 0, relaxed);
	os_atomic_store(&sm8750_frozen_ack, 0, relaxed);
	os_atomic_inc(&sm8750_park_gen, release);
	thread_wakeup((event_t)&sm8750_park_gen);
	const char *abort_why = NULL;
	uint32_t missing = 0;
	uint64_t deadline;
	clock_interval_to_deadline(1000, NSEC_PER_MSEC, &deadline);
	while ((os_atomic_load(&sm8750_parked, acquire) & want) != want) {
		if (sm8750_cancel_is_pending()) {   /* k27 0064: a driver's cancel while the others park */
			abort_why = "cancelled";
			break;
		}
		if (mach_absolute_time() > deadline) {
			missing = want & ~os_atomic_load(&sm8750_parked, acquire);
			abort_why = "did not park within 1 s";
			break;
		}
		delay(50);
	}

	/* 2. freeze: interrupts off here, and every parked CPU acknowledges that it takes none either */
	disable_preemption();
	boolean_t istate = ml_set_interrupts_enabled(FALSE);
	const uint64_t frq = __builtin_arm_rsr64("CNTFRQ_EL0");
	/* k27 0064: the cancel window shuts here; from now on no other thread runs before the wake */
	const bool cancelled = sm8750_cancel_take(true, cancel_who, cancel_why);
	if (cancelled && abort_why == NULL) {
		abort_why = "cancelled";
	}
	if (abort_why == NULL) {
		sm8750_park_frozen = 1;
		sm8750_park_signal(want);
		for (uint64_t until = sm8750_counter() + frq / 10; (os_atomic_load(&sm8750_frozen_ack, acquire) & want) != want;) {
			if (sm8750_counter() > until) {
				missing = want & ~os_atomic_load(&sm8750_frozen_ack, acquire);
				abort_why = "did not stop taking interrupts within 100 ms";
				break;
			}
		}
	}
	if (abort_why != NULL) {
		sm8750_park_frozen = 0;
		sm8750_park_release = 1;
		sm8750_park_signal(want);
		sm8750_masked_forget();
		abandon_preemption_disable_measurement();
		ml_set_interrupts_enabled(istate);
		enable_preemption();
		for (int i = 0; i < 10000 && os_atomic_load(&sm8750_parked, acquire) != 0; i++) {
			delay(100);
		}
		const uint32_t unreleased = os_atomic_load(&sm8750_parked, acquire);
		const int why = cancelled ? SM8750_WAKE_CANCELLED : SM8750_WAKE_ABORTED;
		if (cancelled) {
			printf("sm8750-sleep: suspend %u cancelled during the park by %s (%s): the CPUs released, nothing suspended\n", n,
			    cancel_who, cancel_why);
		} else {
			sm8750_sleep_aborts++;
			printf("sm8750-sleep: suspend %u aborted: CPUs %#x %s\n", n, missing, abort_why);
			if (missing != 0) {
				sm8750_stuck_dump("sm8750-sleep", missing, true);
			}
		}
		if (unreleased != 0) {
			printf("sm8750-sleep: suspend %u: CPUs %#x did not leave the park within 1 s\n", n, unreleased);
			sm8750_stuck_dump("sm8750-sleep", unreleased, true);
		}
		sm8750_sleep_last_ms = 0;
		sm8750_sleep_last_reason = why;
		sm8750_sleep_reasons[why]++;
		sm8750_cancel_end();
		thread_bind(prev);
		thread_block(THREAD_CONTINUE_NULL);
		sm8750_wdt_window();
		return why;
	}
	if (quiesce != NULL) {
		quiesce();
	}
	sm8750_rpmh_flush_irqs_off();
	sm8750_rpmh_capture_snap_irqs_off();
	sm8750_pdc_arm_s2idle(&base);
	cpu_data_t *cdp = getCpuDatap();
	struct sm8750_idle_cpu *pc = &sm8750_idle[boot];
	if (!pc->ready) {
		sm8750_idle_cpu_setup(cdp, pc);
	}
	const uint64_t ctl = __builtin_arm_rsr64("CNTV_CTL_EL0");
	const uint64_t abs0 = mach_absolute_time();
	const uint64_t cnt0 = sm8750_counter();
	const uint64_t lvl_ent0 = pc->entries[level];
	const uint64_t lvl_den0 = pc->denied[level];
	const uint64_t lvl_rej0 = pc->rejected[level];

	/* 3. the loop */
	bool ipi = false;
	int reason = sm8750_s2idle_loop(&base, cdp, pc, level, cnt0, &ipi);
	const uint64_t cnt1 = sm8750_counter();
	const uint64_t lvl_ent = pc->entries[level] - lvl_ent0;
	const uint64_t lvl_den = pc->denied[level] - lvl_den0;
	const uint64_t lvl_rej = pc->rejected[level] - lvl_rej0;
	sm8750_pdc_disarm_s2idle();
	if (reason == SM8750_WAKE_POWER_KEY) {
		sm8750_wait_power_release(&ipi);
	}

	/* 4. back */
	__builtin_arm_wsr64("CNTV_CTL_EL0", ctl);
	__builtin_arm_isb(ISB_SY);
	sm8750_slept_abs = mach_absolute_time() - abs0;
	rtclock_base_abstime = abs0 - ml_get_hwclock();             /* mach_absolute_time() resumes where it stopped */
	for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
		cpu_data_t *c = cpu_datap(cpu);
		if (c != NULL) {
			c->cpu_base_timebase = rtclock_base_abstime;
		}
	}
	commpage_update_timebase();
	sm8750_slept_pending = true;
	if (active != NULL) {
		active();
	}
	sm8750_park_frozen = 0;
	sm8750_park_release = 1;
	sm8750_park_signal(want);
	uint32_t stuck = 0;
	for (uint64_t until = sm8750_counter() + frq / 2; os_atomic_load(&sm8750_parked, acquire) != 0;) {
		if (sm8750_counter() > until) {
			stuck = os_atomic_load(&sm8750_parked, acquire);
			break;
		}
	}
	timer_resync_deadlines();
	ClearIdlePop(FALSE);
	sm8750_masked_forget();
	abandon_preemption_disable_measurement();
	ml_set_interrupts_enabled(istate);
	enable_preemption();
	if (ipi) {
		(void)cpu_signal(cdp, SIGPnop, NULL, NULL);   /* the signals of the IPIs the loop took by hand */
	}
	thread_bind(prev);
	thread_block(THREAD_CONTINUE_NULL);

	const uint64_t ms = (cnt1 - cnt0) * 1000 / frq;
	sm8750_sleep_last_ms = ms;
	sm8750_sleep_total_ms += ms;
	sm8750_sleep_last_reason = reason;
	sm8750_sleep_reasons[reason]++;
	if (reason == SM8750_WAKE_IRQ) {
		printf("sm8750-sleep: suspend %u: woke after %llu.%03llu s by interrupt %u; %llu polls, %llu IPIs, %llu spurious, %llu ipcc; "
		    "%s +%llu (denied +%llu, rejected +%llu)\n", n, ms / 1000, ms % 1000, sm8750_sleep_last_irq,
		    sm8750_sleep_last_polls, sm8750_sleep_last_ipis, sm8750_sleep_last_spurious, sm8750_sleep_last_ipcc,
		    sm8750_idle_e[level].name, lvl_ent, lvl_den, lvl_rej);
	} else {
		printf("sm8750-sleep: suspend %u: woke after %llu.%03llu s by %s; %llu polls, %llu IPIs, %llu spurious, %llu ipcc; "
		    "%s +%llu (denied +%llu, rejected +%llu)\n", n, ms / 1000, ms % 1000,
		    sm8750_s2idle_reason_name(reason), sm8750_sleep_last_polls, sm8750_sleep_last_ipis,
		    sm8750_sleep_last_spurious, sm8750_sleep_last_ipcc, sm8750_idle_e[level].name, lvl_ent, lvl_den, lvl_rej);
	}
	sm8750_rpmh_log("wake", n);
	const uint32_t soccp = sm8750_soccp_dstate();
	printf("sm8750-sleep: suspend %u wake: SoCCP %s (TCSR %#x)\n", n, sm8750_soccp_dstate_name(soccp), soccp);
	sm8750_rpmh_log_tcs_snap(n);
	if (stuck != 0) {
		sm8750_stuck_dump("sm8750-sleep", stuck, true);
		panic("sm8750-sleep: CPUs %#x did not come back from the park after suspend %u", stuck, n);
	}
	sm8750_cancel_end();   /* k27 0064 */
	sm8750_wdt_window();
	return reason;
}

bool
sm8750_s2idle_take_wake_utc(unsigned long *secs, unsigned int *usecs)
{
	if (!sm8750_slept_pending) {
		return false;
	}
	sm8750_slept_pending = false;
	clock_sec_t s = 0;
	clock_usec_t us = 0;
	clock_get_calendar_microtime(&s, &us);      /* the calendar as mach_absolute_time() has it, sleep not counted */
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(sm8750_slept_abs, &ns);
	sm8750_pm_add_slept(s, us, ns, secs, usecs);
	return true;
}

static void
sm8750_test_tick(thread_call_param_t p0 __unused, thread_call_param_t p1 __unused)
{
	sm8750_sleep_tests++;
	printf("sm8750-sleep: test sleep %u of %u (sm8750-sleep-test): asking IOPMrootDomain to sleep now\n", sm8750_sleep_tests,
	    sm8750_sleep_test_count);
	if (sm8750_sleep_request != NULL) {
		sm8750_sleep_request();
	}
}

void
sm8750_sleep_system_up(void (*request_sleep)(void))
{
	if (!sm8750_sleep_on) {
		return;
	}
	sm8750_sleep_request = request_sleep;
	sm8750_cancel_end();   /* k27 0064: awake: no suspend in progress */
	sm8750_park_setup();
	if (sm8750_sleep_test_s == 0 || sm8750_sleep_tests >= sm8750_sleep_test_count) {
		return;
	}
	if (sm8750_test_call == NULL) {
		sm8750_test_call = thread_call_allocate_with_options(sm8750_test_tick, NULL, THREAD_CALL_PRIORITY_KERNEL,
		    THREAD_CALL_OPTIONS_ONCE);
	}
	uint64_t deadline;
	clock_interval_to_deadline(sm8750_sleep_test_s, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(sm8750_test_call, deadline);
	printf("sm8750-sleep: test sleep %u of %u in %u s\n", sm8750_sleep_tests + 1, sm8750_sleep_test_count, sm8750_sleep_test_s);
}

size_t
sm8750_sleep_format(char *buf, size_t len)
{
	size_t n = (size_t)snprintf(buf, len, "%s; state %u, poll %u ms, wake mask %#x, max %u s; suspends %u (aborted %u), "
	    "last %llu ms by %s, total %llu ms; wakes:", sm8750_sleep_on ? "on" : "off", sm8750_sleep_state, sm8750_sleep_poll_ms,
	    sm8750_sleep_wake, sm8750_sleep_max_s, sm8750_sleep_count, sm8750_sleep_aborts, sm8750_sleep_last_ms,
	    sm8750_s2idle_reason_name(sm8750_sleep_last_reason), sm8750_sleep_total_ms);
	for (int r = 2; r < (int)(sizeof(sm8750_wake_names) / sizeof(sm8750_wake_names[0])) && n < len; r++) {
		n += (size_t)snprintf(buf + n, len - n, " %s %llu", sm8750_wake_names[r], sm8750_sleep_reasons[r]);
	}
	if (n < len) {   /* k27 0064: the drivers' cancels; the island live or as read at boot */
		n += (size_t)snprintf(buf + n, len - n, "; driver cancels %llu (%llu refused); ", sm8750_cancel.total,
		    sm8750_cancel.refused);
	}
	if (n < len) {
		n += sm8750_llcc_line(buf + n, len - n);
		if (n >= len) {
			n = len - 1;
		}
		if (sm8750_llcc_early_programmed && n < len) {
			sm8750_append_fmt(&n, len, snprintf(buf + n, len - n, " [early]"));
		}
	}
	if (n < len) {
		sm8750_append_fmt(&n, len, snprintf(buf + n, len - n, "; rpmh "));
	}
	if (n < len) {
		n += sm8750_rpmh_line(buf + n, len - n);
		if (n >= len) {
			n = len - 1;
		}
	}
	if (n < len) {
		sm8750_append_fmt(&n, len, snprintf(buf + n, len - n, "; smem "));
	}
	if (n < len) {
		n += sm8750_smem_sleep_line(buf + n, len - n);
		if (n >= len) {
			n = len - 1;
		}
	}
	if (n < len) {
		sm8750_append_fmt(&n, len, snprintf(buf + n, len - n,
		    "; rpmh-tx %u (err:%u max-us:%u first tcs%u %#x=%#x rb %#x=%#x %s %uus cmd0:%#x), flush %u (s:%u w:%u busy:%u err:%u), adsp %d",
		    sm8750_rpmh_tx_count, sm8750_rpmh_tx_err, sm8750_rpmh_max_waited_us,
		    sm8750_rpmh_first_tcs, sm8750_rpmh_first_addr, sm8750_rpmh_first_data,
		    sm8750_rpmh_first_rb_addr, sm8750_rpmh_first_rb_data,
		    !sm8750_rpmh_first_logged ? "none" : sm8750_rpmh_first_ok ? "ok" : "mismatch",
		    sm8750_rpmh_first_waited_us, sm8750_rpmh_first_cmd_status,
		    sm8750_rpmh_flush_count, sm8750_rpmh_last_sleep_cmds, sm8750_rpmh_last_wake_cmds,
		    sm8750_rpmh_flush_busy, sm8750_rpmh_flush_err, sm8750_rpmh_cache.adsp_handover_done ? 1 : 0));
	}
	if (n < len) {
		sm8750_append_fmt(&n, len, snprintf(buf + n, len - n,
		    "; pdc v%#x (%s, spi hall:%d spmi:%d, irqs hall:%u pon:%u rtc:%u foreign:%u); sdam2 %#x (%s)",
		    sm8750_pdc_version, sm8750_pdc_ok ? "v3.2+" : "off",
		    sm8750_pdc_hall_attached ? 1 : 0, sm8750_pdc_spmi_attached ? 1 : 0,
		    sm8750_pdc_hall_irqs, sm8750_pdc_pon_irqs, sm8750_pdc_rtc_irqs, sm8750_pdc_foreign_spmi,
		    (unsigned)SM8750_SLEEP_SDAM_OFFSET, sm8750_sdam2_ensure_ready() ? "ready" : "off"));
	}
	if (n < len) {
		sm8750_append_fmt(&n, len, snprintf(buf + n, len - n, "\n"));
	}
	return n < len ? n : len - 1;
}

static void
sm8750_sleep_init(void)
{
	sm8750_rpmh_ensure_init();
	uint32_t on = 0;
	if (!PE_parse_boot_argn("sm8750-sleep", &on, sizeof(on)) || on != 1) {
		return;
	}
	if (ml_psci_conduit != SM8750_CONDUIT_SMC) {
		printf("sm8750-sleep: PSCI is not through SMC (ADT /psci): native only, system sleep stays off\n");
		return;
	}
	PE_parse_boot_argn("sm8750-sleep-state", &sm8750_sleep_state, sizeof(sm8750_sleep_state));
	PE_parse_boot_argn("sm8750-sleep-poll", &sm8750_sleep_poll_ms, sizeof(sm8750_sleep_poll_ms));
	PE_parse_boot_argn("sm8750-sleep-wake", &sm8750_sleep_wake, sizeof(sm8750_sleep_wake));
	PE_parse_boot_argn("sm8750-sleep-max", &sm8750_sleep_max_s, sizeof(sm8750_sleep_max_s));
	PE_parse_boot_argn("sm8750-sleep-wdt", &sm8750_sleep_wdt, sizeof(sm8750_sleep_wdt));
	PE_parse_boot_argn("sm8750-sleep-test", &sm8750_sleep_test_s, sizeof(sm8750_sleep_test_s));
	if (PE_parse_boot_argn("sm8750-sleep-hall-gpio", &sm8750_gpio_hall, sizeof(sm8750_gpio_hall)) && sm8750_gpio_hall >= 256) {
		sm8750_gpio_hall = SM8750_GPIO_HALL;
	}
	if (PE_parse_boot_argn("sm8750-sleep-kbd-gpio", &sm8750_gpio_kbd_status, sizeof(sm8750_gpio_kbd_status)) && sm8750_gpio_kbd_status >= 256) {
		sm8750_gpio_kbd_status = SM8750_GPIO_KBD_STATUS;
	}
	PE_parse_boot_argn("sm8750-sleep-test-count", &sm8750_sleep_test_count, sizeof(sm8750_sleep_test_count));
	PE_parse_boot_argn("sm8750-sleep-cancel-test", &sm8750_sleep_cancel_test, sizeof(sm8750_sleep_cancel_test));
	if (sm8750_sleep_poll_ms < 20) {
		sm8750_sleep_poll_ms = 20;
	} else if (sm8750_sleep_poll_ms > 1000) {
		sm8750_sleep_poll_ms = 1000;
	}
	uint32_t reset_after = 0;
	if (sm8750_sleep_max_s == 0 && (sm8750_sleep_test_s != 0 ||
	    (PE_parse_boot_argn("erhai-reset-after", &reset_after, sizeof(reset_after)) && reset_after != 0))) {
		sm8750_sleep_max_s = 30;                   /* an unattended test always comes back */
	}
	sm8750_pm_probe();
	sm8750_llcc_live_init();   /* k27 0064 */
	const uint32_t level = sm8750_sleep_level();
	sm8750_pm_domains_setup((int)level);
	sm8750_wdt_call = thread_call_allocate_with_options(sm8750_wdt_tick, NULL, THREAD_CALL_PRIORITY_KERNEL_HIGH,
	    THREAD_CALL_OPTIONS_ONCE);
	sm8750_sleep_on = true;
	printf("sm8750-sleep: system sleep is suspend-to-idle: CPUs down to %s while suspended, wake mask %#x (1 power key, "
	    "2 cover open, 4 usb, 8 volume-down, 16 keyboard), poll %u ms%s\n", sm8750_idle_e[level].name,
	    sm8750_sleep_wake, sm8750_sleep_poll_ms,
	    sm8750_sleep_test_s ? ", test sleeps (sm8750-sleep-test)" : "");
	if (sm8750_llcc_live && sm8750_sleep_state >= 3 && level < 3) {
		printf("sm8750-sleep: ss3 while suspended once the LLCC island reads reserved at a suspend's entry (sm8750-llcc-island-live=1)\n");
	}
	if (sm8750_sleep_cancel_test != 0) {
		printf("sm8750-sleep: sm8750-sleep-cancel-test=%u: suspend %u is cancelled at its PreSleep by the kernel's test caller\n",
		    sm8750_sleep_cancel_test, sm8750_sleep_cancel_test);
	}
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, sm8750_sleep_init);
/* ==== k27 0062 end ==== */

#else /* !defined(XNU_VM_GUEST) */

void
sm8750_stuck_dump(const char *who __unused, uint32_t mask __unused, bool poke __unused)
{
}

size_t
sm8750_cpuidle_format(char *buf, size_t len)
{
	return (size_t)snprintf(buf, len, "not built\n");
}

int
sm8750_cpuidle_level(void)
{
	return 0;
}

int
sm8750_cpuidle_set_level(int level __unused)
{
	return EINVAL;
}

int
sm8750_cpuidle_latency_hold(uint32_t max_exit_us __unused)
{
	return -1;
}

void
sm8750_cpuidle_latency_release(int handle __unused)
{
}

/* ==== k27 0062 stubs begin ==== */
size_t
sm8750_sleep_format(char *buf, size_t len)
{
	return (size_t)snprintf(buf, len, "not built\n");
}

void
sm8750_sleep_alarm(uint32_t utc __unused)
{
}

bool
sm8750_sleep_enabled(void)
{
	return false;
}

int
sm8750_s2idle_enter(void (*quiesce)(void) __unused, void (*active)(void) __unused)
{
	return SM8750_WAKE_ABORTED;
}

const char *
sm8750_s2idle_reason_name(int reason __unused)
{
	return "none";
}

int
sm8750_s2idle_last_reason(void)
{
	return SM8750_WAKE_NONE;
}

bool
sm8750_s2idle_take_wake_utc(unsigned long *secs __unused, unsigned int *usecs __unused)
{
	return false;
}

void
sm8750_sleep_system_up(void (*request_sleep)(void) __unused)
{
}
/* ==== k27 0062 stubs end ==== */

/* ==== k27 0064 stubs ==== */
int
sm8750_s2idle_cancel(const char *who __unused, const char *why __unused)
{
	return 1;   /* SM8750_CANCEL_OFF */
}

void
sm8750_s2idle_cancel_window(bool fresh __unused, bool lid_sleep __unused)
{
}

void
sm8750_s2idle_lid_opened(void)
{
}

bool
sm8750_s2idle_cancel_test_due(void)
{
	return false;
}

uint32_t sm8750_rpmh_drv2_owner = 0;

kern_return_t
sm8750_rpmh_write_batch(uint32_t state __unused, const struct sm8750_rpmh_cmd *cmds __unused,
    uint32_t count __unused)
{
	return KERN_FAILURE;
}

kern_return_t
sm8750_rpmh_write(uint32_t state __unused, uint32_t addr __unused, uint32_t data __unused)
{
	return KERN_FAILURE;
}

void
sm8750_rpmh_adsp_handover(void)
{
}

uint32_t
sm8750_soccp_dstate(void)
{
	return UINT32_MAX;
}

kern_return_t
sm8750_rpmh_proxy_arc(uint32_t addr __unused, uint32_t level __unused)
{
	return KERN_FAILURE;
}

#endif /* defined(XNU_VM_GUEST) */
