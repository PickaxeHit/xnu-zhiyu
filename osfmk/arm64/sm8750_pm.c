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
 * (sm8750_llcc_island_ok). A state PSCI rejects as invalid 16 times in a row is disabled for that CPU.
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
#include <machine/atomic.h>
#include <sys/errno.h>
#include <arm64/sm8750_pm.h>
#include <arm64/sm8750_pm_policy.h>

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
#define PSCI_E_INVALID          (-2)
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
	uint32_t consecutive[SM8750_IDLE_LEVELS];
	uint32_t quick[SM8750_IDLE_LEVELS];      /* returns in a row too quick to have suspended */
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
} __attribute__((aligned(128)));

static struct sm8750_idle_cpu sm8750_idle[MAX_CPUS];

bool sm8750_cpuidle_on;                     /* the idle loop calls sm8750_cpuidle_enter() */
static int sm8750_cpuidle_max;              /* sm8750-cpuidle=N: the deepest level allowed */
static _Atomic int sm8750_cpuidle_cur;      /* the level in force (machdep.sm8750_cpuidle_level) */
static bool sm8750_cpuidle_pd;              /* sm8750-cpuidle-pd=1 */
static uint32_t sm8750_cpuidle_period = 60; /* sm8750-cpuidle-period=S */
static uint64_t sm8750_resume_pa;           /* the entry point for a power-down: the reset vector */
static uint64_t sm8750_quick_ticks = 192;   /* 10 us of the 19.2 MHz counter (set from CNTFRQ at boot) */
static thread_call_t sm8750_cpuidle_call;

/* The domains: the CPUs in a PSCI state (or about to enter one), their next deadlines, and the CPUs of each cluster. */
static _Atomic uint32_t sm8750_idle_mask;
static uint64_t sm8750_idle_until[MAX_CPUS];
static uint32_t sm8750_all_mask;
static bool sm8750_osi;                     /* OS-initiated mode in force */
static int sm8750_osi_result = 1;           /* PSCI_SET_SUSPEND_MODE's answer (1: not asked) */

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

static bool
sm8750_llcc_island_ok(void)
{
	if (sm8750_llcc_island < 0) {
		volatile uint32_t *trp = (volatile uint32_t *)ml_io_map(SM8750_LLCC_BROADCAST + SM8750_LLCC_TRP_ATTR, 0x1000);
		if (trp == NULL) {
			sm8750_llcc_island = 0;
			printf("sm8750-pm: the LLCC broadcast window does not map: the island slice is not known to be reserved\n");
		} else {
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
	volatile uint32_t *rsc = (volatile uint32_t *)ml_io_map(SM8750_APPS_RSC_DRV2, 0x1000);
	sm8750_rpmh_stats = (volatile uint32_t *)ml_io_map(SM8750_RPMH_STATS, 0x1000);
	char line[160];
	sm8750_rpmh_line(line, sizeof(line));
	printf("sm8750-pm: APPS RSC DRV2 id %#x, solver config %#x (hardware solver %s); RPMh sleep: %s\n", rsc ? rsc[0] : 0,
	    rsc ? rsc[1] : 0, rsc && (rsc[1] & (1u << 24)) ? "on" : "off", line);
}

/* ---- the choice ---- */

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
	return sm8750_pm_pick_domain(&p, param);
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
		uint64_t called = sm8750_counter();
		int64_t r = (int64_t)sm8750_pm_call(PSCI_CPU_SUSPEND64, param, sm8750_resume_pa, (uint64_t)cpu);
		if (r == PSCI_E_DENIED && level >= 2) {
			/* OSI: a CPU of the domain was not suspended after all; this CPU's own state instead */
			pc->denied[level]++;
			level = 1;
			called = sm8750_counter();
			r = (int64_t)sm8750_pm_call(PSCI_CPU_SUSPEND64, pc->table[1].param, sm8750_resume_pa, (uint64_t)cpu);
		}
		pc->pd_pending = 0;
		os_atomic_andnot(&sm8750_idle_mask, 1u << cpu, release);
		if (r != 0) {
			pc->rejected[level]++;
			pc->last_error = r;
			if (r == PSCI_E_INVALID && ++pc->consecutive[level] >= 16) {
				pc->disabled[level] = 1;
			}
			__builtin_arm_dsb(DSB_SY);
			__builtin_arm_wfi();
			level = 0;
		} else if (sm8750_counter() - called < sm8750_quick_ticks && __builtin_arm_rsr64("ISR_EL1") == 0) {
			/* Back at once with nothing pending: a CPU_SUSPEND that did not suspend would turn the idle loop into a spin
			 * of SMCs, so 64 of these in a row turn the level off for this CPU (WFI blocks until an interrupt). */
			pc->consecutive[level] = 0;
			if (++pc->quick[level] >= 64) {
				pc->disabled[level] = 1;
				pc->last_error = 1;   /* "quick": shown in the summary as last error 1 */
			}
		} else {
			pc->consecutive[level] = 0;
			pc->quick[level] = 0;
		}
	} else {
		__builtin_arm_dsb(DSB_SY);
		__builtin_arm_wfi();
	}
	pc->entries[level]++;
	pc->ticks[level] += sm8750_counter() - t0;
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
	pc->reset_resumes++;
	pc->entries[pc->pd_level]++;
	pc->ticks[pc->pd_level] += sm8750_counter() - pc->pd_t0;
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
	printf("sm8750-cpuidle: RPMh sleep %s\n", line);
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

/* The domain bookkeeping and, for domain states, OS-initiated mode: from the boot CPU, before any other CPU runs (EARLY_BOOT). */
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
	sm8750_quick_ticks = __builtin_arm_rsr64("CNTFRQ_EL0") / 100000;
	uint32_t pc_mode = 0;
	PE_parse_boot_argn("sm8750-cpuidle-pc", &pc_mode, sizeof(pc_mode));
	if (deepest < 2 || sm8750_osi || sm8750_osi_result != 1 || pc_mode == 1) {
		return;
	}
	if (!sm8750_pm_osi_supported(sm8750_psci_suspend_features) || sm8750_psci_set_mode < 0) {
		printf("sm8750-pm: no OS-initiated mode (FEATURES %lld, SET_SUSPEND_MODE %lld): domain states as platform-coordinated votes\n",
		    sm8750_psci_suspend_features, sm8750_psci_set_mode);
		return;
	}
	sm8750_osi_result = (int)(int64_t)sm8750_pm_call(PSCI_SET_SUSPEND_MODE, 1, 0, 0);
	sm8750_osi = sm8750_osi_result == 0;
	printf("sm8750-pm: PSCI_SET_SUSPEND_MODE(OS-initiated) = %d: %s\n", sm8750_osi_result, sm8750_osi ?
	    "the last CPU of a cluster or of the system asks for its domain's state" :
	    "refused, domain states as platform-coordinated votes");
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
		level = 2;
		printf("sm8750-cpuidle: level 3 refused (the LLCC island slice is not reserved): level 2\n");
	}
	PE_parse_boot_argn("sm8750-cpuidle-pd", &pd, sizeof(pd));
	PE_parse_boot_argn("sm8750-cpuidle-period", &sm8750_cpuidle_period, sizeof(sm8750_cpuidle_period));
	sm8750_cpuidle_pd = pd == 1;
	sm8750_pm_domains_setup((int)level);
	sm8750_cpuidle_max = (int)level;
	os_atomic_store(&sm8750_cpuidle_cur, (int)level, relaxed);
	printf("sm8750-cpuidle: level %u (%s%s%s, %s), the deepest state that fits before the next timer, else WFI%s; summary every %u s\n",
	    level, "ret", level >= 2 ? ", cl5" : "", level >= 3 ? ", ss3" : "", sm8750_osi ? "OS-initiated" : "platform-coordinated",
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

#else /* !defined(XNU_VM_GUEST) */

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

#endif /* defined(XNU_VM_GUEST) */
