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
 *      keyboard's status line (TLMM gpio95, latched by its owner), a USB-C attach change (the charger PMIC's Type-C block),
 *      sm8750-sleep-max seconds, or a peripheral interrupt;
 *   4. on wake: the power key's release, mach_absolute_time() moved back by the time asleep (it does not count sleep, as on a
 *      Mac; the calendar is advanced by clock_wakeup_calendar through sm8750_s2idle_take_wake_utc), the others released and
 *      their timers resynced, and IOPMrootDomain's normal wake (drivers up, a full wake for a user wake source).
 * The Gunyah watchdog (32 s bite) is armed from entry, pinged by the loop every 5 s, and kept for 240 s after wake: a hang
 * anywhere in that path resets the tablet instead of leaving it dark (sm8750-sleep-wdt=0 turns this off).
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

#define GH_WDT_CONTROL          0x86000005ULL
#define GH_WDT_PING             0x86000007ULL
#define GH_WDT_SET_TIME         0x86000008ULL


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
static uint32_t sm8750_sleep_poll_ms = 100;        /* sm8750-sleep-poll */
static uint32_t sm8750_sleep_wake = SM8750_SRC_POWER; /* sm8750-sleep-wake */
static uint32_t sm8750_sleep_max_s;                /* sm8750-sleep-max: wake after S s (0 never) */
static uint32_t sm8750_sleep_wdt = 1;              /* sm8750-sleep-wdt */
static uint32_t sm8750_sleep_test_s, sm8750_sleep_test_count = 1;
static bool sm8750_sleep_reset_after;              /* erhai-reset-after (k27 0056) owns the watchdog */

static volatile uint32_t *sm8750_spmi_core, *sm8750_spmi_cnfg, *sm8750_spmi_obsv;
static uint32_t sm8750_spmi_count;
static int sm8750_pon_apid = -1, sm8750_typec_apid = -1;
static volatile uint32_t *erhai_hall, *sm8750_kbd_status;   /* TLMM pin pages: +0 CTL, +4 IO, +8 INTR_CFG, +0xc INTR_STATUS */
static bool sm8750_sleep_hw_ready;

static thread_t sm8750_park_thread[MAX_CPUS];
static uint32_t sm8750_park_want;                  /* the CPUs that park for this suspend */
static _Atomic uint32_t sm8750_parked;             /* the CPUs parked now */
static _Atomic uint32_t sm8750_frozen_ack;         /* the parked CPUs that take no more interrupts */
static _Atomic uint32_t sm8750_park_gen;
static volatile uint32_t sm8750_park_release;
static volatile uint32_t sm8750_park_frozen;
static int sm8750_park_level;
static uint64_t sm8750_park_windows[MAX_CPUS], sm8750_park_swallowed[MAX_CPUS];

static uint32_t sm8750_sleep_count, sm8750_sleep_aborts, sm8750_sleep_last_irq = 1023;
static int sm8750_sleep_last_reason;
static uint64_t sm8750_sleep_last_ms, sm8750_sleep_total_ms, sm8750_sleep_last_polls, sm8750_sleep_last_spurious,
    sm8750_sleep_last_ipis;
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
	"none", "aborted", "power-key", "lid", "usb", "volume-down", "timer", "irq", "keyboard",
};

const char *
sm8750_s2idle_reason_name(int reason)
{
	if (reason < 0 || reason >= (int)(sizeof(sm8750_wake_names) / sizeof(sm8750_wake_names[0]))) {
		return "unknown";
	}
	return sm8750_wake_names[reason];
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
			if (sm8750_sleep_wake & SM8750_SRC_USB) {
				sm8750_typec_apid = sm8750_typec_find();
			}
		} else {
			printf("sm8750-sleep: SPMI arbiter version %#x, %u APIDs: not v7, no power key wake\n", version, count);
		}
	}
	erhai_hall = (volatile uint32_t *)ml_io_map(SM8750_TLMM + SM8750_GPIO_HALL * 0x1000ULL, 0x1000);
	sm8750_kbd_status = (volatile uint32_t *)ml_io_map(SM8750_TLMM + SM8750_GPIO_KBD_STATUS * 0x1000ULL, 0x1000);
	printf("sm8750-sleep: wake sources: power key and volume-down PON APID %d, cover gpio80 IO %#x, keyboard gpio95 INTR_CFG %#x, "
	    "Type-C APID %d\n", sm8750_pon_apid, erhai_hall ? erhai_hall[1] : 0, sm8750_kbd_status ? sm8750_kbd_status[2] : 0,
	    sm8750_typec_apid);
}

/* What the sources read before the suspend (thread context, interrupts on): an edge from there wakes. */
static void
sm8750_wake_baseline(struct sm8750_pm_wake *b)
{
	uint8_t pon = 0, misc = 0;
	bool pon_ok = sm8750_pon_apid >= 0 && sm8750_spmi_read(sm8750_pon_apid, SM8750_PON_RT_STS, &pon, 1) == 0;
	bool usb_ok = sm8750_typec_apid >= 0 && sm8750_spmi_read(sm8750_typec_apid, 0x0b, &misc, 1) == 0;
	sm8750_pm_wake_arm(b, sm8750_sleep_wake, pon_ok, pon, erhai_hall != NULL, erhai_hall ? erhai_hall[1] : 0,
	    sm8750_kbd_status != NULL, sm8750_kbd_status ? sm8750_kbd_status[2] : 0, sm8750_kbd_status ? sm8750_kbd_status[3] : 0,
	    usb_ok, misc);
}

/* One look at the armed sources, interrupts masked (only those are read): a SM8750_WAKE_* reason, or 0. */
static int
sm8750_wake_poll(struct sm8750_pm_wake *b)
{
	uint8_t pon = 0, misc = 0;
	bool pon_ok = (b->src & (SM8750_SRC_POWER | SM8750_SRC_VOLUME_DOWN)) &&
	    sm8750_spmi_read(sm8750_pon_apid, SM8750_PON_RT_STS, &pon, 1) == 0;
	bool usb_ok = (b->src & SM8750_SRC_USB) && sm8750_spmi_read(sm8750_typec_apid, 0x0b, &misc, 1) == 0;
	return sm8750_pm_wake_check(b, pon_ok, pon, (b->src & SM8750_SRC_LID) ? erhai_hall[1] : 0,
	    (b->src & SM8750_SRC_KEYBOARD) ? sm8750_kbd_status[3] : 0, usb_ok, misc);
}

/* ---- the Gunyah watchdog across the suspend (SMCCC vendor-hypervisor calls, as k27 0056) ---- */

static void
sm8750_wdt_arm(void)
{
	if (sm8750_wdt_on) {
		return;
	}
	if (sm8750_sleep_reset_after) {
		sm8750_wdt_on = true;   /* k27 0056 armed it at boot and pings it from a thread call, which does not run while frozen */
		return;
	}
	if (!sm8750_sleep_wdt) {
		return;
	}
	if ((int64_t)sm8750_pm_call(GH_WDT_SET_TIME, 30000, 32000, 0) == 0 && (int64_t)sm8750_pm_call(GH_WDT_CONTROL, 3, 0, 0) == 0) {
		sm8750_wdt_on = true;
	}
}

static inline void
sm8750_wdt_ping(void)
{
	if (sm8750_wdt_on) {
		(void)sm8750_pm_call(GH_WDT_PING, 0, 0, 0);
	}
}

/* After a wake: pinged every 10 s for 240 s, then off again unless erhai-reset-after keeps it (and pings it itself). */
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
	if (sm8750_wdt_on && !sm8750_sleep_reset_after) {
		(void)sm8750_pm_call(GH_WDT_CONTROL, 2, 0, 0);
		sm8750_wdt_on = false;
		printf("sm8750-sleep: the wake went through: the Gunyah watchdog is off again\n");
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

/* ---- the boot CPU's loop ---- */

static uint32_t
sm8750_sleep_level(void)
{
	uint32_t level = sm8750_sleep_state < SM8750_IDLE_LEVELS ? sm8750_sleep_state : SM8750_IDLE_LEVELS - 1;
	if (level == 3 && !sm8750_llcc_island_ok()) {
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
	if (id >= 1020 || (id != SM8750_INTID_VTIMER && !sm8750_intid_ipi(id))) {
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
	__builtin_arm_wsr64(ICC_EOIR1_EL1, id);
	__builtin_arm_isb(ISB_SY);
	if (sm8750_intid_ipi(id)) {
		*ipi = true;
	}
	/* (an SPI that overtook the timer between the two reads is acknowledged here: a level line asserts again) */
	return id;
}

static int
sm8750_s2idle_loop(struct sm8750_pm_wake *b, cpu_data_t *cdp, struct sm8750_idle_cpu *pc, int level, uint64_t start, bool *ipi)
{
	const uint64_t frq = __builtin_arm_rsr64("CNTFRQ_EL0");
	const uint64_t poll = frq / 1000 * sm8750_sleep_poll_ms;
	const uint64_t limit = (uint64_t)sm8750_sleep_max_s * frq;
	uint64_t poll_abs = 0;
	nanoseconds_to_absolutetime((uint64_t)sm8750_sleep_poll_ms * NSEC_PER_MSEC, &poll_abs);
	uint64_t pinged = start;
	sm8750_sleep_last_polls = sm8750_sleep_last_spurious = sm8750_sleep_last_ipis = 0;
	for (;;) {
		int r = sm8750_wake_poll(b);
		if (r != 0) {
			return r;
		}
		uint64_t now = sm8750_counter();
		if (limit != 0 && now - start >= limit) {
			return SM8750_WAKE_TIMER;
		}
		if (now - pinged >= 5 * frq) {
			sm8750_wdt_ping();
			pinged = now;
		}
		sm8750_timer_in(poll);
		uint32_t param = 0;
		uint64_t abs = mach_absolute_time();
		int l = sm8750_idle_pick(pc, cdp->cpu_number, level, abs, abs + poll_abs, &param);
		(void)sm8750_idle_do(cdp, pc, l, param, sm8750_counter(), false);
		uint32_t id = sm8750_take_pending(ipi);
		if (id == SM8750_INTID_VTIMER) {
			sm8750_sleep_last_polls++;
		} else if (id >= 1020) {
			sm8750_sleep_last_spurious++;
		} else if (sm8750_intid_ipi(id)) {
			sm8750_sleep_last_ipis++;
		} else {
			sm8750_sleep_last_irq = id;
			return SM8750_WAKE_IRQ;
		}
	}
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

static void
sm8750_rpmh_log(const char *when, uint32_t n)
{
	char line[200];
	sm8750_rpmh_line(line, sizeof(line));
	printf("sm8750-sleep: suspend %u %s: RPMh sleep %s\n", n, when, line);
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
	const int level = (int)sm8750_sleep_level();
	struct sm8750_pm_wake base;
	sm8750_wake_baseline(&base);
	printf("sm8750-sleep: suspend %u: CPUs down to %s, wake on%s%s%s%s%s%s, poll %u ms, watchdog %s\n", n,
	    sm8750_idle_e[level].name, base.src & SM8750_SRC_POWER ? " power-key" : "", base.src & SM8750_SRC_LID ? " cover-open" : "",
	    base.src & SM8750_SRC_KEYBOARD ? " keyboard" : "", base.src & SM8750_SRC_USB ? " usb" : "",
	    base.src & SM8750_SRC_VOLUME_DOWN ? " volume-down" : "", sm8750_sleep_max_s ? " timer" : "", sm8750_sleep_poll_ms,
	    sm8750_sleep_wdt ? "armed (32 s bite)" : "off");
	if (sm8750_sleep_max_s) {
		printf("sm8750-sleep: automatic wake after %u s (sm8750-sleep-max)\n", sm8750_sleep_max_s);
	}
	sm8750_rpmh_log("entry", n);
	sm8750_wdt_arm();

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
		sm8750_sleep_aborts++;
		sm8750_sleep_last_reason = SM8750_WAKE_ABORTED;
		sm8750_sleep_reasons[SM8750_WAKE_ABORTED]++;
		printf("sm8750-sleep: suspend %u aborted: CPUs %#x %s\n", n, missing, abort_why);
		thread_bind(prev);
		thread_block(THREAD_CONTINUE_NULL);
		sm8750_wdt_window();
		return SM8750_WAKE_ABORTED;
	}
	if (quiesce != NULL) {
		quiesce();
	}
	cpu_data_t *cdp = getCpuDatap();
	struct sm8750_idle_cpu *pc = &sm8750_idle[boot];
	if (!pc->ready) {
		sm8750_idle_cpu_setup(cdp, pc);
	}
	const uint64_t ctl = __builtin_arm_rsr64("CNTV_CTL_EL0");
	const uint64_t abs0 = mach_absolute_time();
	const uint64_t cnt0 = sm8750_counter();

	/* 3. the loop */
	bool ipi = false;
	int reason = sm8750_s2idle_loop(&base, cdp, pc, level, cnt0, &ipi);
	const uint64_t cnt1 = sm8750_counter();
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
		printf("sm8750-sleep: suspend %u: woke after %llu.%03llu s by interrupt %u; %llu polls, %llu IPIs, %llu spurious\n", n,
		    ms / 1000, ms % 1000, sm8750_sleep_last_irq, sm8750_sleep_last_polls, sm8750_sleep_last_ipis, sm8750_sleep_last_spurious);
	} else {
		printf("sm8750-sleep: suspend %u: woke after %llu.%03llu s by %s; %llu polls, %llu IPIs, %llu spurious\n", n, ms / 1000,
		    ms % 1000, sm8750_s2idle_reason_name(reason), sm8750_sleep_last_polls, sm8750_sleep_last_ipis, sm8750_sleep_last_spurious);
	}
	sm8750_rpmh_log("wake", n);
	if (stuck != 0) {
		panic("sm8750-sleep: CPUs %#x did not come back from the park after suspend %u", stuck, n);
	}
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
	if (n < len) {
		n += (size_t)snprintf(buf + n, len - n, "; LLCC island %s; rpmh ", sm8750_llcc_island < 0 ? "not read" :
		    sm8750_llcc_island ? "reserved" : "not reserved");
	}
	if (n < len) {
		n += sm8750_rpmh_line(buf + n, len - n);
	}
	if (n < len) {
		n += (size_t)snprintf(buf + n, len - n, "\n");
	}
	return n < len ? n : len - 1;
}

static void
sm8750_sleep_init(void)
{
	uint32_t on = 0, reset_after = 0;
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
	PE_parse_boot_argn("sm8750-sleep-test-count", &sm8750_sleep_test_count, sizeof(sm8750_sleep_test_count));
	sm8750_sleep_reset_after = PE_parse_boot_argn("erhai-reset-after", &reset_after, sizeof(reset_after)) && reset_after != 0;
	if (sm8750_sleep_poll_ms < 20) {
		sm8750_sleep_poll_ms = 20;
	} else if (sm8750_sleep_poll_ms > 1000) {
		sm8750_sleep_poll_ms = 1000;
	}
	if (sm8750_sleep_test_s != 0 && sm8750_sleep_max_s == 0) {
		sm8750_sleep_max_s = 30;                   /* an unattended test always comes back */
	}
	sm8750_pm_probe();
	const uint32_t level = sm8750_sleep_level();
	sm8750_pm_domains_setup((int)level);
	sm8750_wdt_call = thread_call_allocate_with_options(sm8750_wdt_tick, NULL, THREAD_CALL_PRIORITY_KERNEL_HIGH,
	    THREAD_CALL_OPTIONS_ONCE);
	sm8750_sleep_on = true;
	printf("sm8750-sleep: system sleep is suspend-to-idle: CPUs down to %s while suspended (%s), wake mask %#x (1 power key, "
	    "2 cover open, 4 usb, 8 volume-down, 16 keyboard), poll %u ms%s\n", sm8750_idle_e[level].name,
	    sm8750_osi ? "OS-initiated" : "platform-coordinated", sm8750_sleep_wake, sm8750_sleep_poll_ms,
	    sm8750_sleep_test_s ? ", test sleeps (sm8750-sleep-test)" : "");
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, sm8750_sleep_init);
/* ==== k27 0062 end ==== */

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

/* ==== k27 0062 stubs begin ==== */
size_t
sm8750_sleep_format(char *buf, size_t len)
{
	return (size_t)snprintf(buf, len, "not built\n");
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

#endif /* defined(XNU_VM_GUEST) */
