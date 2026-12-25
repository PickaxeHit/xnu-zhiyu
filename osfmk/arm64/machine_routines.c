/*
 * Copyright (c) 2007-2017 Apple Inc. All rights reserved.
 *
 * @APPLE_OSREFERENCE_LICENSE_HEADER_START@
 *
 * This file contains Original Code and/or Modifications of Original Code
 * as defined in and that are subject to the Apple Public Source License
 * Version 2.0 (the 'License'). You may not use this file except in
 * compliance with the License. The rights granted to you under the License
 * may not be used to create, or enable the creation or redistribution of,
 * unlawful or unlicensed copies of an Apple operating system, or to
 * circumvent, violate, or enable the circumvention or violation of, any
 * terms of an Apple operating system software license agreement.
 *
 * Please obtain a copy of the License at
 * http://www.opensource.apple.com/apsl/ and read it before using this file.
 *
 * The Original Code and all software distributed under the License are
 * distributed on an 'AS IS' basis, WITHOUT WARRANTY OF ANY KIND, EITHER
 * EXPRESS OR IMPLIED, AND APPLE HEREBY DISCLAIMS ALL SUCH WARRANTIES,
 * INCLUDING WITHOUT LIMITATION, ANY WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE, QUIET ENJOYMENT OR NON-INFRINGEMENT.
 * Please see the License for the specific language governing rights and
 * limitations under the License.
 *
 * @APPLE_OSREFERENCE_LICENSE_HEADER_END@
 */

#include <arm64/machine_machdep.h>
#include <arm64/proc_reg.h>
#include <arm/machine_cpu.h>
#include <arm/cpu_internal.h>
#include <arm/cpuid.h>
#include <arm/cpu_data.h>
#include <arm/cpu_data_internal.h>
#include <arm/caches_internal.h>
#include <arm/misc_protos.h>
#include <arm/machdep_call.h>
#include <arm/machine_routines.h>
#include <arm/rtclock.h>
#include <arm/cpuid_internal.h>
#include <arm/cpu_capabilities.h>
#include <console/serial_protos.h>
#include <kern/machine.h>
#include <kern/misc_protos.h>
#include <prng/random.h>
#include <kern/startup.h>
#include <kern/thread.h>
#include <kern/timer_queue.h>
#include <mach/machine.h>
#include <machine/atomic.h>
#include <machine/config.h>
#include <machine/machine_cpc.h>
#include <vm/pmap.h>
#include <vm/vm_page.h>
#include <vm/vm_page_internal.h>
#include <vm/vm_pageout_xnu.h>
#include <vm/vm_shared_region_xnu.h>
#include <vm/vm_map_xnu.h>
#include <vm/vm_kern_xnu.h>
#include <sys/codesign.h>
#include <sys/kdebug.h>
#include <kern/coalition.h>
#include <pexpert/device_tree.h>
#include <pexpert/arm64/board_config.h>
#include <kern/smr.h>

#include <IOKit/IOPlatformExpert.h>
#if HIBERNATION
#include <IOKit/IOHibernatePrivate.h>
#endif /* HIBERNATION */

#if defined(KERNEL_INTEGRITY_KTRR) || defined(KERNEL_INTEGRITY_CTRR) || defined(KERNEL_INTEGRITY_PV_CTRR)
#include <arm64/amcc_rorgn.h>
#endif


#if CONFIG_SPTM
#include <arm64/sptm/sptm.h>
#endif /* CONFIG_SPTM */

#include <libkern/OSAtomic.h>
#include <libkern/section_keywords.h>

/**
 * On supported hardware, debuggable builds make the HID bits read-only
 * without locking them.  This lets people manually modify HID bits while
 * debugging, since they can use a debugging tool to first reset the HID
 * bits back to read/write.  However it will still catch xnu changes that
 * accidentally write to HID bits after they've been made read-only.
 */
SECURITY_READ_ONLY_LATE(bool) skip_spr_lockdown_glb = 0;

/*
 * On some SoCs, PIO lockdown is applied in assembly in early boot by
 * secondary CPUs.
 * Since the cluster_pio_ro_ctl value is dynamic, it is stored here by the
 * primary CPU so that it doesn't have to be computed each time by the
 * startup code.
 */
SECURITY_READ_ONLY_LATE(uint64_t) cluster_pio_ro_ctl_mask_glb = 0;

#if CONFIG_CPU_COUNTERS
#include <kern/kpc.h>
#endif /* CONFIG_CPU_COUNTERS */

#define MPIDR_CPU_ID(mpidr_el1_val)             (((mpidr_el1_val) & MPIDR_AFF0_MASK) >> MPIDR_AFF0_SHIFT)
#define MPIDR_CLUSTER_ID(mpidr_el1_val)         (((mpidr_el1_val) & MPIDR_AFF1_MASK) >> MPIDR_AFF1_SHIFT)

#if HAS_CLUSTER
static uint8_t cluster_initialized = 0;
#endif

MACHINE_TIMEOUT_DEV_WRITEABLE(LockTimeOut, "lock", 6e6 /* 0.25s */, MACHINE_TIMEOUT_UNIT_TIMEBASE, NULL);
machine_timeout_t LockTimeOutUsec; // computed in ml_init_lock_timeout

MACHINE_TIMEOUT_DEV_WRITEABLE(TLockTimeOut, "ticket-lock", 3e6 /* 0.125s */, MACHINE_TIMEOUT_UNIT_TIMEBASE, NULL);

TUNABLE_DEV_WRITEABLE(uint64_t, MutexSpin, "mutex-spin", 240 /* 10us */);

uint64_t low_MutexSpin;
int64_t high_MutexSpin;



static uint64_t ml_wfe_hint_max_interval;
#define MAX_WFE_HINT_INTERVAL_US (500ULL)

/* Must be less than cpu_idle_latency to ensure ml_delay_should_spin is true */
TUNABLE(uint32_t, yield_delay_us, "yield_delay_us", 0);

extern vm_offset_t   segLOWEST;
extern vm_offset_t   segLOWESTTEXT;
extern vm_offset_t   segLASTB;
extern unsigned long segSizeLAST;

/* ARM64 specific bounds; used to test for presence in the kernelcache. */
extern vm_offset_t   vm_kernelcache_base;
extern vm_offset_t   vm_kernelcache_top;

/* Location of the physmap / physical aperture */
extern uint64_t physmap_base;

#if defined(CONFIG_SPTM)
extern const arm_physrange_t *arm_vm_kernelcache_ranges;
extern int arm_vm_kernelcache_numranges;
#else /* defined(CONFIG_SPTM) */
extern vm_offset_t arm_vm_kernelcache_phys_start;
extern vm_offset_t arm_vm_kernelcache_phys_end;
#endif /* defined(CONFIG_SPTM) */

#if defined(HAS_IPI)
unsigned int gFastIPI = 1;
#define kDeferredIPITimerDefault (64 * NSEC_PER_USEC) /* in nanoseconds */
static TUNABLE_WRITEABLE(uint64_t, deferred_ipi_timer_ns, "fastipitimeout",
    kDeferredIPITimerDefault);
#endif /* defined(HAS_IPI) */

thread_t Idle_context(void);

SECURITY_READ_ONLY_LATE(bool) cpu_config_correct = true;
SECURITY_READ_ONLY_LATE(bool) cpu_config_modified = false;

SECURITY_READ_ONLY_LATE(static ml_topology_cpu_t) topology_cpu_array[MAX_CPUS];
SECURITY_READ_ONLY_LATE(static ml_topology_cluster_t) topology_cluster_array[MAX_CPU_CLUSTERS];
SECURITY_READ_ONLY_LATE(static ml_topology_info_t) topology_info = {
	.version = CPU_TOPOLOGY_VERSION,
	.cpus = topology_cpu_array,
	.clusters = topology_cluster_array,
};

_Atomic unsigned int cluster_type_num_active_cpus[MAX_CPU_TYPES];

/**
 * Represents the offset of each cluster within a hypothetical array of MAX_CPUS
 * entries of an arbitrary data type.  This is intended for use by specialized consumers
 * that must quickly access per-CPU data using only the physical CPU ID (MPIDR_EL1),
 * as follows:
 *	hypothetical_array[cluster_offsets[AFF1] + AFF0]
 * Most consumers should instead use general-purpose facilities such as PERCPU or
 * ml_get_cpu_number().
 */
SECURITY_READ_ONLY_LATE(int64_t) cluster_offsets[MAX_CPU_CLUSTER_PHY_ID + 1];

SECURITY_READ_ONLY_LATE(static uint32_t) arm64_eventi = UINT32_MAX;

extern uint32_t lockdown_done;

/**
 * Represents regions of virtual address space that should be reserved
 * (pre-mapped) in each user address space.
 */
static const struct vm_reserved_region vm_reserved_regions[] = {
	{
		.vmrr_name = "GPU Carveout",
		.vmrr_addr = MACH_VM_MIN_GPU_CARVEOUT_ADDRESS,
#if defined(BCM2837)
		/*
		 * The virtual board's user VA is 512 GiB (a 4K level-1 root), not 16K macOS's 128 TiB, and nothing maps into the
		 * carveout here (the GPU is Turnip's on virtio-gpu, with its own addresses): up to 256 GiB only, so that 256-448 GiB
		 * is the room large aligned reservations need (Chromium PartitionAlloc's 16 GiB pools, WebKit's 64 GiB Gigacage).
		 */
		.vmrr_size = (vm_map_size_t)(0x0000004000000000ULL - MACH_VM_MIN_GPU_CARVEOUT_ADDRESS)
#else
		.vmrr_size = (vm_map_size_t)(MACH_VM_MAX_GPU_CARVEOUT_ADDRESS - MACH_VM_MIN_GPU_CARVEOUT_ADDRESS)
#endif
	},
	/*
	 * Reserve the virtual memory space representing the commpage nesting region
	 * to prevent user processes from allocating memory within it. The actual
	 * page table entries for the commpage are inserted by vm_commpage_enter().
	 * This vm_map_enter() just prevents userspace from allocating/deallocating
	 * anything within the entire commpage nested region.
	 */
	{
		.vmrr_name = "commpage nesting",
		.vmrr_addr = _COMM_PAGE64_NESTING_START,
		.vmrr_size = _COMM_PAGE64_NESTING_SIZE
	}
};

uint32_t get_arm_cpu_version(void);

#if HAS_MTE
static uint64_t arm_mte_random_rgsr_el1_seed(void);
#endif

#if defined(HAS_IPI)
static inline void
ml_cpu_signal_type(unsigned int cpu_mpidr, uint32_t type)
{
#if HAS_CLUSTER
	uint64_t local_mpidr;
	/* NOTE: this logic expects that we are called in a non-preemptible
	 * context, or at least one in which the calling thread is bound
	 * to a single CPU.  Otherwise we may migrate between choosing which
	 * IPI mechanism to use and issuing the IPI. */
	MRS(local_mpidr, "MPIDR_EL1");
	if (MPIDR_CLUSTER_ID(local_mpidr) == MPIDR_CLUSTER_ID(cpu_mpidr)) {
		uint64_t x = type | MPIDR_CPU_ID(cpu_mpidr);
		MSR("S3_5_C15_C0_0", x);
	} else {
		#define IPI_RR_TARGET_CLUSTER_SHIFT 16
		uint64_t x = type | (MPIDR_CLUSTER_ID(cpu_mpidr) << IPI_RR_TARGET_CLUSTER_SHIFT) | MPIDR_CPU_ID(cpu_mpidr);
		MSR("S3_5_C15_C0_1", x);
	}
#else
	uint64_t x = type | MPIDR_CPU_ID(cpu_mpidr);
	MSR("S3_5_C15_C0_1", x);
#endif
	/* The recommended local/global IPI sequence is:
	 *   DSB <sys> (This ensures visibility of e.g. older stores to the
	 *     pending CPU signals bit vector in DRAM prior to IPI reception,
	 *     and is present in cpu_signal_internal())
	 *   MSR S3_5_C15_C0_1, Xt
	 *   ISB
	 */
	__builtin_arm_isb(ISB_SY);
}
#endif

#if !defined(HAS_IPI)
__dead2
#endif
void
ml_cpu_signal(unsigned int cpu_mpidr __unused)
{
#if defined(HAS_IPI)
	ml_cpu_signal_type(cpu_mpidr, ARM64_REG_IPI_RR_TYPE_IMMEDIATE);
#else
	panic("Platform does not support ACC Fast IPI");
#endif
}

#if !defined(HAS_IPI)
__dead2
#endif
void
ml_cpu_signal_deferred_adjust_timer(uint64_t nanosecs)
{
#if defined(HAS_IPI)
	/* adjust IPI_CR timer countdown value for deferred IPI
	 * accepts input in nanosecs, convert to absolutetime (REFCLK ticks),
	 * clamp maximum REFCLK ticks to 0xFFFF (16 bit field)
	 *
	 * global register, should only require a single write to update all
	 * CPU cores: from Skye ACC user spec section 5.7.3.3
	 *
	 * IPICR is a global register but there are two copies in ACC: one at pBLK and one at eBLK.
	 * IPICR write SPR token also traverses both pCPM and eCPM rings and updates both copies.
	 */
	uint64_t abstime;

	nanoseconds_to_absolutetime(nanosecs, &abstime);

	abstime = MIN(abstime, 0xFFFF);

	/* update deferred_ipi_timer_ns with the new clamped value */
	absolutetime_to_nanoseconds(abstime, &deferred_ipi_timer_ns);

	MSR("S3_5_C15_C3_1", abstime);
#else
	(void)nanosecs;
	panic("Platform does not support ACC Fast IPI");
#endif
}

uint64_t
ml_cpu_signal_deferred_get_timer()
{
#if defined(HAS_IPI)
	return deferred_ipi_timer_ns;
#else
	return 0;
#endif
}

#if !defined(HAS_IPI)
__dead2
#endif
void
ml_cpu_signal_deferred(unsigned int cpu_mpidr __unused)
{
#if defined(HAS_IPI)
	ml_cpu_signal_type(cpu_mpidr, ARM64_REG_IPI_RR_TYPE_DEFERRED);
#else
	panic("Platform does not support ACC Fast IPI deferral");
#endif
}

#if !defined(HAS_IPI)
__dead2
#endif
void
ml_cpu_signal_retract(unsigned int cpu_mpidr __unused)
{
#if defined(HAS_IPI)
	ml_cpu_signal_type(cpu_mpidr, ARM64_REG_IPI_RR_TYPE_RETRACT);
#else
	panic("Platform does not support ACC Fast IPI retraction");
#endif
}

extern uint32_t idle_proximate_io_wfe_unmasked;
extern uint32_t idle_wfe_poll;   /* osfmk/arm64/cpu.c: WFE polling in the idle loop (off on the virtual machine boards) */

#define CPUPM_IDLE_WFE 0x5310300
static bool
wfe_process_recommendation(void)
{
	bool ipending = false;
	if (__probable(idle_proximate_io_wfe_unmasked == 1) && idle_wfe_poll) {
		/* Check for an active perf. controller generated
		 * WFE recommendation for this cluster.
		 */
		cpu_data_t *cdp = getCpuDatap();
		uint32_t cid = cdp->cpu_cluster_id;
		uint64_t wfe_ttd = 0;
		uint64_t wfe_deadline = 0;

		if ((wfe_ttd = ml_cluster_wfe_timeout(cid)) != 0) {
			wfe_deadline = mach_absolute_time() + wfe_ttd;
		}

		if (wfe_deadline != 0) {
			/* Poll issuing event-bounded WFEs until an interrupt
			 * arrives or the WFE recommendation expires
			 */
#if DEVELOPMENT || DEBUG
			uint64_t wc = cdp->wfe_count;
			KDBG(CPUPM_IDLE_WFE | DBG_FUNC_START, ipending, wc, wfe_ttd, cdp->cpu_stat.irq_ex_cnt_wake);
#endif
			/* Issue WFE until the recommendation expires,
			 * with IRQs unmasked.
			 */
			ipending = wfe_to_deadline_or_interrupt(cid, wfe_deadline, cdp, true, true);
#if DEVELOPMENT || DEBUG
			KDBG(CPUPM_IDLE_WFE | DBG_FUNC_END, ipending, cdp->wfe_count - wc, wfe_deadline, cdp->cpu_stat.irq_ex_cnt_wake);
#endif
		}
	}
	return ipending;
}

void
machine_idle(void)
{
	/* Interrupts are expected to be masked on entry or re-entry via
	 * Idle_load_context()
	 */
	assert((__builtin_arm_rsr("DAIF") & DAIF_STANDARD_DISABLE) == DAIF_STANDARD_DISABLE);
	/* Check for, and act on, a WFE recommendation.
	 * Bypasses context spill/fill for a minor perf. increment.
	 * May unmask and restore IRQ+FIQ mask.
	 */
	if (wfe_process_recommendation() == false) {
		/* If WFE recommendation absent, or WFE deadline
		 * arrived with no interrupt pending/processed,
		 * fall back to WFI.
		 */
		Idle_context();
	}
	__builtin_arm_wsr("DAIFClr", DAIFSC_STANDARD_DISABLE);
}

void
OSSynchronizeIO(void)
{
	__builtin_arm_dsb(DSB_SY);
}

uint64_t
get_aux_control(void)
{
	uint64_t        value;

	MRS(value, "ACTLR_EL1");
	return value;
}

uint64_t
get_mmu_control(void)
{
	uint64_t        value;

	MRS(value, "SCTLR_EL1");
	return value;
}

uint64_t
get_tcr(void)
{
	uint64_t        value;

	MRS(value, "TCR_EL1");
	return value;
}

__mockable boolean_t
ml_get_interrupts_enabled(void)
{
	uint64_t        value;

	MRS(value, "DAIF");
	if ((value & DAIF_STANDARD_DISABLE) == DAIF_STANDARD_DISABLE) {
		return FALSE;
	}
	return TRUE;
}

pmap_paddr_t
get_mmu_ttb(void)
{
	pmap_paddr_t    value;

	MRS(value, "TTBR0_EL1");
	return value;
}

MARK_AS_FIXUP_TEXT uint32_t
get_arm_cpu_version(void)
{
	uint32_t value = machine_read_midr();

	/* Compose the register values into 8 bits; variant[7:4], revision[3:0]. */
	return ((value & MIDR_EL1_REV_MASK) >> MIDR_EL1_REV_SHIFT) | ((value & MIDR_EL1_VAR_MASK) >> (MIDR_EL1_VAR_SHIFT - 4));
}

bool
ml_feature_supported(uint64_t feature_bit)
{
	uint64_t aidr_el1_value = 0;

	MRS(aidr_el1_value, "AIDR_EL1");

#ifdef APPLEAVALANCHE
#endif // APPLEAVALANCHE

	return aidr_el1_value & feature_bit;
}

/*
 * user_cont_hwclock_allowed()
 *
 * Indicates whether we allow EL0 to read the virtual timebase (CNTVCT_EL0)
 * as a continuous time source (e.g. from mach_continuous_time)
 */
boolean_t
user_cont_hwclock_allowed(void)
{
#if HAS_CONTINUOUS_HWCLOCK
	return TRUE;
#else
	return FALSE;
#endif
}

/*
 * user_timebase_type()
 *
 * Indicates type of EL0 virtual timebase read (CNTVCT_EL0).
 *
 * USER_TIMEBASE_NONE: EL0 has no access to timebase register
 * USER_TIMEBASE_SPEC: EL0 has access to speculative timebase reads (CNTVCT_EL0)
 * USER_TIMEBASE_NOSPEC: EL0 has access to non speculative timebase reads (CNTVCTSS_EL0)
 *
 */

extern uint32_t ml_timebase_scale_num, ml_timebase_scale_den;   /* the timebase's scale (below, droidvm-timebase-hz) */

uint8_t
user_timebase_type(void)
{
	/* A scaled timebase is not the counter EL0 would read: userspace takes it through the mach_absolute_time trap. */
	if (ml_timebase_scale_num != ml_timebase_scale_den) {
		return USER_TIMEBASE_NONE;
	}
#if HAS_ACNTVCT
	return USER_TIMEBASE_NOSPEC_APPLE;
#elif HAS_APPLE_GENERIC_TIMER
	// Conveniently, S3_4_C15_C10_6 and ACNTVCT_EL0 have identical encodings
	return USER_TIMEBASE_NOSPEC_APPLE;
#elif __ARM_ARCH_8_6__
	return USER_TIMEBASE_NOSPEC;
#else
	return USER_TIMEBASE_SPEC;
#endif
}

void
machine_startup(__unused boot_args * args)
{
#if defined(HAS_IPI) && (DEVELOPMENT || DEBUG)
	if (!PE_parse_boot_argn("fastipi", &gFastIPI, sizeof(gFastIPI))) {
		gFastIPI = 1;
	}
#endif /* defined(HAS_IPI) && (DEVELOPMENT || DEBUG)*/


	machine_conf();


	/*
	 * Kick off the kernel bootstrap.
	 */
	kernel_bootstrap();
	/* NOTREACHED */
}

typedef void (*invalidate_fn_t)(void);

static SECURITY_READ_ONLY_LATE(invalidate_fn_t) invalidate_hmac_function = NULL;

void set_invalidate_hmac_function(invalidate_fn_t fn);

void
set_invalidate_hmac_function(invalidate_fn_t fn)
{
	if (NULL != invalidate_hmac_function) {
		panic("Invalidate HMAC function already set");
	}

	invalidate_hmac_function = fn;
}

bool
ml_is_secure_hib_supported(void)
{
	return false;
}

static void ml_release_deferred_pages(void);

void
machine_lockdown(void)
{

#if CONFIG_SPTM

	/**
	 * On devices that make use of the SPTM, the SPTM is responsible for
	 * managing system register locks. Due to this, we skip the call to
	 * spr_lockdown() below.
	 */
#else
#endif

	arm_vm_prot_finalize(PE_state.bootArgs);
	ml_release_deferred_pages();

#if CONFIG_KERNEL_INTEGRITY
#if KERNEL_INTEGRITY_WT
	/* Watchtower
	 *
	 * Notify the monitor about the completion of early kernel bootstrap.
	 * From this point forward it will enforce the integrity of kernel text,
	 * rodata and page tables.
	 */

#ifdef MONITOR
	monitor_call(MONITOR_LOCKDOWN, 0, 0, 0);
#endif
#endif /* KERNEL_INTEGRITY_WT */

#if CONFIG_SPTM
	extern void pmap_prepare_commpages(void);
	pmap_prepare_commpages();

	/**
	 * sptm_lockdown_xnu() disables preemption like all SPTM calls, but may take
	 * a fair amount of time as it involves retyping a large number of pages.
	 * This preemption latency is not really a concern since we're still fairly
	 * early in the boot process, so just explicitly disable preemption before
	 * invoking the SPTM and abandon preemption latency measurements before
	 * re-enabling it.
	 */
	disable_preemption();
	/* Signal the SPTM that XNU is ready for RO memory to actually become read-only */
	sptm_lockdown_xnu();
#if SCHED_HYGIENE_DEBUG
	abandon_preemption_disable_measurement();
#endif /* SCHED_HYGIENE_DEBUG */
	enable_preemption();
#else
#if defined(KERNEL_INTEGRITY_KTRR) || defined(KERNEL_INTEGRITY_CTRR) || defined(KERNEL_INTEGRITY_PV_CTRR)
	/* KTRR
	 *
	 * Lock physical KTRR region. KTRR region is read-only. Memory outside
	 * the region is not executable at EL1.
	 */

	rorgn_lockdown();
#endif /* defined(KERNEL_INTEGRITY_KTRR) || defined(KERNEL_INTEGRITY_CTRR) || defined(KERNEL_INTEGRITY_PV_CTRR) */
#endif /* CONFIG_SPTM */

#if XNU_MONITOR
	pmap_lockdown_ppl();
#endif

#endif /* CONFIG_KERNEL_INTEGRITY */


	/**
	 * For platforms that use SEP-backed hibernation, invoke kext-provided
	 * functionality to invalidate HMAC key in SIO used to sign a variety of
	 * data (e.g., the RO region).
	 *
	 * Just for paranoia's sake, let's make it so that if an attacker is
	 * capable of corrupting EDT early that they have to do so in a way that
	 * prevents invaldidate_hmac_function from running properly yet still
	 * makes it so that the invalidate HMAC function receives an OK
	 * response, which seems hard.
	 *
	 * This only makes sense for PPL-based systems seeing as SPTM-based systems
	 * will have iBoot invalidate Key1 for us.
	 */
	if (NULL != invalidate_hmac_function) {
#if !defined(CONFIG_SPTM)
		invalidate_hmac_function();
#endif /* !defined(CONFIG_SPTM) */
	}

	lockdown_done = 1;
}


char           *
machine_boot_info(
	__unused char *buf,
	__unused vm_size_t size)
{
	return PE_boot_args();
}

void
machine_cpu_reinit(__unused void *param)
{
	cpu_machine_init();     /* Initialize the processor */
	clock_init();           /* Init the clock */
}

/*
 *	Routine:        machine_processor_shutdown
 *	Function:
 */
thread_t
machine_processor_shutdown(
	__unused thread_t thread,
	void (*doshutdown)(processor_t),
	processor_t processor)
{
	return Shutdown_context(doshutdown, processor);
}

/*
 *      Routine:        ml_init_lock_timeout
 *      Function:
 */
static void __startup_func
ml_init_lock_timeout(void)
{
	/*
	 * This function is called after STARTUP_SUB_TIMEOUTS
	 * initialization, so using the "legacy" boot-args here overrides
	 * the ml-timeout-...  configuration. (Given that these boot-args
	 * here are usually explicitly specified, this makes sense by
	 * overriding ml-timeout-..., which may come from the device tree.
	 */

	uint64_t lto_timeout_ns;
	uint64_t lto_abstime;
	uint32_t slto;

	if (PE_parse_boot_argn("slto_us", &slto, sizeof(slto))) {
		lto_timeout_ns = slto * NSEC_PER_USEC;
		nanoseconds_to_absolutetime(lto_timeout_ns, &lto_abstime);
		os_atomic_store(&LockTimeOut, lto_abstime, relaxed);
	} else {
		lto_abstime = os_atomic_load(&LockTimeOut, relaxed);
		absolutetime_to_nanoseconds(lto_abstime, &lto_timeout_ns);
	}

	os_atomic_store(&LockTimeOutUsec, lto_timeout_ns / NSEC_PER_USEC, relaxed);

	if (PE_parse_boot_argn("tlto_us", &slto, sizeof(slto))) {
		nanoseconds_to_absolutetime(slto * NSEC_PER_USEC, &lto_abstime);
		os_atomic_store(&TLockTimeOut, lto_abstime, relaxed);
	} else if (lto_abstime != 0) {
		os_atomic_store(&TLockTimeOut, lto_abstime >> 1, relaxed);
	} // else take default from MACHINE_TIMEOUT.

	uint64_t mtxspin;
	uint64_t mtx_abstime;
	if (PE_parse_boot_argn("mtxspin", &mtxspin, sizeof(mtxspin))) {
		if (mtxspin > USEC_PER_SEC >> 4) {
			mtxspin =  USEC_PER_SEC >> 4;
		}
		nanoseconds_to_absolutetime(mtxspin * NSEC_PER_USEC, &mtx_abstime);
		os_atomic_store(&MutexSpin, mtx_abstime, relaxed);
	} else {
		mtx_abstime = os_atomic_load(&MutexSpin, relaxed);
	}

	low_MutexSpin = os_atomic_load(&MutexSpin, relaxed);
	/*
	 * high_MutexSpin should be initialized as low_MutexSpin * real_ncpus, but
	 * real_ncpus is not set at this time
	 *
	 * NOTE: active spinning is disabled in arm. It can be activated
	 * by setting high_MutexSpin through the sysctl.
	 */
	high_MutexSpin = low_MutexSpin;

	uint64_t maxwfeus = MAX_WFE_HINT_INTERVAL_US;
	PE_parse_boot_argn("max_wfe_us", &maxwfeus, sizeof(maxwfeus));
	nanoseconds_to_absolutetime(maxwfeus * NSEC_PER_USEC, &ml_wfe_hint_max_interval);
}
STARTUP(TIMEOUTS, STARTUP_RANK_MIDDLE, ml_init_lock_timeout);


/*
 * This is called when all of the ml_processor_info_t structures have been
 * initialized and all the processors have been started through processor_boot().
 *
 * Required by the scheduler subsystem.
 */
void
ml_cpu_init_completed(void)
{
	sched_cpu_init_completed();
}

/*
 * This tracks which cpus are between ml_cpu_down and ml_cpu_up
 */
_Atomic uint64_t ml_cpu_up_processors = 0;

void
ml_cpu_up(void)
{
	cpu_data_t *cpu_data_ptr = getCpuDatap();

	assert(!bit_test(os_atomic_load(&ml_cpu_up_processors, relaxed), cpu_data_ptr->cpu_number));

	atomic_bit_set(&ml_cpu_up_processors, cpu_data_ptr->cpu_number, memory_order_relaxed);
}

/*
 * These are called from the machine-independent routine cpu_up()
 * to perform machine-dependent info updates.
 *
 * The update to CPU counts needs to be separate from other actions
 * because we don't update the counts when CLPC causes temporary
 * cluster powerdown events, as these must be transparent to the user.
 */

void
ml_cpu_up_update_counts(int cpu_id)
{
	ml_topology_cpu_t *cpu = &ml_get_topology_info()->cpus[cpu_id];

	os_atomic_inc(&cluster_type_num_active_cpus[cpu->cluster_type], relaxed);

	os_atomic_inc(&machine_info.physical_cpu, relaxed);
	os_atomic_inc(&machine_info.logical_cpu, relaxed);
}

int
ml_find_next_up_processor()
{
	if (BootCpuData.cpu_running) {
		return BootCpuData.cpu_number;
	}

	int next_active_cpu = lsb_first(os_atomic_load(&ml_cpu_up_processors, relaxed));

	if (next_active_cpu == -1) {
		assertf(ml_is_quiescing(), "can only have no active CPUs in quiesce state");
		next_active_cpu = BootCpuData.cpu_number;
	}

	return next_active_cpu;
}

/*
 * These are called from the machine-independent routine cpu_down()
 * to perform machine-dependent info updates.
 *
 * The update to CPU counts needs to be separate from other actions
 * because we don't update the counts when CLPC causes temporary
 * cluster powerdown events, as these must be transparent to the user.
 */
void
ml_cpu_down(void)
{
	/*
	 * If we want to deal with outstanding IPIs, we need to
	 * do relatively early in the processor_doshutdown path,
	 * as we pend decrementer interrupts using the IPI
	 * mechanism if we cannot immediately service them (if
	 * IRQ is masked).  Do so now.
	 *
	 * We aren't on the interrupt stack here; would it make
	 * more sense to disable signaling and then enable
	 * interrupts?  It might be a bit cleaner.
	 */
	cpu_data_t *cpu_data_ptr = getCpuDatap();
	cpu_data_ptr->cpu_running = FALSE;

	assert((cpu_data_ptr->cpu_signal & SIGPdisabled) == 0);
	assert(bit_test(os_atomic_load(&ml_cpu_up_processors, relaxed), cpu_data_ptr->cpu_number));

	atomic_bit_clear(&ml_cpu_up_processors, cpu_data_ptr->cpu_number, memory_order_release);

	if (cpu_data_ptr == &BootCpuData && ml_is_quiescing()) {
		/*
		 * This is the boot CPU powering down for S2R, don't try to migrate its timers,
		 * because there is nobody else active to migrate it to.
		 */
		assert3u(os_atomic_load(&ml_cpu_up_processors, relaxed), ==, 0);
	} else if (cpu_data_ptr != &BootCpuData || (support_bootcpu_shutdown && !ml_is_quiescing())) {
		int next_cpu = ml_find_next_up_processor();

		cpu_data_t* new_cpu_datap = cpu_datap(next_cpu);

		/*
		 * Move all of this cpu's timers to another cpu that has not gone through ml_cpu_down,
		 * and poke it in case there's a sooner deadline for it to schedule.
		 *
		 * This depends on ml_cpu_down never running concurrently, which is guaranteed by
		 * the processor_updown_lock.
		 */
		timer_queue_shutdown(next_cpu, &cpu_data_ptr->rtclock_timer.queue,
		    &new_cpu_datap->rtclock_timer.queue);

		/*
		 * Trigger timer_queue_expire_local to execute on the remote CPU.
		 *
		 * Because we have interrupts disabled here, we cannot use a
		 * standard cpu_xcall, which would deadlock against the stackshot
		 * IPI. This must be a fire-and-forget IPI.
		 */
		kern_return_t rv = cpu_signal(new_cpu_datap, SIGPTimerLocal, NULL, NULL);

		if (rv != KERN_SUCCESS) {
			panic("ml_cpu_down: cpu_signal of cpu %d failure %d", next_cpu, rv);
		}
	} else {
		panic("boot cpu powering down with nowhere for its timers to go");
	}

#if CONFIG_CPU_COUNTERS
	/*
	 * Offline CPC before IPIs are disabled in `cpu_signal_handler_internal`.
	 * This prevents a race where a cyclic broadcast to cancel is ignored,
	 * but the cyclic is removed from the global active list.
	 * This would leave the call enqueued but not have a cyclic around to manage it.
	 */
	cpc_cpu_transition(CPC_CPU_OFFLINE, cpu_data_ptr);
#endif /* CONFIG_CPU_COUNTERS */

	cpu_signal_handler_internal(TRUE);

	/* There should be no more pending IPIs on this core. */
	assert3u(getCpuDatap()->cpu_signal, ==, SIGPdisabled);
}

void
ml_cpu_down_update_counts(int cpu_id)
{
	ml_topology_cpu_t *cpu = &ml_get_topology_info()->cpus[cpu_id];

	os_atomic_dec(&cluster_type_num_active_cpus[cpu->cluster_type], relaxed);

	os_atomic_dec(&machine_info.physical_cpu, relaxed);
	os_atomic_dec(&machine_info.logical_cpu, relaxed);
}


unsigned int
ml_get_machine_mem(void)
{
	return machine_info.memory_size;
}

#if defined(XNU_VM_GUEST)
/*
 * The PSCI conduit of this kernel's own PSCI calls (halt_all_cpus), read from the ADT's /psci "method" at boot like Linux's
 * psci_probe and ArmCpu's psciConduit, so that the same kernel runs as a VM guest (crosvm/Gunyah: "hvc") and natively as the
 * HLOS ("smc"). Without a usable /psci node the build's default applies: XNU_VM_GUEST=1 (the VM kernel, build-k27-piano.sh's
 * default) keeps HVC as before this change, XNU_VM_GUEST=0 (K27_VARIANT=native) takes SMC.
 */
#define ML_PSCI_CONDUIT_HVC     1
#define ML_PSCI_CONDUIT_SMC     2
#if XNU_VM_GUEST
#define ML_PSCI_CONDUIT_DEFAULT ML_PSCI_CONDUIT_HVC
#else
#define ML_PSCI_CONDUIT_DEFAULT ML_PSCI_CONDUIT_SMC
#endif
SECURITY_READ_ONLY_LATE(uint32_t) ml_psci_conduit = ML_PSCI_CONDUIT_DEFAULT;
SECURITY_READ_ONLY_LATE(uint32_t) ml_psci_conduit_from_dt = 0;   /* 1: from /psci method; 0: the build's default */

static void
ml_read_psci_conduit(void)
{
	DTEntry entry;
	void const *prop = NULL;
	unsigned int size = 0;

	if (SecureDTLookupEntry(NULL, "/psci", &entry) != kSuccess ||
	    SecureDTGetProperty(entry, "method", &prop, &size) != kSuccess || prop == NULL || size < 3) {
		return;
	}
	if (strncmp((const char *)prop, "smc", 3) == 0) {
		ml_psci_conduit = ML_PSCI_CONDUIT_SMC;
		ml_psci_conduit_from_dt = 1;
	} else if (strncmp((const char *)prop, "hvc", 3) == 0) {
		ml_psci_conduit = ML_PSCI_CONDUIT_HVC;
		ml_psci_conduit_from_dt = 1;
	}
}
#endif /* defined(XNU_VM_GUEST) */

#if defined(XNU_VM_GUEST)
/*
 * piano (k27 0056): erhai-reset-after=<seconds> for unattended native bring-up. A timer pets the Gunyah watchdog every
 * 10 s and, once the uptime passes the limit, logs and resets through PSCI SYSTEM_RESET on the ADT's conduit (a warm
 * reset: the pstore-console zone survives for Ubuntu to read). The watchdog (Gunyah SMCCC vendor-hyp service, SET_TIME
 * bark/bite in ms <= 32768, CONTROL 3 = enable) is the backstop for hangs and panics that stop the timer: no pet for 32 s
 * resets the tablet. Off without the boot arg (the VM never sets it). Since k27 0063 the watchdog has one owner (below), and
 * this is one of its holders.
 */
#include <kern/thread_call.h>
#include <kern/processor.h>
#include <arm64/sm8750_pm.h>
#include "sm8750_guard_policy.h"
#include "erhai_halt_policy.h"
#include "sm8750_orderly_policy.h"
#include "erhai_reset_cause.h"
#include "erhai_panic_record.h"
#define GH_WDT_CONTROL  0x86000005ULL
#define GH_WDT_STATUS   0x86000006ULL
#define GH_WDT_PING     0x86000007ULL
#define GH_WDT_SET_TIME 0x86000008ULL

static uint64_t erhai_reset_after_ns;
static thread_call_t erhai_reset_call;

static uint64_t
sm8750_smc(uint64_t fn, uint64_t a1, uint64_t a2)
{
	register uint64_t x0 __asm__("x0") = fn;
	register uint64_t x1 __asm__("x1") = a1;
	register uint64_t x2 __asm__("x2") = a2;
	register uint64_t x3 __asm__("x3") = 0;
	__asm__ volatile ("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) : : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
	    "x12", "x13", "x14", "x15", "x16", "x17", "memory");
	return x0;
}

/*
 * k27 0063: the Gunyah watchdog has one owner, here. Its holders (sm8750_guard_policy.h SM8750_WDT_*): erhai-reset-after (0056) and
 * erhai-boot-guard (0063) for the whole boot, sm8750-sleep (0062) from a suspend's entry to 240 s after its wake. The first holder
 * enables it (STATUS, SET_TIME bark 30 s / bite 32 s, CONTROL 3), the last one out disables it (CONTROL 2), so 0062's end of its
 * wake window no longer turns off a watchdog another holder still needs. Anyone may ping it (0056's and the guard's thread calls,
 * 0062's loop while the thread calls are frozen); a ping is a no-op while it is off. Native only (the SMC conduit).
 */
static SIMPLE_LOCK_DECLARE(sm8750_wdt_lock, 0);
static uint32_t sm8750_wdt_holders;
static uint32_t sm8750_wdt_on;              /* 1: enabled in Gunyah */

bool
sm8750_watchdog_hold(uint32_t who)
{
	if (ml_psci_conduit != ML_PSCI_CONDUIT_SMC) {
		return false;
	}
	simple_lock(&sm8750_wdt_lock, LCK_GRP_NULL);
	sm8750_wdt_holders |= who;
	bool on = os_atomic_load(&sm8750_wdt_on, relaxed) != 0;
	if (sm8750_wdt_change(sm8750_wdt_holders, on) == 1) {
		on = (int64_t)sm8750_smc(GH_WDT_STATUS, 0, 0) >= 0 && (int64_t)sm8750_smc(GH_WDT_SET_TIME, 30000, 32000) == 0 &&
		    (int64_t)sm8750_smc(GH_WDT_CONTROL, 3, 0) == 0;
		os_atomic_store(&sm8750_wdt_on, on ? 1u : 0u, relaxed);
	}
	simple_unlock(&sm8750_wdt_lock);
	return on;
}

void
sm8750_watchdog_release(uint32_t who)
{
	simple_lock(&sm8750_wdt_lock, LCK_GRP_NULL);
	sm8750_wdt_holders &= ~who;
	if (sm8750_wdt_change(sm8750_wdt_holders, os_atomic_load(&sm8750_wdt_on, relaxed) != 0) == -1) {
		(void)sm8750_smc(GH_WDT_CONTROL, 2, 0);
		os_atomic_store(&sm8750_wdt_on, 0u, relaxed);
	}
	simple_unlock(&sm8750_wdt_lock);
}

void
sm8750_watchdog_ping(void)
{
	if (os_atomic_load(&sm8750_wdt_on, relaxed) != 0) {
		(void)sm8750_smc(GH_WDT_PING, 0, 0);
	}
}

bool
sm8750_watchdog_enabled(void)
{
	return os_atomic_load(&sm8750_wdt_on, relaxed) != 0;
}

uint32_t
sm8750_watchdog_holders(void)
{
	return os_atomic_load(&sm8750_wdt_holders, relaxed);
}

/* PSCI SYSTEM_RESET on the ADT's conduit (a warm reset); returns only if the firmware refused. */
static void
sm8750_psci_reset(void)
{
	register uint64_t x0 __asm__("x0") = 0x84000009ULL;
	if (ml_psci_conduit == ML_PSCI_CONDUIT_SMC) {
		__asm__ volatile ("smc #0" : "+r"(x0) : : "x1", "x2", "x3", "memory");
	} else {
		__asm__ volatile ("hvc #0" : "+r"(x0) : : "x1", "x2", "x3", "memory");
	}
}

static void
erhai_reset_tick(thread_call_param_t p0 __unused, thread_call_param_t p1 __unused)
{
	uint64_t now;
	absolutetime_to_nanoseconds(mach_absolute_time(), &now);
	if (now >= erhai_reset_after_ns) {
		uint32_t dump = 0;
		if (PE_parse_boot_argn("erhai-fbdump", &dump, sizeof(dump)) && dump == 1) {
			sm8750_watchdog_ping();
			console_dump_boot_framebuffer();
		}
		printf("erhai-reset-after: %llu s reached, PSCI SYSTEM_RESET\n", erhai_reset_after_ns / NSEC_PER_SEC);
		erhai_reset_cause_set(ERHAI_RESET_TIMED);
		delay(200000);
		sm8750_psci_reset();
		return;   /* still here: the watchdog (no more pets) takes the tablet down within 32 s */
	}
	sm8750_watchdog_ping();
	uint64_t deadline;
	clock_interval_to_deadline(10, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(erhai_reset_call, deadline);
}

/*
 * k27 0057: erhai-reset-to=bootloader. ABL boots the installed OS after a reset unless the PMIC restart reason says
 * otherwise; that reason is byte 0x48 of the SID 0 SDAM peripheral (PPID 0x071), bits 1-7 (2 = bootloader), bit 0 kept.
 * It is written once at EARLY_BOOT through the SPMI PMIC arbiter (v7 on SM8750: version/count at 0x0C400000, APID map at
 * +0x2000 with the PPID in bits 19:8, owner table at 0x0C42D000 with the APPS EE = 0, observer channels at 0x0C440000 +
 * 0x20 * APID for reads, read/write channels at 0x0C500000 + 0x1000 * APID; command = opcode << 27 | offset << 4 | (n - 1),
 * status bit 0 done, bits 1-3 error). So every later reset of this boot (the timed one, a panic restart, a watchdog bite)
 * lands in ABL fastboot, where the next RAM image is waiting. Written for XNU from those register facts (the behaviour of
 * Linux's spmi-pmic-arb and of sm8750-uefi's selector, read as the specification only). k27 0063's boot guard writes the same
 * byte: bootloader at EARLY_BOOT, normal again once the boot is healthy; WHO names the writer in the line, and the read-back
 * must say REASON.
 */
#define SPMI_CORE       0x0C400000ULL
#define SPMI_CNFG       0x0C42D000ULL
#define SPMI_OBSV       0x0C440000ULL
#define SPMI_CHNL       0x0C500000ULL
#define SDAM_PPID       0x071u
#define SDAM_REASON     0x48u

/*
 * One command at a time on the SPMI bus: the arbiter drops a second one (status 0x9). This is the lock of the kexts that drive the bus
 * too; the words and the protocol are those of drivers/common/include/Sm8750Spmi.h.
 */
struct sm8750_spmi_words {
	volatile uint32_t owner, depth;
	volatile uint64_t holder;
	volatile uint32_t takes, counts[7];
	volatile uint64_t wait_total_us;
};
_Static_assert(sizeof(struct sm8750_spmi_words) == 56, "Sm8750SpmiWords");
extern struct sm8750_spmi_words sm8750_spmi_words;
struct sm8750_spmi_words sm8750_spmi_words;
#define SM8750_SPMI_TAG         0x584e5520u     /* "XNU " */
#define SM8750_SPMI_BOUND_US    20000u

static bool
sm8750_spmi_try(boolean_t *were)
{
	uint32_t owner = 0;
	*were = ml_set_interrupts_enabled(FALSE);
	if (!__atomic_compare_exchange_n(&sm8750_spmi_words.owner, &owner, SM8750_SPMI_TAG, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
		ml_set_interrupts_enabled(*were);
		return false;
	}
	sm8750_spmi_words.holder = (uint64_t)(uintptr_t)current_thread();
	sm8750_spmi_words.depth = 1;
	sm8750_spmi_words.takes = sm8750_spmi_words.takes + 1;
	return true;
}

static boolean_t
sm8750_spmi_take(void)
{
	boolean_t were;
	uint32_t hold = sm8750_spmi_words.takes, waited = 0;
	while (!sm8750_spmi_try(&were)) {
		uint32_t owner = sm8750_spmi_words.owner;
		if (hold != sm8750_spmi_words.takes) {
			hold = sm8750_spmi_words.takes;
			waited = 0;
		} else if (++waited >= SM8750_SPMI_BOUND_US && owner != 0) {
			/* a holder that never gave it back */
			(void)__atomic_compare_exchange_n(&sm8750_spmi_words.owner, &owner, 0u, false, __ATOMIC_RELAXED, __ATOMIC_RELAXED);
			waited = 0;
		}
		delay(1);
	}
	return were;
}

static void
sm8750_spmi_give(boolean_t were)
{
	if (sm8750_spmi_words.holder == (uint64_t)(uintptr_t)current_thread()) {
		uint32_t owner = SM8750_SPMI_TAG;
		sm8750_spmi_words.depth = 0;
		sm8750_spmi_words.holder = 0;
		(void)__atomic_compare_exchange_n(&sm8750_spmi_words.owner, &owner, 0u, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED);
	}
	ml_set_interrupts_enabled(were);
}

static uint16_t sm8750_sdam_cached_ppid;
static uint32_t sm8750_sdam_cached_apid;
static volatile uint32_t *sm8750_sdam_cached_obsv;
static volatile uint32_t *sm8750_sdam_cached_chnl;

static bool
sm8750_spmi_wait(volatile uint32_t *status)
{
	for (int i = 0; i < 100000; i++) {
		uint32_t st = status[0];
		if (st & 1) {
			return (st & 0xe) == 0;
		}
	}
	return false;
}

static int
sm8750_sdam_map(uint16_t ppid, volatile uint32_t **obsv_out, volatile uint32_t **chnl_out, uint32_t *apid_out)
{
	if (ppid == 0) {
		return -3;
	}
	boolean_t were = sm8750_spmi_take();
	if (sm8750_sdam_cached_ppid == ppid && sm8750_sdam_cached_obsv != NULL && sm8750_sdam_cached_chnl != NULL) {
		*obsv_out = sm8750_sdam_cached_obsv;
		*chnl_out = sm8750_sdam_cached_chnl;
		if (apid_out != NULL) {
			*apid_out = sm8750_sdam_cached_apid;
		}
		sm8750_spmi_give(were);
		return 0;
	}
	sm8750_spmi_give(were);

	volatile uint32_t *core = (volatile uint32_t *)ml_io_map(SPMI_CORE, 0x3000);
	volatile uint32_t *cnfg = (volatile uint32_t *)ml_io_map(SPMI_CNFG, 0x1000);
	if (core == NULL || cnfg == NULL) {
		return -1;
	}
	uint32_t version = core[0], count = core[1] & 0x7ff;
	if ((version >> 28) != 7 || count == 0 || count > 1024) {
		return -2;
	}
	uint32_t apid = count;
	for (uint32_t i = 0; i < count; i++) {
		uint32_t map = core[(0x2000 >> 2) + i];
		if (map != 0 && ((map >> 8) & 0xfff) == ppid && (cnfg[i] & 7) == 0) {
			apid = i;
			break;
		}
	}
	if (apid == count) {
		return -3;
	}
	vm_offset_t obsv_page = ml_io_map((SPMI_OBSV + 0x20ULL * apid) & ~0xfffULL, 0x1000);
	volatile uint32_t *obsv = (volatile uint32_t *)(obsv_page + ((0x20ULL * apid) & 0xfff));
	volatile uint32_t *chnl = (volatile uint32_t *)ml_io_map(SPMI_CHNL + 0x1000ULL * apid, 0x1000);
	if (obsv_page == 0 || chnl == NULL) {
		return -4;
	}

	were = sm8750_spmi_take();
	if (sm8750_sdam_cached_ppid != ppid) {
		sm8750_sdam_cached_ppid = ppid;
		sm8750_sdam_cached_apid = apid;
		sm8750_sdam_cached_obsv = obsv;
		sm8750_sdam_cached_chnl = chnl;
	}
	*obsv_out = sm8750_sdam_cached_obsv;
	*chnl_out = sm8750_sdam_cached_chnl;
	if (apid_out != NULL) {
		*apid_out = sm8750_sdam_cached_apid;
	}
	sm8750_spmi_give(were);
	return 0;
}

int sm8750_sdam_read8(uint16_t ppid, uint8_t reg, uint8_t *val);
int sm8750_sdam_write8(uint16_t ppid, uint8_t reg, uint8_t val);

__attribute__((used)) int
sm8750_sdam_read8(uint16_t ppid, uint8_t reg, uint8_t *val)
{
	if (val == NULL) {
		return -1;
	}
	volatile uint32_t *obsv = NULL, *chnl = NULL;
	int err = sm8750_sdam_map(ppid, &obsv, &chnl, NULL);
	if (err != 0) {
		return err;
	}
	const boolean_t were = sm8750_spmi_take();
	obsv[0] = (1u << 27) | ((uint32_t)reg << 4);
	bool ok = sm8750_spmi_wait(&obsv[2]);
	uint8_t v = ok ? (uint8_t)obsv[6] : 0;
	sm8750_spmi_give(were);
	if (!ok) {
		return -5;
	}
	*val = v;
	return 0;
}

__attribute__((used)) int
sm8750_sdam_write8(uint16_t ppid, uint8_t reg, uint8_t val)
{
	if (reg < 0x40u) {
		return -1;
	}
	volatile uint32_t *obsv = NULL, *chnl = NULL;
	int err = sm8750_sdam_map(ppid, &obsv, &chnl, NULL);
	if (err != 0) {
		return err;
	}
	const boolean_t were = sm8750_spmi_take();
	chnl[4] = (uint32_t)val;
	chnl[0] = (0u << 27) | ((uint32_t)reg << 4);
	bool ok = sm8750_spmi_wait(&chnl[2]);
	uint8_t rb = (uint8_t)~val;
	if (ok) {
		obsv[0] = (1u << 27) | ((uint32_t)reg << 4);
		ok = sm8750_spmi_wait(&obsv[2]);
		if (ok) {
			rb = (uint8_t)obsv[6];
		}
	}
	sm8750_spmi_give(were);
	if (!ok) {
		return -6;
	}
	return rb == val ? 0 : -7;
}

/*
 * The bits of MASK in an SDAM byte set to VAL's, the others kept: a read first unless MASK is the whole byte, then the write and a
 * read back. The caller holds the SPMI lock. 0, or -6 a command failed, -7 the byte did not read back as written.
 */
static int
sm8750_sdam_update_locked(volatile uint32_t *obsv, volatile uint32_t *chnl, uint8_t reg, uint8_t mask, uint8_t val)
{
	bool ok = true;
	uint8_t want = (uint8_t)(val & mask);
	if (mask != 0xffu) {
		obsv[0] = (1u << 27) | ((uint32_t)reg << 4);
		ok = sm8750_spmi_wait(&obsv[2]);
		want = (uint8_t)(((uint8_t)obsv[6] & ~mask) | want);
	}
	uint8_t rb = (uint8_t)~want;
	if (ok) {
		chnl[4] = (uint32_t)want;
		chnl[0] = (0u << 27) | ((uint32_t)reg << 4);
		ok = sm8750_spmi_wait(&chnl[2]);
	}
	if (ok) {
		obsv[0] = (1u << 27) | ((uint32_t)reg << 4);
		ok = sm8750_spmi_wait(&obsv[2]);
		rb = (uint8_t)obsv[6];
	}
	if (!ok) {
		return -6;
	}
	return rb == want ? 0 : -7;
}

/* sm8750_sdam_write8 for the bits of MASK only, so two users can share a byte (erhai_reset_cause.h). */
__attribute__((used)) int
sm8750_sdam_update8(uint16_t ppid, uint8_t reg, uint8_t mask, uint8_t val)
{
	if (reg < 0x40u) {
		return -1;
	}
	volatile uint32_t *obsv = NULL, *chnl = NULL;
	int err = sm8750_sdam_map(ppid, &obsv, &chnl, NULL);
	if (err != 0) {
		return err;
	}
	const boolean_t were = sm8750_spmi_take();
	err = sm8750_sdam_update_locked(obsv, chnl, reg, mask, val);
	sm8750_spmi_give(were);
	return err;
}

/*
 * sm8750_sdam_update8 for a path that resets the tablet next (a panic, the boot guard, the timed reset, a platform halt action). A
 * CPU that a panic stopped, or the one the guard found hung, may hold the SPMI lock for good, and a panic must not map: this one
 * waits at most SM8750_SPMI_TRY_US for the lock and uses only the channel already mapped for PPID, else gives up (-8), so the
 * record of a reset never holds the reset back.
 *
 * Why 2 ms: a holder of the SPMI lock issues at most three commands of at most eight bytes under it (a read, a write and a read
 * back), each waiting on the channel's status register. A command is one SPMI frame, about 40 bus clocks for one byte and about
 * 110 for eight (SPMI 2.0 extended register frames: address, data and parity bits), at most about 110 us each with the bus clocked
 * at 1 MHz or faster; Linux's spmi-pmic-arb polls the same register every 1 us and calls a command still pending after
 * PMIC_ARB_TIMEOUT_US, 1000 us, failed (pmic_arb_wait_for_done). A holder on a running CPU whose commands work therefore lets go
 * well inside 2 ms; a lock held longer is held by a stopped CPU or by a failing command. In a panic it can only be the former: the
 * other CPUs are already halted (handle_debugger_trap halts them before debugger_collect_diagnostics), or the panicking CPU holds
 * the lock itself, so waiting longer gains nothing there. The 2 ms are small beside what each caller does next: a panic goes on to
 * print its log, and the timed reset and the guard's resets wait 200 ms before their PSCI call.
 */
#define SM8750_SPMI_TRY_US       2000u

__attribute__((used)) int
sm8750_sdam_update8_now(uint16_t ppid, uint8_t reg, uint8_t mask, uint8_t val)
{
	if (reg < 0x40u || ppid == 0) {
		return -1;
	}
	uint64_t end;
	nanoseconds_to_absolutetime((uint64_t)SM8750_SPMI_TRY_US * NSEC_PER_USEC, &end);
	end += mach_absolute_time();
	boolean_t were;
	while (!sm8750_spmi_try(&were)) {
		if (mach_absolute_time() >= end) {
			return -8;
		}
	}
	volatile uint32_t *obsv = sm8750_sdam_cached_obsv, *chnl = sm8750_sdam_cached_chnl;
	int err = sm8750_sdam_cached_ppid != ppid || obsv == NULL || chnl == NULL ? -3 :
	    sm8750_sdam_update_locked(obsv, chnl, reg, mask, val);
	sm8750_spmi_give(were);
	return err;
}

__attribute__((used)) int
sm8750_sdam_write8_now(uint16_t ppid, uint8_t reg, uint8_t val)
{
	return sm8750_sdam_update8_now(ppid, reg, 0xffu, val);
}

/*
 * How the last macOS session ended (erhai_reset_cause.h), in the high half of the SDAM2 byte erhai-reset-cause-sdam=<offset> names
 * (board.toml [reset]; absent or 0: off), the sleep forensics' wake-reason byte. The boot reads it into machdep.sm8750_last_reset and
 * writes NONE; erhai_reset_cause_set writes a cause just before a reset. The SDAM keeps its bytes across every reset, and DRAM
 * does not keep them well enough.
 */
static uint8_t erhai_reset_cause_reg;           /* 0: off */
static uint8_t erhai_reset_cause_now;           /* the cause as this boot last wrote it */
static uint8_t erhai_reset_cause_last;          /* the previous session's byte, read at boot */
static bool erhai_reset_cause_orderly;          /* an orderly restart or power-off has begun */

void
erhai_reset_cause_set(uint8_t cause)
{
	if (cause == ERHAI_RESET_RESTART || cause == ERHAI_RESET_POWER_OFF) {
		os_atomic_store(&erhai_reset_cause_orderly, true, relaxed);
	}
	const uint8_t value = erhai_reset_cause_value(cause, os_atomic_load(&erhai_reset_cause_orderly, relaxed));
	const uint8_t now = os_atomic_load(&erhai_reset_cause_now, relaxed);
	if (erhai_reset_cause_reg == 0 || !erhai_reset_cause_replaces(value, now)) {
		return;
	}
	if (sm8750_sdam_update8_now(SDAM_PPID, erhai_reset_cause_reg, ERHAI_RESET_MASK, value) == 0) {
		os_atomic_store(&erhai_reset_cause_now, value, relaxed);
	}
}

size_t
erhai_reset_cause_format(char *buf, size_t len)
{
	const uint8_t last = erhai_reset_cause_last & ERHAI_RESET_MASK;
	int n = erhai_reset_cause_reg == 0 ? snprintf(buf, len, "off (erhai-reset-cause-sdam)") :
	    snprintf(buf, len, "%s%s (SDAM2 %#x bits 4..7 were 0x%02x; now 0x%02x)", erhai_reset_cause_text(last),
	    erhai_reset_cause_during(last), erhai_reset_cause_reg, last, os_atomic_load(&erhai_reset_cause_now, relaxed));
	return n < 0 ? 0 : (size_t)n < len ? (size_t)n : len - 1;
}

static void
erhai_reset_cause_init(void)
{
	uint32_t reg = 0;
	if (!PE_parse_boot_argn("erhai-reset-cause-sdam", &reg, sizeof(reg)) || reg == 0 || ml_psci_conduit != ML_PSCI_CONDUIT_SMC) {
		return;
	}
	uint8_t last = 0;
	int err = reg < 0x40 || reg > 0xbf ? -1 : sm8750_sdam_read8(SDAM_PPID, (uint8_t)reg, &last);   /* maps the channel too */
	if (err != 0) {
		printf("erhai-reset-cause: SDAM2 %#x does not read (%d): off\n", reg, err);
		return;
	}
	erhai_reset_cause_last = last;
	erhai_reset_cause_reg = (uint8_t)reg;
	if ((last & ERHAI_RESET_MASK) != ERHAI_RESET_NONE) {
		err = sm8750_sdam_update8(SDAM_PPID, (uint8_t)reg, ERHAI_RESET_MASK, ERHAI_RESET_NONE);
	}
	if (err != 0) {
		os_atomic_store(&erhai_reset_cause_now, (uint8_t)(last & ERHAI_RESET_MASK), relaxed);
	}
	last &= ERHAI_RESET_MASK;
	printf("erhai-reset-cause: the last session ended with %s%s (SDAM2 %#x bits 4..7 = 0x%02x)%s\n", erhai_reset_cause_text(last),
	    erhai_reset_cause_during(last), reg, last, err == 0 ? "" : ": the cause did not clear");
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, erhai_reset_cause_init);

/*
 * The panic string kept across the reset (erhai_panic_record.h) at erhai-panic-record=<physical address> (board.toml [reset]:
 * in Linux's ramoops dmesg zone 1, past the header Linux rewrites; absent or 0: off). The boot votes the copies into
 * machdep.sm8750_last_panic, measures what the reset kept into machdep.erhai_panic_area, and clears them; the panic flow writes
 * them first thing (kern/debug.c, erhai_panic_record_write), plain stores into memory mapped at boot, so nothing there can wait on
 * a lock or a mapping.
 */
extern int vsnprintf(char *, size_t, const char *, va_list);   /* osfmk/kern/printf.c, as kern/debug.c declares it */
static volatile uint8_t *erhai_panic_area;
static struct erhai_panic_record erhai_panic_last;
static uint32_t erhai_panic_last_undecided;
static int erhai_panic_last_state;              /* 0 no record, 1 intact, 2 the vote left the CRC wrong */
static struct erhai_panic_retention erhai_panic_kept;
static bool erhai_panic_written, erhai_panic_console_saved;
static uint64_t erhai_panic_console_mark = UINT64_MAX;
/* The previous boot's console copy as voted, and at a panic the scratch for this boot's */
static char erhai_panic_console_text[ERHAI_PANIC_CONSOLE_BYTES - 8 + 1];
static uint32_t erhai_panic_console_len, erhai_panic_console_odd, erhai_panic_console_undecided;

void
erhai_panic_record_write(unsigned long caller, const char *fmt, va_list *args)
{
	volatile uint8_t *area = erhai_panic_area;
	if (area == NULL || fmt == NULL || os_atomic_xchg(&erhai_panic_written, true, relaxed)) {
		return;   /* off, or a nested panic: the first one's record stays */
	}
	erhai_panic_console_mark = console_pstore_mark();
	char text[ERHAI_PANIC_TEXT];
	int n;
	if (args != NULL) {
		va_list ap;
		va_copy(ap, *args);
		n = vsnprintf(text, sizeof(text), fmt, ap);
		va_end(ap);
	} else {
		n = snprintf(text, sizeof(text), "%s", fmt);
	}
	const size_t len = n < 0 ? 0 : (size_t)n < sizeof(text) ? (size_t)n : sizeof(text) - 1;
	struct erhai_panic_record rec;
	erhai_panic_record_fill(&rec, (uint32_t)cpu_number(), caller, vm_kernel_slide, text, len);
	erhai_panic_record_store(area, &rec);
	__builtin_arm_dsb(0xf);
}

/*
 * At the panic's reset (sm8750_pe_halt_restart): the console from ERHAI_PANIC_CONSOLE_BEFORE bytes before the panic began on, the
 * panic log and its backtrace among it, ERHAI_PANIC_CONSOLE_COPIES times after the canary. Plain reads of the pstore ring and
 * stores into memory mapped at boot.
 */
static void
erhai_panic_console_save(void)
{
	volatile uint8_t *area = erhai_panic_area;
	if (area == NULL || os_atomic_xchg(&erhai_panic_console_saved, true, relaxed)) {
		return;
	}
	uint8_t *data = (uint8_t *)erhai_panic_console_text;
	const uint32_t head[2] = {ERHAI_PANIC_CONSOLE_MAGIC, console_pstore_copy_since((volatile uint8_t *)data,
		                          ERHAI_PANIC_CONSOLE_BYTES - 8, erhai_panic_console_mark, ERHAI_PANIC_CONSOLE_BEFORE)};
	for (unsigned c = 0; c < ERHAI_PANIC_CONSOLE_COPIES; c++) {
		volatile uint8_t *copy = area + ERHAI_PANIC_CONSOLE_AT + c * ERHAI_PANIC_CONSOLE_BYTES;
		for (size_t i = 0; i < sizeof(head); i++) {
			copy[i] = erhai_panic_encode(c, ((const uint8_t *)head)[i]);
		}
		for (uint32_t i = 0; i < head[1]; i++) {
			copy[8 + i] = erhai_panic_encode(c, data[i]);
		}
	}
	__builtin_arm_dsb(0xf);
}

/* A reset of the boot guard's own: the console from MARK on, as a panic's reset keeps it, for the next boot's
 * machdep.sm8750_last_console (the boot chain rewrites the pstore ring). */
static void
erhai_reset_console_keep(uint64_t mark)
{
	if (os_atomic_load(&erhai_panic_written, relaxed)) {
		return;   /* a panic's console is kept instead */
	}
	erhai_panic_console_mark = mark;
	erhai_panic_console_save();
}

const char *
erhai_panic_console(uint32_t *len)
{
	*len = erhai_panic_console_len;
	return erhai_panic_console_text;
}

size_t
erhai_panic_record_format(char *buf, size_t len)
{
	const struct erhai_panic_record *r = &erhai_panic_last;
	int n;
	if (erhai_panic_area == NULL) {
		n = snprintf(buf, len, "off (erhai-panic-record)");
	} else if (erhai_panic_last_state == 0) {
		n = snprintf(buf, len, "none: the previous boot left no panic record");
	} else {
		n = snprintf(buf, len, "%s, %u bits undecided: cpu %u caller %#llx (%#llx in the kernel file): %s",
		    erhai_panic_last_state == 1 ? "intact" : "damaged (the CRC does not match after the vote)", erhai_panic_last_undecided,
		    r->cpu, r->caller, r->caller - r->slide, r->text);
	}
	return n < 0 ? 0 : (size_t)n < len ? (size_t)n : len - 1;
}

/* What the reset kept of the area: the canary, and the 1 bits in the plain and the complemented record copies, whose cleared state
 * is all 0 and all 1 (a written record leaves thousands of 1 bits in the plain copies), and the console copy's vote. */
size_t
erhai_panic_area_format(char *buf, size_t len)
{
	const struct erhai_panic_retention *k = &erhai_panic_kept;
	int n = erhai_panic_area == NULL ? snprintf(buf, len, "off (erhai-panic-record)") :
	    snprintf(buf, len, "canary: %u of %u 1 bits kept, %u of %u 0 bits read 1; record copies: %u of %u bits read 1 in the plain "
	    "ones, %u of %u in the complemented ones; console: %u bytes, %u bits undecided", k->ones_kept, k->ones, k->zeros_set, k->zeros,
	    k->plain_ones, k->copy_bits, k->complement_ones, k->copy_bits, erhai_panic_console_len, erhai_panic_console_undecided);
	return n < 0 ? 0 : (size_t)n < len ? (size_t)n : len - 1;
}

static void
erhai_panic_record_init(void)
{
	uint64_t base = 0;
	if (!PE_parse_boot_argn("erhai-panic-record", &base, sizeof(base)) || base == 0 || ml_psci_conduit != ML_PSCI_CONDUIT_SMC) {
		return;
	}
	const vm_offset_t offset = base & PAGE_MASK;
	const vm_offset_t va = ml_io_map(base - offset, round_page(ERHAI_PANIC_AREA + offset));
	if (va == 0) {
		printf("erhai-panic-record: %#llx does not map: off\n", base);
		return;
	}
	volatile uint8_t *area = (volatile uint8_t *)(va + offset);
	erhai_panic_retention(area, &erhai_panic_kept);
	const bool intact = erhai_panic_record_vote(area, &erhai_panic_last, &erhai_panic_last_undecided);
	erhai_panic_last_state = intact ? 1 : erhai_panic_last.magic == ERHAI_PANIC_MAGIC ? 2 : 0;
	/* The console copies: voted, cut to their length, bytes that are not text read '?' */
	uint32_t head[2];   /* struct erhai_panic_console's magic and len: the data goes straight to the static text */
	(void)erhai_panic_vote(area + ERHAI_PANIC_CONSOLE_AT, ERHAI_PANIC_CONSOLE_BYTES, ERHAI_PANIC_CONSOLE_COPIES, sizeof(head),
	    (uint8_t *)head);
	if (head[0] == ERHAI_PANIC_CONSOLE_MAGIC) {
		const uint32_t n = head[1] < ERHAI_PANIC_CONSOLE_BYTES - 8 ? head[1] : ERHAI_PANIC_CONSOLE_BYTES - 8;
		erhai_panic_console_undecided = erhai_panic_vote(area + ERHAI_PANIC_CONSOLE_AT + 8, ERHAI_PANIC_CONSOLE_BYTES,
		    ERHAI_PANIC_CONSOLE_COPIES, n, (uint8_t *)erhai_panic_console_text);
		for (uint32_t i = 0; i < n; i++) {
			const char ch = erhai_panic_console_text[i];
			if (!((ch >= 0x20 && ch <= 0x7e) || ch == '\n' || ch == '\t' || ch == '\r')) {
				erhai_panic_console_text[i] = '?';
				erhai_panic_console_odd++;
			}
		}
		erhai_panic_console_len = n;
	}
	erhai_panic_console_text[erhai_panic_console_len] = 0;
	/* Cleared: a record of zeros, the canary, and console copies of zeros (each in its copy's encoding) */
	const struct erhai_panic_record zero = {0};
	erhai_panic_record_store(area, &zero);
	for (uint32_t i = 0; i < ERHAI_PANIC_CANARY_BYTES; i++) {
		area[ERHAI_PANIC_CANARY_AT + i] = i < ERHAI_PANIC_CANARY_BYTES / 2 ? 0xff : 0x00;
	}
	for (unsigned c = 0; c < ERHAI_PANIC_CONSOLE_COPIES; c++) {
		for (uint32_t i = 0; i < ERHAI_PANIC_CONSOLE_BYTES; i++) {
			area[ERHAI_PANIC_CONSOLE_AT + c * ERHAI_PANIC_CONSOLE_BYTES + i] = erhai_panic_encode(c, 0);
		}
	}
	__builtin_arm_dsb(0xf);
	erhai_panic_area = area;
	char line[400];
	erhai_panic_record_format(line, sizeof(line));
	printf("erhai-panic-record: the previous boot's panic: %s\n", line);
	erhai_panic_area_format(line, sizeof(line));
	printf("erhai-panic-record: what the reset kept: %s\n", line);
	printf("erhai-panic-record: the console before its reset: %u bytes, %u of them not text (machdep.sm8750_last_console)\n",
	    erhai_panic_console_len, erhai_panic_console_odd);
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, erhai_panic_record_init);

static int
sm8750_set_restart_reason(uint8_t reason, const char *who)
{
	volatile uint32_t *obsv = NULL, *chnl = NULL;
	uint32_t apid = 0;
	int err = sm8750_sdam_map(SDAM_PPID, &obsv, &chnl, &apid);
	if (err != 0) {
		return err;
	}
	const boolean_t were = sm8750_spmi_take();
	obsv[0] = (1u << 27) | (SDAM_REASON << 4);             /* read 1 byte */
	if (!sm8750_spmi_wait(&obsv[2])) {
		sm8750_spmi_give(were);
		return -5;
	}
	uint8_t old = (uint8_t)obsv[6];
	chnl[4] = (uint32_t)((old & 1) | (uint8_t)(reason << 1));
	chnl[0] = (0u << 27) | (SDAM_REASON << 4);              /* write 1 byte */
	if (!sm8750_spmi_wait(&chnl[2])) {
		sm8750_spmi_give(were);
		return -6;
	}
	obsv[0] = (1u << 27) | (SDAM_REASON << 4);
	(void)sm8750_spmi_wait(&obsv[2]);
	uint8_t now = (uint8_t)obsv[6];
	sm8750_spmi_give(were);
	printf("%s: SDAM restart reason 0x%02x -> 0x%02x (APID %u)\n", who, old, now, apid);
	return (now >> 1) == reason ? 0 : -7;                    /* k27 0063: the read-back must say it */
}

static void
erhai_reset_init(void)
{
	uint32_t secs = 0;
	if (!PE_parse_boot_argn("erhai-reset-after", &secs, sizeof(secs)) || secs == 0 || ml_psci_conduit != ML_PSCI_CONDUIT_SMC) {
		return;
	}
	erhai_reset_after_ns = (uint64_t)secs * NSEC_PER_SEC;
	char to[16] = "";
	if (PE_parse_boot_argn("erhai-reset-to", to, sizeof(to)) && strcmp(to, "bootloader") == 0) {
		int err = sm8750_set_restart_reason(2, "erhai-reset-to");
		if (err != 0) {
			printf("erhai-reset-to: SDAM write failed (%d); resets return to the installed OS\n", err);
		}
	}
	bool wdt = sm8750_watchdog_hold(SM8750_WDT_RESET_AFTER);
	printf("erhai-reset-after: reset at %u s, Gunyah watchdog %s\n", secs, wdt ? "armed (32 s bite)" : "not available");
	erhai_reset_call = thread_call_allocate_with_options(erhai_reset_tick, NULL, THREAD_CALL_PRIORITY_KERNEL_HIGH, THREAD_CALL_OPTIONS_ONCE);
	erhai_reset_tick(NULL, NULL);
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, erhai_reset_init);

/*
 * k27 0063: erhai-boot-guard=SECS, the installed system's way back from a hang (UniXNU-piano docs/boot-guard.md). Booted from the
 * ESP (no erhai-reset-after) nothing armed the watchdog, so a hang in the boot (a stall in the GPU bring-up, say) stayed until
 * power + volume-down. With the argument:
 *   - at EARLY_BOOT the PMIC restart reason becomes bootloader (2, 0057's SDAM byte) and the guard holds the watchdog (32 s
 *     bite), pinged every 10 s by a thread call. Each tick also sends every other running CPU a nop IPI and checks that its
 *     interrupt count moved since the tick before (erhai-boot-guard-cpus=0 skips this): a CPU that took none across two ticks
 *     (masked, or stalled on the bus) ends the pings and the guard resets through PSCI. So a whole-system hang (no tick), a stuck
 *     CPU or a panic restart lands in ABL fastboot, where the Mac takes over;
 *   - at SECS of uptime the health decision: healthy when the exec of erhai-boot-guard-exec (launchd unless given; "none": the
 *     uptime alone) has been seen by then. It runs in the pinging thread call, so it also says that this still runs. Healthy:
 *     the restart reason goes back to normal (0) and the pings and CPU checks go on, so a later hang restarts the installed
 *     system. Not healthy: a PSCI reset into ABL fastboot (a boot that never reached userland does not sit there);
 *   - with erhai-reset-after (0056) the guard stays off: that run owns the watchdog and the reason. erhai-reset-to=bootloader
 *     without it: the guard runs and keeps the reason at bootloader when healthy;
 *   - erhai-reset-to=normal selects the installed OS even before the health decision,
 *     for platforms with a one-time boot selector that consumes its request first;
 *   - tests: erhai-boot-guard-ping=0 arms and never pings (the bite about 32 s later must land in ABL fastboot);
 *     erhai-boot-guard-test=hang-at=N masks interrupts on every CPU at N s of uptime (before SECS: ABL fastboot; after: the
 *     installed system).
 * The decisions are sm8750_guard_policy.h (UniXNU-piano tooling/k27/sm8750-guard, host-tested); machdep.erhai_boot_guard shows the
 * state. While 0062's suspend freezes the thread calls, its loop pings the watchdog.
 */
#define SM8750_GUARD_PERIOD_S    10u

static int sm8750_guard_state = SM8750_GUARD_OFF;
static uint32_t sm8750_guard_secs, sm8750_guard_reset_after, sm8750_guard_hang_at;
static bool sm8750_guard_ping = true, sm8750_guard_cpus = true, sm8750_guard_keep_reason;
static bool sm8750_guard_need_exec;          /* the exec hook looks for the milestone */
static volatile bool sm8750_guard_silent;    /* no more pings from here: a stuck CPU, a failed decision, a test hang */
static uint64_t sm8750_reboot_ns;            /* reboot(2) began (sm8750_reboot_begin); 0: not in this boot */
static bool sm8750_reboot_halt;              /* it asked for power-off (RB_HALT), not a restart */
static uint32_t sm8750_reboot_grace_s = 120; /* sm8750-reboot-grace: how long it may take before the guard ends it itself */
static char sm8750_guard_exec_name[SM8750_GUARD_COMLEN + 1] = "launchd";
static uint64_t sm8750_guard_milestone_ns;   /* the uptime of the milestone's exec, 0 not seen */
static int sm8750_guard_reason = -1, sm8750_guard_reason_err, sm8750_guard_stuck = -1;
static uint64_t sm8750_guard_decided_ns, sm8750_guard_last_ns, sm8750_guard_max_gap_ns, sm8750_guard_pings;
static uint32_t sm8750_guard_irqs[MAX_CPUS];
static uint8_t sm8750_guard_quiet[MAX_CPUS];
static bool sm8750_guard_poked[MAX_CPUS];
static thread_call_t sm8750_guard_call, sm8750_guard_test_call;
static uint32_t sm8750_guard_spin_sync;

static uint64_t
sm8750_guard_uptime_ns(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns;
}

/*
 * k27 0069: an explicit restart or power-off has begun: PEHaltRestart(kPERestartCPU / kPEHaltCPU) (IOPlatformExpert.cpp marks it at
 * its entry, before its 30 s timer) or Sm8750Dwc3's console reset (machdep.sm8750_restart_started=1, before it writes its own restart
 * reason). From then on the boot guard never writes the restart reason again: on 2026-11-14 a "reset fastboot" at 170 s of an
 * installed boot set bootloader, the restart hung for its 30 s, the guard's health decision at 180 s set normal during the hang and
 * the panic restart booted the installed system instead of ABL fastboot. The word and its order are erhai_halt_policy.h's
 * (host-tested, tooling/k27/test-erhai-halt.sh); STARTED is never cleared in a boot.
 */
static uint32_t sm8750_restart_word;
static uint64_t sm8750_restart_ns;
static const char *sm8750_restart_who = "";

void
sm8750_restart_begin(const char *who, int wait)
{
	const uint32_t old = sm8750_restart_mark(&sm8750_restart_word);
	if ((old & SM8750_RESTART_STARTED) == 0) {
		sm8750_restart_ns = sm8750_guard_uptime_ns();
		sm8750_restart_who = who;
		if (sm8750_guard_state == SM8750_GUARD_ARMED) {
			printf("erhai-boot-guard: a restart began at %llu ms (%s): the health decision will leave the restart reason alone\n",
			    sm8750_restart_ns / NSEC_PER_MSEC, who);
		}
	}
	/* WAIT: the caller writes a restart reason of its own next, after a guard write already in flight (200 ms at most) */
	for (int i = 0; wait && i < 2000 && sm8750_restart_guard_busy(&sm8750_restart_word); i++) {
		delay(100);
	}
}

int
sm8750_restart_started(void)
{
	return sm8750_restart_is_started(&sm8750_restart_word) ? 1 : 0;
}

/*
 * k27 0069: erhai-psci-halt (default 1; 0: off, the course before). ArmDTPlatform, the platform expert here, has no haltRestart of
 * its own and nothing sets PE_halt_restart (AppleARMPlatform's expert, which does, is not in the KC), so IOPlatformExpert::haltRestart
 * answered -1 for every type: Sm8750Dwc3's console reset (PEHaltRestart(kPERestartCPU) from its thread) returned and the 30 s halt
 * timer panicked ("Halt/Restart Timed Out"): 30 s and a panic report per reset; shutdown -r / -h reached halt_all_cpus' own PSCI call
 * only once PEHaltRestart had returned. With it PE_halt_restart is set at EARLY_BOOT, natively (the SMC conduit) and only when
 * nothing set it: kPERestartCPU is PSCI SYSTEM_RESET, kPEHaltCPU PSCI SYSTEM_OFF, through the conduit of sm8750_psci_reset (the
 * resets of erhai-reset-after and of the guard). The PMIC restart reason is not touched: the one in place (the guard's,
 * erhai-reset-to's, Sm8750Dwc3's) decides where ABL goes. Every other type answers -1 as before (erhai_halt_policy.h); a panic
 * restart's halt_all_cpus(TRUE) gets the same SYSTEM_RESET here. machdep.erhai_psci_halt switches it at run time (0 off, 1 on).
 */
TUNABLE(uint32_t, erhai_psci_halt_arg, "erhai-psci-halt", 1);
static uint32_t erhai_psci_halt_on;

static int32_t
sm8750_psci_call(uint32_t fn)
{
	register uint64_t x0 __asm__("x0") = fn;
	if (ml_psci_conduit == ML_PSCI_CONDUIT_SMC) {
		__asm__ volatile ("smc #0" : "+r"(x0) : : "x1", "x2", "x3", "memory");
	} else {
		__asm__ volatile ("hvc #0" : "+r"(x0) : : "x1", "x2", "x3", "memory");
	}
	return (int32_t)x0;
}

static int
sm8750_pe_halt_restart(unsigned int type)
{
	const uint32_t fn = erhai_halt_psci_function(type, os_atomic_load(&erhai_psci_halt_on, relaxed) != 0);
	if (fn == 0) {
		return -1;
	}
	const char *name = fn == SM8750_PSCI_SYSTEM_RESET ? "SYSTEM_RESET" : "SYSTEM_OFF";
	erhai_reset_cause_set(panic_active() ? ERHAI_RESET_PANIC : fn == SM8750_PSCI_SYSTEM_RESET ? ERHAI_RESET_RESTART :
	    ERHAI_RESET_POWER_OFF);
	if (panic_active()) {
		erhai_panic_console_save();   /* the panic log is in the console by now */
	}
	sm8750_restart_begin("PE_halt_restart", 0);
	printf("erhai-psci-halt: PE_halt_restart(%u) at %llu ms: PSCI %s (0x%x) through %s, the restart reason as it is\n", type,
	    sm8750_guard_uptime_ns() / NSEC_PER_MSEC, name, fn, ml_psci_conduit == ML_PSCI_CONDUIT_SMC ? "smc" : "hvc");
	__builtin_arm_dsb(0xf);
	const int32_t ret = sm8750_psci_call(fn);
	printf("erhai-psci-halt: PSCI %s returned %d\n", name, ret);
	return ret != 0 ? ret : -1;
}

static void
erhai_psci_halt_init(void)
{
	if (ml_psci_conduit != ML_PSCI_CONDUIT_SMC) {
		return;   /* a VM: halt_all_cpus' hvc ends it, as before */
	}
	if (erhai_psci_halt_arg == 0) {
		printf("erhai-psci-halt=0: off: PE_halt_restart stays unset, a restart takes the 30 s halt timeout as before\n");
		return;
	}
	if (PE_halt_restart != NULL) {
		printf("erhai-psci-halt: PE_halt_restart is set already: left alone\n");
		return;
	}
	os_atomic_store(&erhai_psci_halt_on, 1u, relaxed);
	PE_halt_restart = sm8750_pe_halt_restart;
	printf("erhai-psci-halt: on: a restart is PSCI SYSTEM_RESET, a power-off PSCI SYSTEM_OFF, through smc (erhai-psci-halt=0: off)\n");
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, erhai_psci_halt_init);

int
erhai_psci_halt_get(void)
{
	return PE_halt_restart == sm8750_pe_halt_restart && os_atomic_load(&erhai_psci_halt_on, relaxed) != 0 ? 1 : 0;
}

/* machdep.erhai_psci_halt=ON: 0 done, -1 not 0/1, -2 not native, -3 PE_halt_restart is someone else's */
int
erhai_psci_halt_set(int on)
{
	if (on != 0 && on != 1) {
		return -1;
	}
	if (ml_psci_conduit != ML_PSCI_CONDUIT_SMC) {
		return -2;
	}
	if (PE_halt_restart != NULL && PE_halt_restart != sm8750_pe_halt_restart) {
		return -3;
	}
	os_atomic_store(&erhai_psci_halt_on, on ? 1u : 0u, relaxed);
	if (on && PE_halt_restart == NULL) {
		PE_halt_restart = sm8750_pe_halt_restart;
	}
	printf("erhai-psci-halt: machdep.erhai_psci_halt=%d: %s\n", on, on ? "on" : "off, a restart takes the 30 s halt timeout as before");
	return 0;
}

/* kern_exec, every image activation: the milestone is the first exec whose p_comm is its name. */
void
erhai_boot_guard_exec(const char *comm)
{
	if (!sm8750_guard_need_exec || os_atomic_load(&sm8750_guard_milestone_ns, relaxed) != 0 ||
	    !sm8750_guard_comm_is(comm, sm8750_guard_exec_name)) {
		return;
	}
	uint64_t now = sm8750_guard_uptime_ns();
	if (os_atomic_cmpxchg(&sm8750_guard_milestone_ns, 0ULL, now != 0 ? now : 1, relaxed)) {
		printf("erhai-boot-guard: exec of %s at %llu s (the milestone)\n", sm8750_guard_exec_name, now / NSEC_PER_SEC);
	}
}

size_t
erhai_boot_guard_format(char *buf, size_t len)
{
	struct sm8750_guard_view v = {
		.state = sm8750_guard_state, .secs = sm8750_guard_secs, .reset_after = sm8750_guard_reset_after,
		.now_ms = sm8750_guard_uptime_ns() / NSEC_PER_MSEC, .decided_ms = sm8750_guard_decided_ns / NSEC_PER_MSEC,
		.milestone_ms = os_atomic_load(&sm8750_guard_milestone_ns, relaxed) / NSEC_PER_MSEC,
		.exec = sm8750_guard_need_exec ? sm8750_guard_exec_name : "", .reason = sm8750_guard_reason,
		.reason_err = sm8750_guard_reason_err, .keep_reason = sm8750_guard_keep_reason, .wdt_on = sm8750_watchdog_enabled(),
		.holders = sm8750_watchdog_holders(), .pinging = sm8750_guard_ping && !sm8750_guard_silent, .pings = sm8750_guard_pings,
		.max_gap_ms = sm8750_guard_max_gap_ns / NSEC_PER_MSEC, .cpu_check = sm8750_guard_cpus, .stuck_cpu = sm8750_guard_stuck,
		.hang_at = sm8750_guard_hang_at,
	};
	if (v.milestone_ms == 0 && os_atomic_load(&sm8750_guard_milestone_ns, relaxed) != 0) {
		v.milestone_ms = 1;
	}
	return sm8750_guard_format(buf, len, &v);
}

static void
sm8750_guard_log(void)
{
	char line[384];
	(void)erhai_boot_guard_format(line, sizeof(line));
	printf("erhai-boot-guard: %s", line);
}

/* Every other running CPU took an interrupt since the last tick (each gets a nop IPI per tick): -1, else the first one stuck. */
static int
sm8750_guard_check_cpus(void)
{
	int stuck = -1;
	disable_preemption();
	const int self = cpu_number();
	for (int cpu = 0; cpu <= ml_get_max_cpu_number() && cpu < MAX_CPUS; cpu++) {
		cpu_data_t *cdp = cpu_datap(cpu);
		processor_t proc = cdp != NULL ? cpu_to_processor(cpu) : PROCESSOR_NULL;
		bool up = cpu != self && proc != PROCESSOR_NULL && proc->state >= PROCESSOR_IDLE &&
		    (os_atomic_load(&cdp->cpu_flags, relaxed) & (InitState | StartedState)) == (InitState | StartedState);
		uint32_t irqs = up ? (uint32_t)os_atomic_load(&cdp->cpu_stat.irq_ex_cnt, relaxed) : 0;
		if (sm8750_guard_cpu_quiet(irqs, &sm8750_guard_irqs[cpu], &sm8750_guard_quiet[cpu], sm8750_guard_poked[cpu], up) && stuck < 0) {
			stuck = cpu;
		}
		sm8750_guard_poked[cpu] = up && cpu_signal(cdp, SIGPnop, NULL, NULL) == KERN_SUCCESS;
	}
	enable_preemption();
	return stuck;
}

static void
sm8750_guard_healthy(uint64_t now)
{
	sm8750_guard_decided_ns = now;
	sm8750_guard_state = SM8750_GUARD_HEALTHY;
	if (sm8750_guard_keep_reason) {
		printf("erhai-boot-guard: healthy after %u s, restart reason stays bootloader (erhai-reset-to)\n", sm8750_guard_secs);
	} else if (!sm8750_restart_guard_enter(&sm8750_restart_word)) {
		/* k27 0069: a restart has begun; its reason (bootloader for "reset fastboot") must survive until the reset */
		printf("erhai-boot-guard: healthy after %u s, but a restart began at %llu ms (%s): the restart reason is left as it is\n",
		    sm8750_guard_secs, sm8750_restart_ns / NSEC_PER_MSEC, sm8750_restart_who);
	} else {
		int err = sm8750_set_restart_reason(0, "erhai-boot-guard");
		sm8750_restart_guard_leave(&sm8750_restart_word);
		sm8750_guard_reason_err = err;
		if (err == 0) {
			sm8750_guard_reason = 0;
			printf("erhai-boot-guard: healthy after %u s, restart reason normal\n", sm8750_guard_secs);
		} else {
			printf("erhai-boot-guard: healthy after %u s, but the restart reason write failed (%d): it stays %s\n",
			    sm8750_guard_secs, err, sm8750_guard_reason_name(sm8750_guard_reason));
		}
	}
	sm8750_guard_log();
}

/*
 * reboot(2) has begun (bsd/kern/kern_shutdown.c reboot_kernel, once system_inshutdown is set): userland is torn down and nobody is
 * left to finish it but the kernel. If the armed boot guard holds bootloader until its health decision, an orderly restart or
 * power-off restores the restart reason to normal (after the milestone exec, never for RB_PANIC or erhai-reset-to=bootloader)
 * before starting the sm8750-reboot-grace watchdog deadline.
 */
void
sm8750_reboot_begin(int halt, int panic)
{
	erhai_reset_cause_set(panic ? ERHAI_RESET_PANIC : halt ? ERHAI_RESET_POWER_OFF : ERHAI_RESET_RESTART);
	const uint64_t now = sm8750_guard_uptime_ns();
	const uint64_t milestone = os_atomic_load(&sm8750_guard_milestone_ns, relaxed);
	const char *why = NULL;
	int err;

	switch (sm8750_orderly_decide(sm8750_guard_state == SM8750_GUARD_ARMED,
	    sm8750_guard_keep_reason, sm8750_guard_need_exec, milestone,
	    panic != 0, sm8750_guard_reason)) {
	case SM8750_ORDERLY_NONE:
	case SM8750_ORDERLY_ALREADY_NORMAL:
		sm8750_restart_begin("reboot(2)", 0);
		break;
	case SM8750_ORDERLY_NORMAL:
		if (!sm8750_orderly_claim(&sm8750_restart_word)) {
			printf("erhai-boot-guard: an orderly %s (reboot(2)) at %llu ms, but a restart began (%s) or a guard write "
			    "is in flight: the restart reason is left as it is\n",
			    halt ? "power-off" : "restart", now / NSEC_PER_MSEC, sm8750_restart_who);
			sm8750_restart_begin("reboot(2)", 0);
			break;
		}
		sm8750_restart_ns = now;
		sm8750_restart_who = "reboot(2)";
		err = sm8750_set_restart_reason(0, "erhai-boot-guard");
		sm8750_orderly_release(&sm8750_restart_word);
		sm8750_guard_reason_err = err;
		if (err == 0) {
			sm8750_guard_reason = 0;
		}
		sm8750_guard_decided_ns = now;
		sm8750_guard_state = SM8750_GUARD_HEALTHY;
		if (err == 0) {
			printf("erhai-boot-guard: an orderly %s (reboot(2)) at %llu ms after the exec of %s: restart reason normal\n",
			    halt ? "power-off" : "restart",
			    milestone != 0 ? (now - milestone) / NSEC_PER_MSEC : now / NSEC_PER_MSEC,
			    milestone != 0 ? sm8750_guard_exec_name : "nothing (uptime)");
		} else {
			printf("erhai-boot-guard: an orderly %s (reboot(2)): the restart reason write failed (%d): it stays %s\n",
			    halt ? "power-off" : "restart", err, sm8750_guard_reason_name(sm8750_guard_reason));
		}
		break;
	case SM8750_ORDERLY_PANIC:
		why = "RB_PANIC";
		break;
	case SM8750_ORDERLY_KEEP:
		why = "erhai-reset-to";
		break;
	default:
		why = "no exec of the milestone yet";
		break;
	}
	if (why != NULL) {
		printf("erhai-boot-guard: an orderly %s (reboot(2)) at %llu ms: %s, the restart reason stays %s\n",
		    halt ? "power-off" : "restart", now / NSEC_PER_MSEC, why,
		    sm8750_guard_reason_name(sm8750_guard_reason));
		sm8750_restart_begin("reboot(2)", 0);
	}
	sm8750_reboot_halt = halt != 0;
	sm8750_reboot_ns = now;
	printf("erhai-boot-guard: reboot(2) began at %llu ms (%s): if it has not ended in %u s the armed guard ends it\n",
	    sm8750_reboot_ns / NSEC_PER_MSEC, sm8750_reboot_halt ? "power-off" : "restart", sm8750_reboot_grace_s);
}

static void
sm8750_guard_tick(thread_call_param_t p0 __unused, thread_call_param_t p1 __unused)
{
	const uint64_t now = sm8750_guard_uptime_ns(), deadline = (uint64_t)sm8750_guard_secs * NSEC_PER_SEC;
	const char *into = sm8750_guard_reason == 2 ? "ABL fastboot" : "the installed system";
	if (sm8750_guard_last_ns != 0 && now - sm8750_guard_last_ns > sm8750_guard_max_gap_ns) {
		sm8750_guard_max_gap_ns = now - sm8750_guard_last_ns;
	}
	sm8750_guard_last_ns = now;
	const uint64_t mark = console_pstore_mark();
	if (sm8750_reboot_ns != 0 && !sm8750_guard_silent && now - sm8750_reboot_ns > (uint64_t)sm8750_reboot_grace_s * NSEC_PER_SEC) {
		sm8750_guard_silent = true;
		printf("erhai-boot-guard: reboot(2) began %llu s ago and has not ended: PSCI %s now; no more pings\n",
		    (now - sm8750_reboot_ns) / NSEC_PER_SEC, sm8750_reboot_halt ? "SYSTEM_OFF" : "SYSTEM_RESET");
		erhai_reset_cause_set(ERHAI_RESET_GUARD_HALT);
		erhai_reset_console_keep(mark);
		delay(200000);
		(void)sm8750_psci_call(sm8750_reboot_halt ? SM8750_PSCI_SYSTEM_OFF : SM8750_PSCI_SYSTEM_RESET);
		return;   /* still here: the watchdog bites within 32 s */
	}
	if (sm8750_guard_cpus && !sm8750_guard_silent) {
		int stuck = sm8750_guard_check_cpus();
		if (stuck >= 0) {
			sm8750_guard_stuck = stuck;
			sm8750_guard_silent = true;
			printf("erhai-boot-guard: CPU %d took no interrupt across %u ticks (a nop IPI each): hung; no more pings, PSCI reset "
			    "into %s\n", stuck, SM8750_GUARD_QUIET_TICKS, into);
			uint32_t quiet = 0;
			for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
				quiet |= sm8750_guard_quiet[cpu] >= SM8750_GUARD_QUIET_TICKS ? 1u << cpu : 0;
			}
			sm8750_stuck_dump("erhai-boot-guard", quiet, false);
			erhai_reset_cause_set(ERHAI_RESET_GUARD_CPU);
			erhai_reset_console_keep(mark);
			delay(200000);
			sm8750_psci_reset();
			return;   /* still here: no more pings, the watchdog bites within 32 s */
		}
	}
	switch (sm8750_guard_decide(sm8750_guard_state, now, deadline, os_atomic_load(&sm8750_guard_milestone_ns, relaxed),
	    sm8750_guard_need_exec)) {
	case SM8750_GUARD_GO_HEALTHY:
		sm8750_guard_healthy(now);
		break;
	case SM8750_GUARD_GO_FAILED:
		sm8750_guard_decided_ns = now;
		sm8750_guard_state = SM8750_GUARD_FAILED;
		sm8750_guard_silent = true;
		printf("erhai-boot-guard: not healthy after %u s (no exec of %s yet): PSCI reset into %s\n", sm8750_guard_secs,
		    sm8750_guard_exec_name, into);
		sm8750_guard_log();
		erhai_reset_cause_set(ERHAI_RESET_GUARD);
		erhai_reset_console_keep(mark);
		delay(200000);
		sm8750_psci_reset();
		return;   /* still here: no more pings, the watchdog bites within 32 s */
	default:
		break;
	}
	if (sm8750_guard_ping && !sm8750_guard_silent && sm8750_watchdog_enabled()) {
		sm8750_watchdog_ping();
		sm8750_guard_pings++;
	}
	uint64_t next = sm8750_guard_next(sm8750_guard_state, now, deadline, (uint64_t)SM8750_GUARD_PERIOD_S * NSEC_PER_SEC), delta;
	nanoseconds_to_absolutetime(next - now, &delta);
	thread_call_enter_delayed(sm8750_guard_call, mach_absolute_time() + delta);
}

/* erhai-boot-guard-test=hang-at=N: what a hang is to the watchdog, on every CPU (cpu_broadcast_xcall, this one too). */
__attribute__((noreturn))
static void
sm8750_guard_spin(void *arg __unused)
{
	(void)ml_set_interrupts_enabled(FALSE);
	for (;;) {
		__builtin_arm_wfe();
	}
}

static void
sm8750_guard_hang(thread_call_param_t p0 __unused, thread_call_param_t p1 __unused)
{
	if (!sm8750_watchdog_enabled()) {
		printf("erhai-boot-guard: test: the watchdog is off, so no CPU is stopped (nothing would reset the tablet)\n");
		return;
	}
	sm8750_guard_silent = true;
	printf("erhai-boot-guard: test: every CPU stops now with interrupts masked (erhai-boot-guard-test=hang-at=%u): the watchdog "
	    "resets into %s within 32 s\n", sm8750_guard_hang_at, sm8750_guard_reason == 2 ? "ABL fastboot" : "the installed system");
	delay(300000);
	(void)cpu_broadcast_xcall(&sm8750_guard_spin_sync, TRUE, sm8750_guard_spin, &sm8750_guard_spin_sync);
	sm8750_guard_spin(NULL);
}

static void
erhai_boot_guard_init(void)
{
	uint32_t secs = 0, ping = 1, cpus = 1, reset_after = 0;
	PE_parse_boot_argn("sm8750-reboot-grace", &sm8750_reboot_grace_s, sizeof(sm8750_reboot_grace_s));
	if (!PE_parse_boot_argn("erhai-boot-guard", &secs, sizeof(secs)) || secs == 0) {
		return;
	}
	sm8750_guard_secs = secs;
	if (PE_parse_boot_argn("erhai-reset-after", &reset_after, sizeof(reset_after)) && reset_after != 0) {
		sm8750_guard_state = SM8750_GUARD_DEFERRED;
		sm8750_guard_reset_after = reset_after;
		printf("erhai-boot-guard: erhai-reset-after=%u owns the watchdog and the restart reason: the guard stays off\n", reset_after);
		return;
	}
	if (ml_psci_conduit != ML_PSCI_CONDUIT_SMC) {
		sm8750_guard_state = SM8750_GUARD_NOT_NATIVE;
		printf("erhai-boot-guard: PSCI is not through SMC (ADT /psci): native only, the guard stays off\n");
		return;
	}
	PE_parse_boot_argn("erhai-boot-guard-ping", &ping, sizeof(ping));
	PE_parse_boot_argn("erhai-boot-guard-cpus", &cpus, sizeof(cpus));
	sm8750_guard_ping = ping != 0;
	sm8750_guard_cpus = cpus != 0;
	char name[SM8750_GUARD_COMLEN + 1] = "";
	if (PE_parse_boot_arg_str("erhai-boot-guard-exec", name, (int)sizeof(name))) {
		strlcpy(sm8750_guard_exec_name, name, sizeof(sm8750_guard_exec_name));
	}
	char to[16] = "";
	PE_parse_boot_arg_str("erhai-reset-to", to, (int)sizeof(to));
	sm8750_guard_keep_reason = strcmp(to, "bootloader") == 0;
	/* A one-time OS selector already provides the fallback to the installed OS. */
	const uint8_t initial_reason = strcmp(to, "normal") == 0 ? 0 : 2;
	char test[32] = "";
	if (PE_parse_boot_arg_str("erhai-boot-guard-test", test, (int)sizeof(test)) &&
	    sm8750_guard_parse_test(test, &sm8750_guard_hang_at) != 0) {
		printf("erhai-boot-guard: erhai-boot-guard-test=%s is not hang-at=N (N 1..86400 s): no test\n", test);
	}
	int err = sm8750_set_restart_reason(initial_reason, "erhai-boot-guard");
	sm8750_guard_reason_err = err;
	if (err == 0) {
		sm8750_guard_reason = initial_reason;
	} else {
		printf("erhai-boot-guard: the restart reason write failed (%d): a hang in the boot restarts the installed system\n", err);
	}
	const bool wdt = sm8750_watchdog_hold(SM8750_WDT_GUARD);
	sm8750_guard_call = thread_call_allocate_with_options(sm8750_guard_tick, NULL, THREAD_CALL_PRIORITY_KERNEL_HIGH,
	    THREAD_CALL_OPTIONS_ONCE);
	sm8750_guard_need_exec = !sm8750_guard_exec_none(sm8750_guard_exec_name);
	sm8750_guard_state = SM8750_GUARD_ARMED;
	printf("erhai-boot-guard: armed: restart reason %s until healthy, Gunyah watchdog %s, CPU check %s; health at %u s: %s%s, "
	    "else a PSCI reset into %s\n", sm8750_guard_reason_name(sm8750_guard_reason),
	    wdt ? (sm8750_guard_ping ? "armed (32 s bite), pinged every 10 s" : "armed (32 s bite)") : "not available",
	    sm8750_guard_cpus ? "on" : "off", secs, sm8750_guard_need_exec ? "the exec of " : "the uptime alone",
	    sm8750_guard_need_exec ? sm8750_guard_exec_name : "", sm8750_guard_reason_name(sm8750_guard_reason));
	if (wdt && !sm8750_guard_ping) {
		printf("erhai-boot-guard: test: no pings (erhai-boot-guard-ping=0): the watchdog bites about 32 s from now, into %s\n",
		    sm8750_guard_reason == 2 ? "ABL fastboot" : "the installed system");
	}
	if (sm8750_guard_hang_at != 0) {
		sm8750_guard_test_call = thread_call_allocate_with_options(sm8750_guard_hang, NULL, THREAD_CALL_PRIORITY_KERNEL_HIGH,
		    THREAD_CALL_OPTIONS_ONCE);
		uint64_t now = sm8750_guard_uptime_ns(), when = (uint64_t)sm8750_guard_hang_at * NSEC_PER_SEC, delta;
		nanoseconds_to_absolutetime(when > now ? when - now : 0, &delta);
		thread_call_enter_delayed(sm8750_guard_test_call, mach_absolute_time() + delta);
		printf("erhai-boot-guard: test: every CPU stops at %u s (erhai-boot-guard-test), %s the health decision\n",
		    sm8750_guard_hang_at, sm8750_guard_hang_at < secs ? "before" : "after");
	}
	sm8750_guard_tick(NULL, NULL);
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, erhai_boot_guard_init);

/*
 * k27 0060: sm8750-rtc=1: the calendar starts from the PMIC RTC (UniXNU-piano docs/drivers/rtc.md). XNU sets the calendar once,
 * in clock_initialize_calendar() at bsd_init, from PEGetUTCTimeOfDay(). The platform expert here (ArmDTPlatform, an
 * IODTPlatformExpert) has no clock and answers 0, so the calendar starts at 1970 and only the OS image's settime.sh moves it,
 * to droidvm-utc (when the boot image was built). PEGetUTCTimeOfDay now asks sm8750_rtc_calendar() when the platform answered
 * 0: the RTC_RW counter of the PMK8550 (SID 0, PPID 0x061: EN_CTL +0x46 bit 7, the count at RDATA +0x48, 4 bytes LE), read
 * through EE 0's observer channel like 0057's reads, plus an offset: sm8750-rtc-offset=N when given (UTC - count, measured
 * once against a reference clock), else the 4-byte LE cell at 0x72 of the SID 0 SDAM (PPID 0x071), where Linux's
 * rtc-pm8xxx keeps it in Ubuntu's DT (nvmem cell "offset"; the driver read as the specification only). A stopped counter,
 * a failed read or a sum outside [2026, 2100) leaves the answer at 0, and settime.sh then still sets droidvm-utc. The counter
 * is never written; PESetUTCTimeOfDay writes the offset cell (sm8750_rtc_set_calendar below). The arithmetic is sm8750_rtc.h
 * (UniXNU-piano package/Sm8750Power/PmicRtc.h, host-tested there).
 */
#include "sm8750_rtc.h"

static int sm8750_rtc_state;                /* 0 not tried, 1 ready, -1 off or failed */
static volatile uint32_t *sm8750_rtc_obsv;  /* EE 0's observer channels, 0x20 bytes an APID */
static int sm8750_rtc_apid = -1;
static uint32_t sm8750_rtc_offset;
static bool sm8750_rtc_logged;
static int sm8750_rtc_sdam_apid = -1;                /* the SDAM's APID when EE 0 owns it: only the owner's channel writes */
static volatile uint32_t *sm8750_rtc_sdam_chnl;      /* its read/write channel */
static uint8_t sm8750_rtc_sdam_cell = SM8750_RTC_SDAM_OFFSET;

/* The APID of a PPID; one owned by EE 0 wins over another (observer reads need no ownership). */
static int
sm8750_spmi_apid(volatile uint32_t *core, volatile uint32_t *cnfg, uint32_t count, uint32_t ppid, uint32_t *owner)
{
	int found = -1;
	for (uint32_t i = 0; i < count; i++) {
		uint32_t map = core[(0x2000 >> 2) + i];
		if (map == 0 || ((map >> 8) & 0xfff) != ppid) {
			continue;
		}
		uint32_t o = cnfg[i] & 7;
		if (found < 0 || (o == 0 && *owner != 0)) {
			found = (int)i;
			*owner = o;
		}
	}
	return found;
}

/* sm8750_rtc_read_fn: n (1..8) registers from reg of APID (uintptr_t)ctx, through its observer channel. */
static int
sm8750_rtc_spmi_read(void *ctx, uint8_t reg, uint8_t *value, unsigned n)
{
	volatile uint32_t *ch = sm8750_rtc_obsv + (0x20 >> 2) * (uintptr_t)ctx;
	if (n == 0 || n > 8) {
		return -1;
	}
	const boolean_t were = sm8750_spmi_take();
	ch[0] = (1u << 27) | ((uint32_t)reg << 4) | (n - 1);   /* extended read */
	if (!sm8750_spmi_wait(&ch[2])) {
		sm8750_spmi_give(were);
		return -1;
	}
	uint32_t lo = ch[6], hi = n > 4 ? ch[7] : 0;
	sm8750_spmi_give(were);
	for (unsigned b = 0; b < n; b++) {
		value[b] = (uint8_t)((b < 4 ? lo : hi) >> (8 * (b & 3)));
	}
	return 0;
}

static int
sm8750_rtc_setup(void)
{
	uint32_t on = 0;
	if (!PE_parse_boot_argn("sm8750-rtc", &on, sizeof(on)) || on != 1) {
		return -1;
	}
	volatile uint32_t *core = (volatile uint32_t *)ml_io_map(SPMI_CORE, 0x3000);
	volatile uint32_t *cnfg = (volatile uint32_t *)ml_io_map(SPMI_CNFG, 0x1000);
	if (core == NULL || cnfg == NULL) {
		printf("sm8750-rtc: the SPMI arbiter does not map: the calendar is not set from the RTC\n");
		return -1;
	}
	uint32_t version = core[0], count = core[1] & 0x7ff;
	if ((version >> 28) != 7 || count == 0 || count > 1024) {
		printf("sm8750-rtc: SPMI arbiter version %#x, %u APIDs: not v7, the calendar is not set from the RTC\n", version, count);
		return -1;
	}
	uint32_t rtc_owner = 8, sdam_owner = 8;
	int rtc = sm8750_spmi_apid(core, cnfg, count, SM8750_RTC_PPID, &rtc_owner);
	int sdam = sm8750_spmi_apid(core, cnfg, count, SM8750_RTC_SDAM_PPID, &sdam_owner);
	sm8750_rtc_obsv = (volatile uint32_t *)ml_io_map(SPMI_OBSV, 0x20 * 1024);
	if (rtc < 0 || sm8750_rtc_obsv == NULL) {
		printf("sm8750-rtc: %s: the calendar is not set from the RTC\n",
		    rtc < 0 ? "RTC_RW (PPID 0x061) is not in the arbiter's map" : "the observer channels do not map");
		return -1;
	}
	uint8_t en = 0;
	int en_read = sm8750_rtc_spmi_read((void *)(uintptr_t)rtc, SM8750_RTC_EN_CTL, &en, 1);
	if (en_read != 0 || !(en & SM8750_RTC_ENABLED)) {
		printf("sm8750-rtc: the RTC counter %s (EN_CTL %#x): the calendar is not set from it\n",
		    en_read != 0 ? "does not read" : "is stopped", en);
		return -1;
	}
	const char *source = "sm8750-rtc-offset";
	if (!PE_parse_boot_argn("sm8750-rtc-offset", &sm8750_rtc_offset, sizeof(sm8750_rtc_offset))) {
		uint8_t cell[4];
		uint32_t sdam_off = SM8750_RTC_SDAM_OFFSET;
		if (PE_parse_boot_argn("sm8750-rtc-sdam-offset", &sdam_off, sizeof(sdam_off)) && sdam_off > 0xfc) {
			sdam_off = SM8750_RTC_SDAM_OFFSET;
		}
		if (sdam < 0 || sm8750_rtc_spmi_read((void *)(uintptr_t)sdam, (uint8_t)sdam_off, cell, 4) != 0) {
			printf("sm8750-rtc: no sm8750-rtc-offset and the SDAM offset cell does not read: the calendar is not set from the RTC\n");
			return -1;
		}
		sm8750_rtc_offset = sm8750_rtc_le32(cell);
		source = "the SDAM cell";
		sm8750_rtc_sdam_cell = (uint8_t)sdam_off;
		if (sdam_owner == 0) {
			sm8750_rtc_sdam_chnl = (volatile uint32_t *)ml_io_map(SPMI_CHNL + 0x1000ULL * (uint32_t)sdam, 0x1000);
			sm8750_rtc_sdam_apid = sm8750_rtc_sdam_chnl != NULL ? sdam : -1;
		}
	}
	sm8750_rtc_apid = rtc;
	printf("sm8750-rtc: RTC_RW APID %d (owner EE %u), EN_CTL %#x, offset %u from %s; %s\n", rtc, rtc_owner, en, sm8750_rtc_offset,
	    source, sm8750_rtc_sdam_apid >= 0 ? "a time set from now on is kept in the SDAM cell" :
	    "a time set is not kept (the offset is not EE 0's SDAM cell)");
	return 0;
}

int sm8750_rtc_calendar(clock_sec_t *secs);

/* 0 and *secs = the RTC's UTC; -1 (and *secs untouched) when sm8750-rtc is not 1 or the RTC gives no date. */
int
sm8750_rtc_calendar(clock_sec_t *secs)
{
	if (sm8750_rtc_state == 0) {
		sm8750_rtc_state = sm8750_rtc_setup() == 0 ? 1 : -1;
	}
	if (sm8750_rtc_state != 1) {
		return -1;
	}
	uint32_t count = 0;
	if (sm8750_rtc_read_count(sm8750_rtc_spmi_read, (void *)(uintptr_t)sm8750_rtc_apid, &count) != 0) {
		printf("sm8750-rtc: the RDATA read failed\n");
		return -1;
	}
	uint32_t utc = sm8750_rtc_utc(count, sm8750_rtc_offset);
	struct sm8750_rtc_date d;
	sm8750_rtc_civil(utc, &d);
	bool dated = sm8750_rtc_plausible(utc) != 0;
	if (!sm8750_rtc_logged) {
		sm8750_rtc_logged = true;
		if (dated) {
			printf("sm8750-rtc: count %u + offset %u = %u, %04u-%02u-%02u %02u:%02u:%02u UTC: the calendar starts there\n",
			    count, sm8750_rtc_offset, utc, d.year, d.month, d.day, d.hour, d.minute, d.second);
		} else {
			printf("sm8750-rtc: count %u + offset %u = %u (year %u) is not a date: the calendar is not set from the RTC\n",
			    count, sm8750_rtc_offset, utc, d.year);
		}
	}
	if (!dated) {
		return -1;
	}
	*secs = utc;
	return 0;
}

int sm8750_rtc_set_calendar(clock_sec_t secs);

/*
 * The calendar was set (settimeofday, as timed's first step after the network comes): keep it the way Linux's rtc-pm8xxx keeps
 * a time without allow-set-time, by writing the offset cell (UTC - count, 4 bytes LE) and leaving the counter alone. The next
 * boot, of macOS or of Linux, then starts from this time without a network. Only with the SDAM cell as the offset's source,
 * only when EE 0 owns that SDAM (its channel is the one that writes), only a date in [2026, 2100); the cell is read back.
 */
int
sm8750_rtc_set_calendar(clock_sec_t secs)
{
	if (sm8750_rtc_state == 0) {
		sm8750_rtc_state = sm8750_rtc_setup() == 0 ? 1 : -1;
	}
	if (sm8750_rtc_state != 1 || sm8750_rtc_sdam_apid < 0 || secs >= SM8750_RTC_UTC_MAX || !sm8750_rtc_plausible((uint32_t)secs)) {
		return -1;
	}
	uint32_t count = 0;
	if (sm8750_rtc_read_count(sm8750_rtc_spmi_read, (void *)(uintptr_t)sm8750_rtc_apid, &count) != 0) {
		printf("sm8750-rtc: the time set is not kept: the RDATA read failed\n");
		return -1;
	}
	const uint32_t offset = (uint32_t)secs - count, was = sm8750_rtc_offset;
	if (offset == was) {
		return 0;
	}
	uint8_t back[4] = {0};
	const boolean_t were = sm8750_spmi_take();
	sm8750_rtc_sdam_chnl[4] = offset;                                               /* WDATA0, bytes 0..3 */
	sm8750_rtc_sdam_chnl[0] = (0u << 27) | ((uint32_t)sm8750_rtc_sdam_cell << 4) | 3; /* extended write, 4 bytes */
	const bool written = sm8750_spmi_wait(&sm8750_rtc_sdam_chnl[2]);
	sm8750_spmi_give(were);
	const bool read = written && sm8750_rtc_spmi_read((void *)(uintptr_t)sm8750_rtc_sdam_apid, sm8750_rtc_sdam_cell, back, 4) == 0;
	const bool kept = read && sm8750_rtc_le32(back) == offset;
	if (kept) {
		sm8750_rtc_offset = offset;
	}
	struct sm8750_rtc_date d;
	sm8750_rtc_civil((uint32_t)secs, &d);
	printf("sm8750-rtc: the calendar set to %04u-%02u-%02u %02u:%02u:%02u UTC: offset %u -> %u in the SDAM cell %#x (APID %d): %s\n",
	    d.year, d.month, d.day, d.hour, d.minute, d.second, was, offset, sm8750_rtc_sdam_cell, sm8750_rtc_sdam_apid,
	    kept ? "kept" : !written ? "the write failed" : !read ? "the read-back failed" : "the read-back differs");
	return kept ? 0 : -1;
}
#endif /* defined(XNU_VM_GUEST) */

/*
 * k27 0068: erhai-halt-trace=1. Markers on the halt/restart path ("erhai-halt: ..." on the console, so the pstore mailbox keeps
 * them): PEHaltRestart's entry and exit, each phase of IOPMrootDomain::handlePlatformHaltRestart, every priority client and
 * halt/restart platform action with its return, the IOPM quiesce request and every request that blocks it (attach and retire),
 * the platform's haltRestart, here the PSCI call and its result if it returns; at the 30 s timeout the phase that did not end.
 * Off by default: nothing changes.
 */
TUNABLE(uint32_t, erhai_halt_trace, "erhai-halt-trace", 0);

__attribute__((noreturn))
void
halt_all_cpus(boolean_t reboot)
{
	if (reboot) {
		printf("MACH Reboot\n");
		PEHaltRestart(kPERestartCPU);
	} else {
		printf("CPU halted\n");
		PEHaltRestart(kPEHaltCPU);
	}
#if defined(XNU_VM_GUEST)
	/*
	 * The piano's k27 ends here: PSCI SYSTEM_RESET or SYSTEM_OFF through the conduit the ADT's /psci method names
	 * (ml_read_psci_conduit), the one ArmCpu's CPU_ON uses too. In the VM that is "hvc" (crosvm's FDT): Gunyah ends the VM
	 * and crosvm exits (or restarts it), where the platform expert has no power-off of its own and its reset went through
	 * SMC, which Gunyah does not route to PSCI. Natively (the HLOS at EL1) it is "smc", the firmware's PSCI.
	 */
	{
		if (erhai_halt_trace) {
			printf("erhai-halt: PSCI %s (0x%x) through %s\n", reboot ? "SYSTEM_RESET" : "SYSTEM_OFF", reboot ? 0x84000009U : 0x84000008U,
			    ml_psci_conduit == ML_PSCI_CONDUIT_SMC ? "smc" : "hvc");
			__builtin_arm_dsb(0xf);
		}
		register uint64_t x0 __asm__("x0") = reboot ? 0x84000009ULL : 0x84000008ULL;
		if (ml_psci_conduit == ML_PSCI_CONDUIT_SMC) {
			__asm__ volatile ("smc #0" : "+r"(x0) : : "x1", "x2", "x3", "memory");
		} else {
			__asm__ volatile ("hvc #0" : "+r"(x0) : : "x1", "x2", "x3", "memory");
		}
		if (erhai_halt_trace) {
			printf("erhai-halt: PSCI %s returned %d\n", reboot ? "SYSTEM_RESET" : "SYSTEM_OFF", (int32_t)x0);
			__builtin_arm_dsb(0xf);
		}
	}
#endif
	while (1) {
		;
	}
}

__attribute__((noreturn))
void
halt_cpu(void)
{
	halt_all_cpus(FALSE);
}

/*
 *	Routine:        machine_signal_idle
 *	Function:
 */
void
machine_signal_idle(
	processor_t processor)
{
	cpu_signal(processor_to_cpu_datap(processor), SIGPnop, (void *)NULL, (void *)NULL);
	KDBG_RELEASE(MACHDBG_CODE(DBG_MACH_SCHED, MACH_REMOTE_AST), processor->cpu_id, 0 /* nop */);
}

void
machine_signal_idle_deferred(
	processor_t processor)
{
	cpu_signal_deferred(processor_to_cpu_datap(processor), SIGPdeferred);
	KERNEL_DEBUG_CONSTANT_IST(KDEBUG_TRACE, MACHDBG_CODE(DBG_MACH_SCHED, MACH_REMOTE_DEFERRED_AST), processor->cpu_id, 0 /* nop */, 0, 0, 0);
}

void
machine_signal_idle_cancel(
	processor_t processor)
{
	cpu_signal_cancel(processor_to_cpu_datap(processor), SIGPdeferred);
	KERNEL_DEBUG_CONSTANT_IST(KDEBUG_TRACE, MACHDBG_CODE(DBG_MACH_SCHED, MACH_REMOTE_CANCEL_AST), processor->cpu_id, 0 /* nop */, 0, 0, 0);
}

/*
 *	Routine:        ml_install_interrupt_handler
 *	Function:	Initialize Interrupt Handler
 */
void
ml_install_interrupt_handler(
	void *nub,
	int source,
	void *target,
	IOInterruptHandler handler,
	void *refCon)
{
	cpu_data_t     *cpu_data_ptr;
	boolean_t       current_state;

	current_state = ml_set_interrupts_enabled(FALSE);
	cpu_data_ptr = getCpuDatap();

	cpu_data_ptr->interrupt_nub = nub;
	cpu_data_ptr->interrupt_source = source;
	cpu_data_ptr->interrupt_target = target;
	cpu_data_ptr->interrupt_handler = handler;
	cpu_data_ptr->interrupt_refCon = refCon;

	(void) ml_set_interrupts_enabled(current_state);
}

/*
 *	Routine:        ml_init_interrupt
 *	Function:	Initialize Interrupts
 */
void
ml_init_interrupt(void)
{
#if defined(HAS_IPI)
	/*
	 * ml_init_interrupt will get called once for each CPU, but this is redundant
	 * because there is only one global copy of the register for skye. do it only
	 * on the bootstrap cpu
	 */
	if (getCpuDatap()->cluster_master) {
		ml_cpu_signal_deferred_adjust_timer(deferred_ipi_timer_ns);
	}
#endif
}

/*
 *	Routine:        ml_init_timebase
 *	Function:	register and setup Timebase, Decremeter services
 */
void
ml_init_timebase(
	void            *args,
	tbd_ops_t       tbd_funcs,
	vm_offset_t     int_address,
	vm_offset_t     int_value __unused)
{
	cpu_data_t     *cpu_data_ptr;

	cpu_data_ptr = (cpu_data_t *)args;

	if ((cpu_data_ptr == &BootCpuData)
	    && (rtclock_timebase_func.tbd_fiq_handler == (void *)NULL)) {
		rtclock_timebase_func = *tbd_funcs;
		rtclock_timebase_addr = int_address;
	}
}

#define ML_READPROP_MANDATORY UINT64_MAX

static uint64_t
ml_readprop(const DTEntry entry, const char *propertyName, uint64_t default_value)
{
	void const *prop;
	unsigned int propSize;

	if (SecureDTGetProperty(entry, propertyName, &prop, &propSize) == kSuccess) {
		if (propSize == sizeof(uint8_t)) {
			return *((uint8_t const *)prop);
		} else if (propSize == sizeof(uint16_t)) {
			return *((uint16_t const *)prop);
		} else if (propSize == sizeof(uint32_t)) {
			return *((uint32_t const *)prop);
		} else if (propSize == sizeof(uint64_t)) {
			return *((uint64_t const *)prop);
		} else {
			panic("CPU property '%s' has bad size %u", propertyName, propSize);
		}
	} else {
		if (default_value == ML_READPROP_MANDATORY) {
			panic("Missing mandatory property '%s'", propertyName);
		}
		return default_value;
	}
}

static boolean_t
ml_read_reg_range(const DTEntry entry, const char *propertyName, uint64_t *pa_ptr, uint64_t *len_ptr)
{
	uint64_t const *prop;
	unsigned int propSize;

	if (SecureDTGetProperty(entry, propertyName, (void const **)&prop, &propSize) != kSuccess) {
		return FALSE;
	}

	if (propSize != sizeof(uint64_t) * 2) {
		panic("Wrong property size for %s", propertyName);
	}

	*pa_ptr = prop[0];
	*len_ptr = prop[1];
	return TRUE;
}

static boolean_t
ml_is_boot_cpu(const DTEntry entry)
{
	void const *prop;
	unsigned int propSize;

	if (SecureDTGetProperty(entry, "state", &prop, &propSize) != kSuccess) {
		panic("unable to retrieve state for cpu");
	}

	if (strncmp((char const *)prop, "running", propSize) == 0) {
		return TRUE;
	} else {
		return FALSE;
	}
}

static void
ml_cluster_power_override(unsigned int *flag)
{
#if XNU_CLUSTER_POWER_DOWN
	/*
	 * Old method (H14/H15): enable CPD in the kernel build
	 * For H16+, *flag may have be set to 1 through EDT
	 */
	*flag = 1;
#endif

	/*
	 * If a boot-arg is set that allows threads to be bound
	 * to a cpu or cluster, cluster_power_down must
	 * default to false.
	 */
#ifdef CONFIG_XNUPOST
	uint64_t kernel_post = 0;
	PE_parse_boot_argn("kernPOST", &kernel_post, sizeof(kernel_post));
	if (kernel_post != 0) {
		*flag = 0;
	}
#endif
	if (PE_parse_boot_argn("enable_skstb", NULL, 0)) {
		*flag = 0;
	}
	if (PE_parse_boot_argn("enable_skstsct", NULL, 0)) {
		*flag = 0;
	}

	/* Always let the user manually override, even if it's unsupported */
	PE_parse_boot_argn("cluster_power", flag, sizeof(*flag));
}


static void
ml_read_chip_revision(unsigned int *rev __unused)
{
	// The CPU_VERSION_* macros are only defined on APPLE_ARM64_ARCH_FAMILY builds
#ifdef APPLE_ARM64_ARCH_FAMILY
	DTEntry         entryP;

	if ((SecureDTFindEntry("name", "arm-io", &entryP) == kSuccess)) {
		*rev = (unsigned int)ml_readprop(entryP, "chip-revision", CPU_VERSION_UNKNOWN);
	} else {
		*rev = CPU_VERSION_UNKNOWN;
	}
#endif
}

void
ml_parse_cpu_topology(void)
{
	DTEntry entry, child __unused;
	OpaqueDTEntryIterator iter;
	uint32_t cpu_boot_arg = MAX_CPUS;
	uint64_t cpumask_boot_arg = ULLONG_MAX;
	int err;

	int64_t cluster_phys_to_logical[MAX_CPU_CLUSTER_PHY_ID + 1];
	int64_t cluster_max_cpu_phys_id[MAX_CPU_CLUSTER_PHY_ID + 1];
	const boolean_t cpus_boot_arg_present = PE_parse_boot_argn("cpus", &cpu_boot_arg, sizeof(cpu_boot_arg));
	const boolean_t cpumask_boot_arg_present = PE_parse_boot_argn("cpumask", &cpumask_boot_arg, sizeof(cpumask_boot_arg));

	// The cpus=N and cpumask=N boot args cannot be used simultaneously. Flag this
	// so that we trigger a panic later in the boot process, once serial is enabled.
	if (cpus_boot_arg_present && cpumask_boot_arg_present) {
		cpu_config_correct = false;
	}

	/* The scheduler makes some assumptions at compile time that may not be true
	 * if cpus=N or cpumask=N boot-args are present. */
	if (cpus_boot_arg_present || cpumask_boot_arg_present) {
		cpu_config_modified = true;
	}

	err = SecureDTLookupEntry(NULL, "/cpus", &entry);
	assert(err == kSuccess);

	err = SecureDTInitEntryIterator(entry, &iter);
	assert(err == kSuccess);

	for (int i = 0; i <= MAX_CPU_CLUSTER_PHY_ID; i++) {
		cluster_offsets[i] = -1;
		cluster_phys_to_logical[i] = -1;
		cluster_max_cpu_phys_id[i] = 0;
	}

	while (kSuccess == SecureDTIterateEntries(&iter, &child)) {
		boolean_t is_boot_cpu = ml_is_boot_cpu(child);
		boolean_t cpu_enabled = cpumask_boot_arg & 1;
		cpumask_boot_arg >>= 1;

		// Boot CPU disabled in cpumask. Flag this so that we trigger a panic
		// later in the boot process, once serial is enabled.
		if (is_boot_cpu && !cpu_enabled) {
			cpu_config_correct = false;
		}

		// Ignore this CPU if it has been disabled by the cpumask= boot-arg.
		if (!is_boot_cpu && !cpu_enabled) {
			continue;
		}

		// If the number of CPUs is constrained by the cpus= boot-arg, and the boot CPU hasn't
		// been added to the topology struct yet, and we only have one slot left, then skip
		// every other non-boot CPU in order to leave room for the boot CPU.
		//
		// e.g. if the boot-args say "cpus=3" and CPU4 is the boot CPU, then the cpus[]
		// array will list CPU0, CPU1, and CPU4.  CPU2-CPU3 and CPU5-CPUn will be omitted.
		if (topology_info.num_cpus >= (cpu_boot_arg - 1) && topology_info.boot_cpu == NULL && !is_boot_cpu) {
			continue;
		}
		if (topology_info.num_cpus >= cpu_boot_arg) {
			break;
		}

		ml_topology_cpu_t *cpu = &topology_info.cpus[topology_info.num_cpus];

		cpu->cpu_id = topology_info.num_cpus++;
		assert(cpu->cpu_id < MAX_CPUS);
		topology_info.max_cpu_id = MAX(topology_info.max_cpu_id, cpu->cpu_id);

		cpu->die_id = (int)ml_readprop(child, "die-id", 0);
		topology_info.max_die_id = MAX(topology_info.max_die_id, cpu->die_id);

		cpu->phys_id = (uint32_t)ml_readprop(child, "reg", ML_READPROP_MANDATORY);

		cpu->l2_cache_size = (uint32_t)ml_readprop(child, "l2-cache-size", 0);
		cpu->l2_cache_id = (uint32_t)ml_readprop(child, "l2-cache-id", 0);
		cpu->l3_cache_size = (uint32_t)ml_readprop(child, "l3-cache-size", 0);
		cpu->l3_cache_id = (uint32_t)ml_readprop(child, "l3-cache-id", 0);

		ml_read_reg_range(child, "cpu-uttdbg-reg", &cpu->cpu_UTTDBG_pa, &cpu->cpu_UTTDBG_len);
		ml_read_reg_range(child, "cpu-impl-reg", &cpu->cpu_IMPL_pa, &cpu->cpu_IMPL_len);
		ml_read_reg_range(child, "coresight-reg", &cpu->coresight_pa, &cpu->coresight_len);
		cpu->cluster_type = CLUSTER_TYPE_SMP;

		int cluster_type = (int)ml_readprop(child, "cluster-type", 0);
		if (cluster_type == 'E') {
			cpu->cluster_type = CLUSTER_TYPE_E;
		} else if (cluster_type == 'M') {
			cpu->cluster_type = CLUSTER_TYPE_M;
		} else if (cluster_type == 'P') {
			cpu->cluster_type = CLUSTER_TYPE_P;
		}

		if (ml_readprop(child, "cluster-power-down", 0)) {
			topology_info.cluster_power_down = 1;
		}

		topology_info.cluster_type_num_cpus[cpu->cluster_type]++;

		/*
		 * Since we want to keep a linear cluster ID space, we cannot just rely
		 * on the value provided by EDT. Instead, use the MPIDR value to see if we have
		 * seen this exact cluster before. If so, then reuse that cluster ID for this CPU.
		 */
#if HAS_CLUSTER
		uint32_t phys_cluster_id = MPIDR_CLUSTER_ID(cpu->phys_id);
#else
		uint32_t phys_cluster_id = (cpu->cluster_type == CLUSTER_TYPE_P);
#endif
		assert(phys_cluster_id <= MAX_CPU_CLUSTER_PHY_ID);
		cpu->cluster_id = ((cluster_phys_to_logical[phys_cluster_id] == -1) ?
		    topology_info.num_clusters : cluster_phys_to_logical[phys_cluster_id]);

		assert(cpu->cluster_id < MAX_CPU_CLUSTERS);

		ml_topology_cluster_t *cluster = &topology_info.clusters[cpu->cluster_id];
		if (cluster->num_cpus == 0) {
			assert(topology_info.num_clusters < MAX_CPU_CLUSTERS);

			topology_info.num_clusters++;
			topology_info.max_cluster_id = MAX(topology_info.max_cluster_id, cpu->cluster_id);
			topology_info.cluster_types |= (1 << cpu->cluster_type);

			cluster->cluster_id = cpu->cluster_id;
			cluster->die_id = cpu->die_id;
			cluster->cluster_type = cpu->cluster_type;
			cluster->first_cpu_id = cpu->cpu_id;
			assert(cluster_phys_to_logical[phys_cluster_id] == -1);
			cluster_phys_to_logical[phys_cluster_id] = cpu->cluster_id;

			topology_info.cluster_type_num_clusters[cluster->cluster_type]++;

			// Since we don't have a per-cluster EDT node, this is repeated in each CPU node.
			// If we wind up with a bunch of these, we might want to create separate per-cluster
			// EDT nodes and have the CPU nodes reference them through a phandle.
			ml_read_reg_range(child, "acc-impl-reg", &cluster->acc_IMPL_pa, &cluster->acc_IMPL_len);
			ml_read_reg_range(child, "cpm-impl-reg", &cluster->cpm_IMPL_pa, &cluster->cpm_IMPL_len);
		}

#if HAS_CLUSTER
		if (MPIDR_CPU_ID(cpu->phys_id) > cluster_max_cpu_phys_id[phys_cluster_id]) {
			cluster_max_cpu_phys_id[phys_cluster_id] = MPIDR_CPU_ID(cpu->phys_id);
		}
#endif

		cpu->die_cluster_id = (int)ml_readprop(child, "die-cluster-id", MPIDR_CLUSTER_ID(cpu->phys_id));
		cluster->die_cluster_id = cpu->die_cluster_id;

		cpu->cluster_core_id = (int)ml_readprop(child, "cluster-core-id", MPIDR_CPU_ID(cpu->phys_id));

		cpu->cpu_pset_id = PSET_ID_INVALID; /* initialized by ml_bootstrap_processors() */

		cluster->num_cpus++;
		cluster->cpu_mask |= 1ULL << cpu->cpu_id;

		if (is_boot_cpu) {
			assert(topology_info.boot_cpu == NULL);
			topology_info.boot_cpu = cpu;
			topology_info.boot_cluster = cluster;
		}

#if CONFIG_SPTM
		sptm_register_cpu(cpu->phys_id);
#endif
	}

#if HAS_CLUSTER
	/*
	 * Build the cluster offset array, ensuring that the region reserved
	 * for each physical cluster contains enough entries to be indexed
	 * by the maximum physical CPU ID (AFF0) within the cluster.
	 */
	unsigned int cur_cluster_offset = 0;
	for (int i = 0; i <= MAX_CPU_CLUSTER_PHY_ID; i++) {
		if (cluster_phys_to_logical[i] != -1) {
			cluster_offsets[i] = cur_cluster_offset;
			cur_cluster_offset += (cluster_max_cpu_phys_id[i] + 1);
		}
	}
	assert(cur_cluster_offset <= MAX_CPUS);
#else
	/*
	 * For H10, there are really 2 physical clusters, but they are not separated
	 * into distinct ACCs.  AFF1 therefore always reports 0, and AFF0 numbering
	 * is linear across both clusters.   For the purpose of MPIDR_EL1-based indexing,
	 * treat H10 and earlier devices as though they contain a single cluster.
	 */
	cluster_offsets[0] = 0;
#endif
	assert(topology_info.boot_cpu != NULL);
	ml_read_chip_revision(&topology_info.chip_revision);
	ml_cluster_power_override(&topology_info.cluster_power_down);
#if defined(XNU_VM_GUEST)
	ml_read_psci_conduit();
#endif

	/*
	 * Set TPIDR_EL0 to indicate the correct cpu number & cluster id,
	 * as we may not be booting from cpu 0. Userspace will consume
	 * the current CPU number through this register. For non-boot
	 * cores, this is done in start.s (start_cpu) using the per-cpu
	 * data object.
	 */
	ml_topology_cpu_t *boot_cpu = topology_info.boot_cpu;
	uint64_t tpidr_el0 = ((boot_cpu->cpu_id << MACHDEP_TPIDR_CPUNUM_SHIFT) & MACHDEP_TPIDR_CPUNUM_MASK) | \
	    ((boot_cpu->cluster_id << MACHDEP_TPIDR_CLUSTERID_SHIFT) & MACHDEP_TPIDR_CLUSTERID_MASK);
	assert(((tpidr_el0 & MACHDEP_TPIDR_CPUNUM_MASK) >> MACHDEP_TPIDR_CPUNUM_SHIFT) == boot_cpu->cpu_id);
	assert(((tpidr_el0 & MACHDEP_TPIDR_CLUSTERID_MASK) >> MACHDEP_TPIDR_CLUSTERID_SHIFT) == boot_cpu->cluster_id);
	__builtin_arm_wsr64("TPIDR_EL0", tpidr_el0);

	__builtin_arm_wsr64("TPIDRRO_EL0", 0);
}

const ml_topology_info_t *
ml_get_topology_info(void)
{
	return &topology_info;
}

void
ml_map_cpu_pio(void)
{
	unsigned int i;

	for (i = 0; i < topology_info.num_cpus; i++) {
		ml_topology_cpu_t *cpu = &topology_info.cpus[i];
		if (cpu->cpu_IMPL_pa) {
			cpu->cpu_IMPL_regs = (vm_offset_t)ml_io_map(cpu->cpu_IMPL_pa, cpu->cpu_IMPL_len);
			cpu->coresight_regs = (vm_offset_t)ml_io_map(cpu->coresight_pa, cpu->coresight_len);
		}
		if (cpu->cpu_UTTDBG_pa) {
			cpu->cpu_UTTDBG_regs = (vm_offset_t)ml_io_map(cpu->cpu_UTTDBG_pa, cpu->cpu_UTTDBG_len);
		}
	}

	for (i = 0; i < topology_info.num_clusters; i++) {
		ml_topology_cluster_t *cluster = &topology_info.clusters[i];
		if (cluster->acc_IMPL_pa) {
			cluster->acc_IMPL_regs = (vm_offset_t)ml_io_map(cluster->acc_IMPL_pa, cluster->acc_IMPL_len);
		}
		if (cluster->cpm_IMPL_pa) {
			cluster->cpm_IMPL_regs = (vm_offset_t)ml_io_map(cluster->cpm_IMPL_pa, cluster->cpm_IMPL_len);
		}
	}
}

__mockable unsigned int
ml_get_cpu_count(void)
{
	return topology_info.num_cpus;
}

unsigned int
ml_get_cluster_count(void)
{
	return topology_info.num_clusters;
}

int
ml_get_boot_cpu_number(void)
{
	return topology_info.boot_cpu->cpu_id;
}

cluster_type_t
ml_get_boot_cluster_type(void)
{
	return topology_info.boot_cluster->cluster_type;
}

int
ml_get_cpu_number(uint32_t phys_id)
{
	/* SM8750 (piano natively): the two prime cores are MPIDR 0x10000/0x10100, cluster in Aff2; crosvm's vCPUs have Aff2 0. */
	phys_id &= MPIDR_AFF2_MASK | MPIDR_AFF1_MASK | MPIDR_AFF0_MASK;

	for (unsigned i = 0; i < topology_info.num_cpus; i++) {
		if (topology_info.cpus[i].phys_id == phys_id) {
			return i;
		}
	}

	return -1;
}

int
ml_get_cluster_number(uint32_t phys_id)
{
	int cpu_id = ml_get_cpu_number(phys_id);
	if (cpu_id < 0) {
		return -1;
	}

	ml_topology_cpu_t *cpu = &topology_info.cpus[cpu_id];

	return cpu->cluster_id;
}

unsigned int
ml_get_cpu_number_local(void)
{
	uint64_t mpidr_el1_value = 0;
	unsigned cpu_id;

	/* We identify the CPU based on the constant bits of MPIDR_EL1. */
	MRS(mpidr_el1_value, "MPIDR_EL1");
	cpu_id = ml_get_cpu_number((uint32_t)mpidr_el1_value);

	assert(cpu_id <= (unsigned int)ml_get_max_cpu_number());

	return cpu_id;
}

int
ml_get_cluster_number_local()
{
	uint64_t mpidr_el1_value = 0;
	unsigned cluster_id;

	/* We identify the cluster based on the constant bits of MPIDR_EL1. */
	MRS(mpidr_el1_value, "MPIDR_EL1");
	cluster_id = ml_get_cluster_number((uint32_t)mpidr_el1_value);

	assert(cluster_id <= (unsigned int)ml_get_max_cluster_number());

	return cluster_id;
}

int
ml_get_max_cpu_number(void)
{
	return topology_info.max_cpu_id;
}

int
ml_get_max_cluster_number(void)
{
	return topology_info.max_cluster_id;
}

unsigned int
ml_get_first_cpu_id(unsigned int cluster_id)
{
	return topology_info.clusters[cluster_id].first_cpu_id;
}

static_assert(MAX_CPUS <= 256, "MAX_CPUS must fit in _COMM_PAGE_CPU_TO_CLUSTER; Increase table size if needed");

void
ml_map_cpus_to_clusters(uint8_t *table)
{
	for (uint16_t cpu_id = 0; cpu_id < topology_info.num_cpus; cpu_id++) {
		*(table + cpu_id) = (uint8_t)(topology_info.cpus[cpu_id].cluster_id);
	}
}

/*
 * Return the die id of a cluster.
 */
unsigned int
ml_get_die_id(unsigned int cluster_id)
{
	/*
	 * The current implementation gets the die_id from the
	 * first CPU of the cluster.
	 * rdar://80917654 (Add the die_id field to the cluster topology info)
	 */
	unsigned int first_cpu = ml_get_first_cpu_id(cluster_id);
	return topology_info.cpus[first_cpu].die_id;
}

/*
 * Return the index of a cluster in its die.
 */
unsigned int
ml_get_die_cluster_id(unsigned int cluster_id)
{
	/*
	 * The current implementation gets the die_id from the
	 * first CPU of the cluster.
	 * rdar://80917654 (Add the die_id field to the cluster topology info)
	 */
	unsigned int first_cpu = ml_get_first_cpu_id(cluster_id);
	return topology_info.cpus[first_cpu].die_cluster_id;
}

/*
 * Return the highest die id of the system.
 */
unsigned int
ml_get_max_die_id(void)
{
	return topology_info.max_die_id;
}

void
ml_lockdown_init()
{
#if defined(KERNEL_INTEGRITY_KTRR) || defined(KERNEL_INTEGRITY_CTRR) || defined(KERNEL_INTEGRITY_PV_CTRR)
	rorgn_stash_range();
#endif
}

kern_return_t
ml_lockdown_handler_register(lockdown_handler_t f, void *this)
{
	if (!f) {
		return KERN_FAILURE;
	}

	assert(lockdown_done);
	f(this); // XXX: f this whole function

	return KERN_SUCCESS;
}

static mcache_flush_function mcache_flush_func;
static void* mcache_flush_service;
kern_return_t
ml_mcache_flush_callback_register(mcache_flush_function func, void *service)
{
	mcache_flush_service = service;
	mcache_flush_func = func;

	return KERN_SUCCESS;
}

kern_return_t
ml_mcache_flush(void)
{
	if (!mcache_flush_func) {
		panic("Cannot flush M$ with no flush callback registered");

		return KERN_FAILURE;
	} else {
		return mcache_flush_func(mcache_flush_service);
	}
}

kern_return_t ml_mem_fault_report_enable_register(void);
kern_return_t
ml_mem_fault_report_enable_register(void)
{
	return KERN_SUCCESS;
}

kern_return_t ml_amcc_error_inject_register(void);
kern_return_t
ml_amcc_error_inject_register(void)
{
	return KERN_SUCCESS;
}

kern_return_t ml_dcs_error_inject_register(void);
kern_return_t
ml_dcs_error_inject_register(void)
{
	return KERN_SUCCESS;
}


/* Initialize the percpu data and initialize processor structs. */
__startup_func
static void
ml_bootstrap_processors(void)
{
	assert(ml_get_interrupts_enabled() == false);
	for (unsigned cpu_id = 0; cpu_id < ml_get_cpu_count(); cpu_id++) {
		bool is_boot_cpu = (cpu_id == boot_cpu_id);
		cpu_data_t *this_cpu_datap;
		if (is_boot_cpu) {
			this_cpu_datap = &BootCpuData;
			/* initialized by arm_init() */
		} else {
			this_cpu_datap = cpu_data_alloc(false);
			cpu_data_init(this_cpu_datap);
		}
		this_cpu_datap->cpu_number = (unsigned short)cpu_id;
		if (is_boot_cpu) {
			/* cpu_data_register()'ed by arm_init(). */

			/* processor_init()'ed by processor_bootstrap(), but it skipped
			 * the SCHED(processor_init) callout. */
			SCHED(processor_init)(master_processor);
		} else {
			cpu_data_register(this_cpu_datap);
			assert((this_cpu_datap->cpu_number & MACHDEP_TPIDR_CPUNUM_MASK) == this_cpu_datap->cpu_number);

#if __AMP__
			/* AMP ARM platforms set the cpu_bitmask during pset initialization,
			 * so we can find the right pset for this processor. */
			processor_set_t pset = pset_find_for_cpu_id(cpu_id);
#else /* !__AMP__ */
			/* Non-AMP ARM platforms only support one pset. */
			processor_set_t pset = sched_boot_pset;
#endif /* __AMP__ */
			assert3p(pset, !=, PROCESSOR_SET_NULL);
			processor_t processor = PERCPU_GET_RELATIVE(processor, cpu_data, this_cpu_datap);
			processor_init(processor, cpu_id, pset);
		}
		topology_info.cpus[cpu_id].cpu_pset_id = processor_array[cpu_id]->processor_set->pset_id;
	}
}
STARTUP(SCHED, STARTUP_RANK_SECOND, ml_bootstrap_processors);

kern_return_t
ml_processor_register(ml_processor_info_t *in_processor_info,
    processor_t *processor_out, ipi_handler_t *ipi_handler_out,
    perfmon_interrupt_handler_func *pmi_handler_out)
{
	cpu_data_t *this_cpu_datap = cpu_datap(in_processor_info->log_id);
	assert3u(this_cpu_datap->cpu_number, ==, in_processor_info->log_id); /* from ml_bootstrap_processors() */

	boolean_t  is_boot_cpu     = (in_processor_info->log_id == ml_get_boot_cpu_number());
	static unsigned int reg_cpu_count = 0;

	if (in_processor_info->log_id > (uint32_t)ml_get_max_cpu_number()) {
		return KERN_FAILURE;
	}

	if ((unsigned)OSIncrementAtomic((SInt32*)&reg_cpu_count) >= topology_info.num_cpus) {
		return KERN_FAILURE;
	}

	assert(in_processor_info->log_id <= (uint32_t)ml_get_max_cpu_number());

	this_cpu_datap->cpu_id = in_processor_info->cpu_id;

	this_cpu_datap->cpu_idle_notify = in_processor_info->processor_idle;
	this_cpu_datap->cpu_cache_dispatch = (cache_dispatch_t)in_processor_info->platform_cache_dispatch;
	nanoseconds_to_absolutetime((uint64_t) in_processor_info->powergate_latency, &this_cpu_datap->cpu_idle_latency);
	this_cpu_datap->cpu_reset_assist = kvtophys(in_processor_info->powergate_stub_addr);

	this_cpu_datap->idle_timer_notify = in_processor_info->idle_timer;
	this_cpu_datap->idle_timer_refcon = in_processor_info->idle_timer_refcon;

	this_cpu_datap->platform_error_handler = in_processor_info->platform_error_handler;
	this_cpu_datap->cpu_regmap_paddr = in_processor_info->regmap_paddr;
	this_cpu_datap->cpu_phys_id = in_processor_info->phys_id;

#if defined(ARM64_BOARD_CONFIG_BCM2837) && __AMP__
	/* The virtual board's CPU driver registers every CPU with the boot CPU's cluster type; the device tree's is the CPU's own. */
	in_processor_info->cluster_type = topology_info.cpus[in_processor_info->log_id].cluster_type;
#endif
	this_cpu_datap->cpu_cluster_type = in_processor_info->cluster_type;
	this_cpu_datap->cpu_cluster_id = in_processor_info->cluster_id;
	this_cpu_datap->cpu_l2_id = in_processor_info->l2_cache_id;
	this_cpu_datap->cpu_l2_size = in_processor_info->l2_cache_size;
	this_cpu_datap->cpu_l3_id = in_processor_info->l3_cache_id;
	this_cpu_datap->cpu_l3_size = in_processor_info->l3_cache_size;

	/*
	 * Encode cpu_id, cluster_id to be stored in TPIDR_EL0 (see
	 * cswitch.s:set_thread_registers, start.s:start_cpu) for consumption
	 * by userspace.
	 */
	this_cpu_datap->cpu_tpidr_el0 = ((this_cpu_datap->cpu_number << MACHDEP_TPIDR_CPUNUM_SHIFT) & MACHDEP_TPIDR_CPUNUM_MASK) | \
	    ((this_cpu_datap->cpu_cluster_id << MACHDEP_TPIDR_CLUSTERID_SHIFT) & MACHDEP_TPIDR_CLUSTERID_MASK);
	assert(((this_cpu_datap->cpu_tpidr_el0 & MACHDEP_TPIDR_CPUNUM_MASK) >> MACHDEP_TPIDR_CPUNUM_SHIFT) == this_cpu_datap->cpu_number);
	assert(((this_cpu_datap->cpu_tpidr_el0 & MACHDEP_TPIDR_CLUSTERID_MASK) >> MACHDEP_TPIDR_CLUSTERID_SHIFT) == this_cpu_datap->cpu_cluster_id);

#if HAS_CLUSTER
	this_cpu_datap->cluster_master = !OSTestAndSet(this_cpu_datap->cpu_cluster_id, &cluster_initialized);
#else /* HAS_CLUSTER */
	this_cpu_datap->cluster_master = is_boot_cpu;
#endif /* HAS_CLUSTER */

	processor_t processor = PERCPU_GET_WITH_BASE(other_percpu_base(this_cpu_datap->cpu_number), processor);
	*processor_out = processor;
	if (!is_boot_cpu) {
		smr_cpu_init(*processor_out);
	}
	*ipi_handler_out = cpu_signal_handler;
#if CONFIG_CPU_COUNTERS
	cpc_cpu_transition(CPC_CPU_INIT, this_cpu_datap);

#if CPMU_AIC_PMI
	extern void cpc_cpmu_aic_pmi(cpu_id_t);
	*pmi_handler_out = cpc_cpmu_aic_pmi;
#else
	*pmi_handler_out = NULL;
#endif /* CPMU_AIC_PMI */
#else /* CONFIG_CPU_COUNTERS */
	*pmi_handler_out = NULL;
#endif /* !CONFIG_CPU_COUNTERS */
	if (in_processor_info->idle_tickle != (idle_tickle_t *) NULL) {
		*in_processor_info->idle_tickle = (idle_tickle_t) cpu_idle_tickle;
	}

#ifdef APPLEEVEREST
	/**
	 * H15 SoCs have PIO lockdown applied at early boot for secondary CPUs.
	 * Save PIO lock base addreses.
	 */
	const uint32_t log_id = in_processor_info->log_id;
	const unsigned int cluster_id = topology_info.cpus[log_id].cluster_id;
	this_cpu_datap->cpu_reg_paddr = topology_info.cpus[log_id].cpu_IMPL_pa;
	this_cpu_datap->acc_reg_paddr = topology_info.clusters[cluster_id].acc_IMPL_pa;
	this_cpu_datap->cpm_reg_paddr = topology_info.clusters[cluster_id].cpm_IMPL_pa;
#endif

#if HAS_MTE
	/*
	 * To avoid predictable allocation tags, we want to initialize
	 * RGSR_EL1.SEED as early as possible.  Unfortunately this happens
	 * too early during secondary CPU startup to safely use the
	 * corecrypto-backed PRNG.  So the primary CPU will generate
	 * the seeds on their behalf.
	 */
	if (!is_boot_cpu) {
		this_cpu_datap->mte_rgsr_el1_seed = arm_mte_random_rgsr_el1_seed();
	}
#endif

	if (!is_boot_cpu) {
		random_cpu_init(this_cpu_datap->cpu_number);
		// now let next CPU register itself
		OSIncrementAtomic((SInt32*)&real_ncpus);
	}

	os_atomic_or(&this_cpu_datap->cpu_flags, InitState, relaxed);

#if !USE_APPLEARMSMP
	/*
	 * AppleARMCPU's external processor_start call is now a no-op, so
	 * boot the processor directly when it's registered.
	 *
	 * It needs to be booted here for the boot processor to finish the
	 * subsequent registerInterrupt operations and unblock the other cores.
	 */
	processor_boot(processor);
#endif /* !USE_APPLEARMSMP */

	return KERN_SUCCESS;
}

void
ml_init_arm_debug_interface(
	void * in_cpu_datap,
	vm_offset_t virt_address)
{
	((cpu_data_t *)in_cpu_datap)->cpu_debug_interface_map = virt_address;
	do_debugid();
}

/*
 *	Routine:        init_ast_check
 *	Function:
 */
void
init_ast_check(
	__unused processor_t processor)
{
}

/*
 *	Routine:        cause_ast_check
 *	Function:
 */
void
cause_ast_check(
	processor_t processor)
{
	assert(processor != PROCESSOR_NULL);

	if (current_processor() != processor) {
		cpu_signal(processor_to_cpu_datap(processor), SIGPast, (void *)NULL, (void *)NULL);
		KDBG_RELEASE(MACHDBG_CODE(DBG_MACH_SCHED, MACH_REMOTE_AST), processor->cpu_id, 1 /* ast */);
	}
}

/*
 *	Routine:        cause_maintenance_ipi
 *	Function:
 */
void
cause_maintenance_ipi(int cpu)
{
	if (cpu != cpu_number()) {
		cpu_signal(CpuDataEntries[cpu].cpu_data_vaddr, SIGPMaintenance, NULL, NULL);
	}
}

extern uint32_t cpu_idle_count;

void
ml_get_power_state(boolean_t *icp, boolean_t *pidlep)
{
	*icp = ml_at_interrupt_context();
	*pidlep = (cpu_idle_count == real_ncpus);
}

/*
 *	Routine:        ml_cause_interrupt
 *	Function:	Generate a fake interrupt
 */
void
ml_cause_interrupt(void)
{
	return;                 /* BS_XXX */
}

/* Map memory map IO space */
vm_offset_t
ml_io_map(
	vm_offset_t phys_addr,
	vm_size_t size)
{
	return io_map(phys_addr, size, VM_WIMG_IO, VM_PROT_DEFAULT, false);
}

/* Map memory map IO space (with protections specified) */
vm_offset_t
ml_io_map_with_prot(
	vm_offset_t phys_addr,
	vm_size_t size,
	vm_prot_t prot)
{
	return io_map(phys_addr, size, VM_WIMG_IO, prot, false);
}

vm_offset_t
ml_io_map_unmappable(
	vm_offset_t             phys_addr,
	vm_size_t               size,
	unsigned int            flags)
{
	return io_map(phys_addr, size, flags, VM_PROT_DEFAULT, true);
}

vm_offset_t
ml_io_map_wcomb(
	vm_offset_t phys_addr,
	vm_size_t size)
{
	return io_map(phys_addr, size, VM_WIMG_WCOMB, VM_PROT_DEFAULT, false);
}

void
ml_io_unmap(vm_offset_t addr, vm_size_t sz)
{
	pmap_remove(kernel_pmap, addr, addr + sz);
	kmem_free(kernel_map, addr, sz);
}

vm_map_address_t
ml_map_high_window(
	vm_offset_t     phys_addr,
	vm_size_t       len)
{
	return pmap_map_high_window_bd(phys_addr, len, VM_PROT_READ | VM_PROT_WRITE);
}

vm_offset_t
ml_static_ptovirt(
	vm_offset_t paddr)
{
	return phystokv(paddr);
}

vm_offset_t
ml_static_slide(
	vm_offset_t vaddr)
{
	vm_offset_t slid_vaddr = 0;

#if CONFIG_SPTM
	if ((vaddr >= vm_sptm_offsets.unslid_base) && (vaddr < vm_sptm_offsets.unslid_top)) {
		slid_vaddr = vaddr + vm_sptm_offsets.slide;
	} else if ((vaddr >= vm_txm_offsets.unslid_base) && (vaddr < vm_txm_offsets.unslid_top)) {
		slid_vaddr = vaddr + vm_txm_offsets.slide;
	} else
#endif /* CONFIG_SPTM */
	{
		slid_vaddr = vaddr + vm_kernel_slide;
	}

	if (!VM_KERNEL_IS_SLID(slid_vaddr)) {
		/* This is only intended for use on static kernel addresses. */
		return 0;
	}

	return slid_vaddr;
}

vm_offset_t
ml_static_unslide(
	vm_offset_t vaddr)
{
	if (!VM_KERNEL_IS_SLID(vaddr)) {
		/* This is only intended for use on static kernel addresses. */
		return 0;
	}

#if CONFIG_SPTM
	/**
	 * Addresses coming from the SPTM and TXM have a different slide than the
	 * rest of the kernel.
	 */
	if ((vaddr >= vm_sptm_offsets.slid_base) && (vaddr < vm_sptm_offsets.slid_top)) {
		return vaddr - vm_sptm_offsets.slide;
	}

	if ((vaddr >= vm_txm_offsets.slid_base) && (vaddr < vm_txm_offsets.slid_top)) {
		return vaddr - vm_txm_offsets.slide;
	}
#endif /* CONFIG_SPTM */

	return vaddr - vm_kernel_slide;
}

extern tt_entry_t *arm_kva_to_tte(vm_offset_t va);

kern_return_t
ml_static_protect(
	vm_offset_t vaddr, /* kernel virtual address */
	vm_size_t size,
	vm_prot_t new_prot __unused)
{
#if CONFIG_SPTM
	/**
	 * Retype any frames that may be passed to the VM to XNU_DEFAULT.
	 */
	for (vm_offset_t sptm_vaddr_cur = vaddr; sptm_vaddr_cur < trunc_page_64(vaddr + size); sptm_vaddr_cur += PAGE_SIZE) {
		/* Check if this frame is XNU_DEFAULT and only retype it if is not */
		sptm_paddr_t sptm_paddr_cur = kvtophys_nofail(sptm_vaddr_cur);
		sptm_frame_type_t current_type = sptm_get_frame_type(sptm_paddr_cur);
		if (current_type != XNU_DEFAULT) {
			sptm_retype_params_t retype_params = {.raw = SPTM_RETYPE_PARAMS_NULL};
			sptm_retype(sptm_paddr_cur, current_type, XNU_DEFAULT, retype_params);
		}
	}

	return KERN_SUCCESS;
#else /* CONFIG_SPTM */
	pt_entry_t    arm_prot = 0;
	pt_entry_t    arm_block_prot = 0;
	vm_offset_t   vaddr_cur;
	ppnum_t       ppn;
	kern_return_t result = KERN_SUCCESS;

	if (vaddr < physmap_base) {
		panic("ml_static_protect(): %p < %p", (void *) vaddr, (void *) physmap_base);
		return KERN_FAILURE;
	}

	assert((vaddr & (PAGE_SIZE - 1)) == 0); /* must be page aligned */

	if ((new_prot & VM_PROT_WRITE) && (new_prot & VM_PROT_EXECUTE)) {
		panic("ml_static_protect(): WX request on %p", (void *) vaddr);
	}
	if (lockdown_done && (new_prot & VM_PROT_EXECUTE)) {
		panic("ml_static_protect(): attempt to inject executable mapping on %p", (void *) vaddr);
	}

	/* Set up the protection bits, and block bits so we can validate block mappings. */
	if (new_prot & VM_PROT_WRITE) {
		arm_prot |= ARM_PTE_AP(AP_RWNA);
		arm_block_prot |= ARM_TTE_BLOCK_AP(AP_RWNA);
	} else {
		arm_prot |= ARM_PTE_AP(AP_RONA);
		arm_block_prot |= ARM_TTE_BLOCK_AP(AP_RONA);
	}

	arm_prot |= ARM_PTE_NX;
	arm_block_prot |= ARM_TTE_BLOCK_NX;

	if (!(new_prot & VM_PROT_EXECUTE)) {
		arm_prot |= ARM_PTE_PNX;
		arm_block_prot |= ARM_TTE_BLOCK_PNX;
	}

	for (vaddr_cur = vaddr;
	    vaddr_cur < trunc_page_64(vaddr + size);
	    vaddr_cur += PAGE_SIZE) {
		ppn = pmap_find_phys(kernel_pmap, vaddr_cur);
		if (ppn != (vm_offset_t) NULL) {
			tt_entry_t      *tte2;
			pt_entry_t      *pte_p;
			pt_entry_t      ptmp;

#if XNU_MONITOR
			assert(!pmap_is_monitor(ppn));
			assert(!TEST_PAGE_RATIO_4);
#endif

			tte2 = arm_kva_to_tte(vaddr_cur);

			if (((*tte2) & ARM_TTE_TYPE_MASK) != ARM_TTE_TYPE_TABLE) {
				if ((((*tte2) & ARM_TTE_TYPE_MASK) == ARM_TTE_TYPE_BLOCK) &&
				    ((*tte2 & (ARM_TTE_BLOCK_NXMASK | ARM_TTE_BLOCK_PNXMASK | ARM_TTE_BLOCK_APMASK)) == arm_block_prot)) {
					/*
					 * We can support ml_static_protect on a block mapping if the mapping already has
					 * the desired protections.  We still want to run checks on a per-page basis.
					 */
					continue;
				}

				result = KERN_FAILURE;
				break;
			}

			pte_p = (pt_entry_t *)&((tt_entry_t*)(phystokv((*tte2) & ARM_TTE_TABLE_MASK)))[(((vaddr_cur) & ARM_TT_L3_INDEX_MASK) >> ARM_TT_L3_SHIFT)];
			ptmp = *pte_p;

			if ((ptmp & ARM_PTE_HINT_MASK) && ((ptmp & (ARM_PTE_APMASK | ARM_PTE_PNXMASK | ARM_PTE_NXMASK)) != arm_prot)) {
				/*
				 * The contiguous hint is similar to a block mapping for ml_static_protect; if the existing
				 * protections do not match the desired protections, then we will fail (as we cannot update
				 * this mapping without updating other mappings as well).
				 */
				result = KERN_FAILURE;
				break;
			}

			__unreachable_ok_push
			if (TEST_PAGE_RATIO_4) {
				{
					unsigned int    i;
					pt_entry_t      *ptep_iter;

					ptep_iter = pte_p;
					for (i = 0; i < 4; i++, ptep_iter++) {
						/* Note that there is a hole in the HINT sanity checking here. */
						ptmp = *ptep_iter;

						/* We only need to update the page tables if the protections do not match. */
						if ((ptmp & (ARM_PTE_APMASK | ARM_PTE_PNXMASK | ARM_PTE_NXMASK)) != arm_prot) {
							ptmp = (ptmp & ~(ARM_PTE_APMASK | ARM_PTE_PNXMASK | ARM_PTE_NXMASK)) | arm_prot;
							*ptep_iter = ptmp;
						}
					}
				}
			} else {
				ptmp = *pte_p;
				/* We only need to update the page tables if the protections do not match. */
				if ((ptmp & (ARM_PTE_APMASK | ARM_PTE_PNXMASK | ARM_PTE_NXMASK)) != arm_prot) {
					ptmp = (ptmp & ~(ARM_PTE_APMASK | ARM_PTE_PNXMASK | ARM_PTE_NXMASK)) | arm_prot;
					*pte_p = ptmp;
				}
			}
			__unreachable_ok_pop
		}
	}

	if (vaddr_cur > vaddr) {
		assert(((vaddr_cur - vaddr) & 0xFFFFFFFF00000000ULL) == 0);
		flush_mmu_tlb_region(vaddr, (uint32_t)(vaddr_cur - vaddr));
	}


	return result;
#endif /* CONFIG_SPTM */
}

#if defined(CONFIG_SPTM)
/*
 * Returns true if the given physical address is in one of the boot kernelcache ranges.
 */
static bool
ml_physaddr_in_bootkc_range(vm_offset_t physaddr)
{
	for (int i = 0; i < arm_vm_kernelcache_numranges; i++) {
		if (physaddr >= arm_vm_kernelcache_ranges[i].start_phys && physaddr < arm_vm_kernelcache_ranges[i].end_phys) {
			return true;
		}
	}
	return false;
}
#endif /* defined(CONFIG_SPTM) */

/*
 * List of ml_static_mfree()'d pages that have been freed before
 * physical aperture sliding has taken place. If sliding has not
 * occurred yet, ml_static_mfree() will create pages, but not add them
 * to the free page queue yet. If it did, code that e.g. calls
 * pmap_page_alloc() could get a page back whose physical aperture
 * will later be slid, potentially leaving dangling pointers pointing
 * to the old kva of the page behind.
 *
 * Such errors are hard to avoid and hard to debug, so instead we
 * queue pages in this dedicated list, and release all accumulated
 * pages into the regular free queue all at once right after phys
 * aperture sliding took place in arm_vm_prot_finalize().
 */
static
vm_page_list_t ml_static_mfree_pre_slide_list;

/*
 * Indicates whether we still need ml_static_mfree() to queue up pages
 * in ml_static_free_pre_slide_list. If not, ml_static_mfree()
 * directly releases newly created pages into the free queue instead.
 */
static
bool ml_static_mfree_queue_up = true;

/*
 * Release all pages queued up by ml_static_mfree() to the free queue.
 * This should be called after physical aperture sliding has taken
 * place (i.e. in arm_vm_prot_finalize()), to indicate that the
 * physical aperture is now stable, and subsequently ml_static_mfree()
 * can directly release pages into the free queue instead.
 */
static void
ml_release_deferred_pages(void)
{
	vm_page_free_list(ml_static_mfree_pre_slide_list.vmpl_head, false);
	ml_static_mfree_queue_up = false;
}

/*
 * The free memory outside the managed span (arm_vm_init.c, arm_vm_outside_base: a DRAM bank below the span) becomes
 * VM pages, as pages below the page array do when ml_static_mfree returns them: each is mapped in the physical
 * aperture and marked managed in the pmap, then gets a vm_page and goes to the free list. The pages were never
 * wired or counted, so only the memory sizes grow. vm.outside_memory reports the pages adopted and the pages the
 * pmap refused.
 */
uint32_t ml_outside_memory_pages;
uint32_t ml_outside_memory_refused;

/*
 * Whether a load from a kernel address completes. Memory the firmware's map calls free can belong to another
 * owner (a hypervisor guest, the secure world): a load from it is a synchronous external abort, which the
 * platform error handler turns into this function's answer instead of a panic while the probe runs on this CPU.
 */
static volatile uint32_t ml_memory_probe_cpu;        /* the probing CPU's number plus one */
static volatile uint32_t ml_memory_probe_faulted;
static volatile vm_offset_t ml_memory_probe_address;
extern char ml_outside_probe_instruction[];

bool
ml_memory_probe_fault(uint64_t pc, vm_offset_t far)
{
	if (ml_memory_probe_cpu != (uint32_t)cpu_number() + 1 ||
	    pc != (uintptr_t)ml_outside_probe_instruction || far != ml_memory_probe_address) {
		return false;
	}
	ml_memory_probe_faulted = 1;
	return true;
}

bool
ml_memory_probe(vm_offset_t va)
{
	static SIMPLE_LOCK_DECLARE(probe_lock, 0);
	bool readable;

	simple_lock(&probe_lock, LCK_GRP_NULL);     /* preemption is off until the unlock */
	ml_memory_probe_address = va;
	ml_memory_probe_faulted = 0;
	ml_memory_probe_cpu = (uint32_t)cpu_number() + 1;
	__asm__ volatile (".globl _ml_outside_probe_instruction\n_ml_outside_probe_instruction:\nldr x9, [%0]" : : "r"(va) : "x9", "memory");
	__builtin_arm_isb(ISB_SY);
	ml_memory_probe_cpu = 0;
	readable = !ml_memory_probe_faulted;
	simple_unlock(&probe_lock);
	return readable;
}

extern bool arm_vm_outside_range(unsigned int index, pmap_paddr_t *base, pmap_paddr_t *end);
#if DEBUG || DEVELOPMENT
uint64_t ml_verify_allocation_high;
static uint32_t ml_verify_allocation_claimed;

/* Only the VM allocator's exclusive, still-busy page is touched. Write two
 * complete patterns, clean/invalidate to PoC and check every word. */
void
ml_verify_allocated_page(ppnum_t pn)
{
	const uint64_t pa = ptoa_64(pn);
	const uint32_t bit = pa < gPhysBase ? 1 : (pa >= ml_verify_allocation_high ? 2 : 0);
	if (!bit || (os_atomic_or_orig(&ml_verify_allocation_claimed, bit, relaxed) & bit)) {
		return;
	}
	volatile uint64_t *page = (volatile uint64_t *)phystokv(pa);
	for (unsigned int pass = 0; pass < 2; ++pass) {
		const uint64_t pattern = pass ? 0x5a5a5a5a5a5a5a5aULL : 0xa5a5a5a5a5a5a5a5ULL;
		for (size_t i = 0; i < PAGE_SIZE / sizeof(*page); ++i) {
			page[i] = pattern ^ (pa + i);
		}
		FlushPoC_DcacheRegion((vm_offset_t)page, PAGE_SIZE);
		for (size_t i = 0; i < PAGE_SIZE / sizeof(*page); ++i) {
			if (page[i] != (pattern ^ (pa + i))) {
				panic("memory verification failed at 0x%llx", (unsigned long long)pa);
			}
		}
	}
	bzero((void *)page, PAGE_SIZE);
	printf("VM allocation write/read passed: %s pa=0x%llx bytes=%u passes=2\n",
	    bit == 1 ? "outside" : "new high", (unsigned long long)pa, (unsigned int)PAGE_SIZE);
}
#endif


__startup_func
static void
ml_adopt_outside_memory(void)
{
	pmap_paddr_t base, end;
	uint32_t adopted = 0, refused = 0;

	for (unsigned int i = 0; arm_vm_outside_range(i, &base, &end); i++) {
		const uint32_t before = adopted, errors = refused;
		for (pmap_paddr_t pa = base; pa < end; pa += PAGE_SIZE) {
			const ppnum_t pn = (ppnum_t)atop(pa);

			const kern_return_t kr = pmap_adopt_outside_page(pn);

			if (kr == KERN_PROTECTION_FAILURE) {
				/* Protected pages stay unmanaged; probe every page of the free run. */
				refused++;
				continue;
			}
			if (kr != KERN_SUCCESS) {
				refused++;
				continue;
			}
			vm_page_create_canonical(pn);
			adopted++;
		}
		printf("outside [0x%llx,0x%llx): %u adopted, %u refused\n",
		    (unsigned long long)base, (unsigned long long)end, adopted - before, refused - errors);
	}
	if (adopted != 0) {
		const uint64_t bytes = ptoa_64(adopted);

		max_mem += bytes;
		max_mem_actual += bytes;
		mem_actual += bytes;
		sane_size += bytes;
		machine_info.max_mem += bytes;
	}
	#if DEBUG || DEVELOPMENT
	(void)PE_parse_boot_argn("memory-verify-high", &ml_verify_allocation_high, sizeof(ml_verify_allocation_high));
#endif
	ml_outside_memory_pages = adopted;
	ml_outside_memory_refused = refused;
	printf("memory outside the span: %u pages adopted, %u refused\n", adopted, refused);
}
STARTUP(EARLY_BOOT, STARTUP_RANK_MIDDLE, ml_adopt_outside_memory);

/*
 *	Routine:        ml_static_mfree
 *	Function:
 */
void
ml_static_mfree(
	vm_offset_t vaddr,
	vm_size_t   size)
{
	vm_offset_t vaddr_cur;
	vm_offset_t paddr_cur;
	ppnum_t     ppn;
	uint32_t    freed_pages = 0;
	uint32_t    freed_kernelcache_pages = 0;


	/* It is acceptable (if bad) to fail to free. */
	if (vaddr < physmap_base) {
		return;
	}

	assert((vaddr & (PAGE_SIZE - 1)) == 0); /* must be page aligned */

	for (vaddr_cur = vaddr;
	    vaddr_cur < trunc_page_64(vaddr + size);
	    vaddr_cur += PAGE_SIZE) {
		/*
		 * Some clients invoke ml_static_mfree on non-physical aperture
		 * addresses.  To support this, we convert the virtual address
		 * to a physical aperture address, and remove all mappings of
		 * the page as we update the physical aperture protections.
		 */
		vm_offset_t vaddr_papt = phystokv(kvtophys(vaddr_cur));
		ppn = pmap_find_phys(kernel_pmap, vaddr_papt);

		if (ppn != (vm_offset_t) NULL) {
			/*
			 * It is not acceptable to fail to update the protections on a page
			 * we will release to the VM.  We need to either panic or continue.
			 * For now, we'll panic (to help flag if there is memory we can
			 * reclaim).
			 */
			pmap_disconnect(ppn);
			if (ml_static_protect(vaddr_papt, PAGE_SIZE, VM_PROT_WRITE | VM_PROT_READ) != KERN_SUCCESS) {
				panic("Failed ml_static_mfree on %p", (void *) vaddr_cur);
			}

			paddr_cur = ptoa(ppn);


			if (__probable(!ml_static_mfree_queue_up)) {
				vm_page_create_canonical(ppn);
			} else {
				vm_page_t m = vm_page_create(ppn, true, Z_WAITOK);

				vm_page_list_push(&ml_static_mfree_pre_slide_list, m);
			}

			freed_pages++;
#if defined(CONFIG_SPTM)
			if (ml_physaddr_in_bootkc_range(paddr_cur))
#else
			if (paddr_cur >= arm_vm_kernelcache_phys_start && paddr_cur < arm_vm_kernelcache_phys_end)
#endif
			{
				freed_kernelcache_pages++;
			}
		}
	}

	vm_page_lockspin_queues();
	vm_page_wire_count -= freed_pages;
	vm_page_wire_count_initial -= freed_pages;
	vm_page_kernelcache_count -= freed_kernelcache_pages;
	vm_page_unlock_queues();
#if DEBUG
	kprintf("%s: Released %u pages at VA %p, size: %llu, last ppn: %#x, +%u bad\n",
	    __func__, freed_pages, (void *)vaddr, (uint64_t)size, ppn, bad_page_cnt);
#endif
}

/*
 * Routine: ml_page_protection_type
 * Function: Returns the type of page protection that the system supports.
 */
ml_page_protection_t
ml_page_protection_type(void)
{
#if CONFIG_SPTM
	return 2;
#elif XNU_MONITOR
	return 1;
#else
	return 0;
#endif
}

/* virtual to physical on wired pages */
vm_offset_t
ml_vtophys(vm_offset_t vaddr)
{
	return kvtophys(vaddr);
}

/*
 * Routine: ml_nofault_copy
 * Function: Perform a physical mode copy if the source and destination have
 * valid translations in the kernel pmap. If translations are present, they are
 * assumed to be wired; e.g., no attempt is made to guarantee that the
 * translations obtained remain valid for the duration of the copy process.
 */
vm_size_t
ml_nofault_copy(vm_offset_t virtsrc, vm_offset_t virtdst, vm_size_t size)
{
	addr64_t        cur_phys_dst, cur_phys_src;
	vm_size_t       count, nbytes = 0;

	while (size > 0) {
		if (!(cur_phys_src = kvtophys(virtsrc))) {
			break;
		}
		if (!(cur_phys_dst = kvtophys(virtdst))) {
			break;
		}
		if (!pmap_valid_address(trunc_page_64(cur_phys_dst)) ||
		    !pmap_valid_address(trunc_page_64(cur_phys_src))) {
			break;
		}
		count = PAGE_SIZE - (cur_phys_src & PAGE_MASK);
		if (count > (PAGE_SIZE - (cur_phys_dst & PAGE_MASK))) {
			count = PAGE_SIZE - (cur_phys_dst & PAGE_MASK);
		}
		if (count > size) {
			count = size;
		}

#if HAS_MTE
		bcopy_phys_with_options(cur_phys_src, cur_phys_dst, count, cppvDisableTagCheck);
#else /* HAS_MTE */
		bcopy_phys(cur_phys_src, cur_phys_dst, count);
#endif /* HAS_MTE */

		nbytes += count;
		virtsrc += count;
		virtdst += count;
		size -= count;
	}

	return nbytes;
}

/*
 *	Routine:        ml_validate_nofault
 *	Function: Validate that ths address range has a valid translations
 *			in the kernel pmap.  If translations are present, they are
 *			assumed to be wired; i.e. no attempt is made to guarantee
 *			that the translation persist after the check.
 *  Returns: TRUE if the range is mapped and will not cause a fault,
 *			FALSE otherwise.
 */

boolean_t
ml_validate_nofault(
	vm_offset_t virtsrc, vm_size_t size)
{
	addr64_t cur_phys_src;
	uint32_t count;

	while (size > 0) {
		if (!(cur_phys_src = kvtophys(virtsrc))) {
			return FALSE;
		}
		if (!pmap_valid_address(trunc_page_64(cur_phys_src))) {
			return FALSE;
		}
		count = (uint32_t)(PAGE_SIZE - (cur_phys_src & PAGE_MASK));
		if (count > size) {
			count = (uint32_t)size;
		}

		virtsrc += count;
		size -= count;
	}

	return TRUE;
}

void
ml_get_bouncepool_info(vm_offset_t * phys_addr, vm_size_t * size)
{
	*phys_addr = 0;
	*size = 0;
}

void
active_rt_threads(__unused boolean_t active)
{
}

static void
cpu_qos_cb_default(__unused int urgency, __unused uint64_t qos_param1, __unused uint64_t qos_param2)
{
	return;
}

cpu_qos_update_t cpu_qos_update = cpu_qos_cb_default;

void
cpu_qos_update_register(cpu_qos_update_t cpu_qos_cb)
{
	if (cpu_qos_cb != NULL) {
		cpu_qos_update = cpu_qos_cb;
	} else {
		cpu_qos_update = cpu_qos_cb_default;
	}
}

void
thread_tell_urgency(thread_urgency_t urgency, uint64_t rt_period, uint64_t rt_deadline, uint64_t sched_latency __unused, __unused thread_t nthread)
{
	SCHED_DEBUG_PLATFORM_KERNEL_DEBUG_CONSTANT(MACHDBG_CODE(DBG_MACH_SCHED, MACH_URGENCY) | DBG_FUNC_START, urgency, rt_period, rt_deadline, sched_latency, 0);

	cpu_qos_update((int)urgency, rt_period, rt_deadline);

	SCHED_DEBUG_PLATFORM_KERNEL_DEBUG_CONSTANT(MACHDBG_CODE(DBG_MACH_SCHED, MACH_URGENCY) | DBG_FUNC_END, urgency, rt_period, rt_deadline, 0, 0);
}

void
machine_run_count(__unused uint32_t count)
{
}

#if KASAN
vm_offset_t ml_stack_base(void);
vm_size_t ml_stack_size(void);

vm_offset_t
ml_stack_base(void)
{
	uintptr_t local = (uintptr_t) &local;
	vm_offset_t     intstack_top_ptr;

	intstack_top_ptr = getCpuDatap()->intstack_top;
	if ((local < intstack_top_ptr) && (local > intstack_top_ptr - INTSTACK_SIZE)) {
		return intstack_top_ptr - INTSTACK_SIZE;
	} else {
		vm_offset_t base = current_thread()->kernel_stack;
#if CONFIG_SPTM
		if (current_thread()->machine.kredzonestack) {
			base -= PAGE_SIZE;
		}
#endif /* CONFIG_SPTM */
		return base;
	}
}
vm_size_t
ml_stack_size(void)
{
	uintptr_t local = (uintptr_t) &local;
	vm_offset_t     intstack_top_ptr;

	intstack_top_ptr = getCpuDatap()->intstack_top;
	if ((local < intstack_top_ptr) && (local > intstack_top_ptr - INTSTACK_SIZE)) {
		return INTSTACK_SIZE;
	} else {
		vm_size_t sz = kernel_stack_size;
#if CONFIG_SPTM
		if (current_thread()->machine.kredzonestack) {
			sz += PAGE_SIZE;
		}
#endif /* CONFIG_SPTM */
		return sz;
	}
}
#endif

#ifdef CONFIG_KCOV

kcov_cpu_data_t *
current_kcov_data(void)
{
	return &current_cpu_datap()->cpu_kcov_data;
}

kcov_cpu_data_t *
cpu_kcov_data(int cpuid)
{
	return &cpu_datap(cpuid)->cpu_kcov_data;
}

#endif /* CONFIG_KCOV */

boolean_t
machine_timeout_suspended(void)
{
	return FALSE;
}

kern_return_t
ml_interrupt_prewarm(__unused uint64_t deadline)
{
	return KERN_FAILURE;
}

#if HAS_APPLE_GENERIC_TIMER
/* The kernel timer APIs always use the Apple timebase */
#define KERNEL_CNTV_TVAL_EL0 "S3_1_C15_C15_4"
#define KERNEL_CNTVCT_EL0    "S3_4_C15_C11_7"
#define KERNEL_CNTVCTSS_EL0  "S3_4_C15_C10_6"
#define KERNEL_CNTV_CTL_EL0  "S3_1_C15_C0_5"
#define KERNEL_CNTKCTL_EL1   "S3_4_C15_C9_6"
#else
#define KERNEL_CNTV_TVAL_EL0 "CNTV_TVAL_EL0"
#define KERNEL_CNTVCT_EL0    "CNTVCT_EL0"
#define KERNEL_CNTVCTSS_EL0  "CNTVCTSS_EL0"
#define KERNEL_CNTV_CTL_EL0  "CNTV_CTL_EL0"
#define KERNEL_CNTKCTL_EL1   "CNTKCTL_EL1"
#endif

/*
 * DroidVM: the timebase is the architected counter scaled by num/den (pe_identify_machine.c, droidvm-timebase-hz): 24 MHz over a
 * 19.2 MHz counter is 5/4. Every kernel read of the counter goes through timebase_from_counter, a decrementer value is converted
 * back to counter ticks, and userspace takes the timebase through the mach_absolute_time trap (user_timebase_type).
 */
uint32_t ml_timebase_scale_num = 1, ml_timebase_scale_den = 1;

static inline bool
timebase_scaled(void)
{
	return ml_timebase_scale_num != ml_timebase_scale_den;
}

static inline uint64_t
timebase_from_counter(uint64_t counter)
{
	const uint64_t num = ml_timebase_scale_num, den = ml_timebase_scale_den;

	if (__probable(num == den)) {
		return counter;
	}
	return counter / den * num + counter % den * num / den;
}

/*
 * Assumes fiq, irq disabled.
 */
void
ml_set_decrementer(uint32_t dec_value)
{
	cpu_data_t      *cdp = getCpuDatap();
	uint64_t        counter_value = dec_value;

	assert(ml_get_interrupts_enabled() == FALSE);
	cdp->cpu_decrementer = dec_value;

	if (timebase_scaled()) {
		/* Counter ticks, rounded up: the timer fires at the deadline or just after it, never before. */
		counter_value = (counter_value * ml_timebase_scale_den + ml_timebase_scale_num - 1) / ml_timebase_scale_num;
		if (counter_value > 0x7fffffff) {
			counter_value = 0x7fffffff;
		}
	}

	if (cdp->cpu_set_decrementer_func) {
		cdp->cpu_set_decrementer_func((uint32_t)counter_value);
	} else {
		__builtin_arm_wsr64(KERNEL_CNTV_TVAL_EL0, counter_value);
	}
}

/**
 * Perform a read of the timebase which is permitted to be executed
 * speculatively and/or out of program order.
 */
static inline uint64_t
speculative_timebase(void)
{
	return timebase_from_counter(__builtin_arm_rsr64(KERNEL_CNTVCT_EL0));
}

/**
 * Read a non-speculative view of the timebase if one is available,
 * otherwise fallback on an ISB to prevent prevent speculation and
 * enforce ordering.
 */
static inline uint64_t
nonspeculative_timebase(void)
{
#if   __ARM_ARCH_8_6__
	return timebase_from_counter(__builtin_arm_rsr64(KERNEL_CNTVCTSS_EL0));
#else
	// ISB required by ARMV7C.b section B8.1.2 & ARMv8 section D6.1.2
	// "Reads of CNT[PV]CT[_EL0] can occur speculatively and out of order relative
	// to other instructions executed on the same processor."
	__builtin_arm_isb(ISB_SY);
	return speculative_timebase();
#endif
}


uint64_t
ml_get_hwclock()
{
	uint64_t timebase = nonspeculative_timebase();
	return timebase;
}

uint64_t
ml_get_hwclock_speculative()
{
	uint64_t timebase = speculative_timebase();
	return timebase;
}

uint64_t
ml_get_timebase()
{
	uint64_t clock, timebase;

	//the retry is for the case where S2R catches us in the middle of this. see rdar://77019633
	do {
		timebase = getCpuDatap()->cpu_base_timebase;
		os_compiler_barrier();
		clock = ml_get_hwclock();
		os_compiler_barrier();
	} while (getCpuDatap()->cpu_base_timebase != timebase);

	return clock + timebase;
}

/**
 * Issue a barrier that guarantees all prior memory accesses will complete
 * before any subsequent timebase reads.
 */
void
ml_memory_to_timebase_fence(void)
{
	__builtin_arm_dmb(DMB_SY);
	const uint64_t take_backwards_branch = 0;
	asm volatile (
        "1:"
                "ldr	x0, [%[take_backwards_branch]]" "\n"
                "cbnz	x0, 1b"                         "\n"
                :
                : [take_backwards_branch] "r"(&take_backwards_branch)
                : "x0"
        );

	/* throwaway read to prevent ml_get_speculative_timebase() reordering */
	(void)ml_get_hwclock();
}

/**
 * Issue a barrier that guarantees all prior timebase reads will
 * be ordered before any subsequent memory accesses.
 */
void
ml_timebase_to_memory_fence(void)
{
	__builtin_arm_isb(ISB_SY);
}

/*
 * Get the speculative timebase without an ISB.
 */
uint64_t
ml_get_speculative_timebase(void)
{
	uint64_t clock, timebase;

	//the retry is for the case where S2R catches us in the middle of this. see rdar://77019633&77697482
	do {
		timebase = getCpuDatap()->cpu_base_timebase;
		os_compiler_barrier();
		clock = speculative_timebase();

		os_compiler_barrier();
	} while (getCpuDatap()->cpu_base_timebase != timebase);

	return clock + timebase;
}

uint64_t
ml_get_timebase_entropy(void)
{
	return ml_get_speculative_timebase();
}

uint32_t
ml_get_decrementer(void)
{
	cpu_data_t *cdp = getCpuDatap();
	uint32_t dec;

	assert(ml_get_interrupts_enabled() == FALSE);

	if (cdp->cpu_get_decrementer_func) {
		dec = cdp->cpu_get_decrementer_func();
	} else {
		uint64_t wide_val;

		wide_val = __builtin_arm_rsr64(KERNEL_CNTV_TVAL_EL0);
		dec = (uint32_t)wide_val;
		assert(wide_val == (uint64_t)dec);
	}

	/* Back in timebase ticks; a timer already past (TVAL negative) stays as read. */
	if (timebase_scaled() && (int32_t)dec > 0) {
		const uint64_t ticks = timebase_from_counter(dec);
		dec = ticks > 0x7fffffff ? 0x7fffffff : (uint32_t)ticks;
	}
	return dec;
}

boolean_t
ml_get_timer_pending(void)
{
	uint64_t cntv_ctl = __builtin_arm_rsr64(KERNEL_CNTV_CTL_EL0);
	return ((cntv_ctl & CNTV_CTL_EL0_ISTATUS) != 0) ? TRUE : FALSE;
}

__attribute__((noreturn))
void
platform_syscall(arm_saved_state_t *state)
{
	uint32_t code;

#define platform_syscall_kprintf(x...) /* kprintf("platform_syscall: " x) */

	code = (uint32_t)get_saved_state_reg(state, 3);

	KDBG(MACHDBG_CODE(DBG_MACH_MACHDEP_EXCP_SC_ARM, code) | DBG_FUNC_START,
	    get_saved_state_reg(state, 0),
	    get_saved_state_reg(state, 1),
	    get_saved_state_reg(state, 2));

	switch (code) {
	case 2:
		/* set cthread */
		platform_syscall_kprintf("set cthread self.\n");
		thread_set_cthread_self(get_saved_state_reg(state, 0));
		break;
	case 3:
		/* get cthread */
		platform_syscall_kprintf("get cthread self.\n");
		set_user_saved_state_reg(state, 0, thread_get_cthread_self());
		break;
	case 0: /* I-Cache flush (removed) */
	case 1: /* D-Cache flush (removed) */
	default:
		platform_syscall_kprintf("unknown: %d\n", code);
		break;
	}

	KDBG(MACHDBG_CODE(DBG_MACH_MACHDEP_EXCP_SC_ARM, code) | DBG_FUNC_END,
	    get_saved_state_reg(state, 0));

	thread_exception_return();
}

static void
_enable_timebase_event_stream(uint32_t bit_index)
{
	if (bit_index >= 64) {
		panic("%s: invalid bit index (%u)", __FUNCTION__, bit_index);
	}

	uint64_t cntkctl = __builtin_arm_rsr64(KERNEL_CNTKCTL_EL1);

	cntkctl |= (bit_index << CNTKCTL_EL1_EVENTI_SHIFT);
	cntkctl |= CNTKCTL_EL1_EVNTEN;
	cntkctl |= CNTKCTL_EL1_EVENTDIR; /* 1->0; why not? */

	/*
	 * If the SOC supports it (and it isn't broken), enable
	 * EL0 access to the timebase registers.
	 */
	if (user_timebase_type() != USER_TIMEBASE_NONE || timebase_scaled()) {
		/* Scaled: EL0 keeps the counter (code that reads CNTVCT_EL0 itself sees it unscaled, rather than faulting). */
		cntkctl |= (CNTKCTL_EL1_PL0PCTEN | CNTKCTL_EL1_PL0VCTEN);
	}

	__builtin_arm_wsr64(KERNEL_CNTKCTL_EL1, cntkctl);

#if HAS_APPLE_GENERIC_TIMER
	/* Enable EL0 access to the ARM timebase registers too */
	uint64_t arm_cntkctl = __builtin_arm_rsr64("CNTKCTL_EL1");
	arm_cntkctl |= (CNTKCTL_EL1_PL0PCTEN | CNTKCTL_EL1_PL0VCTEN);
	__builtin_arm_wsr64("CNTKCTL_EL1", arm_cntkctl);
#endif
}

/*
 * Turn timer on, unmask that interrupt.
 */
static void
_enable_virtual_timer(void)
{
	uint64_t cntvctl = CNTV_CTL_EL0_ENABLE; /* One wants to use 32 bits, but "mrs" prefers it this way */

	__builtin_arm_wsr64(KERNEL_CNTV_CTL_EL0, cntvctl);
#if !defined(XNU_VIRTUAL_TIMER_ONLY) || !XNU_VIRTUAL_TIMER_ONLY
	/* disable the physical timer as a precaution, as its registers reset to architecturally unknown values */
	__builtin_arm_wsr64("CNTP_CTL_EL0", CNTP_CTL_EL0_IMASKED);
#endif
	/* Some EL1 ports can use the virtual timer but fault on physical-timer
	 * control accesses. Keep that optional precaution out of their path;
	 * virtual timer setup and the Apple-specific timer remain unchanged. */
#if HAS_APPLE_GENERIC_TIMER
	__builtin_arm_wsr64("S3_1_C15_C13_4", CNTP_CTL_EL0_IMASKED);
#endif
}

void
fiq_context_init(boolean_t enable_fiq __unused)
{
	/* Interrupts still disabled. */
	assert(ml_get_interrupts_enabled() == FALSE);
	_enable_virtual_timer();
}

void
wfe_timeout_init(void)
{
	_enable_timebase_event_stream(arm64_eventi);
}

/**
 * Configures, but does not enable, the WFE event stream. The event stream
 * generates an event at a set interval to act as a timeout for WFEs.
 *
 * This function sets the static global variable arm64_eventi to be the proper
 * bit index for the CNTKCTL_EL1.EVENTI field to generate events at the correct
 * period (1us unless specified by the "wfe_events_sec" boot-arg). arm64_eventi
 * is used by wfe_timeout_init to actually poke the registers and enable the
 * event stream.
 *
 * The CNTKCTL_EL1.EVENTI field contains the index of the bit of CNTVCT_EL0 that
 * is the trigger for the system to generate an event. The trigger can occur on
 * either the rising or falling edge of the bit depending on the value of
 * CNTKCTL_EL1.EVNTDIR. This is arbitrary for our purposes, so we use the
 * falling edge (1->0) transition to generate events.
 */
void
wfe_timeout_configure(void)
{
	/* Could fill in our own ops here, if we needed them */
	uint64_t        ticks_per_sec, ticks_per_event, events_per_sec = 0;
	uint32_t        bit_index;

	if (PE_parse_boot_argn("wfe_events_sec", &events_per_sec, sizeof(events_per_sec))) {
		if (events_per_sec <= 0) {
			events_per_sec = 1;
		} else if (events_per_sec > USEC_PER_SEC) {
			events_per_sec = USEC_PER_SEC;
		}
	} else {
		events_per_sec = USEC_PER_SEC;
	}
	ticks_per_sec = gPEClockFrequencyInfo.timebase_frequency_hz;
	ticks_per_event = ticks_per_sec / events_per_sec;

	/* Bit index of next power of two greater than ticks_per_event */
	bit_index = flsll(ticks_per_event) - 1;
	/* Round up to next power of two if ticks_per_event is initially power of two */
	if ((ticks_per_event & ((1 << bit_index) - 1)) != 0) {
		bit_index++;
	}

	/*
	 * The timer can only trigger on rising or falling edge, not both; we don't
	 * care which we trigger on, but we do need to adjust which bit we are
	 * interested in to account for this.
	 *
	 * In particular, we set CNTKCTL_EL1.EVENTDIR to trigger events on the
	 * falling edge of the given bit. Therefore, we must decrement the bit index
	 * by one as when the bit before the one we care about makes a 1 -> 0
	 * transition, the bit we care about makes a 0 -> 1 transition.
	 *
	 * For example if we want an event generated every 8 ticks (if we calculated
	 * a bit_index of 3), we would want the event to be generated whenever the
	 * lower four bits of the counter transition from 0b0111 -> 0b1000. We can
	 * see that the bit at index 2 makes a falling transition in this scenario,
	 * so we would want EVENTI to be 2 instead of 3.
	 */
	if (bit_index != 0) {
		bit_index--;
	}

	arm64_eventi = bit_index;
}

boolean_t
ml_delay_should_spin(uint64_t interval)
{
	cpu_data_t     *cdp = getCpuDatap();

	if (cdp->cpu_idle_latency) {
		return (interval < cdp->cpu_idle_latency) ? TRUE : FALSE;
	} else {
		/*
		 * Early boot, latency is unknown. Err on the side of blocking,
		 * which should always be safe, even if slow
		 */
		return FALSE;
	}
}

boolean_t
ml_thread_is64bit(thread_t thread)
{
	return thread_is_64bit_addr(thread);
}

void
ml_delay_on_yield(void)
{
#if DEVELOPMENT || DEBUG
	if (yield_delay_us) {
		delay(yield_delay_us);
	}
#endif
}

void
ml_timer_evaluate(void)
{
}

boolean_t
ml_timer_forced_evaluation(void)
{
	return FALSE;
}

void
ml_gpu_stat_update(__unused uint64_t gpu_ns_delta)
{
	/*
	 * For now: update the resource coalition stats of the
	 * current thread's coalition
	 */
	task_coalition_update_gpu_stats(current_task(), gpu_ns_delta);
}

uint64_t
ml_gpu_stat(__unused thread_t t)
{
	return 0;
}

thread_t
current_thread(void)
{
	return current_thread_fast();
}

#if defined(HAS_APPLE_PAC)
uint8_t
ml_task_get_disable_user_jop(task_t task)
{
	assert(task);
	return task->disable_user_jop;
}

void
ml_task_set_disable_user_jop(task_t task, uint8_t disable_user_jop)
{
	assert(task);
	task->disable_user_jop = disable_user_jop;
}

void
ml_thread_set_disable_user_jop(thread_t thread, uint8_t disable_user_jop)
{
	assert(thread);
	if (disable_user_jop) {
		thread->machine.arm_machine_flags |= ARM_MACHINE_THREAD_DISABLE_USER_JOP;
	} else {
		thread->machine.arm_machine_flags &= ~ARM_MACHINE_THREAD_DISABLE_USER_JOP;
	}
}

void
ml_task_set_rop_pid(task_t task, task_t parent_task, boolean_t inherit)
{
	if (inherit) {
		task->rop_pid = parent_task->rop_pid;
	} else {
		task->rop_pid = early_random();
	}
}

/**
 * jop_pid may be inherited from the parent task or generated inside the shared
 * region.  Unfortunately these two parameters are available at very different
 * times during task creation, so we need to split this into two steps.
 */
void
ml_task_set_jop_pid(task_t task, task_t parent_task, boolean_t inherit, boolean_t disable_user_jop)
{
	if (inherit) {
		task->jop_pid = parent_task->jop_pid;
	} else if (disable_user_jop) {
		task->jop_pid = ml_non_arm64e_user_jop_pid();
	} else {
		task->jop_pid = ml_default_jop_pid();
	}
}

void
ml_task_set_jop_pid_from_shared_region(task_t task, boolean_t disable_user_jop)
{
	if (disable_user_jop) {
		task->jop_pid = ml_non_arm64e_user_jop_pid();
		return;
	}

	vm_shared_region_t sr = vm_shared_region_get(task);
	/*
	 * If there's no shared region, we can assign the key arbitrarily.  This
	 * typically happens when Mach-O image activation failed part of the way
	 * through, and this task is in the middle of dying with SIGKILL anyway.
	 */
	if (__improbable(!sr)) {
		task->jop_pid = early_random();
		return;
	}
	vm_shared_region_deallocate(sr);

	/*
	 * Similarly we have to worry about jetsam having killed the task and
	 * already cleared the shared_region_id.
	 */
	task_lock(task);
	if (task->shared_region_id != NULL) {
		task->jop_pid = shared_region_find_key(task->shared_region_id);
	} else {
		task->jop_pid = early_random();
	}
	task_unlock(task);
}

void
ml_thread_set_jop_pid(thread_t thread, task_t task)
{
	thread->machine.jop_pid = task->jop_pid;
}
#endif /* defined(HAS_APPLE_PAC) */

#if DEVELOPMENT || DEBUG
static uint64_t minor_badness_suffered = 0;
#endif
void
ml_report_minor_badness(uint32_t __unused badness_id)
{
	#if DEVELOPMENT || DEBUG
	(void)os_atomic_or(&minor_badness_suffered, 1ULL << badness_id, relaxed);
	#endif
}

#if HAS_APPLE_PAC
/**
 * Emulates the poisoning done by ARMv8.3-PAuth instructions on auth failure.
 */
void *
ml_poison_ptr(void *ptr, ptrauth_key key)
{
	bool b_key = key & (1ULL << 0);
	uint64_t error_code;
	if (b_key) {
		error_code = 2;
	} else {
		error_code = 1;
	}

	bool kernel_pointer = (uintptr_t)ptr & (1ULL << 55);
	bool data_key = key & (1ULL << 1);
	/* When PAC is enabled, only userspace data pointers use TBI, regardless of boot parameters */
	bool tbi = data_key && !kernel_pointer;
	unsigned int poison_shift;
	if (tbi) {
		poison_shift = 53;
	} else {
		poison_shift = 61;
	}

	uintptr_t poisoned = (uintptr_t)ptr;
	poisoned &= ~(3ULL << poison_shift);
	poisoned |= error_code << poison_shift;
	return (void *)poisoned;
}
#endif /* HAS_APPLE_PAC */

#ifdef CONFIG_XNUPOST
void
ml_expect_fault_begin(expected_fault_handler_t expected_fault_handler, uintptr_t expected_fault_addr)
{
	thread_t thread = current_thread();
	thread->machine.expected_fault_handler = expected_fault_handler;
	thread->machine.expected_fault_addr = expected_fault_addr;
	thread->machine.expected_fault_pc = 0;
}

/** Expect an exception to be thrown at EXPECTED_FAULT_PC */
void
ml_expect_fault_pc_begin(expected_fault_handler_t expected_fault_handler, uintptr_t expected_fault_pc)
{
	thread_t thread = current_thread();
	thread->machine.expected_fault_handler = expected_fault_handler;
	thread->machine.expected_fault_addr = 0;
	uintptr_t raw_func = (uintptr_t)ptrauth_strip(
		(void *)expected_fault_pc,
		ptrauth_key_function_pointer);
	thread->machine.expected_fault_pc = raw_func;
}

void
ml_expect_fault_end(void)
{
	thread_t thread = current_thread();
	thread->machine.expected_fault_handler = NULL;
	thread->machine.expected_fault_addr = 0;
	thread->machine.expected_fault_pc = 0;
}
#endif /* CONFIG_XNUPOST */

void
ml_hibernate_active_pre(void)
{
#if HIBERNATION
	if (kIOHibernateStateWakingFromHibernate == gIOHibernateState) {

		hibernate_rebuild_vm_structs();

#if CONFIG_SPTM
		/* Tell the pmap that hibernation restoration has started. */
		extern secure_hmac_hib_state_t pmap_hibernation_state;
		pmap_hibernation_state = SECURE_HMAC_HIB_RESTORE;
#endif /* CONFIG_SPTM */
	}
#endif /* HIBERNATION */
}

void
ml_hibernate_active_post(void)
{
#if HIBERNATION
	if (kIOHibernateStateWakingFromHibernate == gIOHibernateState) {
		hibernate_machine_init();
		hibernate_vm_lock_end();
		current_cpu_datap()->cpu_hibernate = 0;
	}
#endif /* HIBERNATION */
}

/**
 * Return back a machine-dependent array of address space regions that should be
 * reserved by the VM (pre-mapped in the address space). This will prevent user
 * processes from allocating or deallocating from within these regions.
 *
 * @param vm_is64bit True if the process has a 64-bit address space.
 * @param regions An out parameter representing an array of regions to reserve.
 *
 * @return The number of reserved regions returned through `regions`.
 */
size_t
ml_get_vm_reserved_regions(bool vm_is64bit, const struct vm_reserved_region **regions)
{
	assert(regions != NULL);

	/**
	 * Reserved regions only apply to 64-bit address spaces. This is because
	 * we only expect to grow the maximum user VA address on 64-bit address spaces
	 * (we've essentially already reached the max for 32-bit spaces). The reserved
	 * regions should safely fall outside of the max user VA for 32-bit processes.
	 */
	if (vm_is64bit) {
		*regions = vm_reserved_regions;
		return ARRAY_COUNT(vm_reserved_regions);
	} else {
		/* Don't reserve any VA regions on arm64_32 processes. */
		*regions = NULL;
		return 0;
	}
}

/* These WFE recommendations are expected to be updated on a relatively
 * infrequent cadence, possibly from a different cluster, hence
 * false cacheline sharing isn't expected to be material
 */
static uint64_t arm64_cluster_wfe_recs[MAX_CPU_CLUSTERS];

uint32_t
ml_update_cluster_wfe_recommendation(uint32_t wfe_cluster_id, uint64_t wfe_timeout_abstime_interval, __unused uint64_t wfe_hint_flags)
{
	assert(wfe_cluster_id < MAX_CPU_CLUSTERS);
	assert(wfe_timeout_abstime_interval <= ml_wfe_hint_max_interval);
	os_atomic_store(&arm64_cluster_wfe_recs[wfe_cluster_id], wfe_timeout_abstime_interval, relaxed);
	return 0; /* Success */
}

#if DEVELOPMENT || DEBUG
int wfe_rec_max = 0;
int wfe_rec_none = 0;
uint64_t wfe_rec_override_mat = 0;
uint64_t wfe_rec_clamp = 0;
#endif

uint64_t
ml_cluster_wfe_timeout(uint32_t wfe_cluster_id)
{
	/* This and its consumer does not synchronize vis-a-vis updates
	 * of the recommendation; races are acceptable.
	 */
	uint64_t wfet = os_atomic_load(&arm64_cluster_wfe_recs[wfe_cluster_id], relaxed);
#if DEVELOPMENT || DEBUG
	if (wfe_rec_clamp) {
		wfet = MIN(wfe_rec_clamp, wfet);
	}

	if (wfe_rec_max) {
		for (int i = 0; i < MAX_CPU_CLUSTERS; i++) {
			if (arm64_cluster_wfe_recs[i] > wfet) {
				wfet = arm64_cluster_wfe_recs[i];
			}
		}
	}

	if (wfe_rec_none) {
		wfet = 0;
	}

	if (wfe_rec_override_mat) {
		wfet = wfe_rec_override_mat;
	}
#endif
	return wfet;
}

__pure2 bool
ml_addr_in_non_xnu_stack(__unused uintptr_t addr)
{
#if CONFIG_SPTM
	/**
	 * If the address is within one of the SPTM-allocated per-cpu stacks, then
	 * return true.
	 */
	if ((addr >= SPTMArgs->cpu_stack_papt_start) &&
	    (addr < SPTMArgs->cpu_stack_papt_end)) {
		return true;
	}

	/**
	 * If the address is within one of the TXM thread stacks, then return true.
	 * The SPTM guarantees that these stacks are virtually contiguous.
	 */
	if ((addr >= SPTMArgs->txm_thread_stacks[0]) &&
	    (addr < SPTMArgs->txm_thread_stacks[MAX_CPUS - 1])) {
		return true;
	}

	return false;
#elif XNU_MONITOR
	return (addr >= (uintptr_t)pmap_stacks_start) && (addr < (uintptr_t)pmap_stacks_end);
#else
	return false;
#endif /* CONFIG_SPTM || XNU_MONITOR */
}

uint64_t
ml_get_backtrace_pc(struct arm_saved_state *state)
{
	assert((state != NULL) && is_saved_state64(state));

#if CONFIG_SPTM
	/**
	 * On SPTM-based systems, when a non-XNU domain (e.g., SPTM) is interrupted,
	 * the PC value saved into the state is not the actual PC at the interrupted
	 * point, but a fixed value to a handler that knows how to re-enter the
	 * interrupted domain. The interrupted domain's actual PC value is saved
	 * into x14, so let's return that instead.
	 */
	if (ml_addr_in_non_xnu_stack(get_saved_state_fp(state))) {
		return saved_state64(state)->x[14];
	}
#endif /* CONFIG_SPTM */

	return get_saved_state_pc(state);
}


/**
 * Panic because an ARM saved-state accessor expected user saved-state but was
 * passed non-user saved-state.
 *
 * @param ss invalid saved-state (CPSR.M != EL0)
 */
void
ml_panic_on_invalid_old_cpsr(const arm_saved_state_t *ss)
{
	panic("invalid CPSR in user saved-state %p", ss);
}

/**
 * Panic because an ARM saved-state accessor was passed user saved-state and
 * asked to assign a non-user CPSR.
 *
 * @param ss original EL0 saved-state
 * @param cpsr invalid new CPSR value (CPSR.M != EL0)
 */
void
ml_panic_on_invalid_new_cpsr(const arm_saved_state_t *ss, uint32_t cpsr)
{
	panic("attempt to set non-user CPSR %#010x on user saved-state %p", cpsr, ss);
}

#if HAS_MTE

#if APPLEVIRTUALPLATFORM
static SECURITY_READ_ONLY_LATE(bool) have_apple_mte_tag_generator;
#else
static const bool have_apple_mte_tag_generator = true;
#endif

static uint64_t
arm_mte_random_rgsr_el1_seed(void)
{
	uint64_t seed;
	/*
	 * RGSR_EL1.SEED must be non-zero.  Otherwise the LFSR used during
	 * random tag generation will just produce an endless stream of 0 bits.
	 */
	do {
		seed = early_random();
		if (have_apple_mte_tag_generator) {
			seed &= RGSR_EL1_SEED_RRND_1_MASK;
			seed |= (0b111 << RGSR_EL1_SEED_OFFSET);
		} else {
			seed &= RGSR_EL1_SEED_RRND_0_MASK;
		}
	} while (seed == 0);
	return seed;
}

void
arm_mte_tag_generator_init(bool is_boot_cpu)
{
#if APPLEVIRTUALPLATFORM
	if (is_boot_cpu) {
		uint64_t aidr_mtever = __builtin_arm_rsr64("AIDR_EL1") & AIDR_MTEVER_MASK;
		if (aidr_mtever == AIDR_MTEVER_V1) {
			have_apple_mte_tag_generator = true;
		}
	}
#else
#pragma unused(is_boot_cpu)
#endif

	/*
	 * Note: ARM guarantees that all accesses to RGSR_EL1 occur in program
	 * order relative to other instructions.  So no barriers are needed to
	 * ensure that the GCR_EL1 write is ordered before the RGSR_EL1 write,
	 * or that the RGSR_EL1 write is ordered before any instructions that
	 * use RGSR_EL1 to generate tags.
	 */
	if (have_apple_mte_tag_generator) {
		uint64_t gcr_el1 = __builtin_arm_rsr64("GCR_EL1");
		gcr_el1 |= GCR_EL1_RRND;
		__builtin_arm_wsr64("GCR_EL1", gcr_el1);
	}

	uint64_t seed = is_boot_cpu ? arm_mte_random_rgsr_el1_seed() : getCpuDatap()->mte_rgsr_el1_seed;
	__builtin_arm_wsr64("RGSR_EL1", seed);
}
#endif /* HAS_MTE */

/**
 * Explicitly preallocates a floating point save area.
 * This is a noop on ARM because preallocation isn't required at this time.
 */
void
ml_fp_save_area_prealloc(void)
{
}


void
ml_task_post_signature_processing_hook(__unused task_t task)
{
	/**
	 * Have an acquire barrier here to make sure the machine flags read that is going
	 * to happen below is not speculated before the task->t_returnwaitflags earlier
	 * in task_wait_to_return().
	 */
	os_atomic_thread_fence(acquire);

#if !__ARM_KERNEL_PROTECT__
	/*
	 * If process_signature() added the x18 thread preservation flags
	 * only now, we may not run through machine_switch_cpu_data() to
	 * properly set up TPIDR_EL0 before the thread actually gets to
	 * run in userspace, because it already is the current thread
	 * after all. So we do that here, now.
	 *
	 * It may seem weird that the thread got scheduled, and is
	 * effectively running, before process_signature() actually set up
	 * critical properties of it through processing of the code
	 * signature, but a thread in that state only waits on a
	 * turnstile, nothing else. (TCRW_CLEAR_INITIAL_WAIT)
	 */
	thread_t thread = current_thread();
	uint32_t flags = thread->machine.arm_machine_flags;

	if (flags & (ARM_MACHINE_THREAD_PRESERVE_X18_SAVE | ARM_MACHINE_THREAD_PRESERVE_X18_INITIAL)) {
		uint64_t tpidr = __builtin_arm_rsr64("TPIDR_EL0");
		if (!(tpidr & MACHDEP_TPIDR_FLAG_PRESERVE_X18)) {
			tpidr |= MACHDEP_TPIDR_FLAG_PRESERVE_X18;
			__builtin_arm_wsr64("TPIDR_EL0", tpidr);
		}
	}

	/* Clear INITIAL now that we've processed it */
	if (flags & ARM_MACHINE_THREAD_PRESERVE_X18_INITIAL) {
		thread->machine.arm_machine_flags &= ~ARM_MACHINE_THREAD_PRESERVE_X18_INITIAL;
	}
#endif /* !__ARM_KERNEL_PROTECT__ */

}

#if HAS_MTE
/**
 * Gets a flag indicating whether a thread should have MTE tag access disabled,
 * even when the current map has MTE tag access enabled.
 *
 * @param thread the thread to inspect
 * @returns whether to override MTE tag access for this thread
 */
bool
ml_thread_get_sec_override(thread_t thread)
{
	return thread->machine.sec_override;
}

/**
 * Sets a flag on the thread to indicate that MTE tag access should be disabled,
 * even when the current map has MTE tag access enabled.
 *
 * @warning This function is intended to be used by `vm_map_switch_*`, where the
 * caller switches pmaps after setting this flag.  `ml_thread_set_sec_override`
 * and the accompanying `pmap_switch` MUST be called together in a
 * preemption-disabled context.
 *
 * @note Currently this function can only safely update current_thread().
 *
 * @param thread the target thread
 * @param sec_override the new override setting
 */
void
ml_thread_set_sec_override(thread_t thread, bool sec_override)
{
	assert(!preemption_enabled());
	assert(thread == current_thread());
	thread->machine.sec_override = sec_override;
}
#endif /* HAS_MTE */

#if DEVELOPMENT || DEBUG || CONFIG_DTRACE || CONFIG_CSR_FROM_DT
static bool SECURITY_READ_ONLY_LATE(_unsafe_kernel_text_initialized) = false;
static bool SECURITY_READ_ONLY_LATE(_unsafe_kernel_text) = false;

__mockable bool
ml_unsafe_kernel_text(void)
{
	assert(_unsafe_kernel_text_initialized);
	return _unsafe_kernel_text;
}

__startup_func
static void
ml_unsafe_kernel_text_init(void)
{
	/* Grab the values written by iBoot. */

	DTEntry         entry;
	const void      *value;
	unsigned int    size;
	if (SecureDTLookupEntry(0, "/chosen", &entry) == kSuccess &&
	    SecureDTGetProperty(entry, "kernel-ctrr-to-be-enabled", &value, &size) == kSuccess &&
	    size == sizeof(int)) {
		_unsafe_kernel_text_initialized = true;
		_unsafe_kernel_text = (0 == *(const int *)value);
	}
#ifdef BCM2837
	else {
		/* port: the device tree carries no iBoot CTRR property; kernel text is never writable here */
		_unsafe_kernel_text_initialized = true;
		_unsafe_kernel_text = false;
	}
#endif
}
STARTUP(TUNABLES, STARTUP_RANK_FIRST, ml_unsafe_kernel_text_init);

#else /* DEVELOPMENT || DEBUG || CONFIG_DTRACE || CONFIG_CSR_FROM_DT */
bool
ml_unsafe_kernel_text(void)
{
	/* Kernel text is never writable under these configs. */
	return false;
}
#endif /* DEVELOPMENT || DEBUG || CONFIG_DTRACE || CONFIG_CSR_FROM_DT */
