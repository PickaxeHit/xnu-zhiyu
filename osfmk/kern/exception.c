/*
 * Copyright (c) 2000-2024 Apple Computer, Inc. All rights reserved.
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
/*
 * @OSF_COPYRIGHT@
 */
/*
 * Mach Operating System
 * Copyright (c) 1991,1990,1989,1988,1987 Carnegie Mellon University
 * All Rights Reserved.
 *
 * Permission to use, copy, modify and distribute this software and its
 * documentation is hereby granted, provided that both the copyright
 * notice and this permission notice appear in all copies of the
 * software, derivative works or modified versions, and any portions
 * thereof, and that both notices appear in supporting documentation.
 *
 * CARNEGIE MELLON ALLOWS FREE USE OF THIS SOFTWARE IN ITS "AS IS"
 * CONDITION.  CARNEGIE MELLON DISCLAIMS ANY LIABILITY OF ANY KIND FOR
 * ANY DAMAGES WHATSOEVER RESULTING FROM THE USE OF THIS SOFTWARE.
 *
 * Carnegie Mellon requests users of this software to return to
 *
 *  Software Distribution Coordinator  or  Software.Distribution@CS.CMU.EDU
 *  School of Computer Science
 *  Carnegie Mellon University
 *  Pittsburgh PA 15213-3890
 *
 * any improvements or extensions that they make and grant Carnegie Mellon
 * the rights to redistribute these changes.
 */
/*
 */

#include <mach/mach_types.h>
#include <mach/boolean.h>
#include <mach/kern_return.h>
#include <mach/message.h>
#include <mach/port.h>
#include <mach/mig_errors.h>
#include <mach/task.h>
#include <mach/thread_status.h>
#include <mach/exception_types.h>
#include <mach/exc.h>
#include <mach/mach_exc.h>

#include <ipc/port.h>
#include <ipc/ipc_entry.h>
#include <ipc/ipc_object.h>
#include <ipc/ipc_notify.h>
#include <ipc/ipc_pset.h>
#include <ipc/ipc_machdep.h>

#include <kern/ipc_tt.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <kern/processor.h>
#include <kern/sched.h>
#include <kern/sched_prim.h>
#include <kern/host.h>
#include <kern/misc_protos.h>
#include <kern/ux_handler.h>
#include <kern/task_ident.h>
#include <kern/exception_policy.h>

#include <vm/vm_map_xnu.h>
#include <vm/vm_kern_xnu.h>
#include <vm/vm_map.h>
#include <sys/reason.h>
#include <security/mac_mach_internal.h>
#include <string.h>

#include <pexpert/pexpert.h>

#include <os/log.h>
#include <os/system_event_log.h>

#include <libkern/coreanalytics/coreanalytics.h>

#include <sys/code_signing.h> /* for developer mode state */

bool panic_on_exception_triage = false;

/* Not used in coded, only for inspection during debugging */
unsigned long c_thr_exc_raise = 0;
unsigned long c_thr_exc_raise_identity_token = 0;
unsigned long c_thr_exc_raise_state_identity_token = 0;
unsigned long c_thr_exc_raise_state = 0;
unsigned long c_thr_exc_raise_state_id = 0;
unsigned long c_thr_exc_raise_backtrace = 0;

/* forward declarations */
kern_return_t exception_deliver(
	thread_t                thread,
	exception_type_t        exception,
	mach_exception_data_t   code,
	mach_msg_type_number_t  codeCnt,
	struct exception_action *excp,
	lck_mtx_t                       *mutex);

#ifdef MACH_BSD
kern_return_t bsd_exception(
	exception_type_t        exception,
	mach_exception_data_t   code,
	mach_msg_type_number_t  codeCnt);
#endif /* MACH_BSD */

#ifdef MACH_BSD
extern int      proc_selfpid(void);
extern char     *proc_name_address(struct proc *p);
#endif /* MACH_BSD */

#if (DEVELOPMENT || DEBUG)
TUNABLE_WRITEABLE(unsigned int, exception_log_max_pid, "exception_log_max_pid", 0);
#endif /* (DEVELOPMENT || DEBUG) */

/*
 * Virtual machine boards: boot-arg crash-log=1 prints the user backtrace of a thread raising a fatal exception
 * (bad access, bad instruction, arithmetic, breakpoint, guard, crash) with the slid shared cache base and the main
 * image address, so that daemons dying with SIGTRAP or SIGABRT can be symbolized on the host.
 */
#if defined(__arm64__) && defined(MACH_BSD)
#include <kern/backtrace.h>
#include <os/hash.h>
#include <vm/vm_shared_region.h>
#include <vm/vm_shared_region_xnu.h>

static TUNABLE(bool, virt_crash_log, "crash-log", false);

#define VIRT_CRASH_FRAMES 48

/* port: where TASK's dyld shared cache is mapped (crash-log and driver backtraces print it to symbolize the frames) */
static uint64_t
virt_shared_cache_base(task_t task)
{
	vm_shared_region_t shared_region = vm_shared_region_get(task);
	uint64_t base = 0;

	if (shared_region != NULL) {
		base = shared_region->sr_base_address + shared_region->sr_first_mapping;
		vm_shared_region_deallocate(shared_region);
	}
	return base;
}

static void
virt_crash_log_thread(exception_type_t exception, mach_exception_data_t code, mach_msg_type_number_t codeCnt,
    thread_t thread)
{
	uintptr_t frames[VIRT_CRASH_FRAMES];
	struct backtrace_user_info info = BTUINFO_INIT;
	struct arm_saved_state *state;
	uint64_t cache_base = 0;
	task_t task = current_task();
	void *proc = get_bsdtask_info(task);
	unsigned int count;
	int pid = task_pid(task);
	const char *name = proc ? proc_name_address(proc) : "?";

	if (!virt_crash_log || thread != current_thread() || task == kernel_task) {
		return;
	}
	switch (exception & ~(EXC_PTRAUTH_BIT | EXC_MAY_BE_UNRECOVERABLE_BIT)) {
	case EXC_BAD_ACCESS:
	case EXC_BAD_INSTRUCTION:
	case EXC_ARITHMETIC:
	case EXC_BREAKPOINT:
	case EXC_GUARD:
	case EXC_CRASH:
		break;
	default:
		return;
	}
	cache_base = virt_shared_cache_base(task);
	state = find_user_regs(thread);
	printf("crash: pid %d %s exc %d code 0x%llx 0x%llx cache 0x%llx main 0x%llx\n", pid, name, exception,
	    (unsigned long long)(codeCnt > 0 ? code[0] : 0), (unsigned long long)(codeCnt > 1 ? code[1] : 0),
	    (unsigned long long)cache_base, (unsigned long long)task->mach_header_vm_address);
	if (state != NULL) {
		printf("crash: pid %d pc 0x%llx lr 0x%llx sp 0x%llx fp 0x%llx far 0x%llx esr 0x%x\n", pid,
		    (unsigned long long)get_saved_state_pc(state), (unsigned long long)get_saved_state_lr(state),
		    (unsigned long long)get_saved_state_sp(state), (unsigned long long)get_saved_state_fp(state),
		    (unsigned long long)get_saved_state_far(state), get_saved_state_esr(state));
		for (unsigned int r = 0; r < 29; r += 4) {
			printf("crash: pid %d x%u 0x%llx 0x%llx 0x%llx 0x%llx\n", pid, r, (unsigned long long)get_saved_state_reg(state, r),
			    (unsigned long long)get_saved_state_reg(state, r + 1), (unsigned long long)get_saved_state_reg(state, r + 2),
			    r + 3 < 29 ? (unsigned long long)get_saved_state_reg(state, r + 3) : 0ULL);
		}
		{
			static const unsigned int dump_regs[] = {19, 0};
			for (unsigned int d = 0; d < 2; d++) {
				uint64_t address = get_saved_state_reg(state, dump_regs[d]) & 0x7fffffffffULL;   /* 39-bit user VA, PAC bits above */
				uint64_t words[8];
				if (copyin(address, words, sizeof(words)) == 0) {
					printf("crash: pid %d mem x%u 0x%llx: %llx %llx %llx %llx %llx %llx %llx %llx\n", pid, dump_regs[d],
					    (unsigned long long)address, (unsigned long long)words[0], (unsigned long long)words[1],
					    (unsigned long long)words[2], (unsigned long long)words[3], (unsigned long long)words[4],
					    (unsigned long long)words[5], (unsigned long long)words[6], (unsigned long long)words[7]);
				} else {
					printf("crash: pid %d mem x%u 0x%llx unreadable\n", pid, dump_regs[d], (unsigned long long)address);
				}
			}
		}
		extern uint64_t virt_region_path(task_t, uint64_t, char *, int, uint64_t *);
		static char path[160];
		uint64_t size, start;
		start = virt_region_path(task, get_saved_state_pc(state), path, sizeof(path), &size);
		printf("crash: pid %d pc in 0x%llx+0x%llx %s\n", pid, (unsigned long long)start, (unsigned long long)size, path);
		start = virt_region_path(task, get_saved_state_lr(state), path, sizeof(path), &size);
		printf("crash: pid %d lr in 0x%llx+0x%llx %s\n", pid, (unsigned long long)start, (unsigned long long)size, path);
		start = virt_region_path(task, get_saved_state_far(state), path, sizeof(path), &size);
		printf("crash: pid %d far in 0x%llx+0x%llx %s\n", pid, (unsigned long long)start, (unsigned long long)size, path);
		start = virt_region_path(task, get_saved_state_reg(state, 0) & 0x7fffffffffULL, path, sizeof(path), &size);
		printf("crash: pid %d x0 in 0x%llx+0x%llx %s\n", pid, (unsigned long long)start, (unsigned long long)size, path);
	}
	count = backtrace_user(frames, VIRT_CRASH_FRAMES, NULL, &info);
	for (unsigned int i = 0; i < count; i += 4) {
		printf("crash: pid %d #%u 0x%lx 0x%lx 0x%lx 0x%lx\n", pid, i, frames[i],
		    i + 1 < count ? frames[i + 1] : 0, i + 2 < count ? frames[i + 2] : 0, i + 3 < count ? frames[i + 3] : 0);
	}
	if (info.btui_error != 0) {
		printf("crash: pid %d backtrace error %d after %u frames\n", pid, info.btui_error, count);
	}
}

/* port: the current thread's user frames, after TAG (bring-up diagnostic for drivers: which client call reached them) */
void
virt_log_user_backtrace(const char *tag)
{
	uintptr_t frames[24];
	struct backtrace_user_info info = BTUINFO_INIT;
	task_t task = current_task();
	void *proc = get_bsdtask_info(task);
	unsigned int count;

	if (task == kernel_task) {
		printf("%s: from the kernel\n", tag);
		return;
	}
	count = backtrace_user(frames, 24, NULL, &info);
	printf("%s: pid %d %s cache 0x%llx main 0x%llx\n", tag, task_pid(task), proc ? proc_name_address(proc) : "?",
	    (unsigned long long)virt_shared_cache_base(task), (unsigned long long)task->mach_header_vm_address);
	for (unsigned int i = 0; i < count; i += 4) {
		printf("%s: #%u 0x%lx 0x%lx 0x%lx 0x%lx\n", tag, i, frames[i], i + 1 < count ? frames[i + 1] : 0,
		    i + 2 < count ? frames[i + 2] : 0, i + 3 < count ? frames[i + 3] : 0);
	}
}

/*
 * Virtual machine boards: boot-arg sample-pid=<pid> [sample-period=<seconds>] prints, every period, one line per thread of that
 * process (state, wait event, user pc/lr/sp/fp) to the message buffer: where a stuck launchd is waiting. sample-name=<name> samples
 * the first process of that name instead (looked up every period, for a daemon whose pid is not known in advance).
 */
#include <kern/thread_call.h>
#include <kern/timer_call.h>
#include <arm/cpu_data_internal.h>
#include <kern/queue.h>
extern void *proc_find(int pid);
extern void proc_rele(void *p);
extern task_t proc_task(void *p);
extern const char *virt_thread_wmesg(thread_t);
extern uint64_t virt_region_path(task_t, uint64_t, char *, int, uint64_t *);

static TUNABLE(int, virt_sample_pid, "sample-pid", 0);
static TUNABLE_STR(virt_sample_name, 128, "sample-name", "");
static int virt_sample_now;   /* the pid sampled this period (the tunables are read-only after startup) */
extern const char *proc_best_name(struct proc *p);   /* as osfmk/vm/vm_protos.h */
static TUNABLE(uint32_t, virt_sample_period, "sample-period", 5);
static thread_call_t virt_sample_call;

/* one process's threads (task_lock'd); proc NULL with sample-pid=-1: the kernel task */
static void
virt_sample_proc(void *proc)
{
	if (proc != NULL || (virt_sample_pid < 0 && virt_sample_name[0] == '\0')) {
		task_t task = proc != NULL ? proc_task(proc) : kernel_task;
		thread_t thread;
		static struct {
			uint64_t tid, pc, lr, sp, fp, wait;
			uint64_t kframes[16];
			unsigned int kcount;
			uint32_t state;
			int pri;
			const char *msg;
		} seen[128];
		unsigned int n = 0, total = 0;

		task_lock(task);
		queue_iterate(&task->threads, thread, thread_t, task_threads) {
			struct arm_saved_state *state = find_user_regs(thread);
			total++;
			if (n < 128) {
				seen[n].tid = thread_tid(thread);
				seen[n].state = thread->state;
				seen[n].wait = (uint64_t)thread->wait_event;
				seen[n].pri = thread->sched_pri;
				seen[n].msg = virt_thread_wmesg(thread);
				seen[n].pc = state ? get_saved_state_pc(state) : 0;
				seen[n].lr = state ? get_saved_state_lr(state) : 0;
				seen[n].sp = state ? get_saved_state_sp(state) : 0;
				seen[n].fp = state ? get_saved_state_fp(state) : 0;
				seen[n].kcount = 0;
				if ((thread->state & TH_RUN) == 0 && thread->kernel_stack != 0 && thread->machine.kstackptr != NULL) {
					struct arm_kernel_saved_state *ks = (struct arm_kernel_saved_state *)thread->machine.kstackptr;
					uint64_t fp = ks->fp;
					seen[n].kframes[seen[n].kcount++] = VM_KERNEL_STRIP_PTR(ks->lr);
					while (seen[n].kcount < 16 && fp >= thread->kernel_stack && fp + 16 <= thread->kernel_stack + KERNEL_STACK_SIZE && (fp & 7) == 0) {
						seen[n].kframes[seen[n].kcount++] = VM_KERNEL_STRIP_PTR(((uint64_t *)fp)[1]);
						fp = ((uint64_t *)fp)[0];
					}
				}
				n++;
			}
		}
		task_unlock(task);
		for (unsigned int i = 0; i < n; i++) {
			static char path[160];
			uint64_t size, start;
			printf("sample: pid %d tid %llu state 0x%x wait 0x%llx msg %s main 0x%llx pri %d pc 0x%llx lr 0x%llx sp 0x%llx fp 0x%llx\n",
			    virt_sample_now, seen[i].tid, seen[i].state, seen[i].wait, seen[i].msg, (unsigned long long)task->mach_header_vm_address,
			    seen[i].pri, seen[i].pc, seen[i].lr, seen[i].sp, seen[i].fp);
			for (unsigned int k = 0; k < seen[i].kcount; k++) {
				printf("sample:   k%u 0x%llx\n", k, (unsigned long long)seen[i].kframes[k]);
			}
			if (seen[i].pc != 0 && task->mach_header_vm_address != 0) {
				start = virt_region_path(task, seen[i].pc, path, sizeof(path), &size);
				printf("sample:   pc in 0x%llx+0x%llx %s\n", (unsigned long long)start, (unsigned long long)size, path);
				start = virt_region_path(task, seen[i].lr, path, sizeof(path), &size);
				printf("sample:   lr in 0x%llx+0x%llx %s\n", (unsigned long long)start, (unsigned long long)size, path);
				/* the user frame records (fp, lr) from fp: where a waiting process waits */
				uint64_t ufp = seen[i].fp;
				for (unsigned int u = 0; u < 24 && ufp != 0 && (ufp & 7) == 0; u++) {
					uint64_t frame[2];
					if (copyinmap(get_task_map(task), ufp, frame, sizeof(frame)) != KERN_SUCCESS || frame[1] == 0) {
						break;
					}
					printf("sample:   u%u 0x%llx\n", u, (unsigned long long)(frame[1] & ((1ULL << 47) - 1)));
					if (frame[0] <= ufp) {
						break;
					}
					ufp = frame[0];
				}
			}
		}
		printf("sample: pid %d %u threads\n", virt_sample_now, total);
		if (proc != NULL) {
			proc_rele(proc);
		}
	}
}

/* sample-name=NAME[,NAME...]: the first process of each name */
static void
virt_sample_run(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	void *proc = NULL;
	virt_sample_now = virt_sample_pid;
	if (virt_sample_name[0] != '\0') {
		for (const char *n = virt_sample_name; *n;) {
			size_t l = 0;
			while (n[l] && n[l] != ',') {
				l++;
			}
			proc = NULL;
			virt_sample_now = 0;
			for (int pid = 1; l && pid < 4000 && proc == NULL; pid++) {
				proc = proc_find(pid);
				if (proc != NULL) {
					const char *name = proc_best_name((struct proc *)proc);
					if (strlen(name) == l && strncmp(name, n, l) == 0) {
						virt_sample_now = pid;
					} else {
						proc_rele(proc);
						proc = NULL;
					}
				}
			}
			if (proc != NULL) {
				virt_sample_proc(proc);
			}
			n += l + (n[l] == ',');
		}
	} else {
		if (virt_sample_pid > 0) {
			proc = proc_find(virt_sample_pid);
		}
		virt_sample_proc(proc);
	}
	uint64_t deadline;
	clock_interval_to_deadline(virt_sample_period, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(virt_sample_call, deadline);
}

__startup_func
static void
virt_sample_init(void)
{
	if (virt_sample_pid != 0 || virt_sample_name[0] != '\0') {
		uint64_t deadline;
		virt_sample_call = thread_call_allocate(virt_sample_run, NULL);
		clock_interval_to_deadline(virt_sample_period, NSEC_PER_SEC, &deadline);
		thread_call_enter_delayed(virt_sample_call, deadline);
	}
}
STARTUP(THREAD_CALL, STARTUP_RANK_LAST, virt_sample_init);

/*
 * Virtual machine boards: boot-arg pc-sample=<seconds> profiles the guest from the timer interrupt (rtclock_intr calls
 * virt_pc_sample with the interrupted pc). Every period it prints the samples spent idle, in user space and in the kernel, the
 * processes with the most samples (kernel and user) and the hottest kernel pcs (16-byte granules), then starts again: where the
 * CPU time of a guest that keeps every vCPU busy goes.
 */
static TUNABLE(uint32_t, virt_pc_sample_period, "pc-sample", 0);
#define VIRT_PC_SLOTS 4096
#define VIRT_PC_TASKS 64
static struct virt_pc_bin { uint64_t pc; uint32_t count; } *virt_pc_hist;   /* VIRT_PC_SLOTS, allocated: static data must stay small */
static struct { task_t task; uint32_t kernel, user; char name[20]; } virt_pc_tasks[VIRT_PC_TASKS];
static uint32_t virt_pc_idle, virt_pc_user, virt_pc_kernel, virt_pc_lost;
static uint32_t virt_pc_early, virt_pc_decrementer[33];
uint32_t virt_timer_past[3 + RUNNING_TIMER_MAX];
uint64_t virt_timer_past_head[3];   /* osfmk/arm/arm_timer.c: deadlines already past when chosen, by source */   /* pops before their deadline; the decrementer programmed, by log2 */
static thread_call_t virt_pc_call;

/* waits armed with a deadline already (nearly) past (osfmk/kern/waitq.c): the kernel stacks that arm them, by count */
#define VIRT_WAIT_STACKS 32
#define VIRT_WAIT_FRAMES 10
static struct virt_wait_stack { task_t task; uint32_t count; uintptr_t frames[VIRT_WAIT_FRAMES]; } *virt_wait_stacks;   /* VIRT_WAIT_STACKS, allocated */
static uint32_t virt_wait_short, virt_wait_lost;
uint64_t virt_wait_short_abs;   /* 50 us: armed this close to now counts as a short wait */
static SIMPLE_LOCK_DECLARE(virt_wait_lock, 0);

static void virt_note_stack(uintptr_t *frames);

void
virt_note_short_wait(void)
{
	uintptr_t frames[VIRT_WAIT_FRAMES] = { 0 };
	backtrace(frames, VIRT_WAIT_FRAMES, NULL, NULL);
	virt_note_stack(frames);
}

/* the table also takes the stacks of samples spinning for a ticket lock (frames[0] VIRT_SPIN_MARK, then the pc and its callers) */
#define VIRT_SPIN_MARK 0x5350494eULL
#define VIRT_SPIN_DEPTH 6

static void
virt_note_stack(uintptr_t *frames)
{
	task_t task = current_task();
	unsigned int h = (unsigned int)(os_hash_kernel_pointer((void *)(frames[2] ^ frames[3] ^ frames[4] ^ (uintptr_t)task)) % VIRT_WAIT_STACKS);
	simple_lock(&virt_wait_lock, LCK_GRP_NULL);   /* the thread lock is held: interrupts are off */
	virt_wait_short++;
	for (unsigned int probe = 0; probe < 8; probe++, h = (h + 1) % VIRT_WAIT_STACKS) {
		if (virt_wait_stacks[h].count == 0) {
			virt_wait_stacks[h].task = task;
			memcpy(virt_wait_stacks[h].frames, frames, VIRT_WAIT_FRAMES * sizeof(*frames));
		}
		if (virt_wait_stacks[h].task == task && memcmp(virt_wait_stacks[h].frames, frames, VIRT_WAIT_FRAMES * sizeof(*frames)) == 0) {
			virt_wait_stacks[h].count++;
			simple_unlock(&virt_wait_lock);
			return;
		}
	}
	virt_wait_lost++;
	simple_unlock(&virt_wait_lock);
}

/*
 * A timer held off while interrupts were masked is taken where ml_set_interrupts_enabled unmasks them: charge such a sample
 * to the code that masked them, the first return address on the frame chain outside the two functions.
 */
static uint64_t
virt_pc_unmasker(uint64_t pc, uint64_t fp, thread_t thread)
{
	extern boolean_t ml_set_interrupts_enabled_with_debug(boolean_t, boolean_t);
	uint64_t first = VM_KERNEL_STRIP_PTR((uint64_t)&ml_set_interrupts_enabled);
	uint64_t last = VM_KERNEL_STRIP_PTR((uint64_t)&ml_set_interrupts_enabled_with_debug) + 0x200;
	uint64_t bottom = thread->kernel_stack, top = bottom + kernel_stack_size;
	for (int depth = 0; depth < 4 && pc >= first && pc < last; depth++) {
		if (fp < bottom || fp + 16 > top || (fp & 7)) {
			break;
		}
		pc = VM_KERNEL_STRIP_PTR(((uint64_t *)fp)[1]);
		fp = ((uint64_t *)fp)[0];
	}
	return pc;
}

/*
 * pc-sample-hz=<n>: sample from a per-CPU timer at n Hz instead of from every timer interrupt. The kernel is tickless: interrupt
 * sampling sees threads that sleep briefly and often, and a thread that computes only when its quantum ends.
 */
static TUNABLE(uint32_t, virt_pc_hz, "pc-sample-hz", 0);
static struct timer_call *virt_pc_timers;   /* one per CPU, armed by the CPU's first timer interrupt */
static uint8_t *virt_pc_armed;
static uint64_t virt_pc_interval;
static void virt_pc_record(uint64_t pc, uint64_t fp, unsigned int user_mode);

static void
virt_pc_tick(timer_call_param_t call, __unused timer_call_param_t p1)
{
	struct arm_saved_state *regs = getCpuDatap()->cpu_int_state;
	if (regs != NULL) {
		virt_pc_record(get_saved_state_pc(regs), get_saved_state_fp(regs), PSR64_IS_USER(get_saved_state_cpsr(regs)));
	}
	timer_call_enter((timer_call_t)call, mach_absolute_time() + virt_pc_interval, TIMER_CALL_SYS_CRITICAL | TIMER_CALL_LOCAL);
}

void
virt_pc_sample(uint64_t pc, uint64_t fp, unsigned int user_mode, uint32_t decrementer, bool due)
{
	if (virt_pc_call == NULL) {
		return;
	}
	if (!due) {
		os_atomic_inc(&virt_pc_early, relaxed);
	}
	os_atomic_inc(&virt_pc_decrementer[decrementer ? 32 - __builtin_clz(decrementer) : 0], relaxed);
	if (virt_pc_timers != NULL) {
		int cpu = cpu_number();
		if (!virt_pc_armed[cpu]) {
			virt_pc_armed[cpu] = 1;
			timer_call_setup(&virt_pc_timers[cpu], virt_pc_tick, &virt_pc_timers[cpu]);
			timer_call_enter(&virt_pc_timers[cpu], mach_absolute_time() + virt_pc_interval, TIMER_CALL_SYS_CRITICAL | TIMER_CALL_LOCAL);
		}
		return;
	}
	virt_pc_record(pc, fp, user_mode);
}

static void
virt_pc_record(uint64_t pc, uint64_t fp, unsigned int user_mode)
{
	thread_t thread = current_thread();
	if (thread == current_processor()->idle_thread) {
		os_atomic_inc(&virt_pc_idle, relaxed);
		return;
	}
	os_atomic_inc(user_mode ? &virt_pc_user : &virt_pc_kernel, relaxed);
	task_t task = get_threadtask(thread);
	unsigned int t = (unsigned int)(((uintptr_t)task >> 6) % VIRT_PC_TASKS);
	for (unsigned int probe = 0; probe < 8; probe++, t = (t + 1) % VIRT_PC_TASKS) {
		if (virt_pc_tasks[t].task == NULL) {   /* named by virt_pc_report: no proc access in the interrupt (nor before bsd_init) */
			os_atomic_cmpxchg(&virt_pc_tasks[t].task, NULL, task, relaxed);
		}
		if (virt_pc_tasks[t].task == task) {
			os_atomic_inc(user_mode ? &virt_pc_tasks[t].user : &virt_pc_tasks[t].kernel, relaxed);
			break;
		}
	}
	if (user_mode) {
		return;
	}
	pc = virt_pc_unmasker(VM_KERNEL_STRIP_PTR(pc), fp, thread);
	extern uintptr_t virt_ticket_contended_start(void);
	uint64_t spin = VM_KERNEL_STRIP_PTR((uint64_t)virt_ticket_contended_start());
	if (virt_wait_stacks != NULL && pc >= spin && pc < spin + 0x204) {   /* hw_lck_ticket_contended: whose lock */
		uintptr_t frames[VIRT_WAIT_FRAMES] = { VIRT_SPIN_MARK, pc };
		uint64_t bottom = thread->kernel_stack, top = bottom + kernel_stack_size;
		for (unsigned int f = 2; f < VIRT_SPIN_DEPTH && fp >= bottom && fp + 16 <= top && (fp & 7) == 0; f++) {
			frames[f] = VM_KERNEL_STRIP_PTR(((uint64_t *)fp)[1]);
			fp = ((uint64_t *)fp)[0];
		}
		virt_note_stack(frames);
	}
	pc &= ~0xfULL;
	unsigned int h = (unsigned int)((pc >> 4) % VIRT_PC_SLOTS);
	for (unsigned int probe = 0; probe < 16; probe++, h = (h + 1) % VIRT_PC_SLOTS) {
		if (virt_pc_hist[h].pc == 0) {
			os_atomic_cmpxchg(&virt_pc_hist[h].pc, 0, pc, relaxed);
		}
		if (virt_pc_hist[h].pc == pc) {
			os_atomic_inc(&virt_pc_hist[h].count, relaxed);
			return;
		}
	}
	os_atomic_inc(&virt_pc_lost, relaxed);
}

static void
virt_pc_report(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	printf("pc-sample: %u idle, %u user, %u kernel (%u kernel pcs not binned)\n", virt_pc_idle, virt_pc_user, virt_pc_kernel, virt_pc_lost);
	printf("pc-sample: %u pops before their deadline; decrementer by log2:", virt_pc_early);
	for (unsigned int b = 0; b < 33; b++) {
		if (virt_pc_decrementer[b] != 0) {
			printf(" %u:%u", b, virt_pc_decrementer[b]);
		}
		virt_pc_decrementer[b] = 0;
	}
	printf("\n");
	virt_pc_early = 0;
	printf("pc-sample: past deadlines: queue %u idle %u running %u (", virt_timer_past[0], virt_timer_past[1], virt_timer_past[2]);
	for (unsigned int i = 0; i < 3 + RUNNING_TIMER_MAX; i++) {
		if (i >= 3) {
			printf(" %u", virt_timer_past[i]);
		}
		virt_timer_past[i] = 0;
	}
	printf(")\n");
	printf("pc-sample: last past queue head: func 0x%llx soft %lld hard %lld (ticks from now)\n", virt_timer_past_head[0],
	    (long long)virt_timer_past_head[1], (long long)virt_timer_past_head[2]);
	{
		/* the idle loop's WFI: entries and the time they actually blocked (0 ticks each = the vCPU is not blocked in WFI) */
		extern uint64_t virt_idle_entries, virt_wfi_entries, virt_wfi_ticks, virt_idle_exit[4];
		uint64_t entries = virt_wfi_entries, ticks = virt_wfi_ticks;
		printf("pc-sample: idle loop %llu entries, %llu WFI, %llu ticks blocked (%llu per WFI)\n",
		    (unsigned long long)virt_idle_entries, (unsigned long long)entries, (unsigned long long)ticks,
		    (unsigned long long)(entries ? ticks / entries : 0));
		printf("pc-sample: idle exits: disallowed %llu wfe-rec %llu prox-timer %llu wfi %llu\n",
		    (unsigned long long)virt_idle_exit[0], (unsigned long long)virt_idle_exit[1],
		    (unsigned long long)virt_idle_exit[2], (unsigned long long)virt_idle_exit[3]);
		extern uint64_t virt_idle_disallowed[2];
		printf("pc-sample: idle disallowed: idle_enable false %llu, SIGPdisabled %llu\n",
		    (unsigned long long)virt_idle_disallowed[0], (unsigned long long)virt_idle_disallowed[1]);
		virt_idle_disallowed[0] = virt_idle_disallowed[1] = 0;
		virt_idle_entries = virt_wfi_entries = virt_wfi_ticks = 0;
		for (unsigned int i = 0; i < 4; i++) {
			virt_idle_exit[i] = 0;
		}
	}
	/* the short waits' stacks: their tasks are named with the sampled ones */
	struct virt_wait_stack waits[VIRT_WAIT_STACKS];
	spl_t s = splsched();
	simple_lock(&virt_wait_lock, LCK_GRP_NULL);
	memcpy(waits, virt_wait_stacks, sizeof(waits));
	bzero(virt_wait_stacks, sizeof(waits));
	uint32_t wait_short = virt_wait_short, wait_lost = virt_wait_lost;
	virt_wait_short = virt_wait_lost = 0;
	simple_unlock(&virt_wait_lock);
	splx(s);
	char wait_names[VIRT_WAIT_STACKS][20];
	/* name the sampled tasks still alive ("exited" for the others) */
	for (unsigned int t = 0; t < VIRT_PC_TASKS; t++) {
		strlcpy(virt_pc_tasks[t].name, "exited", sizeof(virt_pc_tasks[t].name));
	}
	for (unsigned int w = 0; w < VIRT_WAIT_STACKS; w++) {
		strlcpy(wait_names[w], "exited", sizeof(wait_names[w]));
	}
	task_t alive;
	lck_mtx_lock(&tasks_threads_lock);
	queue_iterate(&tasks, alive, task_t, tasks) {
		for (unsigned int t = 0; t < VIRT_PC_TASKS; t++) {
			if (virt_pc_tasks[t].task == alive) {
				void *proc = get_bsdtask_info(alive);
				strlcpy(virt_pc_tasks[t].name, alive == kernel_task || proc == NULL ? "kernel_task" : proc_best_name((struct proc *)proc),
				    sizeof(virt_pc_tasks[t].name));
			}
		}
		for (unsigned int w = 0; w < VIRT_WAIT_STACKS; w++) {
			if (waits[w].count != 0 && waits[w].task == alive) {
				void *proc = get_bsdtask_info(alive);
				strlcpy(wait_names[w], alive == kernel_task || proc == NULL ? "kernel_task" : proc_best_name((struct proc *)proc),
				    sizeof(wait_names[w]));
			}
		}
	}
	lck_mtx_unlock(&tasks_threads_lock);
	for (unsigned int rank = 0; rank < 15; rank++) {
		unsigned int best = VIRT_PC_TASKS;
		for (unsigned int t = 0; t < VIRT_PC_TASKS; t++) {
			if (virt_pc_tasks[t].task != NULL && virt_pc_tasks[t].kernel + virt_pc_tasks[t].user != 0 &&
			    (best == VIRT_PC_TASKS || virt_pc_tasks[t].kernel + virt_pc_tasks[t].user > virt_pc_tasks[best].kernel + virt_pc_tasks[best].user)) {
				best = t;
			}
		}
		if (best == VIRT_PC_TASKS) {
			break;
		}
		printf("pc-sample: task %s kernel %u user %u\n", virt_pc_tasks[best].name, virt_pc_tasks[best].kernel, virt_pc_tasks[best].user);
		virt_pc_tasks[best].kernel = virt_pc_tasks[best].user = 0;
	}
	printf("pc-sample: %u waits armed within 50 us or samples spinning for a ticket lock (%u not binned)\n", wait_short, wait_lost);
	for (unsigned int rank = 0; rank < 12; rank++) {
		unsigned int best = VIRT_WAIT_STACKS;
		for (unsigned int w = 0; w < VIRT_WAIT_STACKS; w++) {
			if (waits[w].count != 0 && (best == VIRT_WAIT_STACKS || waits[w].count > waits[best].count)) {
				best = w;
			}
		}
		if (best == VIRT_WAIT_STACKS) {
			break;
		}
		printf("pc-sample: wait %s %u:", wait_names[best], waits[best].count);
		for (unsigned int f = 0; f < VIRT_WAIT_FRAMES; f++) {
			printf(" 0x%llx", (unsigned long long)VM_KERNEL_STRIP_PTR(waits[best].frames[f]));
		}
		printf("\n");
		waits[best].count = 0;
	}
	for (unsigned int rank = 0; rank < 30; rank++) {
		unsigned int best = VIRT_PC_SLOTS;
		for (unsigned int h = 0; h < VIRT_PC_SLOTS; h++) {
			if (virt_pc_hist[h].count != 0 && (best == VIRT_PC_SLOTS || virt_pc_hist[h].count > virt_pc_hist[best].count)) {
				best = h;
			}
		}
		if (best == VIRT_PC_SLOTS) {
			break;
		}
		printf("pc-sample: pc 0x%llx %u\n", (unsigned long long)virt_pc_hist[best].pc, virt_pc_hist[best].count);
		virt_pc_hist[best].count = 0;
	}
	/* start again (samples racing with the reset are lost or kept, either is fine for a profile) */
	bzero(virt_pc_hist, VIRT_PC_SLOTS * sizeof(*virt_pc_hist));
	for (unsigned int t = 0; t < VIRT_PC_TASKS; t++) {   /* tasks are named again next period: exited ones free their slot */
		virt_pc_tasks[t].kernel = virt_pc_tasks[t].user = 0;
		virt_pc_tasks[t].name[0] = '\0';
		virt_pc_tasks[t].task = NULL;
	}
	virt_pc_idle = virt_pc_user = virt_pc_kernel = virt_pc_lost = 0;
	uint64_t deadline;
	clock_interval_to_deadline(virt_pc_sample_period, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(virt_pc_call, deadline);
}

__startup_func
static void
virt_pc_sample_init(void)
{
	if (virt_pc_sample_period != 0) {
		uint64_t deadline;
		virt_pc_hist = kalloc_data(VIRT_PC_SLOTS * sizeof(*virt_pc_hist), Z_WAITOK | Z_ZERO);   /* no Z_NOFAIL: a kmem-sized request */
		if (virt_pc_hist == NULL) {
			return;
		}
		virt_wait_stacks = kalloc_data(VIRT_WAIT_STACKS * sizeof(*virt_wait_stacks), Z_WAITOK | Z_ZERO);
		if (virt_wait_stacks == NULL) {
			return;
		}
		nanoseconds_to_absolutetime(50 * NSEC_PER_USEC, &virt_wait_short_abs);
		if (virt_pc_hz != 0) {
			unsigned int cpus = (unsigned int)ml_get_max_cpu_number() + 1;
			virt_pc_timers = kalloc_data(cpus * sizeof(*virt_pc_timers), Z_WAITOK | Z_ZERO);
			virt_pc_armed = kalloc_data(cpus, Z_WAITOK | Z_ZERO);
			if (virt_pc_timers == NULL || virt_pc_armed == NULL) {
				return;
			}
			nanoseconds_to_absolutetime(NSEC_PER_SEC / virt_pc_hz, &virt_pc_interval);
		}
		thread_call_t call = thread_call_allocate(virt_pc_report, NULL);
		clock_interval_to_deadline(virt_pc_sample_period, NSEC_PER_SEC, &deadline);
		thread_call_enter_delayed(call, deadline);
		virt_pc_call = call;
	}
}
STARTUP(THREAD_CALL, STARTUP_RANK_LAST, virt_pc_sample_init);
#endif /* __arm64__ && MACH_BSD */

/*
 * Routine: exception_init
 * Purpose:
 *   Global initialization of state for exceptions.
 * Conditions:
 *   None.
 */
void
exception_init(void)
{
	int tmp = 0;

	if (PE_parse_boot_argn("-panic_on_exception_triage", &tmp, sizeof(tmp))) {
		panic_on_exception_triage = true;
	}

#if (DEVELOPMENT || DEBUG)
	if (exception_log_max_pid) {
		printf("Logging all exceptions where pid < exception_log_max_pid (%d)\n", exception_log_max_pid);
	}
#endif /* (DEVELOPMENT || DEBUG) */
}

static TUNABLE(bool, pac_replace_ptrs_user, "pac_replace_ptrs_user", true);

ipc_port_t
exception_port_copy_send(ipc_port_t port)
{
	if (IP_VALID(port)) {
		if (is_ux_handler_port(port)) {
			/* is_ux_handler_port() compares against __DATA_CONST */
			port = ipc_port_copy_send_any(port);
		} else {
			port = ipc_port_copy_send_mqueue(port);
		}
	}
	return port;
}

/*
 *	Routine:	exception_deliver
 *	Purpose:
 *		Make an upcall to the exception server provided.
 *	Conditions:
 *		Nothing locked and no resources held.
 *		Called from an exception context, so
 *		thread_exception_return and thread_kdb_return
 *		are possible.
 *	Returns:
 *		KERN_SUCCESS if the exception was handled
 */
kern_return_t
exception_deliver(
	thread_t                thread,
	exception_type_t        exception,
	mach_exception_data_t   code,
	mach_msg_type_number_t  codeCnt,
	struct exception_action *excp,
	lck_mtx_t               *mutex)
{
	ipc_port_t              exc_port = IPC_PORT_NULL;
	exception_data_type_t   small_code[EXCEPTION_CODE_MAX];
	thread_state_t          new_state = NULL;
	int                     code64;
	int                     behavior;
	int                     flavor;
	kern_return_t           kr = KERN_FAILURE;
	task_t task;
	task_id_token_t task_token;
	audit_token_t audit_token;
	ipc_port_t thread_port = IPC_PORT_NULL,
	    task_port = IPC_PORT_NULL,
	    task_token_port = IPC_PORT_NULL;
	thread_set_status_flags_t get_flags = TSSF_TRANSLATE_TO_USER;
	thread_set_status_flags_t set_flags = TSSF_CHECK_USER_FLAGS;

	/*
	 *  Save work if we are terminating.
	 *  Just go back to our AST handler.
	 */
	if (!thread->active && !thread->inspection) {
		return KERN_SUCCESS;
	}

	/*
	 * If there are no exception actions defined for this entity,
	 * we can't deliver here.
	 */
	if (excp == NULL) {
		return KERN_FAILURE;
	}

	assert(exception < EXC_TYPES_COUNT);
	if (exception >= EXC_TYPES_COUNT) {
		return KERN_FAILURE;
	}

	excp = &excp[exception];

	/*
	 * Snapshot the exception action data under lock for consistency.
	 * Hold a reference to the port over the exception_raise_* calls
	 * so it can't be destroyed.  This seems like overkill, but keeps
	 * the port from disappearing between now and when
	 * ipc_object_copyin_from_kernel is finally called.
	 */
	lck_mtx_lock(mutex);
	exc_port = exception_port_copy_send(excp->port);
	if (!IP_VALID(exc_port)) {
		lck_mtx_unlock(mutex);
		return KERN_FAILURE;
	}
	task = get_threadtask(thread);

	flavor = excp->flavor;
	behavior = excp->behavior;
	if (excp->hardened) {
		/*
		 * On arm64e devices we have protected the pc returned via exception
		 * handlers with PAC. We also want to protect all other thread state
		 * for hardened exceptions to prevent modification of any registers
		 * that could affect control flow integrity sometime in the future.
		 */
		set_flags |= TSSF_ONLY_PC;
	}
	lck_mtx_unlock(mutex);

	code64 = (behavior & MACH_EXCEPTION_CODES);
	behavior &= ~MACH_EXCEPTION_MASK;

	if (!code64) {
		small_code[0] = CAST_DOWN_EXPLICIT(exception_data_type_t, code[0]);
		small_code[1] = CAST_DOWN_EXPLICIT(exception_data_type_t, code[1]);
	}


#if CONFIG_MACF
	/* Now is a reasonably good time to check if the exception action is
	 * permitted for this process, because after this point we will send
	 * the message out almost certainly.
	 * As with other failures, exception_triage_thread will go on
	 * to the next level.
	 */

	/* The global exception-to-signal translation port is safe to be an exception handler. */
	if (is_ux_handler_port(exc_port) == FALSE &&
	    mac_exc_action_check_exception_send(task, excp) != 0) {
		kr = KERN_FAILURE;
		goto out_release_right;
	}
#endif

	if (!ipc_exception_send_allowed(exc_port)) {
		kr = KERN_DENIED;
		goto out_release_right;
	}

	thread->options |= TH_IN_MACH_EXCEPTION;

	switch (behavior) {
	case EXCEPTION_STATE: {
		mach_msg_type_number_t old_state_cnt, new_state_cnt;
		thread_state_data_t old_state;
		bool task_allow_user_state = task_needs_user_signed_thread_state(task);

		if (pac_replace_ptrs_user || task_allow_user_state) {
			get_flags |= TSSF_RANDOM_USER_DIV;
			set_flags |= (TSSF_ALLOW_ONLY_USER_PTRS | TSSF_RANDOM_USER_DIV);
		}

		c_thr_exc_raise_state++;
		assert(flavor < THREAD_STATE_FLAVORS);
		old_state_cnt = (flavor < THREAD_STATE_FLAVORS) ? _MachineStateCount[flavor] : 0;
		kr = thread_getstatus_to_user(thread, flavor,
		    (thread_state_t)old_state,
		    &old_state_cnt, get_flags);
		new_state_cnt = old_state_cnt;
		if (kr == KERN_SUCCESS) {
			new_state = (thread_state_t)kalloc_data(sizeof(thread_state_data_t), Z_WAITOK | Z_ZERO);
			if (new_state == NULL) {
				kr = KERN_RESOURCE_SHORTAGE;
				goto out_release_right;
			}
			if (code64) {
				kr = mach_exception_raise_state(exc_port,
				    exception,
				    code,
				    codeCnt,
				    &flavor,
				    old_state, old_state_cnt,
				    new_state, &new_state_cnt,
				    &audit_token);
			} else {
				kr = exception_raise_state(exc_port, exception,
				    small_code,
				    codeCnt,
				    &flavor,
				    old_state, old_state_cnt,
				    new_state, &new_state_cnt,
				    &audit_token);
			}
			if (kr == KERN_SUCCESS) {
				if (exception != EXC_CORPSE_NOTIFY) {
					kr = thread_setstatus_from_user(thread, flavor,
					    (thread_state_t)new_state, new_state_cnt,
					    (thread_state_t)old_state, old_state_cnt,
					    set_flags,
					    &audit_token);
				}
				goto out_release_right;
			}
		}

		goto out_release_right;
	}

	case EXCEPTION_DEFAULT: {
		c_thr_exc_raise++;

		task_reference(task);
		thread_reference(thread);
		/*
		 * Only deliver control port if Developer Mode enabled,
		 * or task is a corpse. Otherwise we only deliver the
		 * (immovable) read port in exception handler (both in
		 * or out of process). (94669540)
		 */
		if (developer_mode_state() || task_is_a_corpse(task)) {
			task_port = convert_task_to_port(task);
			thread_port = convert_thread_to_port(thread);
		} else {
			task_port = convert_task_read_to_port(task);
			thread_port = convert_thread_read_to_port(thread);
		}
		/* task and thread ref consumed */

		if (code64) {
			kr = mach_exception_raise(exc_port,
			    thread_port,
			    task_port,
			    exception,
			    code,
			    codeCnt,
			    &audit_token);
		} else {
			kr = exception_raise(exc_port,
			    thread_port,
			    task_port,
			    exception,
			    small_code,
			    codeCnt,
			    &audit_token);
		}

		goto out_release_right;
	}

	case EXCEPTION_IDENTITY_PROTECTED: {
		c_thr_exc_raise_identity_token++;

		kr = task_create_identity_token(task, &task_token);
		if (!task->active && kr == KERN_INVALID_ARGUMENT) {
			/* The task is terminating, don't need to send more exceptions */
			kr = KERN_SUCCESS;
			goto out_release_right;
		}
		/* task_token now represents a task, or corpse */
		assert(kr == KERN_SUCCESS);
		task_token_port = convert_task_id_token_to_port(task_token);
		/* task token ref consumed */

		if (code64) {
			kr = mach_exception_raise_identity_protected(exc_port,
			    thread->thread_id,
			    task_token_port,
			    exception,
			    code,
			    codeCnt,
			    &audit_token);
		} else {
			panic("mach_exception_raise_identity_protected() must be code64");
		}

		goto out_release_right;
	}


	case EXCEPTION_STATE_IDENTITY_PROTECTED: {
		mach_msg_type_number_t old_state_cnt, new_state_cnt;
		thread_state_data_t old_state;
		bool task_allow_user_state = task_needs_user_signed_thread_state(task);

		if (pac_replace_ptrs_user || task_allow_user_state) {
			set_flags |= TSSF_ALLOW_ONLY_USER_PTRS;
			if (excp->hardened) {
				/* Use the signed_pc_key diversifier on the task for authentication. */
				set_flags |= TSSF_TASK_USER_DIV;
				get_flags |= TSSF_TASK_USER_DIV;
			} else {
				/* Otherwise we should use the random diversifier */
				set_flags |= TSSF_RANDOM_USER_DIV;
				get_flags |= TSSF_RANDOM_USER_DIV;
			}
		}

		c_thr_exc_raise_state_identity_token++;
		kr = task_create_identity_token(task, &task_token);

		if (!task->active && kr == KERN_INVALID_ARGUMENT) {
			/* The task is terminating, don't need to send more exceptions */
			kr = KERN_SUCCESS;
			goto out_release_right;
		}

		/* task_token now represents a task, or corpse */
		assert(kr == KERN_SUCCESS);
		task_token_port = convert_task_id_token_to_port(task_token);
		/* task token ref consumed */

		old_state_cnt = _MachineStateCount[flavor];
		kr = thread_getstatus_to_user(thread, flavor,
		    (thread_state_t)old_state,
		    &old_state_cnt, get_flags);
		new_state_cnt = old_state_cnt;

		if (kr == KERN_SUCCESS) {
			new_state = (thread_state_t)kalloc_data(sizeof(thread_state_data_t), Z_WAITOK | Z_ZERO);
			if (new_state == NULL) {
				kr = KERN_RESOURCE_SHORTAGE;
				goto out_release_right;
			}

			if (code64) {
				kr = mach_exception_raise_state_identity_protected(exc_port,
				    thread->thread_id,
				    task_token_port,
				    exception,
				    code,
				    codeCnt,
				    &flavor,
				    old_state, old_state_cnt,
				    new_state, &new_state_cnt,
				    &audit_token);
			} else {
				panic("mach_exception_raise_state_identity_protected() must be code64");
			}

			if (kr == KERN_SUCCESS) {
				if (exception != EXC_CORPSE_NOTIFY) {
					kr = thread_setstatus_from_user(thread, flavor,
					    (thread_state_t)new_state, new_state_cnt,
					    (thread_state_t)old_state, old_state_cnt, set_flags,
					    &audit_token);
				}
				goto out_release_right;
			}
		}

		goto out_release_right;
	}

	case EXCEPTION_STATE_IDENTITY: {
		mach_msg_type_number_t old_state_cnt, new_state_cnt;
		thread_state_data_t old_state;
		bool task_allow_user_state = task_needs_user_signed_thread_state(task);

		if (pac_replace_ptrs_user || task_allow_user_state) {
			get_flags |= TSSF_RANDOM_USER_DIV;
			set_flags |= (TSSF_ALLOW_ONLY_USER_PTRS | TSSF_RANDOM_USER_DIV);
		}

		c_thr_exc_raise_state_id++;

		task_reference(task);
		thread_reference(thread);
		/*
		 * Only deliver control port if Developer Mode enabled,
		 * or task is a corpse. Otherwise we only deliver the
		 * (immovable) read port in exception handler (both in
		 * or out of process). (94669540)
		 */
		if (developer_mode_state() || task_is_a_corpse(task)) {
			task_port = convert_task_to_port(task);
			thread_port = convert_thread_to_port(thread);
		} else {
			task_port = convert_task_read_to_port(task);
			thread_port = convert_thread_read_to_port(thread);
		}
		/* task and thread ref consumed */

		assert(flavor < THREAD_STATE_FLAVORS);
		old_state_cnt = (flavor < THREAD_STATE_FLAVORS) ? _MachineStateCount[flavor] : 0;
		kr = thread_getstatus_to_user(thread, flavor,
		    (thread_state_t)old_state,
		    &old_state_cnt, get_flags);
		new_state_cnt = old_state_cnt;
		if (kr == KERN_SUCCESS) {
			new_state = (thread_state_t)kalloc_data(sizeof(thread_state_data_t), Z_WAITOK | Z_ZERO);
			if (new_state == NULL) {
				kr = KERN_RESOURCE_SHORTAGE;
				goto out_release_right;
			}
			if (code64) {
				kr = mach_exception_raise_state_identity(
					exc_port,
					thread_port,
					task_port,
					exception,
					code,
					codeCnt,
					&flavor,
					old_state, old_state_cnt,
					new_state, &new_state_cnt,
					&audit_token);
			} else {
				kr = exception_raise_state_identity(exc_port,
				    thread_port,
				    task_port,
				    exception,
				    small_code,
				    codeCnt,
				    &flavor,
				    old_state, old_state_cnt,
				    new_state, &new_state_cnt,
				    &audit_token);
			}

			if (kr == KERN_SUCCESS) {
				if (exception != EXC_CORPSE_NOTIFY &&
				    ip_type(thread_port) == IKOT_THREAD_CONTROL) {
					kr = thread_setstatus_from_user(thread, flavor,
					    (thread_state_t)new_state, new_state_cnt,
					    (thread_state_t)old_state, old_state_cnt, set_flags,
					    &audit_token);
				}
				goto out_release_right;
			}
		}

		goto out_release_right;
	}

	default:
		panic("bad exception behavior!");
		return KERN_FAILURE;
	}/* switch */

out_release_right:

	thread->options &= ~TH_IN_MACH_EXCEPTION;

	if (task_port) {
		ipc_port_release_send(task_port);
	}

	if (thread_port) {
		ipc_port_release_send(thread_port);
	}

	if (exc_port) {
		ipc_port_release_send(exc_port);
	}

	if (task_token_port) {
		ipc_port_release_send(task_token_port);
	}

	if (new_state) {
		kfree_data(new_state, sizeof(thread_state_data_t));
	}

	return kr;
}

/*
 * Attempt exception delivery with backtrace info to exception ports
 * in exc_ports in order.
 */
/*
 *	Routine:	exception_deliver_backtrace
 *	Purpose:
 *      Attempt exception delivery with backtrace info to exception ports
 *      in exc_ports in order.
 *	Conditions:
 *		Caller has a reference on bt_object, and send rights on exc_ports.
 *		Does not consume any passed references or rights
 */
void
exception_deliver_backtrace(
	kcdata_object_t  bt_object,
	ipc_port_t       exc_ports[static BT_EXC_PORTS_COUNT],
	exception_type_t exception)
{
	kern_return_t kr;
	mach_exception_data_type_t code[EXCEPTION_CODE_MAX];
	ipc_port_t target_port, bt_obj_port;
	audit_token_t audit_token;

	assert(exception == EXC_GUARD);

	code[0] = exception;
	code[1] = 0;

	kcdata_object_reference(bt_object);
	bt_obj_port = convert_kcdata_object_to_port(bt_object);
	/* backtrace object ref consumed, no-senders is armed */

	if (!IP_VALID(bt_obj_port)) {
		return;
	}

	/*
	 * We are guaranteed at task_enqueue_exception_with_corpse() time
	 * that the exception port prefers backtrace delivery.
	 */
	for (unsigned int i = 0; i < BT_EXC_PORTS_COUNT; i++) {
		target_port = exc_ports[i];

		if (!IP_VALID(target_port)) {
			continue;
		}

		if (!ipc_exception_send_allowed(target_port)) {
			continue;
		}

		ip_mq_lock(target_port);
		if (!ip_active(target_port)) {
			ip_mq_unlock(target_port);
			continue;
		}
		ip_mq_unlock(target_port);

		kr = mach_exception_raise_backtrace(target_port,
		    bt_obj_port,
		    EXC_CORPSE_NOTIFY,
		    code,
		    EXCEPTION_CODE_MAX,
		    &audit_token);

		if (kr == KERN_SUCCESS || kr == MACH_RCV_PORT_DIED) {
			/* Exception is handled at this level */
			break;
		}
	}

	/* May trigger no-senders notification for backtrace object */
	ipc_port_release_send(bt_obj_port);

	return;
}

/*
 * Routine: check_exc_receiver_dependency
 * Purpose:
 *      Verify that the port destined for receiving this exception is not
 *      on the current task. This would cause hang in kernel for
 *      EXC_CRASH primarily. Note: If port is transferred
 *      between check and delivery then deadlock may happen.
 *
 * Conditions:
 *		Nothing locked and no resources held.
 *		Called from an exception context.
 * Returns:
 *      KERN_SUCCESS if its ok to send exception message.
 */
static kern_return_t
check_exc_receiver_dependency(
	exception_type_t exception,
	struct exception_action *excp,
	lck_mtx_t *mutex)
{
	kern_return_t retval = KERN_SUCCESS;

	if (excp == NULL || exception != EXC_CRASH) {
		return retval;
	}

	task_t task = current_task();
	lck_mtx_lock(mutex);
	ipc_port_t xport = excp[exception].port;
	if (IP_VALID(xport) && ip_in_space_noauth(xport, task->itk_space)) {
		retval = KERN_FAILURE;
	}
	lck_mtx_unlock(mutex);
	return retval;
}


/*
 *	Routine:	exception_triage_thread
 *	Purpose:
 *		The thread caught an exception.
 *		We make an up-call to the thread's exception server.
 *	Conditions:
 *		Nothing locked and no resources held.
 *		Called from an exception context, so
 *		thread_exception_return and thread_kdb_return
 *		are possible.
 *	Returns:
 *		KERN_SUCCESS if exception is handled by any of the handlers.
 */
kern_return_t
exception_triage_thread(
	exception_type_t        exception,
	mach_exception_data_t   code,
	mach_msg_type_number_t  codeCnt,
	thread_t                thread)
{
	task_t                  task;
	thread_ro_t             tro;
	host_priv_t             host_priv;
	lck_mtx_t               *mutex;
	struct exception_action *actions;
	kern_return_t   kr = KERN_FAILURE;

	assert(exception != EXC_RPC_ALERT);

#if defined(__arm64__) && defined(MACH_BSD)
	virt_crash_log_thread(exception, code, codeCnt, thread);
#endif /* __arm64__ && MACH_BSD */

	/*
	 * If this behavior has been requested by the the kernel
	 * (due to the boot environment), we should panic if we
	 * enter this function.  This is intended as a debugging
	 * aid; it should allow us to debug why we caught an
	 * exception in environments where debugging is especially
	 * difficult.
	 */
	if (panic_on_exception_triage) {
		panic("called exception_triage when it was forbidden by the boot environment");
	}

	/*
	 * Try to raise the exception at the activation level.
	 */
	mutex   = &thread->mutex;
	tro     = get_thread_ro(thread);
	actions = tro->tro_exc_actions;
	if (KERN_SUCCESS == check_exc_receiver_dependency(exception, actions, mutex)) {
		kr = exception_deliver(thread, exception, code, codeCnt, actions, mutex);
		if (kr == KERN_SUCCESS || kr == MACH_RCV_PORT_DIED) {
			goto out;
		}
	}

	/*
	 * Maybe the task level will handle it.
	 */
	task    = tro->tro_task;
	mutex   = &task->itk_lock_data;
	actions = task->exc_actions;
	if (KERN_SUCCESS == check_exc_receiver_dependency(exception, actions, mutex)) {
		kr = exception_deliver(thread, exception, code, codeCnt, actions, mutex);
		if (kr == KERN_SUCCESS || kr == MACH_RCV_PORT_DIED) {
			goto out;
		}
	}

	/*
	 * How about at the host level?
	 */
	host_priv = host_priv_self();
	mutex     = &host_priv->lock;
	actions   = host_priv->exc_actions;
	if (KERN_SUCCESS == check_exc_receiver_dependency(exception, actions, mutex)) {
		kr = exception_deliver(thread, exception, code, codeCnt, actions, mutex);
		if (kr == KERN_SUCCESS || kr == MACH_RCV_PORT_DIED) {
			goto out;
		}
	}

out:
	if ((exception != EXC_CRASH) && (exception != EXC_RESOURCE) &&
	    (exception != EXC_GUARD) && (exception != EXC_CORPSE_NOTIFY)) {
		thread_exception_return();
	}
	return kr;
}

#if __has_feature(ptrauth_calls)
static void
pac_exception_triage(
	exception_type_t        exception,
	mach_exception_data_t   code)
{
	task_t task = current_task();
	void *proc = get_bsdtask_info(task);
	char *proc_name = (char *) "unknown";
	int pid = 0;

#ifdef MACH_BSD
	pid = proc_selfpid();
	if (proc) {
		/* Should only be called on current proc */
		proc_name = proc_name_address(proc);

		if (task_is_pac_exception_fatal(task) && !is_address_space_debugged(proc)) {
			os_log_error(OS_LOG_DEFAULT, "%s: process %s[%d] hit a pac violation\n",
			    __func__, proc_name, pid);

			/* Perform fatal exception logic. */
			exit_with_fatal_exception_and_notify(proc, OS_REASON_PAC_EXCEPTION,
			    exception, code[0], code[1], PX_FLAGS_NONE);
			thread_exception_return();
			/* NOT_REACHABLE */
		}
	}
#endif /* MACH_BSD */
}
#endif /* __has_feature(ptrauth_calls) */

static void
maybe_unrecoverable_exception_triage(
	exception_type_t        exception,
	mach_exception_data_t   code)
{
	task_t task = current_task();
	void *proc = get_bsdtask_info(task);

#ifdef MACH_BSD
	if (!proc) {
		return;
	}

	/*
	 * Note that the below policy to decide whether this should be unrecoverable is
	 * likely conceptually specific to the particular exception.
	 * If you find yourself adding another user_brk_..._descriptor and want to customize the
	 * policy for whether it should be unrecoverable, consider attaching each policy to
	 * the corresponding descriptor and somehow carrying it through to here.
	 */
	/* These exceptions are deliverable (and potentially recoverable) if the process is being debugged. */
	if (is_address_space_debugged(proc)) {
		return;
	}

	/*
	 * By policy, this exception is uncatchable by exception/signal handlers.
	 * Therefore exit immediately.
	 */
	/* Should only be called on current proc */
	int pid = proc_selfpid();
	char *proc_name = proc_name_address(proc);
	os_log_error(OS_LOG_DEFAULT, "%s: process %s[%d] hit an unrecoverable exception\n", __func__, proc_name, pid);

	exception_info_t info = {
		/*
		 * For now, hard-code this to OS_REASON_FOUNDATION as that's the path we expect to be on today.
		 * In the future this should probably be carried by the user_brk_..._descriptor and piped through.
		 */
		.os_reason = OS_REASON_FOUNDATION,
		.exception_type = exception,
		.mx_code = code[0],
		.mx_subcode = code[1]
	};

	/* kill the task, unconditionally and fatally */
	exit_with_mach_exception(proc, info, PX_FLAGS_NONE);
	thread_exception_return();
	/* NOT_REACHABLE */
#endif /* MACH_BSD */
}

/*
 *	Routine:	exception_triage
 *	Purpose:
 *		The current thread caught an exception.
 *		We make an up-call to the thread's exception server.
 *	Conditions:
 *		Nothing locked and no resources held.
 *		Called from an exception context, so
 *		thread_exception_return and thread_kdb_return
 *		are possible.
 *	Returns:
 *		KERN_SUCCESS if exception is handled by any of the handlers.
 */
int debug4k_panic_on_exception = 0;
kern_return_t
exception_triage(
	exception_type_t        exception,
	mach_exception_data_t   code,
	mach_msg_type_number_t  codeCnt)
{
	thread_t thread = current_thread();
	task_t   task   = current_task();

	assert(codeCnt > 0);

	if (VM_MAP_PAGE_SIZE(task->map) < PAGE_SIZE) {
		DEBUG4K_EXC("thread %p task %p map %p exception %d codes 0x%llx 0x%llx\n",
		    thread, task, task->map, exception, code[0], codeCnt > 1 ? code[1] : 0);
		if (debug4k_panic_on_exception) {
			panic("DEBUG4K thread %p task %p map %p exception %d codes 0x%llx 0x%llx",
			    thread, task, task->map, exception, code[0], codeCnt > 1 ? code[1] : 0);
		}
	}

#if DEVELOPMENT || DEBUG
#ifdef MACH_BSD
	if (proc_pid(get_bsdtask_info(task)) <= exception_log_max_pid) {
		record_system_event(SYSTEM_EVENT_TYPE_INFO, SYSTEM_EVENT_SUBSYSTEM_PROCESS, "process exit",
		    "exception_log_max_pid: pid %d (%s): sending exception %d (0x%llx 0x%llx)",
		    proc_pid(get_bsdtask_info(task)), proc_name_address(get_bsdtask_info(task)),
		    exception, code[0], codeCnt > 1 ? code[1] : 0);
	}
#endif /* MACH_BSD */
#endif /* DEVELOPMENT || DEBUG */

#if __has_feature(ptrauth_calls)
	if (exception & EXC_PTRAUTH_BIT) {
		exception &= ~EXC_PTRAUTH_BIT;
		assert(codeCnt == 2);
		/* Note this may consume control flow if it decides the exception is unrecoverable. */
		pac_exception_triage(exception, code);
	}
#endif /* __has_feature(ptrauth_calls) */
	if (exception & EXC_MAY_BE_UNRECOVERABLE_BIT) {
		exception &= ~EXC_MAY_BE_UNRECOVERABLE_BIT;
		assert(codeCnt == 2);
		/* Note this may consume control flow if it decides the exception is unrecoverable. */
		maybe_unrecoverable_exception_triage(exception, code);
	}
	return exception_triage_thread(exception, code, codeCnt, thread);
}

kern_return_t
bsd_exception(
	exception_type_t        exception,
	mach_exception_data_t   code,
	mach_msg_type_number_t  codeCnt)
{
	task_t                  task;
	lck_mtx_t               *mutex;
	thread_t                self = current_thread();
	kern_return_t           kr;

	/*
	 * Maybe the task level will handle it.
	 */
	task = current_task();
	mutex = &task->itk_lock_data;

	kr = exception_deliver(self, exception, code, codeCnt, task->exc_actions, mutex);

	if (kr == KERN_SUCCESS || kr == MACH_RCV_PORT_DIED) {
		return KERN_SUCCESS;
	}
	return KERN_FAILURE;
}


/*
 * Raise an exception on a task.
 * This should tell launchd to launch Crash Reporter for this task.
 * If the exception is fatal, we should be careful about sending a synchronous exception
 */
kern_return_t
task_exception_notify(exception_type_t exception,
    mach_exception_data_type_t exccode, mach_exception_data_type_t excsubcode, const bool fatal)
{
	mach_exception_data_type_t      code[EXCEPTION_CODE_MAX];
	wait_interrupt_t                wsave;
	kern_return_t kr = KERN_SUCCESS;

	/*
	 * If we are not in dev mode, nobody should be allowed to synchronously handle
	 * a fatal EXC_GUARD - they might stall on it indefinitely
	 */
	if (fatal && !developer_mode_state() && exception == EXC_GUARD) {
		return KERN_DENIED;
	}

	/*
	 * At this point, we have to deliver the exception to userspace.
	 *
	 * exception_triage handles that, and returns a value
	 * that indicates if any handler handled the exception.
	 */
	code[0] = exccode;
	code[1] = excsubcode;

	wsave = thread_interrupt_level(THREAD_UNINT);
	kr = exception_triage(exception, code, EXCEPTION_CODE_MAX);
	(void) thread_interrupt_level(wsave);
	return kr;
}


/*
 *	Handle interface for special performance monitoring
 *	This is a special case of the host exception handler
 */
kern_return_t
sys_perf_notify(thread_t thread, int pid)
{
	host_priv_t             hostp;
	ipc_port_t              xport;
	struct exception_action saved_exc_actions[EXC_TYPES_COUNT] = {};
	wait_interrupt_t        wsave;
	kern_return_t           ret;
	struct label            *temp_label;

	hostp = host_priv_self();       /* Get the host privileged ports */
	mach_exception_data_type_t      code[EXCEPTION_CODE_MAX];
	code[0] = 0xFF000001;           /* Set terminate code */
	code[1] = pid;          /* Pass out the pid */

#if CONFIG_MACF
	/* Create new label for saved_exc_actions[EXC_RPC_ALERT] */
	mac_exc_associate_action_label(&saved_exc_actions[EXC_RPC_ALERT],
	    mac_exc_create_label(&saved_exc_actions[EXC_RPC_ALERT]));
#endif /* CONFIG_MACF */

	lck_mtx_lock(&hostp->lock);
	xport = hostp->exc_actions[EXC_RPC_ALERT].port;

	/* Make sure we're not catching our own exception */
	if (!IP_VALID(xport) ||
	    !ip_active(xport) ||
	    ip_in_space_noauth(xport, get_threadtask(thread)->itk_space)) {
		lck_mtx_unlock(&hostp->lock);
#if CONFIG_MACF
		mac_exc_free_action_label(&saved_exc_actions[EXC_RPC_ALERT]);
#endif /* CONFIG_MACF */
		return KERN_FAILURE;
	}

	/* Save hostp->exc_actions and hold a sright to xport so it can't be dropped after unlock */
	temp_label = saved_exc_actions[EXC_RPC_ALERT].label;
	saved_exc_actions[EXC_RPC_ALERT] = hostp->exc_actions[EXC_RPC_ALERT];
	saved_exc_actions[EXC_RPC_ALERT].port = exception_port_copy_send(xport);
	saved_exc_actions[EXC_RPC_ALERT].label = temp_label;

#if CONFIG_MACF
	mac_exc_inherit_action_label(&hostp->exc_actions[EXC_RPC_ALERT], &saved_exc_actions[EXC_RPC_ALERT]);
#endif /* CONFIG_MACF */

	lck_mtx_unlock(&hostp->lock);

	wsave = thread_interrupt_level(THREAD_UNINT);
	ret = exception_deliver(
		thread,
		EXC_RPC_ALERT,
		code,
		2,
		saved_exc_actions,
		&hostp->lock);
	(void)thread_interrupt_level(wsave);

#if CONFIG_MACF
	mac_exc_free_action_label(&saved_exc_actions[EXC_RPC_ALERT]);
#endif /* CONFIG_MACF */
	ipc_port_release_send(saved_exc_actions[EXC_RPC_ALERT].port);

	return ret;
}

#if defined(__arm64__) && defined(MACH_BSD)
/* boot-arg abort-log=1: the same dump for a thread that is about to write a core file (abort(), fatal signals). */
static TUNABLE(bool, virt_abort_log, "abort-log", false);

void
virt_abort_log_user(int pid, const char *name)
{
	uintptr_t frames[VIRT_CRASH_FRAMES];
	struct backtrace_user_info info = BTUINFO_INIT;
	uint64_t cache_base;
	task_t task = current_task();
	struct arm_saved_state *state;
	unsigned int count;

	if (!virt_abort_log || task == kernel_task) {
		return;
	}
	cache_base = virt_shared_cache_base(task);
	printf("abort: pid %d %s cache 0x%llx main 0x%llx\n", pid, name, (unsigned long long)cache_base,
	    (unsigned long long)task->mach_header_vm_address);
	state = find_user_regs(current_thread());
	if (state != NULL) {
		printf("abort: pid %d pc 0x%llx lr 0x%llx sp 0x%llx fp 0x%llx\n", pid, (unsigned long long)get_saved_state_pc(state),
		    (unsigned long long)get_saved_state_lr(state), (unsigned long long)get_saved_state_sp(state),
		    (unsigned long long)get_saved_state_fp(state));
	}
	count = backtrace_user(frames, VIRT_CRASH_FRAMES, NULL, &info);
	for (unsigned int i = 0; i < count; i += 4) {
		printf("abort: pid %d #%u 0x%lx 0x%lx 0x%lx 0x%lx\n", pid, i, frames[i], i + 1 < count ? frames[i + 1] : 0,
		    i + 2 < count ? frames[i + 2] : 0, i + 3 < count ? frames[i + 3] : 0);
	}
	if (info.btui_error != 0) {
		printf("abort: pid %d backtrace error %d after %u frames\n", pid, info.btui_error, count);
	}
	/* The arguments of an abort message (CSAbortWithMessage and the like) live in the callers' frames. */
	if (state != NULL) {
		uint64_t words[8];
		uint64_t stack = get_saved_state_sp(state);
		for (uint64_t offset = 0; offset < 0x600; offset += sizeof(words)) {
			if (copyin((user_addr_t)(stack + offset), words, sizeof(words)) != 0) {
				break;
			}
			printf("abort: pid %d stack +0x%llx: %llx %llx %llx %llx %llx %llx %llx %llx\n", pid, (unsigned long long)offset,
			    words[0], words[1], words[2], words[3], words[4], words[5], words[6], words[7]);
		}
	}
}
#endif /* __arm64__ && MACH_BSD */
