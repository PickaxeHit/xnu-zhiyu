#include <kern/boot_progress.h>
/*
 * Copyright (c) 2000-2020 Apple, Inc. All rights reserved.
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

#ifdef __x86_64__
#include <i386/mp.h>
#include <i386/cpu_data.h>
#include <i386/bit_routines.h>
#include <i386/machine_routines.h>
#include <i386/misc_protos.h>
#include <i386/serial_io.h>
#endif /* __x86_64__ */

#include <machine/machine_cpu.h>
#include <libkern/OSAtomic.h>
#include <vm/vm_kern_xnu.h>
#include <vm/vm_map.h>
#include <console/video_console.h>
#include <console/serial_protos.h>
#include <kern/startup.h>
#include <kern/thread.h>
#include <kern/debug.h>
#include <kern/cpu_data.h>
#include <kern/sched_prim.h>
#include <libkern/section_keywords.h>

#if __arm64__
#include <machine/machine_routines.h>
#include <arm/cpu_data_internal.h>
#include <kern/kalloc.h>
#include <kern/misc_protos.h>
#include <mach/mach_time.h>
#include <pexpert/arm64/boot.h>
#include <pexpert/pexpert.h>
#endif

#ifdef CONFIG_XNUPOST
#include <tests/xnupost.h>
#include <pexpert/pexpert.h>
#include <os/atomic_private.h>
kern_return_t console_serial_test(void);
kern_return_t console_serial_parallel_log_tests(void);
#endif

/* Structure representing the console ring buffer. */
static struct {
	/* The ring buffer backing store. */
	char *buffer;

	/* The total length of the ring buffer. */
	int len;

	/**
	 * The number of characters that have been written into the buffer that need
	 * to be drained.
	 */
	int used;

	/**
	 * Number of reserved regions in the buffer. These are regions that are
	 * currently being written into by various CPUs. We use this as a way of
	 * determining when it's safe to drain the buffer.
	 */
	int nreserved;

	/* The location in the buffer thats written to next. */
	char *write_ptr;

	/* The location in the buffer that will be drained next. */
	char *read_ptr;

	/* Synchronizes the flushing of the ring buffer to hardware */
	lck_mtx_t flush_lock;

	/**
	 * Synchronizes reserving space in the ring buffer and ensures that only
	 * completed writes are flushed.
	 */
	lck_ticket_t write_lock;
} console_ring;

/**
 * We don't dedicate any buffer space to specific CPUs, but this value is used
 * to scale the size of the console buffer by the number of CPUs.
 *
 * How many bytes-per-cpu to allocate in the console ring buffer. Also affects
 * the maximum number of bytes a single console thread can drain.
 */
#define CPU_CONS_BUF_SIZE 256

/* Scale the size of the console ring buffer by the number of CPUs. */
#define KERN_CONSOLE_RING_SIZE vm_map_round_page(CPU_CONS_BUF_SIZE * (MAX_CPUS + 1), PAGE_SIZE - 1)

#define MAX_FLUSH_SIZE_LOCK_HELD 16
#define MAX_TOTAL_FLUSH_SIZE (MAX(2, MAX_CPUS) * CPU_CONS_BUF_SIZE)

extern int serial_getc(void);
extern void serial_putc_options(char, bool);

#if DEBUG || DEVELOPMENT
TUNABLE(bool, allow_printf_from_interrupts_disabled_context, "nointr_consio", false);
#else
#define allow_printf_from_interrupts_disabled_context false
#endif

SECURITY_READ_ONLY_EARLY(struct console_ops) cons_ops[] = {
	{
		.putc = serial_putc_options, .getc = _serial_getc,
	},
	{
		.putc = vcputc_options, .getc = _vcgetc,
	},
};

SECURITY_READ_ONLY_EARLY(uint32_t) nconsops = (sizeof cons_ops / sizeof cons_ops[0]);

#if __x86_64__
uint32_t cons_ops_index = VC_CONS_OPS;
#else
SECURITY_READ_ONLY_LATE(uint32_t) cons_ops_index = VC_CONS_OPS;
#endif

/* UniXNU virt boards (vc-text=1): also write each console character to the other console. */
extern bool console_mirror;
bool console_mirror = false;

LCK_GRP_DECLARE(console_lck_grp, "console");

/* If the NMI string is entered into the console, the system will enter the debugger. */
#define NMI_STRING_SIZE 32
char nmi_string[NMI_STRING_SIZE] = "afDIGHr84A84jh19Kphgp428DNPdnapq";
static int nmi_counter           = 0;

/**
 * This is used to prevent console output from going through the console ring
 * buffer synchronization in cases where that could cause issues (e.g., during
 * panics/stackshots and going down for sleep).
 */
static bool console_suspended = false;

/**
 * Controls console output for underlying serial or video console.
 * To be used only by core console and init accessors.
 */
int disableConsoleOutput;

/**
 * Enforce policies around when console I/O is allowed. Most importantly about
 * not performing console I/O while interrupts are disabled (which can cause
 * serious latency issues).
 *
 * @return True if console I/O should be allowed, false otherwise.
 */
static inline bool
console_io_allowed(void)
{
	if (!allow_printf_from_interrupts_disabled_context &&
	    !console_suspended &&
	    startup_phase >= STARTUP_SUB_EARLY_BOOT &&
	    !ml_get_interrupts_enabled()) {
#if defined(__arm64__) || DEBUG || DEVELOPMENT
		panic("Console I/O from interrupt-disabled context");
#else
		return false;
#endif
	}

	return true;
}

/**
 * Initialize the console ring buffer and console lock. It's still possible to
 * call console_write() before initializing the ring buffer. In that case the
 * data will get outputted directly to the underlying serial/video console
 * without synchronization.
 *
 * This function is also safe to call multiple times. Any call after the first
 * will return early without doing anything.
 */
void
console_init(void)
{
	if (console_ring.len != 0) {
		return;
	}

	kmem_alloc(kernel_map, (vm_offset_t *)&console_ring.buffer,
	    KERN_CONSOLE_RING_SIZE + ptoa(2), KMA_NOFAIL | KMA_PERMANENT |
	    KMA_KOBJECT | KMA_PERMANENT | KMA_GUARD_FIRST | KMA_GUARD_LAST |
	    KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_OSFMK);

	console_ring.buffer   += PAGE_SIZE; /* Skip past the first guard page. */
	console_ring.len       = KERN_CONSOLE_RING_SIZE;
	console_ring.used      = 0;
	console_ring.nreserved = 0;
	console_ring.read_ptr  = console_ring.buffer;
	console_ring.write_ptr = console_ring.buffer;

	lck_mtx_init(&console_ring.flush_lock, &console_lck_grp, LCK_ATTR_NULL);
	lck_ticket_init(&console_ring.write_lock, &console_lck_grp);
}

/**
 * Returns true when the console has already been initialized.
 */
static inline bool
is_console_initialized(void)
{
	return console_ring.len == KERN_CONSOLE_RING_SIZE;
}

/**
 * Return the index to the currently selected console (serial/video). This is
 * an index into the "cons_ops[]" array of function pointer structs.
 */
static inline uint32_t
get_cons_ops_index(void)
{
	uint32_t idx = cons_ops_index;

	if (idx >= nconsops) {
		panic("Bad cons_ops_index: %d", idx);
	}

	return idx;
}

/**
 * Helper function for outputting a character to the underlying console
 * (either video or serial) with the possibility of sleeping waiting for
 * an interrupt indicating the console is ready.
 *
 * @note assumes console_ring.read lock is held if poll == false
 *
 * @param c The character to print.
 * @param poll Whether or not this call should poll instead of going to sleep
 *             waiting for an interrupt when the hardware device isn't ready
 */
static inline void
_cnputc(char c, bool poll)
{
	if (boot_progress_active()) { boot_progress_putc(c); return; }
	bool in_debugger = (kernel_debugger_entry_count > 0);
	const uint32_t idx = get_cons_ops_index();

	poll = poll || in_debugger;

	if (c == '\n') {
		_cnputc('\r', poll);
	}

	cons_ops[idx].putc(c, poll);
	if (console_mirror) {
		cons_ops[idx == SERIAL_CONS_OPS ? VC_CONS_OPS : SERIAL_CONS_OPS].putc(c, poll);
	}
}

/**
 * Helper function for outputting characters directly to the underlying console
 * (either video or serial).
 *
 * @note disableConsoleOutput is to be used only by core console and init accessors
 *       such as this function. Returns early if the serial output is disabled.
 *
 * @param c The array of characters to print.
 * @param poll Whether or not this call should poll instead of going to sleep
 *             waiting for an interrupt when the hardware device isn't ready
 * @param size The number of characters to print to the console.
 */
static inline void
_cnputs(char *c, int size, bool poll)
{
	if (disableConsoleOutput) {
		return;
	}

	assert(c != NULL);

	while (size-- > 0) {
		_cnputc(*c, poll);
		c++;
	}
}

/**
 * Attempt to reserve space for a number of characters in the console ring
 * buffer. Space in the ring buffer must be reserved before new characters can
 * be entered.
 *
 * Every call to this function should be paired with a corresponding call to
 * console_ring_unreserve_space().
 *
 * @note If space is successfully reserved, this will disable preemption because
 *       otherwise, console_ring_try_empty() could take arbitrarily long.
 *
 * @param nchars The number of characters to reserve.
 *
 * @return If the wanted number of characters could not be reserved, then return
 *         NULL. Otherwise, return a pointer to the beginning of the reserved
 *         space.
 */
static inline char*
console_ring_reserve_space(int nchars)
{
	char *write_ptr = NULL;
	lck_ticket_lock(&console_ring.write_lock, &console_lck_grp);
	if ((console_ring.len - console_ring.used) >= nchars) {
		console_ring.used += nchars;
		mp_disable_preemption();
		os_atomic_inc(&console_ring.nreserved, relaxed);

		/* Return out the pointer to the beginning of the just reserved space. */
		write_ptr = console_ring.write_ptr;

		/* Move the console ring's write pointer to the beginning of the next free space. */
		const ptrdiff_t write_index = console_ring.write_ptr - console_ring.buffer;
		console_ring.write_ptr = console_ring.buffer + ((write_index + nchars) % console_ring.len);
	}
	lck_ticket_unlock(&console_ring.write_lock);
	return write_ptr;
}

/**
 * Decrement the number of reserved spaces in the console ring (now that the data
 * has been written) and re-enable preemption.
 *
 * Every call to this function should be paired with a corresponding call to
 * console_ring_reserve_space().
 */
static inline void
console_ring_unreserve_space(void)
{
	assert(console_ring.nreserved > 0);

	os_atomic_dec(&console_ring.nreserved, relaxed);
	mp_enable_preemption();
}

/**
 * Write a single character into the console ring buffer and handle moving the
 * write pointer circularly around the buffer.
 *
 * @note Space to write this character must have already been reserved using
 *       console_ring_reserve_space().
 *
 * @param write_ptr Pointer into the reserved space in the buffer to write the
 *                  character. This pointer will get moved to the next valid
 *                  location to write a character so the same pointer can be
 *                  passed into subsequent calls to write multiple characters.
 * @param ch The character to insert into the ring buffer.
 */
static inline void
console_ring_put(char **write_ptr, char ch)
{
	assert(console_ring.nreserved > 0);
	**write_ptr = ch;
	++(*write_ptr);
	if ((*write_ptr - console_ring.buffer) == console_ring.len) {
		*write_ptr = console_ring.buffer;
	}
}

/**
 * Attempt to drain the console ring buffer if no other CPUs are already doing
 * so.
 *
 * @param fail_fast If true, this function returns immediately instead of
 *                  sleeping if the thread fails to acquire the console flush
 *                  mutex.
 *
 * @note This function should not be called with preemption disabled.
 *
 * @note To prevent one CPU from holding the console lock for too long, only
 *       MAX_FLUSH_SIZE_LOCK_HELD number of characters can be drained at a time
 *       with the lock held. The lock will be dropped between each drain of size
 *       MAX_FLUSH_SIZE_LOCK_HELD to allow another CPU to grab the lock. If
 *       another CPU grabs the lock, then the original thread can stop draining
 *       and return instead of sleeping for the lock.
 *
 * @note To prevent one thread from being the drain thread for too long (presumably
 *       that thread has other things it wants to do besides draining serial), the
 *       total number of characters a single call to this function can drain is
 *       restricted to MAX_TOTAL_FLUSH_SIZE.
 */
static void
console_ring_try_empty(bool fail_fast)
{
	char flush_buf[MAX_FLUSH_SIZE_LOCK_HELD];

	int nchars_out       = 0;
	int total_chars_out  = 0;
	int size_before_wrap = 0;
	bool in_debugger = (kernel_debugger_entry_count > 0);

	if (__improbable(!console_io_allowed()) || (!in_debugger && get_preemption_level() != 0)) {
		return;
	}

	do {
		if (__probable(!in_debugger) && fail_fast && !lck_mtx_try_lock(&console_ring.flush_lock)) {
			return;
		} else if (__probable(!in_debugger) && !fail_fast) {
			lck_mtx_lock(&console_ring.flush_lock);
		}

		if (__probable(!in_debugger)) {
			lck_ticket_lock(&console_ring.write_lock, &console_lck_grp);

			/**
			 * If we've managed to grab the write lock, but there's still space
			 * reserved in the buffer, then other CPUs are actively writing into
			 * the ring, wait for them to finish.
			 */
			while (os_atomic_load(&console_ring.nreserved, relaxed) > 0) {
				cpu_pause();
			}
		}

		/* Try small chunk at a time, so we allow writes from other cpus into the buffer. */
		nchars_out = MIN(console_ring.used, (int)sizeof(flush_buf));

		/* Account for data to be read before wrap around. */
		size_before_wrap = (int)((console_ring.buffer + console_ring.len) - console_ring.read_ptr);
		if (nchars_out > size_before_wrap) {
			nchars_out = size_before_wrap;
		}

		/**
		 * Copy the characters to be drained into a separate flush buffer, and
		 * move the console read pointer to the next chunk of data that needs to
		 * be drained.
		 */
		if (nchars_out > 0) {
			memcpy(flush_buf, console_ring.read_ptr, nchars_out);
			const ptrdiff_t read_index = console_ring.read_ptr - console_ring.buffer;
			console_ring.read_ptr = console_ring.buffer + ((read_index + nchars_out) % console_ring.len);
			console_ring.used -= nchars_out;
		}

		if (__probable(!in_debugger)) {
			lck_ticket_unlock(&console_ring.write_lock);
		}

		/**
		 * Output characters to the underlying console (serial/video). We should
		 * only poll if the console is suspended.
		 */
		if (nchars_out > 0) {
			total_chars_out += nchars_out;
			_cnputs(flush_buf, nchars_out, console_suspended);
		}

		if (__probable(!in_debugger)) {
			lck_mtx_unlock(&console_ring.flush_lock);
		}

		/**
		 * Prevent this thread from sleeping on the lock again if another thread
		 * grabs it after we drop it.
		 */
		fail_fast = true;

		/*
		 * In case we end up being the console drain thread for far too long,
		 * break out. Except in panic/suspend cases where we should clear out
		 * the full buffer.
		 */
		if (!console_suspended && (total_chars_out >= MAX_TOTAL_FLUSH_SIZE)) {
			break;
		}
	} while (nchars_out > 0);
}

/**
 * Notify the console subystem that all following console writes should skip
 * synchronization and get outputted directly to the underlying console. This is
 * important for cases like panic/stackshots and going down for sleep where
 * assumptions about the state of the system could cause hangs or nested panics.
 */
void
console_suspend()
{
	console_suspended = true;
	console_ring_try_empty(false);
}

/**
 * Notify the console subsystem that it is now safe to use the console ring
 * buffer synchronization when writing console data.
 */
void
console_resume()
{
	console_suspended = false;
}

/* Linux persistent_ram_buffer, shared with the firmware and boot loader. */
#define PSTORE_SIG 0x43474244u
#define PSTORE_EARLY_BYTES (32u * 1024u)

struct pstore_buffer {
	uint32_t signature;
	uint32_t start;
	uint32_t size;
	uint8_t data[];
};

static volatile struct pstore_buffer *console_pstore;
static uint32_t console_pstore_cap;
static uint8_t console_pstore_early[PSTORE_EARLY_BYTES];
static uint32_t console_pstore_early_len;
static bool console_pstore_wanted = true;
static bool console_pstore_busy;
static uint64_t console_pstore_total;         /* bytes appended since boot: console_pstore_mark */
static volatile uint32_t *console_pstore_reader;        /* the wake-up word of a thread that follows the ring */
#if __arm64__
static volatile const uint32_t *panel_reset_regs;
#endif

static void
console_pstore_append(const char *str, uint32_t len)
{
	volatile struct pstore_buffer *buf = console_pstore;
	uint32_t cap = console_pstore_cap;
	uint32_t pos = buf->start;
	if (pos == cap) {
		pos = 0;
	}
	if (len > cap) {
		str += len - cap;
		len = cap;
	}
	for (uint32_t i = 0; i < len; i++) {
		buf->data[pos++] = (uint8_t)str[i];
		if (pos == cap) {
			pos = 0;
		}
	}
	/* ml_io_map gives us an uncached mapping. Commit data before metadata. */
	__builtin_arm_dsb(0xf);
	buf->size = MIN(buf->size + len, cap);
	buf->start = pos;
	__builtin_arm_dsb(0xf);
	console_pstore_total += len;
}

static void
console_pstore_put(const char *str, int size)
{
	if (!console_pstore_wanted || size <= 0) {
		return;
	}
	if (console_pstore == NULL) {
		/* Only the boot CPU runs until the mapping is installed. */
		for (int i = 0; i < size && console_pstore_early_len < PSTORE_EARLY_BYTES; i++) {
			console_pstore_early[console_pstore_early_len++] = (uint8_t)str[i];
		}
		return;
	}
	boolean_t irq = ml_set_interrupts_enabled(FALSE);
	while (!os_atomic_cmpxchg(&console_pstore_busy, false, true, acquire)) {
		/* A debugger can have stopped the CPU holding the writer lock. */
		if (debug_mode_active() || panic_active()) {
			ml_set_interrupts_enabled(irq);
			return;
		}
	}
	console_pstore_append(str, (uint32_t)size);
	os_atomic_store(&console_pstore_busy, false, release);
	ml_set_interrupts_enabled(irq);

	/* As logwakeup(): only where the scheduler's locks may be taken. The reader's own timer covers the rest. */
	volatile uint32_t *reader = os_atomic_load(&console_pstore_reader, acquire);
	if (reader != NULL && oslog_is_safe()) {
		os_atomic_inc(reader, release);
		thread_wakeup((event_t)(uintptr_t)reader);
	}
}

/* Every write to the ring moves *WORD and wakes the threads that wait on it, until another word or NULL replaces it. */
void console_pstore_follow(volatile uint32_t *word);
void
console_pstore_follow(volatile uint32_t *word)
{
	os_atomic_store(&console_pstore_reader, word, release);
}

/* Rotate a partially filled ring back to append order if a previous
 * writer left a split record that persistent_ram_save_old can decode. */
static void
pstore_reverse(volatile uint8_t *data, uint32_t len)
{
	for (uint32_t i = 0; i < len / 2; i++) {
		uint8_t c = data[i];
		data[i] = data[len - 1 - i];
		data[len - 1 - i] = c;
	}
}

#if __arm64__
static void
console_report_panel_reset(const char *phase)
{
	if (panel_reset_regs != NULL) {
		char line[96];
		const uint32_t ctl = panel_reset_regs[0];
		const uint32_t io = panel_reset_regs[1];
		int len = snprintf(line, sizeof(line),
		    "\nXNU panel RESET_N GPIO98 %s ctl=%08x io=%08x\n", phase, ctl, io);
		console_pstore_put(line, len);
	}
}
#endif

/*
 * The pstore console ring's bytes the panic flow keeps across the reset (osfmk/arm64/machine_routines.c), since the boot chain
 * rewrites this ring from its start at every boot. console_pstore_mark names the point the panic began; console_pstore_copy_since
 * copies into DST, oldest first, the ring from BEFORE bytes ahead of MARK on, at most CAP bytes (the newest dropped), or without a
 * mark the last CAP bytes. 0 without the ring.
 */
uint64_t
console_pstore_mark(void)
{
	return console_pstore != NULL ? console_pstore_total : UINT64_MAX;
}

uint32_t
console_pstore_copy_since(volatile uint8_t *dst, uint32_t cap, uint64_t mark, uint32_t before)
{
	volatile struct pstore_buffer *buf = console_pstore;
	if (buf == NULL) {
		return 0;
	}
	const uint32_t ring = console_pstore_cap, size = buf->size, start = buf->start;
	if (size > ring || start > ring || (size < ring && start != size)) {
		return 0;
	}
	const uint64_t total = console_pstore_total;
	uint64_t want = mark <= total ? total - mark + before : cap;
	want = want < size ? want : size;
	const uint32_t n = want < cap ? (uint32_t)want : cap;
	uint32_t pos = (uint32_t)((start + ring - want) % ring);
	for (uint32_t i = 0; i < n; i++) {
		dst[i] = buf->data[pos];
		if (++pos == ring) {
			pos = 0;
		}
	}
	return n;
}

void
console_pstore_init(void)
{
	uint64_t base = 0, bytes = 0x40000;
	if (!PE_parse_boot_argn("pstore-console", &base, sizeof(base)) || base == 0) {
		console_pstore_wanted = false;
		return;
	}
	(void)PE_parse_boot_argn("pstore-console-size", &bytes, sizeof(bytes));
	if ((base & 3) || bytes < 0x10000 || bytes > 0x1000000 || base > UINT64_MAX - bytes) {
		console_pstore_wanted = false;
		return;
	}
	vm_offset_t offset = base & PAGE_MASK;
	vm_offset_t va = ml_io_map(base - offset, round_page(bytes + offset));
	if (va == 0) {
		console_pstore_wanted = false;
		return;
	}
	volatile struct pstore_buffer *buf = (volatile struct pstore_buffer *)(va + offset);
	console_pstore_cap = (uint32_t)bytes - sizeof(*buf);
	if (buf->signature != PSTORE_SIG || buf->size > console_pstore_cap || buf->start > buf->size) {
		buf->size = 0;
		buf->start = 0;
		buf->signature = PSTORE_SIG;
	} else if (buf->size < console_pstore_cap && buf->start != buf->size) {
		uint32_t start = buf->start, size = buf->size;
		pstore_reverse(buf->data, start);
		pstore_reverse(buf->data + start, size - start);
		pstore_reverse(buf->data, size);
		buf->start = size;
	}
	console_pstore = buf;
	console_pstore_append((const char *)console_pstore_early, console_pstore_early_len);
#if __arm64__
	uint64_t panel_reg = 0;
	if (PE_parse_boot_argn("erhai-panel-reset-reg", &panel_reg, sizeof(panel_reg)) && panel_reg != 0) {
		panel_reset_regs = (volatile const uint32_t *)io_map(panel_reg, 2 * sizeof(uint32_t),
		    VM_WIMG_IO, VM_PROT_READ, false);
		console_report_panel_reset("early");
	}
#endif
}

#if __arm64__
/* DarwinBoot accepts only 32-bit BGRX GOP modes in the boot video descriptor. */
static uint8_t *fbdump_buffer;
static vm_offset_t fbdump_mapping;
static unsigned fbdump_width, fbdump_height, fbdump_capacity;


/* Complement pairs turn one-sided retention faults into detectable erasures. */
#define FBDUMP_COPIES 17u
#define FBDUMP_SLOT_BYTES 0x9000u
#define FBDUMP_SLOT_OFFSET 0x200u
#define FBDUMP_RGB332 3u
#define FBDUMP_RGB332_RLE 4u

struct fbdump_record {
	uint8_t magic[8];
	uint32_t version;
	uint32_t header_bytes;
	uint32_t width;
	uint32_t height;
	uint32_t payload_bytes;
	uint32_t payload_crc32;
	uint64_t boot_tag;
	uint64_t capture_ticks;
	uint32_t row_bytes;
	uint32_t format;
	uint32_t copies;
	uint32_t header_crc32;
};
_Static_assert(sizeof(struct fbdump_record) == 64, "frame record header size");
#define FBDUMP_PAYLOAD_LIMIT ((FBDUMP_SLOT_BYTES - FBDUMP_SLOT_OFFSET) / 2 - sizeof(struct fbdump_record))

static volatile uint8_t *fbdump_mailbox;
static uint64_t fbdump_boot_tag;

static uint32_t
fbdump_crc32(const uint8_t *data, size_t length)
{
	uint32_t crc = UINT32_MAX;
	for (size_t i = 0; i < length; i++) {
		crc ^= data[i];
		for (unsigned bit = 0; bit < 8; bit++) {
			crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
		}
	}
	return ~crc;
}

static void
fbdump_prepare_mailbox(void)
{
	uint64_t base = 0, bytes = 0;
	if (!PE_parse_boot_argn("fbdump-mailbox", &base, sizeof(base)) || base == 0) {
		return;
	}
	(void)PE_parse_boot_argn("fbdump-mailbox-size", &bytes, sizeof(bytes));
	(void)PE_parse_boot_argn("fbdump-id", &fbdump_boot_tag, sizeof(fbdump_boot_tag));
	const vm_size_t length = FBDUMP_COPIES * FBDUMP_SLOT_BYTES;
	if ((base & PAGE_MASK) || bytes < length || base > UINT64_MAX - length) {
		printf("FBDUMP: mailbox does not fit the configured region\n");
		return;
	}
	vm_offset_t mapping = ml_io_map(base, length);
	if (mapping == 0) {
		printf("FBDUMP: mailbox mapping failed\n");
		return;
	}
	fbdump_mailbox = (volatile uint8_t *)mapping;
	for (unsigned copy = 0; copy < FBDUMP_COPIES; copy++) {
		volatile uint8_t *record = fbdump_mailbox + copy * FBDUMP_SLOT_BYTES + FBDUMP_SLOT_OFFSET;
		for (unsigned i = 0; i < 8; i++) {
			record[i] = 0;
			record[sizeof(struct fbdump_record) + i] = 0;
		}
	}
	__builtin_arm_dsb(0xf);
	printf("FBDUMP: mailbox ready, %u copies, tag %llu\n", FBDUMP_COPIES, fbdump_boot_tag);
}

static void
fbdump_save_mailbox(const uint8_t *payload, unsigned bytes, unsigned width, unsigned height, unsigned format)
{
	if (fbdump_mailbox == NULL) {
		return;
	}
	const struct fbdump_record initial = {
		.magic = { 'E', 'R', 'H', 'A', 'I', 'F', 'B', '3' },
		.version = 3,
		.header_bytes = sizeof(struct fbdump_record),
		.width = width,
		.height = height,
		.payload_bytes = bytes,
		.payload_crc32 = fbdump_crc32(payload, bytes),
		.boot_tag = fbdump_boot_tag,
		.capture_ticks = mach_absolute_time(),
		.row_bytes = width,
		.format = format,
		.copies = FBDUMP_COPIES,
	};
	struct fbdump_record header = initial;
	header.header_crc32 = fbdump_crc32((const uint8_t *)&header, sizeof(header) - sizeof(header.header_crc32));
	for (unsigned copy = 0; copy < FBDUMP_COPIES; copy++) {
		volatile uint8_t *record = fbdump_mailbox + copy * FBDUMP_SLOT_BYTES + FBDUMP_SLOT_OFFSET;
		for (unsigned i = 0; i < header.payload_bytes; i++) {
			record[2 * sizeof(header) + i] = payload[i];
			record[2 * sizeof(header) + header.payload_bytes + i] = (uint8_t)~payload[i];
		}
		__builtin_arm_dsb(0xf);
		for (unsigned i = 0; i < sizeof(header); i++) {
			record[i] = ((const uint8_t *)&header)[i];
			record[sizeof(header) + i] = (uint8_t)~((const uint8_t *)&header)[i];
		}
		__builtin_arm_dsb(0xf);
	}
	char line[128];
	int count = snprintf(line, sizeof(line), "\nFBDUMP mailbox %ux%u format=%u bytes=%u crc32=%08x\n",
	    width, height, format, bytes, header.payload_crc32);
	console_pstore_put(line, count);

}

static unsigned
fbdump_encode_rle(const uint8_t *gray, unsigned pixels, uint8_t *encoded, unsigned limit)
{
	unsigned used = 0;
	for (unsigned offset = 0; offset < pixels;) {
		unsigned run = 1;
		while (run < 255 && offset + run < pixels && gray[offset + run] == gray[offset]) {
			run++;
		}
		if (limit - used < 2) {
			return 0;
		}
		encoded[used++] = (uint8_t)run;
		encoded[used++] = gray[offset];
		offset += run;
	}
	return used;
}

static void
fbdump_sample_frame(uint8_t *samples, unsigned w, unsigned h, bool rgb332)
{
	const Boot_Video *v = &((const boot_args *)PE_state.bootArgs)->Video;
	const unsigned long sw = v->v_width, sh = v->v_height, stride = v->v_rowBytes;
	const vm_offset_t fb = fbdump_mapping;
	for (unsigned y = 0; y < h; y++) {
		unsigned long top = y * sh / h, bottom = (y + 1) * sh / h;
		for (unsigned x = 0; x < w; x++) {
			unsigned long left = x * sw / w, right = (x + 1) * sw / w;
			uint64_t red = 0, green = 0, blue = 0;
			for (unsigned long sy = top; sy < bottom; sy++) {
				const volatile uint32_t *row = (const volatile uint32_t *)(fb + sy * stride);
				for (unsigned long sx = left; sx < right; sx++) {
					uint32_t p = row[sx];
					red += (p >> 16) & 255;
					green += (p >> 8) & 255;
					blue += p & 255;
				}
			}
			unsigned long count = (right - left) * (bottom - top);
			if (rgb332) {
				samples[y * w + x] = ((red / count) & 0xe0) |
				    (((green / count) >> 3) & 0x1c) | ((blue / count) >> 6);
			} else {
				uint64_t sum = 77 * red + 150 * green + 29 * blue;
				samples[y * w + x] = (uint8_t)((sum + 128 * count) / (256 * count));
			}
		}
	}

}

static void
console_prepare_boot_framebuffer(void)
{
	uint32_t enabled = 0;
	if (!PE_parse_boot_argn("erhai-fbdump", &enabled, sizeof(enabled)) || enabled != 1) {
		return;
	}
	const Boot_Video *v = &((const boot_args *)PE_state.bootArgs)->Video;
	const unsigned long sw = v->v_width, sh = v->v_height, stride = v->v_rowBytes;
	if (!sw || !sh || !v->v_baseAddr || (v->v_baseAddr & 3) || (stride & 3) ||
	    sw > stride / 4 || (v->v_depth & kBootVideoDepthMask) != 32) {
		printf("FBDUMP: unsupported boot video mode\n");
		return;
	}

	/* Allocate before reset: the largest sample and either RLE or console output. */
	fbdump_prepare_mailbox();
	const unsigned dimension = fbdump_mailbox != NULL ? 1024 : 256;
	const unsigned long scale = MAX((unsigned long)dimension, MAX(sw, sh));
	const unsigned w = (unsigned)MAX(1ul, sw * dimension / scale);
	const unsigned h = (unsigned)MAX(1ul, sh * dimension / scale);
	const unsigned pixels = w * h;
	const unsigned b64_size = ((256 * 256 + 2) / 3) * 4;
	const size_t output_size = MAX(FBDUMP_PAYLOAD_LIMIT, b64_size + (b64_size + 75) / 76 + 96);
	const size_t alloc_size = pixels + output_size;
	uint8_t *gray = kalloc_data(alloc_size, Z_WAITOK);
	if (gray == NULL) {
		printf("FBDUMP: thumbnail allocation failed\n");
		return;
	}

	vm_size_t length = stride * sh;
	/* Reserve the workspace and map the scanout while the VM can still sleep. */
	fbdump_mapping = io_map(v->v_baseAddr, length, VM_WIMG_WCOMB, VM_PROT_READ, false);
	fbdump_width = w;
	fbdump_height = h;
	fbdump_capacity = pixels;
	os_atomic_store(&fbdump_buffer, gray, release);
}
STARTUP(EARLY_BOOT, STARTUP_RANK_MIDDLE, console_prepare_boot_framebuffer);

void
console_dump_boot_framebuffer(void)
{
	/* A nested panic or a racing timer must not reuse a partial capture. */
	uint8_t *gray = os_atomic_xchg(&fbdump_buffer, NULL, acq_rel);
	if (gray == NULL) {
		return;
	}
	console_report_panel_reset("before-fbdump");
	if (fbdump_mailbox != NULL) {
		static const unsigned dimensions[] = { 1024, 512, 256, 160 };
		const Boot_Video *v = &((const boot_args *)PE_state.bootArgs)->Video;
		uint8_t *encoded = gray + fbdump_capacity;
		for (unsigned i = 0; i < sizeof(dimensions) / sizeof(dimensions[0]); i++) {
			unsigned dimension = dimensions[i];
			unsigned long scale = MAX((unsigned long)dimension, MAX(v->v_width, v->v_height));
			unsigned width = (unsigned)MAX(1ul, v->v_width * dimension / scale);
			unsigned height = (unsigned)MAX(1ul, v->v_height * dimension / scale);
			fbdump_sample_frame(gray, width, height, true);
			unsigned bytes = fbdump_encode_rle(gray, width * height, encoded, FBDUMP_PAYLOAD_LIMIT);
			if (bytes != 0) {
				fbdump_save_mailbox(encoded, bytes, width, height, FBDUMP_RGB332_RLE);
				return;
			}
			if (dimension == 160 && width * height <= FBDUMP_PAYLOAD_LIMIT) {
				fbdump_save_mailbox(gray, width * height, width, height, FBDUMP_RGB332);
				return;
			}
		}
		printf("FBDUMP: complete frame exceeds mailbox capacity\n");
		return;
	}
	const unsigned w = fbdump_width, h = fbdump_height, pixels = w * h;
	fbdump_sample_frame(gray, w, h, false);

	static const char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	char *text = (char *)(gray + pixels);
	size_t n = snprintf(text, 64, "\nFBDUMP BEGIN %u %u GRAY8\n", w, h);
	for (unsigned i = 0, column = 0; i < pixels; i += 3) {
		uint32_t triple = (uint32_t)gray[i] << 16;
		if (i + 1 < pixels) {
			triple |= (uint32_t)gray[i + 1] << 8;
		}
		if (i + 2 < pixels) {
			triple |= gray[i + 2];
		}
		text[n++] = alphabet[triple >> 18];
		text[n++] = alphabet[(triple >> 12) & 63];
		text[n++] = i + 1 < pixels ? alphabet[(triple >> 6) & 63] : '=';
		text[n++] = i + 2 < pixels ? alphabet[triple & 63] : '=';
		column += 4;
		if (column == 76 || i + 3 >= pixels) {
			text[n++] = '\n';
			column = 0;
		}
	}
	const char end[] = "FBDUMP END\n";
	memcpy(text + n, end, sizeof(end) - 1);
	n += sizeof(end) - 1;
	/* One record keeps other CPUs' messages out of the base64. Avoid repainting
	 * the display being diagnosed with hundreds of lines of console output. */
	if (console_pstore != NULL) {
		console_pstore_put(text, (int)n);
	} else if (!panic_active() && !debug_mode_active()) {
		console_write(text, (int)n);
	}
}
#endif /* __arm64__ */

/**
 * Write a string of characters to the underlying video or serial console in a
 * synchronized manner. By synchronizing access to a global console buffer, this
 * prevents the serial output from appearing interleaved to the end user when
 * multiple CPUs are outputting to the console at the same time.
 *
 * @note It's safe to call this function even before the console buffer has been
 *       initialized. In that case, the data will be sent directly to the
 *       underlying console with no buffering. This is the same for when the
 *       console is suspended.
 *
 * @note disableConsoleOutput is to be used only by core console and init accessors
 *       such as this function. Returns early if the serial output is disabled and
 *       skips lock acquisition.
 *
 * @param str The string of characters to print.
 * @param size The number of characters in `str` to print.
 */
void
console_write(char *str, int size)
{
	console_pstore_put(str, size);

	if (disableConsoleOutput) {
		return;
	}

	assert(str != NULL);

	char *write_ptr = NULL;
	int chunk_size = CPU_CONS_BUF_SIZE;
	int i = 0;

	if (__improbable(console_suspended || !is_console_initialized() || pmap_in_ppl())) {
		/*
		 * Output directly to console in the following cases:
		 * 1. If this is early in boot before the console has been initialized.
		 * 2. If we're heading into suspend.
		 * 3. If we're in the kernel debugger for a panic/stackshot. If any of
		 *    the other cores happened to halt while holding any of the console
		 *    locks, attempting to use the normal path will result in sadness.
		 * 4. If we're in the PPL. As we synchronize the ring buffer with a
		 *    mutex and preemption is disabled in the PPL, any writes must go
		 *    directly to the hardware device.
		 */
		_cnputs(str, size, true);
		return;
	} else if (__improbable(!console_io_allowed())) {
		return;
	}

	while (size > 0) {
		/**
		 * Restrict the maximum number of characters that can be reserved at
		 * once. This helps prevent one CPU from reserving too much and starving
		 * out the other CPUs.
		 */
		if (size < chunk_size) {
			chunk_size = size;
		}

		/**
		 * Attempt to reserve space in the ring buffer and if that fails, then
		 * keep attempting to drain the ring buffer until there's enough space.
		 * We can't flush the serial console with preemption disabled so return
		 * early to drop the message in that case.
		 */
		while ((write_ptr = console_ring_reserve_space(chunk_size)) == NULL) {
			if (get_preemption_level() != 0) {
				return;
			}

			console_ring_try_empty(false);
		}

		for (i = 0; i < chunk_size; i++) {
			console_ring_put(&write_ptr, str[i]);
		}

		console_ring_unreserve_space();
		str = &str[i];
		size -= chunk_size;
	}

	/* Do good faith flush if preemption is not disabled */
	if (get_preemption_level() == 0) {
		console_ring_try_empty(true);
	}
}

/**
 * Output a character directly to the underlying console (either video or serial).
 * This directly bypasses the console serial buffer (as provided by console_write())
 * and all of the synchronization that provides.
 *
 * @note This function can cause serial data to get printed interleaved if being
 *       called on multiple CPUs at the same time. Only use this function if
 *       there's a specific reason why this serial data can't get synchronized
 *       through the console buffer.
 *
 * @note disableConsoleOutput is to be used only by core console and init accessors
 *       such as this function. Returns early if the serial output is disabled.
 *
 * @param c The character to print.
 */
void
console_write_unbuffered(char c)
{
	console_pstore_put(&c, 1);
	if (disableConsoleOutput) {
		return;
	}

	_cnputc(c, true);
}

/**
 * Write a single character to the selected console (video or serial).
 *
 * @param c The character to print.
 */
void
console_write_char(char c)
{
	console_write(&c, 1);
}

/**
 * Wrapper around the platform-dependent serial input method which handles
 * waiting for a new character and checking for the NMI string.
 *
 * @param wait True if this function should block until a character appears.
 *
 * @return The character if one was read, -1 otherwise.
 */
int
_serial_getc(bool wait)
{
	int c = -1;

	do {
		c = serial_getc();
	} while (wait && c < 0);

	/* Check for the NMI string. */
	if (c == nmi_string[nmi_counter]) {
		nmi_counter++;
		if (nmi_counter == NMI_STRING_SIZE) {
			/* We've got the NMI string, now do an NMI. */
			Debugger("Automatic NMI");
			nmi_counter = 0;
			return '\n';
		}
	} else if (c != -1) {
		nmi_counter = 0;
	}

	return c;
}

/**
 * Typically the video console doesn't support input, but we call into the
 * pexpert to give each platform an opportunity to provide console input through
 * alternative methods if it so desires.
 *
 * Usually a platform will either not provide any input, or will grab input from
 * the serial driver.
 *
 * @return The character if one was read, or -1 otherwise.
 */
int
_vcgetc(__unused bool wait)
{
	char c;

	if (0 == PE_stub_poll_input(0, &c)) {
		return c;
	} else {
		return -1;
	}
}

/**
 * Block until a character is available from the console and return it.
 *
 * @return The character retrieved from the console.
 */
int
console_read_char(void)
{
	const uint32_t idx = get_cons_ops_index();
	return cons_ops[idx].getc(true);
}

/**
 * Attempt to read a character from the console, and if one isn't available,
 * then return immediately.
 *
 * @return The character if one is available, -1 otherwise.
 */
int
console_try_read_char(void)
{
	const uint32_t idx = get_cons_ops_index();
	return cons_ops[idx].getc(false);
}

#ifdef CONFIG_XNUPOST
static uint32_t cons_test_ops_count = 0;

/*
 * Log to console by multiple methods - printf, unbuffered write, console_write()
 */
static void
log_to_console_func(void * arg __unused, wait_result_t wres __unused)
{
	uint64_t thread_id = current_thread()->thread_id;
	char somedata[10] = "123456789";
	for (int i = 0; i < 26; i++) {
		os_atomic_inc(&cons_test_ops_count, relaxed);
		printf(" thid: %llu printf iteration %d\n", thread_id, i);
		console_write_unbuffered((char)('A' + i));
		console_write_unbuffered('\n');
		console_write((char *)somedata, sizeof(somedata));
		delay(10);
	}
	printf("finished the log_to_console_func operations\n\n");
}

/* Test that outputting to the console can occur on multiple threads at the same time. */
kern_return_t
console_serial_parallel_log_tests(void)
{
	thread_t thread;
	kern_return_t kr;
	cons_test_ops_count = 0;

	kr = kernel_thread_start(log_to_console_func, NULL, &thread);
	T_ASSERT_EQ_INT(kr, KERN_SUCCESS, "kernel_thread_start returned successfully");

	delay(100);

	log_to_console_func(NULL, 0);

	/* wait until other thread has also finished */
	while (cons_test_ops_count < 52) {
		delay(1000);
	}

	thread_deallocate(thread);
	T_LOG("parallel_logging tests is now complete. From this point forward we expect full lines\n");
	return KERN_SUCCESS;
}

/* Basic serial test that prints serial output through various methods (printf/T_LOG). */
kern_return_t
console_serial_test(void)
{
	unsigned long i;
	char buffer[CPU_CONS_BUF_SIZE];

	T_LOG("Checking console_ring status.");
	T_ASSERT_EQ_INT(console_ring.len, KERN_CONSOLE_RING_SIZE, "Console ring size is not correct.");

	/* setup buffer to be chars */
	for (i = 0; i < CPU_CONS_BUF_SIZE; i++) {
		buffer[i] = (char)('0' + (i % 10));
	}
	buffer[CPU_CONS_BUF_SIZE - 1] = '\0';

	T_LOG("Printing %d char string to serial one char at a time.", CPU_CONS_BUF_SIZE);
	for (i = 0; i < CPU_CONS_BUF_SIZE; i++) {
		printf("%c", buffer[i]);
	}
	printf("End\n");
	T_LOG("Printing %d char string to serial as a whole", CPU_CONS_BUF_SIZE);
	printf("%s\n", buffer);

	T_LOG("Using console_write call repeatedly for 100 iterations");
	for (i = 0; i < 100; i++) {
		console_write(&buffer[0], 14);
		if ((i % 6) == 0) {
			printf("\n");
		}
	}
	printf("\n");

	T_LOG("Using T_LOG to print buffer %s", buffer);
	return KERN_SUCCESS;
}
#endif
