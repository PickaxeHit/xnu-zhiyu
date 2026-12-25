/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * How the last macOS session ended, kept across the reset in the high half of one PMIC SDAM byte (osfmk/arm64/machine_routines.c,
 * zhiyu-reset-cause-sdam). The byte is the sleep forensics' wake-reason byte (SDAM2 0x68 + 6, sm8750_pm.c): its low half is the
 * wake reason (0..9), and each writer changes only its own half. The boot reads the cause and writes NONE; each path of this
 * kernel that resets the tablet writes its cause just before it does. NONE at the next boot is a reset none of them made: a
 * watchdog bite, a firmware, hypervisor or PMIC reset, or a power loss. Plain inline C, so host tests compile the same bytes.
 */
#ifndef ZHIYU_RESET_CAUSE_H
#define ZHIYU_RESET_CAUSE_H

#include <stdbool.h>
#include <stdint.h>

/* The cause's bits in the byte; the other four are the wake reason's. Values as the byte reads them, the wake reason masked off. */
#define ZHIYU_RESET_MASK        0xf0u
#define ZHIYU_RESET_NONE        0x00u   /* the session is up, or no kernel path recorded how it ended */
#define ZHIYU_RESET_RESTART     0x10u   /* an orderly restart */
#define ZHIYU_RESET_POWER_OFF   0x20u   /* an orderly power-off */
#define ZHIYU_RESET_TIMED       0x30u   /* zhiyu-reset-after's timed reset */
#define ZHIYU_RESET_GUARD       0x40u   /* the boot guard: not healthy in time */
#define ZHIYU_RESET_GUARD_CPU   0x50u   /* the boot guard: a CPU stopped taking interrupts */
#define ZHIYU_RESET_GUARD_HALT  0x60u   /* the boot guard: reboot(2) did not finish */
#define ZHIYU_RESET_PANIC       0x70u   /* a kernel panic */
/* Bit 7 on a cause past a shutdown (timed, guard, panic): an orderly restart or power-off had begun when it was written (0xf0 a
 * panic during the shutdown), so a clean restart (0x10) and a restart that went wrong read apart. */
#define ZHIYU_RESET_ORDERLY     0x80u

/* The rank of a cause: a later cause replaces an earlier one of the same rank or below, so a panic during a restart, or the guard
 * ending a restart that hung, is what the next boot reads; -1 for bit 7 on a cause it never rides. */
static inline int
zhiyu_reset_cause_rank(uint8_t cause)
{
	int rank;
	switch (cause & ZHIYU_RESET_MASK & ~ZHIYU_RESET_ORDERLY) {
	case ZHIYU_RESET_NONE:
		rank = 0;
		break;
	case ZHIYU_RESET_RESTART:
	case ZHIYU_RESET_POWER_OFF:
		rank = 1;
		break;
	case ZHIYU_RESET_TIMED:
	case ZHIYU_RESET_GUARD:
	case ZHIYU_RESET_GUARD_CPU:
	case ZHIYU_RESET_GUARD_HALT:
		rank = 2;
		break;
	default:
		rank = 3;   /* ZHIYU_RESET_PANIC */
		break;
	}
	return (cause & ZHIYU_RESET_ORDERLY) && rank < 2 ? -1 : rank;
}

/* Whether CAUSE is written over NOW, the cause as this boot last wrote it. */
static inline bool
zhiyu_reset_cause_replaces(uint8_t cause, uint8_t now)
{
	const int rank = zhiyu_reset_cause_rank(cause);
	return rank > 0 && cause != now && rank >= zhiyu_reset_cause_rank(now);
}

/* The cause a reset path writes: bit 7 once an orderly restart or power-off has begun (ORDERLY), except on those two. */
static inline uint8_t
zhiyu_reset_cause_value(uint8_t cause, bool orderly)
{
	const bool shutdown = cause == ZHIYU_RESET_RESTART || cause == ZHIYU_RESET_POWER_OFF;
	return (uint8_t)(cause | (orderly && !shutdown ? ZHIYU_RESET_ORDERLY : 0));
}

/* The byte with CAUSE in its high half and the wake reason of OLD in its low half. */
static inline uint8_t
zhiyu_reset_cause_merge(uint8_t old, uint8_t cause)
{
	return (uint8_t)((old & ~ZHIYU_RESET_MASK) | (cause & ZHIYU_RESET_MASK));
}

/* The cause without bit 7; zhiyu_reset_cause_during names bit 7. */
static inline const char *
zhiyu_reset_cause_text(uint8_t cause)
{
	if (zhiyu_reset_cause_rank(cause) < 0) {
		return "an unknown value";
	}
	switch (cause & ZHIYU_RESET_MASK & ~ZHIYU_RESET_ORDERLY) {
	case ZHIYU_RESET_NONE:
		return "no recorded cause: a reset that no kernel path made (a watchdog bite, a firmware, hypervisor or PMIC reset, or a "
		       "power loss)";
	case ZHIYU_RESET_RESTART:
		return "an orderly restart";
	case ZHIYU_RESET_POWER_OFF:
		return "an orderly power-off";
	case ZHIYU_RESET_TIMED:
		return "the timed reset (zhiyu-reset-after)";
	case ZHIYU_RESET_GUARD:
		return "the boot guard's reset: not healthy in time";
	case ZHIYU_RESET_GUARD_CPU:
		return "the boot guard's reset: a CPU stopped taking interrupts";
	case ZHIYU_RESET_GUARD_HALT:
		return "the boot guard's reset: reboot(2) did not finish";
	default:
		return "a kernel panic";
	}
}

static inline const char *
zhiyu_reset_cause_during(uint8_t cause)
{
	return zhiyu_reset_cause_rank(cause) > 1 && (cause & ZHIYU_RESET_ORDERLY) ? " during an orderly restart or power-off" : "";
}

#endif /* ZHIYU_RESET_CAUSE_H */
