/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Boot guard decision on the orderly reboot(2) path (osfmk/arm64/machine_routines.c,
 * sm8750_reboot_begin), written in plain inline C so host tests compile the same bytes.
 */
#ifndef SM8750_ORDERLY_POLICY_H
#define SM8750_ORDERLY_POLICY_H

#include <stdbool.h>
#include <stdint.h>
#include "erhai_halt_policy.h"

enum sm8750_orderly_action {
	SM8750_ORDERLY_NONE = 0,         /* guard is not armed */
	SM8750_ORDERLY_NORMAL,           /* restore restart reason to normal (0) */
	SM8750_ORDERLY_ALREADY_NORMAL,   /* restart reason is already normal (0) */
	SM8750_ORDERLY_PANIC,            /* RB_PANIC: keep current restart reason */
	SM8750_ORDERLY_KEEP,             /* erhai-reset-to=bootloader keeps bootloader */
	SM8750_ORDERLY_NO_MILESTONE,     /* milestone exec not seen yet */
};

/*
 * Decide whether an orderly reboot(2) under an armed boot guard should restore
 * the PMIC restart reason to normal (0). If erhai-reset-to=normal already set
 * current_reason == 0 at boot, no extra SPMI write is needed.
 */
static inline enum sm8750_orderly_action
sm8750_orderly_decide(bool armed, bool keep_reason, bool need_exec,
    uint64_t milestone_ns, bool panic, int current_reason)
{
	if (!armed) {
		return SM8750_ORDERLY_NONE;
	}
	if (panic) {
		return SM8750_ORDERLY_PANIC;
	}
	if (keep_reason) {
		return SM8750_ORDERLY_KEEP;
	}
	if (current_reason == 0) {
		return SM8750_ORDERLY_ALREADY_NORMAL;
	}
	if (need_exec && milestone_ns == 0) {
		return SM8750_ORDERLY_NO_MILESTONE;
	}
	return SM8750_ORDERLY_NORMAL;
}

static inline bool
sm8750_orderly_claim(uint32_t *word)
{
	return sm8750_restart_guard_enter(word);
}

static inline void
sm8750_orderly_release(uint32_t *word)
{
	(void)sm8750_restart_mark(word);
	sm8750_restart_guard_leave(word);
}

#endif /* SM8750_ORDERLY_POLICY_H */
