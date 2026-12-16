/*
 * The clutch bucket group interactivity arithmetic of sched_clutch.c, without kernel headers so that the host tests compile it.
 * Adapted from sqlsec/Snapdragon-Hackintosh patches/xnu-x1e/0024.
 */
#ifndef _KERN_SCHED_CLUTCH_INTERACTIVITY_H_
#define _KERN_SCHED_CLUTCH_INTERACTIVITY_H_

#include <stdint.h>

/*
 * The ULE-style score of a (used, blocked) pair in [0, 2 * pri]; a pair with no history keeps the previous score.
 */
static inline uint8_t
sched_clutch_score_from_pair(uint64_t cpu_used, uint64_t cpu_blocked, uint8_t pri, uint8_t previous)
{
	if (cpu_blocked == 0 && cpu_used == 0) {
		return previous;
	}
	if (pri == 0) {
		return 0;
	}
	const uint64_t limit = UINT64_MAX / pri;
	while (cpu_used > limit || cpu_blocked > limit) {
		cpu_used >>= 1;
		cpu_blocked >>= 1;
	}
	if (cpu_blocked > cpu_used) {
		return (uint8_t)(pri + ((uint64_t)pri * (cpu_blocked - cpu_used)) / cpu_blocked);
	}
	return (uint8_t)(((uint64_t)pri * cpu_blocked) / cpu_used);
}

/*
 * Whole pending intervals in pending_delta. The caller adds one score point per interval, and the score tops out at 2 * pri, so
 * saturating at UINT8_MAX loses nothing where a truncation to uint8_t would wrap 256 intervals to none.
 */
static inline uint8_t
sched_clutch_pending_intervals(uint64_t pending_delta, uint64_t interactivity_delta)
{
	if (interactivity_delta == 0 || pending_delta < interactivity_delta) {
		return 0;
	}
	const uint64_t intervals = pending_delta / interactivity_delta;
	return intervals > UINT8_MAX ? UINT8_MAX : (uint8_t)intervals;
}

/*
 * Moves (used, blocked) along their total so that the score rises by one per pending interval, up to 2 * pri. The total is at
 * least min_window, so a group whose blocked time has decayed to 0 still gains its points instead of collapsing to (0, 0).
 */
static inline void
sched_clutch_cpu_pending_adjust(uint64_t *cpu_used, uint64_t *cpu_blocked, uint8_t pending_intervals, uint8_t pri,
    uint8_t previous, uint64_t min_window)
{
	if (pending_intervals == 0 || pri == 0) {
		return;
	}
	const uint64_t used = *cpu_used, blocked = *cpu_blocked;
	const uint32_t max_score = (uint32_t)pri * 2u;
	uint32_t target = sched_clutch_score_from_pair(used, blocked, pri, previous);
	if (target > max_score) {
		target = max_score;
	}
	target += pending_intervals;
	if (target > max_score) {
		target = max_score;
	}
	uint64_t total = used + blocked;
	if (total < used) {
		total = UINT64_MAX;
	}
	if (total < min_window) {
		total = min_window;
	}
	if (total > UINT64_MAX / pri) {
		total = UINT64_MAX / pri;
	}
	if (total == 0) {
		return;
	}
	const uint64_t m = pri;
	if (target <= m) {
		/* blocked / used = target / m; blocked rounded up so the floored score reaches the target. */
		const uint64_t denom = m + target, q = total / denom, r = total % denom;
		uint64_t new_blocked = q * target + (r * target + denom - 1u) / denom;
		if (new_blocked > total) {
			new_blocked = total;
		}
		*cpu_blocked = new_blocked;
		*cpu_used = total - new_blocked;
	} else {
		/* used / blocked = (2m - target) / m */
		const uint64_t rem = max_score - target, denom = m + rem, q = total / denom, r = total % denom;
		const uint64_t new_used = q * rem + (r * rem) / denom;
		*cpu_used = new_used;
		*cpu_blocked = total - new_used;
	}
}

#endif /* _KERN_SCHED_CLUTCH_INTERACTIVITY_H_ */
