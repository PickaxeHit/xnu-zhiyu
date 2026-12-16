/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * What a CPU that stopped answering was doing, from what another CPU can read (osfmk/arm64/sm8750_pm.c, sm8750_stuck_dump):
 * the verdict on its "sm8750-stuck:" lines. Plain inline C, so host tests compile the same bytes.
 */
#ifndef SM8750_STUCK_POLICY_H
#define SM8750_STUCK_POLICY_H

#include <stdbool.h>
#include <stdint.h>

/* One CPU as memory shows it. Times are counter ticks, 0 for never. */
struct sm8750_stuck_view {
	uint64_t idle_in, idle_out;     /* its last idle entry and exit (sm8750_idle_do) */
	uint64_t irq_in, irq_out;       /* its last interrupt's entry and exit (sleh_irq) */
	bool in_irq;                    /* cpu_int_state is set: it is inside an interrupt */
	bool poked;                     /* a nop IPI was sent to it */
	uint32_t poke_irqs;             /* the interrupts it took after that IPI */
};

enum {
	SM8750_STUCK_ANSWERS,           /* it took the IPI: it takes interrupts, so its park thread was not run */
	SM8750_STUCK_IN_IDLE,           /* in an idle state it never left: a wakeup lost there */
	SM8750_STUCK_IN_IRQ,            /* in an interrupt it never left */
	SM8750_STUCK_IN_THREAD,         /* out of idle and of interrupts, taking none: its thread masked them or stalls on a load */
};

static inline int
sm8750_stuck_verdict(const struct sm8750_stuck_view *v)
{
	if (v->poked && v->poke_irqs != 0) {
		return SM8750_STUCK_ANSWERS;
	}
	if (v->idle_in != 0 && v->idle_out < v->idle_in) {
		return SM8750_STUCK_IN_IDLE;
	}
	if (v->in_irq || (v->irq_in != 0 && v->irq_out < v->irq_in)) {
		return SM8750_STUCK_IN_IRQ;
	}
	return SM8750_STUCK_IN_THREAD;
}

static inline const char *
sm8750_stuck_verdict_name(int verdict)
{
	static const char *const names[] = { "answers", "in-idle", "in-irq", "in-thread" };
	return verdict >= 0 && verdict < (int)(sizeof(names) / sizeof(names[0])) ? names[verdict] : "?";
}

/* Counter ticks THEN as microseconds before NOW, at FRQ ticks a second: -1 for never, 0 when THEN was stored after NOW was read. */
static inline long long
sm8750_stuck_ago_us(uint64_t now, uint64_t then, uint64_t frq)
{
	if (then == 0) {
		return -1;
	}
	if (then >= now || frq == 0) {
		return 0;
	}
	const uint64_t d = now - then;
	return (long long)(d / frq * 1000000u + d % frq * 1000000u / frq);
}

#endif /* SM8750_STUCK_POLICY_H */
