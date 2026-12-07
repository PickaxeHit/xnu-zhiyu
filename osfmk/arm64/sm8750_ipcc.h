/*
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 * SM8750 IPCC doorbell draining for s2idle (SPI 229 / GIC INTID 261).
 * Hardware spec: Linux arch/arm64/boot/dts/qcom/sm8750.dtsi (ipcc: mailbox@406000,
 * interrupts = <GIC_SPI 229 IRQ_TYPE_LEVEL_HIGH>) and drivers/mailbox/qcom-ipcc.c.
 */
#ifndef _ARM64_SM8750_IPCC_H_
#define _ARM64_SM8750_IPCC_H_

#include <stdint.h>

/* Linux arch/arm64/boot/dts/qcom/sm8750.dtsi (ipcc: mailbox@406000) */
#define SM8750_IPCC_PHYS                 0x00406000ULL
#define SM8750_IPCC_SIZE                 0x1000u
#define SM8750_IPCC_INTID                (32u + 229u)    /* GIC_SPI 229 */

/* Linux drivers/mailbox/qcom-ipcc.c */
#define SM8750_IPCC_RECV_ID              0x10u
#define SM8750_IPCC_RECV_SIGNAL_CLEAR    0x1cu
#define SM8750_IPCC_NO_PENDING_IRQ       (~0u)
#define SM8750_IPCC_DRAIN_MAX            64u

#if defined(__aarch64__) && defined(KERNEL)
static inline void
sm8750_ipcc_dsb(void)
{
	__builtin_arm_dsb(DSB_SY);
}
#else
static inline void
sm8750_ipcc_dsb(void)
{
}
#endif

/*
 * Drain pending APPS IPCC signals using the read-ID, clear-signal sequence from
 * Linux drivers/mailbox/qcom-ipcc.c (qcom_ipcc_irq_fn). Returns the number of
 * signals cleared (bounded by SM8750_IPCC_DRAIN_MAX).
 */
static inline uint32_t
sm8750_ipcc_drain_signals(uint32_t (*rd)(void *, uint32_t), void (*wr)(void *, uint32_t, uint32_t), void *ctx)
{
	uint32_t cleared = 0u;
	for (uint32_t i = 0u; i < SM8750_IPCC_DRAIN_MAX; i++) {
		uint32_t hwirq = rd(ctx, SM8750_IPCC_RECV_ID);
		if (hwirq == SM8750_IPCC_NO_PENDING_IRQ) {
			break;
		}
		wr(ctx, SM8750_IPCC_RECV_SIGNAL_CLEAR, hwirq);
		sm8750_ipcc_dsb();
		cleared++;
	}
	return cleared;
}

#endif /* _ARM64_SM8750_IPCC_H_ */
