/*
 * Copyright (c) 2026 yzddmr6. Modifications to XNU under the Apple Public Source License 2.0.
 *
 * Pure inline C decoders and guards for SM8750 sleep blocker observation and pre-ADSP LLCC ISLAND1
 * setup (no kernel headers, host-testable):
 *   1. SMEM@0x81d00000 (0x200000 bytes, Linux arch/arm64/boot/dts/qcom/sm8750.dtsi and
 *      drivers/soc/qcom/smem.c + drivers/soc/qcom/qcom_stats.c): read-only partition lookup and
 *      subsystem sleep_stats decoding with live-sleep duration adjustment.
 *   2. LLCC ISLAND1 (SCID 12, Linux drivers/soc/qcom/llcc-qcom.c sm8750_data /
 *      _qcom_llcc_cfg_program_v6 and sm8750.dtsi system-cache-controller@24800000): pre-ADSP
 *      programming preconditions and OR/AND readback verification.
 */
#ifndef SM8750_PM_BLOCKERS_H
#define SM8750_PM_BLOCKERS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---- 1. SMEM subsystem sleep_stats (Linux smem.c & qcom_stats.c) ---- */

#define SM8750_SMEM_PA              0x81D00000ULL /* arch/arm64/boot/dts/qcom/sm8750.dtsi smem@81d00000 */
#define SM8750_SMEM_SIZE            0x200000u

#define SM8750_SMEM_TOC_MAGIC       0x434F5424u   /* "$TOC" */
#define SM8750_SMEM_PART_MAGIC      0x54525024u   /* "$PRT" */
#define SM8750_SMEM_CANARY          0xA5A5u
#define SM8750_SMEM_TOC_HEADER      32u
#define SM8750_SMEM_TOC_ENTRY       48u
#define SM8750_SMEM_PART_HEADER     32u
#define SM8750_SMEM_ENTRY_HEADER    16u
#define SM8750_SMEM_LOCAL_HOST      0u
#define SM8750_SMEM_GLOBAL_HOST     0xFFFEu
#define SM8750_SMEM_HOST_ANY        0xFFFFu

struct sm8750_smem_part {
	uint32_t offset;
	uint32_t size;
	uint32_t cacheline;
};

struct sm8750_smem_subsys_desc {
	const char *name;
	uint16_t    item;
	uint16_t    pid;
};

/*
 * Linux drivers/soc/qcom/qcom_stats.c subsystems[] table, ordered with APSS and the primary
 * SM8750 subsystems first so they stay visible even in bounded log lines; absent items are skipped.
 */
static const struct sm8750_smem_subsys_desc sm8750_smem_subsystems[] = {
	{ "apss",        631u, SM8750_SMEM_HOST_ANY },
	{ "adsp",        606u, 2u  },
	{ "adsp_island", 613u, 2u  },
	{ "cdsp",        607u, 5u  },
	{ "soccp",       607u, 19u },
	{ "modem",       605u, 1u  },
	{ "gpu",         609u, 0u  },
	{ "display",     610u, 0u  },
	{ "wpss",        605u, 13u },
	{ "slpi",        608u, 3u  },
	{ "slpi_island", 613u, 3u  },
	{ "cdsp1",       607u, 12u },
	{ "gpdsp0",      607u, 17u },
	{ "gpdsp1",      607u, 18u },
	{ "dcp",         607u, 22u },
};

#define SM8750_SMEM_SUBSYS_COUNT \
	(sizeof(sm8750_smem_subsystems) / sizeof(sm8750_smem_subsystems[0]))

struct sm8750_smem_sleep_stat {
	uint32_t stat_type;
	uint32_t count;
	uint64_t last_entered;
	uint64_t last_exited;
	uint64_t accumulated;
	bool     in_sleep;
};

static inline uint32_t
sm8750_smem_rd32(const volatile uint32_t *smem_words, uint32_t byte_off)
{
	return smem_words[byte_off >> 2];
}

static inline bool
sm8750_smem_fits(uint64_t at, uint64_t len, uint64_t limit)
{
	return at <= limit && len <= limit - at;
}

static inline uint32_t
sm8750_smem_align_up(uint32_t val, uint32_t align)
{
	return (val + align - 1u) & ~(align - 1u);
}

static inline bool
sm8750_smem_find_partition(const volatile uint32_t *smem, uint32_t smem_size,
    uint16_t host, uint16_t remote, struct sm8750_smem_part *out)
{
	if (smem == NULL || smem_size < 0x2000u || (smem_size & 0xfffu) != 0u) {
		return false;
	}
	const uint32_t toc = smem_size - 0x1000u;
	if (sm8750_smem_rd32(smem, toc) != SM8750_SMEM_TOC_MAGIC ||
	    sm8750_smem_rd32(smem, toc + 4u) != 1u) {
		return false;
	}
	const uint32_t count = sm8750_smem_rd32(smem, toc + 8u);
	if (count > (0x1000u - SM8750_SMEM_TOC_HEADER) / SM8750_SMEM_TOC_ENTRY) {
		return false;
	}
	for (uint32_t i = 0; i < count; i++) {
		const uint32_t e = toc + SM8750_SMEM_TOC_HEADER + i * SM8750_SMEM_TOC_ENTRY;
		const uint32_t off = sm8750_smem_rd32(smem, e);
		const uint32_t sz = sm8750_smem_rd32(smem, e + 4u);
		const uint32_t hosts = sm8750_smem_rd32(smem, e + 12u);
		const uint32_t cl = sm8750_smem_rd32(smem, e + 16u);
		const uint16_t h0 = (uint16_t)(hosts & 0xffffu);
		const uint16_t h1 = (uint16_t)(hosts >> 16);
		if (off == 0u || sz == 0u) {
			continue;
		}
		if (!((h0 == host && h1 == remote) || (h0 == remote && h1 == host))) {
			continue;
		}
		if (!sm8750_smem_fits(off, sz, toc) || sz < SM8750_SMEM_PART_HEADER + 2u * SM8750_SMEM_ENTRY_HEADER ||
		    (off & 7u) != 0u || (sz & 3u) != 0u) {
			return false;
		}
		if (cl != 0u && (cl & (cl - 1u)) != 0u) {
			return false;
		}
		if (sm8750_smem_rd32(smem, off) != SM8750_SMEM_PART_MAGIC ||
		    sm8750_smem_rd32(smem, off + 4u) != hosts ||
		    sm8750_smem_rd32(smem, off + 8u) != sz) {
			return false;
		}
		const uint32_t free_u = sm8750_smem_rd32(smem, off + 12u);
		const uint32_t free_c = sm8750_smem_rd32(smem, off + 16u);
		if (free_u < SM8750_SMEM_PART_HEADER || free_u > free_c || free_c > sz) {
			return false;
		}
		out->offset = off;
		out->size = sz;
		out->cacheline = cl != 0u ? cl : 8u;
		return true;
	}
	return false;
}

static inline bool
sm8750_smem_find_in_part(const volatile uint32_t *smem, const struct sm8750_smem_part *p,
    uint16_t item, uint32_t *item_off, uint32_t *item_size)
{
	/* Uncached list: forward from PART_HEADER to offset_free_uncached (smem.c qcom_smem_get_private). */
	const uint32_t end_u = sm8750_smem_rd32(smem, p->offset + 12u);
	if (end_u >= SM8750_SMEM_PART_HEADER && end_u <= p->size) {
		uint32_t at = SM8750_SMEM_PART_HEADER;
		while (at < end_u && (at & 3u) == 0u) {
			if (!sm8750_smem_fits(at, SM8750_SMEM_ENTRY_HEADER, end_u)) {
				break;
			}
			const uint32_t w0 = sm8750_smem_rd32(smem, p->offset + at);
			const uint32_t bytes = sm8750_smem_rd32(smem, p->offset + at + 4u);
			const uint32_t pads = sm8750_smem_rd32(smem, p->offset + at + 8u);
			if ((w0 & 0xffffu) != SM8750_SMEM_CANARY) {
				break;
			}
			const uint32_t pad_data = pads & 0xffffu;
			const uint32_t pad_hdr = pads >> 16;
			const uint64_t step = (uint64_t)SM8750_SMEM_ENTRY_HEADER + pad_hdr + bytes;
			if (step > (uint64_t)(end_u - at) || pad_data > bytes) {
				break;
			}
			if ((w0 >> 16) == item) {
				const uint32_t off = p->offset + at + SM8750_SMEM_ENTRY_HEADER + pad_hdr;
				if ((off & 3u) != 0u) {
					return false;
				}
				*item_off = off;
				*item_size = bytes - pad_data;
				return true;
			}
			at += (uint32_t)step;
		}
	}
	/* Cached list: backward from end of partition to offset_free_cached (smem.c qcom_smem_get_private). */
	const uint32_t end_c = sm8750_smem_rd32(smem, p->offset + 16u);
	const uint32_t hdr = sm8750_smem_align_up(SM8750_SMEM_ENTRY_HEADER, p->cacheline);
	if (hdr >= SM8750_SMEM_ENTRY_HEADER && hdr <= p->size && end_c <= p->size) {
		uint32_t e = p->size - hdr;
		while (e > end_c && (e & 3u) == 0u) {
			const uint32_t w0 = sm8750_smem_rd32(smem, p->offset + e);
			const uint32_t bytes = sm8750_smem_rd32(smem, p->offset + e + 4u);
			const uint32_t pads = sm8750_smem_rd32(smem, p->offset + e + 8u);
			const uint32_t pad_data = pads & 0xffffu;
			if ((w0 & 0xffffu) != SM8750_SMEM_CANARY || bytes > e ||
			    e - bytes < SM8750_SMEM_PART_HEADER || pad_data > bytes) {
				break;
			}
			if ((w0 >> 16) == item) {
				const uint32_t off = p->offset + e - bytes;
				if ((off & 3u) != 0u) {
					return false;
				}
				*item_off = off;
				*item_size = bytes - pad_data;
				return true;
			}
			if ((uint64_t)bytes + hdr > e) {
				break;
			}
			e -= bytes + hdr;
		}
	}
	return false;
}

/*
 * Resolve an SMEM item using Linux __qcom_smem_get() rules (drivers/soc/qcom/smem.c:680-699):
 * if a private partition exists for (APPS=0, pid), search only that partition; otherwise search
 * the global partition (0xFFFE, 0xFFFE).
 */
static inline bool
sm8750_smem_lookup_item(const volatile uint32_t *smem, uint32_t smem_size,
    uint16_t pid, uint16_t item, uint32_t *item_off, uint32_t *item_size)
{
	struct sm8750_smem_part part;
	if (pid != SM8750_SMEM_HOST_ANY &&
	    sm8750_smem_find_partition(smem, smem_size, SM8750_SMEM_LOCAL_HOST, pid, &part)) {
		return sm8750_smem_find_in_part(smem, &part, item, item_off, item_size);
	}
	if (sm8750_smem_find_partition(smem, smem_size, SM8750_SMEM_GLOBAL_HOST, SM8750_SMEM_GLOBAL_HOST, &part)) {
		return sm8750_smem_find_in_part(smem, &part, item, item_off, item_size);
	}
	return false;
}

/*
 * Read a 32-byte struct sleep_stats from SMEM (drivers/soc/qcom/qcom_stats.c:80-101) with
 * retry consistency across the 32-bit words and live-sleep duration adjustment using NOW_TICKS
 * (19.2 MHz arch timer).
 */
static inline bool
sm8750_smem_read_sleep_stat(const volatile uint32_t *smem, uint32_t smem_size,
    uint16_t pid, uint16_t item, uint64_t now_ticks, struct sm8750_smem_sleep_stat *out)
{
	uint32_t off = 0, sz = 0;
	if (!sm8750_smem_lookup_item(smem, smem_size, pid, item, &off, &sz)) {
		return false;
	}
	if (sz < 32u || (off & 3u) != 0u || !sm8750_smem_fits(off, 32u, smem_size)) {
		return false;
	}
	uint32_t w[8] = { 0 };
	for (int attempt = 0; attempt < 4; attempt++) {
		for (uint32_t i = 0; i < 8u; i++) {
			w[i] = sm8750_smem_rd32(smem, off + i * 4u);
		}
		if (sm8750_smem_rd32(smem, off + 4u) == w[1] &&
		    sm8750_smem_rd32(smem, off + 12u) == w[3] &&
		    sm8750_smem_rd32(smem, off + 20u) == w[5] &&
		    sm8750_smem_rd32(smem, off + 28u) == w[7]) {
			break;
		}
	}
	out->stat_type = w[0];
	out->count = w[1];
	out->last_entered = ((uint64_t)w[3] << 32) | w[2];
	out->last_exited = ((uint64_t)w[5] << 32) | w[4];
	out->accumulated = ((uint64_t)w[7] << 32) | w[6];
	out->in_sleep = out->last_entered > out->last_exited;
	if (out->in_sleep && now_ticks >= out->last_entered) {
		out->accumulated += now_ticks - out->last_entered;
	}
	return true;
}

/* ---- 2. LLCC ISLAND1 (SCID 12) pre-ADSP reservation plan (Linux llcc-qcom.c) ---- */

#define SM8750_LLCC_BCAST_OR_PA     0x26800000ULL /* sm8750.dtsi llcc_broadcast_base */
#define SM8750_LLCC_BCAST_AND_PA    0x26C00000ULL /* sm8750.dtsi llcc_broadcast_and_base */
#define SM8750_LLCC_BANK0_PA        0x24800000ULL /* sm8750.dtsi llcc0_base */
#define SM8750_LLCC_V6_HW_INFO_OFF  0x64000u      /* llcc_v6_reg_offset[LLCC_COMMON_HW_INFO] */
#define SM8750_LLCC_V6_STATUS0_OFF  0x6400Cu      /* llcc_v6_reg_offset[LLCC_COMMON_STATUS0] */
#define SM8750_LLCC_ISLAND1_SCID    12u           /* sm8750_data LLCC_ISLAND1 */
#define SM8750_LLCC_ISLAND1_STAT    (SM8750_LLCC_ISLAND1_SCID * 0x1000u + 4u)
#define SM8750_LLCC_V6_MIN_VER      0x06000000u   /* LLCC_VERSION_6_0_0_0 */
#define SM8750_LLCC_ISLAND1_RES     0x7FFFFFFFu   /* sm8750_data .res_ways (commit fe4e21aecb0b) */
#define SM8750_LLCC_ISLAND1_BONUS   0u
#define SM8750_LLCC_ISLAND1_CAP_KIB 7936u         /* sm8750_data .max_cap */
#define SM8750_LLCC_ISLAND1_ATTR2   ((1u << 8) | (7u << 12)) /* fixed_size=1, priority=7 */

enum sm8750_llcc_plan_status {
	SM8750_LLCC_PLAN_ALREADY_RESERVED = 0,
	SM8750_LLCC_PLAN_PROGRAM          = 1,
	SM8750_LLCC_PLAN_BAD_HW           = 2,
	SM8750_LLCC_PLAN_ACTIVE           = 3,
	SM8750_LLCC_PLAN_BAD_BANKS        = 4,
};

struct sm8750_llcc_plan {
	enum sm8750_llcc_plan_status status;
	uint32_t banks;
	uint32_t attr0_want;
	uint32_t attr1_want;
	uint32_t attr2_want;
	uint32_t attr3_want;
	bool     write_attr2;
	bool     write_attr3;
};

static inline uint32_t
sm8750_llcc_island1_attr3(uint32_t banks)
{
	/* llcc-qcom.c: MAX_CAP_TO_BYTES(max_cap) / num_banks >> CACHE_LINE_SIZE_SHIFT (6). */
	return banks != 0u ? (uint32_t)(((uint64_t)SM8750_LLCC_ISLAND1_CAP_KIB * 1024ULL / banks) >> 6) : 0u;
}

static inline struct sm8750_llcc_plan
sm8750_llcc_plan_island1(uint32_t hw_info, uint32_t status0, uint32_t trp_status,
    uint32_t or_attr0, uint32_t and_attr0, uint32_t or_attr1, uint32_t or_attr2, uint32_t or_attr3)
{
	struct sm8750_llcc_plan plan = {
		.status = SM8750_LLCC_PLAN_BAD_HW,
		.banks = (status0 >> 28) & 0xfu,
		.attr0_want = SM8750_LLCC_ISLAND1_RES,
		.attr1_want = SM8750_LLCC_ISLAND1_BONUS,
		.attr2_want = SM8750_LLCC_ISLAND1_ATTR2,
		.attr3_want = or_attr3,
		.write_attr2 = or_attr2 == 0u,
		.write_attr3 = or_attr3 == 0u,
	};
	if (hw_info == 0xffffffffu || hw_info < SM8750_LLCC_V6_MIN_VER ||
	    (or_attr0 == 0xffffffffu && or_attr1 == 0xffffffffu)) {
		plan.status = SM8750_LLCC_PLAN_BAD_HW;
		return plan;
	}
	if (or_attr0 == SM8750_LLCC_ISLAND1_RES && and_attr0 == SM8750_LLCC_ISLAND1_RES &&
	    or_attr1 == SM8750_LLCC_ISLAND1_BONUS) {
		plan.status = SM8750_LLCC_PLAN_ALREADY_RESERVED;
		return plan;
	}
	if ((trp_status & 1u) != 0u) {
		plan.status = SM8750_LLCC_PLAN_ACTIVE;
		return plan;
	}
	if (plan.write_attr3) {
		if (plan.banks == 0u || plan.banks > 15u) {
			plan.status = SM8750_LLCC_PLAN_BAD_BANKS;
			return plan;
		}
		plan.attr3_want = sm8750_llcc_island1_attr3(plan.banks);
	}
	plan.status = SM8750_LLCC_PLAN_PROGRAM;
	return plan;
}

static inline bool
sm8750_llcc_verify_island1(const struct sm8750_llcc_plan *plan, uint32_t or_attr0, uint32_t and_attr0,
    uint32_t or_attr1, uint32_t or_attr2, uint32_t or_attr3)
{
	if (or_attr0 != plan->attr0_want || and_attr0 != plan->attr0_want || or_attr1 != plan->attr1_want) {
		return false;
	}
	if (plan->write_attr2 && or_attr2 != plan->attr2_want) {
		return false;
	}
	if (plan->write_attr3 && or_attr3 != plan->attr3_want) {
		return false;
	}
	return true;
}

#endif /* SM8750_PM_BLOCKERS_H */
