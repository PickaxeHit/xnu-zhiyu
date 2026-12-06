/*
 * SPDX-License-Identifier: APSL-2.0
 * Copyright (c) 2026 yzddmr6.
 *
 * Unified SM8750 RPMh DRV2 transport, cmd-db reader, software sleep/wake cache,
 * SM8750 SLV_ARC / keepalive BCM table, and VCD-grouped TCS flush planner.
 * Hardware layout and protocol match Linux drivers/soc/qcom/rpmh-rsc.c (v3.0),
 * drivers/soc/qcom/rpmh.c, drivers/soc/qcom/cmd-db.c, drivers/interconnect/qcom/sm8750.c,
 * drivers/interconnect/qcom/bcm-voter.c, drivers/pmdomain/qcom/rpmhpd.c, and
 * drivers/clk/qcom/clk-rpmh.c (arch/arm64/boot/dts/qcom/sm8750.dtsi).
 */

#ifndef _ARM64_SM8750_RPMH_H_
#define _ARM64_SM8750_RPMH_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef KERNEL
#include <mach/kern_return.h>
#else
#ifndef KERN_SUCCESS
typedef int kern_return_t;
#define KERN_SUCCESS           0
#define KERN_INVALID_ARGUMENT  4
#define KERN_FAILURE           5
#define KERN_RESOURCE_SHORTAGE 6
#define KERN_OPERATION_TIMED_OUT 49
#endif
#endif

#define SM8750_RPMH_STATE_ACTIVE 0u /* Linux include/soc/qcom/tcs.h: RPMH_ACTIVE_ONLY_STATE */
#define SM8750_RPMH_STATE_WAKE   1u /* RPMH_WAKE_ONLY_STATE */
#define SM8750_RPMH_STATE_SLEEP  2u /* RPMH_SLEEP_STATE */

struct sm8750_rpmh_cmd {
	uint32_t addr;
	uint32_t data;
	uint32_t wait;
};

#ifdef KERNEL
extern uint32_t sm8750_rpmh_drv2_owner;
kern_return_t sm8750_rpmh_write(uint32_t state, uint32_t addr, uint32_t data);
kern_return_t sm8750_rpmh_write_batch(uint32_t state, const struct sm8750_rpmh_cmd *cmds, uint32_t count);
void sm8750_rpmh_adsp_handover(void);
#endif

/* sm8750.dtsi apps_rsc@16500000 reg "drv-2", aop_cmd_db_mem@81c60000 */
#define SM8750_RPMH_DRV2_PA          0x16520000ULL
#define SM8750_RPMH_DRV2_SIZE        0x10000u
#define SM8750_RPMH_TCS_OFFSET       0xD00u /* sm8750.dtsi: qcom,tcs-offset = <0xd00> */
#define SM8750_CMD_DB_PA             0x81C60000ULL
#define SM8750_CMD_DB_SIZE           0x20000u

/* sm8750.dtsi: qcom,tcs-config = <ACTIVE_TCS 3>, <SLEEP_TCS 2>, <WAKE_TCS 2>, <CONTROL_TCS 0> */
#define SM8750_RPMH_ACTIVE_TCS_BASE  0u
#define SM8750_RPMH_ACTIVE_TCS_CNT   3u
#define SM8750_RPMH_SLEEP_TCS_BASE   3u
/* sm8750.dtsi: qcom,tcs-config SLEEP_TCS count = 2 */
#define SM8750_RPMH_SLEEP_TCS_CNT    2u
#define SM8750_RPMH_WAKE_TCS_BASE    5u
#define SM8750_RPMH_WAKE_TCS_CNT     2u
#define SM8750_RPMH_TOTAL_TCS        7u
#define SM8750_RPMH_MAX_NCPT         16u
#define SM8750_RPMH_SLEEP_SLOTS_MAX  (SM8750_RPMH_SLEEP_TCS_CNT * SM8750_RPMH_MAX_NCPT)

/* Linux drivers/soc/qcom/rpmh-rsc.c rpmh_rsc_reg_offset_ver_3_0 */
#define SM8750_RSC_DRV_PRNT_CHLD_CFG 0x0Cu /* relative to drv2 base */
#define SM8750_RSC_TCS_STRIDE        672u  /* RSC_DRV_TCS_OFFSET */
#define SM8750_RSC_CMD_STRIDE        24u   /* RSC_DRV_CMD_OFFSET */
#define SM8750_RSC_IRQ_ENABLE        0x00u /* relative to drv2 + tcs_offset */
#define SM8750_RSC_IRQ_STATUS        0x04u
#define SM8750_RSC_IRQ_CLEAR         0x08u
#define SM8750_RSC_TCS_CONTROL       0x24u
#define SM8750_RSC_TCS_STATUS        0x28u
#define SM8750_RSC_TCS_CMD_ENABLE    0x2Cu
#define SM8750_RSC_TCS_CMD_MSGID     0x34u
#define SM8750_RSC_TCS_CMD_ADDR      0x38u
#define SM8750_RSC_TCS_CMD_DATA      0x3Cu
#define SM8750_RSC_TCS_CMD_STATUS    0x40u

#define SM8750_RSC_TCS_AMC_ENABLE    (1u << 16)
#define SM8750_RSC_TCS_AMC_TRIGGER   (1u << 24)
#define SM8750_RSC_CMD_MSGID_LEN     8u
#define SM8750_RSC_CMD_MSGID_RESP    (1u << 8)
#define SM8750_RSC_CMD_MSGID_WRITE   (1u << 16)
#define SM8750_RSC_CMD_STATUS_COMPL  (1u << 16)
#define SM8750_RSC_NCPT_MASK         0x1Fu
#define SM8750_RSC_NCPT_SHIFT        27u /* Linux drivers/soc/qcom/rpmh-rsc.c: DRV_NCPT_SHIFT */

/* Linux drivers/soc/qcom/rpmh.c RPMH_TIMEOUT_MS */
#define SM8750_RPMH_TIMEOUT_MS       100u

/* Linux include/soc/qcom/tcs.h BCM_TCS_CMD */
#define SM8750_BCM_TCS_CMD(commit, valid, vx, vy) \
	((((uint32_t)(!!(commit))) << 30) |      \
	 (((uint32_t)(!!(valid)))  << 29) |      \
	 (((uint32_t)(vx) & 0x3FFFu) << 14) |    \
	 ((uint32_t)(vy) & 0x3FFFu))
#define SM8750_BCM_COMMIT_BIT        (1u << 30)

/* Linux drivers/soc/qcom/cmd-db.c */
#define SM8750_CMD_DB_MAX_SLV        8u
#define SM8750_CMD_DB_SLV_ARC        3u
#define SM8750_CMD_DB_SLV_VRM        4u
#define SM8750_CMD_DB_SLV_BCM        5u

struct sm8750_cmddb_entry {
	uint8_t  id[8];
	uint32_t priority[2];
	uint32_t addr;
	uint16_t len;
	uint16_t offset;
};

struct sm8750_cmddb_rsc_hdr {
	uint16_t slv_id;
	uint16_t header_offset;
	uint16_t data_offset;
	uint16_t cnt;
	uint16_t version;
	uint16_t reserved[3];
};

struct sm8750_cmddb_header {
	uint32_t version;
	uint8_t  magic[4];
	struct sm8750_cmddb_rsc_hdr header[SM8750_CMD_DB_MAX_SLV];
	uint32_t checksum;
	uint32_t reserved;
};

#define SM8750_RPMH_MAX_CACHE        128u
#define SM8750_RPMH_MAX_BCMS         96u

struct sm8750_rpmh_bcm_meta {
	uint32_t addr;
	uint8_t  vcd;
	bool     keepalive;
};

struct sm8750_rpmh_cache_entry {
	uint32_t addr;
	uint32_t wake_val;
	uint32_t sleep_val;
	uint8_t  slv_id;
	uint8_t  vcd;
	bool     keepalive;
	bool     is_adsp_proxy;
	bool     arc_withdraw; /* true for SM8750 SLV_ARC entries */
};

struct sm8750_rpmh_cache {
	struct sm8750_rpmh_bcm_meta    bcms[SM8750_RPMH_MAX_BCMS];
	uint32_t                      bcm_count;
	struct sm8750_rpmh_cache_entry entries[SM8750_RPMH_MAX_CACHE];
	uint32_t                      count;
	bool                          dirty;
	bool                          adsp_handover_done;
};

struct sm8750_rpmh_tcs_batch {
	struct sm8750_rpmh_cmd cmds[SM8750_RPMH_MAX_NCPT];
	bool                  resp_req[SM8750_RPMH_MAX_NCPT];
	uint32_t              count;
};

struct sm8750_rpmh_flush_plan {
	struct sm8750_rpmh_tcs_batch sleep[SM8750_RPMH_SLEEP_TCS_CNT];
	struct sm8750_rpmh_tcs_batch wake[SM8750_RPMH_WAKE_TCS_CNT];
	uint32_t                    total_sleep_cmds;
	uint32_t                    total_wake_cmds;
};

static inline bool
sm8750_rpmh_name_eq8(const uint8_t a[8], const char *s)
{
	for (uint32_t i = 0; i < 8u; i++) {
		char c = s[i];
		if ((char)a[i] != c) {
			return false;
		}
		if (c == '\0') {
			for (uint32_t j = i + 1u; j < 8u; j++) {
				if (a[j] != 0u) {
					return false;
				}
			}
			return true;
		}
	}
	return s[8] == '\0';
}

static inline bool
sm8750_rpmh_is_keepalive_bcm_name(const uint8_t id[8])
{
	/* Linux drivers/interconnect/qcom/sm8750.c (.keepalive = true, SN2 excluded). */
	static const char *const keepalives[] = {
		"CN0", "MC0", "QUP0", "QUP1", "QUP2", "SH0", "SN0",
	};
	for (uint32_t i = 0; i < (uint32_t)(sizeof(keepalives) / sizeof(keepalives[0])); i++) {
		if (sm8750_rpmh_name_eq8(id, keepalives[i])) {
			return true;
		}
	}
	return false;
}

static inline bool
sm8750_rpmh_is_sm8750_arc_name(const uint8_t id[8], bool *is_adsp_proxy)
{
	/*
	 * Linux drivers/pmdomain/qcom/rpmhpd.c (sm8750_rpmhpds) +
	 * drivers/clk/qcom/clk-rpmh.c (bi_tcxo xo.lvl). mxa.lvl is absent on SM8750.
	 * lcx.lvl / lmx.lvl carry ADSP proxy votes withdrawn only after SMP2P kHandover.
	 */
	static const char *const arcs[] = {
		"cx.lvl", "ebi.lvl", "gfx.lvl", "gmxc.lvl", "lcx.lvl",
		"lmx.lvl", "mx.lvl", "mmcx.lvl", "mss.lvl", "mxc.lvl",
		"nsp.lvl", "nsp2.lvl", "xo.lvl",
	};
	for (uint32_t i = 0; i < (uint32_t)(sizeof(arcs) / sizeof(arcs[0])); i++) {
		if (sm8750_rpmh_name_eq8(id, arcs[i])) {
			if (is_adsp_proxy != NULL) {
				*is_adsp_proxy = sm8750_rpmh_name_eq8(id, "lcx.lvl") ||
				    sm8750_rpmh_name_eq8(id, "lmx.lvl");
			}
			return true;
		}
	}
	return false;
}

static inline const struct sm8750_rpmh_bcm_meta *
sm8750_rpmh_find_bcm_meta(const struct sm8750_rpmh_cache *c, uint32_t addr)
{
	for (uint32_t i = 0; i < c->bcm_count; i++) {
		if (c->bcms[i].addr == addr) {
			return &c->bcms[i];
		}
	}
	return NULL;
}

static inline struct sm8750_rpmh_cache_entry *
sm8750_rpmh_cache_get_or_add(struct sm8750_rpmh_cache *c, uint32_t addr, uint8_t slv_id)
{
	for (uint32_t i = 0; i < c->count; i++) {
		if (c->entries[i].addr == addr) {
			return &c->entries[i];
		}
	}
	if (c->count >= SM8750_RPMH_MAX_CACHE) {
		return NULL;
	}
	struct sm8750_rpmh_cache_entry *e = &c->entries[c->count++];
	e->addr = addr;
	e->wake_val = UINT32_MAX;
	e->sleep_val = UINT32_MAX;
	const struct sm8750_rpmh_bcm_meta *meta = sm8750_rpmh_find_bcm_meta(c, addr);
	if (meta != NULL) {
		e->slv_id = SM8750_CMD_DB_SLV_BCM;
		e->vcd = meta->vcd;
		e->keepalive = meta->keepalive;
	} else {
		e->slv_id = slv_id != 0u ? slv_id : (uint8_t)((addr >> 16) & 0x7u);
		e->vcd = 0u;
		e->keepalive = false;
	}
	e->is_adsp_proxy = false;
	e->arc_withdraw = false;
	return e;
}

static inline bool
sm8750_cmddb_word_in_bounds(size_t off, size_t blob_bytes)
{
	const size_t aligned = off & ~(size_t)3u;
	return aligned <= blob_bytes && blob_bytes - aligned >= 4u;
}

static inline uint8_t
sm8750_cmddb_rd8(const void *blob, size_t off)
{
	const volatile uint32_t *w =
	    (const volatile uint32_t *)((const uint8_t *)blob + (off & ~(size_t)3u));
	return (uint8_t)((*w >> ((off & 3u) * 8u)) & 0xFFu);
}

static inline uint16_t
sm8750_cmddb_rd16(const void *blob, size_t off)
{
	return (uint16_t)sm8750_cmddb_rd8(blob, off) |
	       (uint16_t)((uint16_t)sm8750_cmddb_rd8(blob, off + 1u) << 8);
}

static inline uint32_t
sm8750_cmddb_rd32(const void *blob, size_t off)
{
	if ((off & 3u) == 0u) {
		return *(const volatile uint32_t *)((const uint8_t *)blob + off);
	}
	return (uint32_t)sm8750_cmddb_rd16(blob, off) |
	       ((uint32_t)sm8750_cmddb_rd16(blob, off + 2u) << 16);
}

/*
 * Parse cmd-db once at boot (Linux drivers/soc/qcom/cmd-db.c + drivers/interconnect/qcom/icc-rpmh.h):
 * register all SLV_BCM VCDs/keepalive flags, seed keepalive BCMs (WAKE=1, SLEEP=0), and register
 * SM8750 SLV_ARC entries for sleep withdrawal (SLEEP=0, ADSP proxy gated on kHandover).
 * Read only via 32-bit aligned volatile loads so Device/WC MMIO never sees unaligned or 16-byte accesses.
 */
static inline bool
sm8750_rpmh_seed_from_cmddb(struct sm8750_rpmh_cache *c, const void *blob, size_t blob_bytes)
{
	if (blob == NULL || (((uintptr_t)blob) & 3u) != 0u ||
	    blob_bytes < sizeof(struct sm8750_cmddb_header)) {
		return false;
	}
	static const uint8_t magic[4] = { 0xdbu, 0x30u, 0x03u, 0x0cu };
	for (uint32_t i = 0; i < 4u; i++) {
		if (sm8750_cmddb_rd8(blob, 4u + i) != magic[i]) {
			return false;
		}
	}
	const size_t base_off = sizeof(struct sm8750_cmddb_header);
	const size_t avail = blob_bytes - base_off;

	for (uint32_t s = 0; s < SM8750_CMD_DB_MAX_SLV; s++) {
		const size_t r_off = 8u + (size_t)s * sizeof(struct sm8750_cmddb_rsc_hdr);
		const uint16_t slv_id = sm8750_cmddb_rd16(blob, r_off + 0u);
		const uint16_t hdr_off = sm8750_cmddb_rd16(blob, r_off + 2u);
		const uint16_t data_off = sm8750_cmddb_rd16(blob, r_off + 4u);
		const uint16_t cnt = sm8750_cmddb_rd16(blob, r_off + 6u);
		if (cnt == 0u) {
			continue;
		}
		if ((size_t)hdr_off > avail ||
		    (size_t)cnt * sizeof(struct sm8750_cmddb_entry) > avail - (size_t)hdr_off) {
			continue;
		}
		const size_t ents_off = base_off + (size_t)hdr_off;
		for (uint16_t k = 0; k < cnt; k++) {
			const size_t e_off = ents_off + (size_t)k * sizeof(struct sm8750_cmddb_entry);
			if (!sm8750_cmddb_word_in_bounds(e_off + sizeof(struct sm8750_cmddb_entry) - 1u, blob_bytes)) {
				break;
			}
			const uint32_t ent_addr = sm8750_cmddb_rd32(blob, e_off + 16u);
			if (ent_addr == 0u) {
				continue;
			}
			uint8_t ent_id[8];
			for (uint32_t i = 0; i < 8u; i++) {
				ent_id[i] = sm8750_cmddb_rd8(blob, e_off + i);
			}
			const uint16_t ent_len = sm8750_cmddb_rd16(blob, e_off + 20u);
			const uint16_t ent_offset = sm8750_cmddb_rd16(blob, e_off + 22u);
			if (slv_id == SM8750_CMD_DB_SLV_BCM) {
				uint8_t vcd = 0u;
				/* struct bcm_db { __le32 unit; __le16 width; u8 vcd; u8 reserved; } */
				if (ent_len >= 7u && (size_t)data_off <= avail &&
				    (size_t)ent_offset + 7u <= avail - (size_t)data_off) {
					const size_t vcd_off = base_off + (size_t)data_off + (size_t)ent_offset + 6u;
					if (sm8750_cmddb_word_in_bounds(vcd_off, blob_bytes)) {
						vcd = sm8750_cmddb_rd8(blob, vcd_off);
					}
				}
				const bool keep = sm8750_rpmh_is_keepalive_bcm_name(ent_id);
				if (c->bcm_count < SM8750_RPMH_MAX_BCMS && sm8750_rpmh_find_bcm_meta(c, ent_addr) == NULL) {
					struct sm8750_rpmh_bcm_meta *m = &c->bcms[c->bcm_count++];
					m->addr = ent_addr;
					m->vcd = vcd;
					m->keepalive = keep;
				}
				if (keep) {
					struct sm8750_rpmh_cache_entry *e =
					    sm8750_rpmh_cache_get_or_add(c, ent_addr, SM8750_CMD_DB_SLV_BCM);
					if (e != NULL) {
						e->wake_val = SM8750_BCM_TCS_CMD(0u, 1u, 1u, 1u);
						e->sleep_val = SM8750_BCM_TCS_CMD(0u, 0u, 0u, 0u);
						c->dirty = true;
					}
				}
			} else if (slv_id == SM8750_CMD_DB_SLV_ARC) {
				bool adsp_proxy = false;
				if (sm8750_rpmh_is_sm8750_arc_name(ent_id, &adsp_proxy)) {
					struct sm8750_rpmh_cache_entry *e =
					    sm8750_rpmh_cache_get_or_add(c, ent_addr, SM8750_CMD_DB_SLV_ARC);
					if (e != NULL) {
						e->is_adsp_proxy = adsp_proxy;
						e->arc_withdraw = true;
						e->sleep_val = 0u;
						c->dirty = true;
					}
				}
			}
		}
	}
	return true;
}

/* Record an existing TCS slot vote discovered at UEFI boot handoff. */
static inline void
sm8750_rpmh_seed_tcs_slot(struct sm8750_rpmh_cache *c, uint32_t state, uint32_t addr, uint32_t data)
{
	if (addr == 0u) {
		return;
	}
	struct sm8750_rpmh_cache_entry *e = sm8750_rpmh_cache_get_or_add(c, addr, 0u);
	if (e == NULL) {
		return;
	}
	if (e->keepalive) {
		return; /* Keepalives stay WAKE=1, SLEEP=0 per sm8750.c / bcm-voter.c */
	}
	if (e->slv_id == SM8750_CMD_DB_SLV_BCM && !e->keepalive && state != SM8750_RPMH_STATE_SLEEP) {
		e->wake_val = data & ~SM8750_BCM_COMMIT_BIT;
		if (e->sleep_val == UINT32_MAX) {
			e->sleep_val = SM8750_BCM_TCS_CMD(0u, 0u, 0u, 0u);
		}
		c->dirty = true;
		return;
	}
	if (state == SM8750_RPMH_STATE_SLEEP) {
		e->sleep_val = data;
	} else {
		e->wake_val = data;
	}
	c->dirty = true;
}

/* Linux drivers/soc/qcom/rpmh.c cache_rpm_request */
static inline bool
sm8750_rpmh_cache_update(struct sm8750_rpmh_cache *c, uint32_t state, uint32_t addr, uint32_t data)
{
	struct sm8750_rpmh_cache_entry *e = sm8750_rpmh_cache_get_or_add(c, addr, 0u);
	if (e == NULL) {
		return false;
	}
	const uint32_t old_s = e->sleep_val;
	const uint32_t old_w = e->wake_val;
	uint32_t stored = data;
	if (e->slv_id == SM8750_CMD_DB_SLV_BCM) {
		stored &= ~SM8750_BCM_COMMIT_BIT; /* COMMIT bit recalculated per VCD on flush */
	}
	if (state == SM8750_RPMH_STATE_SLEEP) {
		e->sleep_val = stored;
	} else {
		e->wake_val = stored;
	}
	if (e->sleep_val != old_s || e->wake_val != old_w) {
		if (e->sleep_val != UINT32_MAX && (e->wake_val != UINT32_MAX || e->arc_withdraw)) {
			c->dirty = true;
		}
	}
	return true;
}

static inline void
sm8750_rpmh_mark_adsp_handover(struct sm8750_rpmh_cache *c)
{
	if (!c->adsp_handover_done) {
		c->adsp_handover_done = true;
		c->dirty = true;
	}
}

static inline bool
sm8750_rpmh_entry_emit_sleep(const struct sm8750_rpmh_cache *c, const struct sm8750_rpmh_cache_entry *e,
    bool *emit_wake)
{
	if (e->is_adsp_proxy && !c->adsp_handover_done) {
		return false;
	}
	if (e->sleep_val == UINT32_MAX) {
		return false;
	}
	if (e->wake_val != UINT32_MAX) {
		if (e->sleep_val == e->wake_val) {
			return false;
		}
		*emit_wake = true;
		return true;
	}
	if (e->arc_withdraw) {
		*emit_wake = false;
		return true;
	}
	return false;
}

static inline kern_return_t
sm8750_rpmh_append_non_bcm(struct sm8750_rpmh_tcs_batch batches[2], uint32_t ncpt,
    uint32_t addr, uint32_t data, bool resp_req, uint32_t *total)
{
	for (uint32_t b = 0; b < 2u; b++) {
		if (batches[b].count < ncpt) {
			uint32_t idx = batches[b].count++;
			batches[b].cmds[idx].addr = addr;
			batches[b].cmds[idx].data = data;
			batches[b].cmds[idx].wait = resp_req ? 1u : 0u;
			batches[b].resp_req[idx] = resp_req;
			(*total)++;
			return KERN_SUCCESS;
		}
	}
	return KERN_RESOURCE_SHORTAGE;
}

/*
 * Pack BCM commands sorted by VCD ascending without splitting any VCD across TCS boundaries
 * (Linux drivers/interconnect/qcom/bcm-voter.c cmp_vcd + tcs_list_gen).
 */
static inline kern_return_t
sm8750_rpmh_pack_bcms(const struct sm8750_rpmh_cache *c, bool is_wake, uint32_t ncpt,
    struct sm8750_rpmh_tcs_batch batches[2], uint32_t *total)
{
	uint32_t idxs[SM8750_RPMH_MAX_CACHE];
	uint32_t n_bcm = 0u;

	for (uint32_t i = 0; i < c->count; i++) {
		const struct sm8750_rpmh_cache_entry *e = &c->entries[i];
		bool emit_wake = false;
		if (e->slv_id != SM8750_CMD_DB_SLV_BCM) {
			continue;
		}
		if (!sm8750_rpmh_entry_emit_sleep(c, e, &emit_wake)) {
			continue;
		}
		if (is_wake && !emit_wake) {
			continue;
		}
		idxs[n_bcm++] = i;
	}
	if (n_bcm == 0u) {
		return KERN_SUCCESS;
	}
	/* Insertion sort by (vcd, addr) ascending. */
	for (uint32_t i = 1u; i < n_bcm; i++) {
		uint32_t key = idxs[i];
		uint32_t j = i;
		while (j > 0u) {
			const struct sm8750_rpmh_cache_entry *prev = &c->entries[idxs[j - 1u]];
			const struct sm8750_rpmh_cache_entry *cur = &c->entries[key];
			if (prev->vcd < cur->vcd || (prev->vcd == cur->vcd && prev->addr <= cur->addr)) {
				break;
			}
			idxs[j] = idxs[j - 1u];
			j--;
		}
		idxs[j] = key;
	}

	uint32_t b = 0u;
	uint32_t cur_vcd_start = 0u;
	for (uint32_t i = 0; i < n_bcm; i++) {
		const struct sm8750_rpmh_cache_entry *e = &c->entries[idxs[i]];
		const bool is_last_of_vcd = (i + 1u == n_bcm) ||
		    (c->entries[idxs[i + 1u]].vcd != e->vcd);
		const uint32_t raw = is_wake ? e->wake_val : e->sleep_val;
		const uint32_t val = is_last_of_vcd ? (raw | SM8750_BCM_COMMIT_BIT) : (raw & ~SM8750_BCM_COMMIT_BIT);

		if (batches[b].count >= ncpt) {
			/* Move the partial VCD out of batch b so no VCD spans two TCSes. */
			const uint32_t move = batches[b].count - cur_vcd_start;
			if (b + 1u >= 2u || move >= ncpt) {
				return KERN_RESOURCE_SHORTAGE;
			}
			for (uint32_t k = 0; k < move; k++) {
				batches[b + 1u].cmds[k] = batches[b].cmds[cur_vcd_start + k];
				batches[b + 1u].resp_req[k] = batches[b].resp_req[cur_vcd_start + k];
			}
			batches[b].count = cur_vcd_start;
			batches[b + 1u].count = move;
			b++;
			cur_vcd_start = 0u;
		}
		const uint32_t slot = batches[b].count++;
		batches[b].cmds[slot].addr = e->addr;
		batches[b].cmds[slot].data = val;
		/* Linux rpmh.c send_single: WAKE sets RESP_REQ, SLEEP omits RESP_REQ. */
		batches[b].cmds[slot].wait = is_wake ? 1u : 0u;
		batches[b].resp_req[slot] = is_wake;
		(*total)++;
		if (is_last_of_vcd) {
			cur_vcd_start = batches[b].count;
		}
	}
	return KERN_SUCCESS;
}

static inline kern_return_t
sm8750_rpmh_plan_flush(const struct sm8750_rpmh_cache *c, uint32_t ncpt, struct sm8750_rpmh_flush_plan *plan)
{
	if (ncpt == 0u || ncpt > SM8750_RPMH_MAX_NCPT) {
		ncpt = SM8750_RPMH_MAX_NCPT;
	}
	for (uint32_t b = 0; b < 2u; b++) {
		plan->sleep[b].count = 0u;
		plan->wake[b].count = 0u;
	}
	plan->total_sleep_cmds = 0u;
	plan->total_wake_cmds = 0u;

	kern_return_t kr = sm8750_rpmh_pack_bcms(c, false, ncpt, plan->sleep, &plan->total_sleep_cmds);
	if (kr != KERN_SUCCESS) {
		return kr;
	}
	kr = sm8750_rpmh_pack_bcms(c, true, ncpt, plan->wake, &plan->total_wake_cmds);
	if (kr != KERN_SUCCESS) {
		return kr;
	}

	for (uint32_t i = 0; i < c->count; i++) {
		const struct sm8750_rpmh_cache_entry *e = &c->entries[i];
		bool emit_wake = false;
		if (e->slv_id == SM8750_CMD_DB_SLV_BCM) {
			continue;
		}
		if (!sm8750_rpmh_entry_emit_sleep(c, e, &emit_wake)) {
			continue;
		}
		kr = sm8750_rpmh_append_non_bcm(plan->sleep, ncpt, e->addr, e->sleep_val, false, &plan->total_sleep_cmds);
		if (kr != KERN_SUCCESS) {
			return kr;
		}
		if (emit_wake) {
			kr = sm8750_rpmh_append_non_bcm(plan->wake, ncpt, e->addr, e->wake_val, true, &plan->total_wake_cmds);
			if (kr != KERN_SUCCESS) {
				return kr;
			}
		}
	}
	return KERN_SUCCESS;
}

#endif /* _ARM64_SM8750_RPMH_H_ */
