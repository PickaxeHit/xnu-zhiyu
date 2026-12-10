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

struct sm8750_rpmh_io {
	uint32_t (*rd32)(void *ctx, uint32_t off);
	void     (*wr32)(void *ctx, uint32_t off, uint32_t val);
	void     (*delay_us)(void *ctx, uint32_t us);
	void      *ctx;
};

struct sm8750_rpmh_tx_diag {
	uint32_t tcs;
	uint32_t rb_addr;
	uint32_t rb_data;
	uint32_t cmd0_status;
	uint32_t irq_status;
	uint32_t waited_us;
};

#ifdef KERNEL
extern uint32_t sm8750_rpmh_drv2_owner;
kern_return_t sm8750_rpmh_write(uint32_t state, uint32_t addr, uint32_t data);
kern_return_t sm8750_rpmh_write_batch(uint32_t state, const struct sm8750_rpmh_cmd *cmds, uint32_t count);
void sm8750_rpmh_adsp_handover(void);
uint32_t sm8750_soccp_dstate(void);
kern_return_t sm8750_rpmh_proxy_arc(uint32_t addr, uint32_t level);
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

/*
 * XNU osfmk/console/serial_protos.h:113 sets SERIAL_CONS_BUF_SIZE = 256 and
 * osfmk/console/serial_general.c:163 truncates printf() at SERIAL_CONS_BUF_SIZE - 1 (255),
 * dropping even the trailing '\n' at byte 255. Reserve 1 byte for '\n' and 1 for NUL.
 */
#ifdef SERIAL_CONS_BUF_SIZE
#define SM8750_SERIAL_CONS_BUF_SIZE ((size_t)SERIAL_CONS_BUF_SIZE)
#else
#define SM8750_SERIAL_CONS_BUF_SIZE 256u
#endif
#define SM8750_PRINTF_LINE_MAX      (SM8750_SERIAL_CONS_BUF_SIZE - 2u)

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
#define SM8750_RPMH_MAX_NAMES        256u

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
	bool     bcm_withdraw; /* an HLOS BCM of Linux sm8750.c: 0 asleep, awake value possibly unknown */
	bool     boot_word;    /* the awake value is the boot chain's word left in an ACTIVE TCS */
	uint32_t soccp_vote;   /* the SoCCP's path vote on this BCM (a BCM command without commit), 0 off its path */
};

struct sm8750_rpmh_name {
	uint32_t addr;
	uint8_t  slv_id;
	char     name[9];
};

struct sm8750_rpmh_cache {
	struct sm8750_rpmh_bcm_meta    bcms[SM8750_RPMH_MAX_BCMS];
	uint32_t                      bcm_count;
	struct sm8750_rpmh_cache_entry entries[SM8750_RPMH_MAX_CACHE];
	uint32_t                      count;
	uint32_t                      mmcx_addr;
	struct sm8750_rpmh_name       names[SM8750_RPMH_MAX_NAMES];
	uint32_t                      name_count;
	bool                          dirty;
	bool                          adsp_handover_done;
	/* The SoCCP has read D3 at a suspend's entry (sm8750_rpmh_soccp_gate); it stays set. Until then, the sleep set holds the
	 * SoCCP's path vote and leaves the boot chain's bus votes standing (sm8750_rpmh_entry_sleep_val). */
	bool                          soccp_parked;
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

/*
 * The BCMs the HLOS DRV votes on SM8750 (Linux drivers/interconnect/qcom/sm8750.c, every qcom_icc_bcm).
 * Linux's icc_sync_state leaves each at what its consumers ask, 0 without one, and its SLEEP bucket at 0
 * unless a path is tagged ALWAYS; so none of them keeps a vote the boot chain left once the CPUs are down.
 */
static inline bool
sm8750_rpmh_is_hlos_bcm_name(const uint8_t id[8])
{
	static const char *const bcms[] = {
		"ACV", "CE0", "CN0", "CN1", "CO0", "LP0", "MC0", "MM0", "MM1", "QUP0",
		"QUP1", "QUP2", "SH0", "SH1", "SN0", "SN2", "SN3", "SN4", "UBW0",
	};
	for (uint32_t i = 0; i < (uint32_t)(sizeof(bcms) / sizeof(bcms[0])); i++) {
		if (sm8750_rpmh_name_eq8(id, bcms[i])) {
			return true;
		}
	}
	return false;
}

/*
 * The SoCCP (Linux erhai remoteproc qcom_q6v5_pas.c, the SM8750 SoCCP; sm8750.dtsi remoteproc_soccp). The bootloader
 * leaves an early SoCCP image running in D0 with no bus vote of its own; it reaches DDR through aggre2 and the system NoC.
 * Until the image Sm8750Power loads (soccp.mbn, PAS 51) has parked itself in D3, the HLOS votes that path for it in every
 * set (interconnects = <&aggre2_noc MASTER_SOCCP_AGGR_NOC QCOM_ICC_TAG_ALWAYS &mc_virt SLAVE_EBI1 QCOM_ICC_TAG_ALWAYS>,
 * 1200 kB/s average and peak). The D-state register is qcom,soccp-dstate = <&tcsr 0x1a000>, TCSR at 0x1fc0000:
 * 2 D0, 4 D1, 8 D3.
 */
#define SM8750_SOCCP_DSTATE_PA     0x01FDA000ULL
#define SM8750_SOCCP_DSTATE_D3     (1u << 3)
#define SM8750_SOCCP_PATH_KBPS     1200u

/*
 * The BCMs on that path in Linux sm8750.c, with the bus width and channels of the path's node in each: qxm_soccp ->
 * qns_a2noc_snoc -> qnm_aggre2_noc (SN3) -> qns_gemnoc_sf (SN0) -> qnm_snoc_sf (SH1) -> qns_llcc (SH0) -> llcc_mc ->
 * ebi (MC0, ACV). SH1 and ACV are enable masks (bus width 0 here).
 */
struct sm8750_soccp_path_bcm {
	const char *name;
	uint16_t    buswidth;
	uint16_t    channels;
};
static const struct sm8750_soccp_path_bcm sm8750_soccp_path[] = {
	{ "SN3", 16u, 1u }, { "SN0", 16u, 1u }, { "SH1", 0u, 0u }, { "SH0", 16u, 4u }, { "MC0", 4u, 4u }, { "ACV", 0u, 0u },
};

/* Linux icc-common.h qcom_bw_div: a vote that is not 0 never rounds to 0. */
static inline uint64_t
sm8750_bcm_div(uint64_t num, uint64_t base)
{
	if (base == 0u) {
		return 0u;
	}
	return num != 0u && num < base ? 1u : num / base;
}

/*
 * The SoCCP's vote on one BCM of its path (Linux bcm-voter.c bcm_aggregate and bcm_aggregate_mask, vote_scale 1000)
 * from the BCM's cmd-db aux data (unit, width); 0 when the BCM is not on the path. An enable mask BCM gets its enable
 * bit (sm8750.c enable_mask BIT(0)); a BCM without aux data the smallest vote.
 */
static inline uint32_t
sm8750_soccp_path_vote(const uint8_t id[8], uint32_t unit, uint16_t width)
{
	for (uint32_t i = 0; i < (uint32_t)(sizeof(sm8750_soccp_path) / sizeof(sm8750_soccp_path[0])); i++) {
		const struct sm8750_soccp_path_bcm *b = &sm8750_soccp_path[i];
		if (!sm8750_rpmh_name_eq8(id, b->name)) {
			continue;
		}
		if (b->buswidth == 0u) {
			return SM8750_BCM_TCS_CMD(0u, 1u, 0u, 1u);
		}
		if (unit == 0u || width == 0u) {
			return SM8750_BCM_TCS_CMD(0u, 1u, 1u, 1u);
		}
		const uint64_t kbps = SM8750_SOCCP_PATH_KBPS;
		uint64_t x = sm8750_bcm_div(sm8750_bcm_div(kbps * width, (uint64_t)b->buswidth * b->channels) * 1000u, unit);
		uint64_t y = sm8750_bcm_div(sm8750_bcm_div(kbps * width, b->buswidth) * 1000u, unit);
		x = x > 0x3FFFu ? 0x3FFFu : x;
		y = y > 0x3FFFu ? 0x3FFFu : y;
		return SM8750_BCM_TCS_CMD(0u, 1u, (uint32_t)x, (uint32_t)y);
	}
	return 0u;
}

static inline bool
sm8750_soccp_parked(uint32_t dstate)
{
	return dstate != UINT32_MAX && (dstate & SM8750_SOCCP_DSTATE_D3) != 0u;
}

static inline const char *
sm8750_soccp_dstate_name(uint32_t dstate)
{
	if (dstate == UINT32_MAX) {
		return "not read";
	}
	if (dstate & SM8750_SOCCP_DSTATE_D3) {
		return "D3";
	}
	if (dstate & (1u << 2)) {
		return "D1";
	}
	if (dstate & (1u << 1)) {
		return "D0";
	}
	return "unknown";
}

/*
 * The SLEEP set takes an ARC nobody here votes to 0 and has no WAKE word for it, so from the first sleep on its vote
 * is 0: Linux's end state for an unused domain, which rpmhpd_sync_state votes to 0 (ebi.lvl and nsp2.lvl have no
 * consumer in sm8750.dtsi; mss.lvl and nsp.lvl are the modem's and the CDSP's, not started here). gfx.lvl and gmxc.lvl
 * are the GPU's (the GX GDSC's power domains, sm8750.dtsi gxclkctl), voted by its driver. xo.lvl is the CXO clock's:
 * Linux's clk-rpmh holds bi_tcxo on (3, clk-rpmh.c DEFINE_CLK_RPMH_ARC(bi_tcxo, "xo.lvl", 0x3, ...)) for its clock
 * consumers while the CPUs run and lets it go before a suspend. Nothing here votes the clock, so the cache holds that
 * vote: 3 at every wake, 0 asleep.
 */
#define SM8750_RPMH_XO_ON            3u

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

static inline void
sm8750_rpmh_record_name(struct sm8750_rpmh_cache *c, uint32_t addr, uint8_t slv_id, const uint8_t id[8])
{
	for (uint32_t i = 0; i < c->name_count; i++) {
		if (c->names[i].addr == addr) {
			return;
		}
	}
	if (c->name_count >= SM8750_RPMH_MAX_NAMES) {
		return;
	}
	struct sm8750_rpmh_name *n = &c->names[c->name_count++];
	n->addr = addr;
	n->slv_id = slv_id;
	uint32_t j = 0;
	for (; j < 8u && id[j] != 0u; j++) {
		n->name[j] = (char)id[j];
	}
	n->name[j] = '\0';
}

static inline size_t
sm8750_rpmh_cstr_len(const char *s)
{
	size_t n = 0u;
	if (s == NULL) {
		return 0u;
	}
	while (s[n] != '\0') {
		n++;
	}
	return n;
}

static inline size_t
sm8750_rpmh_append_str(char *out, size_t cap, size_t pos, const char *s)
{
	if (cap == 0u || s == NULL) {
		return pos < cap ? pos : 0u;
	}
	while (*s != '\0' && pos + 1u < cap) {
		out[pos++] = *s++;
	}
	out[pos] = '\0';
	return pos;
}

static inline size_t
sm8750_rpmh_append_u32(char *out, size_t cap, size_t pos, uint32_t val)
{
	char tmp[10];
	size_t n = 0u;
	if (val == 0u) {
		return sm8750_rpmh_append_str(out, cap, pos, "0");
	}
	while (val != 0u && n < sizeof(tmp)) {
		tmp[n++] = (char)('0' + (val % 10u));
		val /= 10u;
	}
	while (n > 0u && pos + 1u < cap) {
		out[pos++] = tmp[--n];
	}
	if (cap > 0u) {
		out[pos] = '\0';
	}
	return pos;
}

static inline size_t
sm8750_rpmh_append_u64(char *out, size_t cap, size_t pos, uint64_t val)
{
	char tmp[20];
	size_t n = 0u;
	if (val == 0ULL) {
		return sm8750_rpmh_append_str(out, cap, pos, "0");
	}
	while (val != 0ULL && n < sizeof(tmp)) {
		tmp[n++] = (char)('0' + (val % 10ULL));
		val /= 10ULL;
	}
	while (n > 0u && pos + 1u < cap) {
		out[pos++] = tmp[--n];
	}
	if (cap > 0u) {
		out[pos] = '\0';
	}
	return pos;
}

static inline size_t
sm8750_rpmh_append_hex(char *out, size_t cap, size_t pos, uint32_t val)
{
	static const char hex[] = "0123456789abcdef";
	char tmp[11];
	size_t n = 0u;
	if (val == 0u) {
		return sm8750_rpmh_append_str(out, cap, pos, "0x0");
	}
	while (val != 0u && n < 8u) {
		tmp[n++] = hex[val & 0xfu];
		val >>= 4;
	}
	pos = sm8750_rpmh_append_str(out, cap, pos, "0x");
	while (n > 0u && pos + 1u < cap) {
		out[pos++] = tmp[--n];
	}
	if (cap > 0u) {
		out[pos] = '\0';
	}
	return pos;
}

static inline void
sm8750_rpmh_decode_addr(const struct sm8750_rpmh_cache *c, uint32_t addr, char *out, size_t out_len)
{
	if (out == NULL || out_len == 0u) {
		return;
	}
	out[0] = '\0';
	for (uint32_t i = 0; i < c->name_count; i++) {
		if (c->names[i].addr == addr) {
			(void)sm8750_rpmh_append_str(out, out_len, 0u, c->names[i].name);
			return;
		}
	}
	if (((addr >> 16) & 0x7u) == SM8750_CMD_DB_SLV_VRM) {
		for (uint32_t i = 0; i < c->name_count; i++) {
			if (c->names[i].slv_id == SM8750_CMD_DB_SLV_VRM &&
			    addr >= c->names[i].addr && (addr - c->names[i].addr) < 0x10u) {
				size_t p = sm8750_rpmh_append_str(out, out_len, 0u, c->names[i].name);
				p = sm8750_rpmh_append_str(out, out_len, p, "+");
				(void)sm8750_rpmh_append_hex(out, out_len, p, addr - c->names[i].addr);
				return;
			}
		}
	}
	(void)sm8750_rpmh_append_str(out, out_len, 0u, "?");
}

static inline void
sm8750_rpmh_format_cmd(const struct sm8750_rpmh_cache *c, uint32_t addr, uint32_t data, char *out, size_t out_len)
{
	if (out == NULL || out_len == 0u) {
		return;
	}
	char name[24];
	sm8750_rpmh_decode_addr(c, addr, name, sizeof(name));
	size_t p = sm8750_rpmh_append_str(out, out_len, 0u, name);
	p = sm8750_rpmh_append_str(out, out_len, p, "(");
	p = sm8750_rpmh_append_hex(out, out_len, p, addr);
	p = sm8750_rpmh_append_str(out, out_len, p, ")=");
	(void)sm8750_rpmh_append_hex(out, out_len, p, data);
}

struct sm8750_rpmh_tcs_slot_snap {
	uint8_t  tcs;
	uint8_t  cmd;
	uint32_t addr;
	uint32_t data;
};

struct sm8750_rpmh_cache_snap {
	uint32_t addr;
	uint32_t wake_val;
	uint32_t sleep_val;
};

struct sm8750_rpmh_suspend_snap {
	struct sm8750_rpmh_tcs_slot_snap sleep_slots[SM8750_RPMH_SLEEP_SLOTS_MAX];
	uint32_t                        sleep_count;
	struct sm8750_rpmh_tcs_slot_snap wake_slots[SM8750_RPMH_WAKE_TCS_CNT * SM8750_RPMH_MAX_NCPT];
	uint32_t                        wake_count;
	struct sm8750_rpmh_cache_snap    cache[SM8750_RPMH_MAX_CACHE];
	uint32_t                        cache_count;
};

typedef void (*sm8750_rpmh_line_emit_fn)(void *ctx, const char *line);

struct sm8750_line_packer {
	char                    line[SM8750_PRINTF_LINE_MAX + 1u];
	size_t                  pos;
	bool                    has_item;
	bool                    numbered;
	const char             *prefix;
	const char             *kind;
	uint32_t                suspend_n;
	uint32_t                total;
	uint32_t                chunk;
	sm8750_rpmh_line_emit_fn emit;
	void                   *ctx;
};

static inline void
sm8750_line_packer_start(struct sm8750_line_packer *p)
{
	p->pos = 0u;
	p->has_item = false;
	p->line[0] = '\0';
	if (p->numbered) {
		p->pos = sm8750_rpmh_append_str(p->line, sizeof(p->line), 0u, p->prefix);
		p->pos = sm8750_rpmh_append_u32(p->line, sizeof(p->line), p->pos, p->suspend_n);
		p->pos = sm8750_rpmh_append_str(p->line, sizeof(p->line), p->pos, " ");
		p->pos = sm8750_rpmh_append_str(p->line, sizeof(p->line), p->pos, p->kind);
		p->pos = sm8750_rpmh_append_str(p->line, sizeof(p->line), p->pos, " (");
		p->pos = sm8750_rpmh_append_u32(p->line, sizeof(p->line), p->pos, p->total);
		p->pos = sm8750_rpmh_append_str(p->line, sizeof(p->line), p->pos, ".");
		p->pos = sm8750_rpmh_append_u32(p->line, sizeof(p->line), p->pos, p->chunk);
		p->pos = sm8750_rpmh_append_str(p->line, sizeof(p->line), p->pos, "): ");
	} else {
		p->pos = sm8750_rpmh_append_str(p->line, sizeof(p->line), 0u, p->prefix);
	}
}

static inline void
sm8750_line_packer_init_fixed(struct sm8750_line_packer *p, const char *prefix,
    sm8750_rpmh_line_emit_fn emit, void *ctx)
{
	p->numbered = false;
	p->prefix = prefix;
	p->kind = NULL;
	p->suspend_n = 0u;
	p->total = 0u;
	p->chunk = 0u;
	p->emit = emit;
	p->ctx = ctx;
	sm8750_line_packer_start(p);
}

static inline void
sm8750_line_packer_init_numbered(struct sm8750_line_packer *p, const char *prefix, uint32_t suspend_n,
    const char *kind, uint32_t total, sm8750_rpmh_line_emit_fn emit, void *ctx)
{
	p->numbered = true;
	p->prefix = prefix;
	p->kind = kind;
	p->suspend_n = suspend_n;
	p->total = total;
	p->chunk = 0u;
	p->emit = emit;
	p->ctx = ctx;
	sm8750_line_packer_start(p);
}

static inline void
sm8750_line_packer_add(struct sm8750_line_packer *p, const char *item, const char *sep)
{
	const size_t item_len = sm8750_rpmh_cstr_len(item);
	const size_t sep_len = (p->has_item && sep != NULL) ? sm8750_rpmh_cstr_len(sep) : 0u;
	if (item_len == 0u || p->emit == NULL) {
		return;
	}
	if (p->has_item && p->pos + sep_len + item_len > SM8750_PRINTF_LINE_MAX) {
		p->emit(p->ctx, p->line);
		p->chunk++;
		sm8750_line_packer_start(p);
	}
	if (p->has_item && sep != NULL) {
		p->pos = sm8750_rpmh_append_str(p->line, sizeof(p->line), p->pos, sep);
	}
	p->pos = sm8750_rpmh_append_str(p->line, sizeof(p->line), p->pos, item);
	p->has_item = true;
}

static inline void
sm8750_line_packer_finish(struct sm8750_line_packer *p)
{
	if (p->has_item && p->emit != NULL) {
		p->emit(p->ctx, p->line);
		p->has_item = false;
	}
}

static inline void
sm8750_rpmh_emit_tcs_group(const struct sm8750_rpmh_cache *c, uint32_t n, const char *kind,
    const struct sm8750_rpmh_tcs_slot_snap *slots, uint32_t count,
    sm8750_rpmh_line_emit_fn emit, void *ctx)
{
	if (emit == NULL) {
		return;
	}
	if (count == 0u) {
		char line[SM8750_PRINTF_LINE_MAX + 1u];
		size_t p = sm8750_rpmh_append_str(line, sizeof(line), 0u, "sm8750-rpmh: suspend ");
		p = sm8750_rpmh_append_u32(line, sizeof(line), p, n);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, " ");
		p = sm8750_rpmh_append_str(line, sizeof(line), p, kind);
		(void)sm8750_rpmh_append_str(line, sizeof(line), p, " (0): none");
		emit(ctx, line);
		return;
	}
	struct sm8750_line_packer packer;
	sm8750_line_packer_init_numbered(&packer, "sm8750-rpmh: suspend ", n, kind, count, emit, ctx);
	for (uint32_t i = 0u; i < count; i++) {
		char cmd[56];
		char item[80];
		sm8750_rpmh_format_cmd(c, slots[i].addr, slots[i].data, cmd, sizeof(cmd));
		size_t p = sm8750_rpmh_append_str(item, sizeof(item), 0u, "tcs");
		p = sm8750_rpmh_append_u32(item, sizeof(item), p, slots[i].tcs);
		p = sm8750_rpmh_append_str(item, sizeof(item), p, "[");
		p = sm8750_rpmh_append_u32(item, sizeof(item), p, slots[i].cmd);
		p = sm8750_rpmh_append_str(item, sizeof(item), p, "] ");
		(void)sm8750_rpmh_append_str(item, sizeof(item), p, cmd);
		sm8750_line_packer_add(&packer, item, ", ");
	}
	sm8750_line_packer_finish(&packer);
}

static inline void
sm8750_rpmh_emit_cache_snap(const struct sm8750_rpmh_cache *c, uint32_t n,
    const struct sm8750_rpmh_cache_snap *entries, uint32_t cache_count,
    sm8750_rpmh_line_emit_fn emit, void *ctx)
{
	if (emit == NULL) {
		return;
	}
	uint32_t active_cnt = 0u;
	for (uint32_t i = 0u; i < cache_count; i++) {
		if (entries[i].wake_val != UINT32_MAX) {
			active_cnt++;
		}
	}
	if (active_cnt == 0u) {
		char line[SM8750_PRINTF_LINE_MAX + 1u];
		size_t p = sm8750_rpmh_append_str(line, sizeof(line), 0u, "sm8750-rpmh: suspend ");
		p = sm8750_rpmh_append_u32(line, sizeof(line), p, n);
		(void)sm8750_rpmh_append_str(line, sizeof(line), p, " cache (0): none");
		emit(ctx, line);
		return;
	}
	struct sm8750_line_packer packer;
	sm8750_line_packer_init_numbered(&packer, "sm8750-rpmh: suspend ", n, "cache", active_cnt, emit, ctx);
	for (uint32_t i = 0u; i < cache_count; i++) {
		const struct sm8750_rpmh_cache_snap *e = &entries[i];
		if (e->wake_val == UINT32_MAX) {
			continue;
		}
		char name[24];
		char item[80];
		sm8750_rpmh_decode_addr(c, e->addr, name, sizeof(name));
		size_t p = sm8750_rpmh_append_str(item, sizeof(item), 0u, name);
		p = sm8750_rpmh_append_str(item, sizeof(item), p, "(");
		p = sm8750_rpmh_append_hex(item, sizeof(item), p, e->addr);
		p = sm8750_rpmh_append_str(item, sizeof(item), p, ")=");
		p = sm8750_rpmh_append_hex(item, sizeof(item), p, e->wake_val);
		p = sm8750_rpmh_append_str(item, sizeof(item), p, "/");
		if (e->sleep_val == UINT32_MAX) {
			(void)sm8750_rpmh_append_str(item, sizeof(item), p, "-");
		} else {
			(void)sm8750_rpmh_append_hex(item, sizeof(item), p, e->sleep_val);
		}
		sm8750_line_packer_add(&packer, item, ", ");
	}
	sm8750_line_packer_finish(&packer);
}

static inline void
sm8750_rpmh_format_tcs_snap(const struct sm8750_rpmh_cache *c, const struct sm8750_rpmh_suspend_snap *snap,
    uint32_t n, sm8750_rpmh_line_emit_fn emit, void *ctx)
{
	if (snap == NULL || emit == NULL) {
		return;
	}
	sm8750_rpmh_emit_tcs_group(c, n, "sleep-tcs", snap->sleep_slots, snap->sleep_count, emit, ctx);
	sm8750_rpmh_emit_tcs_group(c, n, "wake-tcs", snap->wake_slots, snap->wake_count, emit, ctx);
	sm8750_rpmh_emit_cache_snap(c, n, snap->cache, snap->cache_count, emit, ctx);
}

static inline void
sm8750_rpmh_emit_sleep_status(uint32_t n, const char *when, const char *rpmh,
    const char *const *smem_items, uint32_t smem_count, const char *smem_fallback,
    sm8750_rpmh_line_emit_fn emit, void *ctx)
{
	if (emit == NULL) {
		return;
	}
	char rpmh_line[SM8750_PRINTF_LINE_MAX + 1u];
	size_t rp = sm8750_rpmh_append_str(rpmh_line, sizeof(rpmh_line), 0u, "sm8750-sleep: suspend ");
	rp = sm8750_rpmh_append_u32(rpmh_line, sizeof(rpmh_line), rp, n);
	rp = sm8750_rpmh_append_str(rpmh_line, sizeof(rpmh_line), rp, " ");
	rp = sm8750_rpmh_append_str(rpmh_line, sizeof(rpmh_line), rp, when != NULL ? when : "");
	rp = sm8750_rpmh_append_str(rpmh_line, sizeof(rpmh_line), rp, ": RPMh sleep ");
	rp = sm8750_rpmh_append_str(rpmh_line, sizeof(rpmh_line), rp, rpmh != NULL ? rpmh : "");

	size_t smem_len = 0u;
	if (smem_count == 0u) {
		smem_len = sm8750_rpmh_cstr_len(smem_fallback);
	} else {
		for (uint32_t i = 0u; i < smem_count; i++) {
			smem_len += (i > 0u ? 1u : 0u) + sm8750_rpmh_cstr_len(smem_items[i]);
		}
	}
	const size_t sep_len = 7u; /* "; smem " */
	if (rp + sep_len + smem_len <= SM8750_PRINTF_LINE_MAX) {
		char full[SM8750_PRINTF_LINE_MAX + 1u];
		size_t fp = sm8750_rpmh_append_str(full, sizeof(full), 0u, rpmh_line);
		fp = sm8750_rpmh_append_str(full, sizeof(full), fp, "; smem ");
		if (smem_count == 0u) {
			(void)sm8750_rpmh_append_str(full, sizeof(full), fp, smem_fallback);
		} else {
			for (uint32_t i = 0u; i < smem_count; i++) {
				if (i > 0u) {
					fp = sm8750_rpmh_append_str(full, sizeof(full), fp, " ");
				}
				fp = sm8750_rpmh_append_str(full, sizeof(full), fp, smem_items[i]);
			}
		}
		emit(ctx, full);
		return;
	}
	emit(ctx, rpmh_line);

	char smem_prefix[80];
	size_t sp = sm8750_rpmh_append_str(smem_prefix, sizeof(smem_prefix), 0u, "sm8750-sleep: suspend ");
	sp = sm8750_rpmh_append_u32(smem_prefix, sizeof(smem_prefix), sp, n);
	sp = sm8750_rpmh_append_str(smem_prefix, sizeof(smem_prefix), sp, " ");
	sp = sm8750_rpmh_append_str(smem_prefix, sizeof(smem_prefix), sp, when != NULL ? when : "");
	(void)sm8750_rpmh_append_str(smem_prefix, sizeof(smem_prefix), sp, " smem: ");

	struct sm8750_line_packer packer;
	sm8750_line_packer_init_fixed(&packer, smem_prefix, emit, ctx);
	if (smem_count == 0u) {
		sm8750_line_packer_add(&packer, smem_fallback, " ");
	} else {
		for (uint32_t i = 0u; i < smem_count; i++) {
			sm8750_line_packer_add(&packer, smem_items[i], " ");
		}
	}
	sm8750_line_packer_finish(&packer);
}

static inline void
sm8750_rpmh_emit_smem_absent(const char *const *names, uint32_t count, bool smem_mapped,
    sm8750_rpmh_line_emit_fn emit, void *ctx)
{
	if (emit == NULL) {
		return;
	}
	if (!smem_mapped) {
		emit(ctx, "sm8750-sleep: smem absent: not-mapped");
		return;
	}
	if (count == 0u) {
		emit(ctx, "sm8750-sleep: smem absent: none");
		return;
	}
	struct sm8750_line_packer packer;
	sm8750_line_packer_init_fixed(&packer, "sm8750-sleep: smem absent: ", emit, ctx);
	for (uint32_t i = 0u; i < count; i++) {
		sm8750_line_packer_add(&packer, names[i], " ");
	}
	sm8750_line_packer_finish(&packer);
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
	e->bcm_withdraw = false;
	e->boot_word = false;
	e->soccp_vote = 0u;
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
			sm8750_rpmh_record_name(c, ent_addr, (uint8_t)slv_id, ent_id);
			if (slv_id == SM8750_CMD_DB_SLV_BCM) {
				uint8_t vcd = 0u;
				uint32_t unit = 0u;
				uint16_t width = 0u;
				/* struct bcm_db { __le32 unit; __le16 width; u8 vcd; u8 reserved; } */
				if (ent_len >= 7u && (size_t)data_off <= avail &&
				    (size_t)ent_offset + 7u <= avail - (size_t)data_off) {
					const size_t aux_off = base_off + (size_t)data_off + (size_t)ent_offset;
					if (sm8750_cmddb_word_in_bounds(aux_off + 6u, blob_bytes)) {
						unit = sm8750_cmddb_rd32(blob, aux_off);
						width = sm8750_cmddb_rd16(blob, aux_off + 4u);
						vcd = sm8750_cmddb_rd8(blob, aux_off + 6u);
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
				} else if (sm8750_rpmh_is_hlos_bcm_name(ent_id)) {
					/* 0 in the SLEEP set even before a driver or the boot chain's word names its awake value. */
					struct sm8750_rpmh_cache_entry *e =
					    sm8750_rpmh_cache_get_or_add(c, ent_addr, SM8750_CMD_DB_SLV_BCM);
					if (e != NULL) {
						e->bcm_withdraw = true;
						e->sleep_val = SM8750_BCM_TCS_CMD(0u, 0u, 0u, 0u);
						c->dirty = true;
					}
				}
				const uint32_t soccp = sm8750_soccp_path_vote(ent_id, unit, width);
				if (soccp != 0u) {
					struct sm8750_rpmh_cache_entry *e =
					    sm8750_rpmh_cache_get_or_add(c, ent_addr, SM8750_CMD_DB_SLV_BCM);
					if (e != NULL) {
						e->soccp_vote = soccp;
						c->dirty = true;
					}
				}
			} else if (slv_id == SM8750_CMD_DB_SLV_ARC) {
				if (sm8750_rpmh_name_eq8(ent_id, "mmcx.lvl")) {
					c->mmcx_addr = ent_addr;
				}
				bool adsp_proxy = false;
				if (sm8750_rpmh_is_sm8750_arc_name(ent_id, &adsp_proxy)) {
					struct sm8750_rpmh_cache_entry *e =
					    sm8750_rpmh_cache_get_or_add(c, ent_addr, SM8750_CMD_DB_SLV_ARC);
					if (e != NULL) {
						e->is_adsp_proxy = adsp_proxy;
						e->arc_withdraw = true;
						e->sleep_val = 0u;
						if (sm8750_rpmh_name_eq8(ent_id, "xo.lvl")) {
							e->wake_val = SM8750_RPMH_XO_ON;
						}
						c->dirty = true;
					}
				}
			}
		}
	}
	return true;
}

/*
 * A word the boot chain left in an ACTIVE TCS, read before this kernel's first transfer. The AMC clears
 * CMD_ENABLE when a transfer completes but keeps ADDR/DATA, and RPMh keeps the DRV's last vote, so a bus
 * vote seen here is still in force. Read in TCS then command order, a later word replaces an earlier one.
 * A non-keepalive BCM's word becomes its awake value and its SLEEP value is 0 (Linux's icc_sync_state
 * leaves no boot vote in the SLEEP bucket); ARC and VRM words are left to sm8750_rpmh_seed_tcs_slot.
 * Returns true when the word was taken.
 */
static inline bool
sm8750_rpmh_seed_boot_word(struct sm8750_rpmh_cache *c, uint32_t addr, uint32_t data)
{
	if (addr == 0u || sm8750_rpmh_find_bcm_meta(c, addr) == NULL) {
		return false;
	}
	struct sm8750_rpmh_cache_entry *e = sm8750_rpmh_cache_get_or_add(c, addr, SM8750_CMD_DB_SLV_BCM);
	if (e == NULL || e->keepalive) {
		return false; /* Keepalives stay WAKE=1, SLEEP=0 per sm8750.c / bcm-voter.c */
	}
	e->wake_val = data & ~SM8750_BCM_COMMIT_BIT;
	e->sleep_val = SM8750_BCM_TCS_CMD(0u, 0u, 0u, 0u);
	e->boot_word = true;
	c->dirty = true;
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
	if (state == SM8750_RPMH_STATE_SLEEP && (e->slv_id == SM8750_CMD_DB_SLV_BCM || e->arc_withdraw)) {
		return; /* The boot chain's SLEEP set is not carried over: BCMs and SM8750 ARCs sleep at 0 (Linux rpmh_flush). */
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
		/*
		 * Linux drivers/interconnect/qcom/bcm-voter.c keeps QCOM_ICC_BUCKET_SLEEP at 0 for
		 * non-keepalive BCMs unless explicitly voted, so active-only BCM writes (e.g. ACV/MM1/SN4)
		 * withdraw in SLEEP TCS and drop once cleared back to 0.
		 */
		if (e->slv_id == SM8750_CMD_DB_SLV_BCM && !e->keepalive && e->sleep_val == UINT32_MAX) {
			e->sleep_val = SM8750_BCM_TCS_CMD(0u, 0u, 0u, 0u);
		}
	}
	if (e->sleep_val != old_s || e->wake_val != old_w) {
		if (e->sleep_val != UINT32_MAX && (e->wake_val != UINT32_MAX || e->arc_withdraw || e->bcm_withdraw)) {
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

/* A BCM command at least as large as floor in each vote (no commit bit; valid while either vote is not 0). */
static inline uint32_t
sm8750_bcm_at_least(uint32_t cmd, uint32_t floor)
{
	const uint32_t x0 = cmd == UINT32_MAX ? 0u : (cmd >> 14) & 0x3FFFu, y0 = cmd == UINT32_MAX ? 0u : cmd & 0x3FFFu;
	const uint32_t x1 = (floor >> 14) & 0x3FFFu, y1 = floor & 0x3FFFu;
	const uint32_t x = x0 > x1 ? x0 : x1, y = y0 > y1 ? y0 : y1;
	return SM8750_BCM_TCS_CMD(0u, x != 0u || y != 0u, x, y);
}

/*
 * The value an entry takes in the SLEEP set. Until this suspend read the SoCCP in D3 (soccp_parked), the boot chain's
 * word stands (its awake value asleep too: no command, as before the takeover of those words) and a BCM on the SoCCP's
 * path is held at least at the SoCCP's vote. With the SoCCP parked, the cache's own SLEEP value.
 */
static inline uint32_t
sm8750_rpmh_entry_sleep_val(const struct sm8750_rpmh_cache *c, const struct sm8750_rpmh_cache_entry *e)
{
	if (c->soccp_parked) {
		return e->sleep_val;
	}
	uint32_t v = e->boot_word ? e->wake_val : e->sleep_val;
	if (e->soccp_vote != 0u) {
		v = sm8750_bcm_at_least(v, e->soccp_vote);
	}
	return v;
}

static inline bool
sm8750_rpmh_entry_emit_sleep(const struct sm8750_rpmh_cache *c, const struct sm8750_rpmh_cache_entry *e,
    bool *emit_wake)
{
	if (e->is_adsp_proxy && !c->adsp_handover_done) {
		return false;
	}
	const uint32_t sleep = sm8750_rpmh_entry_sleep_val(c, e);
	if (sleep == UINT32_MAX) {
		return false;
	}
	if (e->wake_val != UINT32_MAX) {
		if (sleep == e->wake_val) {
			return false;
		}
		*emit_wake = true;
		return true;
	}
	if (e->arc_withdraw || e->bcm_withdraw) {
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
		const uint32_t raw = is_wake ? e->wake_val : sm8750_rpmh_entry_sleep_val(c, e);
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
		kr = sm8750_rpmh_append_non_bcm(plan->sleep, ncpt, e->addr, sm8750_rpmh_entry_sleep_val(c, e), false,
		    &plan->total_sleep_cmds);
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

static inline uint32_t
sm8750_rpmh_tcs_off(uint32_t tcs_id, uint32_t reg)
{
	return SM8750_RPMH_TCS_OFFSET + SM8750_RSC_TCS_STRIDE * tcs_id + reg;
}

static inline uint32_t
sm8750_rpmh_tcs_cmd_off(uint32_t tcs_id, uint32_t cmd_id, uint32_t reg)
{
	return sm8750_rpmh_tcs_off(tcs_id, reg) + SM8750_RSC_CMD_STRIDE * cmd_id;
}

static inline void
sm8750_rpmh_tcs_wr32_sync(const struct sm8750_rpmh_io *io, uint32_t off, uint32_t val)
{
	io->wr32(io->ctx, off, val);
	for (uint32_t i = 0u; i < 1000u; i++) {
		if (io->rd32(io->ctx, off) == val) {
			return;
		}
		/* Linux drivers/soc/qcom/rpmh-rsc.c write_tcs_reg_sync */
		io->delay_us(io->ctx, 1u);
	}
}

/*
 * Send one active-only AMC chunk and wait strictly for the fresh completion IRQ
 * (Linux drivers/soc/qcom/rpmh-rsc.c __tcs_buffer_write, __tcs_set_trigger, tcs_tx_done).
 * Do not inspect CMD_STATUS for completion because RSC retains prior bits across triggers,
 * and clear AMC_TRIGGER / AMC_ENABLE before clearing CMD_ENABLE / IRQ_CLEAR.
 */
static inline kern_return_t
sm8750_rpmh_amc_send_chunk(const struct sm8750_rpmh_io *io, bool stuck[SM8750_RPMH_ACTIVE_TCS_CNT],
    const struct sm8750_rpmh_cmd *cmds, uint32_t chunk, struct sm8750_rpmh_tx_diag *diag)
{
	if (io == NULL || io->rd32 == NULL || io->wr32 == NULL || io->delay_us == NULL ||
	    stuck == NULL || cmds == NULL || chunk == 0u || chunk > SM8750_RPMH_MAX_NCPT) {
		return KERN_INVALID_ARGUMENT;
	}

	const uint32_t irq_en_off = SM8750_RPMH_TCS_OFFSET + SM8750_RSC_IRQ_ENABLE;
	const uint32_t irq_st_off = SM8750_RPMH_TCS_OFFSET + SM8750_RSC_IRQ_STATUS;
	const uint32_t irq_clr_off = SM8750_RPMH_TCS_OFFSET + SM8750_RSC_IRQ_CLEAR;

	int chosen = -1;
	uint32_t saved_irq_en = 0u;
	for (uint32_t t = 0u; t < SM8750_RPMH_ACTIVE_TCS_CNT; t++) {
		if (stuck[t]) {
			continue;
		}
		const uint32_t bit = 1u << t;
		uint32_t st = io->rd32(io->ctx, sm8750_rpmh_tcs_off(t, SM8750_RSC_TCS_STATUS));
		uint32_t en = io->rd32(io->ctx, sm8750_rpmh_tcs_off(t, SM8750_RSC_TCS_CMD_ENABLE));
		uint32_t ctrl = io->rd32(io->ctx, sm8750_rpmh_tcs_off(t, SM8750_RSC_TCS_CONTROL));
		uint32_t irq_st = io->rd32(io->ctx, irq_st_off);
		if ((st & 1u) == 0u || en != 0u || ctrl != 0u || (irq_st & bit) != 0u) {
			continue;
		}
		saved_irq_en = io->rd32(io->ctx, irq_en_off);
		sm8750_rpmh_tcs_wr32_sync(io, irq_en_off, saved_irq_en | bit);
		if ((io->rd32(io->ctx, irq_st_off) & bit) != 0u) {
			uint32_t cur_en = io->rd32(io->ctx, irq_en_off);
			if ((cur_en & bit) != (saved_irq_en & bit)) {
				sm8750_rpmh_tcs_wr32_sync(io, irq_en_off, (cur_en & ~bit) | (saved_irq_en & bit));
			}
			continue;
		}
		chosen = (int)t;
		break;
	}
	if (chosen < 0) {
		return KERN_RESOURCE_SHORTAGE;
	}

	const uint32_t tcs = (uint32_t)chosen;
	const uint32_t bit = 1u << tcs;
	const uint32_t mask = (chunk == 32u) ? 0xFFFFFFFFu : ((1u << chunk) - 1u);

	/* Linux rpmh-rsc.c __tcs_buffer_write: write MSGID/ADDR/DATA/CMD_ENABLE without CMD_WAIT_FOR_CMPL. */
	for (uint32_t c = 0u; c < chunk; c++) {
		uint32_t msgid = SM8750_RSC_CMD_MSGID_LEN | SM8750_RSC_CMD_MSGID_WRITE | SM8750_RSC_CMD_MSGID_RESP;
		io->wr32(io->ctx, sm8750_rpmh_tcs_cmd_off(tcs, c, SM8750_RSC_TCS_CMD_MSGID), msgid);
		io->wr32(io->ctx, sm8750_rpmh_tcs_cmd_off(tcs, c, SM8750_RSC_TCS_CMD_ADDR), cmds[c].addr);
		io->wr32(io->ctx, sm8750_rpmh_tcs_cmd_off(tcs, c, SM8750_RSC_TCS_CMD_DATA), cmds[c].data);
	}
	sm8750_rpmh_tcs_wr32_sync(io, sm8750_rpmh_tcs_off(tcs, SM8750_RSC_TCS_CMD_ENABLE), mask);

	uint32_t ctrl = io->rd32(io->ctx, sm8750_rpmh_tcs_off(tcs, SM8750_RSC_TCS_CONTROL));
	ctrl &= ~SM8750_RSC_TCS_AMC_TRIGGER;
	sm8750_rpmh_tcs_wr32_sync(io, sm8750_rpmh_tcs_off(tcs, SM8750_RSC_TCS_CONTROL), ctrl);
	ctrl &= ~SM8750_RSC_TCS_AMC_ENABLE;
	sm8750_rpmh_tcs_wr32_sync(io, sm8750_rpmh_tcs_off(tcs, SM8750_RSC_TCS_CONTROL), ctrl);
	sm8750_rpmh_tcs_wr32_sync(io, sm8750_rpmh_tcs_off(tcs, SM8750_RSC_TCS_CONTROL), SM8750_RSC_TCS_AMC_ENABLE);
	io->wr32(io->ctx, sm8750_rpmh_tcs_off(tcs, SM8750_RSC_TCS_CONTROL),
	    SM8750_RSC_TCS_AMC_ENABLE | SM8750_RSC_TCS_AMC_TRIGGER);

	bool done = false;
	uint32_t waited_us = 0u;
	uint32_t last_irq_st = 0u;
	/* Linux drivers/soc/qcom/rpmh.c RPMH_TIMEOUT_MS (100 ms in 10 us steps). */
	for (waited_us = 0u; waited_us <= SM8750_RPMH_TIMEOUT_MS * 1000u; waited_us += 10u) {
		last_irq_st = io->rd32(io->ctx, irq_st_off);
		if (last_irq_st != UINT32_MAX && (last_irq_st & bit) != 0u) {
			done = true;
			break;
		}
		if (waited_us == SM8750_RPMH_TIMEOUT_MS * 1000u) {
			break;
		}
		io->delay_us(io->ctx, 10u);
	}

	if (diag != NULL) {
		diag->tcs = tcs;
		diag->rb_addr = io->rd32(io->ctx, sm8750_rpmh_tcs_cmd_off(tcs, 0u, SM8750_RSC_TCS_CMD_ADDR));
		diag->rb_data = io->rd32(io->ctx, sm8750_rpmh_tcs_cmd_off(tcs, 0u, SM8750_RSC_TCS_CMD_DATA));
		diag->cmd0_status = io->rd32(io->ctx, sm8750_rpmh_tcs_cmd_off(tcs, 0u, SM8750_RSC_TCS_CMD_STATUS));
		diag->irq_status = last_irq_st;
		diag->waited_us = waited_us;
	}

	if (done) {
		uint32_t cval = io->rd32(io->ctx, sm8750_rpmh_tcs_off(tcs, SM8750_RSC_TCS_CONTROL)) &
		    ~SM8750_RSC_TCS_AMC_TRIGGER;
		sm8750_rpmh_tcs_wr32_sync(io, sm8750_rpmh_tcs_off(tcs, SM8750_RSC_TCS_CONTROL), cval);
		cval &= ~SM8750_RSC_TCS_AMC_ENABLE;
		sm8750_rpmh_tcs_wr32_sync(io, sm8750_rpmh_tcs_off(tcs, SM8750_RSC_TCS_CONTROL), cval);
		sm8750_rpmh_tcs_wr32_sync(io, sm8750_rpmh_tcs_off(tcs, SM8750_RSC_TCS_CMD_ENABLE), 0u);
		io->wr32(io->ctx, irq_clr_off, bit);
	} else {
		stuck[tcs] = true;
	}
	uint32_t cur_en = io->rd32(io->ctx, irq_en_off);
	if ((cur_en & bit) != (saved_irq_en & bit)) {
		sm8750_rpmh_tcs_wr32_sync(io, irq_en_off, (cur_en & ~bit) | (saved_irq_en & bit));
	}
	return done ? KERN_SUCCESS : KERN_OPERATION_TIMED_OUT;
}

/*
 * Stock DT disp_rsc@af20000 (qcom,rpmh-rsc / qcom,sde-cesta) and power/clock gate:
 * - GCC_DISP_AHB_CBCR (0x00127004): must be accessible (CLK_OFF == 0 or CLK_ENABLE && HW_CTL)
 *   before touching dispcc@0xaf00000.
 * - DISP_CC_MDSS_RSCC_BCR (0x0af0c000) & DISP_CC_MDSS_RSCC_AHB_CLK (0x0af0c00c): non-GDSC
 *   RSCC block reset/AHB branch (Linux drivers/clk/qcom/dispcc-sm8750.c:1871,1890); must be
 *   deasserted and accessible before reading disp_rsc@0x0af20000.
 * - disp_rsc@0x0af20000: drv-0, tcs-offset 0x520, tcs-distance 0x150, tcs-config <SLEEP=1, WAKE=1>.
 */
#define SM8750_GCC_DISP_AHB_PA           0x00127000ULL
#define SM8750_GCC_DISP_AHB_SIZE         0x1000u
#define SM8750_GCC_DISP_AHB_OFF          0x004u
#define SM8750_DISPCC_GATE_PA            0x0AF08000ULL
#define SM8750_DISPCC_GATE_SIZE          0x5000u
#define SM8750_DISPCC_MDSS_GDSC_OFF      0x1000u /* 0x0af09000 relative to 0x0af08000 */
#define SM8750_DISPCC_RSCC_BCR_OFF       0x4000u /* 0x0af0c000 */
#define SM8750_DISPCC_NON_GDSC_AHB_OFF   0x4004u /* 0x0af0c004 */
#define SM8750_DISPCC_RSCC_AHB_OFF       0x400Cu /* 0x0af0c00c */

#define SM8750_DISP_RSC_PA               0x0AF20000ULL
#define SM8750_DISP_RSC_SIZE             0x1000u
#define SM8750_DISP_RSC_TCS_OFFSET       0x520u
#define SM8750_DISP_RSC_TCS_STRIDE       0x150u
#define SM8750_DISP_RSC_MAX_TCS          8u
#define SM8750_DISP_RSC_MAX_NCPT         16u
#define SM8750_DISP_RSC_MAX_SLOTS        (SM8750_DISP_RSC_MAX_TCS * SM8750_DISP_RSC_MAX_NCPT)

struct sm8750_disp_rsc_tcs_state {
	uint32_t control;
	uint32_t status;
	uint32_t cmd_enable;
};

struct sm8750_disp_rsc_snap {
	bool     mapped;
	bool     powered;
	uint32_t gcc_disp_ahb;
	uint32_t mdss_gdsc;
	uint32_t rscc_bcr;
	uint32_t non_gdsc_ahb;
	uint32_t rscc_ahb;
	uint32_t rsc_id;
	uint32_t solver_cfg;
	uint32_t prnt_chld_cfg;
	uint32_t irq_enable;
	uint32_t irq_status;
	uint8_t  ver_major;
	uint8_t  ver_minor;
	uint8_t  tcs_count;
	uint8_t  ncpt;
	struct sm8750_disp_rsc_tcs_state tcs[SM8750_DISP_RSC_MAX_TCS];
	struct sm8750_rpmh_tcs_slot_snap slots[SM8750_DISP_RSC_MAX_SLOTS];
	uint32_t slot_count;
};

static inline bool
sm8750_clk_branch_accessible(uint32_t cbcr)
{
	/* Linux clk_branch2_ops / DpuSurvey.h: CLK_OFF clear (bit31==0) or enabled + HW_CTL (bits[1:0]==3). */
	return ((cbcr & (1u << 31)) == 0u) || ((cbcr & 3u) == 3u);
}

static inline void
sm8750_disp_rsc_capture(
    uint32_t (*gcc_rd)(void *ctx, uint32_t off),
    uint32_t (*dispcc_rd)(void *ctx, uint32_t off),
    uint32_t (*rsc_rd)(void *ctx, uint32_t off),
    void *ctx,
    struct sm8750_disp_rsc_snap *out)
{
	if (out == NULL) {
		return;
	}
	*out = (struct sm8750_disp_rsc_snap){ 0 };
	if (gcc_rd == NULL || dispcc_rd == NULL || rsc_rd == NULL) {
		return;
	}
	out->mapped = true;
	out->gcc_disp_ahb = gcc_rd(ctx, SM8750_GCC_DISP_AHB_OFF);
	if (!sm8750_clk_branch_accessible(out->gcc_disp_ahb)) {
		return;
	}
	out->mdss_gdsc = dispcc_rd(ctx, SM8750_DISPCC_MDSS_GDSC_OFF);
	out->rscc_bcr = dispcc_rd(ctx, SM8750_DISPCC_RSCC_BCR_OFF);
	out->non_gdsc_ahb = dispcc_rd(ctx, SM8750_DISPCC_NON_GDSC_AHB_OFF);
	out->rscc_ahb = dispcc_rd(ctx, SM8750_DISPCC_RSCC_AHB_OFF);
	if ((out->rscc_bcr & 1u) != 0u || !sm8750_clk_branch_accessible(out->rscc_ahb)) {
		return;
	}

	out->powered = true;
	out->rsc_id = rsc_rd(ctx, 0x00u);
	out->solver_cfg = rsc_rd(ctx, 0x04u);
	out->prnt_chld_cfg = rsc_rd(ctx, 0x0Cu);
	out->irq_enable = rsc_rd(ctx, SM8750_DISP_RSC_TCS_OFFSET + SM8750_RSC_IRQ_ENABLE);
	out->irq_status = rsc_rd(ctx, SM8750_DISP_RSC_TCS_OFFSET + SM8750_RSC_IRQ_STATUS);
	out->ver_major = (uint8_t)((out->rsc_id >> 16) & 0xFFu);
	out->ver_minor = (uint8_t)((out->rsc_id >> 8) & 0xFFu);

	const bool ver3 = (out->ver_major == 0u || out->ver_major >= 3u);
	const uint32_t reg_ctrl = ver3 ? 0x24u : 0x14u;
	const uint32_t reg_st   = ver3 ? 0x28u : 0x18u;
	const uint32_t reg_en   = ver3 ? 0x2Cu : 0x1Cu;
	const uint32_t reg_addr = ver3 ? 0x38u : 0x34u;
	const uint32_t reg_data = ver3 ? 0x3Cu : 0x38u;
	const uint32_t cmd_stride = ver3 ? 24u : 20u;

	uint32_t cfg_tcs = out->prnt_chld_cfg & 0x3Fu;
	if (cfg_tcs == 0u) {
		cfg_tcs = 2u; /* stock DT disp_rsc qcom,tcs-config: 1 SLEEP + 1 WAKE */
	}
	if (cfg_tcs > SM8750_DISP_RSC_MAX_TCS) {
		cfg_tcs = SM8750_DISP_RSC_MAX_TCS;
	}
	while (cfg_tcs > 0u &&
	    (SM8750_DISP_RSC_TCS_OFFSET + cfg_tcs * SM8750_DISP_RSC_TCS_STRIDE) > SM8750_DISP_RSC_SIZE) {
		cfg_tcs--;
	}

	uint32_t cfg_ncpt = (out->prnt_chld_cfg >> SM8750_RSC_NCPT_SHIFT) & SM8750_RSC_NCPT_MASK;
	if (cfg_ncpt == 0u || cfg_ncpt > SM8750_DISP_RSC_MAX_NCPT) {
		cfg_ncpt = 8u;
	}
	while (cfg_ncpt > 0u &&
	    (reg_data + (cfg_ncpt - 1u) * cmd_stride + 4u) > SM8750_DISP_RSC_TCS_STRIDE) {
		cfg_ncpt--;
	}

	out->tcs_count = (uint8_t)cfg_tcs;
	out->ncpt = (uint8_t)cfg_ncpt;

	for (uint32_t t = 0u; t < cfg_tcs; t++) {
		const uint32_t tb = SM8750_DISP_RSC_TCS_OFFSET + SM8750_DISP_RSC_TCS_STRIDE * t;
		const uint32_t ctrl = rsc_rd(ctx, tb + reg_ctrl);
		const uint32_t st = rsc_rd(ctx, tb + reg_st);
		const uint32_t en = rsc_rd(ctx, tb + reg_en);
		out->tcs[t] = (struct sm8750_disp_rsc_tcs_state){ ctrl, st, en };
		if (en == 0u) {
			continue;
		}
		for (uint32_t c = 0u; c < cfg_ncpt; c++) {
			if ((en & (1u << c)) == 0u) {
				continue;
			}
			if (out->slot_count >= SM8750_DISP_RSC_MAX_SLOTS) {
				break;
			}
			const uint32_t cb = tb + cmd_stride * c;
			out->slots[out->slot_count++] = (struct sm8750_rpmh_tcs_slot_snap){
				(uint8_t)t,
				(uint8_t)c,
				rsc_rd(ctx, cb + reg_addr),
				rsc_rd(ctx, cb + reg_data),
			};
		}
	}
}

static inline void
sm8750_disp_rsc_format_snap(const struct sm8750_rpmh_cache *c, const struct sm8750_disp_rsc_snap *snap,
    uint32_t n, sm8750_rpmh_line_emit_fn emit, void *ctx)
{
	if (emit == NULL) {
		return;
	}
	if (snap == NULL || !snap->mapped) {
		char line[SM8750_PRINTF_LINE_MAX + 1u];
		size_t p = sm8750_rpmh_append_str(line, sizeof(line), 0u, "sm8750-rpmh: suspend ");
		p = sm8750_rpmh_append_u32(line, sizeof(line), p, n);
		(void)sm8750_rpmh_append_str(line, sizeof(line), p, " disp-rsc: not mapped");
		emit(ctx, line);
		return;
	}
	if (!snap->powered) {
		char line[SM8750_PRINTF_LINE_MAX + 1u];
		size_t p = sm8750_rpmh_append_str(line, sizeof(line), 0u, "sm8750-rpmh: suspend ");
		p = sm8750_rpmh_append_u32(line, sizeof(line), p, n);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, " disp-rsc: unpowered, not read (gcc=");
		p = sm8750_rpmh_append_hex(line, sizeof(line), p, snap->gcc_disp_ahb);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, " gdsc=");
		p = sm8750_rpmh_append_hex(line, sizeof(line), p, snap->mdss_gdsc);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, " bcr=");
		p = sm8750_rpmh_append_hex(line, sizeof(line), p, snap->rscc_bcr);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, " rscc_ahb=");
		p = sm8750_rpmh_append_hex(line, sizeof(line), p, snap->rscc_ahb);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, " ng=");
		p = sm8750_rpmh_append_hex(line, sizeof(line), p, snap->non_gdsc_ahb);
		(void)sm8750_rpmh_append_str(line, sizeof(line), p, ")");
		emit(ctx, line);
		return;
	}

	{
		char line[SM8750_PRINTF_LINE_MAX + 1u];
		size_t p = sm8750_rpmh_append_str(line, sizeof(line), 0u, "sm8750-rpmh: suspend ");
		p = sm8750_rpmh_append_u32(line, sizeof(line), p, n);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, " disp-rsc drv: id=");
		p = sm8750_rpmh_append_hex(line, sizeof(line), p, snap->rsc_id);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, " ver=");
		p = sm8750_rpmh_append_u32(line, sizeof(line), p, snap->ver_major);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, ".");
		p = sm8750_rpmh_append_u32(line, sizeof(line), p, snap->ver_minor);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, " cfg=");
		p = sm8750_rpmh_append_hex(line, sizeof(line), p, snap->prnt_chld_cfg);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, " (tcs=");
		p = sm8750_rpmh_append_u32(line, sizeof(line), p, snap->tcs_count);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, " ncpt=");
		p = sm8750_rpmh_append_u32(line, sizeof(line), p, snap->ncpt);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, ") irq=");
		p = sm8750_rpmh_append_hex(line, sizeof(line), p, snap->irq_enable);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, "/");
		p = sm8750_rpmh_append_hex(line, sizeof(line), p, snap->irq_status);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, " gdsc=");
		p = sm8750_rpmh_append_hex(line, sizeof(line), p, snap->mdss_gdsc);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, " ahb=");
		p = sm8750_rpmh_append_hex(line, sizeof(line), p, snap->rscc_ahb);
		(void)sm8750_rpmh_append_str(line, sizeof(line), p, "");
		emit(ctx, line);
	}

	{
		struct sm8750_line_packer packer;
		sm8750_line_packer_init_numbered(&packer, "sm8750-rpmh: suspend ", n, "disp-rsc-tcs", snap->tcs_count, emit, ctx);
		for (uint32_t t = 0u; t < snap->tcs_count && t < SM8750_DISP_RSC_MAX_TCS; t++) {
			char item[64];
			size_t p = sm8750_rpmh_append_str(item, sizeof(item), 0u, "tcs");
			p = sm8750_rpmh_append_u32(item, sizeof(item), p, t);
			p = sm8750_rpmh_append_str(item, sizeof(item), p, "(c=");
			p = sm8750_rpmh_append_hex(item, sizeof(item), p, snap->tcs[t].control);
			p = sm8750_rpmh_append_str(item, sizeof(item), p, " s=");
			p = sm8750_rpmh_append_hex(item, sizeof(item), p, snap->tcs[t].status);
			p = sm8750_rpmh_append_str(item, sizeof(item), p, " e=");
			p = sm8750_rpmh_append_hex(item, sizeof(item), p, snap->tcs[t].cmd_enable);
			(void)sm8750_rpmh_append_str(item, sizeof(item), p, ")");
			sm8750_line_packer_add(&packer, item, ", ");
		}
		sm8750_line_packer_finish(&packer);
	}

	sm8750_rpmh_emit_tcs_group(c, n, "disp-rsc-slots", snap->slots, snap->slot_count, emit, ctx);
}

/*
 * Three boot lines naming what the SLEEP set takes over from the boot chain: the bus votes it left in DRV-2
 * (standing until the SoCCP is in D3, then 0 asleep and its word again after the wake), the HLOS BCMs nobody
 * named an awake value for (0 asleep and, until a driver votes, still 0 after the wake, as Linux's icc_sync_state
 * leaves an unused BCM) and the SoCCP's path vote held asleep until the SoCCP is in D3.
 */
static inline void
sm8750_rpmh_emit_boot_votes(const struct sm8750_rpmh_cache *c, sm8750_rpmh_line_emit_fn emit, void *ctx)
{
	if (c == NULL || emit == NULL) {
		return;
	}
	static const char *const heads[3] = {
		"sm8750-rpmh: boot bus votes in DRV-2 (",
		"sm8750-rpmh: HLOS BCMs with no vote yet (",
		"sm8750-rpmh: SoCCP path vote, 1200 kB/s (",
	};
	static const char *const tails[3] = {
		", standing asleep until the SoCCP is in D3, then 0 asleep and back at the wake): ",
		", 0 asleep and after the wake): ",
		", held asleep until it is in D3): ",
	};
	for (uint32_t pass = 0u; pass < 3u; pass++) {
		uint32_t total = 0u;
		for (uint32_t i = 0u; i < c->count; i++) {
			const struct sm8750_rpmh_cache_entry *e = &c->entries[i];
			total += pass == 0u ? (e->boot_word ? 1u : 0u) : pass == 1u ?
			    (e->bcm_withdraw && e->wake_val == UINT32_MAX ? 1u : 0u) : (e->soccp_vote != 0u ? 1u : 0u);
		}
		char head[160];
		size_t p = sm8750_rpmh_append_str(head, sizeof(head), 0u, heads[pass]);
		p = sm8750_rpmh_append_u32(head, sizeof(head), p, total);
		(void)sm8750_rpmh_append_str(head, sizeof(head), p, tails[pass]);
		struct sm8750_line_packer packer;
		sm8750_line_packer_init_fixed(&packer, head, emit, ctx);
		if (total == 0u) {
			sm8750_line_packer_add(&packer, "none", NULL);
		}
		for (uint32_t i = 0u; i < c->count; i++) {
			const struct sm8750_rpmh_cache_entry *e = &c->entries[i];
			char item[56];
			if (pass == 0u && e->boot_word) {
				sm8750_rpmh_format_cmd(c, e->addr, e->wake_val, item, sizeof(item));
			} else if (pass == 2u && e->soccp_vote != 0u) {
				sm8750_rpmh_format_cmd(c, e->addr, e->soccp_vote, item, sizeof(item));
			} else if (pass == 1u && e->bcm_withdraw && e->wake_val == UINT32_MAX) {
				char name[24];
				sm8750_rpmh_decode_addr(c, e->addr, name, sizeof(name));
				size_t q = sm8750_rpmh_append_str(item, sizeof(item), 0u, name);
				q = sm8750_rpmh_append_str(item, sizeof(item), q, "(");
				q = sm8750_rpmh_append_hex(item, sizeof(item), q, e->addr);
				(void)sm8750_rpmh_append_str(item, sizeof(item), q, ")");
			} else {
				continue;
			}
			sm8750_line_packer_add(&packer, item, ", ");
		}
		sm8750_line_packer_finish(&packer);
	}
}

/*
 * What a proxy vote on an ARC sends through the AMC (sm8750_rpmh_proxy_arc): at least level over the HLOS's own awake
 * vote in the cache, or with level UINT32_MAX that vote again (0 when no one named it). Linux's proxy power domains
 * are one more vote rpmhpd aggregates with the others; DRV-2 keeps one word per ARC, so the proxy is the maximum
 * with the cache's word and never enters the cache, and taking it back sends the cache's word.
 */
static inline uint32_t
sm8750_rpmh_proxy_word(const struct sm8750_rpmh_cache *c, uint32_t addr, uint32_t level)
{
	uint32_t own = 0u;
	for (uint32_t i = 0; i < c->count; i++) {
		if (c->entries[i].addr == addr && c->entries[i].wake_val != UINT32_MAX) {
			own = c->entries[i].wake_val;
		}
	}
	return level == UINT32_MAX || level < own ? own : level;
}

/*
 * The gate, read at every suspend's entry as Linux's pm prepare reads it before each flush (qcom_pas_boot_vote_release):
 * until the SoCCP reads D3, its path vote and the boot chain's bus votes hold through the sleep. They hold for the early
 * image the bootloader left running, which has no bus vote of its own; the image Sm8750Power loads replaces it, and once
 * that image has parked in D3 the early one is gone for this boot. So the gate opens once and stays open, as Linux drops
 * its boot vote once: after a CX collapse the register reads 0x1, which no longer says anything about the early image.
 * Returns true when the sets change.
 */
static inline bool
sm8750_rpmh_soccp_gate(struct sm8750_rpmh_cache *c, uint32_t dstate)
{
	if (c->soccp_parked || !sm8750_soccp_parked(dstate)) {
		return false;
	}
	c->soccp_parked = true;
	c->dirty = true;
	return true;
}

static inline void
sm8750_rpmh_preserve_mmcx_sleep(struct sm8750_rpmh_cache *c)
{
	/*
	 * Hardware limit (Linux sm8750.dtsi:4081,4181,4290,4377,4450 RPMHPD_MMCX):
	 * dispcc, mdss_mdp, mdss_dsi0/1, and mdss_dp0 sit on MMCX and lose register state
	 * when APPS SLEEP TCS withdraws mmcx.lvl to 0. Keep it preserved until resume rebuilds display.
	 */
	if (c == NULL || c->mmcx_addr == 0u) {
		return;
	}
	struct sm8750_rpmh_cache_entry *e = sm8750_rpmh_cache_get_or_add(c, c->mmcx_addr, SM8750_CMD_DB_SLV_ARC);
	if (e == NULL) {
		return;
	}
	e->arc_withdraw = false;
	e->sleep_val = UINT32_MAX;
	c->dirty = true;
}

/* Linux drivers/soc/qcom/qcom_stats.c rpmh_data.ddr_stats_offset = 0xb8 (SM8750_RPMH_STATS + 0xb8). */
#define SM8750_DDR_STATS_OFF        0xB8u
#define SM8750_DDR_STATS_MAGIC      0xA1157A75u
#define SM8750_DDR_STATS_MAX_MODES  20u
#define SM8750_DDR_STATS_TYPE_LPM   0u
#define SM8750_DDR_STATS_TYPE_FREQ  1u

struct sm8750_ddr_stats_entry {
	uint32_t name;
	uint32_t count;
	uint64_t duration;
};

struct sm8750_ddr_stats_snap {
	bool                         valid;
	uint32_t                     magic;
	uint32_t                     count;
	struct sm8750_ddr_stats_entry entries[SM8750_DDR_STATS_MAX_MODES];
};

static inline void
sm8750_ddr_stats_capture(const volatile uint32_t *rpmh_stats, struct sm8750_ddr_stats_snap *out)
{
	if (out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	if (rpmh_stats == NULL) {
		return;
	}
	const uint32_t base32 = SM8750_DDR_STATS_OFF / 4u;
	out->magic = rpmh_stats[base32 + 0u];
	out->count = rpmh_stats[base32 + 1u];
	if (out->magic != SM8750_DDR_STATS_MAGIC || out->count > SM8750_DDR_STATS_MAX_MODES) {
		return;
	}
	for (uint32_t i = 0u; i < out->count; i++) {
		const uint32_t off = base32 + 2u + i * 4u;
		out->entries[i].name = rpmh_stats[off + 0u];
		out->entries[i].count = rpmh_stats[off + 1u];
		const uint32_t lo = rpmh_stats[off + 2u];
		const uint32_t hi = rpmh_stats[off + 3u];
		out->entries[i].duration = ((uint64_t)hi << 32) | (uint64_t)lo;
	}
	out->valid = true;
}

static inline void
sm8750_ddr_stats_format_delta(const struct sm8750_ddr_stats_snap *before,
    const struct sm8750_ddr_stats_snap *after, uint32_t n, sm8750_rpmh_line_emit_fn emit, void *ctx)
{
	if (emit == NULL) {
		return;
	}
	char prefix[64];
	size_t pp = sm8750_rpmh_append_str(prefix, sizeof(prefix), 0u, "sm8750-rpmh: suspend ");
	pp = sm8750_rpmh_append_u32(prefix, sizeof(prefix), pp, n);
	(void)sm8750_rpmh_append_str(prefix, sizeof(prefix), pp, " delta ddr-stats: ");

	if (before == NULL || after == NULL || !before->valid || !after->valid) {
		char line[SM8750_PRINTF_LINE_MAX + 1u];
		size_t p = sm8750_rpmh_append_str(line, sizeof(line), 0u, prefix);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, "unavailable (magic=");
		p = sm8750_rpmh_append_hex(line, sizeof(line), p, before ? before->magic : 0u);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, "/");
		p = sm8750_rpmh_append_hex(line, sizeof(line), p, after ? after->magic : 0u);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, " n=");
		p = sm8750_rpmh_append_u32(line, sizeof(line), p, before ? before->count : 0u);
		p = sm8750_rpmh_append_str(line, sizeof(line), p, "/");
		p = sm8750_rpmh_append_u32(line, sizeof(line), p, after ? after->count : 0u);
		(void)sm8750_rpmh_append_str(line, sizeof(line), p, ")");
		emit(ctx, line);
		return;
	}

	struct sm8750_line_packer packer;
	sm8750_line_packer_init_fixed(&packer, prefix, emit, ctx);
	uint32_t emitted = 0u;
	for (uint32_t i = 0u; i < after->count && i < SM8750_DDR_STATS_MAX_MODES; i++) {
		const struct sm8750_ddr_stats_entry *a = &after->entries[i];
		uint32_t b_cnt = 0u;
		uint64_t b_dur = 0ULL;
		for (uint32_t j = 0u; j < before->count && j < SM8750_DDR_STATS_MAX_MODES; j++) {
			if (before->entries[j].name == a->name) {
				b_cnt = before->entries[j].count;
				b_dur = before->entries[j].duration;
				break;
			}
		}
		const uint32_t type = (a->name >> 8) & 0xffu;
		const uint32_t dcnt = a->count - b_cnt;
		const uint64_t ddur = a->duration - b_dur;
		char item[64];
		size_t p = 0u;
		if (type == SM8750_DDR_STATS_TYPE_LPM) {
			const uint32_t lpm = a->name & 0xffu;
			p = sm8750_rpmh_append_str(item, sizeof(item), 0u, "lpm");
			p = sm8750_rpmh_append_hex(item, sizeof(item), p, lpm);
			p = sm8750_rpmh_append_str(item, sizeof(item), p, ":+");
			p = sm8750_rpmh_append_u32(item, sizeof(item), p, dcnt);
		} else if (type == SM8750_DDR_STATS_TYPE_FREQ && (dcnt != 0u || ddur != 0ULL)) {
			const uint32_t mhz = (a->name >> 16) & 0xffffu;
			if (mhz == 0u) {
				continue;
			}
			p = sm8750_rpmh_append_u32(item, sizeof(item), 0u, mhz);
			p = sm8750_rpmh_append_str(item, sizeof(item), p, "MHz:+");
			p = sm8750_rpmh_append_u32(item, sizeof(item), p, dcnt);
		} else {
			continue;
		}
		if (ddur != 0ULL) {
			p = sm8750_rpmh_append_str(item, sizeof(item), p, "/+");
			p = sm8750_rpmh_append_u64(item, sizeof(item), p, ddur);
			(void)sm8750_rpmh_append_str(item, sizeof(item), p, "t");
		}
		sm8750_line_packer_add(&packer, item, " ");
		emitted++;
	}
	if (emitted == 0u) {
		sm8750_line_packer_add(&packer, "none", " ");
	}
	sm8750_line_packer_finish(&packer);
}

#endif /* _ARM64_SM8750_RPMH_H_ */
