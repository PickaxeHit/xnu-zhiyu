/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * The panic string kept across the reset (osfmk/arm64/machine_routines.c, erhai-panic-record=<physical address>): written in the
 * panic flow before anything else may hang, the console output from just before the panic added at the panic's reset, both read
 * and cleared by the next macOS boot.
 *
 * DRAM does not keep its bits well through this board's reset: across one, the console ring in the same ramoops region came back
 * with about a third of its 1 bits read as 0 and few 0 bits read as 1. So every odd copy is complemented: a cell decays toward its
 * own level whatever was written, so where a plain copy lost a bit the complemented ones still say what was written, whichever
 * way the cells decay: a bit is lost only when nearly every copy that held it at the decaying level lost it. The next boot decodes
 * each copy (complementing back the odd ones) and takes the majority of each bit; a bit split evenly is undecided. The record's
 * CRC says whether the vote restored it. A canary between the records and the console (half 1 bits, half 0 bits, written at
 * every boot) measures what the reset kept. Plain inline C, so host tests compile the same bytes.
 */
#ifndef ERHAI_PANIC_RECORD_H
#define ERHAI_PANIC_RECORD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ERHAI_PANIC_MAGIC       0x434e4150u     /* "PANC" */
#define ERHAI_PANIC_COPIES      64u
#define ERHAI_PANIC_TEXT        224u

struct erhai_panic_record {
	uint32_t magic;
	uint32_t crc;                   /* CRC-32 (zlib's) of the bytes from cpu on */
	uint32_t cpu;
	uint32_t len;                   /* bytes of text, at most ERHAI_PANIC_TEXT - 1 */
	uint64_t caller;                /* the panic's caller, as the panic log prints it */
	uint64_t slide;                 /* the kernel's slide: caller - slide is the address in the kernel file */
	char text[ERHAI_PANIC_TEXT];    /* "panic(cpu N caller 0x...): " is not repeated: the panic string itself */
};
_Static_assert(sizeof(struct erhai_panic_record) == 256, "one record is 256 bytes");

/* Half 0xff, half 0x00 */
#define ERHAI_PANIC_CANARY_AT      (ERHAI_PANIC_COPIES * 256u)
#define ERHAI_PANIC_CANARY_BYTES   2048u

/* The console output from just before the panic on, after the canary: ERHAI_PANIC_CONSOLE_COPIES copies of this. */
#define ERHAI_PANIC_CONSOLE_MAGIC  0x534e4f43u  /* "CONS" */
#define ERHAI_PANIC_CONSOLE_AT     (ERHAI_PANIC_CANARY_AT + ERHAI_PANIC_CANARY_BYTES)
#define ERHAI_PANIC_CONSOLE_COPIES 16u
#define ERHAI_PANIC_CONSOLE_BYTES  6912u
#define ERHAI_PANIC_CONSOLE_BEFORE 1024u        /* bytes of console kept from before the panic began */
struct erhai_panic_console {
	uint32_t magic;
	uint32_t len;                   /* bytes of data, oldest first */
	uint8_t data[ERHAI_PANIC_CONSOLE_BYTES - 8];
};
_Static_assert(sizeof(struct erhai_panic_console) == ERHAI_PANIC_CONSOLE_BYTES, "one console copy");
#define ERHAI_PANIC_AREA        (ERHAI_PANIC_CONSOLE_AT + ERHAI_PANIC_CONSOLE_COPIES * ERHAI_PANIC_CONSOLE_BYTES)
/* Linux's ramoops dmesg zone 1 past the first 0x100 bytes, where its header is (board.toml [reset] panic_record_offset). */
_Static_assert(ERHAI_PANIC_AREA <= 0x20000u - 0x100u, "the area fits the zone");

/* What copy C holds of byte B: odd copies are complemented. */
static inline uint8_t
erhai_panic_encode(unsigned c, uint8_t b)
{
	return (uint8_t)((c & 1u) ? ~b : b);
}

/* OUT as N bytes voted bit by bit from NCOPIES copies STRIDE bytes apart, each decoded first (the majority; a bit split evenly
 * reads 0). Returns the bits split evenly. */
static inline uint32_t
erhai_panic_vote(const volatile uint8_t *copies, size_t stride, unsigned ncopies, size_t n, uint8_t *out)
{
	uint32_t undecided = 0;
	for (size_t i = 0; i < n; i++) {
		unsigned ones[8] = {0};
		for (unsigned c = 0; c < ncopies; c++) {
			const uint8_t byte = erhai_panic_encode(c, copies[c * stride + i]);
			for (int b = 0; b < 8; b++) {
				ones[b] += (byte >> b) & 1u;
			}
		}
		uint8_t byte = 0;
		for (int b = 0; b < 8; b++) {
			byte |= (uint8_t)((ones[b] * 2 > ncopies) << b);
			undecided += ones[b] * 2 == ncopies;
		}
		out[i] = byte;
	}
	return undecided;
}

/* The 1 bits in N bytes. */
static inline uint32_t
erhai_panic_ones(const volatile uint8_t *p, size_t n)
{
	uint32_t ones = 0;
	for (size_t i = 0; i < n; i++) {
		ones += (uint32_t)__builtin_popcount(p[i]);
	}
	return ones;
}

/* What the reset kept, from the canary and the cleared copies the previous boot left: the 1 bits still 1 and the 0 bits that read
 * 1 now, each of their count; and the 1 bits the plain and the complemented record copies hold. */
struct erhai_panic_retention {
	uint32_t ones_kept, ones;
	uint32_t zeros_set, zeros;
	uint32_t plain_ones, complement_ones, copy_bits;
};

static inline void
erhai_panic_retention(const volatile uint8_t *area, struct erhai_panic_retention *r)
{
	const volatile uint8_t *canary = area + ERHAI_PANIC_CANARY_AT;
	r->ones = r->zeros = ERHAI_PANIC_CANARY_BYTES / 2 * 8;
	r->ones_kept = erhai_panic_ones(canary, ERHAI_PANIC_CANARY_BYTES / 2);
	r->zeros_set = erhai_panic_ones(canary + ERHAI_PANIC_CANARY_BYTES / 2, ERHAI_PANIC_CANARY_BYTES / 2);
	r->plain_ones = r->complement_ones = 0;
	for (unsigned c = 0; c < ERHAI_PANIC_COPIES; c++) {
		const uint32_t ones = erhai_panic_ones(area + c * 256u, 256u);
		if (c & 1u) {
			r->complement_ones += ones;
		} else {
			r->plain_ones += ones;
		}
	}
	r->copy_bits = ERHAI_PANIC_COPIES / 2 * 256u * 8;
}

static inline uint32_t
erhai_panic_crc32(const uint8_t *p, size_t n)
{
	uint32_t crc = 0xffffffffu;
	for (size_t i = 0; i < n; i++) {
		crc ^= p[i];
		for (int b = 0; b < 8; b++) {
			crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
		}
	}
	return ~crc;
}

/* REC ready to write: TEXT (LEN bytes, cut to fit and NUL-terminated), the fields and the CRC. */
static inline void
erhai_panic_record_fill(struct erhai_panic_record *rec, uint32_t cpu, uint64_t caller, uint64_t slide, const char *text, size_t len)
{
	uint8_t *raw = (uint8_t *)rec;
	for (size_t i = 0; i < sizeof(*rec); i++) {
		raw[i] = 0;
	}
	len = len < ERHAI_PANIC_TEXT - 1 ? len : ERHAI_PANIC_TEXT - 1;
	for (size_t i = 0; i < len; i++) {
		rec->text[i] = text[i];
	}
	rec->magic = ERHAI_PANIC_MAGIC;
	rec->cpu = cpu;
	rec->len = (uint32_t)len;
	rec->caller = caller;
	rec->slide = slide;
	rec->crc = erhai_panic_crc32(raw + 8, sizeof(*rec) - 8);
}

/* REC's copies into AREA: an all-zero REC is what the boot leaves, which reads as no record. */
static inline void
erhai_panic_record_store(volatile uint8_t *area, const struct erhai_panic_record *rec)
{
	const uint8_t *raw = (const uint8_t *)rec;
	for (unsigned c = 0; c < ERHAI_PANIC_COPIES; c++) {
		for (size_t i = 0; i < sizeof(*rec); i++) {
			area[c * sizeof(*rec) + i] = erhai_panic_encode(c, raw[i]);
		}
	}
}

/*
 * The record as the copies in AREA vote it; *UNDECIDED counts the bits split evenly. Returns whether it is a record (the magic)
 * the vote restored (the CRC).
 */
static inline bool
erhai_panic_record_vote(const volatile uint8_t *area, struct erhai_panic_record *rec, uint32_t *undecided)
{
	uint8_t *raw = (uint8_t *)rec;
	*undecided = erhai_panic_vote(area, sizeof(*rec), ERHAI_PANIC_COPIES, sizeof(*rec), raw);
	const bool intact = rec->magic == ERHAI_PANIC_MAGIC && rec->crc == erhai_panic_crc32(raw + 8, sizeof(*rec) - 8);
	rec->text[ERHAI_PANIC_TEXT - 1] = 0;   /* a damaged record still reads as a string */
	if (rec->len >= ERHAI_PANIC_TEXT) {
		rec->len = ERHAI_PANIC_TEXT - 1;
	}
	return intact;
}

#endif /* ERHAI_PANIC_RECORD_H */
