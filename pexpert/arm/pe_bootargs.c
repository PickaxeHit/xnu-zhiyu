/*
 * Copyright (c) 2000-2007 Apple Inc. All rights reserved.
 */
#include <pexpert/pexpert.h>
#include <pexpert/boot.h>
#include <pexpert/device_tree.h>
#include "zhiyu_bootargs_policy.h"

char *PE_boot_args_bootloader(void);
size_t PE_boot_args_clip(char *buf, size_t size);
void PE_boot_args_extend(void);
void PE_boot_args_report(void);

/*
 * k27 0066: the boot-args beyond DarwinBoot's 1023 bytes. PE_boot_args_extend() (PE_init_platform, right after the device tree is
 * set up, before any tunable or kext reads an argument) appends /chosen/zhiyu-boot-args (or /chosen/zhiyu-boot-args-NAME for the
 * line's zhiyu-boot-args=NAME; zhiyu-boot-args=0: none) to a copy of the line; PE_boot_args() then returns the copy, so every
 * PE_parse_boot_argn() sees both. Without the property (and without the selector) nothing changes. The copy lives next to
 * arm_init's const_boot_args, written as early as it is.
 */
#ifndef __BUILDING_XNU_LIBRARY__
#define ZHIYU_BOOT_ARGS_ATTR __attribute__((section("__DATA, __const")))
#else
#define ZHIYU_BOOT_ARGS_ATTR
#endif

static char zhiyu_boot_args[ZHIYU_BOOT_ARGS_SIZE] ZHIYU_BOOT_ARGS_ATTR;
static struct {
	int      done;
	int      status;
	uint32_t prop_bytes;
	uint32_t tail_len;
	uint32_t total_len;
	uint32_t line_len;
	char     name[ZHIYU_BOOT_ARGS_NAME_SIZE];
} zhiyu_boot_args_state ZHIYU_BOOT_ARGS_ATTR;

char *
PE_boot_args(
	void)
{
	if (zhiyu_boot_args[0] != '\0') {
		return zhiyu_boot_args;
	}
	return (char *)((boot_args *)PE_state.bootArgs)->CommandLine;
}

/* The line DarwinBoot passed, without the ADT's tail (kern.bootargs' and the stackshot's fixed-size copies take it clipped). */
char *
PE_boot_args_bootloader(void)
{
	return (char *)((boot_args *)PE_state.bootArgs)->CommandLine;
}

/* kern.bootargs: the merged line, cut after its last whole argument that fits SIZE - 1 bytes. */
size_t
PE_boot_args_clip(char *buf, size_t size)
{
	return zhiyu_bootargs_clip(buf, size, PE_boot_args());
}

void
PE_boot_args_extend(void)
{
	char selector[ZHIYU_BOOT_ARGS_NAME_SIZE];
	DTEntry chosen;
	void const *value;
	unsigned int size;
	boolean_t have_selector;
	size_t tail = 0, total = 0, n = 0;
	const char *line = PE_boot_args_bootloader();

	if (zhiyu_boot_args_state.done) {
		return;
	}
	zhiyu_boot_args_state.done = 1;
	while (n + 1 < BOOT_LINE_LENGTH && line[n] != '\0') {
		n++;
	}
	zhiyu_boot_args_state.line_len = (uint32_t)n;
	have_selector = PE_parse_boot_arg_str(ZHIYU_BOOT_ARGS_PROP, selector, sizeof(selector));
	zhiyu_boot_args_state.status = zhiyu_bootargs_property(have_selector ? selector : NULL, zhiyu_boot_args_state.name);
	if (zhiyu_boot_args_state.status != 0) {
		return;
	}
	if (SecureDTLookupEntry(NULL, "/chosen", &chosen) != kSuccess ||
	    SecureDTGetProperty(chosen, zhiyu_boot_args_state.name, &value, &size) != kSuccess) {
		zhiyu_boot_args_state.status = have_selector ? SM8750_BA_MISSING : SM8750_BA_NONE;
		return;
	}
	zhiyu_boot_args_state.prop_bytes = size;
	zhiyu_boot_args_state.status = zhiyu_bootargs_merge(zhiyu_boot_args, sizeof(zhiyu_boot_args), line, BOOT_LINE_LENGTH,
	    (const unsigned char *)value, size, &tail, &total);
	zhiyu_boot_args_state.tail_len = (uint32_t)tail;
	zhiyu_boot_args_state.total_len = (uint32_t)total;
}

/* One console line about it, once the console is up (PE_init_platform(TRUE)); nothing for a boot without the property. */
void
PE_boot_args_report(void)
{
	static int reported;
	const char *name = zhiyu_boot_args_state.name;
	unsigned int prop = zhiyu_boot_args_state.prop_bytes, tail = zhiyu_boot_args_state.tail_len;
	unsigned int total = zhiyu_boot_args_state.total_len, line = zhiyu_boot_args_state.line_len;

	if (reported || !zhiyu_boot_args_state.done) {
		return;
	}
	reported = 1;
	switch (zhiyu_boot_args_state.status) {
	case SM8750_BA_APPENDED:
		printf("zhiyu-boot-args: /chosen/%s (%u bytes): %u bytes appended, boot-args %u bytes (line %u)\n", name, prop, tail, total, line);
		break;
	case SM8750_BA_OFF:
		printf("zhiyu-boot-args: off (zhiyu-boot-args=0), boot-args %u bytes\n", line);
		break;
	case SM8750_BA_BAD_SET:
		printf("zhiyu-boot-args: the set the line names is not 1-%d of A-Z a-z 0-9 . _ -: nothing appended\n", ZHIYU_BOOT_ARGS_SET_MAX);
		break;
	case SM8750_BA_MISSING:
		printf("zhiyu-boot-args: no /chosen/%s in the device tree: nothing appended, boot-args %u bytes\n", name, line);
		break;
	case SM8750_BA_EMPTY:
		printf("zhiyu-boot-args: /chosen/%s (%u bytes) holds no argument: nothing appended\n", name, prop);
		break;
	case SM8750_BA_BAD_CHAR:
		printf("zhiyu-boot-args: /chosen/%s (%u bytes) has a byte outside printable ASCII: nothing appended\n", name, prop);
		break;
	case SM8750_BA_TOO_LONG:
		printf("zhiyu-boot-args: /chosen/%s (%u bytes): %u bytes do not fit after the %u-byte line (%u of %u): nothing appended\n",
		    name, prop, tail, line, total, ZHIYU_BOOT_ARGS_SIZE - 1);
		break;
	default:
		break;
	}
}
