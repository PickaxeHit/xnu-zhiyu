/*
 * Copyright (c) 2000-2007 Apple Inc. All rights reserved.
 */
#include <pexpert/pexpert.h>
#include <pexpert/boot.h>
#include <pexpert/device_tree.h>
#include "erhai_bootargs_policy.h"

char *PE_boot_args_bootloader(void);
size_t PE_boot_args_clip(char *buf, size_t size);
void PE_boot_args_extend(void);
void PE_boot_args_report(void);

/*
 * k27 0066: the boot-args beyond DarwinBoot's 1023 bytes. PE_boot_args_extend() (PE_init_platform, right after the device tree is
 * set up, before any tunable or kext reads an argument) appends /chosen/erhai-boot-args (or /chosen/erhai-boot-args-NAME for the
 * line's erhai-boot-args=NAME; erhai-boot-args=0: none) to a copy of the line; PE_boot_args() then returns the copy, so every
 * PE_parse_boot_argn() sees both. Without the property (and without the selector) nothing changes. The copy lives next to
 * arm_init's const_boot_args, written as early as it is.
 */
#ifndef __BUILDING_XNU_LIBRARY__
#define ERHAI_BOOT_ARGS_ATTR __attribute__((section("__DATA, __const")))
#else
#define ERHAI_BOOT_ARGS_ATTR
#endif

static char erhai_boot_args[ERHAI_BOOT_ARGS_SIZE] ERHAI_BOOT_ARGS_ATTR;
static struct {
	int      done;
	int      status;
	uint32_t prop_bytes;
	uint32_t tail_len;
	uint32_t total_len;
	uint32_t line_len;
	char     name[ERHAI_BOOT_ARGS_NAME_SIZE];
} erhai_boot_args_state ERHAI_BOOT_ARGS_ATTR;

char *
PE_boot_args(
	void)
{
	if (erhai_boot_args[0] != '\0') {
		return erhai_boot_args;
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
	return erhai_bootargs_clip(buf, size, PE_boot_args());
}

void
PE_boot_args_extend(void)
{
	char selector[ERHAI_BOOT_ARGS_NAME_SIZE];
	DTEntry chosen;
	void const *value;
	unsigned int size;
	boolean_t have_selector;
	size_t tail = 0, total = 0, n = 0;
	const char *line = PE_boot_args_bootloader();

	if (erhai_boot_args_state.done) {
		return;
	}
	erhai_boot_args_state.done = 1;
	while (n + 1 < BOOT_LINE_LENGTH && line[n] != '\0') {
		n++;
	}
	erhai_boot_args_state.line_len = (uint32_t)n;
	have_selector = PE_parse_boot_arg_str(ERHAI_BOOT_ARGS_PROP, selector, sizeof(selector));
	erhai_boot_args_state.status = erhai_bootargs_property(have_selector ? selector : NULL, erhai_boot_args_state.name);
	if (erhai_boot_args_state.status != 0) {
		return;
	}
	if (SecureDTLookupEntry(NULL, "/chosen", &chosen) != kSuccess ||
	    SecureDTGetProperty(chosen, erhai_boot_args_state.name, &value, &size) != kSuccess) {
		erhai_boot_args_state.status = have_selector ? SM8750_BA_MISSING : SM8750_BA_NONE;
		return;
	}
	erhai_boot_args_state.prop_bytes = size;
	erhai_boot_args_state.status = erhai_bootargs_merge(erhai_boot_args, sizeof(erhai_boot_args), line, BOOT_LINE_LENGTH,
	    (const unsigned char *)value, size, &tail, &total);
	erhai_boot_args_state.tail_len = (uint32_t)tail;
	erhai_boot_args_state.total_len = (uint32_t)total;
}

/* One console line about it, once the console is up (PE_init_platform(TRUE)); nothing for a boot without the property. */
void
PE_boot_args_report(void)
{
	static int reported;
	const char *name = erhai_boot_args_state.name;
	unsigned int prop = erhai_boot_args_state.prop_bytes, tail = erhai_boot_args_state.tail_len;
	unsigned int total = erhai_boot_args_state.total_len, line = erhai_boot_args_state.line_len;

	if (reported || !erhai_boot_args_state.done) {
		return;
	}
	reported = 1;
	switch (erhai_boot_args_state.status) {
	case SM8750_BA_APPENDED:
		printf("erhai-boot-args: /chosen/%s (%u bytes): %u bytes appended, boot-args %u bytes (line %u)\n", name, prop, tail, total, line);
		break;
	case SM8750_BA_OFF:
		printf("erhai-boot-args: off (erhai-boot-args=0), boot-args %u bytes\n", line);
		break;
	case SM8750_BA_BAD_SET:
		printf("erhai-boot-args: the set the line names is not 1-%d of A-Z a-z 0-9 . _ -: nothing appended\n", ERHAI_BOOT_ARGS_SET_MAX);
		break;
	case SM8750_BA_MISSING:
		printf("erhai-boot-args: no /chosen/%s in the device tree: nothing appended, boot-args %u bytes\n", name, line);
		break;
	case SM8750_BA_EMPTY:
		printf("erhai-boot-args: /chosen/%s (%u bytes) holds no argument: nothing appended\n", name, prop);
		break;
	case SM8750_BA_BAD_CHAR:
		printf("erhai-boot-args: /chosen/%s (%u bytes) has a byte outside printable ASCII: nothing appended\n", name, prop);
		break;
	case SM8750_BA_TOO_LONG:
		printf("erhai-boot-args: /chosen/%s (%u bytes): %u bytes do not fit after the %u-byte line (%u of %u): nothing appended\n",
		    name, prop, tail, line, total, ERHAI_BOOT_ARGS_SIZE - 1);
		break;
	default:
		break;
	}
}
