/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef _BSD_KERN_K27_FD_CLOFORK_H_
#define _BSD_KERN_K27_FD_CLOFORK_H_

static inline int
k27_fd_clofork_enforced(unsigned int guard_attrs, int dtype)
{
	/*
	 * xnu-12377 fdt_fork() asserts ofp->fp_guard_attrs == 0 for every fd
	 * inherited across fork(), and guarded_open_np() sets FP_CLOFORK even
	 * when GUARD_CLOSE is absent. Kernel-forced non-inheritable fd types
	 * likewise rely on FP_CLOFORK staying set across F_SETFD.
	 */
	if (guard_attrs != 0) {
		return 1;
	}
	switch (dtype) {
	case DTYPE_KQUEUE:
	case DTYPE_NETPOLICY:
	case DTYPE_CHANNEL:
	case DTYPE_NEXUS:
		return 1;
	default:
		return 0;
	}
}

static inline unsigned int
k27_fd_apply_setfd_clofork(unsigned int fp_flags, unsigned int arg,
    unsigned int guard_attrs, int dtype)
{
	if (arg & FD_CLOFORK) {
		return fp_flags | FP_CLOFORK;
	}
	if (!k27_fd_clofork_enforced(guard_attrs, dtype)) {
		return fp_flags & ~(unsigned int)FP_CLOFORK;
	}
	return fp_flags;
}

#endif /* !_BSD_KERN_K27_FD_CLOFORK_H_ */
