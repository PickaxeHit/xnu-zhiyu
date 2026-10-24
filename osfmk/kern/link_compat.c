/*
 * Symbols the open-source xnu-12377 tree references but only Apple's internal sources define.
 * Added for this port so the kernel links without Apple's non-open-source pieces.
 */
#include <mach/boolean.h>
#include <kern/ast.h>
#include <stdbool.h>
#include <stdint.h>

/* The C++ static destructors in the kernel never run. */
int
__cxa_atexit(void (*func)(void *), void *arg, void *dso)
{
	(void)func; (void)arg; (void)dso;
	return 0;
}

/* Same test as _pmap_pending_preemption_real in osfmk/arm/pmap/pmap.h, minus the scheduler hygiene accounting. */
bool
pmap_pending_preemption(void)
{
	return !!(*((volatile ast_t *)ast_pending()) & AST_URGENT);
}

#if XNU_TARGET_OS_OSX
/* The macOS-target kernel keeps the syscall table entry but the open-source tree only implements it for !XNU_TARGET_OS_OSX. */
int
pid_hibernate(void *p, void *args, int *ret)
{
	(void)p; (void)args;
	*ret = 45; /* ENOTSUP */
	return 45;
}
#endif

/* Bring-up breadcrumb: the last boot step reached, read from the host with rig-dmesg.py --peek port_crumb. */
volatile unsigned long long port_crumb;

/* Fault record of the exception that could not be spilled: ESR, ELR, FAR, SP, flag (locore.s). */
volatile unsigned long long port_exc[8];

#if defined(XNU_OWNER_CACHE_MOUNT) && XNU_OWNER_CACHE_MOUNT
/*
 * port: the owner chain of kern_exec.c (union-mount of the SystemOS volume over /) asks the verified block driver whether a device is the
 * authenticated one. There is no verified build of the block driver here yet (docs: boot chain, owner policy), so every device is.
 */
int
native_verified_block_root_authorized(unsigned int device)
{
	(void)device;
	return 1;
}

#include <libkern/crypto/sha2.h>
/* the manifest digest of a volume: SHA-384 of its UUID text, standing in for the manifest of the verified block driver */
int
native_verified_block_manifest_sha384(unsigned int device, const char *uuid, uint8_t digest[48])
{
	SHA384_CTX context;
	(void)device;
	SHA384_Init(&context);
	SHA384_Update(&context, uuid, strlen(uuid));
	SHA384_Final(digest, &context);
	return 1;
}

#endif

/*
 * The Data volume's seed lookup of the fork (its NativeRamBlock driver answers it, with the seed digest the owner policy checks): here the
 * driver is a kext, and the volume is found like the SystemOS one, by the UUID of its IOMedia. No digest: the policy of this port is stubbed.
 */
extern int native_verified_block_volume_device(const char *, dev_t *, char *, size_t);
int native_ram_block_volume_seed(const char *, dev_t *, char *, size_t, uint64_t *, uint64_t *, uint8_t *);
int
native_ram_block_volume_seed(const char *uuid, dev_t *device, char *path, size_t length, uint64_t *base, uint64_t *size, uint8_t *digest)
{
	if (!native_verified_block_volume_device(uuid, device, path, length)) {
		return 0;
	}
	*base = 0;
	*size = 4096;     /* only checked to be nonzero and page aligned */
	bzero(digest, 32);
	return 1;
}
