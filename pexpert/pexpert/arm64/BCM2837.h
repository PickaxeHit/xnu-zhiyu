/*
 * Copyright (c) 2016 Apple Inc. All rights reserved.
 */

#ifndef _PEXPERT_ARM_BCM2837_H
#define _PEXPERT_ARM_BCM2837_H

#define NO_MONITOR 1
#define NO_ECORE 1

#define BCM2837
/* arm64e kernel (XNU_ARCH=arm64e): the 26.5 kexts are arm64e, so the kernel signs and authenticates pointers too */
#define CPU_HAS_APPLE_PAC 1
#if defined(__arm64e__)
#define HAS_APPLE_PAC 1
#endif
#define BCM2837_BRINGUP

/* XNU_VM_GUEST_TLB (k27/build-kernel27.sh): a guest of a hypervisor that does not flush a CPU's TLB when another vCPU of the VM
 * comes to run there (Gunyah on the piano: the vCPUs are host threads the host migrates). No correctness may rest on core-local
 * TLB invalidation then: 16-bit ASIDs, one per address space and broadcast-flushed before reuse (with 8-bit ones address spaces
 * share an ASID, told apart by per-CPU bookkeeping and core-local flushes: processes read each other's pages after a migration),
 * and non-global shared-region mappings (pmap.c), whose global entries were also only flushed core-locally. */
#ifndef XNU_VM_GUEST_TLB
#define XNU_VM_GUEST_TLB 1   /* the piano's k27 is only ever such a guest; here, so assembly (TCR_EL1.AS) agrees with C */
#endif
#if XNU_VM_GUEST_TLB
#define HAS_16BIT_ASID 1
#endif
#define ARM_ARCH_TIMER

#define __ARM_ARCH__              8
#define __ARM_VMSA__              8
#define __ARM_VFP__               4
#define __ARM_COHERENT_CACHE__    1
#define __ARM_DEBUG__             7
#define __ARM64_PMAP_SUBPAGE_L1__ 1
/*
 * k27 0075: per-pmap page-table attributes (osfmk/arm/pmap): every user pmap takes the 4 KiB, level-0-rooted, 47-bit geometry
 * (pmap_pt_attr_4k_u47, T0SZ_HW 17) while the kernel pmap keeps the native 39-bit level-1 one; sm8750-uva47=0 gives users the native
 * one again behind 0010's shim. The configuration stock XNU runs 4 KiB Rosetta pmaps with on 16 KiB kernels.
 */
#define ARM_PARAMETERIZED_PMAP    1

/* Explicit native ARMv8.1+ bring-up; the original A53 target has no PAN. */
#if defined(XNU_NATIVE_PAN) && XNU_NATIVE_PAN
#define __ARM_PAN_AVAILABLE__      1
#endif

#ifndef ASSEMBLER


/* UniXNU virt boards: PL011 named uart0 under arm-io (QEMU virt, crosvm SBSA UART). */
#define PL011_UART
#define PI3_BREAK                               asm volatile("brk #0");

#define BCM2837_GPFSEL0_V               (pi3_gpio_base_vaddr + 0x0)
#define BCM2837_GPSET0_V                (pi3_gpio_base_vaddr + 0x1C)
#define BCM2837_GPCLR0_V                (pi3_gpio_base_vaddr + 0x28)
#define BCM2837_GPPUD_V                 (pi3_gpio_base_vaddr + 0x94)
#define BCM2837_GPPUDCLK0_V             (pi3_gpio_base_vaddr + 0x98)

#define BCM2837_FSEL_INPUT              0x0
#define BCM2837_FSEL_OUTPUT             0x1
#define BCM2837_FSEL_ALT0               0x4
#define BCM2837_FSEL_ALT1               0x5
#define BCM2837_FSEL_ALT2               0x6
#define BCM2837_FSEL_ALT3               0x7
#define BCM2837_FSEL_ALT4               0x3
#define BCM2837_FSEL_ALT5               0x2

#define BCM2837_FSEL_NFUNCS             54
#define BCM2837_FSEL_REG(func)          (BCM2837_GPFSEL0_V + (4 * ((func) / 10)))
#define BCM2837_FSEL_OFFS(func)         (((func) % 10) * 3)
#define BCM2837_FSEL_MASK(func)         (0x7 << BCM2837_FSEL_OFFS(func))

#define BCM2837_AUX_ENABLES_V           (pi3_aux_base_vaddr + 0x4)
#define BCM2837_AUX_MU_IO_REG_V         (pi3_aux_base_vaddr + 0x40)
#define BCM2837_AUX_MU_IER_REG_V        (pi3_aux_base_vaddr + 0x44)
#define BCM2837_AUX_MU_IIR_REG_V        (pi3_aux_base_vaddr + 0x48)
#define BCM2837_AUX_MU_LCR_REG_V        (pi3_aux_base_vaddr + 0x4C)
#define BCM2837_AUX_MU_MCR_REG_V        (pi3_aux_base_vaddr + 0x50)
#define BCM2837_AUX_MU_LSR_REG_V        (pi3_aux_base_vaddr + 0x54)
#define BCM2837_AUX_MU_MSR_REG_V        (pi3_aux_base_vaddr + 0x58)
#define BCM2837_AUX_MU_SCRATCH_V        (pi3_aux_base_vaddr + 0x5C)
#define BCM2837_AUX_MU_CNTL_REG_V       (pi3_aux_base_vaddr + 0x60)
#define BCM2837_AUX_MU_STAT_REG_V       (pi3_aux_base_vaddr + 0x64)
#define BCM2837_AUX_MU_BAUD_REG_V       (pi3_aux_base_vaddr + 0x68)
#define BCM2837_PUT32(addr, value) do { *((volatile uint32_t *) addr) = value; } while(0)
#define BCM2837_GET32(addr) *((volatile uint32_t *) addr)

#define PLATFORM_PANIC_LOG_PADDR        0x3c0fc000
#define PLATFORM_PANIC_LOG_SIZE         16384        // 16kb
#endif /* ! ASSEMBLER */

#endif /* ! _PEXPERT_ARM_BCM2837_H */
