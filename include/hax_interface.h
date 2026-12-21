/*
 * Copyright (c) 2011 Intel Corporation
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *   1. Redistributions of source code must retain the above copyright notice,
 *      this list of conditions and the following disclaimer.
 *
 *   2. Redistributions in binary form must reproduce the above copyright
 *      notice, this list of conditions and the following disclaimer in the
 *      documentation and/or other materials provided with the distribution.
 *
 *   3. Neither the name of the copyright holder nor the names of its
 *      contributors may be used to endorse or promote products derived from
 *      this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef HAX_INTERFACE_H_
#define HAX_INTERFACE_H_

/*
 * The interface to QEMU, notice:
 * 1) not include any file other than top level include
 * 2) will be shared by QEMU and kernel
 */

#include "hax_types.h"

#ifdef HAX_PLATFORM_DARWIN
#include "darwin/hax_interface_mac.h"
#endif
#ifdef HAX_PLATFORM_LINUX
#include "linux/hax_interface_linux.h"
#endif
#ifdef HAX_PLATFORM_NETBSD
#include "netbsd/hax_interface_netbsd.h"
#endif
#ifdef HAX_PLATFORM_WINDOWS
#include "windows/hax_interface_windows.h"
#endif

#include "vcpu_state.h"

struct vmx_msr {
    uint64_t entry;
    uint64_t value;
} PACKED;

/* fx_layout has 3 formats table 3-56, 512bytes */
struct fx_layout {
    uint16_t  fcw;
    uint16_t  fsw;
    uint8_t   ftw;
    uint8_t   res1;
    uint16_t  fop;
    union {
        struct {
            uint32_t  fip;
            uint16_t  fcs;
            uint16_t  res2;
        };
        uint64_t  fpu_ip;
    };
    union {
        struct {
            uint32_t  fdp;
            uint16_t  fds;
            uint16_t  res3;
        };
        uint64_t  fpu_dp;
    };
    uint32_t  mxcsr;
    uint32_t  mxcsr_mask;
    uint8_t   st_mm[8][16];
    uint8_t   mmx_1[8][16];
    uint8_t   mmx_2[8][16];
    uint8_t   pad[96];
} ALIGNED(16);

/*
 * TODO: Fixed array is stupid, but it makes Mac support a bit easier, since we
 * can avoid the memory map or copyin staff. We need to fix it in future.
 */

#define HAX_MAX_MSR_ARRAY 0x20
struct hax_msr_data {
    uint16_t nr_msr;
    uint16_t done;
    uint16_t pad[2];
    struct vmx_msr entries[HAX_MAX_MSR_ARRAY];
} PACKED;

#define HAX_IO_OUT 0
#define HAX_IO_IN  1

/* The area to communicate with device model */
struct hax_tunnel {
    uint32_t _exit_reason;
    uint32_t pad0;
    uint32_t _exit_status;
    uint32_t user_event_pending;
    int ready_for_interrupt_injection;
    int request_interrupt_window;

    union {
        struct {
            uint8_t _direction;
            uint8_t _df;
            uint16_t _size;
            uint16_t _port;
            uint16_t _count;
            /* Followed owned by HAXM, QEMU should not touch them */
            /* bit 1 is 1 means string io */
            uint8_t _flags;
            uint8_t _pad0;
            uint16_t _pad1;
            uint32_t _pad2;
            hax_vaddr_t _vaddr;
        } io;
        struct {
            hax_paddr_t gla;
        } mmio;
        struct {
            hax_paddr_t gpa;
#define HAX_PAGEFAULT_ACC_R  (1 << 0)
#define HAX_PAGEFAULT_ACC_W  (1 << 1)
#define HAX_PAGEFAULT_ACC_X  (1 << 2)
#define HAX_PAGEFAULT_PERM_R (1 << 4)
#define HAX_PAGEFAULT_PERM_W (1 << 5)
#define HAX_PAGEFAULT_PERM_X (1 << 6)
            uint32_t flags;
            uint32_t reserved1;
            uint64_t reserved2;
        } pagefault;
        struct {
            hax_paddr_t dummy;
        } state;
        struct {
            uint64_t rip;
            uint64_t dr6;
            uint64_t dr7;
        } debug;
        struct {
            uint32_t exit_intr_info;
            uint32_t exit_exception_error_code;
        } nmi;
    };
    uint64_t apic_base;
    /* HAX_CAP_MMIO_DONE_EXIT: set by user space when it has serviced a
     * HAX_EXIT_FAST_MMIO.  Once the in-kernel emulator has finished that
     * instruction on the next run, the run returns HAX_EXIT_MMIO_DONE with
     * the post-instruction state instead of entering the guest (so user space
     * can continue the guest itself).  Cleared by the kernel. */
    uint32_t mmio_done_exit;
    uint32_t pad1;
} PACKED;

struct hax_fastmmio {
    hax_paddr_t gpa;
    union {
        uint64_t value;
        hax_paddr_t gpa2;  /* since API v4 */
    };
    uint8_t size;
    uint8_t direction;
    uint16_t reg_index;  /* obsolete */
    uint32_t pad0;
    uint64_t _cr0;
    uint64_t _cr2;
    uint64_t _cr3;
    uint64_t _cr4;
} PACKED;

struct hax_coalesced_mmio {
    uint32_t size;
    struct hax_fastmmio mmio[0x1000];
} PACKED;

/* HAX_EXIT_STRING_MMIO descriptor.  A whole REP MOVS/STOS whose destination is
 * an MMIO (FAULTISMMIO) page is batched into ONE exit by the in-kernel emulator
 * instead of faulting once per element.  The kernel has
 * already advanced RIP, RDI/RSI and zeroed RCX before exiting, so the resume is
 * unconditional (no SET_REGS round trip needed). */
#define HAX_STRING_STOS 0
#define HAX_STRING_MOVS 1
struct hax_string_mmio {
    uint8_t  op;        // HAX_STRING_STOS / HAX_STRING_MOVS
    uint8_t  size;      // element size: 1, 2 or 4
    uint8_t  df;        // 0 = forward, 1 = backward (DF set)
    uint8_t  pad;
    uint32_t count;     // element count (original RCX)
    uint64_t dst_gpa;   // first destination GPA (ES:DI)
    uint64_t src_gpa;   // first source GPA (DS:SI) -- MOVS only
    uint64_t value;     // fill value AL/AX/EAX -- STOS only
} PACKED;
struct hax_module_version {
    uint32_t compat_version;
    uint32_t cur_version;
} PACKED;

#define HAX_CAP_STATUS_WORKING     (1 << 0)
#define HAX_CAP_MEMQUOTA           (1 << 1)
#define HAX_CAP_WORKSTATUS_MASK    0x01

#define HAX_CAP_FAILREASON_VT      (1 << 0)
#define HAX_CAP_FAILREASON_NX      (1 << 1)

#define HAX_CAP_EPT                (1 << 0)
#define HAX_CAP_FASTMMIO           (1 << 1)
#define HAX_CAP_UG                 (1 << 2)
#define HAX_CAP_64BIT_RAMBLOCK     (1 << 3)
#define HAX_CAP_64BIT_SETRAM       (1 << 4)
#define HAX_CAP_TUNNEL_PAGE        (1 << 5)
#define HAX_CAP_RAM_PROTECTION     (1 << 6)
#define HAX_CAP_DEBUG              (1 << 7)
#define HAX_CAP_COALESCED          (1 << 9)
// (bit 8 left reserved.)  The driver correctly handles the SET_RAM
// HAX_RAM_INFO_FAULTISMMIO flag (translates it to the internal
// HAX_MEMSLOT_FAULTISMMIO bit).  Drivers without this fix mis-decode
// FAULTISMMIO as INVALIDUVA -> NULL block -> kernel crash, so user mode MUST
// check this bit before using FAULTISMMIO.
#define HAX_CAP_RAM_FAULTISMMIO    (1 << 10)
// hax_tunnel.mmio_done_exit / HAX_EXIT_MMIO_DONE are supported.
#define HAX_CAP_MMIO_DONE_EXIT     (1 << 11)

struct hax_capabilityinfo {
    /*
     * bit 0: 1 - working, 0 - not working, possibly because NT/NX disabled
     * bit 1: 1 - memory limitation working, 0 - no memory limitation
     */
    uint16_t wstatus;
    /*
     * valid when not working
     * bit0: VT not enabeld
     * bit1: NX not enabled
     */
    /*
     * valid when working
     * bit0: EPT enabled
     * bit1: fastMMIO
     */
    uint16_t winfo;
    uint32_t win_refcount;
    uint64_t mem_quota;
} PACKED;

struct hax_tunnel_info {
    uint64_t va;
    uint64_t io_va;
    uint16_t size;
    uint16_t pad[3];
} PACKED;

struct hax_set_memlimit {
    uint8_t enable_memlimit;
    uint8_t pad[7];
    uint64_t memory_limit;
} PACKED;

struct hax_alloc_ram_info {
    uint32_t size;
    uint32_t pad;
    uint64_t va;
} PACKED;

struct hax_ramblock_info {
    uint64_t start_va;
    uint64_t size;
    uint64_t reserved;
} PACKED;

#define HAX_RAM_INFO_ROM     0x01  // read-only
#define HAX_RAM_INFO_INVALID 0x80  // unmapped, usually used for MMIO
#define HAX_RAM_INFO_COALESCED 0x20 // Coalesce writes to this memory block
#define HAX_RAM_INFO_FAULTISMMIO 0x10 // Handle fault on this page as MMIO request

struct hax_set_ram_info {
    uint64_t pa_start;
    uint32_t size;
    uint8_t flags;
    uint8_t pad[3];
    uint64_t va;
} PACKED;

/* HAX_VM_IOCTL_QUERY_DIRTY: read-and-clear the EPT dirty bits for a GPA range
 * (e.g. VRAM at A0000) so the userspace video sync only re-scans pages the guest
 * actually wrote.  Input is this struct; output (same METHOD_BUFFERED buffer) is
 * the dirty bitmap: npages bits, 1 bit/page LSB-first, (npages+7)/8 bytes. */
struct hax_dirty_query {
    uint64_t gpa_start;   /* 4K-aligned start of the range */
    uint32_t npages;      /* number of 4K pages to query   */
    uint32_t pad;
} PACKED;

struct hax_set_ram_info2 {
    uint64_t pa_start;
    uint64_t size;
    uint64_t va;
    uint32_t flags;
    uint32_t reserved1;
    uint64_t reserved2;
} PACKED;

// No access (R/W/X) is allowed
#define HAX_RAM_PERM_NONE 0x0
// All accesses (R/W/X) are allowed
#define HAX_RAM_PERM_RWX  0x7
#define HAX_RAM_PERM_MASK 0x7
struct hax_protect_ram_info {
    uint64_t pa_start;
    uint64_t size;
    uint32_t flags;
    uint32_t reserved;
} PACKED;

/* This interface is support only after API version 2 */
struct hax_qemu_version {
    /* Current API version in QEMU*/
    uint32_t cur_version;
    /* The least API version supported by QEMU */
    uint32_t least_version;
} PACKED;

#define HAX_DEBUG_ENABLE     (1 << 0)
#define HAX_DEBUG_STEP       (1 << 1)
#define HAX_DEBUG_USE_SW_BP  (1 << 2)
#define HAX_DEBUG_USE_HW_BP  (1 << 3)
#define HAX_DEBUG_MONSTEP    (1 << 4) // Monitor trap flag stepping

struct hax_debug_t {
    uint32_t control;
    uint32_t reserved;
    uint64_t dr[8];
} PACKED;

#endif  // HAX_INTERFACE_H_
