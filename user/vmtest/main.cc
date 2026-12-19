// AMD SVM + NPT + AMD-Vi IOMMU userspace VMM prototype self-test
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/ring.h"
#include "abi/vm.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "common/ring_client.h"
#include "common/shm_map.h"

namespace {

int32_t vm_op(abi::IoRing& ring, int32_t vm_fd, abi::VmOp op, void* ptr = nullptr, uint64_t aux0 = 0) {
    abi::Sqe s = usr::make_sqe(abi::OpCode::kVm, vm_fd >= 0 ? static_cast<uint32_t>(vm_fd) : 0u,
                               reinterpret_cast<uintptr_t>(ptr), 0, static_cast<uint32_t>(op), 300);
    s.aux[0] = aux0;
    return usr::ring_call(ring, s);
}

} // namespace

extern "C" int main(int /*argc*/, char** /*argv*/) {
    abi::IoRing ring{};
    usr::ring_init(ring);

    abi::VmCaps caps{};
    if (vm_op(ring, -1, abi::kVmQuery, &caps) != 0) {
        printf("[vmtest] kVmQuery failed\n");
        return 1;
    }
    const char* backend = abi::vm_backend_name(caps.backend);
    printf("[vmtest] backend=%s caps=0x%x rev=%u max_vcpus=%u max_gpa=0x%llx iommu_units=%u\n",
           backend, caps.caps, caps.revision, caps.max_vcpus,
           static_cast<unsigned long long>(caps.max_gpa), caps.iommu_units);
    if (caps.backend == abi::kVmBackendNone || (caps.caps & abi::kVmCapRealMode) == 0u) {
        printf("[vmtest] real-mode hardware virtualization not available\n");
        return 1;
    }

    const int32_t vm_fd = vm_op(ring, -1, abi::kVmCreate);
    if (vm_fd < 0) {
        printf("[vmtest] kVmCreate failed (%d)\n", vm_fd);
        return 1;
    }

    constexpr uint32_t kGuestMemBytes = 65536u;
    const int32_t shm_id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kGuestMemBytes, 0, 301));
    if (shm_id <= 0) {
        printf("[vmtest] kShmCreate failed (%d)\n", shm_id);
        return 1;
    }
    auto* guest_mem = reinterpret_cast<uint8_t*>(usr::shm_map(ring, static_cast<uint32_t>(shm_id), kGuestMemBytes));
    if (!guest_mem) {
        printf("[vmtest] shm_map failed\n");
        return 1;
    }
    memset(guest_mem, 0, kGuestMemBytes);

    abi::VmMapReq map{};
    map.gpa = 0x0ULL;
    map.size = kGuestMemBytes;
    map.shm_id = static_cast<uint32_t>(shm_id);
    map.flags = 1u; // writable
    if (vm_op(ring, vm_fd, abi::kVmMapMem, &map) != 0) {
        printf("[vmtest] kVmMapMem failed\n");
        return 1;
    }

    // 16-bit real-mode guest at GPA 0x1000:
    //   Prints "Hi from SVM!\n" to COM1 (0x3F8), writes 0xCAFEBABE to [0x2000],
    //   loads AX = 0x1337, and executes HLT.
    static constexpr uint8_t kGuestCode[] = {
        0xBE, 0x40, 0x10,                               // mov si, 0x1040
        0xBA, 0xF8, 0x03,                               // mov dx, 0x03F8
        0xAC,                                           // .loop: lodsb
        0x84, 0xC0,                                     // test al, al
        0x74, 0x03,                                     // jz .done
        0xEE,                                           // out dx, al
        0xEB, 0xF8,                                     // jmp .loop
        0x66, 0xC7, 0x06, 0x00, 0x20, 0xBE, 0xBA, 0xFE, 0xCA, // .done: mov dword [0x2000], 0xCAFEBABE
        0xB8, 0x37, 0x13,                               // mov ax, 0x1337
        0xF4,                                           // hlt
    };
    static constexpr char kMsg[] = "Hi from VM!\n";
    memcpy(guest_mem + 0x1000, kGuestCode, sizeof(kGuestCode));
    memcpy(guest_mem + 0x1040, kMsg, sizeof(kMsg));

    abi::VmRegs regs{};
    if (vm_op(ring, vm_fd, abi::kVmGetRegs, &regs) != 0) {
        printf("[vmtest] kVmGetRegs failed\n");
        return 1;
    }
    regs.rip = 0x1000ULL;
    regs.rsp = 0x7000ULL;
    regs.rflags = 0x2ULL;
    if (vm_op(ring, vm_fd, abi::kVmSetRegs, &regs) != 0) {
        printf("[vmtest] kVmSetRegs failed\n");
        return 1;
    }

    char serial_out[64]{};
    size_t serial_len = 0;
    uint32_t exits = 0;
    bool halted = false;
    for (uint32_t step = 0; step < 64u; ++step) {
        abi::VmExit ex{};
        if (vm_op(ring, vm_fd, abi::kVmRun, &ex) != 0) {
            printf("[vmtest] kVmRun failed at step %u\n", step);
            return 1;
        }
        ++exits;
        if (ex.reason == abi::kVmExitIo) {
            if (!ex.io_is_in && ex.io_port == 0x3F8u && serial_len + 1u < sizeof(serial_out)) {
                serial_out[serial_len++] = static_cast<char>(ex.io_data & 0xFFu);
                serial_out[serial_len] = '\0';
            }
            continue;
        }
        if (ex.reason == abi::kVmExitHlt) {
            halted = true;
            break;
        }
        if (ex.reason == abi::kVmExitIntr) {
            continue;
        }
        printf("[vmtest] unexpected VMEXIT reason=%u vendor=0x%llx info1=0x%llx info2=0x%llx\n",
               ex.reason,
               static_cast<unsigned long long>(ex.vendor_code),
               static_cast<unsigned long long>(ex.vendor_info1),
               static_cast<unsigned long long>(ex.vendor_info2));
        return 1;
    }

    abi::VmRegs end_regs{};
    (void)vm_op(ring, vm_fd, abi::kVmGetRegs, &end_regs);
    uint32_t magic = 0;
    memcpy(&magic, guest_mem + 0x2000, sizeof(magic));

    (void)usr::shm_unmap(ring, static_cast<uint32_t>(shm_id));
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(vm_fd), 0, 0, 0, 302));

    printf("[vmtest] exits=%u halted=%u ax=0x%x magic=0x%x serial=\"%s\"\n",
           exits, halted ? 1u : 0u, static_cast<unsigned>(end_regs.rax & 0xFFFFu),
           magic, serial_out);

    const bool ok = halted && (end_regs.rax & 0xFFFFu) == 0x1337u &&
                    magic == 0xCAFEBABEu && strcmp(serial_out, kMsg) == 0;
    printf("[vmtest] %s %s\n", backend, ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
