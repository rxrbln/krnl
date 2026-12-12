#include "common/ring_client.h"

namespace {

constexpr size_t kMaxMappedShm = 64;
uintptr_t g_shm_va[kMaxMappedShm];

uintptr_t shm_base_va() {
#if __SIZEOF_POINTER__ == 8
    return 0x0000001000120000ULL;
#else
    return 0x10120000U;
#endif
}

char* map_client_shm(abi::IoRing& ring, uint32_t shm_id) {
    if (shm_id == 0 || shm_id >= kMaxMappedShm) return nullptr;
    if (g_shm_va[shm_id] == 0) {
        const uintptr_t va = shm_base_va() + static_cast<uintptr_t>(shm_id) * 4096;
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmMap, shm_id, va, 4096, 0, 200)) != 0) {
            return nullptr;
        }
        g_shm_va[shm_id] = va;
    }
    return reinterpret_cast<char*>(g_shm_va[shm_id]);
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);

    static constexpr char kPath[] = "/tmp/note";
    const int32_t ep = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                          reinterpret_cast<uintptr_t>(kPath),
                                                          sizeof(kPath) - 1, 0, 101));
    if (ep < 0) {
        usr::queue_exit(ring, 1);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    char storage[256];
    size_t stored_len = 0;
    for (size_t i = 0; i < sizeof(storage); ++i) storage[i] = 0;

    abi::IpcMsg msg;
    for (;;) {
        const int32_t r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcRecv,
                                                             static_cast<uint32_t>(ep),
                                                             reinterpret_cast<uintptr_t>(&msg),
                                                             sizeof(msg), 0, 102));
        if (r > 0) {
            int32_t status = abi::kErrInval;
            if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
                size_t n = msg.len;
                if (n > sizeof(storage) - 1) n = sizeof(storage) - 1;
                const char* src = msg.shm_id ? map_client_shm(ring, msg.shm_id) : msg.data;
                if (src) {
                    if (msg.shm_id) src += msg.shm_offset;
                    for (size_t i = 0; i < n; ++i) storage[i] = src[i];
                    stored_len = n;
                    storage[stored_len] = '\0';
                    status = static_cast<int32_t>(stored_len);
                }
                // Fault-injection hook for watchdog crash-recovery testing.
                if (status == 9 &&
                    storage[0] == '_' && storage[1] == '_' && storage[2] == 'C' &&
                    storage[3] == 'R' && storage[4] == 'A' && storage[5] == 'S' &&
                    storage[6] == 'H' && storage[7] == '_' && storage[8] == '_') {
                    volatile uint32_t* bad = reinterpret_cast<volatile uint32_t*>(0x4);
                    *bad = 0xDEADu;
                }
            } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
                if (msg.shm_id != 0) {
                    char* dst = map_client_shm(ring, msg.shm_id);
                    if (dst) {
                        size_t n = stored_len < msg.len ? stored_len : msg.len;
                        for (size_t i = 0; i < n; ++i) dst[msg.shm_offset + i] = storage[i];
                        if (n < msg.len) dst[msg.shm_offset + n] = '\0';
                        status = static_cast<int32_t>(n);
                    }
                }
            }
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id,
                                               0, 0, static_cast<uint32_t>(status), 104));
        }
    }
}
