// /dev/fbN/audio: lets a sound driver use the HDMI transmitter of the display driver (abi/hdmi_audio.h)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/hdmi_audio.h"
#include "common/ring_client.h"
#include "drivers/fb_drv.h"

namespace gpusrv {

// Each client that asked has a page with the state of the sink; one of them at a time sends sound.
class AudioNode {
public:
    // After a hot plug or a mode change the pages follow with the next poll of the display
    void publish(fb::FbDev* dev) {
        if (_clients.empty()) return;
        const uint32_t rates = dev->hw_audio_rates(dev);
        for (size_t i = 0; i < _clients.size(); ++i) __atomic_store_n(&_clients[i].sink->rates, rates, __ATOMIC_RELEASE);
    }

    void stop() {
        for (size_t i = 0; i < _clients.size(); ++i) {
            __atomic_store_n(&_clients[i].sink->rates, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&_clients[i].sink->live, 0u, __ATOMIC_RELEASE);
        }
    }

    int32_t answer(abi::IoRing& ring, fb::FbDev* dev, const abi::IpcMsg& msg, char* buf) {
        const auto op = static_cast<abi::OpCode>(msg.op);
        if (op == abi::OpCode::kClose) return close(ring, dev, msg.client_id), 0;
        if (op == abi::OpCode::kRead) {
            const abi::HdmiAudioInfo info{page(ring, msg.client_id)};
            if (msg.file_offset) return 0;
            if (!msg.shm_id || msg.len < sizeof(info)) return abi::kErrInval;
            if (!info.shm_id) return abi::kErrNoMem;
            publish(dev);
            __builtin_memcpy(buf, &info, sizeof(info));
            return sizeof(info);
        }
        abi::HdmiAudioStream s{};
        if (op != abi::OpCode::kWrite || msg.len != sizeof(s)) return abi::kErrInval;
        if (_sender && _sender != msg.client_id) return abi::kErrBusy;
        __builtin_memcpy(&s, buf, sizeof(s));
        if (!dev->hw_audio_stream(dev, s.rate)) return _sender = 0, publish(dev), abi::kErrInval;
        _sender = s.rate ? msg.client_id : 0;
        return sizeof(s);
    }

private:
    struct Client {
        uint32_t pid, shm_id;
        abi::HdmiAudioSink* sink;
    };

    uint32_t page(abi::IoRing& ring, uint32_t pid) {
        for (size_t i = 0; i < _clients.size(); ++i)
            if (_clients[i].pid == pid) return _clients[i].shm_id;
        const int32_t id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, pid, 0, sizeof(abi::HdmiAudioSink), abi::kShmPrivate, 110));
        if (id <= 0) return 0;
        auto* const sink = reinterpret_cast<abi::HdmiAudioSink*>(usr::shm_map(ring, static_cast<uint32_t>(id)));
        if (!sink || !_clients.push({pid, static_cast<uint32_t>(id), sink})) return (void)usr::shm_unmap(ring, static_cast<uint32_t>(id)), 0;
        sink->live = 1;
        return static_cast<uint32_t>(id);
    }

    void close(abi::IoRing& ring, fb::FbDev* dev, uint32_t pid) {
        if (_sender == pid) (void)dev->hw_audio_stream(dev, 0), _sender = 0;
        for (size_t i = 0; i < _clients.size(); ++i) {
            if (_clients[i].pid != pid) continue;
            (void)usr::shm_unmap(ring, _clients[i].shm_id);
            _clients[i] = _clients[_clients.size() - 1u];
            (void)_clients.resize(_clients.size() - 1u);
            return;
        }
    }

    gpu::Vec<Client> _clients{};
    uint32_t _sender = 0; // pid
};

} // namespace gpusrv
