// /dev/fbN/audio: sound that a sound driver sends through the HDMI transmitter of a display driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Only display drivers whose transmitter takes its samples from a controller of a sound driver serve the node. A read
// gives an HdmiAudioInfo, a write of an HdmiAudioStream sets the transmitter up for samples that arrive already.

#pragma once

#include <stdint.h>

namespace abi {

// In shared memory, so that a sound server can look at it at any time without a request
struct HdmiAudioSink {
    uint32_t live;  // 0: the service ended, open the node again
    uint32_t rates; // 16-bit stereo PCM: bits 0 to 6 for 32, 44.1, 48, 88.2, 96, 176.4 and 192 kHz as in CEA-861; 0: no sound
};

struct HdmiAudioInfo {
    uint32_t shm_id; // of an HdmiAudioSink, valid until the node is closed
};

struct HdmiAudioStream {
    uint32_t rate; // Hz, 0: off. Mode changes and hot plug keep it. Closing the node ends it.
};

} // namespace abi
