// The support check can lend a draw plan only to its immediate marked draw.
// SPDX-License-Identifier: GPL-2.0-only
#include "host_alloc.h"
#include "drivers/amd-rdna/rdna_pipe3d.cc"

#include <cassert>

int main() {
    using namespace fb::rdna;
    P::State a, b;
    P::Draw dr;
    Plan out;
    PendingPlan pending{&a, Plan{.width = 128}};

    dr.supported = true;
    assert(pending.take(a, dr, out) && out.width == 128);
    assert(!pending.take(a, dr, out));

    pending.state = &a;
    dr.supported = false; // queries changed, or a separate draw after a probe
    assert(!pending.take(a, dr, out));
    dr.supported = true;
    assert(!pending.take(a, dr, out));

    pending.state = &a;
    assert(!pending.take(b, dr, out));
    assert(!pending.take(a, dr, out));
}
