// SPDX-License-Identifier: GPL-2.0-only

#include "glgears/reference.h"
#include <assert.h>
#include <string.h>

using namespace reference;

static Pixel pixels[kSide * kSide];

// Expand the coarse reference to a synthetic readback for fault injection.
static void render(bool rotated, bool flip = false) {
    for (unsigned y = 0; y < kSide; ++y) {
        for (unsigned x = 0; x < kSide; ++x) {
            const char c = kPose[rotated][y / kStep][x / kStep];
            Pixel p{0, 0, 0, 255};
            if (c == 'R') p.r = 200;
            if (c == 'G') p.g = 200;
            if (c == 'B') p.b = 200;
            pixels[(flip ? y : kSide - 1 - y) * kSide + x] = p;
        }
    }
}

static void expect_failure(bool rotated, const char* reason) {
    const char* failure = inspect(pixels, rotated).failure();
    assert(failure && strcmp(failure, reason) == 0);
}

int main() {
    render(false);
    const Result initial = inspect(pixels, false);
    assert(!initial.failure() && initial.mismatches == 0);
    expect_failure(true, "pose"); // frozen first frame
    render(true);
    const Result next = inspect(pixels, true);
    assert(!next.failure() && next.hash != initial.hash);
    render(false, true);
    expect_failure(false, "pose");
    render(false);
    assert(inspect(pixels, false).hash == initial.hash);
    pixels[0].a = 0;
    expect_failure(false, "readback");
    render(false);
    for (auto& p : pixels) p.b = 0;
    expect_failure(false, "blue");
    for (auto& p : pixels) p = {0, 0, 0, 255};
    expect_failure(false, "red");
}
