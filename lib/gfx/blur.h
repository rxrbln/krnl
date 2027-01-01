// Gaussian blur: what it is, and the way through memory. gpu.h has the way through shaders.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "surface.h"

#include <vector>

namespace gfx {

// Both axes one after the other: out(i) = sum over k of K(k) * in(i + k), K depending on sigma in pixels.
//   sigma <= 0.05       K(0) = 1
//   sigma < 2           K(k) = exp(-k^2 / (2 sigma^2)) for |k| <= ceil(3 sigma), divided by their sum
//   sigma >= 2          three times the box of blur_box(), whose variance is a third of sigma^2
// Pixels outside are zero or repeat the nearest one of the edge. Every way is within 2 of 255 of this.
enum class Edge : uint8_t { Zero, Repeat };

struct Blur {
    float sigma_x = 0.0f, sigma_y = 0.0f;
    Edge  edge = Edge::Zero;
};

// 2 * r + 1 samples and a part `edge` of the two beside them, all multiplied by `norm`.
struct BlurBox {
    int   r = 0;
    float edge = 0.0f;
    float norm = 1.0f;
};

constexpr float kNoBlur = 0.05f;
constexpr float kBoxSigma = 2.0f; // below, three boxes differ visibly from a Gaussian

BlurBox blur_box(float sigma);
// K(0), K(1) ... up to the last one that is not zero; for a sigma of a few pixels. `boxes` takes the three boxes for every sigma.
std::vector<float> blur_kernel(float sigma, bool boxes = false);

// Distance in pixels over which a blur of `sigma` spreads colour
int blur_reach(float sigma);

// The error function, with an error below 0.0005
float erf_approx(float x);

// Blurs a picture in memory in place. False if it has none or its pitch is not one of whole samples.
bool blur(const Surface& s, const Blur& b);

} // namespace gfx
