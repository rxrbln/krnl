// Utgard PP clear and tile reload programs from Mesa Lima (lima_screen.c)
// Copyright (c) 2017-2019 Lima Project
// SPDX-License-Identifier: MIT

/*
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
#pragma once

#include <stdint.h>

namespace fb {

inline constexpr uint32_t kClearProgram[] = {
    0x00020425u, 0x0000000cu, 0x01e007cfu, 0xb0000000u, 0x000005f5u, 0, 0, 0,
};

// Fetch an attachment at unnormalized pixel coordinates into the tile buffer.
inline constexpr uint32_t kReloadProgram[] = {
    0x000005e6u, 0xf1003c20u, 0, 0x39001000u, 0x00000e4eu, 0x000007cfu, 0, 0,
};

} // namespace fb
