// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <xr/device/abi_reference.hpp>
#include <array>
#include <cstdint>
#include <memory>
#include <cstring>
#include <linux/videodev2.h>
#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#endif

namespace a081::stock::camera {
inline constexpr unsigned width = 640, height = 480;
inline constexpr std::size_t image_bytes = width * height;
using Y8Plane = std::array<std::uint8_t, image_bytes>;

// Convert actual V4L2 memory, respecting the negotiated stride. This linear
// 10-bit -> 8-bit projection matches the recovered stock default gamma=1,
// OV7251 black_bias=0 (camera-input-contract.json); it does not emulate other
// gamma/LUT/client overrides. Stock uses RAW16; CAMSS may export Y10P.
// No timestamps, camera identities or missing pixels are manufactured here.
inline std::unique_ptr<Y8Plane> to_y8(const void *pixels, std::size_t available, unsigned stride,
                  std::uint32_t fourcc)
{
    unsigned row_bytes;
    switch (fourcc) {
    case V4L2_PIX_FMT_GREY: row_bytes = width; break;
    case V4L2_PIX_FMT_Y10P: row_bytes = width * 5 / 4; break;
    case V4L2_PIX_FMT_Y10: row_bytes = width * 2; break;
    default: return nullptr;
    }
    if (!pixels || stride < row_bytes ||
        available < std::size_t(stride) * (height - 1) + row_bytes) return nullptr;
    // All formats below write every pixel. Default-initialize the array to
    // avoid clearing a whole plane immediately before the conversion.
    std::unique_ptr<Y8Plane> out(new Y8Plane);
    const auto *source = static_cast<const std::uint8_t *>(pixels);
    for (unsigned y = 0; y < height; ++y) {
        const auto *row = source + std::size_t(y) * stride;
        auto *target = out->data() + y * width;
        if (fourcc == V4L2_PIX_FMT_GREY) {
            std::memcpy(target, row, width);
        } else if (fourcc == V4L2_PIX_FMT_Y10P) {
            // Standard MIPI RAW10: four high bytes, then their packed low2s.
#if defined(__aarch64__) && defined(__ARM_NEON)
            // Five consecutive 16-byte loads contain 64 pixels. Each table
            // lookup drops every fifth byte, without reading row padding.
            static_assert(width % 64 == 0);
            const uint8x16_t high = {0, 1, 2, 3, 5, 6, 7, 8, 10, 11, 12, 13, 15, 16, 17, 18};
            for (unsigned x = 0; x < width; x += 64, row += 80) {
                // Keep adjacent lookup tables in consecutive registers. GCC spills
                // overlapping intrinsic table pairs in the inlined capture loop.
                asm volatile(
                    "ld1 {v0.16b-v3.16b}, [%[row]]\n\t"
                    "ldr q4, [%[row], #64]\n\t"
                    "tbl v0.16b, {v0.16b,v1.16b}, %[first].16b\n\t"
                    "tbl v1.16b, {v1.16b,v2.16b}, %[second].16b\n\t"
                    "tbl v2.16b, {v2.16b,v3.16b}, %[third].16b\n\t"
                    "tbl v3.16b, {v3.16b,v4.16b}, %[fourth].16b\n\t"
                    "st1 {v0.16b-v3.16b}, [%[out]]"
                    :
                    : [row] "r"(row), [out] "r"(target + x), [first] "w"(high),
                      [second] "w"(vaddq_u8(high, vdupq_n_u8(4))),
                      [third] "w"(vaddq_u8(high, vdupq_n_u8(8))),
                      [fourth] "w"(vaddq_u8(high, vdupq_n_u8(12)))
                    : "v0", "v1", "v2", "v3", "v4", "memory");
            }
#else
            for (unsigned x = 0; x < width; x += 4)
                std::memcpy(target + x, row + x / 4 * 5, 4);
#endif
        } else {
            for (unsigned x = 0; x < width; ++x) {
                const unsigned sample = unsigned(row[2 * x]) | unsigned(row[2 * x + 1]) << 8;
                target[x] = static_cast<std::uint8_t>((sample & 1023u) >> 2);
            }
        }
    }
    return out;
}

// Exact DSP 1280x480 layout, not two whole planes concatenated. The caller
// must first establish physical A/B identity and exposure pairing. This
// function neither selects frames nor certifies their synchronization.
inline void side_by_side(const Y8Plane &a, const Y8Plane &b, head::Bytes &out)
{
    out.resize(2 * image_bytes);
    for (unsigned y = 0; y < height; ++y) {
        std::memcpy(out.data() + y * 2 * width, a.data() + y * width, width);
        std::memcpy(out.data() + y * 2 * width + width, b.data() + y * width, width);
    }
}
} // namespace a081::stock::camera
