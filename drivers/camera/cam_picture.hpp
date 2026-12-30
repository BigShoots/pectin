#pragma once
/* Turns the raw Bayer pictures of a camera sensor into 4:2:2 video, and keeps its
 * brightness and white balance right. Integer arithmetic only, because the kernel
 * leaves the FP registers to programs. Has no kernel dependencies, for the host tests.
 */

#include <stddef.h>
#include <stdint.h>

#include "cam_rp1_regs.hpp"

namespace pectin::cam {

struct IspStats {
    uint32_t mean_r = 0u;
    uint32_t mean_g = 0u;
    uint32_t mean_b = 0u;
    uint32_t mean_y = 0u;
    uint32_t samples = 0u;
};

struct IspSums {
    uint64_t r = 0ULL, g = 0ULL, b = 0ULL, y = 0ULL;
    uint32_t samples = 0u;

    void add(uint8_t red, uint8_t green, uint8_t blue, uint8_t luma) noexcept {
        r += red;
        g += green;
        b += blue;
        y += luma;
        ++samples;
    }
    IspStats means() const noexcept {
        if (samples == 0u) return {};
        return {static_cast<uint32_t>(r / samples), static_cast<uint32_t>(g / samples),
                static_cast<uint32_t>(b / samples), static_cast<uint32_t>(y / samples), samples};
    }
};

struct AeAwbController {
    /* Current state */
    uint32_t exposure_lines = 880u; /* ~16.6 ms at IMX219 VTS=1763 */
    uint32_t gain_x256 = 256u;      /* 1.0x */
    uint32_t r_gain_x256 = 256u;    /* AWB red gain (8.8 fixed point) */
    uint32_t b_gain_x256 = 256u;    /* AWB blue gain (8.8 fixed point) */
    uint32_t frame_count = 0u;

    void reset(uint16_t vts = 1763u) noexcept {
        exposure_lines = imx219_clamp_exposure(vts / 2u, vts);
        gain_x256 = 256u;
        r_gain_x256 = 256u;
        b_gain_x256 = 256u;
        frame_count = 0u;
    }

    /* Update AE/AWB every 4 frames; returns true if sensor exposure/gain changed. */
    bool update(const IspStats &st, uint16_t vts, bool &exp_changed, bool &gain_changed) noexcept {
        exp_changed = false;
        gain_changed = false;
        if (st.samples == 0u) return false;
        ++frame_count;
        if ((frame_count & 3u) != 0u) return false;

        /* 1. Gray-World AWB (damped IIR, skip dark/saturated scenes) */
        if (st.mean_g >= 16u && st.mean_g <= 235u) {
            if (st.mean_r >= 8u) {
                uint32_t target_r = (st.mean_g * 256u) / st.mean_r;
                if (target_r < 140u) target_r = 140u;
                if (target_r > 480u) target_r = 480u;
                r_gain_x256 = (r_gain_x256 * 3u + target_r + 2u) >> 2;
            }
            if (st.mean_b >= 8u) {
                uint32_t target_b = (st.mean_g * 256u) / st.mean_b;
                if (target_b < 140u) target_b = 140u;
                if (target_b > 480u) target_b = 480u;
                b_gain_x256 = (b_gain_x256 * 3u + target_b + 2u) >> 2;
            }
        }

        /* 2. Mean-Luma AE (target Y = 124, deadband [112..136]) */
        const uint32_t y = st.mean_y;
        if (y >= 112u && y <= 136u) return false;

        const uint32_t max_exp = imx219_clamp_exposure(vts, vts);
        const uint32_t min_exp = 10u;
        const uint32_t old_exp = exposure_lines;
        const uint32_t old_gain = gain_x256;

        /* Compute total exposure product = exposure_lines * gain_x256, damped 1/2 step */
        const uint32_t safe_y = (y < 8u) ? 8u : y;
        uint32_t cur_ev = exposure_lines * gain_x256;
        uint32_t target_ev = (cur_ev / safe_y) * 124u;
        /* Limit step to [0.70x .. 1.45x] per update to prevent oscillation */
        const uint32_t lo_ev = (cur_ev * 70u) / 100u;
        const uint32_t hi_ev = (cur_ev * 145u) / 100u;
        if (target_ev < lo_ev) target_ev = lo_ev;
        if (target_ev > hi_ev) target_ev = hi_ev;
        const uint32_t next_ev = (cur_ev + target_ev) >> 1;

        /* Split EV: prefer exposure up to max_exp before raising analog gain */
        const uint32_t max_exp_ev = max_exp * 256u;
        if (next_ev <= max_exp_ev) {
            uint32_t new_exp = next_ev / 256u;
            if (new_exp < min_exp) new_exp = min_exp;
            if (new_exp > max_exp) new_exp = max_exp;
            exposure_lines = new_exp;
            gain_x256 = 256u;
        } else {
            exposure_lines = max_exp;
            uint32_t new_gain = next_ev / max_exp;
            if (new_gain < 256u) new_gain = 256u;
            if (new_gain > 2048u) new_gain = 2048u; /* Cap auto-gain at 8.0x */
            gain_x256 = new_gain;
        }

        exp_changed = (exposure_lines != old_exp);
        gain_changed = (gain_x256 != old_gain);
        return exp_changed || gain_changed;
    }
};

inline constexpr uint8_t clamp_u8(int32_t v) noexcept {
    return (v < 0) ? 0u : ((v > 255) ? 255u : static_cast<uint8_t>(v));
}

/* BT.601 studio-range RGB8 -> Y, U, V (integer fixed-point, exact +/-1 LSB). */
inline constexpr void rgb8_to_bt601(uint8_t r, uint8_t g, uint8_t b,
                                    uint8_t &y, uint8_t &u, uint8_t &v) noexcept {
    const int32_t ri = r, gi = g, bi = b;
    y = clamp_u8((( 66 * ri + 129 * gi +  25 * bi + 128) >> 8) + 16);
    u = clamp_u8(((-38 * ri -  74 * gi + 112 * bi + 128) >> 8) + 128);
    v = clamp_u8(((112 * ri -  94 * gi -  18 * bi + 128) >> 8) + 128);
}

inline constexpr uint8_t white_balance(uint8_t raw, uint32_t gain_x256) noexcept {
    return clamp_u8(static_cast<int32_t>((static_cast<uint32_t>(raw) * gain_x256 + 128u) >> 8));
}

/* A packed RGGB10 picture. The first four of every five bytes hold the upper eight bits
 * of four pixels, which is all that 8-bit video needs. */
struct RawFrame {
    const uint8_t *bytes;
    uint32_t stride, width, height;

    bool valid() const noexcept {
        return bytes && width >= 4u && height >= 2u && (width & 3u) == 0u && (height & 1u) == 0u;
    }
};

struct Balance { uint32_t r_gain_x256, b_gain_x256; };

/* Two pixels of 2vuy video: Cb Y Cr Y. Both share the average of their colors. */
struct PixelPair {
    uint8_t y[2], u[2], v[2];

    void set(uint32_t at, uint8_t r, uint8_t g, uint8_t b) noexcept { rgb8_to_bt601(r, g, b, y[at], u[at], v[at]); }
    void store(uint8_t *out) const noexcept {
        out[0] = static_cast<uint8_t>((static_cast<uint32_t>(u[0]) + u[1]) >> 1);
        out[1] = y[0];
        out[2] = static_cast<uint8_t>((static_cast<uint32_t>(v[0]) + v[1]) >> 1);
        out[3] = y[1];
    }
};

/* One pixel per sensor pixel, with the colors of its 2x2 group. */
inline bool convert_full(const RawFrame &raw, const Balance &balance, uint8_t *out, uint32_t out_stride,
                         IspStats &stats) noexcept {
    stats = {};
    if (!raw.valid() || !out || out_stride < raw.width * 2u) return false;
    IspSums sums;
    for (uint32_t y = 0; y < raw.height; y += 2u) {
        const uint8_t *r0 = raw.bytes + y * raw.stride;
        const uint8_t *r1 = r0 + raw.stride;
        uint8_t *top = out + y * out_stride;
        uint8_t *bottom = top + out_stride;
        for (uint32_t x = 0; x < raw.width; x += 2u) {
            const uint32_t at = (x >> 2) * 5u + (x & 2u);
            const uint8_t raw_r = r0[at], gr = r0[at + 1u], gb = r1[at], raw_b = r1[at + 1u];
            const uint8_t g = static_cast<uint8_t>((static_cast<uint32_t>(gr) + gb) >> 1);
            const uint8_t r = white_balance(raw_r, balance.r_gain_x256);
            const uint8_t b = white_balance(raw_b, balance.b_gain_x256);
            PixelPair first, second;
            first.set(0, r, g, b);
            first.set(1, r, gr, b);
            second.set(0, r, gb, b);
            second.set(1, r, g, b);
            first.store(top + x * 2u);
            second.store(bottom + x * 2u);
            if (((y | x) & 14u) == 0u) sums.add(raw_r, g, raw_b, first.y[0]);
        }
    }
    stats = sums.means();
    return true;
}

/* Half the width and height, one pixel per 2x2 group. */
inline bool convert_half(const RawFrame &raw, const Balance &balance, uint8_t *out, uint32_t out_stride,
                         IspStats &stats) noexcept {
    stats = {};
    if (!raw.valid() || !out || out_stride < raw.width) return false;
    IspSums sums;
    for (uint32_t y = 0; y < raw.height; y += 2u) {
        const uint8_t *r0 = raw.bytes + y * raw.stride;
        const uint8_t *r1 = r0 + raw.stride;
        uint8_t *line = out + (y >> 1) * out_stride;
        for (uint32_t x = 0; x < raw.width; x += 4u) {
            const uint32_t group = (x >> 2) * 5u;
            PixelPair pair;
            for (uint32_t q = 0; q < 2u; ++q) {
                const uint32_t at = group + q * 2u;
                const uint8_t raw_r = r0[at], raw_b = r1[at + 1u];
                const uint8_t g = static_cast<uint8_t>((static_cast<uint32_t>(r0[at + 1u]) + r1[at]) >> 1);
                pair.set(q, white_balance(raw_r, balance.r_gain_x256), g, white_balance(raw_b, balance.b_gain_x256));
                if (((y | (x + q * 2u)) & 14u) == 0u) sums.add(raw_r, g, raw_b, pair.y[q]);
            }
            pair.store(line + x);
        }
    }
    stats = sums.means();
    return true;
}

}  // namespace pectin::cam
