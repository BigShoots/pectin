// SPDX-License-Identifier: MIT
#include <assert.h>
#include <initializer_list>
#include <math.h>
#include <string.h>
#include "cursor.hpp"
#include "hdr.hpp"

using namespace pectin::display;

namespace {

double pq(double nits) {
    const double y = pow(nits / 10000, 0.1593017578125);
    return 255 * pow((0.8359375 + 18.8515625 * y) / (1 + 18.6875 * y), 78.84375);
}
double light(unsigned code) {
    const double v = code / 255.0;
    return v > 0.04045 ? pow((v + 0.055) / 1.055, 2.4) : v / 12.92;
}
double encode(double v) { return 255 * (v > 0.0031308 ? 1.055 * pow(v, 1 / 2.4) - 0.055 : 12.92 * v); }
bool near(double a, double b, double by) { return fabs(a - b) <= by; }
double clamp(double v) { return v < 0 ? 0 : v > 1 ? 1 : v; }

// What macOS 26 sends for Night Shift at 2700 K.
constexpr double warm[3][3] = {{0.6756, 0.2876, 0.0368}, {-0.0138, 0.4278, 0.0033}, {-0.0178, -0.0574, 0.1696}};

void tint_request() {
    using namespace tint;
    Matrix out = Matrix::identity();
    int64_t sent[9]{};
    assert(read(9, sent, sizeof(sent), out) == Request::zero && out == Matrix::identity());
    for (unsigned i = 0; i < 9; ++i) sent[i] = static_cast<int64_t>(warm[i / 3][i % 3] * 4294967296.0);
    for (uint32_t bytes : {0u, 36u, 71u, 73u, 144u}) assert(read(9, sent, bytes, out) == Request::bad);
    assert(read(8, sent, sizeof(sent), out) == Request::bad && read(9, nullptr, sizeof(sent), out) == Request::bad);
    assert(out == Matrix::identity());
    assert(read(9, sent, sizeof(sent), out) == Request::set && !memcmp(out.m, sent, sizeof(sent)) && out.m[3] < 0);
    for (int64_t far : {INT64_MAX, INT64_MIN, Matrix::largest + 1, -Matrix::largest - 1}) {
        int64_t bad[9]{far};
        assert(read(9, bad, sizeof(bad), out) == Request::bad && !memcmp(out.m, sent, sizeof(sent)));
    }
    const Matrix one = Matrix::identity();
    assert(read(9, one.m, sizeof(one.m), out) == Request::set && out == one && !Light(out).on);
}

void tinted_pointer() {
    tint::Matrix m;
    for (unsigned i = 0; i < 9; ++i) m.m[i] = static_cast<int64_t>(warm[i / 3][i % 3] * 4294967296.0);
    const tint::Light tint(m);
    uint32_t white[3] = {65535, 65535, 65535};
    tint.apply(white);
    const double expected[3] = {1, 0.4173, 0.0944};
    for (unsigned i = 0; i < 3; ++i) assert(near(white[i] / 65535.0, expected[i], 0.0002));

    for (unsigned r = 0; r < 256; r += 15) for (unsigned g = 0; g < 256; g += 15) for (unsigned b = 0; b < 256; b += 15) {
        const uint32_t pixel = 0x80000000u | r << 16 | g << 8 | b;
        assert(hdr::sdr_pointer(pixel, {}) == pixel && hdr::pointer(pixel, 200, {}) == hdr::pointer(pixel, 200));
        const uint32_t out = hdr::sdr_pointer(pixel, tint);
        assert(out >> 24 == 0x80);
        const double in[3] = {light(r), light(g), light(b)};
        for (unsigned i = 0; i < 3; ++i) {
            const double want = clamp(warm[i][0] * in[0] + warm[i][1] * in[1] + warm[i][2] * in[2]);
            assert(near(out >> (16 - 8 * i) & 255, encode(want), 0.8));
        }
    }
    // An HDR display has the matrix in its own primaries. White is the same in both.
    const uint32_t out = hdr::pointer(0xffffffff, 200, tint);
    for (unsigned i = 0; i < 3; ++i) assert(near(out >> (16 - 8 * i) & 255, pq(expected[i] * 200), 1.5));
}

} // namespace

int main() {
    tint_request();
    tinted_pointer();
    // A 1440p HDR monitor: HDMI block with 30 and 36 bits, HDR metadata, BT.2020.
    uint8_t cta[128] = {2, 3, 0, 0x70, 0x67, 0x03, 0x0c, 0x00, 0x10, 0x00, 0x38, 0x44,
                        0xe3, 0x05, 0xc0, 0x00, 0xe6, 0x06, 0x05, 0x01, 0x62, 0x62, 0x00};
    cta[2] = 23;
    hdr::Sink sink{};
    sink.read(cta);
    assert(sink.ready() && sink.peak == 0x62 && sink.average == 0x62 && sink.darkest == 0);
    for (unsigned end = 0; end < 23; ++end) {   // blocks cut off by the end of the list do not count
        cta[2] = static_cast<uint8_t>(end);
        hdr::Sink cut{};
        cut.read(cta);
        assert(!cut.ready());
    }
    cta[2] = 23;
    for (unsigned at : {10u, 14u, 18u, 19u}) {   // ten bits, BT.2020, PQ and the metadata are all needed
        const uint8_t kept = cta[at];
        cta[at] = 0;
        hdr::Sink less{};
        less.read(cta);
        assert(!less.ready());
        cta[at] = kept;
    }

    for (unsigned code = 0; code < 256; ++code)
        assert(near(hdr::nits(static_cast<uint8_t>(code)), 50 * pow(2, code / 32.0), 1 + 50 * pow(2, code / 32.0) / 300));

    const auto image = hdr::infoframe(0x62);
    uint8_t bytes[36]{};
    for (unsigned i = 0; i < 9; ++i)
        for (unsigned b = 0; b < (i & 1u ? 4u : 3u); ++b)
            bytes[i / 2 * 7 + (i & 1u) * 3 + b] = static_cast<uint8_t>(image.words[i] >> 8 * b);
    unsigned sum = 0;
    for (uint8_t byte : bytes) sum += byte;
    assert(!(sum & 255u) && bytes[0] == 0x87 && bytes[1] == 1 && bytes[2] == 26 && bytes[4] == 2 && bytes[5] == 0);
    assert(bytes[22] + 256 * bytes[23] == int(hdr::nits(0x62)));

    // The pointer: gray keeps its brightness, transparent stays transparent, opaque stays opaque.
    for (uint32_t white : {80u, 200u, 417u, 1000u}) {
        for (unsigned code = 0; code < 256; ++code) {
            const uint32_t out = hdr::pointer(0xff000000u | code * 0x10101u, white);
            assert(out >> 24 == 255);
            for (unsigned shift : {0u, 8u, 16u}) assert(near(out >> shift & 255, pq(light(code) * white), 1.5));
        }
        assert(hdr::pointer(0x00ffffff, white) >> 24 == 0);
        const double shadow = pq(light(255 - 77) * white) / pq(white);   // black at 30 percent on white
        assert(near(1 - (hdr::pointer(77u << 24, white) >> 24) / 255.0, shadow, 0.012));
    }
    // sRGB red lies inside BT.2020.
    const uint32_t red = hdr::pointer(0xffff0000, 200);
    assert(near(red >> 16 & 255, pq(0.6274 * 200), 1.5) && near(red >> 8 & 255, pq(0.0691 * 200), 1.5) &&
           near(red & 255, pq(0.0164 * 200), 1.5));

    uint32_t pixel = 0xffffffff, shown = 0;
    cursor::Snapshot one{&pixel, {0, 0, 1, 1}, 1, 1};
    one.upload(&shown, 0);
    assert(shown == 0xffffffff);
    one.upload(&shown, 200);
    assert(shown == hdr::pointer(pixel, 200) && shown != 0xffffffff);
    tint::Matrix half = tint::Matrix::identity();
    half.m[8] /= 2;
    one.upload(&shown, 0, tint::Light(half));
    assert(shown == 0xffffffbc);
}
