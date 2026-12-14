#include "binoculars.hpp"
#include "texture_mips.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace reserve {
using iron::Vec3;

namespace {
Vec3 normalizeSafe(Vec3 v, Vec3 fallback = {0, 1, 0}) {
    float len = iron::length(v);
    return len > 1e-6f ? v * (1.f / len) : fallback;
}

avp::Matrix rotX(float rad) {
    float c = std::cos(rad), s = std::sin(rad);
    return {1, 0, 0, 0, 0, c, s, 0, 0, -s, c, 0, 0, 0, 0, 1};
}

avp::Matrix rotY(float rad) {
    float c = std::cos(rad), s = std::sin(rad);
    return {c, 0, -s, 0, 0, 1, 0, 0, s, 0, c, 0, 0, 0, 0, 1};
}

avp::Matrix rotZ(float rad) {
    float c = std::cos(rad), s = std::sin(rad);
    return {c, s, 0, 0, -s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
}

avp::Matrix translate(Vec3 p) {
    return avp::translation(p.x, p.y, p.z);
}

avp::Matrix basisMatrix(Vec3 right, Vec3 up, Vec3 back, Vec3 pos = {}) {
    return {
        right.x, right.y, right.z, 0.f,
        up.x,    up.y,    up.z,    0.f,
        back.x,  back.y,  back.z,  0.f,
        pos.x,   pos.y,   pos.z,   1.f
    };
}

void pushTri(iron::WorldMesh& m, Vec3 a, Vec3 b, Vec3 c, Vec3 baseColor) {
    Vec3 n = normalizeSafe(iron::cross(b - a, c - a), {0, 1, 0});
    Vec3 light = normalizeSafe({0.34f, 0.86f, 0.38f});
    float shade = 0.54f + 0.46f * std::clamp(iron::dot(n, light) * 0.5f + 0.5f, 0.f, 1.f);
    Vec3 col = baseColor * shade;
    m.push_back({a, col});
    m.push_back({b, col});
    m.push_back({c, col});
}

void appendBox(iron::WorldMesh& m, Vec3 lo, Vec3 hi, Vec3 color) {
    Vec3 v[8] = {
        {lo.x, lo.y, lo.z}, {hi.x, lo.y, lo.z}, {hi.x, hi.y, lo.z}, {lo.x, hi.y, lo.z},
        {lo.x, lo.y, hi.z}, {hi.x, lo.y, hi.z}, {hi.x, hi.y, hi.z}, {lo.x, hi.y, hi.z}
    };
    auto quad = [&](int a, int b, int c, int d) {
        pushTri(m, v[a], v[b], v[c], color);
        pushTri(m, v[a], v[c], v[d], color);
    };
    quad(0, 3, 2, 1);
    quad(4, 5, 6, 7);
    quad(0, 4, 7, 3);
    quad(1, 2, 6, 5);
    quad(0, 1, 5, 4);
    quad(3, 7, 6, 2);
}

void appendFrustumZ(iron::WorldMesh& m, Vec3 offset, float z0, float z1, float r0, float r1,
                    int segs, Vec3 color, bool cap0 = true, bool cap1 = true,
                    Vec3 cap0Col = {-1, 0, 0}, Vec3 cap1Col = {-1, 0, 0}) {
    Vec3 c0 = cap0Col.x >= 0 ? cap0Col : color;
    Vec3 c1 = cap1Col.x >= 0 ? cap1Col : color;
    for (int i = 0; i < segs; ++i) {
        float a0 = 2.f * iron::pi * float(i) / float(segs);
        float a1 = 2.f * iron::pi * float(i + 1) / float(segs);
        float ca0 = std::cos(a0), sa0 = std::sin(a0);
        float ca1 = std::cos(a1), sa1 = std::sin(a1);
        Vec3 p00 = offset + Vec3{ca0 * r0, sa0 * r0, z0};
        Vec3 p01 = offset + Vec3{ca1 * r0, sa1 * r0, z0};
        Vec3 p10 = offset + Vec3{ca0 * r1, sa0 * r1, z1};
        Vec3 p11 = offset + Vec3{ca1 * r1, sa1 * r1, z1};
        pushTri(m, p00, p10, p11, color);
        pushTri(m, p00, p11, p01, color);
        if (cap0 && r0 > 1e-5f) pushTri(m, offset + Vec3{0, 0, z0}, p01, p00, c0);
        if (cap1 && r1 > 1e-5f) pushTri(m, offset + Vec3{0, 0, z1}, p10, p11, c1);
    }
}

void appendFrustumY(iron::WorldMesh& m, Vec3 offset, float y0, float y1, float r0, float r1,
                    int segs, Vec3 color, bool cap0 = true, bool cap1 = true) {
    for (int i = 0; i < segs; ++i) {
        float a0 = 2.f * iron::pi * float(i) / float(segs);
        float a1 = 2.f * iron::pi * float(i + 1) / float(segs);
        float ca0 = std::cos(a0), sa0 = std::sin(a0);
        float ca1 = std::cos(a1), sa1 = std::sin(a1);
        Vec3 p00 = offset + Vec3{ca0 * r0, y0, sa0 * r0};
        Vec3 p01 = offset + Vec3{ca1 * r0, y0, sa1 * r0};
        Vec3 p10 = offset + Vec3{ca0 * r1, y1, sa0 * r1};
        Vec3 p11 = offset + Vec3{ca1 * r1, y1, sa1 * r1};
        pushTri(m, p00, p11, p10, color);
        pushTri(m, p00, p01, p11, color);
        if (cap0 && r0 > 1e-5f) pushTri(m, offset + Vec3{0, y0, 0}, p00, p01, color);
        if (cap1 && r1 > 1e-5f) pushTri(m, offset + Vec3{0, y1, 0}, p11, p10, color);
    }
}

iron::WorldMesh buildBinocularsMesh() {
    // Centered between barrels, -Z = objective lenses (forward), +Z = eyecups (toward eyes)
    iron::WorldMesh m;
    constexpr Vec3 rubber{0.11f, 0.12f, 0.13f};
    constexpr Vec3 armor{0.16f, 0.17f, 0.18f};
    constexpr Vec3 metal{0.34f, 0.36f, 0.39f};
    constexpr Vec3 lensBlue{0.08f, 0.16f, 0.30f};
    constexpr Vec3 eyecup{0.08f, 0.08f, 0.09f};
    constexpr Vec3 strap{0.20f, 0.17f, 0.13f};

    for (float sx : {-0.032f, 0.032f}) {
        // Front objective barrel (tapered matte rubber armor)
        appendFrustumZ(m, {sx, 0, 0}, -0.095f, -0.020f, 0.0245f, 0.0205f, 14, rubber, true, false, lensBlue, rubber);
        // Subtle objective bezel ring
        appendFrustumZ(m, {sx, 0, 0}, -0.098f, -0.090f, 0.0252f, 0.0252f, 14, armor, false, false);
        // Rear prism housing
        appendFrustumZ(m, {sx, 0, 0}, -0.020f,  0.034f, 0.0205f, 0.0175f, 14, armor, false, true);
        // Soft rubber eyecup
        appendFrustumZ(m, {sx, 0, 0},  0.034f,  0.056f, 0.0160f, 0.0145f, 12, eyecup, false, true, eyecup, lensBlue);
        // Side strap lugs
        appendBox(m, {sx + (sx < 0 ? -0.024f : 0.018f), -0.005f, -0.006f},
                     {sx + (sx < 0 ? -0.018f : 0.024f),  0.005f,  0.008f}, strap);
    }
    // Center hinge bridge & ribbed focus wheel
    appendBox(m, {-0.030f, -0.009f, -0.036f}, {0.030f, 0.009f, -0.014f}, metal);
    appendBox(m, {-0.028f, -0.008f,  0.010f}, {0.028f, 0.008f,  0.026f}, metal);
    appendFrustumZ(m, {0, 0.002f, 0}, -0.014f, 0.022f, 0.0115f, 0.0115f, 12, metal, true, true);
    appendFrustumZ(m, {0, 0.002f, 0}, -0.008f, 0.012f, 0.0128f, 0.0128f, 12, rubber, false, false);
    return m;
}

iron::WorldMesh buildMaskRing() {
    // Unit-radius circular aperture at Z=0: inner radius = 1.0, outer matte black skirt = 8.0
    // (covers all outer corners even under asymmetric OpenXR stereo FOVs)
    iron::WorldMesh m;
    constexpr int segs = 64;
    constexpr float rIn = 1.0f;
    constexpr float rOut = 8.0f;
    constexpr Vec3 black{0.f, 0.f, 0.f};
    constexpr Vec3 rim{0.03f, 0.03f, 0.035f};
    for (int i = 0; i < segs; ++i) {
        float a0 = 2.f * iron::pi * float(i) / float(segs);
        float a1 = 2.f * iron::pi * float(i + 1) / float(segs);
        float c0 = std::cos(a0), s0 = std::sin(a0);
        float c1 = std::cos(a1), s1 = std::sin(a1);
        // Subtle soft bevel ring at inner rim (0.985..1.03)
        Vec3 i0{c0 * rIn, s0 * rIn, 0.f}, i1{c1 * rIn, s1 * rIn, 0.f};
        Vec3 b0{c0 * 1.04f, s0 * 1.04f, 0.f}, b1{c1 * 1.04f, s1 * 1.04f, 0.f};
        Vec3 o0{c0 * rOut, s0 * rOut, 0.f}, o1{c1 * rOut, s1 * rOut, 0.f};
        m.push_back({i0, rim}); m.push_back({b0, black}); m.push_back({b1, black});
        m.push_back({i0, rim}); m.push_back({b1, black}); m.push_back({i1, rim});
        m.push_back({b0, black}); m.push_back({o0, black}); m.push_back({o1, black});
        m.push_back({b0, black}); m.push_back({o1, black}); m.push_back({b1, black});
    }
    return m;
}

iron::WorldMesh buildMaskReticle() {
    // Ultra-thin rangefinder horizon ticks + calibrated stadiametric ladder bars inside unit aperture
    // (clean open center [-0.18..+0.18]; 100m/200m/300m deer shoulder-height bars along lower post).
    iron::WorldMesh m;
    constexpr Vec3 tickCol{0.10f, 0.12f, 0.10f};
    auto bar = [&](float x0, float y0, float x1, float y1) {
        m.push_back({{x0, y0, 0}, tickCol}); m.push_back({{x1, y0, 0}, tickCol}); m.push_back({{x1, y1, 0}, tickCol});
        m.push_back({{x0, y0, 0}, tickCol}); m.push_back({{x1, y1, 0}, tickCol}); m.push_back({{x0, y1, 0}, tickCol});
    };
    constexpr float t = 0.0055f;
    // Left & right horizontal rangefinder bars (open center [-0.18..+0.18])
    bar(-0.88f, -t, -0.20f, t);
    bar( 0.20f, -t,  0.88f, t);
    // Subtle lower stadia post
    bar(-t, -0.82f, t, -0.22f);
    // Fine mil-hash ticks along horizontal axis
    for (float x : {-0.65f, -0.45f, -0.28f, 0.28f, 0.45f, 0.65f}) {
        bar(x - t * 0.8f, -0.028f, x + t * 0.8f, 0.028f);
    }
    // Stadiametric width-calibrated bars for 100 m / 200 m / 300 m game height at 6x magnification
    constexpr float stadia[3][2] = {
        {-0.26f, 0.062f}, // 100 M
        {-0.38f, 0.032f}, // 200 M
        {-0.50f, 0.021f}  // 300 M
    };
    for (const auto& s : stadia) {
        float y = s[0], hw = s[1];
        bar(-hw, y - t * 0.75f, hw, y + t * 0.75f);
        bar(-hw - t * 0.7f, y - 0.015f, -hw + t * 0.7f, y + 0.015f);
        bar( hw - t * 0.7f, y - 0.015f,  hw + t * 0.7f, y + 0.015f);
    }
    return m;
}

iron::WorldMesh buildWatchCase() {
    // Sized cleanly to the measured distal left Forearm bone cross-section (~3.2 cm proximal to wrist:
    // arms.bin radius 0.026..0.031 m); watch case sits proud on dorsal (+Y) side with zero skin clipping.
    iron::WorldMesh m;
    constexpr Vec3 strapCol{0.21f, 0.17f, 0.12f};
    constexpr Vec3 steel{0.58f, 0.60f, 0.63f};
    constexpr Vec3 bezel{0.24f, 0.26f, 0.28f};

    constexpr int segs = 20;
    constexpr float rIn = 0.0290f, rOut = 0.0345f;
    constexpr float z0 = -0.0085f, z1 = 0.0085f;
    for (int i = 0; i < segs; ++i) {
        float a0 = 2.f * iron::pi * float(i) / float(segs);
        float a1 = 2.f * iron::pi * float(i + 1) / float(segs);
        float c0 = std::cos(a0), s0 = std::sin(a0);
        float c1 = std::cos(a1), s1 = std::sin(a1);
        auto pt = [](float c, float s, float r, float z) {
            return Vec3{c * r * 1.06f, s * r * 0.94f, z};
        };
        Vec3 o00 = pt(c0, s0, rOut, z0), o01 = pt(c1, s1, rOut, z0);
        Vec3 o10 = pt(c0, s0, rOut, z1), o11 = pt(c1, s1, rOut, z1);
        Vec3 i00 = pt(c0, s0, rIn, z0),  i01 = pt(c1, s1, rIn, z0);
        Vec3 i10 = pt(c0, s0, rIn, z1),  i11 = pt(c1, s1, rIn, z1);
        pushTri(m, o00, o10, o11, strapCol); pushTri(m, o00, o11, o01, strapCol);
        pushTri(m, o00, o01, i01, strapCol); pushTri(m, o00, i01, i00, strapCol);
        pushTri(m, o10, i11, o11, strapCol); pushTri(m, o10, i10, i11, strapCol);
    }
    // Brushed steel circular 24-segment watch case & recessed bezel on dorsal (+Y) side
    appendFrustumY(m, {0, 0, 0}, 0.0285f, 0.0350f, 0.0185f, 0.0185f, 24, steel, true, true);
    // Outer bezel lip framing the recessed circular dial (inner opening r = 0.0158 m)
    constexpr int bSegs = 24;
    constexpr float rBIn = 0.0158f, rBOut = 0.0186f, rBTop = 0.0174f;
    constexpr float yB0 = 0.0350f, yB1 = 0.0372f;
    for (int i = 0; i < bSegs; ++i) {
        float a0 = 2.f * iron::pi * float(i) / float(bSegs);
        float a1 = 2.f * iron::pi * float(i + 1) / float(bSegs);
        float c0 = std::cos(a0), s0 = std::sin(a0);
        float c1 = std::cos(a1), s1 = std::sin(a1);
        Vec3 ob0{c0 * rBOut, yB0, -s0 * rBOut}, ob1{c1 * rBOut, yB0, -s1 * rBOut};
        Vec3 ot0{c0 * rBTop, yB1, -s0 * rBTop}, ot1{c1 * rBTop, yB1, -s1 * rBTop};
        Vec3 it0{c0 * rBIn,  yB1, -s0 * rBIn},  it1{c1 * rBIn,  yB1, -s1 * rBIn};
        Vec3 ib0{c0 * rBIn,  yB0, -s0 * rBIn},  ib1{c1 * rBIn,  yB0, -s1 * rBIn};
        // Outer tapered bezel flank
        pushTri(m, ob0, ob1, ot1, bezel); pushTri(m, ob0, ot1, ot0, bezel);
        // Top annular rim
        pushTri(m, ot0, ot1, it1, steel); pushTri(m, ot0, it1, it0, steel);
        // Inner vertical bezel wall down to dial
        pushTri(m, it0, it1, ib1, bezel); pushTri(m, it0, ib1, ib0, bezel);
    }
    // Crown knob on distal (-Z) side (3 o'clock!)
    appendFrustumZ(m, {0, 0.0320f, 0}, -0.0220f, -0.0180f, 0.0028f, 0.0028f, 8, steel, true, false);
    return m;
}

iron::WorldMesh buildWatchDialQuad() {
    // True 24-segment circular triangle-fan disc fitted flush inside the circular bezel (r = 0.0158 m).
    // Left forearm (+Y dorsal toward eye, +Z elbow = 9 o'clock, -Z wrist/crown = 3 o'clock):
    // -X = 12 o'clock (top/thumb, u=0.5, v=0.02), +X = 6 o'clock (bottom/pinky, u=0.5, v=0.98) -> upright & non-mirrored!
    constexpr int segs = 24;
    constexpr float r = 0.0158f;
    constexpr float y = 0.0362f;
    constexpr Vec3 white{1.f, 1.f, 1.f};
    iron::WorldMesh m;
    iron::WorldVertex center{{0.f, y, 0.f}, white, 0.5f, 0.5f, 2.f, 0.f};
    for (int i = 0; i < segs; ++i) {
        float a0 = 2.f * iron::pi * float(i) / float(segs);
        float a1 = 2.f * iron::pi * float(i + 1) / float(segs);
        float c0 = std::cos(a0), s0 = std::sin(a0);
        float c1 = std::cos(a1), s1 = std::sin(a1);
        iron::WorldVertex v0{{r * c0, y, -r * s0}, white, 0.5f + 0.48f * s0, 0.5f + 0.48f * c0, 2.f, 0.f};
        iron::WorldVertex v1{{r * c1, y, -r * s1}, white, 0.5f + 0.48f * s1, 0.5f + 0.48f * c1, 2.f, 0.f};
        // CCW viewed from +Y: (center, v0, v1)
        m.push_back(center);
        m.push_back(v0);
        m.push_back(v1);
    }
    return m;
}

iron::WorldMesh buildWatchHand(float length, float halfW, Vec3 color) {
    // Points along -X (12 o'clock / top when looking at left wrist) in local XZ plane at Y = 0
    iron::WorldMesh m;
    appendBox(m, {-length, -0.0004f, -halfW}, {length * 0.22f, 0.0004f, halfW}, color);
    return m;
}

iron::WorldMesh buildPopupQuad() {
    // 26 cm wide x 9.2 cm tall floating track freshness card facing +Z
    constexpr float hw = 0.130f;
    constexpr float hh = 0.046f;
    constexpr Vec3 white{1.f, 1.f, 1.f};
    iron::WorldMesh m;
    m.push_back({{-hw, -hh, 0.f}, white, 0.f, 1.f, 2.f, 0.f});
    m.push_back({{ hw, -hh, 0.f}, white, 1.f, 1.f, 2.f, 0.f});
    m.push_back({{ hw,  hh, 0.f}, white, 1.f, 0.f, 2.f, 0.f});
    m.push_back({{-hw, -hh, 0.f}, white, 0.f, 1.f, 2.f, 0.f});
    m.push_back({{ hw,  hh, 0.f}, white, 1.f, 0.f, 2.f, 0.f});
    m.push_back({{-hw,  hh, 0.f}, white, 0.f, 0.f, 2.f, 0.f});
    return m;
}

std::array<uint8_t, 7> glyph5x7(char ch) {
    char c = (ch >= 'a' && ch <= 'z') ? char(ch - 'a' + 'A') : ch;
    switch (c) {
        case 'A': return {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11};
        case 'B': return {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E};
        case 'C': return {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E};
        case 'D': return {0x1C,0x12,0x11,0x11,0x11,0x12,0x1C};
        case 'E': return {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F};
        case 'F': return {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10};
        case 'G': return {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F};
        case 'H': return {0x11,0x11,0x11,0x1F,0x11,0x11,0x11};
        case 'I': return {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E};
        case 'J': return {0x07,0x02,0x02,0x02,0x02,0x12,0x0C};
        case 'K': return {0x11,0x12,0x14,0x18,0x14,0x12,0x11};
        case 'L': return {0x10,0x10,0x10,0x10,0x10,0x10,0x1F};
        case 'M': return {0x11,0x1B,0x15,0x15,0x11,0x11,0x11};
        case 'N': return {0x11,0x19,0x15,0x13,0x11,0x11,0x11};
        case 'O': return {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E};
        case 'P': return {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10};
        case 'Q': return {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D};
        case 'R': return {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11};
        case 'S': return {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E};
        case 'T': return {0x1F,0x04,0x04,0x04,0x04,0x04,0x04};
        case 'U': return {0x11,0x11,0x11,0x11,0x11,0x11,0x0E};
        case 'V': return {0x11,0x11,0x11,0x11,0x11,0x0A,0x04};
        case 'W': return {0x11,0x11,0x11,0x15,0x15,0x1B,0x11};
        case 'X': return {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11};
        case 'Y': return {0x11,0x11,0x0A,0x04,0x04,0x04,0x04};
        case 'Z': return {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F};
        case '0': return {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E};
        case '1': return {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E};
        case '2': return {0x0E,0x11,0x01,0x06,0x08,0x10,0x1F};
        case '3': return {0x1E,0x01,0x01,0x0E,0x01,0x01,0x1E};
        case '4': return {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02};
        case '5': return {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E};
        case '6': return {0x0E,0x10,0x1E,0x11,0x11,0x11,0x0E};
        case '7': return {0x1F,0x01,0x02,0x04,0x08,0x08,0x08};
        case '8': return {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E};
        case '9': return {0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C};
        case '.': return {0x00,0x00,0x00,0x00,0x00,0x0C,0x0C};
        case '-': return {0x00,0x00,0x00,0x1F,0x00,0x00,0x00};
        case '<': return {0x02,0x04,0x08,0x10,0x08,0x04,0x02};
        case '>': return {0x08,0x04,0x02,0x01,0x02,0x04,0x08};
        case '~': return {0x00,0x00,0x08,0x15,0x02,0x00,0x00};
        case '(': return {0x02,0x04,0x08,0x08,0x08,0x04,0x02};
        case ')': return {0x08,0x04,0x02,0x02,0x02,0x04,0x08};
        case '*': return {0x00,0x00,0x0C,0x0C,0x00,0x00,0x00}; // middle dot bullet
        case ':': return {0x00,0x0C,0x0C,0x00,0x0C,0x0C,0x00};
        default:  return {0x00,0x00,0x00,0x00,0x00,0x00,0x00};
    }
}

void drawTextRgba(std::vector<uint8_t>& rgba, int W, int H, int x, int y,
                  const std::string& text, int scale, uint8_t r, uint8_t g, uint8_t b) {
    int cx = x;
    for (char ch : text) {
        auto rows = glyph5x7(ch);
        for (int ry = 0; ry < 7; ++ry) {
            for (int rx = 0; rx < 5; ++rx) {
                if (rows[ry] & (1u << (4 - rx))) {
                    for (int dy = 0; dy < scale; ++dy) {
                        for (int dx = 0; dx < scale; ++dx) {
                            int px = cx + rx * scale + dx;
                            int py = y + ry * scale + dy;
                            if (px >= 0 && px < W && py >= 0 && py < H) {
                                size_t idx = (size_t(py) * size_t(W) + size_t(px)) * 4;
                                rgba[idx + 0] = r;
                                rgba[idx + 1] = g;
                                rgba[idx + 2] = b;
                                rgba[idx + 3] = 255;
                            }
                        }
                    }
                }
            }
        }
        cx += 6 * scale;
    }
}
} // namespace

// --- BinocularsLogic ---

void BinocularsLogic::updateStowedPose(const BinocularsInput& in) {
    Vec3 chest = (iron::length(in.chestBinoPos) > 1e-4f)
               ? in.chestBinoPos
               : (in.eye + normalizeSafe({in.headForward.x, 0.f, in.headForward.z}, {0, 0, -1}) * 0.15f
                  + Vec3{0.f, -0.26f, 0.f});
    Vec3 torsoFwd = normalizeSafe({in.headForward.x, 0.f, in.headForward.z}, {0, 0, -1});
    Vec3 right = normalizeSafe(iron::cross(torsoFwd, {0.f, 1.f, 0.f}), {1.f, 0.f, 0.f});
    Vec3 up = normalizeSafe(iron::cross(right, torsoFwd), {0.f, 1.f, 0.f});
    // Hang downward slightly resting against the chest strap
    auto base = basisMatrix(right, up, torsoFwd * -1.f, chest);
    modelPose_ = avp::multiply(base, rotX(-1.18f));
}

void BinocularsLogic::updateHeldPose(const BinocularsInput& in, float dt) {
    // True 6-DOF rigid hand mount anchored directly on in.left.grip (offhand: Left when right-handed,
    // Right when left-handed!) with natural -14 deg palm pitch, mirrored lateral barrel seating
    // (+0.045 m for left palm wrapping left barrel, -0.045 m for right palm wrapping right barrel),
    // and trailing rotY(pi) so objective lenses (-Z) point cleanly forward into the world.
    static constexpr float kMountPitchRad = -14.f * (iron::pi / 180.f);
    const float palmX = in.leftHanded ? -0.045f : 0.045f;
    const avp::Matrix localGripToBino = avp::multiply(
        avp::multiply(rotX(kMountPitchRad), translate({palmX, 0.018f, -0.020f})),
        rotY(iron::pi));

    avp::Matrix grip = in.left.grip;
    if (iron::length(in.left.position) > 1e-5f ||
        (grip[12] == 0.f && grip[13] == 0.f && grip[14] == 0.f)) {
        grip[12] = in.left.position.x;
        grip[13] = in.left.position.y;
        grip[14] = in.left.position.z;
    }

    modelPose_ = avp::multiply(grip, localGripToBino);

    Vec3 headFwd = normalizeSafe(in.headForward, {0, 0, -1});
    Vec3 binoPos{modelPose_[12], modelPose_[13], modelPose_[14]};
    Vec3 binoFwd = normalizeSafe({-modelPose_[8], -modelPose_[9], -modelPose_[10]}, headFwd);

    // Check eye-level optical engagement with hysteresis
    Vec3 eyepiecePos = binoPos - binoFwd * 0.052f;
    float distEye = iron::length(eyepiecePos - in.eye);
    float align = iron::dot(binoFwd, headFwd);

    bool wasActive = opticalActive_;
    if (!opticalActive_) {
        if (distEye <= EyeEnterDistM && align >= AlignEnterDot) {
            opticalActive_ = true;
            basisInit_ = false;
            haptics_.push_back({0, 0.22f, 16});
        }
    } else {
        if (distEye > EyeExitDistM || align < AlignExitDot) {
            opticalActive_ = false;
        }
    }
    hideModel_ = opticalActive_ || (distEye < 0.16f);

    if (opticalActive_) {
        // Stabilized optical basis strictly for the 6x magnified view (never fights the held 3D prop):
        // 78% head look + 22% hand aim from modelPose_, exponentially smoothed (tau = 0.08 s)
        // with world-level horizon stability inside the magnified optics.
        Vec3 targetFwd = normalizeSafe(headFwd * 0.78f + binoFwd * 0.22f, headFwd);
        Vec3 worldUp{0.f, 1.f, 0.f};
        Vec3 upRef = (std::abs(iron::dot(targetFwd, worldUp)) < 0.94f)
                   ? worldUp
                   : normalizeSafe(in.headUp, {0, 1, 0});
        Vec3 targetRight = normalizeSafe(iron::cross(targetFwd, upRef), {1, 0, 0});
        Vec3 targetUp = normalizeSafe(iron::cross(targetRight, targetFwd), {0, 1, 0});
        if (!basisInit_ || !wasActive) {
            smoothFwd_ = targetFwd;
            smoothUp_ = targetUp;
            basisInit_ = true;
        } else {
            float alpha = 1.f - std::exp(-std::clamp(dt, 0.f, 0.1f) / 0.08f);
            smoothFwd_ = normalizeSafe(smoothFwd_ * (1.f - alpha) + targetFwd * alpha, targetFwd);
            smoothUp_ = normalizeSafe(smoothUp_ * (1.f - alpha) + targetUp * alpha, targetUp);
        }
        Vec3 optRight = normalizeSafe(iron::cross(smoothFwd_, smoothUp_), {1, 0, 0});
        Vec3 optUp = normalizeSafe(iron::cross(optRight, smoothFwd_), {0, 1, 0});
        opticalBasis_ = basisMatrix(optRight, optUp, smoothFwd_ * -1.f, {0, 0, 0});
    }
}

avp::Matrix BinocularsLogic::eyepieceMaskPose(const avp::Matrix& eyeWorld,
                                              const avp::Matrix& proj,
                                              const avp::Matrix& opticalBasis) {
    // Center strictly on the true optical infinity ray (optFwd = -opticalBasis col 2) starting from
    // this eye's world position at D = 2.0 m. Both eyes project the crosshair center to exact optical
    // infinity (0, 0, -1) regardless of asymmetric OpenXR proj[8]/proj[9] or per-eye canting!
    constexpr float D = 2.0f;
    Vec3 eyePos{eyeWorld[12], eyeWorld[13], eyeWorld[14]};
    Vec3 optRight = normalizeSafe({opticalBasis[0], opticalBasis[1], opticalBasis[2]}, {1, 0, 0});
    Vec3 optUp    = normalizeSafe({opticalBasis[4], opticalBasis[5], opticalBasis[6]}, {0, 1, 0});
    Vec3 optBack  = normalizeSafe({opticalBasis[8], opticalBasis[9], opticalBasis[10]}, {0, 0, 1});
    Vec3 optFwd   = optBack * -1.f;

    float px = std::max(0.05f, std::abs(proj[0]));
    float py = std::max(0.05f, std::abs(proj[5]));
    float apertureR = 0.78f * std::min(D / px, D / py);

    Vec3 center = eyePos + optFwd * D;
    auto world = basisMatrix(optRight, optUp, optBack, center);
    return avp::multiply(world, avp::scaling(apertureR, apertureR, 1.f));
}

void BinocularsLogic::update(const BinocularsInput& in, float dt) {
    haptics_.clear();
    updateTrackPopup(dt);

    if (!in.focused) {
        if (held_) {
            held_ = false;
            opticalActive_ = false;
            hideModel_ = false;
        }
        updateStowedPose(in);
        return;
    }

    Vec3 chest = (iron::length(in.chestBinoPos) > 1e-4f)
               ? in.chestBinoPos
               : (in.eye + normalizeSafe({in.headForward.x, 0.f, in.headForward.z}, {0, 0, -1}) * 0.15f
                  + Vec3{0.f, -0.26f, 0.f});

    if (held_) {
        // Immediate return to chest strap upon grip release, lost tracking, or external occupation
        if (!in.leftSqueezeHeld || !in.left.valid || in.offhandBusy) {
            held_ = false;
            opticalActive_ = false;
            hideModel_ = false;
            hoverChest_ = false;
            haptics_.push_back({0, 0.18f, 12});
            updateStowedPose(in);
            return;
        }
        updateHeldPose(in, dt);
        return;
    }

    hideModel_ = false;
    opticalActive_ = false;
    updateStowedPose(in);

    if (!in.left.valid || in.offhandBusy) {
        hoverChest_ = false;
        return;
    }

    bool nearChest = iron::length(in.left.position - chest) <= ChestGrabRadiusM;
    if (nearChest && !hoverChest_) {
        haptics_.push_back({0, 0.14f, 8});
    }
    hoverChest_ = nearChest;

    if (nearChest && in.leftSqueezePressed) {
        held_ = true;
        hoverChest_ = false;
        haptics_.push_back({0, 0.28f, 18});
        updateHeldPose(in, dt);
    }
}

void BinocularsLogic::triggerTrackPopup(const SignInspection& info, Vec3 worldPos) {
    if (!info.valid) return;
    popupInfo_ = info;
    popupWorldPos_ = worldPos;
    popupTimer_ = PopupDurationSec;
    ++popupVersion_;
}

void BinocularsLogic::updateTrackPopup(float dt) {
    if (popupTimer_ > 0.f) {
        popupTimer_ = std::max(0.f, popupTimer_ - std::clamp(dt, 0.f, 0.25f));
    }
}

void BinocularsLogic::watchHandAngles(float reserveHour, float& hourRad, float& minuteRad) {
    float h = std::fmod(reserveHour, 24.f);
    if (h < 0.f) h += 24.f;
    float h12 = std::fmod(h, 12.f);
    float mins = (h - std::floor(h));
    // Positive clockwise sweep angle [0..2*pi) from 12 o'clock (-X) -> 3 o'clock (-Z) -> 6 (+X) -> 9 (+Z);
    // applied via rotY(-angle) in drawWristwatch.
    hourRad = (h12 / 12.f) * (2.f * iron::pi);
    minuteRad = mins * (2.f * iron::pi);
}

avp::Matrix BinocularsLogic::watchWristBasis(Vec3 forearmFwd, Vec3 wristDorsal,
                                             Vec3 watchCenter, int watchHand) {
    // Watch dial local axes: +Y = dorsal up, -X = 12 o'clock (top/thumb side), -Z = 3 o'clock (right),
    // +X = 6 o'clock (bottom/pinky side), +Z = 9 o'clock (left).
    // On Left wrist (watchHand==0), elbow (-forearmFwd) is to the left (+Z = 9 o'clock).
    // On Right wrist (watchHand==1), hand (+forearmFwd) is to the left (+Z = 9 o'clock),
    // keeping det=+1 (strictly right-handed, non-mirrored numerals, upright 12, clockwise hands!).
    Vec3 fwd = normalizeSafe(forearmFwd, {0.f, 0.f, -1.f});
    Vec3 dorsal = normalizeSafe(wristDorsal - fwd * iron::dot(wristDorsal, fwd), {0.f, 1.f, 0.f});
    Vec3 watchZ = (watchHand == 0) ? (fwd * -1.f) : fwd;
    Vec3 radial = normalizeSafe(iron::cross(dorsal, watchZ), {1.f, 0.f, 0.f});
    dorsal = normalizeSafe(iron::cross(watchZ, radial), dorsal);
    return basisMatrix(radial, dorsal, watchZ, watchCenter);
}

bool BinocularsLogic::isDirectionalSign(SignKind kind) {
    return kind == SignKind::Footprint || kind == SignKind::Blood;
}

std::string BinocularsLogic::formatSignTitle(const SignInspection& info) {
    std::string sp;
    switch (info.species) {
        case 0: sp = "STAG"; break;
        case 1: sp = "DOE"; break;
        case 2: sp = "BOAR"; break;
        case 3: sp = "RABBIT"; break;
        case 4: sp = "FOX"; break;
        case 5: sp = "BEAR"; break;
        default: sp = "GAME"; break;
    }
    std::string kindStr;
    if (info.kind == SignKind::Blood) {
        switch (info.bloodKind) {
            case BloodKind::HeavyArterial: kindStr = "ARTERIAL BLOOD"; break;
            case BloodKind::FrothyLung:    kindStr = "FROTHY BLOOD"; break;
            case BloodKind::DarkVisceral:  kindStr = "DARK BLOOD"; break;
            case BloodKind::LightFlesh:    kindStr = "LIGHT BLOOD"; break;
        }
    } else {
        switch (info.kind) {
            case SignKind::Footprint:  kindStr = "FOOTPRINT"; break;
            case SignKind::Droppings:  kindStr = "DROPPINGS"; break;
            case SignKind::BrokenTwig: kindStr = "BROKEN TWIG"; break;
            case SignKind::Bed:        kindStr = "BED"; break;
            case SignKind::Blood:      kindStr = "BLOOD"; break;
        }
    }
    return sp + " * " + kindStr;
}

std::string BinocularsLogic::formatFreshness(float ageSec) {
    float a = std::max(0.f, ageSec);
    char buf[64];
    if (a < 20.f) {
        return "VERY FRESH (<20S)";
    }
    if (a < 75.f) {
        std::snprintf(buf, sizeof(buf), "FRESH (~%dS AGO)", int(std::round(a)));
        return buf;
    }
    int mins = std::max(1, int(std::round(a / 60.f)));
    if (a < 210.f) {
        std::snprintf(buf, sizeof(buf), "RECENT (~%dM AGO)", mins);
        return buf;
    }
    std::snprintf(buf, sizeof(buf), "OLD (~%dM AGO)", mins);
    return buf;
}

std::string BinocularsLogic::formatHeading(float yawRad) {
    // XR64 forward = (-sin(yaw), 0, -cos(yaw)); North = -Z (yaw=0), East = +X (yaw=-pi/2)
    float deg = std::fmod(-yawRad * (180.f / iron::pi), 360.f);
    if (deg < 0.f) deg += 360.f;
    static constexpr std::array<const char*, 8> dirs{{"N", "NE", "E", "SE", "S", "SW", "W", "NW"}};
    int idx = int(std::floor((deg + 22.5f) / 45.f)) & 7;
    return std::string("HEADING ") + dirs[idx];
}

// --- Binoculars GPU Renderer ---

Binoculars::Binoculars(iron::MeshRenderer& renderer) : renderer_(renderer) {
    binoMesh_ = renderer_.upload(buildBinocularsMesh());
    maskRing_ = renderer_.upload(buildMaskRing());
    maskReticle_ = renderer_.upload(buildMaskReticle());

    watchCase_ = renderer_.upload(buildWatchCase());
    watchDial_ = renderer_.upload(buildWatchDialQuad());
    watchHourHand_ = renderer_.upload(buildWatchHand(0.0092f, 0.00095f, {0.06f, 0.07f, 0.08f}));
    watchMinHand_ = renderer_.upload(buildWatchHand(0.0132f, 0.00065f, {0.04f, 0.05f, 0.06f}));

    popupQuad_ = renderer_.upload(buildPopupQuad());

    glGenTextures(1, &watchDialTex_);
    uploadWatchDialTexture();

    glGenTextures(1, &popupTex_);
    {
        std::vector<uint8_t> blank(320 * 112 * 4, 0);
        glBindTexture(GL_TEXTURE_2D, popupTex_);
        iron::uploadRgbaTexture(320, 112, blank.data(), GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    }
}

Binoculars::~Binoculars() {
    renderer_.release(binoMesh_);
    renderer_.release(maskRing_);
    renderer_.release(maskReticle_);
    renderer_.release(watchCase_);
    renderer_.release(watchDial_);
    renderer_.release(watchHourHand_);
    renderer_.release(watchMinHand_);
    renderer_.release(popupQuad_);
    if (watchDialTex_) {
        glDeleteTextures(1, &watchDialTex_);
        watchDialTex_ = 0;
    }
    if (popupTex_) {
        glDeleteTextures(1, &popupTex_);
        popupTex_ = 0;
    }
}

void Binoculars::uploadWatchDialTexture() {
    constexpr int S = 128;
    std::vector<uint8_t> rgba(S * S * 4, 0);
    auto setPx = [&](int x, int y, uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
        if (x < 0 || x >= S || y < 0 || y >= S) return;
        size_t idx = (size_t(y) * S + size_t(x)) * 4;
        rgba[idx + 0] = r;
        rgba[idx + 1] = g;
        rgba[idx + 2] = b;
        rgba[idx + 3] = a;
    };

    float cx = 63.5f, cy = 63.5f;
    for (int y = 0; y < S; ++y) {
        for (int x = 0; x < S; ++x) {
            float dx = float(x) - cx, dy = float(y) - cy;
            float r = std::hypot(dx, dy);
            if (r > 61.f) {
                setPx(x, y, 28, 30, 32, 255);
            } else if (r > 56.f) {
                setPx(x, y, 42, 46, 48, 255);
            } else {
                // Warm vintage field-watch parchment dial (slightly deeper tone for crisp numeral contrast)
                float v = 1.f - 0.14f * (r / 56.f) * (r / 56.f);
                setPx(x, y, uint8_t(224 * v), uint8_t(212 * v), uint8_t(182 * v), 255);
            }
        }
    }

    // 60 crisp minute chapter ticks + 12 bold dark hour markers around circular dial
    for (int i = 0; i < 60; ++i) {
        float ang = float(i) * (2.f * iron::pi / 60.f); // 0 = 12 o'clock (top: y-)
        float sx = std::sin(ang), sy = -std::cos(ang);
        bool major = (i % 15 == 0);
        bool hourTick = (i % 5 == 0);
        float r0 = major ? 42.f : (hourTick ? 46.f : 51.f);
        float r1 = 56.f;
        int rad = major ? 2 : (hourTick ? 1 : 0);
        uint8_t col = hourTick ? 12 : 44;
        for (float rr = r0; rr <= r1; rr += 0.5f) {
            int px = int(std::round(cx + sx * rr));
            int py = int(std::round(cy + sy * rr));
            for (int oy = -rad; oy <= rad; ++oy)
                for (int ox = -rad; ox <= rad; ++ox)
                    setPx(px + ox, py + oy, col, col + 1, col + 2, 255);
        }
    }
    // Bold high-contrast jet-ink 12 / 3 / 6 / 9 field numerals (1 px bold pass for crisp VR legibility)
    auto drawBold = [&](int x, int y, const std::string& s) {
        drawTextRgba(rgba, S, S, x,     y, s, 2, 10, 11, 13);
        drawTextRgba(rgba, S, S, x + 1, y, s, 2, 10, 11, 13);
    };
    drawBold(52, 20, "12");
    drawBold(94, 57, "3");
    drawBold(58, 93, "6");
    drawBold(22, 57, "9");

    // Center brass pin dot
    for (int oy = -3; oy <= 3; ++oy)
        for (int ox = -3; ox <= 3; ++ox)
            if (ox * ox + oy * oy <= 9) setPx(64 + ox, 64 + oy, 168, 134, 62, 255);

    glBindTexture(GL_TEXTURE_2D, watchDialTex_);
    iron::uploadRgbaTexture(S, S, rgba.data(), GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
}

void Binoculars::updatePopupTexture() const {
    if (logic_.trackPopupVersion() == cachedPopupVersion_) return;
    cachedPopupVersion_ = logic_.trackPopupVersion();

    constexpr int W = 320, H = 112;
    std::vector<uint8_t> rgba(W * H * 4, 0);
    auto fillRect = [&](int x0, int y0, int x1, int y1, uint8_t r, uint8_t g, uint8_t b, uint8_t a = 255) {
        for (int y = std::max(0, y0); y < std::min(H, y1); ++y) {
            for (int x = std::max(0, x0); x < std::min(W, x1); ++x) {
                size_t idx = (size_t(y) * W + size_t(x)) * 4;
                rgba[idx + 0] = r;
                rgba[idx + 1] = g;
                rgba[idx + 2] = b;
                rgba[idx + 3] = a;
            }
        }
    };

    const auto& info = logic_.trackPopupInfo();
    // Accent bar color: bright crimson for blood, warm field amber for fresh tracks, muted tan for old
    std::array<uint8_t, 3> accent{198, 162, 86};
    if (info.kind == SignKind::Blood) {
        accent = (info.bloodKind == BloodKind::FrothyLung) ? std::array<uint8_t, 3>{232, 110, 128}
               : (info.bloodKind == BloodKind::DarkVisceral ? std::array<uint8_t, 3>{168, 48, 42}
                                                            : std::array<uint8_t, 3>{220, 42, 38});
    } else if (info.ageSec < 20.f) {
        accent = {112, 212, 118}; // very fresh green
    } else if (info.ageSec >= 210.f) {
        accent = {145, 138, 126}; // old weathered grey-tan
    }

    fillRect(0, 0, W, H, 18, 22, 26, 255);
    fillRect(0, 0, W, 3, 98, 102, 92, 255);
    fillRect(0, H - 3, W, H, 98, 102, 92, 255);
    fillRect(0, 0, 3, H, 98, 102, 92, 255);
    fillRect(W - 3, 0, W, H, 98, 102, 92, 255);
    fillRect(3, 3, 15, H - 3, accent[0], accent[1], accent[2], 255);
    fillRect(24, 46, W - 14, 48, 56, 62, 66, 255);

    std::string title = BinocularsLogic::formatSignTitle(info);
    int titleScale = (int(title.size()) * 12 <= W - 36) ? 2 : 1;
    drawTextRgba(rgba, W, H, 24, titleScale == 2 ? 16 : 20, title, titleScale, 245, 240, 228);

    std::string fresh = BinocularsLogic::formatFreshness(info.ageSec);
    int freshScale = (int(fresh.size()) * 12 <= W - 36) ? 2 : 1;
    drawTextRgba(rgba, W, H, 24, 58, fresh, freshScale, accent[0], accent[1], accent[2]);

    if (BinocularsLogic::isDirectionalSign(info.kind)) {
        std::string hdg = BinocularsLogic::formatHeading(info.yaw);
        drawTextRgba(rgba, W, H, 24, 86, hdg, 2, 198, 206, 200);
    } else {
        drawTextRgba(rgba, W, H, 24, 86, "AT SITE", 2, 175, 182, 178);
    }

    glBindTexture(GL_TEXTURE_2D, popupTex_);
    iron::uploadRgbaTexture(W, H, rgba.data(), GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
}

void Binoculars::update(const BinocularsInput& in, float dt) {
    logic_.update(in, dt);
}

void Binoculars::triggerTrackPopup(const SignInspection& info, Vec3 worldPos) {
    logic_.triggerTrackPopup(info, worldPos);
}

void Binoculars::triggerTrackPopup(const SignInspection& info) {
    logic_.triggerTrackPopup(info, info.worldPos);
}

void Binoculars::drawModel(iron::MeshFrame frame) const {
    if (logic_.hideModelForEyes()) return;
    frame.pose = logic_.modelPose();
    renderer_.draw(binoMesh_, frame);
}

void Binoculars::drawEyepieceMask(iron::MeshFrame frame, const avp::Matrix& eyeWorld, const avp::Matrix& proj) const {
    drawEyepieceMask(frame, eyeWorld, proj, logic_.opticalBasis());
}

void Binoculars::drawEyepieceMask(iron::MeshFrame frame, const avp::Matrix& eyeWorld,
                                  const avp::Matrix& proj, const avp::Matrix& opticalBasis) const {
    if (!logic_.opticalActive()) return;
    if (std::abs(proj[0]) < 1e-4f || std::abs(proj[5]) < 1e-4f) return;

    auto mf = frame;
    mf.pose = BinocularsLogic::eyepieceMaskPose(eyeWorld, proj, opticalBasis);
    mf.tint = {1.f, 1.f, 1.f};
    mf.gain = 1.f;
    mf.fogDensity = 0.f;

    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);

    renderer_.draw(maskRing_, mf);

    glEnable(GL_BLEND);
    glBlendColor(0, 0, 0, 0.36f);
    glBlendFunc(GL_CONSTANT_ALPHA, GL_ONE_MINUS_CONSTANT_ALPHA);
    renderer_.draw(maskReticle_, mf);
    glDisable(GL_BLEND);

    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
}

void Binoculars::drawWristwatch(iron::MeshFrame frame, const XrPlayer& player, float reserveHour,
                                const vesper::hands::ArmPose* armOverride, int watchHand) const {
    const int handIdx = (watchHand == 1) ? 1 : 0;
    const bool valid = (handIdx == 0) ? (player.leftValid || player.hands[0].valid)
                                      : (player.rightValid || player.hands[1].valid);
    if (!valid) return;

    avp::Matrix wristWorld = avp::identity;
    const bool armFlag = (handIdx == 0) ? player.leftValid : player.rightValid;
    const vesper::hands::ArmPose* arm =
        (armOverride && armOverride->source != vesper::hands::Source::Lost)
            ? armOverride
            : ((player.arms && armFlag) ? &player.arms->at(static_cast<std::size_t>(handIdx)) : nullptr);
    if (arm) {
        if (arm->source == vesper::hands::Source::Lost) return;
        // Anchor onto the rigid distal Forearm shaft (3.2 cm proximal to Wrist along Elbow->Wrist)
        // so wrist flexion/extension NEVER pinches or clips the watch strap!
        const auto& elbowPos = arm->bones[vesper::hands::Forearm].pose.p;
        const auto& wristPose = arm->bones[vesper::hands::Wrist].pose;
        Vec3 forearmFwd = normalizeSafe(wristPose.p - elbowPos,
                                        iron::rotate(wristPose.q, {0.f, 0.f, -1.f}));
        Vec3 wristDorsal = iron::rotate(wristPose.q, {0.f, 1.f, 0.f});
        Vec3 watchCenter = wristPose.p - forearmFwd * 0.032f;
        auto local = BinocularsLogic::watchWristBasis(forearmFwd, wristDorsal, watchCenter, handIdx);
        wristWorld = avp::multiply(player.space, local);
    } else if (player.hands[static_cast<std::size_t>(handIdx)].valid) {
        wristWorld = avp::multiply(player.hands[static_cast<std::size_t>(handIdx)].grip,
                                   translate({0.f, 0.f, 0.095f}));
        if (handIdx == 1) {
            wristWorld = avp::multiply(wristWorld, rotY(iron::pi));
        }
    } else {
        return;
    }

    auto cf = frame;
    cf.pose = wristWorld;
    renderer_.draw(watchCase_, cf);

    auto df = frame;
    df.pose = wristWorld;
    df.tint = {1.f, 1.f, 1.f};
    df.psxAtlas = watchDialTex_;
    renderer_.draw(watchDial_, df);

    float hourRad = 0.f, minRad = 0.f;
    BinocularsLogic::watchHandAngles(reserveHour, hourRad, minRad);

    auto hf = frame;
    hf.pose = avp::multiply(wristWorld, avp::multiply(translate({0.f, 0.0368f, 0.f}), rotY(-hourRad)));
    renderer_.draw(watchHourHand_, hf);

    auto mf = frame;
    mf.pose = avp::multiply(wristWorld, avp::multiply(translate({0.f, 0.0374f, 0.f}), rotY(-minRad)));
    renderer_.draw(watchMinHand_, mf);
}

void Binoculars::drawTrackPopup(iron::MeshFrame frame, const XrPlayer& player) const {
    if (!logic_.trackPopupActive() || !popupTex_) return;
    updatePopupTexture();

    Vec3 cardPos = logic_.trackPopupWorldPos() + Vec3{0.f, 0.45f, 0.f};
    Vec3 fwd = normalizeSafe(player.eye - cardPos, {0.f, 0.f, 1.f});
    Vec3 right = normalizeSafe(iron::cross({0.f, 1.f, 0.f}, fwd), {1.f, 0.f, 0.f});
    Vec3 up = normalizeSafe(iron::cross(fwd, right), {0.f, 1.f, 0.f});

    auto pf = frame;
    pf.pose = basisMatrix(right, up, fwd, cardPos);
    pf.tint = {1.f, 1.f, 1.f};
    pf.gain = 1.f;
    pf.fogDensity = 0.f;
    pf.psxAtlas = popupTex_;
    renderer_.draw(popupQuad_, pf);
}

// --- Unit Test Suite ---

bool testBinoculars() {
    auto check = [](bool ok, const char* msg) {
        if (!ok) throw std::runtime_error(std::string("Binoculars test failed: ") + msg);
    };

    BinocularsLogic logic;
    BinocularsInput in{};
    in.eye = {0.f, 1.65f, 0.f};
    in.headForward = {0.f, 0.f, -1.f};
    in.headUp = {0.f, 1.f, 0.f};
    in.chestBinoPos = {0.f, 1.39f, -0.15f};
    in.left.valid = true;

    // 1. Passing across chest at 13 cm (outside tight 9.5 cm grab radius) must NOT grab binoculars
    in.left.position = {0.13f, 1.39f, -0.15f};
    in.leftSqueezePressed = true;
    in.leftSqueezeHeld = true;
    logic.update(in, 0.016f);
    check(!logic.isHeld(), "should not grab outside tight 9.5cm chest radius");

    // 2. Move intentionally inside 9.5 cm chest harness slot -> hover haptic, then squeeze grabs
    in.left.position = {0.02f, 1.40f, -0.16f};
    in.leftSqueezePressed = false;
    in.leftSqueezeHeld = false;
    logic.update(in, 0.016f);
    check(logic.isHoveringChest() && !logic.haptics().empty(), "chest hover should trigger haptic");

    // Natural left-hand Quest Pro binoculars hold (palm curled toward face: grip rotated 180 deg
    // around Y + 14 deg pitch -> trailing rotY(pi) flips objectives -Z straight forward into world!).
    const avp::Matrix naturalGrip = avp::multiply(rotY(iron::pi), rotX(14.f * iron::pi / 180.f));
    in.leftSqueezePressed = true;
    in.leftSqueezeHeld = true;
    in.left.grip = naturalGrip;
    in.left.aim = naturalGrip;
    logic.update(in, 0.016f);
    check(logic.isHeld() && !logic.opticalActive(), "squeeze at chest should grab binoculars");
    {
        Vec3 objFwd{-logic.modelPose()[8], -logic.modelPose()[9], -logic.modelPose()[10]};
        Vec3 barrelRight{logic.modelPose()[0], logic.modelPose()[1], logic.modelPose()[2]};
        Vec3 origUp{logic.modelPose()[4], logic.modelPose()[5], logic.modelPose()[6]};
        check(iron::dot(objFwd, Vec3{0.f, 0.f, -1.f}) > 0.99f && std::abs(barrelRight.y) < 0.01f,
              "natural grip hold must point objectives dead-level forward with horizontal barrels");

        // 2b. Verify true 1:1 6-DOF rigid wrist following on in.left.grip:
        //     Rolling grip 90 deg around world forward axis must roll modelPose_ 90 deg.
        in.leftSqueezePressed = false;
        in.left.position = {-0.05f, 1.45f, -0.28f};
        in.left.grip = avp::multiply(rotZ(iron::pi * 0.5f), naturalGrip);
        logic.update(in, 0.016f);
        Vec3 rolledRight{logic.modelPose()[0], logic.modelPose()[1], logic.modelPose()[2]};
        check(std::abs(iron::dot(rolledRight, origUp)) > 0.99f,
              "rolling wrist 90 deg must roll binoculars 90 deg 1:1 with hand");

        //     Pitching grip +40 deg up around world +X must pitch binoculars +40 deg up 1:1.
        constexpr float pitch40 = 40.f * iron::pi / 180.f;
        in.left.grip = avp::multiply(rotX(pitch40), naturalGrip);
        logic.update(in, 0.016f);
        Vec3 pitchedFwd{-logic.modelPose()[8], -logic.modelPose()[9], -logic.modelPose()[10]};
        Vec3 expectedPitched{0.f, std::sin(pitch40), -std::cos(pitch40)};
        check(iron::dot(pitchedFwd, expectedPitched) > 0.999f,
              "pitching wrist +40 deg must pitch binoculars +40 deg 1:1");

        //     Yawing grip +60 deg must yaw binoculars +60 deg 1:1.
        constexpr float yaw60 = 60.f * iron::pi / 180.f;
        in.left.grip = avp::multiply(rotY(yaw60), naturalGrip);
        logic.update(in, 0.016f);
        Vec3 yawedFwd{-logic.modelPose()[8], -logic.modelPose()[9], -logic.modelPose()[10]};
        Vec3 expectedYawed{-std::sin(yaw60), 0.f, -std::cos(yaw60)};
        check(iron::dot(yawedFwd, expectedYawed) > 0.999f,
              "yawing wrist +60 deg must yaw binoculars +60 deg 1:1");
    }

    // 3. Raise binoculars to eye level facing forward -> engages 6x optical mode & smooth basis
    in.leftSqueezePressed = false;
    in.left.position = {-0.03f, 1.64f, -0.07f};
    in.left.grip = naturalGrip;
    in.left.aim = naturalGrip;
    logic.update(in, 0.016f);
    check(logic.opticalActive(), "raising binoculars to eyes should activate optics");
    check(std::abs(logic.magnification() - 6.0f) < 1e-4f, "magnification must be 6x");
    check(logic.hideModelForEyes(), "3D model must hide when pressed to eyes");

    // Verify stereo-correct eyepiece crosshair under asymmetric OpenXR projections (projL[8]=+0.12, projR[8]=-0.12)
    {
        auto optBasis = logic.opticalBasis();
        Vec3 optFwd{-optBasis[8], -optBasis[9], -optBasis[10]};
        auto projectNdc = [](const avp::Matrix& vp, Vec3 p) {
            float cx = vp[0]*p.x + vp[4]*p.y + vp[8]*p.z + vp[12];
            float cy = vp[1]*p.x + vp[5]*p.y + vp[9]*p.z + vp[13];
            float cw = vp[3]*p.x + vp[7]*p.y + vp[11]*p.z + vp[15];
            return Vec3{cx / cw, cy / cw, 0.f};
        };
        for (float side : {-1.f, 1.f}) {
            avp::Matrix eyeWorld = optBasis;
            eyeWorld[12] = side * 0.032f;
            eyeWorld[13] = 1.65f;
            eyeWorld[14] = 0.f;
            avp::Matrix proj{6.0f, 0, 0, 0,
                             0, 6.0f, 0, 0,
                             -side * 0.12f, 0.02f, -1.0001f, -1.f,
                             0, 0, -0.05f, 0};
            auto vp = avp::multiply(proj, avp::inverseRigid(eyeWorld));
            auto maskPose = BinocularsLogic::eyepieceMaskPose(eyeWorld, proj, optBasis);
            Vec3 maskCenter{maskPose[12], maskPose[13], maskPose[14]};
            // Compare crosshair center NDC against a true optical-infinity target 100 km along optFwd
            Vec3 eyePos{eyeWorld[12], eyeWorld[13], eyeWorld[14]};
            Vec3 ndcMask = projectNdc(vp, maskCenter);
            Vec3 ndcInf  = projectNdc(vp, eyePos + optFwd * 100000.f);
            check(std::abs(ndcMask.x - ndcInf.x) < 1e-4f && std::abs(ndcMask.y - ndcInf.y) < 1e-4f,
                  "crosshair center must project strictly to optical infinity under asymmetric OpenXR proj");
        }
    }

    // Pan head slightly right and roll wrist 25 deg while glassing: opticalBasis_ must smooth
    // panning AND keep world-level horizon stability inside the 6x view.
    in.headForward = normalizeSafe({0.25f, 0.f, -0.968f});
    in.left.grip = avp::multiply(rotZ(25.f * iron::pi / 180.f), naturalGrip);
    logic.update(in, 0.016f);
    Vec3 optFwd{-logic.opticalBasis()[8], -logic.opticalBasis()[9], -logic.opticalBasis()[10]};
    Vec3 optRight{logic.opticalBasis()[0], logic.opticalBasis()[1], logic.opticalBasis()[2]};
    check(optFwd.x > 0.01f && optFwd.x < 0.24f, "optical basis must exponentially smooth panning");
    check(std::abs(optRight.y) < 1e-4f, "6x optical basis must keep world-level horizon stability");

    // 4. Releasing grip immediately returns binoculars to chest & exits optical mode
    in.leftSqueezeHeld = false;
    logic.update(in, 0.016f);
    check(!logic.isHeld() && !logic.opticalActive() && !logic.hideModelForEyes(),
          "releasing grip must immediately return binoculars to chest");

    // 5. Wristwatch hand angles & upright clockwise directions (-X=12, -Z=3, +X=6, +Z=9)
    float h0 = 0.f, m0 = 0.f, h3 = 0.f, m3 = 0.f, h630 = 0.f, m630 = 0.f, h9 = 0.f, m9 = 0.f;
    BinocularsLogic::watchHandAngles(12.0f, h0, m0);
    BinocularsLogic::watchHandAngles(3.0f, h3, m3);
    BinocularsLogic::watchHandAngles(18.5f, h630, m630);
    BinocularsLogic::watchHandAngles(9.0f, h9, m9);
    check(std::abs(h0) < 1e-4f && std::abs(m0) < 1e-4f, "12:00 hands should be at 0 rad");
    check(std::abs(h3 - iron::pi * 0.5f) < 1e-4f && std::abs(m3) < 1e-4f, "3:00 hour hand at pi/2");
    check(std::abs(m630 - iron::pi) < 1e-4f && std::abs(h630 - (6.5f / 12.f) * 2.f * iron::pi) < 1e-4f,
          "18:30 minute hand at pi and hour hand at 6.5/12");
    auto handTip = [](float rad) {
        auto r = rotY(-rad);
        // Hand mesh points along -X (12 o'clock)
        return Vec3{-r[0], -r[1], -r[2]};
    };
    check(iron::dot(handTip(h0),   Vec3{-1.f, 0.f,  0.f}) > 0.999f, "12 o'clock hand must point to -X (top)");
    check(iron::dot(handTip(h3),   Vec3{ 0.f, 0.f, -1.f}) > 0.999f, "3 o'clock hand must point to -Z (right/crown)");
    check(iron::dot(handTip(m630), Vec3{ 1.f, 0.f,  0.f}) > 0.999f, "6 o'clock hand must point to +X (bottom)");
    check(iron::dot(handTip(h9),   Vec3{ 0.f, 0.f,  1.f}) > 0.999f, "9 o'clock hand must point to +Z (left/elbow)");

    // 5b. Left-handed mode: right-hand barrel palm offset mirrored (-0.045 m) & upright right-wrist watch
    {
        BinocularsLogic lhLogic;
        BinocularsInput lhIn{};
        lhIn.eye = {0.f, 1.65f, 0.f};
        lhIn.headForward = {0.f, 0.f, -1.f};
        lhIn.headUp = {0.f, 1.f, 0.f};
        lhIn.chestBinoPos = {0.f, 1.39f, -0.15f};
        lhIn.left.valid = true;
        lhIn.left.position = {0.01f, 1.40f, -0.15f};
        lhIn.left.grip = naturalGrip;
        lhIn.leftSqueezePressed = true;
        lhIn.leftSqueezeHeld = true;
        lhIn.leftHanded = false;
        lhLogic.update(lhIn, 0.016f);
        float rhX = lhLogic.modelPose()[12];

        lhIn.leftHanded = true;
        lhIn.leftSqueezePressed = false;
        lhLogic.update(lhIn, 0.016f);
        float lhX = lhLogic.modelPose()[12];
        // Under naturalGrip (rotY(pi)), local +X maps to world -X; flipping palmX (+0.045 -> -0.045)
        // must shift the binocular bridge laterally by exactly +0.090 m so right palm wraps right barrel!
        check(std::abs((lhX - rhX) - 0.090f) < 1e-3f,
              "left-handed binoculars must mirror lateral barrel-in-palm seating by 9 cm");

        // Right wrist held horizontally across chest facing North (-Z): forearmFwd = (-1, 0, 0), dorsal = (0, +1, 0).
        // Verify 12 o'clock (-X) points North (0,0,-1), 3 o'clock (-Z) points East (+1,0,0), and basis is right-handed!
        auto rw = BinocularsLogic::watchWristBasis({-1.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, {0.f, 1.4f, -0.25f}, 1);
        Vec3 rwX{rw[0], rw[1], rw[2]};
        Vec3 rwY{rw[4], rw[5], rw[6]};
        Vec3 rwZ{rw[8], rw[9], rw[10]};
        Vec3 twelveDir = rwX * -1.f;
        Vec3 threeDir  = rwZ * -1.f;
        check(iron::dot(twelveDir, Vec3{0.f, 0.f, -1.f}) > 0.999f,
              "right-wrist watch 12 o'clock must point upright away from chest");
        check(iron::dot(threeDir, Vec3{1.f, 0.f, 0.f}) > 0.999f,
              "right-wrist watch 3 o'clock must point right (clockwise sweep)");
        check(iron::dot(iron::cross(rwX, rwY), rwZ) > 0.999f,
              "right-wrist watch basis must be strictly right-handed (det=+1, non-mirrored numerals)");
    }

    // 6. Track freshness popup formatting & timeout
    SignInspection sig{};
    sig.valid = true;
    sig.species = 0;
    sig.kind = SignKind::Footprint;
    sig.ageSec = 12.f;
    sig.yaw = -iron::pi * 0.25f; // NE
    logic.triggerTrackPopup(sig, {10.f, 0.f, -5.f});
    check(logic.trackPopupActive(), "popup should activate on trigger");
    check(BinocularsLogic::formatSignTitle(sig) == "STAG * FOOTPRINT", "title format mismatch");
    check(BinocularsLogic::formatFreshness(12.f) == "VERY FRESH (<20S)", "very fresh label mismatch");
    check(BinocularsLogic::formatFreshness(45.f) == "FRESH (~45S AGO)", "fresh label mismatch");
    check(BinocularsLogic::formatFreshness(120.f) == "RECENT (~2M AGO)", "recent label mismatch");
    check(BinocularsLogic::formatFreshness(260.f) == "OLD (~4M AGO)", "old label mismatch");
    check(BinocularsLogic::formatHeading(-iron::pi * 0.25f) == "HEADING NE", "NE heading mismatch");
    for (int i = 0; i < 30; ++i) logic.updateTrackPopup(0.2f);
    check(!logic.trackPopupActive(), "popup should time out cleanly after 4.5s");

    return true;
}

} // namespace reserve
