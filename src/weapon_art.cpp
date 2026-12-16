#include "weapon_art.hpp"
#include "paths.hpp"
#include "texture_mips.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <string>

namespace reserve {
using iron::Vec3;

namespace {
Vec3 normalizeSafe(Vec3 v, Vec3 fallback = {0, 1, 0}) {
    float len = iron::length(v);
    return len > 1e-6f ? v * (1.f / len) : fallback;
}

float yawOfMatrix(const avp::Matrix& m) {
    return std::atan2(m[8], m[10]);
}

avp::Matrix rotX(float rad) {
    float c = std::cos(rad), s = std::sin(rad);
    return {1, 0, 0, 0,
            0, c, s, 0,
            0, -s, c, 0,
            0, 0, 0, 1};
}

avp::Matrix rotY(float rad) {
    float c = std::cos(rad), s = std::sin(rad);
    return {c, 0, -s, 0,
            0, 1, 0, 0,
            s, 0, c, 0,
            0, 0, 0, 1};
}

avp::Matrix rotZ(float rad) {
    float c = std::cos(rad), s = std::sin(rad);
    return {c, s, 0, 0,
            -s, c, 0, 0,
            0, 0, 1, 0,
            0, 0, 0, 1};
}

avp::Matrix translate(Vec3 p) {
    return avp::translation(p.x, p.y, p.z);
}

void pushTri(iron::WorldMesh& m, Vec3 a, Vec3 b, Vec3 c, Vec3 baseColor) {
    Vec3 n = normalizeSafe(iron::cross(b - a, c - a), {0, 1, 0});
    Vec3 light = normalizeSafe({0.36f, 0.84f, 0.41f});
    float shade = 0.54f + 0.46f * std::clamp(iron::dot(n, light) * 0.5f + 0.5f, 0.f, 1.f);
    Vec3 col = baseColor * shade;
    m.push_back({a, col});
    m.push_back({b, col});
    m.push_back({c, col});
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
        if (r0 > 1e-5f || r1 > 1e-5f) {
            pushTri(m, p00, p10, p11, color);
            pushTri(m, p00, p11, p01, color);
        }
        if (cap0 && r0 > 1e-5f) pushTri(m, offset + Vec3{0, 0, z0}, p01, p00, c0);
        if (cap1 && r1 > 1e-5f) pushTri(m, offset + Vec3{0, 0, z1}, p10, p11, c1);
    }
}

void appendFrustumX(iron::WorldMesh& m, Vec3 offset, float x0, float x1, float r0, float r1,
                    int segs, Vec3 color, bool cap0 = false, bool cap1 = false) {
    for (int i = 0; i < segs; ++i) {
        float a0 = 2.f * iron::pi * float(i) / float(segs);
        float a1 = 2.f * iron::pi * float(i + 1) / float(segs);
        float ca0 = std::cos(a0), sa0 = std::sin(a0);
        float ca1 = std::cos(a1), sa1 = std::sin(a1);
        Vec3 p00 = offset + Vec3{x0, ca0 * r0, sa0 * r0};
        Vec3 p01 = offset + Vec3{x0, ca1 * r0, sa1 * r0};
        Vec3 p10 = offset + Vec3{x1, ca0 * r1, sa0 * r1};
        Vec3 p11 = offset + Vec3{x1, ca1 * r1, sa1 * r1};
        pushTri(m, p00, p10, p11, color);
        pushTri(m, p00, p11, p01, color);
        if (cap0 && r0 > 1e-5f) pushTri(m, offset + Vec3{x0, 0, 0}, p01, p00, color);
        if (cap1 && r1 > 1e-5f) pushTri(m, offset + Vec3{x1, 0, 0}, p10, p11, color);
    }
}

void appendSphere(iron::WorldMesh& m, Vec3 center, float radius, int rings, int segs, Vec3 color) {
    for (int r = 0; r < rings; ++r) {
        float phi0 = -iron::pi * 0.5f + iron::pi * float(r) / float(rings);
        float phi1 = -iron::pi * 0.5f + iron::pi * float(r + 1) / float(rings);
        float y0 = std::sin(phi0) * radius, rr0 = std::cos(phi0) * radius;
        float y1 = std::sin(phi1) * radius, rr1 = std::cos(phi1) * radius;
        for (int s = 0; s < segs; ++s) {
            float t0 = 2.f * iron::pi * float(s) / float(segs);
            float t1 = 2.f * iron::pi * float(s + 1) / float(segs);
            Vec3 p00 = center + Vec3{std::cos(t0) * rr0, y0, std::sin(t0) * rr0};
            Vec3 p01 = center + Vec3{std::cos(t1) * rr0, y0, std::sin(t1) * rr0};
            Vec3 p10 = center + Vec3{std::cos(t0) * rr1, y1, std::sin(t0) * rr1};
            Vec3 p11 = center + Vec3{std::cos(t1) * rr1, y1, std::sin(t1) * rr1};
            if (r > 0) pushTri(m, p00, p10, p11, color);
            if (r + 1 < rings) pushTri(m, p00, p11, p01, color);
        }
    }
}

// --- Material palette for procedural ammo & diegetic indicators ---
constexpr Vec3 kDarkSteel{0.11f, 0.12f, 0.14f};
constexpr Vec3 kCavityBlack{0.04f, 0.04f, 0.05f};
constexpr Vec3 kBrass{0.87f, 0.72f, 0.29f};
constexpr Vec3 kBrassRim{0.93f, 0.79f, 0.36f};
constexpr Vec3 kNickel{0.78f, 0.81f, 0.86f};
constexpr Vec3 kNickelRim{0.86f, 0.89f, 0.94f};
constexpr Vec3 kCopper{0.80f, 0.42f, 0.21f};
constexpr Vec3 kBrightCopper{0.90f, 0.50f, 0.24f};
constexpr Vec3 kBronzeFmj{0.74f, 0.47f, 0.25f};
constexpr Vec3 kLead{0.28f, 0.30f, 0.33f};
constexpr Vec3 kGraphite{0.19f, 0.20f, 0.23f};
constexpr Vec3 kSteelBlue{0.24f, 0.45f, 0.72f};
constexpr Vec3 kSafetyRed{0.88f, 0.10f, 0.08f};
constexpr Vec3 kSightBead{1.05f, 0.90f, 0.42f};

iron::WorldMesh buildCrossBoltRedRing() {
    // Single thin flush red anodized collar revealed strictly on the left (-X) side in Fire mode.
    iron::WorldMesh m;
    appendFrustumX(m, {0, 0, 0}, -0.0146f, -0.0124f, 0.0028f, 0.0028f, 10, kSafetyRed);
    return m;
}

iron::WorldMesh buildAmmoMesh(AmmoType ammo, bool spent) {
    iron::WorldMesh m;
    const auto& spec = ballisticSpec(ammo);
    if (spec.isShotgunShell) {
        Vec3 hullColor{0.72f, 0.12f, 0.11f}; // 00 Buckshot: crimson red
        if (ammo == AmmoType::ShotgunBird4) hullColor = {0.14f, 0.46f, 0.20f}; // #4 Birdshot: forest green
        else if (ammo == AmmoType::ShotgunSlug) hullColor = {0.84f, 0.67f, 0.12f}; // Rifled Slug: yellow/black
        float hullLen = spent ? 0.068f : 0.058f;
        float half = hullLen * 0.5f;
        appendFrustumZ(m, {0, 0, 0}, half - 0.0025f, half, 0.0114f, 0.0114f, 12, kBrassRim, true, true);
        appendFrustumZ(m, {0, 0, 0}, half - 0.016f, half - 0.0025f, 0.0103f, 0.0103f, 12, kBrass, false, false);
        Vec3 frontCap = spent ? kCavityBlack : (ammo == AmmoType::ShotgunSlug ? kLead : hullColor * 0.72f);
        appendFrustumZ(m, {0, 0, 0}, -half, half - 0.016f, 0.0101f, 0.0102f, 12, hullColor, true, false, frontCap, hullColor);
        if (ammo == AmmoType::ShotgunSlug) {
            appendFrustumZ(m, {0, 0, 0}, -half + 0.010f, -half + 0.022f, 0.0105f, 0.0105f, 12, kDarkSteel, false, false);
        }
    } else if (spec.weapon == WeaponKind::BoltRifle) {
        // .303 British rimmed bottleneck variants
        float caseLen = 0.056f;
        float half = caseLen * 0.5f;
        appendFrustumZ(m, {0, 0, 0}, half - 0.0022f, half, 0.0069f, 0.0069f, 12, kBrassRim, true, true);
        appendFrustumZ(m, {0, 0, 0}, -half + 0.014f, half - 0.0022f, 0.0056f, 0.0060f, 12, kBrass, false, false);
        appendFrustumZ(m, {0, 0, 0}, -half + 0.008f, -half + 0.014f, 0.0044f, 0.0056f, 12, kBrass, false, false);
        appendFrustumZ(m, {0, 0, 0}, -half, -half + 0.008f, 0.0043f, 0.0044f, 12, kBrass, spent, false, kCavityBlack, kBrass);
        if (!spent) {
            if (ammo == AmmoType::Rifle303SP180) {
                // 180gr Heavy Soft-Point: copper jacket + prominent exposed lead tip
                appendFrustumZ(m, {0, 0, 0}, -half - 0.012f, -half, 0.0038f, 0.0042f, 12, kCopper, false, false);
                appendFrustumZ(m, {0, 0, 0}, -half - 0.022f, -half - 0.012f, 0.0012f, 0.0038f, 12, kLead, true, false, kLead, kLead);
            } else if (ammo == AmmoType::Rifle303Spitzer150) {
                // 150gr High-Velocity Spitzer: sleek bright copper point
                appendFrustumZ(m, {0, 0, 0}, -half - 0.010f, -half, 0.0037f, 0.0042f, 12, kBrightCopper, false, false);
                appendFrustumZ(m, {0, 0, 0}, -half - 0.025f, -half - 0.010f, 0.0004f, 0.0037f, 12, kBrightCopper, true, false, kBrightCopper, kBrightCopper);
            } else {
                // 174gr FMJ: full bronze-copper jacket + steel-blue ID band at neck
                appendFrustumZ(m, {0, 0, 0}, -half + 0.001f, -half + 0.006f, 0.0045f, 0.0045f, 12, kSteelBlue, false, false);
                appendFrustumZ(m, {0, 0, 0}, -half - 0.012f, -half, 0.0038f, 0.0042f, 12, kBronzeFmj, false, false);
                appendFrustumZ(m, {0, 0, 0}, -half - 0.023f, -half - 0.012f, 0.0007f, 0.0038f, 12, kBronzeFmj, true, false, kBronzeFmj, kBronzeFmj);
            }
        }
    } else {
        // .30-30 Win rimmed lever-action variants
        float caseLen = 0.051f;
        float half = caseLen * 0.5f;
        bool subsonic = (ammo == AmmoType::Rifle3030Sub);
        Vec3 caseCol = subsonic ? kNickel : kBrass;
        Vec3 rimCol = subsonic ? kNickelRim : kBrassRim;
        appendFrustumZ(m, {0, 0, 0}, half - 0.0020f, half, 0.0066f, 0.0066f, 12, rimCol, true, true);
        appendFrustumZ(m, {0, 0, 0}, -half + 0.012f, half - 0.0020f, 0.0054f, 0.0056f, 12, caseCol, false, false);
        appendFrustumZ(m, {0, 0, 0}, -half + 0.007f, -half + 0.012f, 0.0043f, 0.0054f, 12, caseCol, false, false);
        appendFrustumZ(m, {0, 0, 0}, -half, -half + 0.007f, 0.0042f, 0.0043f, 12, caseCol, spent, false, kCavityBlack, caseCol);
        if (!spent) {
            if (ammo == AmmoType::Rifle3030FN150) {
                // 150gr Flat-Nose: bright copper flat-tip jacket
                appendFrustumZ(m, {0, 0, 0}, -half - 0.009f, -half, 0.0038f, 0.0041f, 12, kBrightCopper, false, false);
                appendFrustumZ(m, {0, 0, 0}, -half - 0.014f, -half - 0.009f, 0.0022f, 0.0038f, 12, kBrightCopper, true, false, kBrightCopper, kBrightCopper);
            } else if (ammo == AmmoType::Rifle3030SP170) {
                // 170gr Heavy Soft-Point: copper jacket + prominent dark-lead exposed soft point + red cannelure
                appendFrustumZ(m, {0, 0, 0}, -half + 0.001f, -half + 0.005f, 0.0045f, 0.0045f, 12, kSafetyRed, false, false);
                appendFrustumZ(m, {0, 0, 0}, -half - 0.008f, -half, 0.0038f, 0.0041f, 12, kCopper, false, false);
                appendFrustumZ(m, {0, 0, 0}, -half - 0.016f, -half - 0.008f, 0.0020f, 0.0038f, 12, kLead, true, false, kLead, kLead);
            } else {
                // 150gr Subsonic: nickel case + dark graphite coated flat-nose bullet
                appendFrustumZ(m, {0, 0, 0}, -half - 0.009f, -half, 0.0038f, 0.0041f, 12, kGraphite, false, false);
                appendFrustumZ(m, {0, 0, 0}, -half - 0.014f, -half - 0.009f, 0.0023f, 0.0038f, 12, kGraphite, true, false, kGraphite, kGraphite);
            }
        }
    }
    return m;
}

iron::WorldMesh buildGrabRing() {
    iron::WorldMesh m;
    constexpr int segs = 20;
    constexpr float rIn = 0.019f, rOut = 0.0225f;
    constexpr Vec3 warmGlint{1.15f, 0.88f, 0.45f};
    for (int i = 0; i < segs; ++i) {
        float a0 = 2.f * iron::pi * float(i) / float(segs);
        float a1 = 2.f * iron::pi * float(i + 1) / float(segs);
        float c0 = std::cos(a0), s0 = std::sin(a0);
        float c1 = std::cos(a1), s1 = std::sin(a1);
        Vec3 xy00{c0 * rIn, s0 * rIn, 0}, xy01{c1 * rIn, s1 * rIn, 0};
        Vec3 xy10{c0 * rOut, s0 * rOut, 0}, xy11{c1 * rOut, s1 * rOut, 0};
        m.insert(m.end(), {{xy00, warmGlint}, {xy10, warmGlint}, {xy11, warmGlint},
                           {xy00, warmGlint}, {xy11, warmGlint}, {xy01, warmGlint}});
        Vec3 xz00{c0 * rIn, 0, s0 * rIn}, xz01{c1 * rIn, 0, s1 * rIn};
        Vec3 xz10{c0 * rOut, 0, s0 * rOut}, xz11{c1 * rOut, 0, s1 * rOut};
        m.insert(m.end(), {{xz00, warmGlint}, {xz10, warmGlint}, {xz11, warmGlint},
                           {xz00, warmGlint}, {xz11, warmGlint}, {xz01, warmGlint}});
    }
    return m;
}

iron::WorldMesh buildGuideQuad() {
    // 18.4 cm wide x 6.4 cm tall self-lit card facing +Z (matches 368x128 unified 3-line tooltip)
    constexpr float hw = 0.092f;
    constexpr float hh = 0.032f;
    constexpr Vec3 white{1.f, 1.f, 1.f};
    iron::WorldMesh m;
    // Front (+Z)
    m.push_back({{-hw, -hh, 0.f}, white, 0.f, 1.f, 2.f, 0.f});
    m.push_back({{ hw, -hh, 0.f}, white, 1.f, 1.f, 2.f, 0.f});
    m.push_back({{ hw,  hh, 0.f}, white, 1.f, 0.f, 2.f, 0.f});
    m.push_back({{-hw, -hh, 0.f}, white, 0.f, 1.f, 2.f, 0.f});
    m.push_back({{ hw,  hh, 0.f}, white, 1.f, 0.f, 2.f, 0.f});
    m.push_back({{-hw,  hh, 0.f}, white, 0.f, 0.f, 2.f, 0.f});
    return m;
}

// Compact 5x7 uppercase/numeric/symbol bitmap font for the floating 3D ammo-type guide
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
        case '/': return {0x01,0x02,0x02,0x04,0x08,0x08,0x10};
        case '#': return {0x0A,0x0A,0x1F,0x0A,0x1F,0x0A,0x0A};
        case '*': return {0x00,0x00,0x0C,0x0C,0x00,0x00,0x00}; // middle dot bullet
        case ':': return {0x00,0x0C,0x0C,0x00,0x0C,0x0C,0x00};
        case '|': return {0x04,0x04,0x04,0x04,0x04,0x04,0x04};
        default:  return {0x00,0x00,0x00,0x00,0x00,0x00,0x00};
    }
}

std::array<uint8_t, 3> ammoAccentColor(AmmoType ammo) {
    switch (ammo) {
        case AmmoType::Rifle3030FN150:     return {228, 146,  62}; // warm copper-amber
        case AmmoType::Rifle3030SP170:     return {214,  78,  52}; // heavy soft-point red-copper
        case AmmoType::Rifle3030Sub:       return {178, 198, 218}; // nickel-silver subsonic
        case AmmoType::Rifle303SP180:      return {216, 108,  58}; // big-game soft-point
        case AmmoType::Rifle303Spitzer150: return {240, 182,  66}; // high-velocity gold-copper
        case AmmoType::Rifle303FMJ174:     return { 88, 152, 224}; // FMJ steel-blue
        case AmmoType::ShotgunBuck00:      return {212,  46,  42}; // 00 Buck crimson
        case AmmoType::ShotgunBird4:       return { 54, 166,  78}; // #4 Bird forest green
        case AmmoType::ShotgunSlug:        return {232, 188,  42}; // Slug gold-yellow
        default:                           return {210, 180, 120};
    }
}

std::string sanitizeLabel(const char* src) {
    std::string out;
    if (!src) return out;
    for (std::size_t i = 0; src[i] != '\0'; ++i) {
        auto b0 = static_cast<unsigned char>(src[i]);
        // Map UTF-8 middle dot (U+00B7 = 0xC2 0xB7) to our bullet glyph '*'
        if (b0 == 0xC2 && static_cast<unsigned char>(src[i + 1]) == 0xB7) {
            out.push_back('*');
            ++i;
        } else if (b0 < 128) {
            out.push_back(static_cast<char>(b0));
        }
    }
    return out;
}
} // namespace

WeaponArt::WeaponArt(iron::MeshRenderer& renderer) : renderer_(renderer) {
    auto gearDir = std::filesystem::path(assetPath("gear"));
    auto loadPart = [&](const char* filename) {
        return std::make_unique<ActorArt>(renderer_, gearDir / filename);
    };

    // Remodeled CC0 OGA MD3 moving sub-parts (sharing original .tga diffuse maps)
    huntingLever_    = loadPart("hunting_lever.md3");
    huntingHammer_   = loadPart("hunting_hammer.md3");
    huntingBolt_     = loadPart("hunting_bolt.md3");
    huntingGate_     = loadPart("hunting_gate.md3");

    enfieldBolt_     = loadPart("enfield_bolt.md3");
    enfieldMag_      = loadPart("enfield_mag.md3");
    enfieldSafety_   = loadPart("enfield_safety.md3");

    lightningPump_   = loadPart("lightning_pump.md3");
    lightningBolt_   = loadPart("lightning_bolt.md3");
    lightningLifter_ = loadPart("lightning_lifter.md3");
    lightningSafety_ = loadPart("lightning_safety.md3");

    {
        iron::WorldMesh dotMesh;
        appendSphere(dotMesh, {0, 0, 0}, 0.0014f, 4, 8, kSafetyRed);
        boltSafetyDot_ = renderer_.upload(dotMesh);
    }
    {
        iron::WorldMesh beadMesh;
        appendSphere(beadMesh, {0, 0, 0}, 0.0015f, 6, 12, kSightBead);
        sightBead_ = renderer_.upload(beadMesh);
    }
    {
        iron::WorldMesh sgBeadMesh;
        appendSphere(sgBeadMesh, {0, 0, 0}, 0.00185f, 6, 12, kSightBead);
        shotgunBead_ = renderer_.upload(sgBeadMesh);
    }
    crossBoltRedRing_ = renderer_.upload(buildCrossBoltRedRing());

    for (std::size_t i = 0; i < static_cast<std::size_t>(AmmoType::Count); ++i) {
        auto ammo = static_cast<AmmoType>(i);
        ammoMeshes_[i][0] = renderer_.upload(buildAmmoMesh(ammo, true));
        ammoMeshes_[i][1] = renderer_.upload(buildAmmoMesh(ammo, false));
    }
    grabRing_ = renderer_.upload(buildGrabRing());
    guideQuad_ = renderer_.upload(buildGuideQuad());

    glGenTextures(1, &guideTex_);
    updateGuideTexture(AmmoType::Rifle3030FN150, 15, -1);
}

WeaponArt::~WeaponArt() {
    renderer_.release(boltSafetyDot_);
    renderer_.release(sightBead_);
    renderer_.release(shotgunBead_);
    renderer_.release(crossBoltRedRing_);
    for (auto& pair : ammoMeshes_) {
        renderer_.release(pair[0]);
        renderer_.release(pair[1]);
    }
    renderer_.release(grabRing_);
    renderer_.release(guideQuad_);
    if (guideTex_) {
        glDeleteTextures(1, &guideTex_);
        guideTex_ = 0;
    }
}

void WeaponArt::updateGuideTexture(AmmoType ammo, int spare, int slot) const {
    int ammoInt = static_cast<int>(ammo);
    if (ammoInt == cachedGuideAmmo_ && spare == cachedGuideSpare_ && slot == cachedGuideSlot_) {
        return;
    }
    cachedGuideAmmo_ = ammoInt;
    cachedGuideSpare_ = spare;
    cachedGuideSlot_ = slot;

    constexpr int W = 368, H = 128;
    std::vector<uint8_t> rgba(W * H * 4, 0);

    auto putPx = [&](int x, int y, uint8_t r, uint8_t g, uint8_t b, uint8_t a = 255) {
        if (x < 0 || x >= W || y < 0 || y >= H) return;
        size_t idx = (size_t(y) * W + size_t(x)) * 4;
        rgba[idx + 0] = r;
        rgba[idx + 1] = g;
        rgba[idx + 2] = b;
        rgba[idx + 3] = a;
    };
    auto fillRect = [&](int x0, int y0, int x1, int y1, uint8_t r, uint8_t g, uint8_t b, uint8_t a = 255) {
        for (int y = std::max(0, y0); y < std::min(H, y1); ++y)
            for (int x = std::max(0, x0); x < std::min(W, x1); ++x)
                putPx(x, y, r, g, b, a);
    };
    auto drawText = [&](int x, int y, const std::string& text, int scale, uint8_t r, uint8_t g, uint8_t b) {
        int cx = x;
        for (char ch : text) {
            auto rows = glyph5x7(ch);
            for (int ry = 0; ry < 7; ++ry) {
                for (int rx = 0; rx < 5; ++rx) {
                    if (rows[ry] & (1u << (4 - rx))) {
                        fillRect(cx + rx * scale, y + ry * scale,
                                 cx + (rx + 1) * scale, y + (ry + 1) * scale, r, g, b, 255);
                    }
                }
            }
            cx += 6 * scale;
        }
    };

    auto accent = ammoAccentColor(ammo);
    // Dark slate self-lit card with crisp border and left ammo color bar
    fillRect(0, 0, W, H, 18, 22, 26, 255);
    fillRect(0, 0, W, 3, 92, 98, 92, 255);
    fillRect(0, H - 3, W, H, 92, 98, 92, 255);
    fillRect(0, 0, 3, H, 92, 98, 92, 255);
    fillRect(W - 3, 0, W, H, 92, 98, 92, 255);
    fillRect(3, 3, 15, H - 3, accent[0], accent[1], accent[2], 255);

    // Subtle divider line below header
    fillRect(24, 42, W - 14, 44, 56, 62, 66, 255);

    // Unified Line 1: Ammo short title + right-aligned spare count
    std::string title = sanitizeLabel(ammoShortLabel(ammo));
    drawText(24, 14, title, 2, 245, 242, 232);

    std::string countStr = spare > 0 ? ("x" + std::to_string(spare)) : "EMPTY";
    int countW = int(countStr.size()) * 12;
    if (spare > 0) {
        drawText(W - 16 - countW, 14, countStr, 2, accent[0], accent[1], accent[2]);
    } else {
        drawText(W - 16 - countW, 14, countStr, 2, 220, 72, 64);
    }

    // Unified Line 2: Ethical target game line ("GAME: STAG / DOE / BOAR")
    std::string gameLine = "GAME: " + sanitizeLabel(ammoTargetGameLabel(ammo));
    int gameScale = (int(gameLine.size()) * 12 <= W - 36) ? 2 : 1;
    drawText(24, 52, gameLine, gameScale, 172, 218, 154);

    // Unified Line 3: Ballistic spec line ("<PEN>CM PEN | <VEL>M/S | <TRAIT>")
    std::string detail = sanitizeLabel(ammoDetailLabel(ammo));
    int detailScale = (int(detail.size()) * 12 <= W - 36) ? 2 : 1;
    drawText(24, 82, detail, detailScale, 198, 206, 200);

    // Optional 3-pocket indicator strip at bottom when hovering waist belt
    if (slot >= 0 && slot <= 2) {
        for (int s = 0; s < 3; ++s) {
            int bx = W - 78 + s * 22;
            bool active = (s == slot);
            fillRect(bx, H - 16, bx + 16, H - 8,
                     active ? accent[0] : 64,
                     active ? accent[1] : 70,
                     active ? accent[2] : 74, 255);
        }
    }

    glBindTexture(GL_TEXTURE_2D, guideTex_);
    iron::uploadRgbaTexture(W, H, rgba.data(), GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
}

void WeaponArt::drawAmmo(iron::MeshFrame frame, const avp::Matrix& pose, AmmoType ammo, bool spent) const {
    auto idx = static_cast<std::size_t>(ammo);
    if (idx >= ammoMeshes_.size()) return;
    frame.pose = pose;
    renderer_.draw(ammoMeshes_[idx][spent ? 0 : 1], frame);
}

void WeaponArt::drawLeverParts(iron::MeshFrame frame, const avp::Matrix& weaponWorld,
                               float lightYaw, const FirearmState& state) const {
    // 1. Actual OGA finger lever loop pivoting 0..68 deg around exact hinge (0, +0.022, -0.118)
    {
        float leverRad = std::clamp(state.leverPos, 0.f, 1.f) * (68.f * iron::pi / 180.f);
        auto local = avp::multiply(translate({0.f, 0.0220f, -0.1180f}), rotX(leverRad));
        auto f = frame;
        f.pose = avp::multiply(weaponWorld, local);
        huntingLever_->draw(f, 0.f, lightYaw);
    }

    // 2. Actual OGA external hammer pivoting around (0, +0.053, -0.036)
    {
        float targetDeg = (state.hammer == HammerState::FullCock) ? 46.f
                        : (state.hammer == HammerState::HalfCock ? 24.f : 0.f);
        float camDeg = std::clamp((state.leverPos - 0.25f) / 0.60f, 0.f, 1.f) * 46.f;
        float hammerRad = std::max(targetDeg, camDeg) * (iron::pi / 180.f);
        auto local = avp::multiply(translate({0.f, 0.0530f, -0.0360f}), rotX(hammerRad));
        auto f = frame;
        f.pose = avp::multiply(weaponWorld, local);
        huntingHammer_->draw(f, 0.f, lightYaw);
    }

    // 3. Flush right-side loading gate depressing inward along -X
    {
        float push = std::clamp(state.loadingGateDepress, 0.f, 1.f) * 0.0060f;
        auto f = frame;
        f.pose = avp::multiply(weaponWorld, translate({0.0154f - push, 0.0500f, -0.0950f}));
        huntingGate_->draw(f, 0.f, lightYaw);
    }

    // 4. Sliding top breech bolt + visible brass .30-30 round when lever open
    float open = std::clamp(state.leverPos, 0.f, 1.f);
    {
        auto f = frame;
        f.pose = avp::multiply(weaponWorld, translate({0.f, 0.0740f, -0.0880f + open * 0.064f}));
        huntingBolt_->draw(f, 0.f, lightYaw);
    }
    if (open > 0.20f) {
        if (state.chamber != ChamberState::Empty) {
            float extractZ = -0.092f + open * 0.024f;
            drawAmmo(frame, avp::multiply(weaponWorld, translate({0.001f, 0.071f, extractZ})),
                     state.chamberAmmo, state.chamber == ChamberState::Spent);
        } else if (state.magCount > 0) {
            float lift = std::clamp((open - 0.25f) / 0.55f, 0.f, 1.f);
            auto roundLocal = avp::multiply(translate({0.f, 0.055f + lift * 0.016f, -0.088f}),
                                            rotX(0.08f * (1.f - lift)));
            drawAmmo(frame, avp::multiply(weaponWorld, roundLocal), state.topMagAmmo(), false);
        }
    }

    // 5. High-contrast front sight bead centered exactly on aligned sightline (+0.0003, +0.0950, -0.6650)
    {
        auto bf = frame;
        bf.pose = avp::multiply(weaponWorld, translate({0.0003f, 0.0950f, -0.6650f}));
        renderer_.draw(sightBead_, bf);
    }
}

void WeaponArt::drawBoltParts(iron::MeshFrame frame, const avp::Matrix& weaponWorld,
                              float lightYaw, const FirearmState& state) const {
    constexpr float boreX = -0.0042f;
    constexpr float boreY =  0.0615f;

    // 1. Actual OGA Lee-Enfield bolt assembly (0..60 deg lift around bore axis, 0..10.5cm rearward slide)
    float liftRad = std::clamp(state.boltRotate, 0.f, 1.f) * (60.f * iron::pi / 180.f);
    float slideZ = std::clamp(state.boltSlide, 0.f, 1.f) * 0.105f;
    {
        auto local = avp::multiply(translate({boreX, boreY, slideZ}), rotZ(liftRad));
        auto f = frame;
        f.pose = avp::multiply(weaponWorld, local);
        enfieldBolt_->draw(f, 0.f, lightYaw);
    }

    // 2. Visible .303 cartridge in open breech / feedway when bolt pulled back
    if (state.boltSlide > 0.22f) {
        if (state.chamber != ChamberState::Empty) {
            float roundZ = -0.072f + state.boltSlide * 0.048f;
            drawAmmo(frame, avp::multiply(weaponWorld, translate({boreX, boreY, roundZ})),
                     state.chamberAmmo, state.chamber == ChamberState::Spent);
        } else if (state.magInserted && state.magCount > 0) {
            auto roundLocal = avp::multiply(translate({boreX, boreY - 0.008f, -0.074f}), rotX(0.07f));
            drawAmmo(frame, avp::multiply(weaponWorld, roundLocal), state.topMagAmmo(), false);
        }
    }

    // 3. Rear-left safety flag embedded flush into solid left receiver wall (+55 deg Safe, -15 deg Fire + flush red detent)
    {
        float flagRad = state.safetyOn ? (55.f * iron::pi / 180.f) : (-15.f * iron::pi / 180.f);
        auto local = avp::multiply(translate({-0.0165f, 0.0600f, 0.0075f}), rotX(flagRad));
        auto f = frame;
        f.pose = avp::multiply(weaponWorld, local);
        enfieldSafety_->draw(f, 0.f, lightYaw);
        if (!state.safetyOn) {
            auto df = frame;
            df.pose = avp::multiply(weaponWorld, translate({-0.0168f, 0.0595f, 0.0015f}));
            renderer_.draw(boltSafetyDot_, df);
        }
    }

    // 4. Actual OGA Lee-Enfield detachable box magazine seated flush at magwell top
    if (state.magInserted) {
        auto f = frame;
        f.pose = avp::multiply(weaponWorld, translate({boreX, 0.0190f, -0.0766f}));
        enfieldMag_->draw(f, 0.f, lightYaw);
    }

    // 5. High-contrast front sight tip accent centered exactly on aligned sightline (-0.0042, +0.0855, -0.6450)
    {
        auto bf = frame;
        bf.pose = avp::multiply(weaponWorld, translate({-0.0042f, 0.0855f, -0.6450f}));
        renderer_.draw(sightBead_, bf);
    }
}

void WeaponArt::drawPumpParts(iron::MeshFrame frame, const avp::Matrix& weaponWorld,
                              float lightYaw, const FirearmState& state) const {
    float travel = std::clamp(state.pumpTravel, 0.f, 1.f);

    // 1. Actual OGA walnut pump forend sliding 0..8.8 cm cleanly along under-barrel mag tube
    {
        auto f = frame;
        f.pose = avp::multiply(weaponWorld, translate({0.f, 0.0527f, -0.2490f + travel * 0.088f}));
        lightningPump_->draw(f, 0.f, lightYaw);
    }

    // 2. Full-coverage retracting steel breech bolt pivoted at rear of port (Z = -0.0430):
    //    closed (travel=0) fills 100% of port Z[-0.0890..-0.0430]; opening retracts cleanly rearward
    //    via local Z scale (1 - 0.74*travel) to Z[-0.0550..-0.0430] with zero rear overhang.
    const float boltLenScale = 1.f - 0.74f * travel;
    const float boltFrontZ = -0.0430f - 0.0460f * boltLenScale;
    {
        auto f = frame;
        auto local = avp::multiply(translate({0.f, 0.f, -0.0430f}), avp::scaling(1.f, 1.f, boltLenScale));
        f.pose = avp::multiply(weaponWorld, local);
        lightningBolt_->draw(f, 0.f, lightYaw);
    }

    // 3. Visible color-coded 12ga shell strictly inside the open chamber window once bolt opens
    //    wide (travel > 0.45): fits cleanly inside Y[0.060..0.072], Xmax <= +0.0131, and strictly
    //    forward of boltFrontZ so it never clips through the steel bolt or receiver wall.
    if (travel > 0.45f) {
        const float winFront = -0.0885f;
        const float winRear = boltFrontZ - 0.0020f;
        const float winLen = winRear - winFront;
        if (winLen > 0.010f) {
            const float shellCenterZ = 0.5f * (winFront + winRear);
            if (state.chamber != ChamberState::Empty) {
                bool spent = (state.chamber == ChamberState::Spent);
                float baseLen = spent ? 0.068f : 0.058f;
                float sz = std::min(0.48f, winLen / baseLen);
                auto local = avp::multiply(translate({0.0072f, 0.0660f, shellCenterZ}),
                                           avp::scaling(0.52f, 0.52f, sz));
                drawAmmo(frame, avp::multiply(weaponWorld, local), state.chamberAmmo, spent);
            } else if (state.lifterLoaded) {
                float sz = std::min(0.46f, winLen / 0.058f);
                float liftY = 0.0645f + 0.0015f * travel;
                auto local = avp::multiply(translate({0.0072f, liftY, shellCenterZ}),
                                           avp::scaling(0.50f, 0.50f, sz));
                drawAmmo(frame, avp::multiply(weaponWorld, local), state.lifterAmmo, false);
            }
        }
    }

    // 4. Underside shell carrier/lifter flap strictly forward of trigger guard (9.85 mm clearance!)
    {
        float depress = std::max(std::clamp(state.loadingGateDepress, 0.f, 1.f) * 0.55f,
                                 std::clamp((travel - 0.45f) / 0.55f, 0.f, 1.f) * 0.35f);
        auto local = avp::multiply(translate({0.f, 0.0385f, -0.0935f}), rotX(depress));
        auto f = frame;
        f.pose = avp::multiply(weaponWorld, local);
        lightningLifter_->draw(f, 0.f, lightYaw);
    }

    // 5. Cross-bolt safety pin seated flush inside solid upper-mid receiver steel (shifting +-2.2 mm;
    //    single thin red collar emerges only on left -X side when in Fire mode).
    {
        float shiftX = state.safetyOn ? 0.0022f : -0.0022f;
        auto pinPose = avp::multiply(weaponWorld, translate({shiftX, 0.0560f, -0.0300f}));
        auto f = frame;
        f.pose = pinPose;
        lightningSafety_->draw(f, 0.f, lightYaw);
        if (!state.safetyOn) {
            auto rf = frame;
            rf.pose = pinPose;
            renderer_.draw(crossBoltRedRing_, rf);
        }
    }

    // 6. High-contrast shotgun brass bead centered on aligned sightline (+0.0002, +0.0954, -0.6600),
    //    seated cleanly atop the Y=0.09375 m pedestal with zero grazing overlap on side walls.
    {
        auto bf = frame;
        bf.pose = avp::multiply(weaponWorld, translate({0.0002f, 0.0954f, -0.6600f}));
        renderer_.draw(shotgunBead_, bf);
    }
}

void WeaponArt::drawGrabGlint(iron::MeshFrame frame, const avp::Matrix& weaponWorld,
                              const FirearmState& state, const OffhandSnapshot& offhand) const {
    if (offhand.activeGrab != GrabZone::None) return;
    if (offhand.hoveredZone == GrabZone::None || offhand.hoveredZone == GrabZone::AmmoPouch) return;

    const auto& anchors = firearmAnchors(state.kind);
    Vec3 anchor{};
    switch (offhand.hoveredZone) {
    case GrabZone::Forend:
        if (state.kind == WeaponKind::PumpShotgun) {
            anchor = {anchors.forend.x, anchors.forend.y, anchors.forend.z + state.pumpTravel * 0.088f};
        } else {
            anchor = anchors.forend;
        }
        break;
    case GrabZone::LeverLoop: {
        float rad = std::clamp(state.leverPos, 0.f, 1.f) * (68.f * iron::pi / 180.f);
        constexpr float offY = -0.0420f;
        constexpr float offZ =  0.1200f;
        anchor = {0.f,
                  0.0220f + offY * std::cos(rad) - offZ * std::sin(rad),
                 -0.1180f + offY * std::sin(rad) + offZ * std::cos(rad)};
        break;
    }
    case GrabZone::BoltHandle: {
        float rad = std::clamp(state.boltRotate, 0.f, 1.f) * (60.f * iron::pi / 180.f);
        constexpr float ox =  0.0236f;
        constexpr float oy = -0.0033f;
        anchor = {-0.0042f + ox * std::cos(rad) - oy * std::sin(rad),
                   0.0615f + ox * std::sin(rad) + oy * std::cos(rad),
                   0.0161f + state.boltSlide * 0.105f};
        break;
    }
    case GrabZone::MagazineWell:
        anchor = anchors.magwell;
        break;
    case GrabZone::LoadingPort:
        anchor = anchors.loadingPort;
        break;
    case GrabZone::EjectionPort:
        anchor = anchors.ejectionPort;
        break;
    case GrabZone::Safety:
        anchor = anchors.safety;
        break;
    case GrabZone::ActionRelease:
        anchor = anchors.actionRelease;
        break;
    case GrabZone::Hammer:
        anchor = anchors.hammer;
        break;
    case GrabZone::None:
    case GrabZone::AmmoPouch:
        return;
    }

    glEnable(GL_BLEND);
    glDepthMask(GL_FALSE);
    glBlendColor(0, 0, 0, 0.24f);
    glBlendFunc(GL_CONSTANT_ALPHA, GL_ONE_MINUS_CONSTANT_ALPHA);
    frame.tint = {1, 1, 1};
    frame.pose = avp::multiply(weaponWorld, translate(anchor));
    renderer_.draw(grabRing_, frame);
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
}

void WeaponArt::drawPouchBelt(iron::MeshFrame frame, const XrPlayer& player,
                              const OffhandSnapshot& offhand, const FirearmState& state) const {
    if (offhand.carry != OffhandCarry::None) return;

    // Show subtle diegetic 3-pocket waist ammo belt for ALL 3 firearms when offhand approaches pouch
    bool nearPouch = (offhand.hoveredZone == GrabZone::AmmoPouch || offhand.hoveredPouchSlot >= 0);
    if (!nearPouch && player.hands[0].valid) {
        nearPouch = iron::length(player.hands[0].position - player.pouchPos) < 0.26f;
    }
    if (!nearPouch) return;

    // Horizontal body-right axis matching firearms.cpp (headPos -> shoulderPos)
    Vec3 right{player.shoulderPos.x - player.eye.x, 0.f, player.shoulderPos.z - player.eye.z};
    if (iron::length(right) < 1e-4f) {
        right = {player.head[0], 0.f, player.head[2]};
    }
    right = normalizeSafe(right, {1.f, 0.f, 0.f});

    static constexpr float kSlotSpacing = 0.085f;
    auto upright = rotX(-iron::pi * 0.5f); // brass rim at bottom, bullet/hull standing upright

    for (int slot = 0; slot < 3; ++slot) {
        AmmoType slotAmmo = ammoForBeltSlot(state.kind, slot);
        bool hovered = (offhand.hoveredPouchSlot == slot);
        Vec3 pos = player.pouchPos + right * (float(slot - 1) * kSlotSpacing)
                 + Vec3{0.f, hovered ? 0.015f : 0.f, 0.f};
        auto pose = avp::multiply(translate(pos), upright);
        drawAmmo(frame, pose, slotAmmo, false);

        if (hovered) {
            glEnable(GL_BLEND);
            glDepthMask(GL_FALSE);
            glBlendColor(0, 0, 0, 0.28f);
            glBlendFunc(GL_CONSTANT_ALPHA, GL_ONE_MINUS_CONSTANT_ALPHA);
            auto gf = frame;
            gf.tint = {1, 1, 1};
            gf.pose = translate(pos + Vec3{0.f, 0.018f, 0.f});
            renderer_.draw(grabRing_, gf);
            glDisable(GL_BLEND);
            glDepthMask(GL_TRUE);
        }
    }
}

void WeaponArt::drawWeaponParts(iron::MeshFrame frame,
                                const avp::Matrix& weaponWorld,
                                const FirearmState& state,
                                const OffhandSnapshot& offhand) const {
    float lightYaw = yawOfMatrix(weaponWorld);
    switch (state.kind) {
    case WeaponKind::LeverRifle:
        drawLeverParts(frame, weaponWorld, lightYaw, state);
        break;
    case WeaponKind::BoltRifle:
        drawBoltParts(frame, weaponWorld, lightYaw, state);
        break;
    case WeaponKind::PumpShotgun:
        drawPumpParts(frame, weaponWorld, lightYaw, state);
        break;
    }
    drawGrabGlint(frame, weaponWorld, state, offhand);
}

void WeaponArt::drawHeldAmmo(iron::MeshFrame frame,
                             const XrPlayer& player,
                             const OffhandSnapshot& offhand,
                             const FirearmState* activeState) const {
    if (activeState) {
        drawPouchBelt(frame, player, offhand, *activeState);
    }

    if (offhand.carry == OffhandCarry::None) return;
    if (!player.leftValid && !player.hands[0].valid) return;

    Vec3 holdPos{};
    bool havePos = false;
    if (player.arms && player.leftValid) {
        namespace hand = vesper::hands;
        const auto& left = player.arms->at(0);
        Vec3 mid = (left.bones[hand::IndexTip].pose.p + left.bones[hand::ThumbTip].pose.p) * 0.5f;
        auto wp = avp::point(player.space, {mid.x, mid.y, mid.z});
        holdPos = {wp[0], wp[1], wp[2]};
        havePos = true;
    } else if (player.hands[0].valid) {
        holdPos = player.hands[0].pinchPoint;
        havePos = true;
    }
    if (!havePos) return;

    avp::Matrix basis = player.hands[0].valid ? player.hands[0].grip : player.space;
    basis[12] = holdPos.x;
    basis[13] = holdPos.y;
    basis[14] = holdPos.z;

    if (offhand.carry == OffhandCarry::Cartridge) {
        auto orient = avp::multiply(rotY(-0.35f), rotX(0.18f));
        drawAmmo(frame, avp::multiply(basis, orient), offhand.carryAmmo, false);
    } else if (offhand.carry == OffhandCarry::Magazine) {
        // Render the ACTUAL remodeled OGA Lee-Enfield box magazine (enfield_mag.md3) in offhand!
        auto magPose = avp::multiply(basis, translate({0.f, 0.018f, -0.008f}));
        auto mf = frame;
        mf.pose = magPose;
        enfieldMag_->draw(mf, 0.f, yawOfMatrix(magPose));
        if (offhand.carryMagRounds > 0) {
            auto topRound = avp::multiply(magPose, avp::multiply(translate({0.f, 0.003f, -0.002f}), rotX(0.05f)));
            drawAmmo(frame, topRound, activeState ? activeState->topMagAmmo() : AmmoType::Rifle303SP180, false);
        }
    }
}

void WeaponArt::drawAmmoGuide(iron::MeshFrame frame,
                              const XrPlayer& player,
                              const OffhandSnapshot& offhand,
                              const FirearmState& activeState) const {
    if (!offhand.showAmmoGuide || !guideTex_) return;

    int spare = offhand.ammoGuideSpare >= 0 ? offhand.ammoGuideSpare : activeState.spareAmmo;
    updateGuideTexture(offhand.ammoGuideType, spare, offhand.ammoGuideSlot);

    // Position compact floating guide ~9.5 cm above the exact shell/ammo grab point
    Vec3 cardPos = offhand.ammoGuideWorldPos + Vec3{0.f, 0.095f, 0.f};

    // Billboard cleanly toward player's eye (+Z normal of quad points toward eye)
    Vec3 toEye = player.eye - cardPos;
    Vec3 fwd = normalizeSafe(toEye, {0.f, 0.f, 1.f});
    Vec3 right = normalizeSafe(iron::cross({0.f, 1.f, 0.f}, fwd), {1.f, 0.f, 0.f});
    Vec3 up = normalizeSafe(iron::cross(fwd, right), {0.f, 1.f, 0.f});

    avp::Matrix pose{
        right.x, right.y, right.z, 0.f,
        up.x,    up.y,    up.z,    0.f,
        fwd.x,   fwd.y,   fwd.z,   0.f,
        cardPos.x, cardPos.y, cardPos.z, 1.f
    };

    auto gf = frame;
    gf.pose = pose;
    gf.tint = {1.f, 1.f, 1.f};
    gf.gain = 1.f;
    gf.fogDensity = 0.f;
    gf.psxAtlas = guideTex_;
    renderer_.draw(guideQuad_, gf);
}

} // namespace reserve
