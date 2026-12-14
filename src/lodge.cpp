#include "lodge.hpp"
#include "hunting_lure.hpp"
#include "paths.hpp"
#include "graphics.hpp"
#include "habitat/habitat.hpp"
#include "texture_mips.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <stdexcept>

namespace reserve {
namespace {
using iron::Vec3;

constexpr float kRoomHalfW = 3.30f;
constexpr float kRoomHalfD = 2.45f;
constexpr float kEaveY     = 2.45f;
constexpr float kPeakY     = 3.25f;
constexpr float kNorthWall = -kRoomHalfD;
constexpr float kSouthWall =  kRoomHalfD;
constexpr float kMirrorX   =  0.56f;
constexpr float kMirrorY   =  1.40f;
constexpr float kMirrorZ   =  kSouthWall - 0.14f;
constexpr float kWardrobeX = -0.62f;
constexpr float kWardrobeY =  1.46f;
constexpr float kWardrobeZ =  kSouthWall - 0.14f;
// Ammo bench sits cleanly forward of protruding North log wall bellies (kNorthWall + 0.132 m)
constexpr float kAmmoBenchBackZ  = kNorthWall + 0.17f;
constexpr float kAmmoBenchFrontZ = kNorthWall + 0.72f;
constexpr float kAmmoTrayZ       = (kAmmoBenchBackZ + kAmmoBenchFrontZ) * 0.5f;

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

Vec3 matPos(const avp::Matrix& m) { return {m[12], m[13], m[14]}; }
Vec3 matFwd(const avp::Matrix& m) { return {-m[8], -m[9], -m[10]}; }

// --- Per-Vertex Gouraud Cabin Shading (matches Reserve's smooth vertex-shaded aesthetic) ---

float roomAO(Vec3 p) {
    float dx = std::max(0.f, kRoomHalfW - std::abs(p.x));
    float dz = std::max(0.f, kRoomHalfD - std::abs(p.z));
    float dyFloor = std::max(0.f, p.y);
    float dyEave  = std::max(0.f, kEaveY - p.y);
    // Soft ambient occlusion darkening along floor-wall seams, vertical corners, and ceiling eaves
    float wallCorner = 1.f - 0.24f * std::exp(-dx * 2.4f) * std::exp(-dz * 2.4f);
    float floorCrease = 1.f - 0.18f * std::exp(-dyFloor * 3.8f) * std::max(std::exp(-dx * 2.6f), std::exp(-dz * 2.6f));
    float ceilCrease  = 1.f - 0.16f * std::exp(-dyEave * 3.0f) * std::exp(-dx * 2.0f);
    return std::clamp(wallCorner * floorCrease * ceilCrease, 0.45f, 1.f);
}

Vec3 shadeCabinVertex(Vec3 pos, Vec3 normal, Vec3 baseColor, bool exterior = false) {
    Vec3 n = normalizeSafe(normal, {0, 1, 0});
    if (exterior) {
        // Cool twilight moonlight + warm horizon rim outside the cabin window
        Vec3 moonDir = normalizeSafe({-0.45f, 0.72f, -0.52f});
        float ndl = std::clamp(iron::dot(n, moonDir) * 0.5f + 0.5f, 0.f, 1.f);
        Vec3 light = Vec3{0.34f, 0.42f, 0.56f} * (0.45f + 0.55f * ndl)
                   + Vec3{0.26f, 0.19f, 0.14f} * std::clamp(1.f - std::abs(n.y), 0.f, 1.f) * 0.35f;
        return {baseColor.x * light.x, baseColor.y * light.y, baseColor.z * light.z};
    }

    // 1. Warm Stone Fireplace point light (West wall)
    constexpr Vec3 hearthPos{-2.82f, 0.52f, 0.20f};
    Vec3 toHearth = hearthPos - pos;
    float dH = iron::length(toHearth);
    Vec3 hDir = (dH > 1e-4f) ? (toHearth * (1.f / dH)) : Vec3{1, 0, 0};
    float hDot = std::clamp(iron::dot(n, hDir) * 0.65f + 0.35f, 0.f, 1.f);
    float hAtten = 1.f / (1.f + 0.24f * dH * dH);
    Vec3 hearthLight = Vec3{1.12f, 0.56f, 0.22f} * (hDot * hAtten);

    // 2. Warm Overhead Cabin Lantern key light
    constexpr Vec3 lampPos{-0.15f, 2.55f, -0.45f};
    Vec3 toLamp = lampPos - pos;
    float dL = iron::length(toLamp);
    Vec3 lDir = (dL > 1e-4f) ? (toLamp * (1.f / dL)) : Vec3{0, 1, 0};
    float lDot = std::clamp(iron::dot(n, lDir) * 0.62f + 0.38f, 0.f, 1.f);
    float lAtten = 1.f / (1.f + 0.085f * dL * dL);
    Vec3 lampLight = Vec3{0.78f, 0.69f, 0.55f} * (lDot * lAtten);

    // 3. Cool Twilight Window fill light (East wall)
    constexpr Vec3 winPos{3.15f, 1.55f, 0.04f};
    Vec3 toWin = winPos - pos;
    float dW = iron::length(toWin);
    Vec3 wDir = (dW > 1e-4f) ? (toWin * (1.f / dW)) : Vec3{-1, 0, 0};
    float wDot = std::clamp(iron::dot(n, wDir) * 0.60f + 0.40f, 0.f, 1.f);
    float wAtten = 1.f / (1.f + 0.16f * dW * dW);
    Vec3 winLight = Vec3{0.28f, 0.38f, 0.54f} * (wDot * wAtten);

    // 4. Warm brass vanity sconce lamp above the South-wall mirror & wardrobe board
    constexpr Vec3 vanPos{0.08f, 2.16f, kSouthWall - 0.24f};
    Vec3 toVan = vanPos - pos;
    float dV = iron::length(toVan);
    Vec3 vDir = (dV > 1e-4f) ? (toVan * (1.f / dV)) : Vec3{0, 0, 1};
    float vDot = std::clamp(iron::dot(n, vDir) * 0.65f + 0.35f, 0.f, 1.f);
    float vAtten = 1.f / (1.f + 0.22f * dV * dV);
    Vec3 vanLight = Vec3{0.62f, 0.49f, 0.32f} * (vDot * vAtten);

    // 5. Soft ambient hemisphere + analytical room AO + subtle organic grain
    float hemi = 0.5f + 0.5f * n.y;
    Vec3 amb = Vec3{0.18f + 0.10f * hemi, 0.16f + 0.09f * hemi, 0.14f + 0.08f * hemi};
    float ao = roomAO(pos);
    float grain = 0.96f + 0.04f * std::sin(pos.x * 9.7f + pos.y * 6.3f + pos.z * 8.1f);

    Vec3 total = (amb + hearthLight + lampLight + winLight + vanLight) * (ao * grain);
    return {
        std::clamp(baseColor.x * total.x, 0.f, 1.35f),
        std::clamp(baseColor.y * total.y, 0.f, 1.35f),
        std::clamp(baseColor.z * total.z, 0.f, 1.35f)
    };
}

void pushGouraudTri(iron::WorldMesh& m, Vec3 pa, Vec3 na, Vec3 pb, Vec3 nb, Vec3 pc, Vec3 nc,
                    Vec3 colA, Vec3 colB, Vec3 colC, bool exterior = false) {
    m.push_back({pa, shadeCabinVertex(pa, na, colA, exterior)});
    m.push_back({pb, shadeCabinVertex(pb, nb, colB, exterior)});
    m.push_back({pc, shadeCabinVertex(pc, nc, colC, exterior)});
}

void pushGouraudQuad(iron::WorldMesh& m,
                     Vec3 pa, Vec3 na, Vec3 pb, Vec3 nb, Vec3 pc, Vec3 nc, Vec3 pd, Vec3 nd,
                     Vec3 col, bool exterior = false) {
    pushGouraudTri(m, pa, na, pb, nb, pc, nc, col, col, col, exterior);
    pushGouraudTri(m, pa, na, pc, nc, pd, nd, col, col, col, exterior);
}

// Subdivided Gouraud-shaded box so hearth glow & room AO interpolate smoothly across every face
void appendGouraudBox(iron::WorldMesh& m, Vec3 lo, Vec3 hi, Vec3 color,
                      int subX = 1, int subY = 1, int subZ = 1, bool exterior = false) {
    auto face = [&](Vec3 o, Vec3 uAxis, Vec3 vAxis, Vec3 n, int su, int sv) {
        for (int iv = 0; iv < sv; ++iv) {
            float v0 = float(iv) / float(sv), v1 = float(iv + 1) / float(sv);
            for (int iu = 0; iu < su; ++iu) {
                float u0 = float(iu) / float(su), u1 = float(iu + 1) / float(su);
                Vec3 a = o + uAxis * u0 + vAxis * v0;
                Vec3 b = o + uAxis * u1 + vAxis * v0;
                Vec3 c = o + uAxis * u1 + vAxis * v1;
                Vec3 d = o + uAxis * u0 + vAxis * v1;
                pushGouraudQuad(m, a, n, b, n, c, n, d, n, color, exterior);
            }
        }
    };
    Vec3 sz = hi - lo;
    face({lo.x, lo.y, hi.z}, {sz.x, 0, 0}, {0, sz.y, 0}, { 0,  0,  1}, subX, subY); // +Z
    face({hi.x, lo.y, lo.z}, {-sz.x, 0, 0}, {0, sz.y, 0}, { 0,  0, -1}, subX, subY); // -Z
    face({hi.x, lo.y, hi.z}, {0, 0, -sz.z}, {0, sz.y, 0}, { 1,  0,  0}, subZ, subY); // +X
    face({lo.x, lo.y, lo.z}, {0, 0,  sz.z}, {0, sz.y, 0}, {-1,  0,  0}, subZ, subY); // -X
    face({lo.x, hi.y, hi.z}, {sz.x, 0, 0}, {0, 0, -sz.z}, { 0,  1,  0}, subX, subZ); // +Y
    face({lo.x, lo.y, lo.z}, {sz.x, 0, 0}, {0, 0,  sz.z}, { 0, -1,  0}, subX, subZ); // -Y
}

void appendOrientedBox(iron::WorldMesh& m, const avp::Matrix& pose, Vec3 lo, Vec3 hi, Vec3 baseColor) {
    auto xfP = [&](Vec3 p) -> Vec3 {
        auto r = avp::point(pose, {p.x, p.y, p.z});
        return {r[0], r[1], r[2]};
    };
    auto xfN = [&](Vec3 n) -> Vec3 {
        return normalizeSafe({
            pose[0] * n.x + pose[4] * n.y + pose[8]  * n.z,
            pose[1] * n.x + pose[5] * n.y + pose[9]  * n.z,
            pose[2] * n.x + pose[6] * n.y + pose[10] * n.z
        });
    };
    Vec3 c[8] = {
        xfP({lo.x, lo.y, lo.z}), xfP({hi.x, lo.y, lo.z}),
        xfP({hi.x, hi.y, lo.z}), xfP({lo.x, hi.y, lo.z}),
        xfP({lo.x, lo.y, hi.z}), xfP({hi.x, lo.y, hi.z}),
        xfP({hi.x, hi.y, hi.z}), xfP({lo.x, hi.y, hi.z})
    };
    auto face = [&](int a, int b, int cc, int d, Vec3 nLocal) {
        Vec3 n = xfN(nLocal);
        pushGouraudQuad(m, c[a], n, c[b], n, c[cc], n, c[d], n, baseColor);
    };
    face(4, 5, 6, 7, { 0,  0,  1});
    face(1, 0, 3, 2, { 0,  0, -1});
    face(0, 4, 7, 3, {-1,  0,  0});
    face(5, 1, 2, 6, { 1,  0,  0});
    face(0, 1, 5, 4, { 0, -1,  0});
    face(3, 7, 6, 2, { 0,  1,  0});
}

// Rounded cylindrical smooth-normal log/beam between a and b (true Gouraud highlight curvature!)
void appendGouraudCylinder(iron::WorldMesh& m, Vec3 a, Vec3 b, float rA, float rB,
                           int radialSegs, int lenSegs, Vec3 color, bool capA = true, bool capB = true,
                           bool exterior = false) {
    Vec3 axis = b - a;
    float len = iron::length(axis);
    if (len < 1e-5f) return;
    Vec3 dir = axis * (1.f / len);
    Vec3 ref = (std::abs(dir.y) < 0.85f) ? Vec3{0, 1, 0} : Vec3{1, 0, 0};
    Vec3 u = normalizeSafe(iron::cross(ref, dir), {1, 0, 0});
    Vec3 v = iron::cross(dir, u);

    for (int il = 0; il < lenSegs; ++il) {
        float t0 = float(il) / float(lenSegs);
        float t1 = float(il + 1) / float(lenSegs);
        Vec3 c0 = a + axis * t0;
        Vec3 c1 = a + axis * t1;
        float rr0 = std::lerp(rA, rB, t0);
        float rr1 = std::lerp(rA, rB, t1);
        for (int i = 0; i < radialSegs; ++i) {
            float a0 = 2.f * iron::pi * float(i) / float(radialSegs);
            float a1 = 2.f * iron::pi * float(i + 1) / float(radialSegs);
            Vec3 n0 = u * std::cos(a0) + v * std::sin(a0);
            Vec3 n1 = u * std::cos(a1) + v * std::sin(a1);
            Vec3 p00 = c0 + n0 * rr0, p01 = c0 + n1 * rr0;
            Vec3 p10 = c1 + n0 * rr1, p11 = c1 + n1 * rr1;
            pushGouraudQuad(m, p00, n0, p10, n0, p11, n1, p01, n1, color, exterior);
        }
    }
    if (capA && rA > 1e-5f) {
        Vec3 nA = dir * -1.f;
        for (int i = 0; i < radialSegs; ++i) {
            float a0 = 2.f * iron::pi * float(i) / float(radialSegs);
            float a1 = 2.f * iron::pi * float(i + 1) / float(radialSegs);
            Vec3 p0 = a + (u * std::cos(a0) + v * std::sin(a0)) * rA;
            Vec3 p1 = a + (u * std::cos(a1) + v * std::sin(a1)) * rA;
            pushGouraudTri(m, a, nA, p1, nA, p0, nA, color, color, color, exterior);
        }
    }
    if (capB && rB > 1e-5f) {
        Vec3 nB = dir;
        for (int i = 0; i < radialSegs; ++i) {
            float a0 = 2.f * iron::pi * float(i) / float(radialSegs);
            float a1 = 2.f * iron::pi * float(i + 1) / float(radialSegs);
            Vec3 p0 = b + (u * std::cos(a0) + v * std::sin(a0)) * rB;
            Vec3 p1 = b + (u * std::cos(a1) + v * std::sin(a1)) * rB;
            pushGouraudTri(m, b, nB, p0, nB, p1, nB, color, color, color, exterior);
        }
    }
}

// Smooth Gouraud-shaded beveled river stone block for masonry fireplace courses
void appendStoneBlock(iron::WorldMesh& m, Vec3 lo, Vec3 hi, Vec3 col) {
    Vec3 ctr = (lo + hi) * 0.5f;
    Vec3 half = (hi - lo) * 0.5f;
    // Slight chamfered normal blending toward outward corner directions gives rounded river-stone look
    Vec3 v[8] = {
        {lo.x, lo.y, lo.z}, {hi.x, lo.y, lo.z}, {hi.x, hi.y, lo.z}, {lo.x, hi.y, lo.z},
        {lo.x, lo.y, hi.z}, {hi.x, lo.y, hi.z}, {hi.x, hi.y, hi.z}, {lo.x, hi.y, hi.z}
    };
    Vec3 vn[8];
    for (int i = 0; i < 8; ++i) {
        Vec3 d = v[i] - ctr;
        vn[i] = normalizeSafe({d.x / std::max(0.01f, half.x),
                               d.y / std::max(0.01f, half.y),
                               d.z / std::max(0.01f, half.z)});
    }
    auto q = [&](int a, int b, int c, int d, Vec3 fn) {
        Vec3 na = normalizeSafe(fn * 0.65f + vn[a] * 0.35f);
        Vec3 nb = normalizeSafe(fn * 0.65f + vn[b] * 0.35f);
        Vec3 nc = normalizeSafe(fn * 0.65f + vn[c] * 0.35f);
        Vec3 nd = normalizeSafe(fn * 0.65f + vn[d] * 0.35f);
        pushGouraudQuad(m, v[a], na, v[b], nb, v[c], nc, v[d], nd, col);
    };
    q(0, 3, 2, 1, { 0,  0, -1});
    q(4, 5, 6, 7, { 0,  0,  1});
    q(0, 4, 7, 3, {-1,  0,  0});
    q(1, 2, 6, 5, { 1,  0,  0});
    q(0, 1, 5, 4, { 0, -1,  0});
    q(3, 7, 6, 2, { 0,  1,  0});
}

// Full-scale outdoor 3D Gouraud-shaded spruce tree for real stereo-depth window vista
void appendVistaSpruce(iron::WorldMesh& m, Vec3 base, float height, float crownR, float haze = 0.f) {
    Vec3 hazeCol{0.26f, 0.34f, 0.46f};
    auto mixHaze = [&](Vec3 c) -> Vec3 {
        return c * (1.f - haze) + hazeCol * haze;
    };
    Vec3 bark = mixHaze({0.21f, 0.14f, 0.09f});
    Vec3 needleA = mixHaze({0.11f, 0.24f, 0.15f});
    Vec3 needleB = mixHaze({0.08f, 0.19f, 0.12f});
    Vec3 sunDir = normalizeSafe({0.70f, 0.52f, -0.45f});
    auto shadeExt = [&](Vec3 n, Vec3 col) -> Vec3 {
        float nd = std::max(0.f, iron::dot(n, sunDir));
        float up = n.y * 0.5f + 0.5f;
        Vec3 light = Vec3{0.40f, 0.46f, 0.58f} * (0.62f + 0.38f * up) +
                     Vec3{0.82f, 0.58f, 0.38f} * (nd * 0.62f);
        return {col.x * light.x, col.y * light.y, col.z * light.z};
    };

    // Tapered trunk cleanly contained inside upper canopy (0.76 * height)
    appendGouraudCylinder(m, base, base + Vec3{0.f, height * 0.76f, 0.f},
                          crownR * 0.13f, crownR * 0.03f, 6, 2, bark, false, false, true);
    for (int tier = 0; tier < 4; ++tier) {
        float y0 = base.y + height * (0.18f + float(tier) * 0.20f);
        float y1 = y0 + height * (0.31f - float(tier) * 0.025f);
        float r0 = crownR * (1.02f - float(tier) * 0.22f);
        Vec3 apex{base.x, y1, base.z};
        Vec3 col = (tier & 1) ? needleA : needleB;
        Vec3 cApex = shadeExt({0, 1, 0}, col * 1.15f);
        constexpr int segs = 7;
        for (int i = 0; i < segs; ++i) {
            float a0 = 2.f * iron::pi * float(i) / float(segs);
            float a1 = 2.f * iron::pi * float(i + 1) / float(segs);
            Vec3 p0{base.x + std::cos(a0) * r0, y0, base.z + std::sin(a0) * r0};
            Vec3 p1{base.x + std::cos(a1) * r0, y0, base.z + std::sin(a1) * r0};
            Vec3 n0 = normalizeSafe({std::cos(a0), 0.42f, std::sin(a0)});
            Vec3 n1 = normalizeSafe({std::cos(a1), 0.42f, std::sin(a1)});
            m.push_back({p0, shadeExt(n0, col)});
            m.push_back({apex, cApex});
            m.push_back({p1, shadeExt(n1, col)});
        }
    }
}

iron::WorldMesh buildCabinMesh() {
    iron::WorldMesh m;
    constexpr Vec3 floorA{0.42f, 0.28f, 0.16f};
    constexpr Vec3 floorB{0.36f, 0.24f, 0.14f};
    constexpr Vec3 rugOuter{0.40f, 0.15f, 0.12f};
    constexpr Vec3 rugMid{0.52f, 0.34f, 0.18f};
    constexpr Vec3 rugInner{0.34f, 0.24f, 0.16f};
    constexpr Vec3 logA{0.46f, 0.30f, 0.17f};
    constexpr Vec3 logB{0.40f, 0.26f, 0.14f};
    constexpr Vec3 chink{0.18f, 0.13f, 0.09f};
    constexpr Vec3 darkOak{0.26f, 0.17f, 0.10f};
    constexpr Vec3 cedarRoof{0.32f, 0.21f, 0.13f};
    constexpr Vec3 rackWood{0.28f, 0.18f, 0.10f};
    constexpr Vec3 trayWood{0.34f, 0.22f, 0.12f};
    constexpr Vec3 brass{0.84f, 0.66f, 0.26f};
    constexpr Vec3 ironDark{0.12f, 0.12f, 0.13f};
    constexpr Vec3 soot{0.07f, 0.06f, 0.06f};
    constexpr Vec3 charred{0.16f, 0.11f, 0.08f};
    constexpr Vec3 stonePal[3] = {
        {0.38f, 0.37f, 0.35f},
        {0.31f, 0.32f, 0.31f},
        {0.43f, 0.38f, 0.33f}
    };

    constexpr float W = kRoomHalfW;
    constexpr float D = kRoomHalfD;

    // 1. Subdivided Gouraud Plank Floor (14 x 10 grid -> smooth hearth glow pool & edge AO)
    constexpr int planks = 14, zSegs = 10;
    for (int i = 0; i < planks; ++i) {
        float x0 = -W + (2.f * W * float(i)) / float(planks);
        float x1 = -W + (2.f * W * float(i + 1)) / float(planks);
        Vec3 col = (i & 1) ? floorA : floorB;
        col = col * (0.94f + 0.06f * std::sin(float(i) * 1.9f));
        for (int j = 0; j < zSegs; ++j) {
            float z0 = -D + (2.f * D * float(j)) / float(zSegs);
            float z1 = -D + (2.f * D * float(j + 1)) / float(zSegs);
            pushGouraudQuad(m,
                            {x0, 0.f, z0}, {0, 1, 0},
                            {x0, 0.f, z1}, {0, 1, 0},
                            {x1, 0.f, z1}, {0, 1, 0},
                            {x1, 0.f, z0}, {0, 1, 0}, col);
        }
    }
    // Layered woven hunter's hearth rug (subdivided for smooth hearth warmth)
    appendGouraudBox(m, {-1.65f, 0.002f, -1.45f}, {1.65f, 0.010f, 1.30f}, rugOuter, 6, 1, 5);
    appendGouraudBox(m, {-1.46f, 0.004f, -1.26f}, {1.46f, 0.013f, 1.11f}, rugMid,   5, 1, 4);
    appendGouraudBox(m, {-1.26f, 0.006f, -1.06f}, {1.26f, 0.015f, 0.91f}, rugInner, 4, 1, 4);

    // 2. Rounded Smooth-Normal Stacked Timber Log Walls (8-seg cylindrical logs + chinking)
    constexpr int tiers = 8;
    float logH = kEaveY / float(tiers);
    float logR = logH * 0.56f;
    // Solid chinking backing behind log seams so zero exterior bleed occurs
    appendGouraudBox(m, {-W - 0.14f, 0.f, -D - 0.14f}, {W + 0.14f, kEaveY, -D - 0.06f}, chink, 6, 3, 1);
    appendGouraudBox(m, {-W - 0.14f, 0.f,  D + 0.06f}, {W + 0.14f, kEaveY,  D + 0.14f}, chink, 6, 3, 1);
    appendGouraudBox(m, {-W - 0.14f, 0.f, -D - 0.06f}, {-W - 0.06f, kEaveY, D + 0.06f}, chink, 1, 3, 5);
    // East wall chinking around window opening (Z[-0.88..+0.92], Y[1.02..2.08])
    appendGouraudBox(m, {W + 0.06f, 0.f,   -D}, {W + 0.14f, 1.02f,  D},     chink, 1, 2, 5);
    appendGouraudBox(m, {W + 0.06f, 2.08f, -D}, {W + 0.14f, kEaveY, D},     chink, 1, 1, 5);
    appendGouraudBox(m, {W + 0.06f, 1.02f, -D}, {W + 0.14f, 2.08f, -0.88f}, chink, 1, 2, 2);
    appendGouraudBox(m, {W + 0.06f, 1.02f, 0.92f}, {W + 0.14f, 2.08f, D},   chink, 1, 2, 2);

    for (int t = 0; t < tiers; ++t) {
        float cy = (float(t) + 0.5f) * logH;
        Vec3 col = (t & 1) ? logA : logB;
        // North wall (-Z) & South wall (+Z)
        appendGouraudCylinder(m, {-W, cy, -D - 0.04f}, {W, cy, -D - 0.04f}, logR, logR, 8, 8, col, false, false);
        appendGouraudCylinder(m, {-W, cy,  D + 0.04f}, {W, cy,  D + 0.04f}, logR, logR, 8, 8, col, false, false);
        // West wall (-X)
        appendGouraudCylinder(m, {-W - 0.04f, cy, -D}, {-W - 0.04f, cy, D}, logR, logR, 8, 6, col, false, false);
        // East wall (+X): split around recessed window opening
        bool inWinY = (cy + logR * 0.6f > 1.02f && cy - logR * 0.6f < 2.08f);
        if (!inWinY) {
            appendGouraudCylinder(m, {W + 0.04f, cy, -D}, {W + 0.04f, cy, D}, logR, logR, 8, 6, col, false, false);
        } else {
            appendGouraudCylinder(m, {W + 0.04f, cy, -D},    {W + 0.04f, cy, -0.88f}, logR, logR, 8, 2, col, false, true);
            appendGouraudCylinder(m, {W + 0.04f, cy, 0.92f}, {W + 0.04f, cy,  D},     logR, logR, 8, 2, col, true, false);
        }
    }
    // Rounded vertical corner log posts
    for (float sx : {-W + 0.04f, W - 0.04f}) {
        for (float sz : {-D + 0.04f, D - 0.04f}) {
            appendGouraudCylinder(m, {sx, 0.f, sz}, {sx, kEaveY + 0.04f, sz}, 0.11f, 0.11f, 8, 4, darkOak, false, false);
        }
    }
    // North & South pitched timber gable ends (horizontal gable logs + solid sealed gable backing)
    for (int g = 0; g < 3; ++g) {
        float gy = kEaveY + 0.14f + float(g) * 0.25f;
        float span = std::max(0.45f, (W + 0.10f) * (1.f - (gy - kEaveY) / (kPeakY - kEaveY)));
        Vec3 col = (g & 1) ? logA : logB;
        appendGouraudCylinder(m, {-span, gy, -D - 0.02f}, {span, gy, -D - 0.02f}, 0.135f, 0.135f, 7, 5, col, false, false);
        appendGouraudCylinder(m, {-span, gy,  D + 0.02f}, {span, gy,  D + 0.02f}, 0.135f, 0.135f, 7, 5, col, false, false);
    }
    // Sealed gable backing triangles (both windings so zero void peek-through at eaves)
    {
        Vec3 nA{-W - 0.18f, kEaveY - 0.08f, -D - 0.06f};
        Vec3 nB{ W + 0.18f, kEaveY - 0.08f, -D - 0.06f};
        Vec3 nC{ 0.f,       kPeakY + 0.06f, -D - 0.06f};
        pushGouraudTri(m, nA, {0, 0, 1}, nB, {0, 0, 1}, nC, {0, 0, 1}, chink, chink, chink);
        pushGouraudTri(m, nB, {0, 0, 1}, nA, {0, 0, 1}, nC, {0, 0, 1}, chink, chink, chink);
        Vec3 sA{ W + 0.18f, kEaveY - 0.08f,  D + 0.06f};
        Vec3 sB{-W - 0.18f, kEaveY - 0.08f,  D + 0.06f};
        Vec3 sC{ 0.f,       kPeakY + 0.06f,  D + 0.06f};
        pushGouraudTri(m, sA, {0, 0, -1}, sB, {0, 0, -1}, sC, {0, 0, -1}, chink, chink, chink);
        pushGouraudTri(m, sB, {0, 0, -1}, sA, {0, 0, -1}, sC, {0, 0, -1}, chink, chink, chink);
    }

    // 3. Pitched Gouraud Cedar Roof Slopes (overhanging walls cleanly) + Ridge Beam & Rafters
    {
        Vec3 nLeft = normalizeSafe({kPeakY - kEaveY, -W, 0.f});
        Vec3 nRight = normalizeSafe({-(kPeakY - kEaveY), -W, 0.f});
        constexpr float roofOverX = 0.22f;
        constexpr float roofOverZ = 0.18f;
        float eaveDrop = (kPeakY - kEaveY) * (roofOverX / W);
        constexpr int rs = 4;
        for (int iz = 0; iz < rs; ++iz) {
            float z0 = -(D + roofOverZ) + (2.f * (D + roofOverZ) * float(iz)) / float(rs);
            float z1 = -(D + roofOverZ) + (2.f * (D + roofOverZ) * float(iz + 1)) / float(rs);
            pushGouraudQuad(m, {-W - roofOverX, kEaveY - eaveDrop, z0}, nLeft,
                            {-W - roofOverX, kEaveY - eaveDrop, z1}, nLeft,
                            {0.f, kPeakY, z1}, nLeft, {0.f, kPeakY, z0}, nLeft, cedarRoof);
            pushGouraudQuad(m, {0.f, kPeakY, z0}, nRight, {0.f, kPeakY, z1}, nRight,
                            {W + roofOverX, kEaveY - eaveDrop, z1}, nRight,
                            {W + roofOverX, kEaveY - eaveDrop, z0}, nRight, cedarRoof);
        }
        appendGouraudCylinder(m, {0.f, kPeakY - 0.09f, -D}, {0.f, kPeakY - 0.09f, D}, 0.10f, 0.10f, 8, 5, darkOak, false, false);
        for (float rz : {-1.85f, -0.62f, 0.62f, 1.85f}) {
            appendGouraudCylinder(m, {-W + 0.05f, kEaveY - 0.08f, rz}, {W - 0.05f, kEaveY - 0.08f, rz}, 0.075f, 0.075f, 7, 5, darkOak, false, false);
            appendGouraudCylinder(m, {0.f, kEaveY - 0.06f, rz}, {0.f, kPeakY - 0.10f, rz}, 0.065f, 0.065f, 7, 2, darkOak, false, false);
        }
        // Overhead hanging wrought-iron & brass cabin lantern
        appendGouraudCylinder(m, {-0.15f, kPeakY - 0.12f, -0.45f}, {-0.15f, 2.58f, -0.45f}, 0.010f, 0.010f, 6, 1, ironDark, false, false);
        appendGouraudCylinder(m, {-0.15f, 2.58f, -0.45f}, {-0.15f, 2.48f, -0.45f}, 0.04f, 0.16f, 10, 1, ironDark, true, true);
        appendGouraudCylinder(m, {-0.15f, 2.48f, -0.45f}, {-0.15f, 2.34f, -0.45f}, 0.065f, 0.055f, 10, 1, {1.25f, 1.05f, 0.65f}, true, true);
    }

    // 4. High-Fidelity Coursed River-Stone Fireplace (West Wall, X = -W..-2.58, Z = -0.78..+1.18)
    {
        // Raised coursed-stone hearth apron (5 beveled stones across Z)
        for (int i = 0; i < 5; ++i) {
            float z0 = -0.82f + float(i) * 0.41f;
            float z1 = z0 + 0.39f;
            appendStoneBlock(m, {-W, 0.0f, z0}, {-2.54f, 0.14f, z1}, stonePal[i % 3]);
        }
        // Deep blackened soot firebox interior
        appendGouraudBox(m, {-W + 0.01f, 0.14f, -0.34f}, {-3.14f, 1.08f, 0.74f}, soot, 1, 2, 2);
        appendGouraudBox(m, {-3.14f, 0.14f, -0.38f}, {-2.68f, 1.08f, -0.32f}, soot);
        appendGouraudBox(m, {-3.14f, 0.14f,  0.72f}, {-2.68f, 1.08f,  0.78f}, soot);

        // Coursed stone side piers (6 staggered courses from Y=0.14..1.08)
        for (int row = 0; row < 6; ++row) {
            float y0 = 0.14f + float(row) * 0.156f;
            float y1 = y0 + 0.148f;
            float stagger = (row & 1) ? 0.03f : 0.f;
            appendStoneBlock(m, {-W, y0, -0.76f}, {-2.66f - stagger, y1, -0.34f}, stonePal[(row + 0) % 3]);
            appendStoneBlock(m, {-W, y0,  0.74f}, {-2.66f - stagger, y1,  1.16f}, stonePal[(row + 2) % 3]);
        }
        // Coursed arched lintel stones above firebox (Y=1.08..1.38)
        for (int i = 0; i < 5; ++i) {
            float z0 = -0.76f + float(i) * 0.385f;
            float z1 = z0 + 0.370f;
            float keyLift = (i == 2) ? 0.025f : 0.f;
            appendStoneBlock(m, {-W, 1.08f, z0}, {-2.64f + keyLift, 1.38f + keyLift, z1}, stonePal[(i + 1) % 3]);
        }
        // Tapered coursed stone chimney breast rising cleanly into the ceiling rafters (Y=1.48..2.98)
        for (int row = 0; row < 8; ++row) {
            float u0 = float(row) / 8.f;
            float y0 = 1.48f + float(row) * 0.185f;
            float y1 = y0 + 0.175f;
            float frontX = std::lerp(-2.72f, -2.96f, u0);
            float zSpan = std::lerp(0.86f, 0.56f, u0);
            int cols = (row < 4) ? 4 : 3;
            for (int c = 0; c < cols; ++c) {
                float z0 = 0.20f - zSpan + (2.f * zSpan * float(c)) / float(cols);
                float z1 = 0.20f - zSpan + (2.f * zSpan * float(c + 1)) / float(cols) - 0.015f;
                appendStoneBlock(m, {-W, y0, z0}, {frontX, y1, z1}, stonePal[(row * 2 + c) % 3]);
            }
        }
        // Thick chamfered cedar mantelpiece + decorative lodge brass lantern & iron candlesticks
        appendGouraudBox(m, {-W, 1.38f, -0.84f}, {-2.52f, 1.49f, 1.24f}, darkOak, 2, 1, 5);
        appendGouraudBox(m, {-W, 1.34f, -0.78f}, {-2.58f, 1.38f, 1.18f}, rackWood, 1, 1, 4);
        // Mantel brass lantern (south end of mantel)
        appendGouraudCylinder(m, {-2.66f, 1.49f, 0.88f}, {-2.66f, 1.54f, 0.88f}, 0.065f, 0.055f, 10, 1, brass);
        appendGouraudCylinder(m, {-2.66f, 1.54f, 0.88f}, {-2.66f, 1.70f, 0.88f}, 0.046f, 0.046f, 10, 1, {1.15f, 0.88f, 0.44f});
        appendGouraudCylinder(m, {-2.66f, 1.70f, 0.88f}, {-2.66f, 1.77f, 0.88f}, 0.062f, 0.028f, 10, 1, brass);
        // Mantel decorative carved walnut keepsake box, brass candlestick & wall shield plaque
        appendGouraudBox(m, {-2.74f, 1.49f, -0.66f}, {-2.58f, 1.60f, -0.34f}, rackWood);
        appendGouraudBox(m, {-2.60f, 1.54f, -0.54f}, {-2.57f, 1.57f, -0.46f}, brass);
        // Wide-base brass candlestick + warm cream candle + subtle flame glow
        appendGouraudCylinder(m, {-2.66f, 1.49f, 0.20f}, {-2.66f, 1.52f, 0.20f}, 0.056f, 0.042f, 10, 1, brass);
        appendGouraudCylinder(m, {-2.66f, 1.52f, 0.20f}, {-2.66f, 1.62f, 0.20f}, 0.016f, 0.022f, 8, 1, brass);
        appendGouraudCylinder(m, {-2.66f, 1.62f, 0.20f}, {-2.66f, 1.72f, 0.20f}, 0.020f, 0.019f, 8, 1, {0.92f, 0.86f, 0.72f});
        appendGouraudCylinder(m, {-2.66f, 1.72f, 0.20f}, {-2.66f, 1.76f, 0.20f}, 0.010f, 0.002f, 6, 1, {1.35f, 0.92f, 0.32f}, false, false, true);
        // Mounted oak & brass hunter's emblem plaque on chimney breast facing +X
        appendGouraudBox(m, {-2.86f, 1.88f, -0.02f}, {-2.74f, 2.24f, 0.42f}, darkOak);
        appendGouraudBox(m, {-2.75f, 1.93f,  0.04f}, {-2.72f, 2.19f, 0.36f}, rackWood);
        appendGouraudCylinder(m, {-2.72f, 2.06f, 0.20f}, {-2.70f, 2.06f, 0.20f}, 0.075f, 0.075f, 10, 1, brass);

        // Wrought-iron fire grate + 3 stacked charred cylindrical split firewood logs
        for (float gz : {-0.20f, 0.00f, 0.20f, 0.40f, 0.60f}) {
            appendGouraudBox(m, {-3.10f, 0.20f, gz - 0.012f}, {-2.78f, 0.225f, gz + 0.012f}, ironDark);
            appendGouraudBox(m, {-2.80f, 0.20f, gz - 0.012f}, {-2.77f, 0.30f, gz + 0.012f}, ironDark);
        }
        appendGouraudBox(m, {-3.06f, 0.14f, -0.22f}, {-2.80f, 0.20f, -0.18f}, ironDark);
        appendGouraudBox(m, {-3.06f, 0.14f,  0.58f}, {-2.80f, 0.20f,  0.62f}, ironDark);
        appendGouraudCylinder(m, {-2.98f, 0.27f, -0.16f}, {-2.94f, 0.27f, 0.56f}, 0.058f, 0.054f, 8, 3, charred);
        appendGouraudCylinder(m, {-2.88f, 0.27f, -0.12f}, {-2.90f, 0.27f, 0.52f}, 0.052f, 0.056f, 8, 3, charred * 1.15f);
        appendGouraudCylinder(m, {-2.96f, 0.36f, -0.06f}, {-2.88f, 0.34f, 0.46f}, 0.048f, 0.045f, 8, 3, charred * 0.90f);
    }

    // 5. High-Fidelity Recessed East Vista Window + Layered 3D Twilight Forest Exterior
    {
        constexpr float wz0 = -0.88f, wz1 = 0.92f, wy0 = 1.02f, wy1 = 2.08f;
        // Deep recessed timber jambs, sill, lintel & molded casing
        appendGouraudBox(m, {W - 0.10f, wy0 - 0.06f, wz0 - 0.10f}, {W + 0.24f, wy0 + 0.02f, wz1 + 0.10f}, darkOak, 1, 1, 3);
        appendGouraudBox(m, {W - 0.06f, wy1 - 0.02f, wz0 - 0.10f}, {W + 0.24f, wy1 + 0.07f, wz1 + 0.10f}, darkOak, 1, 1, 3);
        appendGouraudBox(m, {W - 0.06f, wy0,         wz0 - 0.09f}, {W + 0.24f, wy1,         wz0 + 0.02f}, darkOak, 1, 2, 1);
        appendGouraudBox(m, {W - 0.06f, wy0,         wz1 - 0.02f}, {W + 0.24f, wy1,         wz1 + 0.09f}, darkOak, 1, 2, 1);
        // 6-pane crisp wooden mullion lattice (2 vertical stiles + 1 horizontal rail)
        for (float mz : {-0.28f, 0.32f}) {
            appendGouraudBox(m, {W + 0.06f, wy0, mz - 0.020f}, {W + 0.11f, wy1, mz + 0.020f}, rackWood);
        }
        appendGouraudBox(m, {W + 0.06f, 1.53f, wz0}, {W + 0.11f, 1.57f, wz1}, rackWood);

        // Full-scale Outdoor VR Stereo Landscape Vista (12 m .. 146 m outside East cabin wall!)
        auto vistaGroundY = [](float x, float z) -> float {
            // Slopes gently down from cabin porch edge (X=4m) into a scenic meadow valley (X~28m)
            // then rises smoothly into forested alpine foothills (X=45..76m)
            float valley = -0.35f - 1.35f * std::sin(std::clamp((x - 4.f) / 36.f, 0.f, 1.f) * iron::pi)
                         + std::max(0.f, (x - 36.f) * 0.12f);
            float undul = 0.65f * std::sin(z * 0.09f + x * 0.06f) + 0.35f * std::cos(z * 0.17f - x * 0.04f);
            float fade = std::clamp((x - 4.f) / 14.f, 0.f, 1.f);
            return valley + undul * fade;
        };

        // 5a. Subdivided Rolling Twilight Meadow & Valley Foothills (X = 3.6..76 m, Z = -64..+64 m)
        {
            constexpr int nx = 14, nz = 16;
            Vec3 sunDir = normalizeSafe({0.72f, 0.48f, -0.45f});
            auto terrainCol = [&](float x, float z, float y) -> Vec3 {
                float eps = 1.0f;
                float hx = vistaGroundY(x + eps, z) - vistaGroundY(x - eps, z);
                float hz = vistaGroundY(x, z + eps) - vistaGroundY(x, z - eps);
                Vec3 n = normalizeSafe({-hx, 2.f * eps, -hz}, {0, 1, 0});
                float nd = std::max(0.f, iron::dot(n, sunDir));
                float tDist = std::clamp((x - 8.f) / 70.f, 0.f, 1.f);
                // Creek ribbon glistening down valley floor around X ~ 28..32 m
                float creekCenter = 29.5f + 3.8f * std::sin(z * 0.085f);
                float creekMask = std::exp(-std::pow((x - creekCenter) / 2.2f, 2.f));
                Vec3 meadow{0.17f + 0.04f * std::sin(z * 0.21f), 0.25f + 0.03f * std::cos(x * 0.14f), 0.14f};
                Vec3 foothill{0.11f, 0.18f, 0.15f};
                Vec3 water{0.22f, 0.34f, 0.46f};
                Vec3 base = meadow * (1.f - tDist) + foothill * tDist;
                base = base * (1.f - creekMask) + water * creekMask;
                Vec3 lit = Vec3{0.46f, 0.50f, 0.62f} + Vec3{0.78f, 0.55f, 0.36f} * (nd * 0.68f);
                Vec3 col{base.x * lit.x, base.y * lit.y, base.z * lit.z};
                Vec3 haze{0.26f, 0.34f, 0.46f};
                float h = std::clamp((x - 16.f) / 92.f, 0.f, 0.55f) * (1.f - 0.15f * std::clamp(y / 10.f, 0.f, 1.f));
                return col * (1.f - h) + haze * h;
            };
            for (int ix = 0; ix < nx; ++ix) {
                float u0 = float(ix) / float(nx);
                float u1 = float(ix + 1) / float(nx);
                float x0 = 3.6f + u0 * u0 * 72.4f;
                float x1 = 3.6f + u1 * u1 * 72.4f;
                for (int iz = 0; iz < nz; ++iz) {
                    float z0 = -64.f + (128.f * float(iz)) / float(nz);
                    float z1 = -64.f + (128.f * float(iz + 1)) / float(nz);
                    float y00 = vistaGroundY(x0, z0), y10 = vistaGroundY(x1, z0);
                    float y11 = vistaGroundY(x1, z1), y01 = vistaGroundY(x0, z1);
                    Vec3 c00 = terrainCol(x0, z0, y00), c10 = terrainCol(x1, z0, y10);
                    Vec3 c11 = terrainCol(x1, z1, y11), c01 = terrainCol(x0, z1, y01);
                    m.push_back({{x0, y00, z0}, c00}); m.push_back({{x0, y01, z1}, c01}); m.push_back({{x1, y11, z1}, c11});
                    m.push_back({{x0, y00, z0}, c00}); m.push_back({{x1, y11, z1}, c11}); m.push_back({{x1, y10, z0}, c10});
                }
            }
        }

        // 5b. Full-Scale 3D Spruce & Pine Stands (14 m .. 60 m out, 8.5..16.5 m tall, genuine stereo parallax!)
        {
            struct TreeSpot { float x, z, h, r; };
            static constexpr TreeSpot kTrees[] = {
                // Near-mid flanking stands (14..24 m) leaving a scenic central meadow corridor
                {15.5f, -11.5f, 10.8f, 2.3f}, {18.2f,  -6.8f, 12.2f, 2.5f},
                {16.8f,   7.4f, 11.4f, 2.4f}, {19.5f,  12.6f, 12.8f, 2.7f},
                {22.4f, -16.0f, 13.0f, 2.6f}, {23.6f,  -9.8f, 11.6f, 2.4f},
                {21.8f,  10.2f, 10.6f, 2.2f}, {24.8f,  16.8f, 13.4f, 2.8f},
                // Mid-valley spruce groves (29..44 m) with clear central vista corridor to mountain peaks
                {31.0f, -22.5f, 13.8f, 2.9f}, {33.5f, -14.2f, 12.4f, 2.6f},
                {35.2f,  -8.2f, 11.4f, 2.4f}, {36.8f,   8.6f, 11.0f, 2.3f},
                {34.2f,  15.2f, 13.6f, 2.8f}, {32.0f,  22.4f, 14.2f, 3.0f},
                {41.5f, -28.0f, 14.8f, 3.1f}, {42.8f, -18.5f, 13.4f, 2.8f},
                {44.2f, -10.8f, 14.6f, 3.0f}, {43.0f,  -5.5f, 10.8f, 2.3f},
                {45.0f,   9.8f, 14.2f, 2.9f}, {42.5f,  18.8f, 13.8f, 2.9f},
                // Far forested slope treeline (50..62 m)
                {52.0f, -34.0f, 15.8f, 3.3f}, {54.5f, -22.0f, 14.6f, 3.1f},
                {56.0f, -13.5f, 15.2f, 3.2f}, {55.0f,  -6.5f, 11.6f, 2.5f},
                {57.5f,   7.2f, 13.4f, 2.8f}, {54.0f,  16.2f, 14.8f, 3.1f},
                {56.5f,  26.0f, 16.0f, 3.4f}, {53.0f,  35.5f, 15.0f, 3.2f},
            };
            for (const auto& t : kTrees) {
                float gy = vistaGroundY(t.x, t.z) - 0.35f;
                float haze = std::clamp((t.x - 14.f) / 85.f, 0.04f, 0.52f);
                appendVistaSpruce(m, {t.x, gy, t.z}, t.h, t.r, haze);
            }
        }

        // 5c. Sweeping Layered Mountain Ridges (X = 84 m forested ridge & X = 122 m alpine peaks)
        {
            auto addRidge = [&](float rx, float baseY, const float* zs, const float* ys, int count,
                                Vec3 colBase, Vec3 colPeak) {
                for (int i = 0; i < count - 1; ++i) {
                    m.push_back({{rx, baseY, zs[i]},         colBase});
                    m.push_back({{rx, baseY, zs[i + 1]},     colBase});
                    m.push_back({{rx, ys[i + 1], zs[i + 1]}, colPeak});
                    m.push_back({{rx, baseY, zs[i]},         colBase});
                    m.push_back({{rx, ys[i + 1], zs[i + 1]}, colPeak});
                    m.push_back({{rx, ys[i], zs[i]},         colPeak});
                }
            };
            static constexpr float r1z[9] = {-95.f, -68.f, -44.f, -20.f, 2.f, 24.f, 48.f, 72.f, 95.f};
            static constexpr float r1y[9] = { 16.f,  24.f,  19.f,  28.f, 21.f, 29.f, 22.f, 26.f, 17.f};
            addRidge(84.f, -4.f, r1z, r1y, 9, {0.14f, 0.20f, 0.27f}, {0.23f, 0.30f, 0.39f});

            static constexpr float r2z[10] = {-120.f, -92.f, -62.f, -34.f, -8.f, 16.f, 42.f, 68.f, 96.f, 120.f};
            static constexpr float r2y[10] = {  28.f,  42.f,  34.f,  52.f, 39.f, 56.f, 42.f, 50.f, 38.f,  28.f};
            addRidge(122.f, -6.f, r2z, r2y, 10, {0.20f, 0.27f, 0.38f}, {0.54f, 0.44f, 0.48f});
        }

        // 5d. Grand Curved Twilight Sky Dome Arc (X ~ 146 m, Z = -135..+135 m, Y = -14..+86 m)
        {
            constexpr float skyR = 146.f;
            static constexpr float kBandY[5] = {-14.f, 6.f, 24.f, 48.f, 86.f};
            static constexpr Vec3  kBandC[5] = {
                {0.46f, 0.36f, 0.30f}, // lower horizon mist
                {0.68f, 0.46f, 0.33f}, // warm golden-amber dusk horizon
                {0.34f, 0.38f, 0.52f}, // twilight rose-slate transition
                {0.16f, 0.25f, 0.40f}, // deep alpine dusk blue
                {0.08f, 0.14f, 0.26f}, // midnight zenith
            };
            constexpr int arcSegs = 12;
            for (int b = 0; b < 4; ++b) {
                for (int s = 0; s < arcSegs; ++s) {
                    float a0 = -1.18f + (2.36f * float(s)) / float(arcSegs);
                    float a1 = -1.18f + (2.36f * float(s + 1)) / float(arcSegs);
                    float x0 = std::cos(a0) * skyR, z0 = std::sin(a0) * skyR;
                    float x1 = std::cos(a1) * skyR, z1 = std::sin(a1) * skyR;
                    Vec3 c0 = kBandC[b], c1 = kBandC[b + 1];
                    m.push_back({{x0, kBandY[b],     z0}, c0});
                    m.push_back({{x1, kBandY[b],     z1}, c0});
                    m.push_back({{x1, kBandY[b + 1], z1}, c1});
                    m.push_back({{x0, kBandY[b],     z0}, c0});
                    m.push_back({{x1, kBandY[b + 1], z1}, c1});
                    m.push_back({{x0, kBandY[b + 1], z0}, c1});
                }
            }
        }
    }

    // 6. North-Left Wall Gun Rack & Ammo Bench with 3 Carved Walnut Ammo Trays (completely unobstructed!)
    {
        // Gun rack backboard mounted cleanly proud of north log wall bellies (X[-2.62..-1.28], Y[1.10..2.22])
        appendGouraudBox(m, {-2.62f, 1.10f, kNorthWall + 0.115f}, {-1.28f, 2.22f, kNorthWall + 0.145f}, rackWood, 3, 3, 1);
        appendGouraudBox(m, {-2.65f, 1.08f, kNorthWall + 0.130f}, {-2.56f, 2.24f, kNorthWall + 0.168f}, darkOak, 1, 3, 1);
        appendGouraudBox(m, {-1.34f, 1.08f, kNorthWall + 0.130f}, {-1.25f, 2.24f, kNorthWall + 0.168f}, darkOak, 1, 3, 1);
        // 3 pairs of turned wood + brass rifle pegs (Y = 1.98, 1.68, 1.38)
        for (float ry : {1.98f, 1.68f, 1.38f}) {
            for (float rx : {-2.28f, -1.62f}) {
                appendGouraudBox(m, {rx - 0.025f, ry - 0.055f, kNorthWall + 0.145f},
                                 {rx + 0.025f, ry - 0.015f, kNorthWall + 0.255f}, darkOak);
                appendGouraudBox(m, {rx - 0.025f, ry - 0.015f, kNorthWall + 0.220f},
                                 {rx + 0.025f, ry + 0.015f, kNorthWall + 0.255f}, brass);
            }
        }
        // Sturdy timber ammo bench seated strictly forward of the North log wall bellies (zero wall burial!)
        constexpr float legBackZ  = kAmmoBenchBackZ + 0.06f;
        constexpr float legFrontZ = kAmmoBenchFrontZ - 0.06f;
        constexpr float legMidZ   = (legBackZ + legFrontZ) * 0.5f;
        appendGouraudBox(m, {-2.66f, 0.72f, kAmmoBenchBackZ}, {-1.24f, 0.78f, kAmmoBenchFrontZ}, darkOak, 4, 1, 2);
        // Under-top timber apron frame tying all 4 legs solidly into the tabletop underside
        appendGouraudBox(m, {-2.58f, 0.65f, legBackZ - 0.020f}, {-1.32f, 0.72f, legBackZ + 0.020f}, rackWood, 3, 1, 1);
        appendGouraudBox(m, {-2.58f, 0.65f, legFrontZ - 0.020f}, {-1.32f, 0.72f, legFrontZ + 0.020f}, rackWood, 3, 1, 1);
        appendGouraudBox(m, {-2.60f, 0.65f, legBackZ}, {-2.56f, 0.72f, legFrontZ}, rackWood, 1, 1, 2);
        appendGouraudBox(m, {-1.34f, 0.65f, legBackZ}, {-1.30f, 0.72f, legFrontZ}, rackWood, 1, 1, 2);
        // 4 turned legs grounded squarely on cabin floor (Y = 0..0.72 m)
        for (float lx : {-2.58f, -1.32f}) {
            for (float lz : {legBackZ, legFrontZ}) {
                appendGouraudCylinder(m, {lx, 0.f, lz}, {lx, 0.72f, lz}, 0.042f, 0.042f, 7, 2, rackWood, false, false);
            }
            // Front-to-back side stretchers mortised solidly between front & rear legs!
            appendGouraudBox(m, {lx - 0.024f, 0.18f, legBackZ}, {lx + 0.024f, 0.23f, legFrontZ}, rackWood, 1, 1, 2);
        }
        // Center horizontal stretcher mortised cleanly between the left & right side stretchers (zero floating!)
        appendGouraudBox(m, {-2.58f, 0.18f, legMidZ - 0.030f}, {-1.32f, 0.23f, legMidZ + 0.030f}, rackWood, 3, 1, 1);

        // 3 shallow carved walnut ammunition trays centered squarely on the shifted bench top
        for (int s = 0; s < 3; ++s) {
            float tx = -2.35f + float(s) * 0.40f;
            float tz = kAmmoTrayZ;
            float tw = 0.165f, td = 0.185f;
            // Tray floor + low 1.8 cm beveled wooden rim walls
            appendGouraudBox(m, {tx - tw, 0.78f, tz - td}, {tx + tw, 0.795f, tz + td}, trayWood);
            appendGouraudBox(m, {tx - tw, 0.795f, tz - td}, {tx + tw, 0.816f, tz - td + 0.016f}, darkOak);
            appendGouraudBox(m, {tx - tw, 0.795f, tz + td - 0.016f}, {tx + tw, 0.816f, tz + td}, darkOak);
            appendGouraudBox(m, {tx - tw, 0.795f, tz - td}, {tx - tw + 0.016f, 0.816f, tz + td}, darkOak);
            appendGouraudBox(m, {tx + tw - 0.016f, 0.795f, tz - td}, {tx + tw, 0.816f, tz + td}, darkOak);
        }

        // Compact carved walnut wall shelf directly beneath the Loadout Board for 3D Deer & Boar Lure props
        // (X[-0.58..+0.08], Y[0.76..0.80], Z[kNorthWall+0.13..kNorthWall+0.34]: proud of log bellies, clear of map plinth)
        appendGouraudBox(m, {-0.58f, 0.76f, kNorthWall + 0.13f}, {0.08f, 0.80f, kNorthWall + 0.34f}, darkOak, 3, 1, 2);
        appendGouraudBox(m, {-0.56f, 0.71f, kNorthWall + 0.12f}, {0.06f, 0.76f, kNorthWall + 0.155f}, rackWood, 3, 1, 1);
        for (float bx : {-0.495f, -0.005f}) {
            appendGouraudBox(m, {bx - 0.025f, 0.65f, kNorthWall + 0.125f},
                             {bx + 0.025f, 0.76f, kNorthWall + 0.285f}, rackWood, 1, 1, 1);
            appendGouraudBox(m, {bx - 0.020f, 0.71f, kNorthWall + 0.285f},
                             {bx + 0.020f, 0.76f, kNorthWall + 0.320f}, brass, 1, 1, 1);
        }
    }

    // 7. Central Angled Timber Map Lectern Trestle (mated flush to tilted 0.84 x 0.84 m map backing frame!)
    {
        const avp::Matrix mapPose = avp::multiply(avp::translation(0.f, 0.94f, -0.75f),
                                                  rotX(-62.f * iron::pi / 180.f));
        auto mapPt = [&](Vec3 p) -> Vec3 {
            auto r = avp::point(mapPose, {p.x, p.y, p.z});
            return {r[0], r[1], r[2]};
        };
        // Solid timber floor plinth resting on the hearth rug
        appendGouraudBox(m, {-0.40f, 0.012f, -1.08f}, {0.40f, 0.082f, -0.44f}, darkOak, 2, 1, 2);

        // Angled longitudinal cradle rails & transverse apron crossbars seated 0.0 mm flush into map backing (lz=-0.032)
        // while staying 26 mm strictly behind the lz=0 map canvas (zero gap, zero poke-through!)
        for (float cx : {-0.26f, 0.26f}) {
            appendOrientedBox(m, mapPose, {cx - 0.036f, -0.36f, -0.090f}, {cx + 0.036f, 0.36f, -0.026f}, darkOak);
        }
        appendOrientedBox(m, mapPose, {-0.28f, -0.29f, -0.086f}, {0.28f, -0.22f, -0.026f}, rackWood);
        appendOrientedBox(m, mapPose, {-0.28f,  0.22f, -0.086f}, {0.28f,  0.29f, -0.026f}, rackWood);

        // 4 sturdy tapered lectern legs rising from plinth straight into the angled cradle rails
        Vec3 frontL = mapPt({-0.26f, -0.255f, -0.058f});
        Vec3 rearL  = mapPt({-0.26f,  0.255f, -0.058f});
        float midLegZ = (frontL.z + rearL.z) * 0.5f;
        for (float sx : {-0.26f, 0.26f}) {
            Vec3 fTop = mapPt({sx, -0.255f, -0.058f});
            Vec3 rTop = mapPt({sx,  0.255f, -0.058f});
            appendGouraudCylinder(m, {fTop.x, 0.080f, fTop.z}, {fTop.x, fTop.y, fTop.z}, 0.044f, 0.038f, 8, 2, rackWood, false, false);
            appendGouraudCylinder(m, {rTop.x, 0.080f, rTop.z}, {rTop.x, rTop.y, rTop.z}, 0.044f, 0.038f, 8, 2, rackWood, false, false);
            // Front-to-back lower side stretcher linking front & rear legs solidly
            appendGouraudBox(m, {sx - 0.024f, 0.24f, rTop.z}, {sx + 0.024f, 0.30f, fTop.z}, darkOak, 1, 1, 2);
        }
        // Center horizontal H-stretcher mortised solidly between left & right side stretchers
        appendGouraudBox(m, {-0.26f, 0.24f, midLegZ - 0.030f}, {0.26f, 0.30f, midLegZ + 0.030f}, darkOak, 2, 1, 1);
    }

    // 8. Cozy East-Window Timber Seat + South-Wall Mirror Brass Vanity Sconce Lamp
    // (Leaves the entire South wall floor open so the player can walk right up to the live mirror!)
    {
        appendGouraudBox(m, {W - 0.56f, 0.40f, -0.92f}, {W - 0.14f, 0.47f, 0.94f}, logA, 1, 1, 4);
        appendGouraudCylinder(m, {W - 0.35f, 0.f, -0.76f}, {W - 0.35f, 0.40f, -0.76f}, 0.050f, 0.050f, 7, 1, darkOak, false, false);
        appendGouraudCylinder(m, {W - 0.35f, 0.f,  0.78f}, {W - 0.35f, 0.40f,  0.78f}, 0.050f, 0.050f, 7, 1, darkOak, false, false);

        // Warm brass vanity sconce lamp mounted on the South wall right above the mirror
        appendGouraudBox(m, {kMirrorX - 0.18f, 2.13f, kMirrorZ - 0.04f}, {kMirrorX + 0.18f, 2.21f, kMirrorZ + 0.02f}, darkOak);
        appendGouraudCylinder(m, {kMirrorX, 2.17f, kMirrorZ - 0.03f}, {kMirrorX, 2.17f, kMirrorZ - 0.16f}, 0.016f, 0.016f, 8, 1, brass);
        appendGouraudCylinder(m, {kMirrorX, 2.19f, kMirrorZ - 0.17f}, {kMirrorX, 2.13f, kMirrorZ - 0.17f}, 0.045f, 0.095f, 10, 1, brass, true, true);
        appendGouraudCylinder(m, {kMirrorX, 2.13f, kMirrorZ - 0.17f}, {kMirrorX, 2.05f, kMirrorZ - 0.17f}, 0.046f, 0.038f, 10, 1, {1.28f, 1.04f, 0.62f}, true, true);
    }

    return m;
}

iron::WorldMesh buildEmberMesh() {
    iron::WorldMesh m;
    constexpr Vec3 emberDeep{0.82f, 0.20f, 0.04f};
    constexpr Vec3 emberMid{1.08f, 0.40f, 0.08f};
    constexpr Vec3 emberHot{1.32f, 0.72f, 0.18f};
    // Irregular coal & glowing ember bed beneath the iron grate & logs
    appendGouraudBox(m, {-3.08f, 0.14f, -0.22f}, {-2.80f, 0.21f, 0.60f}, emberDeep, 2, 1, 3, true);
    for (int i = 0; i < 7; ++i) {
        float cz = -0.14f + float(i) * 0.11f;
        float cx = -2.95f + 0.05f * std::sin(float(i) * 2.1f);
        Vec3 col = (i % 2 == 0) ? emberHot : emberMid;
        m.push_back({{cx - 0.045f, 0.20f, cz - 0.04f}, col});
        m.push_back({{cx + 0.045f, 0.20f, cz - 0.04f}, col});
        m.push_back({{cx,          0.26f, cz + 0.03f}, emberHot});
        m.push_back({{cx + 0.045f, 0.20f, cz + 0.04f}, col});
        m.push_back({{cx - 0.045f, 0.20f, cz + 0.04f}, col});
        m.push_back({{cx,          0.26f, cz - 0.02f}, emberHot});
    }
    return m;
}

iron::WorldMesh buildFlameMesh() {
    // Multi-tongue 3D flame ribbons pivoted at hearth center (-2.93, 0.30, 0.20) for smooth flicker
    iron::WorldMesh m;
    constexpr Vec3 fBase{1.28f, 0.42f, 0.06f};
    constexpr Vec3 fMid{1.38f, 0.78f, 0.14f};
    constexpr Vec3 fTip{1.42f, 1.15f, 0.45f};
    struct Tongue { float dx, dz, w, h; };
    constexpr Tongue tongues[5] = {
        { 0.00f,  0.00f, 0.075f, 0.34f},
        {-0.03f, -0.14f, 0.058f, 0.26f},
        { 0.03f,  0.15f, 0.062f, 0.29f},
        {-0.04f,  0.07f, 0.048f, 0.22f},
        { 0.04f, -0.08f, 0.050f, 0.24f},
    };
    for (const auto& t : tongues) {
        // Crossed double-sided diamond flame ribbons (visible from all angles!)
        Vec3 b0{t.dx, 0.f, t.dz - t.w};
        Vec3 b1{t.dx, 0.f, t.dz + t.w};
        Vec3 m0{t.dx + 0.02f, t.h * 0.45f, t.dz - t.w * 0.65f};
        Vec3 m1{t.dx - 0.01f, t.h * 0.45f, t.dz + t.w * 0.65f};
        Vec3 tip{t.dx + 0.01f, t.h, t.dz};
        m.push_back({b0, fBase}); m.push_back({b1, fBase}); m.push_back({m1, fMid});
        m.push_back({b0, fBase}); m.push_back({m1, fMid});  m.push_back({m0, fMid});
        m.push_back({m0, fMid});  m.push_back({m1, fMid});  m.push_back({tip, fTip});
        // Perpendicular plane
        Vec3 c0{t.dx - t.w * 0.7f, 0.f, t.dz};
        Vec3 c1{t.dx + t.w * 0.7f, 0.f, t.dz};
        m.push_back({c0, fBase}); m.push_back({c1, fBase}); m.push_back({tip, fTip});
    }
    return m;
}

// --- Dynamic 3D Ammunition Pile Builder (matches selected weapon & live loadout_.counts[0..2]) ---

void appendAmmoRound3D(iron::WorldMesh& m, Vec3 basePos, float yaw, float tiltX, AmmoType ammo) {
    const auto& spec = ballisticSpec(ammo);
    constexpr float kScale = 1.38f; // subtle VR tabletop scale so individual cartridges read crisply

    // Local-to-world transform for a round standing along +Y (or tilted resting in tray)
    float cy = std::cos(yaw), sy = std::sin(yaw);
    float ct = std::cos(tiltX), st = std::sin(tiltX);
    auto xf = [&](Vec3 p) -> Vec3 {
        p = p * kScale;
        // Tilt around local X, then rotate around Y
        Vec3 r1{p.x, p.y * ct - p.z * st, p.y * st + p.z * ct};
        return basePos + Vec3{r1.x * cy + r1.z * sy, r1.y, -r1.x * sy + r1.z * cy};
    };

    auto cylY = [&](float y0, float y1, float r0, float r1, Vec3 col, bool capTop = false) {
        constexpr int segs = 7;
        for (int i = 0; i < segs; ++i) {
            float a0 = 2.f * iron::pi * float(i) / float(segs);
            float a1 = 2.f * iron::pi * float(i + 1) / float(segs);
            Vec3 n0{std::cos(a0), 0.f, std::sin(a0)};
            Vec3 n1{std::cos(a1), 0.f, std::sin(a1)};
            Vec3 p00 = xf({n0.x * r0, y0, n0.z * r0});
            Vec3 p01 = xf({n1.x * r0, y0, n1.z * r0});
            Vec3 p10 = xf({n0.x * r1, y1, n0.z * r1});
            Vec3 p11 = xf({n1.x * r1, y1, n1.z * r1});
            // Rotate normals into world for Gouraud hearth light
            auto rn = [&](Vec3 n) {
                Vec3 r1n{n.x, n.y * ct - n.z * st, n.y * st + n.z * ct};
                return Vec3{r1n.x * cy + r1n.z * sy, r1n.y, -r1n.x * sy + r1n.z * cy};
            };
            Vec3 wn0 = rn(n0), wn1 = rn(n1);
            pushGouraudQuad(m, p00, wn0, p01, wn1, p11, wn1, p10, wn0, col);
            if (capTop && r1 > 1e-5f) {
                Vec3 ctr = xf({0.f, y1, 0.f});
                Vec3 wnTop = rn({0, 1, 0});
                pushGouraudTri(m, ctr, wnTop, p10, wnTop, p11, wnTop, col, col, col);
            }
        }
    };

    constexpr Vec3 kBrass{0.92f, 0.76f, 0.30f};
    constexpr Vec3 kNickel{0.82f, 0.85f, 0.90f};
    constexpr Vec3 kCopper{0.86f, 0.46f, 0.22f};
    constexpr Vec3 kBrightCopper{0.95f, 0.56f, 0.28f};
    constexpr Vec3 kLead{0.34f, 0.36f, 0.40f};
    constexpr Vec3 kGraphite{0.22f, 0.24f, 0.27f};
    constexpr Vec3 kRedBand{0.88f, 0.14f, 0.12f};
    constexpr Vec3 kBlueBand{0.28f, 0.52f, 0.80f};
    constexpr Vec3 kDarkSteel{0.16f, 0.17f, 0.19f};

    if (spec.isShotgunShell) {
        Vec3 hull{0.78f, 0.14f, 0.12f}; // 00 Buck red
        if (ammo == AmmoType::ShotgunBird4) hull = {0.16f, 0.54f, 0.24f};      // #4 Bird green
        else if (ammo == AmmoType::ShotgunSlug) hull = {0.90f, 0.72f, 0.14f};  // Slug yellow
        cylY(0.000f, 0.015f, 0.0108f, 0.0104f, kBrass);
        cylY(0.015f, 0.058f, 0.0102f, 0.0100f, hull, true);
        if (ammo == AmmoType::ShotgunSlug) {
            cylY(0.036f, 0.047f, 0.0106f, 0.0106f, kDarkSteel);
        }
    } else if (spec.weapon == WeaponKind::BoltRifle) {
        cylY(0.000f, 0.044f, 0.0064f, 0.0054f, kBrass);
        cylY(0.044f, 0.056f, 0.0054f, 0.0044f, kBrass);
        if (ammo == AmmoType::Rifle303SP180) {
            cylY(0.056f, 0.068f, 0.0042f, 0.0036f, kCopper);
            cylY(0.068f, 0.077f, 0.0036f, 0.0010f, kLead, true);
        } else if (ammo == AmmoType::Rifle303Spitzer150) {
            cylY(0.056f, 0.079f, 0.0042f, 0.0006f, kBrightCopper, true);
        } else {
            cylY(0.051f, 0.056f, 0.0046f, 0.0046f, kBlueBand);
            cylY(0.056f, 0.077f, 0.0042f, 0.0009f, kCopper, true);
        }
    } else {
        bool sub = (ammo == AmmoType::Rifle3030Sub);
        Vec3 caseCol = sub ? kNickel : kBrass;
        cylY(0.000f, 0.042f, 0.0060f, 0.0052f, caseCol);
        cylY(0.042f, 0.051f, 0.0052f, 0.0043f, caseCol);
        if (ammo == AmmoType::Rifle3030SP170) {
            cylY(0.046f, 0.051f, 0.0046f, 0.0046f, kRedBand);
            cylY(0.051f, 0.060f, 0.0041f, 0.0036f, kCopper);
            cylY(0.060f, 0.067f, 0.0036f, 0.0018f, kLead, true);
        } else if (sub) {
            cylY(0.051f, 0.065f, 0.0041f, 0.0020f, kGraphite, true);
        } else {
            cylY(0.051f, 0.065f, 0.0041f, 0.0020f, kBrightCopper, true);
        }
    }
}

iron::WorldMesh buildAmmoPilesMesh(const WeaponLoadoutConfig& loadout) {
    iron::WorldMesh m;
    const bool isShotgun = (loadout.weapon == WeaponKind::PumpShotgun);
    const float pitchX = isShotgun ? 0.038f : 0.030f;
    const float pitchZ = isShotgun ? 0.038f : 0.030f;
    const int cols = isShotgun ? 6 : 7;

    for (int s = 0; s < 3; ++s) {
        int count = std::clamp(loadout.counts[s], 0, 29);
        if (count <= 0) continue;
        AmmoType ammo = ammoForBeltSlot(loadout.weapon, s);
        float tx = -2.35f + float(s) * 0.40f;
        float tz = kAmmoTrayZ;
        float baseY = 0.796f;

        // Place first neat standing cluster in rear of tray + last 1..3 rounds resting loose at front
        int loose = (count >= 4) ? std::min(3, count / 4) : 0;
        int standing = count - loose;
        for (int i = 0; i < standing; ++i) {
            int col = i % cols;
            int row = i / cols;
            float rx = (float(col) - float(cols - 1) * 0.5f) * pitchX;
            float rz = -0.115f + float(row) * pitchZ;
            float jitterX = 0.0025f * std::sin(float(i * 17 + s * 31));
            float jitterZ = 0.0025f * std::cos(float(i * 23 + s * 13));
            float yaw = float(i * 1.1f + s * 0.7f);
            appendAmmoRound3D(m, {tx + rx + jitterX, baseY, tz + rz + jitterZ}, yaw, 0.f, ammo);
        }
        // Loose rounds resting naturally on their sides near front of tray
        for (int i = 0; i < loose; ++i) {
            float rx = -0.075f + float(i) * 0.075f;
            float rz = 0.085f + 0.025f * std::sin(float(i * 2.3f + s));
            float yaw = 0.55f + float(i) * 0.75f + float(s) * 0.4f;
            float radiusY = isShotgun ? 0.014f : 0.009f;
            appendAmmoRound3D(m, {tx + rx, baseY + radiusY, tz + rz}, yaw, iron::pi * 0.5f, ammo);
        }
    }
    return m;
}

iron::WorldMesh buildRackHighlightMesh() {
    iron::WorldMesh m;
    constexpr Vec3 brassGlow{1.05f, 0.84f, 0.34f};
    appendGouraudBox(m, {-0.59f, -0.024f, -0.008f}, {0.59f, 0.024f, 0.008f}, brassGlow, 2, 1, 1, true);
    return m;
}

iron::WorldMesh buildLureHighlightMesh() {
    iron::WorldMesh m;
    constexpr Vec3 brassGlow{1.08f, 0.86f, 0.36f};
    appendGouraudBox(m, {-0.105f, -0.006f, -0.009f}, {0.105f, 0.006f, 0.009f}, brassGlow, 2, 1, 1, true);
    return m;
}

iron::WorldMesh buildFramedPanelQuad(float w, float h, Vec3 frameCol, bool exactAtlas = false) {
    float hw = w * 0.5f, hh = h * 0.5f;
    float fw = 0.036f;
    float texMode = exactAtlas ? 1.f : 2.f;
    iron::WorldMesh m;
    // Chamfered dark-timber backing frame flush against wall/tabletop
    appendGouraudBox(m, {-hw - fw, -hh - fw, -0.032f}, {hw + fw, hh + fw, -0.004f}, frameCol, 2, 2, 1);
    iron::WorldVertex bl{{-hw, -hh, 0.f}, {1, 1, 1}, 0.f, 1.f, texMode, 0.f};
    iron::WorldVertex br{{ hw, -hh, 0.f}, {1, 1, 1}, 1.f, 1.f, texMode, 0.f};
    iron::WorldVertex tr{{ hw,  hh, 0.f}, {1, 1, 1}, 1.f, 0.f, texMode, 0.f};
    iron::WorldVertex tl{{-hw,  hh, 0.f}, {1, 1, 1}, 0.f, 0.f, texMode, 0.f};
    m.push_back(bl); m.push_back(br); m.push_back(tr);
    m.push_back(bl); m.push_back(tr); m.push_back(tl);
    return m;
}

iron::WorldMesh buildMirrorQuad(float w, float h) {
    float hw = w * 0.5f, hh = h * 0.5f;
    float fw = 0.058f;
    constexpr Vec3 cedar{0.30f, 0.19f, 0.11f};
    constexpr Vec3 innerTrim{0.20f, 0.13f, 0.08f};
    constexpr Vec3 brass{0.84f, 0.66f, 0.26f};
    iron::WorldMesh m;
    // Carved cedar mirror backing + raised stepped molding rails around glass
    appendGouraudBox(m, {-hw - fw, -hh - fw, -0.038f}, {hw + fw, hh + fw, -0.008f}, cedar, 2, 3, 1);
    appendGouraudBox(m, {-hw - fw,  hh,      -0.010f}, {hw + fw, hh + fw,  0.018f}, innerTrim, 2, 1, 1);
    appendGouraudBox(m, {-hw - fw, -hh - fw, -0.010f}, {hw + fw, -hh,      0.018f}, innerTrim, 2, 1, 1);
    appendGouraudBox(m, {-hw - fw, -hh,      -0.010f}, {-hw,      hh,      0.018f}, innerTrim, 1, 3, 1);
    appendGouraudBox(m, { hw,      -hh,      -0.010f}, {hw + fw,  hh,      0.018f}, innerTrim, 1, 3, 1);
    // Decorative brass corner medallions
    for (float sx : {-hw - fw * 0.5f, hw + fw * 0.5f}) {
        for (float sy : {-hh - fw * 0.5f, hh + fw * 0.5f}) {
            appendGouraudBox(m, {sx - 0.018f, sy - 0.018f, 0.016f}, {sx + 0.018f, sy + 0.018f, 0.024f}, brass);
        }
    }
    // Live planar reflection glass quad: textured=1 (samples frame.atlas=mirrorTex_ 1:1 without alpha emission!)
    // Horizontally mirrored UVs (u: 1->0) match the reflected off-axis FBO frustum so right hand moves right side!
    iron::WorldVertex bl{{-hw, -hh, 0.f}, {1, 1, 1}, 1.f, 0.f, 1.f, 0.f};
    iron::WorldVertex br{{ hw, -hh, 0.f}, {1, 1, 1}, 0.f, 0.f, 1.f, 0.f};
    iron::WorldVertex tr{{ hw,  hh, 0.f}, {1, 1, 1}, 0.f, 1.f, 1.f, 0.f};
    iron::WorldVertex tl{{-hw,  hh, 0.f}, {1, 1, 1}, 1.f, 1.f, 1.f, 0.f};
    m.push_back(bl); m.push_back(br); m.push_back(tr);
    m.push_back(bl); m.push_back(tr); m.push_back(tl);
    return m;
}

iron::WorldMesh buildUnitBeam(Vec3 col) {
    iron::WorldMesh m;
    constexpr int segs = 6;
    for (int i = 0; i < segs; ++i) {
        float a0 = i * (2.f * iron::pi / segs);
        float a1 = (i + 1) * (2.f * iron::pi / segs);
        Vec3 p0{std::cos(a0), std::sin(a0), 0.f};
        Vec3 p1{std::cos(a1), std::sin(a1), 0.f};
        Vec3 q0{std::cos(a0), std::sin(a0), 1.f};
        Vec3 q1{std::cos(a1), std::sin(a1), 1.f};
        m.push_back({p0, col}); m.push_back({p1, col}); m.push_back({q1, col});
        m.push_back({p0, col}); m.push_back({q1, col}); m.push_back({q0, col});
    }
    return m;
}

iron::WorldMesh buildUnitDot(Vec3 col) {
    iron::WorldMesh m;
    constexpr float r = 0.007f;
    m.push_back({{-r, -r, 0}, col}); m.push_back({{r, -r, 0}, col}); m.push_back({{r, r, 0}, col});
    m.push_back({{-r, -r, 0}, col}); m.push_back({{r, r, 0}, col});  m.push_back({{-r, r, 0}, col});
    m.push_back({{0, -r, -r}, col}); m.push_back({{0, -r, r}, col}); m.push_back({{0, r, r}, col});
    m.push_back({{0, -r, -r}, col}); m.push_back({{0, r, r}, col});  m.push_back({{0, r, -r}, col});
    return m;
}

iron::WorldMesh buildFadeQuad() {
    constexpr float s = 8.f;
    constexpr Vec3 black{0.f, 0.f, 0.f};
    return {
        {{-s, -s, 0.f}, black}, {{ s, -s, 0.f}, black}, {{ s,  s, 0.f}, black},
        {{-s, -s, 0.f}, black}, {{ s,  s, 0.f}, black}, {{-s,  s, 0.f}, black}
    };
}

avp::Matrix makeBeamPose(Vec3 a, Vec3 b, float radius) {
    Vec3 d = b - a;
    float len = iron::length(d);
    if (len < 1e-4f) return avp::scaling(0, 0, 0);
    Vec3 z = d * (1.f / len);
    Vec3 up = std::abs(z.y) < 0.85f ? Vec3{0, 1, 0} : Vec3{1, 0, 0};
    Vec3 x = normalizeSafe(iron::cross(up, z), {1, 0, 0});
    Vec3 y = iron::cross(z, x);
    return {x.x * radius, x.y * radius, x.z * radius, 0,
            y.x * radius, y.y * radius, y.z * radius, 0,
            z.x * len,    z.y * len,    z.z * len,    0,
            a.x,          a.y,          a.z,          1};
}

// --- 2D Canvas Drawing & 5x7 Bitmap Font ---

struct Glyph {
    char ch;
    std::array<uint8_t, 7> rows;
};

constexpr std::array<Glyph, 55> kFont{{
    {' ', {0x00,0x00,0x00,0x00,0x00,0x00,0x00}},
    {'A', {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11}},
    {'B', {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E}},
    {'C', {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E}},
    {'D', {0x1C,0x12,0x11,0x11,0x11,0x12,0x1C}},
    {'E', {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}},
    {'F', {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10}},
    {'G', {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F}},
    {'H', {0x11,0x11,0x11,0x1F,0x11,0x11,0x11}},
    {'I', {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E}},
    {'J', {0x07,0x02,0x02,0x02,0x12,0x12,0x0C}},
    {'K', {0x11,0x12,0x14,0x18,0x14,0x12,0x11}},
    {'L', {0x10,0x10,0x10,0x10,0x10,0x10,0x1F}},
    {'M', {0x11,0x1B,0x15,0x15,0x11,0x11,0x11}},
    {'N', {0x11,0x19,0x15,0x13,0x11,0x11,0x11}},
    {'O', {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}},
    {'P', {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10}},
    {'Q', {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D}},
    {'R', {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11}},
    {'S', {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E}},
    {'T', {0x1F,0x04,0x04,0x04,0x04,0x04,0x04}},
    {'U', {0x11,0x11,0x11,0x11,0x11,0x11,0x0E}},
    {'V', {0x11,0x11,0x11,0x11,0x11,0x0A,0x04}},
    {'W', {0x11,0x11,0x11,0x15,0x15,0x1B,0x11}},
    {'X', {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11}},
    {'Y', {0x11,0x11,0x0A,0x04,0x04,0x04,0x04}},
    {'Z', {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F}},
    {'0', {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}},
    {'1', {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}},
    {'2', {0x0E,0x11,0x01,0x06,0x08,0x10,0x1F}},
    {'3', {0x1E,0x01,0x01,0x0E,0x01,0x01,0x1E}},
    {'4', {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}},
    {'5', {0x1F,0x10,0x10,0x1E,0x01,0x01,0x1E}},
    {'6', {0x0E,0x10,0x10,0x1E,0x11,0x11,0x0E}},
    {'7', {0x1F,0x01,0x02,0x04,0x08,0x08,0x08}},
    {'8', {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}},
    {'9', {0x0E,0x11,0x11,0x0F,0x01,0x01,0x0E}},
    {'.', {0x00,0x00,0x00,0x00,0x00,0x0C,0x0C}},
    {':', {0x00,0x0C,0x0C,0x00,0x0C,0x0C,0x00}},
    {'-', {0x00,0x00,0x00,0x1F,0x00,0x00,0x00}},
    {'/', {0x01,0x02,0x02,0x04,0x08,0x08,0x10}},
    {'%', {0x19,0x19,0x02,0x04,0x08,0x13,0x13}},
    {'!', {0x04,0x04,0x04,0x04,0x04,0x00,0x04}},
    {'+', {0x00,0x04,0x04,0x1F,0x04,0x04,0x00}},
    {'(', {0x02,0x04,0x08,0x08,0x08,0x04,0x02}},
    {')', {0x08,0x04,0x02,0x02,0x02,0x04,0x08}},
    {',', {0x00,0x00,0x00,0x00,0x04,0x04,0x08}},
    {'#', {0x0A,0x1F,0x0A,0x0A,0x1F,0x0A,0x00}},
    {'&', {0x0C,0x12,0x14,0x08,0x15,0x12,0x0D}},
    {'*', {0x00,0x00,0x0C,0x0C,0x00,0x00,0x00}},
    {'<', {0x02,0x04,0x08,0x10,0x08,0x04,0x02}},
    {'>', {0x08,0x04,0x02,0x01,0x02,0x04,0x08}},
    {'[', {0x0E,0x08,0x08,0x08,0x08,0x08,0x0E}},
    {']', {0x0E,0x02,0x02,0x02,0x02,0x02,0x0E}},
    {'|', {0x04,0x04,0x04,0x04,0x04,0x04,0x04}}
}};

const std::array<uint8_t, 7>& lookupGlyph(char raw) {
    char c = static_cast<char>(std::toupper(static_cast<unsigned char>(raw)));
    for (const auto& g : kFont) if (g.ch == c) return g.rows;
    return kFont[0].rows;
}

struct Color4 { uint8_t r, g, b, a; };

void putPx(std::vector<uint8_t>& buf, int w, int h, int x, int y, Color4 c) {
    if (x < 0 || y < 0 || x >= w || y >= h) return;
    std::size_t off = static_cast<std::size_t>((y * w + x) * 4);
    buf[off] = c.r; buf[off + 1] = c.g; buf[off + 2] = c.b; buf[off + 3] = c.a;
}

void fillRect(std::vector<uint8_t>& buf, int w, int h, int x0, int y0, int x1, int y1, Color4 c) {
    x0 = std::clamp(x0, 0, w); y0 = std::clamp(y0, 0, h);
    x1 = std::clamp(x1, 0, w); y1 = std::clamp(y1, 0, h);
    for (int y = y0; y < y1; ++y)
        for (int x = x0; x < x1; ++x)
            putPx(buf, w, h, x, y, c);
}

void strokeRect(std::vector<uint8_t>& buf, int w, int h, int x0, int y0, int x1, int y1, int thick, Color4 c) {
    fillRect(buf, w, h, x0, y0, x1, y0 + thick, c);
    fillRect(buf, w, h, x0, y1 - thick, x1, y1, c);
    fillRect(buf, w, h, x0, y0, x0 + thick, y1, c);
    fillRect(buf, w, h, x1 - thick, y0, x1, y1, c);
}

void drawDisc(std::vector<uint8_t>& buf, int w, int h, int cx, int cy, int r, Color4 c) {
    for (int dy = -r; dy <= r; ++dy)
        for (int dx = -r; dx <= r; ++dx)
            if (dx * dx + dy * dy <= r * r)
                putPx(buf, w, h, cx + dx, cy + dy, c);
}

void drawRing(std::vector<uint8_t>& buf, int w, int h, int cx, int cy, int rIn, int rOut, Color4 c) {
    int rIn2 = rIn * rIn, rOut2 = rOut * rOut;
    for (int dy = -rOut; dy <= rOut; ++dy)
        for (int dx = -rOut; dx <= rOut; ++dx) {
            int d2 = dx * dx + dy * dy;
            if (d2 >= rIn2 && d2 <= rOut2)
                putPx(buf, w, h, cx + dx, cy + dy, c);
        }
}

void drawText(std::vector<uint8_t>& buf, int w, int h, int x, int y, int scale,
              const std::string& text, Color4 c, bool center = false) {
    int charW = 6 * scale;
    int totalW = text.empty() ? 0 : static_cast<int>(text.size()) * charW - scale;
    int cx = center ? (x - totalW / 2) : x;
    for (char ch : text) {
        const auto& rows = lookupGlyph(ch);
        for (int r = 0; r < 7; ++r) {
            uint8_t bits = rows[r];
            for (int col = 0; col < 5; ++col) {
                if (bits & (1u << (4 - col))) {
                    fillRect(buf, w, h, cx + col * scale, y + r * scale,
                             cx + (col + 1) * scale, y + (r + 1) * scale, c);
                }
            }
        }
        cx += charW;
    }
}

Color4 ammoSwatch(AmmoType ammo) {
    switch (ammo) {
        case AmmoType::Rifle3030FN150:     return {228, 150,  62, 255};
        case AmmoType::Rifle3030SP170:     return {214,  82,  56, 255};
        case AmmoType::Rifle3030Sub:       return {166, 194, 218, 255};
        case AmmoType::Rifle303SP180:      return {218, 114,  60, 255};
        case AmmoType::Rifle303Spitzer150: return {242, 188,  72, 255};
        case AmmoType::Rifle303FMJ174:     return { 92, 156, 226, 255};
        case AmmoType::ShotgunBuck00:      return {216,  58,  52, 255};
        case AmmoType::ShotgunBird4:       return { 76, 186,  94, 255};
        case AmmoType::ShotgunSlug:        return {236, 198,  58, 255};
        default:                           return {200, 178, 110, 255};
    }
}

const char* speciesLabel(int sp, bool plural) {
    switch (sp) {
        case 0: return plural ? "STAGS" : "STAG";
        case 1: return plural ? "DOES" : "DOE";
        case 2: return plural ? "BOARS" : "BOAR";
        case 3: return plural ? "RABBITS" : "RABBIT";
        case 4: return plural ? "FOXES" : "FOX";
        case 5: return plural ? "BROWN BEARS" : "BROWN BEAR";
        default: return "GAME";
    }
}

bool isBearQuest(const QuestOffer& q) {
    if (q.freeRoam) return false;
    for (int i = 0; i < std::min(2, q.objectiveCount); ++i) {
        if (q.targetCount[i] > 0 && q.targetSpecies[i] == 5) return true;
    }
    return false;
}

std::string formatQuestTargets(const QuestOffer& q) {
    if (q.freeRoam || q.objectiveCount <= 0) return "OPEN RESERVE * NO QUOTA";
    std::string out;
    for (int i = 0; i < std::min(2, q.objectiveCount); ++i) {
        if (q.targetCount[i] <= 0) continue;
        if (!out.empty()) out += " + ";
        out += std::to_string(q.targetCount[i]) + "X " +
               speciesLabel(q.targetSpecies[i], q.targetCount[i] > 1);
    }
    return out.empty() ? "OPEN RESERVE" : out;
}

enum LoadoutBtnId {
    LBtnWeapon0 = 0, LBtnWeapon1 = 1, LBtnWeapon2 = 2,
    LBtnSlotBase = 10,
    LBtnEven = 30, LBtnDefault = 31,
    LBtnLure0 = 32, LBtnLure1 = 33
};

enum QuestBtnId {
    QBtnOffer0 = 0, QBtnOffer1 = 1, QBtnOffer2 = 2, QBtnFreeRoam = 3,
    QBtnDeploy = 10, QBtnQuit = 11
};

enum WardrobeBtnId {
    WBtnColorBase = 0, // 0..15 -> kSleeveColors[0..15]
    WBtnGlassesPrev = 20,
    WBtnGlassesNext = 21,
    WBtnHatPrev = 22,
    WBtnHatNext = 23
};

avp::Matrix offAxisFrustum(float l, float r, float b, float t, float zn, float zf) {
    float rl = std::max(1e-4f, r - l);
    float tb = std::max(1e-4f, t - b);
    float fn = std::max(1e-4f, zf - zn);
    return avp::Matrix{
        2.f * zn / rl,   0.f,             0.f,                 0.f,
        0.f,             2.f * zn / tb,   0.f,                 0.f,
        (r + l) / rl,    (t + b) / tb,   -(zf + zn) / fn,     -1.f,
        0.f,             0.f,            -(2.f * zf * zn)/fn,  0.f
    };
}

avp::Matrix resolveHeadEyePose(const XrPlayer& player) {
    // Prefer full 6-DOF tracked head matrix when valid, otherwise build orthonormal frame from eye/forward/up
    Vec3 hPos = matPos(player.head);
    bool headMatrixValid = player.headValid &&
                           iron::length(hPos - player.eye) < 0.25f &&
                           iron::length(Vec3{player.head[0], player.head[1], player.head[2]}) > 0.5f;
    if (headMatrixValid) {
        avp::Matrix m = player.head;
        m[12] = player.eye.x; m[13] = player.eye.y; m[14] = player.eye.z;
        return m;
    }
    Vec3 fwd = normalizeSafe(player.headForward, {0, 0, -1});
    Vec3 upRef = normalizeSafe(player.headUp, {0, 1, 0});
    Vec3 right = normalizeSafe(iron::cross(fwd, upRef), {1, 0, 0});
    Vec3 up = normalizeSafe(iron::cross(right, fwd), {0, 1, 0});
    Vec3 back = fwd * -1.f;
    return avp::Matrix{
        right.x, right.y, right.z, 0.f,
        up.x,    up.y,    up.z,    0.f,
        back.x,  back.y,  back.z,  0.f,
        player.eye.x, player.eye.y, player.eye.z, 1.f
    };
}

bool intersectPanel(Vec3 rayOrig, Vec3 rayDir, const avp::Matrix& pose,
                    float panelW, float panelH, float& outT, float& outU, float& outV, Vec3& outHit) {
    Vec3 center = matPos(pose);
    Vec3 right{pose[0], pose[1], pose[2]};
    Vec3 up{pose[4], pose[5], pose[6]};
    Vec3 normal{pose[8], pose[9], pose[10]};
    float denom = iron::dot(rayDir, normal);
    if (denom >= -1e-4f) return false;
    float t = iron::dot(center - rayOrig, normal) / denom;
    if (t < 0.05f || t > 6.5f) return false;
    Vec3 hit = rayOrig + rayDir * t;
    Vec3 d = hit - center;
    float lx = iron::dot(d, right);
    float ly = iron::dot(d, up);
    float u = (lx / panelW) + 0.5f;
    float v = 0.5f - (ly / panelH);
    if (u < 0.f || u > 1.f || v < 0.f || v > 1.f) return false;
    outT = t; outU = u; outV = v; outHit = hit;
    return true;
}

void uploadRgba(GLuint tex, int w, int h, const std::vector<uint8_t>& rgba) {
    glBindTexture(GL_TEXTURE_2D, tex);
    iron::uploadRgbaTexture(w, h, rgba.data(), GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
}

} // namespace

// --- LodgeLogic ---

LodgeLogic::LodgeLogic() {
    loadout_ = defaultLoadoutConfig(WeaponKind::LeverRifle);
    initBlinds();
    ensureDefaultOffers();
    freeRoamOffer_ = generateFreeRoamOffer(1337u);
    buildMapBase();
}

void LodgeLogic::initBlinds() {
    blinds_.clear();
    constexpr float half = vhunt::playLimit;
    int idx = 0;
    for (const auto& lm : vhunt::landmarks()) {
        if (lm.kind != vhunt::LandmarkKind::HuntingBlind) continue;
        BlindPin pin{};
        pin.index = idx++;
        pin.name = lm.name ? lm.name : ("BLIND " + std::to_string(pin.index + 1));
        pin.worldPos = lm.pos;
        float nx = std::clamp((lm.pos.x + half) / (2.f * half), 0.04f, 0.96f);
        float nz = std::clamp((lm.pos.z + half) / (2.f * half), 0.04f, 0.96f);
        pin.u = (16.f + nx * 480.f) / float(MapTexSize);
        pin.v = (52.f + nz * 388.f) / float(MapTexSize);
        blinds_.push_back(std::move(pin));
    }
    if (blinds_.empty()) {
        blinds_.push_back({0, "NORTH BLIND", {0.f, 0.f, 0.f}, 0.5f, 0.5f});
    }
    blindIndex_ = std::clamp(blindIndex_, 0, int(blinds_.size()) - 1);
}

void LodgeLogic::ensureDefaultOffers() {
    if (offers_.size() >= 3) return;
    offers_.clear();
    offers_.push_back({"SMALL GAME STALK", {3, -1}, {2, 0}, 1, 90,  false, 6.75f, WeatherPreset::ClearFair,   false});
    offers_.push_back({"MEADOW DOE",       {1, -1}, {1, 0}, 1, 110, false, 7.25f, WeatherPreset::MorningMist, false});
    offers_.push_back({"TROPHY STAG",      {0, -1}, {1, 0}, 1, 160, false, 17.5f, WeatherPreset::LightBreeze, false});
}

void LodgeLogic::setQuestOffers(const std::vector<QuestOffer>& offers) {
    offers_.clear();
    for (const auto& q : offers) {
        if (!q.freeRoam && offers_.size() < 3) offers_.push_back(q);
    }
    ensureDefaultOffers();
    selectedQuest_ = std::clamp(selectedQuest_, 0, 3);
    dirtyQuest_ = true;
}

void LodgeLogic::setFreeRoamOffer(const QuestOffer& offer) {
    freeRoamOffer_ = offer;
    freeRoamOffer_.freeRoam = true;
    if (freeRoamOffer_.title.empty()) freeRoamOffer_.title = "FREE ROAM";
    dirtyQuest_ = true;
}

void LodgeLogic::setLastSummary(const HuntSummary& summary) {
    lastSummary_ = summary;
    dirtyQuest_ = true;
}

void LodgeLogic::setProfile(const WardrobeProfile& profile) {
    bool scoreChanged = (profile_.careerScore != profile.careerScore);
    profile_ = profile;
    sanitizeWardrobeSelection(profile_);
    browseGlasses_ = profile_.glassesIndex;
    browseHat_ = profile_.hatIndex;
    dirtyWardrobe_ = true;
    if (scoreChanged) dirtyQuest_ = true;
}

void LodgeLogic::selectSleeveColor(int index) {
    int clamped = std::clamp(index, 0, kSleeveColorCount - 1);
    if (clamped != profile_.sleeveColor) {
        profile_.sleeveColor = clamped;
        wardrobeChanged_ = true;
        dirtyWardrobe_ = true;
    }
}

void LodgeLogic::selectGlasses(int index) {
    int clamped = std::clamp(index, 0, kGlassesCount - 1);
    browseGlasses_ = clamped;
    dirtyWardrobe_ = true;
    if (isGlassesUnlocked(profile_, clamped) && clamped != profile_.glassesIndex) {
        profile_.glassesIndex = clamped;
        wardrobeChanged_ = true;
    }
}

void LodgeLogic::stepGlasses(int delta) {
    if (delta == 0) return;
    int next = (browseGlasses_ + delta) % kGlassesCount;
    if (next < 0) next += kGlassesCount;
    selectGlasses(next);
}

void LodgeLogic::selectHat(int index) {
    int clamped = std::clamp(index, 0, kHatsCount - 1);
    browseHat_ = clamped;
    dirtyWardrobe_ = true;
    if (isHatUnlocked(profile_, clamped) && clamped != profile_.hatIndex) {
        profile_.hatIndex = clamped;
        wardrobeChanged_ = true;
    }
}

void LodgeLogic::stepHat(int delta) {
    if (delta == 0) return;
    int next = (browseHat_ + delta) % kHatsCount;
    if (next < 0) next += kHatsCount;
    selectHat(next);
}

bool LodgeLogic::consumeWardrobeChanged() {
    bool c = wardrobeChanged_;
    wardrobeChanged_ = false;
    return c;
}

void LodgeLogic::selectWeapon(WeaponKind kind) {
    loadout_ = defaultLoadoutConfig(kind);
    dirtyLoadout_ = true;
}

void LodgeLogic::selectLure(int lureType) {
    int clamped = std::clamp(lureType, 0, 1);
    if (clamped != lureType_) {
        lureType_ = clamped;
        dirtyLoadout_ = true;
    }
}

void LodgeLogic::adjustAmmoSlot(int slot, int delta) {
    if (slot < 0 || slot > 2 || delta == 0) return;
    int maxR = maxLoadoutRounds(loadout_.weapon);
    int curTotal = loadoutTotalRounds(loadout_);
    int cur = loadout_.counts[slot];
    int next = cur + delta;
    if (delta > 0) {
        int room = std::max(0, maxR - curTotal);
        next = cur + std::min(delta, room);
    } else {
        int maxDrop = std::max(0, curTotal - 1);
        int drop = std::min({-delta, cur, maxDrop});
        next = cur - drop;
    }
    if (next != cur) {
        loadout_.counts[slot] = next;
        dirtyLoadout_ = true;
    }
}

void LodgeLogic::setEvenAmmo() {
    int maxR = maxLoadoutRounds(loadout_.weapon);
    int base = maxR / 3;
    int rem = maxR % 3;
    for (int i = 0; i < 3; ++i) {
        loadout_.counts[i] = base + (i < rem ? 1 : 0);
    }
    dirtyLoadout_ = true;
}

void LodgeLogic::setDefaultAmmo() {
    loadout_ = defaultLoadoutConfig(loadout_.weapon);
    dirtyLoadout_ = true;
}

void LodgeLogic::selectBlind(int index) {
    if (blinds_.empty()) return;
    int clamped = std::clamp(index, 0, int(blinds_.size()) - 1);
    if (clamped != blindIndex_) {
        blindIndex_ = clamped;
        dirtyMap_ = true;
    }
}

void LodgeLogic::selectQuest(int index) {
    int clamped = std::clamp(index, 0, 3);
    if (clamped != selectedQuest_) {
        selectedQuest_ = clamped;
        dirtyQuest_ = true;
    }
}

LodgeDeployRequest LodgeLogic::deployRequest() const {
    LodgeDeployRequest req{};
    req.loadout = loadout_;
    if (loadoutTotalRounds(req.loadout) <= 0) {
        req.loadout = defaultLoadoutConfig(req.loadout.weapon);
    }
    req.blindIndex = blindIndex_;
    req.lureType = lureType_;
    if (selectedQuest_ >= 0 && selectedQuest_ < int(offers_.size())) {
        req.quest = offers_[static_cast<std::size_t>(selectedQuest_)];
    } else {
        req.quest = freeRoamOffer_;
        req.quest.freeRoam = true;
        if (req.quest.title.empty()) req.quest.title = "FREE ROAM";
    }
    return req;
}

bool LodgeLogic::consumeHaptic() {
    bool h = hapticPending_;
    hapticPending_ = false;
    return h;
}

avp::Matrix LodgeLogic::loadoutBoardPose() const {
    // Mounted flush on North log wall right beside the gun rack & ammo bench (zero floor posts!)
    return avp::translation(-0.25f, 1.48f, kNorthWall + 0.14f);
}

avp::Matrix LodgeLogic::mapTablePose() const {
    // Central wooden reserve map table on the hearth rug, tilted 28 deg toward player
    return avp::multiply(avp::translation(0.f, 0.94f, -0.75f), rotX(-62.f * iron::pi / 180.f));
}

avp::Matrix LodgeLogic::questBoardPose() const {
    // Mounted flush on North-East log wall cleanly beside the Loadout Board (zero floor posts!)
    return avp::translation(1.35f, 1.48f, kNorthWall + 0.14f);
}

avp::Matrix LodgeLogic::wardrobeBoardPose() const {
    // Mounted flush on South cabin log wall facing into the room (-Z), right beside the live mirror
    return avp::multiply(avp::translation(kWardrobeX, kWardrobeY, kWardrobeZ), rotY(iron::pi));
}

avp::Matrix LodgeLogic::mirrorPose() const {
    // Live wall mirror mounted flush on South cabin log wall facing -Z
    return avp::multiply(avp::translation(kMirrorX, kMirrorY, kMirrorZ), rotY(iron::pi));
}

std::vector<LodgeLogic::RectBtn> LodgeLogic::loadoutButtons() const {
    std::vector<RectBtn> b;
    for (int i = 0; i < 3; ++i) {
        float x0 = 0.04f + float(i) * 0.315f;
        b.push_back({x0, 0.120f, x0 + 0.295f, 0.210f, LBtnWeapon0 + i});
    }
    for (int s = 0; s < 3; ++s) {
        float by0 = 0.295f + float(s) * 0.135f;
        float by1 = by0 + 0.070f;
        int base = LBtnSlotBase + s * 4;
        b.push_back({0.48f, by0, 0.58f, by1, base + 0});
        b.push_back({0.59f, by0, 0.68f, by1, base + 1});
        b.push_back({0.78f, by0, 0.87f, by1, base + 2});
        b.push_back({0.88f, by0, 0.96f, by1, base + 3});
    }
    b.push_back({0.06f, 0.732f, 0.48f, 0.798f, LBtnEven});
    b.push_back({0.52f, 0.732f, 0.94f, 0.798f, LBtnDefault});
    b.push_back({0.06f, 0.855f, 0.48f, 0.960f, LBtnLure0});
    b.push_back({0.52f, 0.855f, 0.94f, 0.960f, LBtnLure1});
    return b;
}

std::vector<LodgeLogic::RectBtn> LodgeLogic::mapButtons() const {
    std::vector<RectBtn> b;
    for (const auto& pin : blinds_) {
        b.push_back({pin.u - 0.095f, pin.v - 0.095f, pin.u + 0.095f, pin.v + 0.095f, pin.index});
    }
    int n = std::max(1, int(blinds_.size()));
    float span = 0.92f / float(n);
    for (int i = 0; i < int(blinds_.size()); ++i) {
        float x0 = 0.04f + float(i) * span;
        b.push_back({x0, 0.875f, x0 + span - 0.015f, 0.965f, i});
    }
    return b;
}

std::vector<LodgeLogic::RectBtn> LodgeLogic::questButtons() const {
    std::vector<RectBtn> b;
    float yTop = lastSummary_.valid ? 0.235f : 0.140f;
    float cardH = lastSummary_.valid ? 0.118f : 0.135f;
    float gap = 0.016f;
    for (int i = 0; i < 3; ++i) {
        float y0 = yTop + float(i) * (cardH + gap);
        b.push_back({0.05f, y0, 0.95f, y0 + cardH, QBtnOffer0 + i});
    }
    float freeY = yTop + 3.f * (cardH + gap);
    b.push_back({0.05f, freeY, 0.95f, freeY + cardH * 0.82f, QBtnFreeRoam});
    b.push_back({0.05f, 0.815f, 0.95f, 0.900f, QBtnDeploy});
    b.push_back({0.25f, 0.915f, 0.75f, 0.972f, QBtnQuit});
    return b;
}

std::vector<LodgeLogic::RectBtn> LodgeLogic::wardrobeButtons() const {
    std::vector<RectBtn> b;
    // 4x4 grid of 16 sleeve color swatches (Y = 0.175..0.460)
    for (int i = 0; i < kSleeveColorCount; ++i) {
        int col = i % 4;
        int row = i / 4;
        float x0 = 0.05f + float(col) * 0.230f;
        float y0 = 0.175f + float(row) * 0.072f;
        b.push_back({x0, y0, x0 + 0.210f, y0 + 0.058f, WBtnColorBase + i});
    }
    // Eyewear PREV / NEXT arrows (Y = 0.525..0.675)
    b.push_back({0.05f, 0.525f, 0.18f, 0.675f, WBtnGlassesPrev});
    b.push_back({0.82f, 0.525f, 0.95f, 0.675f, WBtnGlassesNext});
    // Headwear PREV / NEXT arrows (Y = 0.735..0.885)
    b.push_back({0.05f, 0.735f, 0.18f, 0.885f, WBtnHatPrev});
    b.push_back({0.82f, 0.735f, 0.95f, 0.885f, WBtnHatNext});
    return b;
}

LodgeAction LodgeLogic::update(const XrPlayer& player, const XrControls& controls, float dt) {
    animTime_ += std::clamp(dt, 0.f, 0.25f);

    const int dom = profile_.leftHanded ? 0 : 1;
    const bool domGearFallback = profile_.leftHanded ? player.leftValid : player.rightValid;

    Vec3 rayOrig = player.eye;
    Vec3 rayDir = normalizeSafe(player.headForward, {0, 0, -1});
    if (player.hands[static_cast<std::size_t>(dom)].valid) {
        rayOrig = matPos(player.hands[static_cast<std::size_t>(dom)].aim);
        rayDir = normalizeSafe(matFwd(player.hands[static_cast<std::size_t>(dom)].aim), rayDir);
    } else if (domGearFallback) {
        rayOrig = matPos(player.gear);
        rayDir = normalizeSafe(matFwd(player.gear), rayDir);
    }

    pointerOrigin_ = rayOrig;
    pointerEnd_ = rayOrig + rayDir * 3.4f;
    pointerHit_ = false;

    Station prevSt = hoveredStation_;
    int prevBtn = hoveredButton_;
    hoveredStation_ = Station::None;
    hoveredButton_ = -1;

    float bestT = 1e9f;
    float hitU = 0.f, hitV = 0.f;
    Vec3 bestHit{};

    auto probe = [&](Station st, const avp::Matrix& pose, float w, float h) {
        float t = 0.f, u = 0.f, v = 0.f;
        Vec3 hit{};
        if (intersectPanel(rayOrig, rayDir, pose, w, h, t, u, v, hit) && t < bestT) {
            bestT = t;
            hitU = u;
            hitV = v;
            bestHit = hit;
            hoveredStation_ = st;
            pointerHit_ = true;
        }
    };

    probe(Station::Loadout,  loadoutBoardPose(),  LoadoutW,  LoadoutH);
    probe(Station::Map,      mapTablePose(),      MapSizeM,  MapSizeM);
    probe(Station::Quest,    questBoardPose(),    QuestW,    QuestH);
    probe(Station::Wardrobe, wardrobeBoardPose(), WardrobeW, WardrobeH);

    if (pointerHit_) {
        pointerEnd_ = bestHit;
        auto checkBtns = [&](const std::vector<RectBtn>& btns) {
            for (const auto& btn : btns) {
                if (hitU >= btn.x0 && hitU <= btn.x1 && hitV >= btn.y0 && hitV <= btn.y1) {
                    hoveredButton_ = btn.id;
                    break;
                }
            }
        };
        if (hoveredStation_ == Station::Loadout) checkBtns(loadoutButtons());
        else if (hoveredStation_ == Station::Map) checkBtns(mapButtons());
        else if (hoveredStation_ == Station::Quest) checkBtns(questButtons());
        else if (hoveredStation_ == Station::Wardrobe) checkBtns(wardrobeButtons());
    }

    if (hoveredStation_ != prevSt || hoveredButton_ != prevBtn) {
        if (prevSt == Station::Loadout  || hoveredStation_ == Station::Loadout)  dirtyLoadout_  = true;
        if (prevSt == Station::Map      || hoveredStation_ == Station::Map)      dirtyMap_      = true;
        if (prevSt == Station::Quest    || hoveredStation_ == Station::Quest)    dirtyQuest_    = true;
        if (prevSt == Station::Wardrobe || hoveredStation_ == Station::Wardrobe) dirtyWardrobe_ = true;
        if (hoveredButton_ >= 0) hapticPending_ = true;
    }

    bool click = controls.hand[static_cast<std::size_t>(dom)].triggerPressed || controls.fire;
    if (!click || hoveredButton_ < 0) return LodgeAction::None;

    hapticPending_ = true;
    if (hoveredStation_ == Station::Loadout) {
        if (hoveredButton_ >= LBtnWeapon0 && hoveredButton_ <= LBtnWeapon2) {
            selectWeapon(static_cast<WeaponKind>(hoveredButton_ - LBtnWeapon0));
        } else if (hoveredButton_ == LBtnEven) {
            setEvenAmmo();
        } else if (hoveredButton_ == LBtnDefault) {
            setDefaultAmmo();
        } else if (hoveredButton_ == LBtnLure0 || hoveredButton_ == LBtnLure1) {
            selectLure(hoveredButton_ - LBtnLure0);
        } else if (hoveredButton_ >= LBtnSlotBase && hoveredButton_ < LBtnSlotBase + 12) {
            int off = hoveredButton_ - LBtnSlotBase;
            int slot = off / 4;
            static constexpr int kDeltas[4] = {-3, -1, +1, +3};
            adjustAmmoSlot(slot, kDeltas[off % 4]);
        }
        return LodgeAction::None;
    }

    if (hoveredStation_ == Station::Map) {
        selectBlind(hoveredButton_);
        return LodgeAction::None;
    }

    if (hoveredStation_ == Station::Quest) {
        if (hoveredButton_ >= QBtnOffer0 && hoveredButton_ <= QBtnFreeRoam) {
            selectQuest(hoveredButton_ - QBtnOffer0);
            return LodgeAction::None;
        }
        if (hoveredButton_ == QBtnDeploy) {
            if (loadoutTotalRounds(loadout_) <= 0) setDefaultAmmo();
            return LodgeAction::Deploy;
        }
        if (hoveredButton_ == QBtnQuit) {
            return LodgeAction::Quit;
        }
    }

    if (hoveredStation_ == Station::Wardrobe) {
        if (hoveredButton_ >= WBtnColorBase && hoveredButton_ < WBtnColorBase + kSleeveColorCount) {
            selectSleeveColor(hoveredButton_ - WBtnColorBase);
        } else if (hoveredButton_ == WBtnGlassesPrev) {
            stepGlasses(-1);
        } else if (hoveredButton_ == WBtnGlassesNext) {
            stepGlasses(+1);
        } else if (hoveredButton_ == WBtnHatPrev) {
            stepHat(-1);
        } else if (hoveredButton_ == WBtnHatNext) {
            stepHat(+1);
        }
        return LodgeAction::None;
    }
    return LodgeAction::None;
}

void LodgeLogic::buildMapBase() {
    constexpr int N = MapTexSize;
    mapBaseRgba_.assign(static_cast<std::size_t>(N * N * 4), 255);
    fillRect(mapBaseRgba_, N, N, 0, 0, N, N, {28, 24, 19, 255});
    strokeRect(mapBaseRgba_, N, N, 2, 2, N - 2, N - 2, 3, {158, 128, 76, 255});

    constexpr int x0 = 16, x1 = 496, y0 = 52, y1 = 440;
    constexpr int mw = x1 - x0, mh = y1 - y0;
    constexpr float half = vhunt::playLimit;
    std::vector<float> hgrid(static_cast<std::size_t>(mw * mh), 0.f);

    for (int py = 0; py < mh; ++py) {
        float wz = -half + (float(py) + 0.5f) / float(mh) * (2.f * half);
        for (int px = 0; px < mw; ++px) {
            float wx = -half + (float(px) + 0.5f) / float(mw) * (2.f * half);
            float h = vhunt::groundHeight(wx, wz);
            float wd = vhunt::waterDepth(wx, wz);
            float mf = std::clamp(vhunt::meadowFactor(wx, wz), 0.f, 1.f);
            hgrid[static_cast<std::size_t>(py * mw + px)] = h;

            Color4 c{};
            if (wd > 0.04f) {
                float deep = std::clamp(wd / 1.4f, 0.f, 1.f);
                c = {uint8_t(52 - 22 * deep), uint8_t(126 - 30 * deep), uint8_t(148 - 22 * deep), 255};
            } else {
                float elev = std::clamp((h - 4.f) / 38.f, 0.f, 1.f);
                float r = 136.f + 56.f * mf + 26.f * elev;
                float g = 148.f + 46.f * mf + 18.f * elev;
                float b = 104.f + 34.f * mf + 12.f * elev;
                c = {uint8_t(std::clamp(r, 0.f, 255.f)),
                     uint8_t(std::clamp(g, 0.f, 255.f)),
                     uint8_t(std::clamp(b, 0.f, 255.f)), 255};
            }
            putPx(mapBaseRgba_, N, N, x0 + px, y0 + py, c);
        }
    }
    for (int py = 1; py < mh; ++py) {
        for (int px = 1; px < mw; ++px) {
            float h = hgrid[static_cast<std::size_t>(py * mw + px)];
            float hx = hgrid[static_cast<std::size_t>(py * mw + px - 1)];
            float hy = hgrid[static_cast<std::size_t>((py - 1) * mw + px)];
            int b0 = int(std::floor(h / 6.f));
            if (b0 != int(std::floor(hx / 6.f)) || b0 != int(std::floor(hy / 6.f))) {
                std::size_t off = static_cast<std::size_t>(((y0 + py) * N + (x0 + px)) * 4);
                mapBaseRgba_[off] = uint8_t(mapBaseRgba_[off] * 0.78f);
                mapBaseRgba_[off + 1] = uint8_t(mapBaseRgba_[off + 1] * 0.78f);
                mapBaseRgba_[off + 2] = uint8_t(mapBaseRgba_[off + 2] * 0.78f);
            }
        }
    }
    strokeRect(mapBaseRgba_, N, N, x0 - 1, y0 - 1, x1 + 1, y1 + 1, 2, {92, 74, 48, 255});
    drawText(mapBaseRgba_, N, N, x1 - 24, y0 + 10, 2, "N", {34, 28, 20, 255}, true);
}

bool LodgeLogic::rasterizeLoadoutIfDirty(std::vector<uint8_t>& rgba) {
    if (!dirtyLoadout_ && rgba.size() == static_cast<std::size_t>(LoadoutTexW * LoadoutTexH * 4))
        return false;
    dirtyLoadout_ = false;
    constexpr int W = LoadoutTexW, H = LoadoutTexH;
    rgba.assign(static_cast<std::size_t>(W * H * 4), 255);

    fillRect(rgba, W, H, 0, 0, W, H, {22, 26, 22, 255});
    strokeRect(rgba, W, H, 2, 2, W - 2, H - 2, 4, {132, 110, 68, 255});
    fillRect(rgba, W, H, 6, 6, W - 6, 64, {32, 38, 30, 255});
    drawText(rgba, W, H, W / 2, 16, 3, "FIREARM, AMMO & LURE", {238, 224, 184, 255}, true);
    drawText(rgba, W, H, W / 2, 44, 2, "CHOOSE 1 WEAPON + 1 LURE", {174, 186, 164, 255}, true);

    static constexpr const char* kWeapLabels[3] = {"LEVER .30-30", "BOLT .303", "PUMP 12GA"};
    for (int i = 0; i < 3; ++i) {
        int x0 = int(std::round((0.04f + float(i) * 0.315f) * W));
        int x1 = int(std::round((0.04f + float(i) * 0.315f + 0.295f) * W));
        int y0 = int(std::round(0.120f * H));
        int y1 = int(std::round(0.210f * H));
        bool sel = (int(loadout_.weapon) == i);
        bool hov = (hoveredStation_ == Station::Loadout && hoveredButton_ == LBtnWeapon0 + i);
        Color4 bg = sel ? Color4{56, 86, 52, 255} : (hov ? Color4{52, 62, 50, 255} : Color4{34, 40, 34, 255});
        Color4 br = sel ? Color4{226, 192, 92, 255} : (hov ? Color4{176, 162, 118, 255} : Color4{84, 92, 80, 255});
        fillRect(rgba, W, H, x0, y0, x1, y1, bg);
        strokeRect(rgba, W, H, x0, y0, x1, y1, sel ? 3 : 2, br);
        drawText(rgba, W, H, (x0 + x1) / 2, y0 + 19, 2, kWeapLabels[i],
                 sel ? Color4{250, 244, 224, 255} : Color4{192, 198, 188, 255}, true);
    }

    int maxR = maxLoadoutRounds(loadout_.weapon);
    int totalR = loadoutTotalRounds(loadout_);
    drawText(rgba, W, H, 24, 136, 2, "AMMUNITION BUDGET (FULL + 3 RELOADS)", {176, 188, 166, 255});

    for (int s = 0; s < 3; ++s) {
        AmmoType ammo = ammoForBeltSlot(loadout_.weapon, s);
        int rowY0 = int(std::round((0.265f + float(s) * 0.135f) * H));
        int rowY1 = rowY0 + 72;
        fillRect(rgba, W, H, 18, rowY0, W - 18, rowY1, {30, 35, 30, 255});
        strokeRect(rgba, W, H, 18, rowY0, W - 18, rowY1, 2, {72, 80, 68, 255});
        fillRect(rgba, W, H, 20, rowY0 + 2, 32, rowY1 - 2, ammoSwatch(ammo));

        drawText(rgba, W, H, 40, rowY0 + 6,  2, ammoShortLabel(ammo), {242, 238, 222, 255});
        drawText(rgba, W, H, 40, rowY0 + 28, 1, std::string("GAME: ") + ammoTargetGameLabel(ammo), {172, 218, 154, 255});
        drawText(rgba, W, H, 40, rowY0 + 46, 1, ammoDetailLabel(ammo), {184, 194, 182, 255});

        int base = LBtnSlotBase + s * 4;
        static constexpr const char* kStepLbl[4] = {"-3", "-1", "+1", "+3"};
        static constexpr float kBtnX0[4] = {0.48f, 0.59f, 0.78f, 0.88f};
        static constexpr float kBtnX1[4] = {0.58f, 0.68f, 0.87f, 0.96f};
        int by0 = int(std::round((0.295f + float(s) * 0.135f) * H));
        int by1 = int(std::round((0.365f + float(s) * 0.135f) * H));
        for (int k = 0; k < 4; ++k) {
            int bx0 = int(std::round(kBtnX0[k] * W));
            int bx1 = int(std::round(kBtnX1[k] * W));
            bool hov = (hoveredStation_ == Station::Loadout && hoveredButton_ == base + k);
            fillRect(rgba, W, H, bx0, by0, bx1, by1, hov ? Color4{76, 98, 68, 255} : Color4{44, 52, 44, 255});
            strokeRect(rgba, W, H, bx0, by0, bx1, by1, 2, hov ? Color4{226, 194, 98, 255} : Color4{96, 108, 92, 255});
            drawText(rgba, W, H, (bx0 + bx1) / 2, by0 + 14, 2, kStepLbl[k], {242, 240, 228, 255}, true);
        }
        int countCx = int(std::round(0.73f * W));
        drawText(rgba, W, H, countCx, by0 + 10, 3, std::to_string(loadout_.counts[s]),
                 loadout_.counts[s] > 0 ? Color4{244, 222, 134, 255} : Color4{118, 124, 118, 255}, true);
    }

    int barY0 = 404, barY1 = 430;
    fillRect(rgba, W, H, 24, barY0, W - 24, barY1, {16, 20, 16, 255});
    int fillW = int(std::round(float(W - 52) * std::clamp(float(totalR) / float(std::max(1, maxR)), 0.f, 1.f)));
    fillRect(rgba, W, H, 26, barY0 + 2, 26 + fillW, barY1 - 2, {74, 128, 68, 255});
    strokeRect(rgba, W, H, 24, barY0, W - 24, barY1, 2, {124, 134, 114, 255});
    char totBuf[48];
    std::snprintf(totBuf, sizeof(totBuf), "TOTAL ROUNDS: %d / %d", totalR, maxR);
    drawText(rgba, W, H, W / 2, barY0 + 6, 2, totBuf, {248, 246, 236, 255}, true);

    auto drawPreset = [&](float fx0, float fx1, int id, const char* lbl) {
        int x0 = int(std::round(fx0 * W)), x1 = int(std::round(fx1 * W));
        int y0 = int(std::round(0.732f * H)), y1 = int(std::round(0.798f * H));
        bool hov = (hoveredStation_ == Station::Loadout && hoveredButton_ == id);
        fillRect(rgba, W, H, x0, y0, x1, y1, hov ? Color4{72, 92, 64, 255} : Color4{40, 48, 40, 255});
        strokeRect(rgba, W, H, x0, y0, x1, y1, 2, hov ? Color4{226, 194, 98, 255} : Color4{102, 112, 96, 255});
        drawText(rgba, W, H, (x0 + x1) / 2, y0 + 13, 2, lbl, {236, 234, 222, 255}, true);
    };
    drawPreset(0.06f, 0.48f, LBtnEven, "EVEN SPLIT");
    drawPreset(0.52f, 0.94f, LBtnDefault, "DEFAULT LOAD");

    drawText(rgba, W, H, W / 2, 489, 2, "HUNTING LURE (RIGHT HIP)", {226, 206, 152, 255}, true);
    static constexpr const char* kLureTitle[2] = {"DEER LURE", "BOAR LURE"};
    static constexpr const char* kLureSub[2]   = {"STAG & DOE CALL", "WILD BOAR GRUNT"};
    static constexpr float kLureX0[2] = {0.06f, 0.52f};
    static constexpr float kLureX1[2] = {0.48f, 0.94f};
    for (int i = 0; i < 2; ++i) {
        int x0 = int(std::round(kLureX0[i] * W));
        int x1 = int(std::round(kLureX1[i] * W));
        int y0 = int(std::round(0.855f * H));
        int y1 = int(std::round(0.960f * H));
        bool sel = (lureType_ == i);
        bool hov = (hoveredStation_ == Station::Loadout && hoveredButton_ == LBtnLure0 + i);
        Color4 bg = sel ? Color4{56, 86, 52, 255} : (hov ? Color4{52, 62, 50, 255} : Color4{34, 40, 34, 255});
        Color4 br = sel ? Color4{226, 192, 92, 255} : (hov ? Color4{176, 162, 118, 255} : Color4{84, 92, 80, 255});
        fillRect(rgba, W, H, x0, y0, x1, y1, bg);
        strokeRect(rgba, W, H, x0, y0, x1, y1, sel ? 3 : 2, br);
        drawText(rgba, W, H, (x0 + x1) / 2, y0 + 12, 2, kLureTitle[i],
                 sel ? Color4{250, 244, 224, 255} : Color4{192, 198, 188, 255}, true);
        drawText(rgba, W, H, (x0 + x1) / 2, y0 + 38, 1, kLureSub[i],
                 sel ? Color4{186, 228, 164, 255} : Color4{152, 162, 148, 255}, true);
    }

    return true;
}

bool LodgeLogic::rasterizeMapIfDirty(std::vector<uint8_t>& rgba) {
    if (!dirtyMap_ && rgba.size() == static_cast<std::size_t>(MapTexSize * MapTexSize * 4))
        return false;
    dirtyMap_ = false;
    constexpr int N = MapTexSize;
    rgba = mapBaseRgba_;

    fillRect(rgba, N, N, 6, 6, N - 6, 46, {34, 28, 22, 255});
    std::string banner = "START: " + (blindIndex_ < int(blinds_.size()) ? blinds_[blindIndex_].name : "BLIND");
    drawText(rgba, N, N, N / 2, 16, 2, banner, {244, 220, 134, 255}, true);

    for (const auto& pin : blinds_) {
        int cx = int(std::round(pin.u * N));
        int cy = int(std::round(pin.v * N));
        bool sel = (pin.index == blindIndex_);
        bool hov = (hoveredStation_ == Station::Map && hoveredButton_ == pin.index);
        if (sel) {
            drawRing(rgba, N, N, cx, cy, 16, 22, {244, 210, 74, 255});
            drawDisc(rgba, N, N, cx, cy, 12, {48, 164, 72, 255});
        } else {
            drawRing(rgba, N, N, cx, cy, 13, 17, hov ? Color4{236, 206, 112, 255} : Color4{56, 40, 26, 255});
            drawDisc(rgba, N, N, cx, cy, 11, hov ? Color4{176, 112, 48, 255} : Color4{134, 78, 36, 255});
        }
        drawText(rgba, N, N, cx, cy - 6, 2, std::to_string(pin.index + 1), {250, 248, 240, 255}, true);
        int labelY = (cy > 100) ? (cy - 34) : (cy + 26);
        int textW = int(pin.name.size()) * 12;
        int lx = std::clamp(cx, 24 + textW / 2, N - 24 - textW / 2);
        fillRect(rgba, N, N, lx - textW / 2 - 4, labelY - 3, lx + textW / 2 + 4, labelY + 17, {22, 20, 16, 255});
        drawText(rgba, N, N, lx, labelY, 2, pin.name,
                 sel ? Color4{248, 224, 112, 255} : Color4{226, 218, 198, 255}, true);
    }

    int n = std::max(1, int(blinds_.size()));
    float span = 0.92f / float(n);
    for (int i = 0; i < int(blinds_.size()); ++i) {
        int x0 = int(std::round((0.04f + float(i) * span) * N));
        int x1 = int(std::round((0.04f + float(i) * span + span - 0.015f) * N));
        int y0 = int(std::round(0.875f * N));
        int y1 = int(std::round(0.965f * N));
        bool sel = (i == blindIndex_);
        bool hov = (hoveredStation_ == Station::Map && hoveredButton_ == i);
        fillRect(rgba, N, N, x0, y0, x1, y1,
                 sel ? Color4{54, 96, 52, 255} : (hov ? Color4{64, 58, 44, 255} : Color4{38, 34, 28, 255}));
        strokeRect(rgba, N, N, x0, y0, x1, y1, sel ? 3 : 2,
                   sel ? Color4{240, 206, 86, 255} : Color4{118, 102, 74, 255});
        drawText(rgba, N, N, (x0 + x1) / 2, y0 + 16, 2, blinds_[i].name,
                 sel ? Color4{252, 246, 224, 255} : Color4{206, 198, 182, 255}, true);
    }
    return true;
}

bool LodgeLogic::rasterizeQuestIfDirty(std::vector<uint8_t>& rgba) {
    if (!dirtyQuest_ && rgba.size() == static_cast<std::size_t>(QuestTexW * QuestTexH * 4))
        return false;
    dirtyQuest_ = false;
    constexpr int W = QuestTexW, H = QuestTexH;
    rgba.assign(static_cast<std::size_t>(W * H * 4), 255);

    fillRect(rgba, W, H, 0, 0, W, H, {28, 24, 20, 255});
    strokeRect(rgba, W, H, 2, 2, W - 2, H - 2, 4, {146, 118, 72, 255});
    fillRect(rgba, W, H, 6, 6, W - 6, 68, {40, 32, 24, 255});
    drawText(rgba, W, H, W / 2, 12, 3, "HUNTING BOARD", {242, 224, 178, 255}, true);
    {
        const int pts = std::max(0, profile_.careerScore);
        const int rIdx = hunterRankIndex(pts);
        const char* rName = hunterRankName(pts);
        const int delta = pointsToNextRank(pts);
        const char* nextName = nextHunterRankName(pts);
        const bool isMaster = (delta == 0) || !nextName || !*nextName;
        char rankBuf[96];
        if (isMaster) {
            std::snprintf(rankBuf, sizeof(rankBuf), "RANK: MASTER * %d PTS * TROPHY CONTRACTS", pts);
        } else {
            std::snprintf(rankBuf, sizeof(rankBuf), "RANK: %s * %d PTS (%d TO %s)",
                          rName ? rName : "NOVICE", pts, delta, nextName);
        }
        drawText(rgba, W, H, W / 2, 40, 1, rankBuf,
                 isMaster ? Color4{252, 214, 102, 255} : Color4{212, 198, 164, 255}, true);

        // Thin gold progress bar toward next Hunter Rank (full gold at Master)
        constexpr int bx0 = 36, bx1 = W - 36, by0 = 53, by1 = 61;
        fillRect(rgba, W, H, bx0, by0, bx1, by1, {24, 20, 16, 255});
        strokeRect(rgba, W, H, bx0, by0, bx1, by1, 1, {118, 96, 62, 255});
        float frac = 1.f;
        if (!isMaster) {
            int curMin = hunterRankMinPoints(rIdx);
            int nextMin = hunterRankMinPoints(rIdx + 1);
            int span = std::max(1, nextMin - curMin);
            frac = std::clamp(float(pts - curMin) / float(span), 0.f, 1.f);
        }
        int fillW = int(std::round(float((bx1 - 1) - (bx0 + 1)) * frac));
        if (fillW > 0) {
            fillRect(rgba, W, H, bx0 + 1, by0 + 1, bx0 + 1 + fillW, by1 - 1,
                     isMaster ? Color4{250, 206, 86, 255} : Color4{218, 174, 72, 255});
        }
    }

    if (lastSummary_.valid) {
        const bool failed = lastSummary_.reason.find("FAILED") != std::string::npos;
        Color4 bgCol = failed ? Color4{86, 24, 22, 255}
                     : (lastSummary_.questCompleted ? Color4{38, 68, 42, 255} : Color4{52, 42, 32, 255});
        Color4 bdCol = failed ? Color4{238, 86, 78, 255}
                     : (lastSummary_.questCompleted ? Color4{126, 212, 118, 255} : Color4{198, 152, 82, 255});
        Color4 l1Col = failed ? Color4{255, 206, 198, 255} : Color4{246, 238, 212, 255};
        Color4 l2Col = failed ? Color4{242, 174, 166, 255} : Color4{218, 226, 178, 255};
        fillRect(rgba, W, H, 20, 74, W - 20, 132, bgCol);
        strokeRect(rgba, W, H, 20, 74, W - 20, 132, failed ? 3 : 2, bdCol);
        std::string line1 = "LAST: " + (lastSummary_.reason.empty() ? "RETURNED" : lastSummary_.reason);
        if (line1.size() > 37) line1.resize(37);
        drawText(rgba, W, H, W / 2, 82, 2, line1, l1Col, true);
        char line2[80];
        std::snprintf(line2, sizeof(line2), "SCORE %+d (%s) * HARVESTS %d",
                      lastSummary_.huntScore, lastSummary_.grade ? lastSummary_.grade : "UNRATED",
                      lastSummary_.harvests);
        drawText(rgba, W, H, W / 2, 106, 2, line2, l2Col, true);
    }

    auto btns = questButtons();
    for (int i = 0; i < 3 && i < int(offers_.size()); ++i) {
        const auto& btn = btns[static_cast<std::size_t>(i)];
        const auto& q = offers_[static_cast<std::size_t>(i)];
        int x0 = int(std::round(btn.x0 * W)), x1 = int(std::round(btn.x1 * W));
        int y0 = int(std::round(btn.y0 * H)), y1 = int(std::round(btn.y1 * H));
        bool sel = (selectedQuest_ == i);
        bool hov = (hoveredStation_ == Station::Quest && hoveredButton_ == QBtnOffer0 + i);
        bool bearContract = isBearQuest(q);
        bool adverseHigh = q.adverseConditions && !bearContract;
        Color4 cardFill = bearContract
            ? (sel ? Color4{86, 46, 36, 255} : (hov ? Color4{72, 40, 32, 255} : Color4{56, 30, 26, 255}))
            : (adverseHigh
                ? (sel ? Color4{46, 68, 86, 255} : (hov ? Color4{42, 52, 66, 255} : Color4{34, 42, 54, 255}))
                : (sel ? Color4{56, 84, 52, 255} : (hov ? Color4{60, 52, 42, 255} : Color4{42, 36, 30, 255})));
        Color4 cardEdge = bearContract
            ? (sel ? Color4{254, 218, 108, 255} : Color4{226, 152, 74, 255})
            : (adverseHigh
                ? (sel ? Color4{252, 216, 104, 255} : Color4{224, 168, 68, 255})
                : (sel ? Color4{236, 202, 94, 255} : Color4{110, 96, 74, 255}));
        fillRect(rgba, W, H, x0, y0, x1, y1, cardFill);
        strokeRect(rgba, W, H, x0, y0, x1, y1, (sel || bearContract || adverseHigh) ? 3 : 2, cardEdge);
        drawText(rgba, W, H, x0 + 16, y0 + 8, 2, q.title,
                 bearContract ? Color4{255, 232, 186, 255}
                              : (adverseHigh ? Color4{242, 240, 224, 255} : Color4{246, 240, 220, 255}));
        std::string targetLine = formatQuestTargets(q);
        if (bearContract) {
            if (q.objectiveCount == 1 && q.targetSpecies[0] == 5 && q.targetCount[0] == 1) {
                targetLine = "[MASTER] 1 BROWN BEAR";
            } else {
                targetLine = "[MASTER] " + targetLine;
            }
        }
        drawText(rgba, W, H, x0 + 16, y0 + 28, 2, targetLine,
                 bearContract ? Color4{252, 206, 108, 255}
                              : (adverseHigh ? Color4{208, 228, 238, 255} : Color4{176, 214, 156, 255}));
        std::string condLine = formatClockHHMM(q.startHour) + " * " + weatherPresetLabel(q.weatherPreset);
        if (adverseHigh) condLine += " * HIGH REWARD";
        drawText(rgba, W, H, x0 + 16, y0 + 49, 1, condLine,
                 adverseHigh ? Color4{248, 202, 102, 255}
                             : (bearContract ? Color4{226, 188, 146, 255} : Color4{176, 194, 174, 255}));
        if (q.rewardBonus > 0) {
            std::string bonus = "+" + std::to_string(q.rewardBonus) + " PTS";
            drawText(rgba, W, H, x1 - 14 - int(bonus.size()) * 12, y0 + 8, 2, bonus, {244, 206, 92, 255});
        }
    }

    {
        const auto& btn = btns[3];
        int x0 = int(std::round(btn.x0 * W)), x1 = int(std::round(btn.x1 * W));
        int y0 = int(std::round(btn.y0 * H)), y1 = int(std::round(btn.y1 * H));
        bool sel = (selectedQuest_ == 3);
        bool hov = (hoveredStation_ == Station::Quest && hoveredButton_ == QBtnFreeRoam);
        fillRect(rgba, W, H, x0, y0, x1, y1,
                 sel ? Color4{52, 82, 74, 255} : (hov ? Color4{56, 54, 46, 255} : Color4{38, 36, 32, 255}));
        strokeRect(rgba, W, H, x0, y0, x1, y1, sel ? 3 : 2,
                   sel ? Color4{142, 224, 186, 255} : Color4{100, 96, 82, 255});
        drawText(rgba, W, H, x0 + 16, y0 + 10, 2, "FREE ROAM", {242, 244, 232, 255});
        std::string freeCond = formatClockHHMM(freeRoamOffer_.startHour) + " * "
                             + weatherPresetLabel(freeRoamOffer_.weatherPreset) + " * OPEN RESERVE";
        drawText(rgba, W, H, x0 + 16, y0 + 34, 1, freeCond, {186, 212, 200, 255});
    }

    {
        const auto& btn = btns[4];
        int x0 = int(std::round(btn.x0 * W)), x1 = int(std::round(btn.x1 * W));
        int y0 = int(std::round(btn.y0 * H)), y1 = int(std::round(btn.y1 * H));
        bool hov = (hoveredStation_ == Station::Quest && hoveredButton_ == QBtnDeploy);
        fillRect(rgba, W, H, x0, y0, x1, y1, hov ? Color4{74, 138, 68, 255} : Color4{52, 108, 52, 255});
        strokeRect(rgba, W, H, x0, y0, x1, y1, 3, hov ? Color4{250, 230, 128, 255} : Color4{158, 220, 134, 255});
        drawText(rgba, W, H, (x0 + x1) / 2, y0 + 16, 3, "DEPLOY TO RESERVE", {252, 250, 240, 255}, true);
    }

    {
        const auto& btn = btns[5];
        int x0 = int(std::round(btn.x0 * W)), x1 = int(std::round(btn.x1 * W));
        int y0 = int(std::round(btn.y0 * H)), y1 = int(std::round(btn.y1 * H));
        bool hov = (hoveredStation_ == Station::Quest && hoveredButton_ == QBtnQuit);
        fillRect(rgba, W, H, x0, y0, x1, y1, hov ? Color4{142, 46, 42, 255} : Color4{92, 34, 32, 255});
        strokeRect(rgba, W, H, x0, y0, x1, y1, 2, hov ? Color4{242, 142, 132, 255} : Color4{164, 86, 80, 255});
        drawText(rgba, W, H, (x0 + x1) / 2, y0 + 10, 2, "QUIT GAME", {248, 232, 228, 255}, true);
    }

    return true;
}

bool LodgeLogic::rasterizeWardrobeIfDirty(std::vector<uint8_t>& rgba) {
    if (!dirtyWardrobe_ && !rgba.empty()) return false;
    dirtyWardrobe_ = false;
    constexpr int W = WardrobeTexW, H = WardrobeTexH;
    rgba.assign(static_cast<std::size_t>(W * H * 4), 255);

    fillRect(rgba, W, H, 0, 0, W, H, {28, 25, 20, 255});
    strokeRect(rgba, W, H, 3, 3, W - 3, H - 3, 3, {164, 134, 80, 255});
    fillRect(rgba, W, H, 6, 6, W - 6, 56, {44, 36, 26, 255});

    drawText(rgba, W, H, 20, 18, 3, "WARDROBE", {248, 236, 200, 255});
    std::string achStr = "ACHIEVEMENTS: " + std::to_string(unlockedAchievementCount(profile_))
                       + "/" + std::to_string(kAchievementCount);
    drawText(rgba, W, H, W - 18 - int(achStr.size()) * 12, 24, 2, achStr, {244, 206, 92, 255});

    // Section 1: 16-Colour Jacket & Sleeve Picker
    std::string sleeveHdr = std::string("JACKET COLOR: ") + sleeveColorDef(profile_.sleeveColor).name;
    drawText(rgba, W, H, 24, 74, 2, sleeveHdr, {226, 214, 182, 255});

    auto btns = wardrobeButtons();
    for (int i = 0; i < kSleeveColorCount; ++i) {
        const auto& btn = btns[static_cast<std::size_t>(i)];
        int x0 = int(std::round(btn.x0 * W)), x1 = int(std::round(btn.x1 * W));
        int y0 = int(std::round(btn.y0 * H)), y1 = int(std::round(btn.y1 * H));
        const auto& def = kSleeveColors[static_cast<std::size_t>(i)];
        Color4 sw{
            static_cast<uint8_t>(std::clamp(int(std::round(def.rgb.x * 255.f)), 0, 255)),
            static_cast<uint8_t>(std::clamp(int(std::round(def.rgb.y * 255.f)), 0, 255)),
            static_cast<uint8_t>(std::clamp(int(std::round(def.rgb.z * 255.f)), 0, 255)),
            255
        };
        bool sel = (profile_.sleeveColor == i);
        bool hov = (hoveredStation_ == Station::Wardrobe && hoveredButton_ == btn.id);
        fillRect(rgba, W, H, x0, y0, x1, y1, sw);
        // Subtle top gloss highlight on each cloth swatch
        Color4 hi{
            static_cast<uint8_t>(std::min(255, int(sw.r) + 22)),
            static_cast<uint8_t>(std::min(255, int(sw.g) + 22)),
            static_cast<uint8_t>(std::min(255, int(sw.b) + 22)),
            255
        };
        fillRect(rgba, W, H, x0 + 4, y0 + 4, x1 - 4, y0 + 10, hi);
        if (sel) {
            strokeRect(rgba, W, H, x0 - 2, y0 - 2, x1 + 2, y1 + 2, 4, {254, 238, 138, 255});
            strokeRect(rgba, W, H, x0 + 2, y0 + 2, x1 - 2, y1 - 2, 2, {24, 20, 16, 255});
        } else {
            strokeRect(rgba, W, H, x0, y0, x1, y1, hov ? 3 : 2,
                       hov ? Color4{248, 224, 128, 255} : Color4{84, 76, 62, 255});
        }
    }

    // Helper for Eyewear & Headwear selector rows
    auto drawCosmeticRow = [&](const char* title, int titleY,
                               const RectBtn& prevBtn, const RectBtn& nextBtn,
                               int browseIdx, int equippedIdx, int totalCount,
                               const CosmeticItem& item, bool unlocked, const char* equippedName) {
        drawText(rgba, W, H, 24, titleY, 2, title, {226, 214, 182, 255});
        int py0 = int(std::round(prevBtn.y0 * H)), py1 = int(std::round(prevBtn.y1 * H));
        int px0 = int(std::round(prevBtn.x0 * W)), px1 = int(std::round(prevBtn.x1 * W));
        int nx0 = int(std::round(nextBtn.x0 * W)), nx1 = int(std::round(nextBtn.x1 * W));

        auto drawArrow = [&](int x0, int y0, int x1, int y1, int btnId, const char* sym) {
            bool hov = (hoveredStation_ == Station::Wardrobe && hoveredButton_ == btnId);
            fillRect(rgba, W, H, x0, y0, x1, y1, hov ? Color4{84, 74, 52, 255} : Color4{50, 44, 34, 255});
            strokeRect(rgba, W, H, x0, y0, x1, y1, 2, hov ? Color4{252, 230, 128, 255} : Color4{134, 118, 86, 255});
            drawText(rgba, W, H, (x0 + x1) / 2, (y0 + y1) / 2 - 10, 3, sym, {248, 240, 214, 255}, true);
        };
        drawArrow(px0, py0, px1, py1, prevBtn.id, "<");
        drawArrow(nx0, py0, nx1, py1, nextBtn.id, ">");

        int cx0 = px1 + 10, cx1 = nx0 - 10;
        Color4 cardBg = unlocked ? Color4{42, 54, 42, 255} : Color4{54, 34, 34, 255};
        Color4 cardBr = unlocked ? Color4{146, 206, 124, 255} : Color4{192, 92, 82, 255};
        fillRect(rgba, W, H, cx0, py0, cx1, py1, cardBg);
        strokeRect(rgba, W, H, cx0, py0, cx1, py1, 2, cardBr);

        std::string itemTitle = std::to_string(browseIdx + 1) + "/" + std::to_string(totalCount)
                              + " " + item.name;
        drawText(rgba, W, H, (cx0 + cx1) / 2, py0 + 12, 2, itemTitle, {252, 246, 228, 255}, true);

        if (unlocked) {
            std::string st = (browseIdx == equippedIdx)
                           ? (browseIdx == 0 ? "NONE EQUIPPED" : "EQUIPPED")
                           : "UNLOCKED";
            drawText(rgba, W, H, (cx0 + cx1) / 2, py0 + 44, 2, st, {158, 234, 140, 255}, true);
            if (item.requiredAchievement != AchievementId::None) {
                if (const auto* ach = achievementDef(item.requiredAchievement)) {
                    drawText(rgba, W, H, (cx0 + cx1) / 2, py0 + 68, 1,
                             std::string("EARNED: ") + ach->name, {218, 204, 146, 255}, true);
                }
            }
        } else {
            drawText(rgba, W, H, (cx0 + cx1) / 2, py0 + 36, 2, "[LOCKED]", {248, 122, 110, 255}, true);
            if (const auto* ach = achievementDef(item.requiredAchievement)) {
                drawText(rgba, W, H, (cx0 + cx1) / 2, py0 + 58, 1,
                         std::string(ach->name) + ": " + ach->description, {244, 206, 108, 255}, true);
            }
            drawText(rgba, W, H, (cx0 + cx1) / 2, py0 + 74, 1,
                     std::string("WEARING: ") + equippedName, {176, 172, 158, 255}, true);
        }
    };

    const auto& gItem = kGlassesCatalog[static_cast<std::size_t>(browseGlasses_)];
    drawCosmeticRow("EYEWEAR (GLASSES)", 292,
                    btns[kSleeveColorCount + 0], btns[kSleeveColorCount + 1],
                    browseGlasses_, profile_.glassesIndex, kGlassesCount,
                    gItem, isGlassesUnlocked(profile_, browseGlasses_),
                    kGlassesCatalog[static_cast<std::size_t>(profile_.glassesIndex)].name);

    const auto& hItem = kHatsCatalog[static_cast<std::size_t>(browseHat_)];
    drawCosmeticRow("HEADWEAR (HATS)", 418,
                    btns[kSleeveColorCount + 2], btns[kSleeveColorCount + 3],
                    browseHat_, profile_.hatIndex, kHatsCount,
                    hItem, isHatUnlocked(profile_, browseHat_),
                    kHatsCatalog[static_cast<std::size_t>(profile_.hatIndex)].name);

    drawText(rgba, W, H, W / 2, 558, 1, "LOOK IN THE MIRROR TO PREVIEW * AUTO-SAVES", {188, 178, 152, 255}, true);
    return true;
}

// --- Lodge GPU Renderer ---

Lodge::Lodge(iron::MeshRenderer& renderer) : renderer_(renderer) {
    cabinMesh_ = renderer_.upload(buildCabinMesh());
    emberMesh_ = renderer_.upload(buildEmberMesh());
    flameMesh_ = renderer_.upload(buildFlameMesh());
    rackHighlightMesh_ = renderer_.upload(buildRackHighlightMesh());
    lureHighlightMesh_ = renderer_.upload(buildLureHighlightMesh());
    deerLureMesh_ = renderer_.upload(buildDeerLureMesh());
    boarLureMesh_ = renderer_.upload(buildBoarLureMesh());
    loadoutQuad_  = renderer_.upload(buildFramedPanelQuad(LodgeLogic::LoadoutW,  LodgeLogic::LoadoutH,  {0.24f, 0.15f, 0.09f}, true));
    mapQuad_      = renderer_.upload(buildFramedPanelQuad(LodgeLogic::MapSizeM,  LodgeLogic::MapSizeM,  {0.26f, 0.16f, 0.09f}, true));
    questQuad_    = renderer_.upload(buildFramedPanelQuad(LodgeLogic::QuestW,    LodgeLogic::QuestH,    {0.26f, 0.16f, 0.09f}, true));
    wardrobeQuad_ = renderer_.upload(buildFramedPanelQuad(LodgeLogic::WardrobeW, LodgeLogic::WardrobeH, {0.26f, 0.16f, 0.09f}, true));
    mirrorQuad_   = renderer_.upload(buildMirrorQuad(LodgeLogic::MirrorW, LodgeLogic::MirrorH));
    beamMesh_     = renderer_.upload(buildUnitBeam({0.95f, 0.86f, 0.56f}));
    dotMesh_      = renderer_.upload(buildUnitDot({1.00f, 0.94f, 0.68f}));
    fadeQuad_     = renderer_.upload(buildFadeQuad());

    glGenTextures(1, &loadoutTex_);
    glGenTextures(1, &mapTex_);
    glGenTextures(1, &questTex_);
    glGenTextures(1, &wardrobeTex_);
    syncTextures();
    syncAmmoPiles();

    // Allocate 512x512 offscreen FBO + color texture + depth renderbuffer for live wall mirror
    GLint prevFbo = 0;
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prevFbo);
    glGenTextures(1, &mirrorTex_);
    glBindTexture(GL_TEXTURE_2D, mirrorTex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, LodgeLogic::MirrorTexSize, LodgeLogic::MirrorTexSize,
                 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    glGenRenderbuffers(1, &mirrorDepth_);
    glBindRenderbuffer(GL_RENDERBUFFER, mirrorDepth_);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24,
                          LodgeLogic::MirrorTexSize, LodgeLogic::MirrorTexSize);

    glGenFramebuffers(1, &mirrorFbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, mirrorFbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, mirrorTex_, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, mirrorDepth_);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        glDeleteFramebuffers(1, &mirrorFbo_);
        mirrorFbo_ = 0;
    } else {
        glViewport(0, 0, LodgeLogic::MirrorTexSize, LodgeLogic::MirrorTexSize);
        glClearColor(0.14f, 0.12f, 0.10f, 1.f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(prevFbo));
}

Lodge::~Lodge() {
    for (auto& g : glassesArts_) g.reset();
    for (auto& h : hatArts_) h.reset();
    renderer_.release(cabinMesh_);
    renderer_.release(emberMesh_);
    renderer_.release(flameMesh_);
    renderer_.release(rackHighlightMesh_);
    renderer_.release(lureHighlightMesh_);
    renderer_.release(deerLureMesh_);
    renderer_.release(boarLureMesh_);
    renderer_.release(ammoPileMesh_);
    renderer_.release(loadoutQuad_);
    renderer_.release(mapQuad_);
    renderer_.release(questQuad_);
    renderer_.release(wardrobeQuad_);
    renderer_.release(mirrorQuad_);
    renderer_.release(beamMesh_);
    renderer_.release(dotMesh_);
    renderer_.release(fadeQuad_);
    if (loadoutTex_)  { glDeleteTextures(1, &loadoutTex_);  loadoutTex_ = 0; }
    if (mapTex_)      { glDeleteTextures(1, &mapTex_);      mapTex_ = 0; }
    if (questTex_)    { glDeleteTextures(1, &questTex_);    questTex_ = 0; }
    if (wardrobeTex_) { glDeleteTextures(1, &wardrobeTex_); wardrobeTex_ = 0; }
    if (mirrorFbo_)   { glDeleteFramebuffers(1, &mirrorFbo_); mirrorFbo_ = 0; }
    if (mirrorDepth_) { glDeleteRenderbuffers(1, &mirrorDepth_); mirrorDepth_ = 0; }
    if (mirrorTex_)   { glDeleteTextures(1, &mirrorTex_);   mirrorTex_ = 0; }
}

void Lodge::syncTextures() const {
    if (loadoutTex_ && logic_.rasterizeLoadoutIfDirty(loadoutRgba_)) {
        uploadRgba(loadoutTex_, LodgeLogic::LoadoutTexW, LodgeLogic::LoadoutTexH, loadoutRgba_);
    }
    if (mapTex_ && logic_.rasterizeMapIfDirty(mapRgba_)) {
        uploadRgba(mapTex_, LodgeLogic::MapTexSize, LodgeLogic::MapTexSize, mapRgba_);
    }
    if (questTex_ && logic_.rasterizeQuestIfDirty(questRgba_)) {
        uploadRgba(questTex_, LodgeLogic::QuestTexW, LodgeLogic::QuestTexH, questRgba_);
    }
    if (wardrobeTex_ && logic_.rasterizeWardrobeIfDirty(wardrobeRgba_)) {
        uploadRgba(wardrobeTex_, LodgeLogic::WardrobeTexW, LodgeLogic::WardrobeTexH, wardrobeRgba_);
    }
}

ActorArt* Lodge::ensureGlassesArt(int idx) const {
    if (idx <= 0 || idx >= kGlassesCount) return nullptr;
    auto& slot = glassesArts_[static_cast<std::size_t>(idx)];
    if (!slot) {
        const char* fn = kGlassesCatalog[static_cast<std::size_t>(idx)].md3File;
        if (fn && fn[0]) {
            auto p = std::filesystem::path(assetPath("cosmetics")) / fn;
            if (std::filesystem::exists(p)) {
                slot = std::make_unique<ActorArt>(renderer_, p);
            }
        }
    }
    return slot.get();
}

ActorArt* Lodge::ensureHatArt(int idx) const {
    if (idx <= 0 || idx >= kHatsCount) return nullptr;
    auto& slot = hatArts_[static_cast<std::size_t>(idx)];
    if (!slot) {
        const char* fn = kHatsCatalog[static_cast<std::size_t>(idx)].md3File;
        if (fn && fn[0]) {
            auto p = std::filesystem::path(assetPath("cosmetics")) / fn;
            if (std::filesystem::exists(p)) {
                slot = std::make_unique<ActorArt>(renderer_, p);
            }
        }
    }
    return slot.get();
}

void Lodge::syncAmmoPiles() const {
    const auto& lo = logic_.loadout();
    int weap = int(lo.weapon);
    if (weap == cachedAmmoWeapon_ &&
        lo.counts[0] == cachedAmmoCounts_[0] &&
        lo.counts[1] == cachedAmmoCounts_[1] &&
        lo.counts[2] == cachedAmmoCounts_[2]) {
        return;
    }
    cachedAmmoWeapon_ = weap;
    cachedAmmoCounts_ = {lo.counts[0], lo.counts[1], lo.counts[2]};
    renderer_.release(ammoPileMesh_);
    ammoPileMesh_ = renderer_.upload(buildAmmoPilesMesh(lo));
}

LodgeAction Lodge::update(const XrPlayer& player, const XrControls& controls, float dt) {
    return logic_.update(player, controls, dt);
}

void Lodge::drawInteriorScene(iron::MeshFrame frame,
                              const std::vector<std::unique_ptr<ActorArt>>& gearArts,
                              bool includeSouthWallStations) const {
    // Subtle hearth-flicker warmth modulating cabin Gouraud lighting
    float t = logic_.animTime();
    float flicker = 0.96f + 0.035f * std::sin(t * 6.3f) + 0.020f * std::sin(t * 14.1f);
    auto cf = frame;
    cf.fogDensity = 0.f;
    cf.tint = {1.04f * flicker, 0.96f * (0.98f + 0.02f * flicker), 0.88f};
    cf.gain = 1.05f;
    cf.pose = avp::identity;
    renderer_.draw(cabinMesh_, cf);

    // Dynamic 3D ammunition piles in the 3 carved walnut trays below the gun rack
    if (ammoPileMesh_.count > 0) {
        auto af = cf;
        af.gain = 1.12f;
        renderer_.draw(ammoPileMesh_, af);
    }

    // Glowing fireplace ember bed + animated flickering 3D flame tongues
    float emberPulse = 0.90f + 0.14f * std::sin(t * 4.7f) + 0.08f * std::sin(t * 11.3f);
    {
        auto ef = frame;
        ef.fogDensity = 0.f;
        ef.pose = avp::identity;
        ef.tint = {1.18f * emberPulse, 0.78f * emberPulse, 0.36f * emberPulse};
        ef.gain = 1.25f;
        renderer_.draw(emberMesh_, ef);

        float flameScaleY = 0.86f + 0.20f * std::sin(t * 9.1f) + 0.10f * std::cos(t * 17.3f);
        float flameSwayZ = 0.022f * std::sin(t * 7.4f);
        auto ff = ef;
        ff.pose = avp::multiply(avp::translation(-2.93f, 0.30f, 0.20f + flameSwayZ),
                                avp::scaling(1.f, flameScaleY, 1.f));
        ff.tint = {1.30f, 0.92f, 0.45f};
        ff.gain = 1.32f;
        renderer_.draw(flameMesh_, ff);
    }

    // Wall gun rack: mount the 3 actual MD3 firearms horizontally on the north cabin wall
    static constexpr float kRackY[3] = {1.98f, 1.68f, 1.38f};
    int selWeapon = std::clamp(int(logic_.loadout().weapon), 0, 2);
    {
        auto hf = cf;
        hf.pose = avp::translation(-1.95f, kRackY[selWeapon] + 0.035f, kNorthWall + 0.155f);
        hf.tint = {1.15f, 0.98f, 0.68f};
        hf.gain = 1.18f;
        renderer_.draw(rackHighlightMesh_, hf);
    }
    for (int i = 0; i < 3 && i < int(gearArts.size()); ++i) {
        if (!gearArts[static_cast<std::size_t>(i)]) continue;
        auto mount = avp::multiply(avp::translation(-1.95f, kRackY[i], kNorthWall + 0.21f),
                                   avp::multiply(rotY(-iron::pi * 0.5f), avp::translation(0.f, 0.f, 0.19f)));
        auto gf = cf;
        gf.pose = mount;
        gf.gain = (i == selWeapon) ? 1.20f : 0.94f;
        gearArts[static_cast<std::size_t>(i)]->draw(gf, 0.f, 0.f);
    }

    // Carved walnut wall shelf beneath the Loadout Board: 3D Deer & Boar Lure display props + active brass bar
    {
        int selLure = std::clamp(logic_.selectedLure(), 0, 1);
        static constexpr float kLureX[2] = {-0.40f, -0.10f};
        static constexpr float kLureCenterY[2] = {0.828f, 0.837f};
        static constexpr float kLureYaw[2] = {1.14f, -1.14f}; // +/-65 deg side-on presentation
        constexpr float kLureZ = kNorthWall + 0.235f;
        constexpr float kLureScale = 1.15f;

        auto lhf = cf;
        lhf.pose = avp::translation(kLureX[selLure], 0.806f, kNorthWall + 0.322f);
        lhf.tint = {1.15f, 0.98f, 0.68f};
        lhf.gain = 1.18f;
        renderer_.draw(lureHighlightMesh_, lhf);

        const iron::MeshRenderer::GpuMesh* lureMeshes[2] = {&deerLureMesh_, &boarLureMesh_};
        for (int i = 0; i < 2; ++i) {
            if (lureMeshes[i]->count == 0) continue;
            auto lf = cf;
            lf.pose = avp::multiply(avp::translation(kLureX[i], kLureCenterY[i], kLureZ),
                                    avp::multiply(rotY(kLureYaw[i]),
                                                  avp::scaling(kLureScale, kLureScale, kLureScale)));
            lf.gain = (i == selLure) ? 1.22f : 0.90f;
            renderer_.draw(*lureMeshes[i], lf);
        }
    }

    // Draw all Lodge UI boards with exactAtlas (textured=1 -> frame.atlas) for crisp, high-contrast 1:1 colors
    auto drawPanel = [&](const iron::MeshRenderer::GpuMesh& mesh, GLuint tex, const avp::Matrix& pose) {
        auto pf = frame;
        pf.pose = pose;
        pf.tint = {1.f, 1.f, 1.f};
        pf.gain = 1.f;
        pf.fogDensity = 0.f;
        pf.atlas = tex;
        renderer_.draw(mesh, pf);
    };
    drawPanel(loadoutQuad_, loadoutTex_, logic_.loadoutBoardPose());
    drawPanel(mapQuad_,     mapTex_,     logic_.mapTablePose());
    drawPanel(questQuad_,   questTex_,   logic_.questBoardPose());
    if (includeSouthWallStations) {
        drawPanel(wardrobeQuad_, wardrobeTex_, logic_.wardrobeBoardPose());
        // Live mirror glass quad samples mirrorTex_ via atlas (textured=1 -> exact 1:1 reflection)
        auto mf = frame;
        mf.pose = logic_.mirrorPose();
        mf.tint = {0.97f, 0.99f, 1.00f};
        mf.gain = 1.f;
        mf.fogDensity = 0.f;
        mf.atlas = mirrorTex_;
        renderer_.draw(mirrorQuad_, mf);
    }
}

void Lodge::renderMirror(const XrPlayer& player, const WardrobeProfile& profile,
                         const std::vector<std::unique_ptr<ActorArt>>& gearArts,
                         const std::function<void(const iron::MeshFrame&)>& drawPlayerHands) {
    if (!mirrorFbo_ || !mirrorTex_) return;
    syncTextures();
    syncAmmoPiles();

    // Save current OpenGL framebuffer & viewport cleanly so stereo VR rendering resumes untouched
    GLint prevFbo = 0;
    GLint prevVp[4] = {0, 0, 0, 0};
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prevFbo);
    glGetIntegerv(GL_VIEWPORT, prevVp);

    glBindFramebuffer(GL_FRAMEBUFFER, mirrorFbo_);
    glViewport(0, 0, LodgeLogic::MirrorTexSize, LodgeLogic::MirrorTexSize);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glClearColor(0.12f, 0.10f, 0.08f, 1.f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // Exact reflected virtual eye behind the South-wall mirror plane (z = kMirrorZ)
    Vec3 eye = player.eye;
    eye.z = std::min(eye.z, kMirrorZ - 0.18f);
    float d = std::max(0.18f, kMirrorZ - eye.z);
    Vec3 reflEye{eye.x, eye.y, kMirrorZ + d};

    // Off-axis perspective frustum passing through the 4 exact corners of the mirror glass;
    // setting near = d automatically clips the South wall behind the mirror plane!
    constexpr float hw = LodgeLogic::MirrorW * 0.5f;
    constexpr float hh = LodgeLogic::MirrorH * 0.5f;
    float l = (kMirrorX - hw) - reflEye.x;
    float r = (kMirrorX + hw) - reflEye.x;
    float b = (kMirrorY - hh) - reflEye.y;
    float t = (kMirrorY + hh) - reflEye.y;
    avp::Matrix proj = offAxisFrustum(l, r, b, t, d, 32.f);
    avp::Matrix view = avp::translation(-reflEye.x, -reflEye.y, -reflEye.z);

    iron::MeshFrame mf{};
    mf.viewProjection = avp::multiply(proj, view);
    mf.tint = {1.04f, 0.98f, 0.92f};
    mf.gain = 1.05f;
    mf.fogDensity = 0.f;

    // 1. Render reflected cabin interior, gun rack, fireplace & North-wall boards
    drawInteriorScene(mf, gearArts, false);

    // 2. Render ONLY live equipped MD3 Glasses & MD3 Hat tracked 1:1 to player.head
    //    (zero head or leg geometry — only hat, glasses, full hunting jacket, and live VR arms!)
    avp::Matrix headEyePose = resolveHeadEyePose(player);
    avp::Matrix headCenterPose = avp::multiply(headEyePose, avp::translation(0.f, -0.015f, 0.082f));
    Vec3 headFwd = normalizeSafe(matFwd(headEyePose), {0, 0, 1});
    float headYaw = std::atan2(-headFwd.x, -headFwd.z);

    if (profile.glassesIndex > 0 && isGlassesUnlocked(profile, profile.glassesIndex)) {
        if (auto* gArt = ensureGlassesArt(profile.glassesIndex)) {
            auto gf = mf;
            gf.pose = headCenterPose;
            gf.tint = {1.08f, 1.02f, 0.96f};
            gf.gain = 1.15f;
            gArt->draw(gf, 0.f, headYaw);
        }
    }
    if (profile.hatIndex > 0 && isHatUnlocked(profile, profile.hatIndex)) {
        if (auto* hArt = ensureHatArt(profile.hatIndex)) {
            auto hatf = mf;
            hatf.pose = headCenterPose;
            hatf.tint = {1.08f, 1.02f, 0.96f};
            hatf.gain = 1.15f;
            hArt->draw(hatf, 0.f, headYaw);
        }
    }

    // 3. Render player's live VR arms/sleeves, full hunting jacket & wristwatch in the mirror!
    if (drawPlayerHands) {
        drawPlayerHands(mf);
    }

    glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(prevFbo));
    glViewport(prevVp[0], prevVp[1], prevVp[2], prevVp[3]);
}

void Lodge::draw(iron::MeshFrame frame, const XrPlayer& player,
                 const std::vector<std::unique_ptr<ActorArt>>& gearArts,
                 bool showPointer) const {
    syncTextures();
    syncAmmoPiles();

    drawInteriorScene(frame, gearArts, true);

    // Thin dominant-hand laser pointer beam + hit dot (Left when leftHanded, Right otherwise; hidden while VrMenu is open)
    const int dom = logic_.profile().leftHanded ? 0 : 1;
    const bool domValid = player.hands[static_cast<std::size_t>(dom)].valid ||
                          (dom == 0 ? player.leftValid : player.rightValid);
    if (showPointer && domValid) {
        auto bf = frame;
        bf.tint = {1.f, 1.f, 1.f};
        bf.gain = 1.f;
        bf.fogDensity = 0.f;
        bf.pose = makeBeamPose(logic_.pointerOrigin(), logic_.pointerEnd(), 0.0020f);
        renderer_.draw(beamMesh_, bf);
        if (logic_.pointerHit()) {
            Vec3 end = logic_.pointerEnd();
            bf.pose = avp::translation(end.x, end.y, end.z);
            renderer_.draw(dotMesh_, bf);
        }
    }
}

void Lodge::drawFadeOverlay(iron::MeshFrame frame, const avp::Matrix& eyeWorld,
                            const avp::Matrix& proj, float alpha) const {
    (void)proj;
    float a = std::clamp(alpha, 0.f, 1.f);
    if (a <= 0.001f) return;

    auto ff = frame;
    ff.pose = avp::multiply(eyeWorld, avp::translation(0.f, 0.f, -0.5f));
    ff.tint = {0.f, 0.f, 0.f};
    ff.gain = 0.f;
    ff.fogDensity = 0.f;

    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glEnable(GL_BLEND);
    glBlendColor(0.f, 0.f, 0.f, a);
    glBlendFunc(GL_CONSTANT_ALPHA, GL_ONE_MINUS_CONSTANT_ALPHA);
    renderer_.draw(fadeQuad_, ff);
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
}

// --- Headless Unit Tests ---

bool testLodge() {
    auto check = [](bool ok, const char* msg) {
        if (!ok) throw std::runtime_error(std::string("Lodge test failed: ") + msg);
    };

    LodgeLogic logic;
    check(logic.loadout().weapon == WeaponKind::LeverRifle, "default weapon should be LeverRifle");
    check(loadoutTotalRounds(logic.loadout()) == maxLoadoutRounds(WeaponKind::LeverRifle),
          "default loadout should start full");
    check(logic.blindPins().size() >= 3, "lodge map should discover all 3 hunting blinds");

    // Verify wall-mounted boards sit flush along the North log wall (clear of floor & gun rack)
    check(std::abs(logic.loadoutBoardPose()[14] - (kNorthWall + 0.14f)) < 1e-3f &&
          std::abs(logic.questBoardPose()[14] - (kNorthWall + 0.14f)) < 1e-3f,
          "Loadout and Quest boards must be mounted flush on the north cabin wall");

    // Verify dynamic 3D ammo piles mesh scales cleanly with weapon swaps & +/- adjustments
    auto meshFull = buildAmmoPilesMesh(logic.loadout());
    check(!meshFull.empty(), "full loadout must generate 3D cartridge piles");
    logic.selectWeapon(WeaponKind::PumpShotgun);
    check(logic.loadout().weapon == WeaponKind::PumpShotgun, "selectWeapon should switch to PumpShotgun");
    check(loadoutTotalRounds(logic.loadout()) == 29, "PumpShotgun default should total 29");
    auto meshShotgunFull = buildAmmoPilesMesh(logic.loadout());
    logic.adjustAmmoSlot(0, +50);
    check(loadoutTotalRounds(logic.loadout()) == 29, "ammo must never exceed maxLoadoutRounds");
    logic.adjustAmmoSlot(0, -100);
    logic.adjustAmmoSlot(1, -100);
    logic.adjustAmmoSlot(2, -100);
    check(loadoutTotalRounds(logic.loadout()) == 1, "ammo budget must preserve at least 1 round");
    auto meshShotgunOne = buildAmmoPilesMesh(logic.loadout());
    check(meshShotgunOne.size() > 0 && meshShotgunOne.size() < meshShotgunFull.size() / 4,
          "dynamic 3D ammo pile mesh must visibly shrink when rounds are removed");
    logic.setEvenAmmo();
    check(loadoutTotalRounds(logic.loadout()) == 29, "even split should fill maxLoadoutRounds");

    // Helper to aim right-hand laser directly at UV (u, v) on any station panel
    auto aimAt = [&](const avp::Matrix& pose, float w, float h, float u, float v, bool click) {
        Vec3 center = matPos(pose);
        Vec3 right{pose[0], pose[1], pose[2]};
        Vec3 up{pose[4], pose[5], pose[6]};
        Vec3 normal{pose[8], pose[9], pose[10]};
        Vec3 target = center + right * ((u - 0.5f) * w) + up * ((0.5f - v) * h);
        Vec3 orig = target + normal * 1.4f;
        Vec3 dir = normalizeSafe(target - orig, {0, 0, -1});
        Vec3 r = normalizeSafe(iron::cross(dir, {0, 1, 0}), {1, 0, 0});
        Vec3 uAxis = normalizeSafe(iron::cross(r, dir), {0, 1, 0});
        avp::Matrix aimMat{
            r.x, r.y, r.z, 0.f,
            uAxis.x, uAxis.y, uAxis.z, 0.f,
            -dir.x, -dir.y, -dir.z, 0.f,
            orig.x, orig.y, orig.z, 1.f
        };
        XrPlayer p{};
        p.eye = {0.f, 1.65f, 0.90f};
        p.hands[1].valid = true;
        p.hands[1].aim = aimMat;
        p.hands[1].grip = aimMat;
        XrControls c{};
        c.hand[1].triggerPressed = click;
        return logic.update(p, c, 0.016f);
    };

    // Click Bolt .303 tab on wall-mounted Loadout board via laser
    aimAt(logic.loadoutBoardPose(), LodgeLogic::LoadoutW, LodgeLogic::LoadoutH, 0.50f, 0.165f, true);
    check(logic.loadout().weapon == WeaponKind::BoltRifle, "laser click on Bolt tab should select BoltRifle");
    check(loadoutTotalRounds(logic.loadout()) == 25, "BoltRifle default should total 25");

    // Verify programmatic and laser-clicked Deer / Boar Lure selection on Loadout board
    check(logic.selectedLure() == 0, "default lodge lure should be 0 (Deer Lure)");
    aimAt(logic.loadoutBoardPose(), LodgeLogic::LoadoutW, LodgeLogic::LoadoutH, 0.73f, 0.905f, true);
    check(logic.selectedLure() == 1, "laser click on BOAR LURE button should select lureType 1");
    logic.selectLure(99);
    check(logic.selectedLure() == 1, "selectLure must clamp upper bound to 1");
    aimAt(logic.loadoutBoardPose(), LodgeLogic::LoadoutW, LodgeLogic::LoadoutH, 0.27f, 0.905f, true);
    check(logic.selectedLure() == 0, "laser click on DEER LURE button should select lureType 0");
    logic.selectLure(1);
    check(logic.selectedLure() == 1, "programmatic selectLure(1) should select Boar Lure");

    // Click blind #2 pin directly on reserve map table via laser
    const auto& pin2 = logic.blindPins()[2];
    aimAt(logic.mapTablePose(), LodgeLogic::MapSizeM, LodgeLogic::MapSizeM, pin2.u, pin2.v, true);
    check(logic.selectedBlind() == 2, "laser click on blind #2 map pin should select blind 2");

    // Click Free Roam then Deploy on wall-mounted Quest board via laser
    HuntSummary sum{};
    sum.valid = true;
    sum.reason = "QUEST COMPLETE";
    sum.questCompleted = true;
    sum.huntScore = 245;
    sum.harvests = 2;
    sum.grade = "MASTER";
    logic.setLastSummary(sum);

    aimAt(logic.questBoardPose(), LodgeLogic::QuestW, LodgeLogic::QuestH, 0.50f, 0.68f, true);
    check(logic.selectedQuestIndex() == 3, "laser click on Free Roam card should select index 3");
    auto actDeploy = aimAt(logic.questBoardPose(), LodgeLogic::QuestW, LodgeLogic::QuestH, 0.50f, 0.855f, true);
    check(actDeploy == LodgeAction::Deploy, "laser click on DEPLOY button should return Deploy");
    auto req = logic.deployRequest();
    check(req.loadout.weapon == WeaponKind::BoltRifle && req.blindIndex == 2 && req.quest.freeRoam && req.lureType == 1,
          "deployRequest must carry chosen weapon, blind, quest, and lureType");

    auto actQuit = aimAt(logic.questBoardPose(), LodgeLogic::QuestW, LodgeLogic::QuestH, 0.50f, 0.945f, true);
    check(actQuit == LodgeAction::Quit, "laser click on QUIT button should return Quit");

    std::vector<uint8_t> bufL, bufM, bufQ, bufW;
    check(logic.rasterizeLoadoutIfDirty(bufL) && bufL.size() == LodgeLogic::LoadoutTexW * LodgeLogic::LoadoutTexH * 4,
          "loadout canvas rasterization failed");
    check(logic.rasterizeMapIfDirty(bufM) && bufM.size() == LodgeLogic::MapTexSize * LodgeLogic::MapTexSize * 4,
          "map canvas rasterization failed");
    check(logic.rasterizeQuestIfDirty(bufQ) && bufQ.size() == LodgeLogic::QuestTexW * LodgeLogic::QuestTexH * 4,
          "quest canvas rasterization failed");

    // Verify Master Bear Quest display ([MASTER] badge + trophy styling), adverse high-reward styling,
    // Free Roam clock/forecast propagation, & crimson Hunt Failed banner
    {
        QuestOffer customFree = generateFreeRoamOffer(9901u);
        customFree.startHour = 17.75f;
        customFree.weatherPreset = WeatherPreset::DenseFog;
        logic.setFreeRoamOffer(customFree);
        logic.selectQuest(3);
        auto freeReq = logic.deployRequest();
        check(freeReq.quest.freeRoam &&
              std::abs(freeReq.quest.startHour - 17.75f) < 1e-4f &&
              freeReq.quest.weatherPreset == WeatherPreset::DenseFog,
              "setFreeRoamOffer must propagate startHour and weatherPreset into deployRequest");

        std::vector<QuestOffer> masterOffers{
            {"FOX STALK",   {4, -1}, {1, 0}, 1, 130, false, 6.25f,  WeatherPreset::MorningMist, false},
            {"STORM STAG",  {0, -1}, {1, 0}, 1, 380, false, 13.50f, WeatherPreset::HeavyRain,   true},
            {"APEX BEAR",   {5, -1}, {1, 0}, 1, 450, false, 7.00f,  WeatherPreset::RainShowers, false}
        };
        logic.setQuestOffers(masterOffers);
        logic.selectQuest(2);
        auto bearReq = logic.deployRequest();
        check(!bearReq.quest.freeRoam && bearReq.quest.targetSpecies[0] == 5 &&
              std::abs(bearReq.quest.startHour - 7.0f) < 1e-4f &&
              bearReq.quest.weatherPreset == WeatherPreset::RainShowers,
              "selecting Master Bear quest must carry species 5 and forecast conditions in deployRequest");
        std::vector<uint8_t> bufBear;
        check(logic.rasterizeQuestIfDirty(bufBear) && bufBear != bufQ,
              "Master Bear and adverse high-reward quest board must rasterize distinctly");
        // Verify adverse non-Bear card (slot 1, unselected) renders cool storm-slate fill (B > R)
        std::size_t advOff = static_cast<std::size_t>((226 * LodgeLogic::QuestTexW + 32) * 4);
        check(bufBear[advOff + 2] > bufBear[advOff] + 10,
              "Adverse high-reward non-Bear quest card must render in storm-slate styling");

        HuntSummary failSum{};
        failSum.valid = true;
        failSum.reason = "HUNT FAILED - BEAR ATTACK";
        failSum.questCompleted = false;
        failSum.huntScore = 0;
        failSum.harvests = 0;
        failSum.grade = "UNRATED";
        logic.setLastSummary(failSum);
        std::vector<uint8_t> bufFail;
        check(logic.rasterizeQuestIfDirty(bufFail) && bufFail != bufBear,
              "Failed hunt banner must re-rasterize quest board");
        // Sample banner interior pixel (x=28, y=78) to confirm crimson failure styling
        std::size_t pxOff = static_cast<std::size_t>((78 * LodgeLogic::QuestTexW + 28) * 4);
        check(bufFail[pxOff] > bufFail[pxOff + 1] + 40 && bufFail[pxOff] > bufFail[pxOff + 2] + 40,
              "Failed hunt summary banner must render in crimson");

        // Verify Hunter Rank progression updates Quest Board header & gold progress bar
        WardrobeProfile rankProf = logic.profile();
        rankProf.careerScore = 1120; // STALKER
        logic.setProfile(rankProf);
        std::vector<uint8_t> bufStalker;
        check(logic.rasterizeQuestIfDirty(bufStalker) && bufStalker != bufFail,
              "setProfile with new careerScore must dirty and re-rasterize quest board rank header");

        rankProf.careerScore = kMasterRankPoints; // MASTER
        logic.setProfile(rankProf);
        std::vector<uint8_t> bufMaster;
        check(logic.rasterizeQuestIfDirty(bufMaster) && bufMaster != bufStalker,
              "Reaching Master rank must update quest board header and progress bar");
        // Progress bar right end (x=W-42, y=57) must be filled gold at Master
        std::size_t barOff = static_cast<std::size_t>((57 * LodgeLogic::QuestTexW + (LodgeLogic::QuestTexW - 42)) * 4);
        check(bufMaster[barOff] > 200 && bufMaster[barOff + 1] > 160 && bufMaster[barOff + 2] < 120,
              "Master rank progress bar must render full gold");
    }

    // Verify South-wall Wardrobe Board: 16 sleeve colors + starter vs locked glasses & hat gating
    check(std::abs(logic.wardrobeBoardPose()[14] - kWardrobeZ) < 1e-3f &&
          std::abs(logic.mirrorPose()[14] - kMirrorZ) < 1e-3f,
          "Wardrobe board and live mirror must sit flush on the south cabin wall");
    // Click Blaze Orange swatch (#14: col 2, row 3) on Wardrobe Board via laser
    aimAt(logic.wardrobeBoardPose(), LodgeLogic::WardrobeW, LodgeLogic::WardrobeH,
          0.05f + 2.f * 0.230f + 0.10f, 0.175f + 3.f * 0.072f + 0.025f, true);
    check(logic.profile().sleeveColor == 14 && logic.consumeWardrobeChanged(),
          "laser click on swatch #14 must equip Blaze Orange and flag wardrobeChanged");
    // Click Glasses NEXT 3 times: 0->1 (Round Wire, unlocked), 1->2 (Wayfarer, unlocked), 2->3 (Hunting Amber, LOCKED)
    aimAt(logic.wardrobeBoardPose(), LodgeLogic::WardrobeW, LodgeLogic::WardrobeH, 0.88f, 0.60f, true);
    check(logic.profile().glassesIndex == 1 && logic.consumeWardrobeChanged(), "starter Round Wire must equip");
    aimAt(logic.wardrobeBoardPose(), LodgeLogic::WardrobeW, LodgeLogic::WardrobeH, 0.88f, 0.60f, true);
    check(logic.profile().glassesIndex == 2 && logic.consumeWardrobeChanged(), "starter Wayfarer must equip");
    aimAt(logic.wardrobeBoardPose(), LodgeLogic::WardrobeW, LodgeLogic::WardrobeH, 0.88f, 0.60f, true);
    check(logic.browsedGlasses() == 3 && logic.profile().glassesIndex == 2 && !logic.consumeWardrobeChanged(),
          "locked Hunting Amber must display as browsed without equipping");
    // Click Hat NEXT 5 times: 1..4 starter hats equip, #5 Robin Hood stays locked until FirstHarvest unlocked
    for (int step = 1; step <= 4; ++step) {
        aimAt(logic.wardrobeBoardPose(), LodgeLogic::WardrobeW, LodgeLogic::WardrobeH, 0.88f, 0.81f, true);
        check(logic.profile().hatIndex == step && logic.consumeWardrobeChanged(), "starter hat must equip");
    }
    aimAt(logic.wardrobeBoardPose(), LodgeLogic::WardrobeW, LodgeLogic::WardrobeH, 0.88f, 0.81f, true);
    check(logic.browsedHat() == 5 && logic.profile().hatIndex == 4 && !logic.consumeWardrobeChanged(),
          "locked Robin Hood hat must stay gated until FirstHarvest is unlocked");
    // Unlock FirstHarvest and verify Robin Hood now equips cleanly
    WardrobeProfile unlockedProf = logic.profile();
    unlockedProf.unlocked[static_cast<int>(AchievementId::FirstHarvest)] = true;
    logic.setProfile(unlockedProf);
    logic.selectHat(5);
    check(logic.profile().hatIndex == 5 && logic.consumeWardrobeChanged(),
          "unlocking FirstHarvest must allow equipping Robin Hood hat");
    check(logic.rasterizeWardrobeIfDirty(bufW) && bufW.size() == LodgeLogic::WardrobeTexW * LodgeLogic::WardrobeTexH * 4,
          "wardrobe canvas rasterization failed");

    // Verify left-handed Lodge laser pointer tracks hand[0] & trigger[0]
    {
        WardrobeProfile lhProf = logic.profile();
        lhProf.leftHanded = true;
        logic.setProfile(lhProf);
        avp::Matrix pose = logic.loadoutBoardPose();
        Vec3 center = matPos(pose);
        Vec3 right{pose[0], pose[1], pose[2]};
        Vec3 up{pose[4], pose[5], pose[6]};
        Vec3 normal{pose[8], pose[9], pose[10]};
        // Aim hand[0] (Left hand) at Pump 12ga tab (u=0.82, v=0.18) while hand[1] points away
        Vec3 target = center + right * ((0.82f - 0.5f) * LodgeLogic::LoadoutW)
                             + up * ((0.5f - 0.18f) * LodgeLogic::LoadoutH);
        Vec3 orig = target + normal * 1.4f;
        Vec3 dir = normalizeSafe(target - orig, {0, 0, -1});
        Vec3 r = normalizeSafe(iron::cross(dir, {0, 1, 0}), {1, 0, 0});
        Vec3 uAxis = normalizeSafe(iron::cross(r, dir), {0, 1, 0});
        avp::Matrix aimMat{
            r.x, r.y, r.z, 0.f,
            uAxis.x, uAxis.y, uAxis.z, 0.f,
            -dir.x, -dir.y, -dir.z, 0.f,
            orig.x, orig.y, orig.z, 1.f
        };
        XrPlayer p{};
        p.eye = {0.f, 1.65f, 0.90f};
        p.hands[0].valid = true;
        p.hands[0].aim = aimMat;
        p.hands[0].grip = aimMat;
        p.hands[1].valid = true;
        p.hands[1].aim = avp::translation(0.f, 1.f, 2.f); // pointing away
        XrControls c{};
        c.hand[0].triggerPressed = true;
        logic.update(p, c, 0.016f);
        check(logic.loadout().weapon == WeaponKind::PumpShotgun,
              "left-handed Lodge laser pointer must track left hand and left trigger");
    }

    // Verify all 14 cosmetic MD3 models in assets/cosmetics/ load cleanly into vesper::md3::Model
    auto cosDir = std::filesystem::path(assetPath("cosmetics"));
    for (int i = 1; i < kGlassesCount; ++i) {
        vesper::md3::Model gm(cosDir / kGlassesCatalog[static_cast<std::size_t>(i)].md3File);
        check(!gm.surfaces().empty() && gm.frameCount() == 1, "glasses MD3 failed to load");
    }
    for (int i = 1; i < kHatsCount; ++i) {
        vesper::md3::Model hm(cosDir / kHatsCatalog[static_cast<std::size_t>(i)].md3File);
        check(!hm.surfaces().empty() && hm.frameCount() == 1, "hat MD3 failed to load");
    }

    return true;
}

} // namespace reserve
