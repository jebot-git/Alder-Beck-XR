#include "field_map.hpp"
#include "habitat/habitat.hpp"
#include "vr_menu.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace reserve {
namespace {
using iron::Vec3;

constexpr float kTwoPi = 6.28318530718f;

Vec3 matPos(const avp::Matrix& m) { return {m[12], m[13], m[14]}; }
Vec3 matCol(const avp::Matrix& m, int c) { return {m[c * 4], m[c * 4 + 1], m[c * 4 + 2]}; }
Vec3 matFwd(const avp::Matrix& m) { return matCol(m, 2) * -1.f; }
Vec3 rotateBy(const avp::Matrix& m, Vec3 v) {
    return {m[0] * v.x + m[4] * v.y + m[8] * v.z,
            m[1] * v.x + m[5] * v.y + m[9] * v.z,
            m[2] * v.x + m[6] * v.y + m[10] * v.z};
}
float wrapAngle(float a) { return std::remainder(a, kTwoPi); }
avp::Matrix rotZ(float a) {
    float c = std::cos(a), s = std::sin(a);
    return {c, s, 0, 0, -s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
}
avp::Matrix basis(Vec3 x, Vec3 y, Vec3 z, Vec3 o) {
    return {x.x, x.y, x.z, 0, y.x, y.y, y.z, 0, z.x, z.y, z.z, 0, o.x, o.y, o.z, 1};
}

// ---- RGBA8 canvas helpers -------------------------------------------------
struct Rgb { float r, g, b; };
void blendPx(std::vector<uint8_t>& px, int x, int y, Rgb c, float a, uint8_t emit) {
    const int n = FieldMapLogic::TexSize;
    if (x < 0 || y < 0 || x >= n || y >= n) return;
    std::size_t o = static_cast<std::size_t>((y * n + x) * 4);
    auto mix = [&](uint8_t dst, float src) {
        float v = dst / 255.f * (1.f - a) + src * a;
        return static_cast<uint8_t>(std::clamp(v, 0.f, 1.f) * 255.f + .5f);
    };
    px[o] = mix(px[o], c.r);
    px[o + 1] = mix(px[o + 1], c.g);
    px[o + 2] = mix(px[o + 2], c.b);
    px[o + 3] = std::max(px[o + 3], emit);
}
void dot(std::vector<uint8_t>& px, float cx, float cy, float rad, Rgb c, float a, uint8_t emit) {
    int x0 = int(std::floor(cx - rad - 1)), x1 = int(std::ceil(cx + rad + 1));
    int y0 = int(std::floor(cy - rad - 1)), y1 = int(std::ceil(cy + rad + 1));
    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) {
            float d = std::hypot(x + .5f - cx, y + .5f - cy);
            float cov = std::clamp(rad + .5f - d, 0.f, 1.f);
            if (cov > 0.f) blendPx(px, x, y, c, a * cov, emit);
        }
}
void line(std::vector<uint8_t>& px, float x0, float y0, float x1, float y1, float rad, Rgb c, float a,
          uint8_t emit) {
    float len = std::hypot(x1 - x0, y1 - y0);
    int steps = std::max(1, int(len * 2.f));
    for (int i = 0; i <= steps; ++i) {
        float t = float(i) / steps;
        dot(px, x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, rad, c, a, emit);
    }
}
float toPx(float worldCoord) {
    return (worldCoord + FieldMapLogic::ReserveHalfM) / (2.f * FieldMapLogic::ReserveHalfM) *
           FieldMapLogic::TexSize;
}
// Overlay strokes are clipped to the inner frame so nothing crosses the border.
bool insideInner(float x, float y, float rad) {
    const float lo = FieldMapLogic::InnerMin + rad + 1.f, hi = FieldMapLogic::InnerMax - rad - 1.f;
    return x >= lo && x <= hi && y >= lo && y <= hi;
}
void innerLine(std::vector<uint8_t>& px, float x0, float y0, float x1, float y1, float rad, Rgb c, float a,
               uint8_t emit) {
    float len = std::hypot(x1 - x0, y1 - y0);
    int steps = std::max(1, int(len * 2.f));
    for (int i = 0; i <= steps; ++i) {
        float t = float(i) / steps;
        float x = x0 + (x1 - x0) * t, y = y0 + (y1 - y0) * t;
        if (insideInner(x, y, rad)) dot(px, x, y, rad, c, a, emit);
    }
}
void innerDot(std::vector<uint8_t>& px, float cx, float cy, float rad, Rgb c, float a, uint8_t emit) {
    if (insideInner(cx, cy, rad)) dot(px, cx, cy, rad, c, a, emit);
}
struct LabelRect { int x0, y0, x1, y1; };
bool rectsOverlap(const LabelRect& a, const LabelRect& b) {
    return a.x0 < b.x1 && a.x1 > b.x0 && a.y0 < b.y1 && a.y1 > b.y0;
}
void outlinedText(std::vector<uint8_t>& px, int w, int h, int x, int y, int scale,
                  const std::string& text, uint8_t r, uint8_t g, uint8_t b, uint8_t a, bool centered) {
    // 1-pixel 8-neighbor bright parchment halo around each glyph pixel keeps lettering
    // razor-sharp over contours and in fog without hiding nearby map symbols behind a box.
    for (int oy = -1; oy <= 1; ++oy) {
        for (int ox = -1; ox <= 1; ++ox) {
            if (ox == 0 && oy == 0) continue;
            canvasText(px, w, h, x + ox, y + oy, scale, text, 246, 238, 214, 255, centered);
        }
    }
    canvasText(px, w, h, x, y, scale, text, r, g, b, a, centered);
}
void placeLandmarkLabel(std::vector<uint8_t>& px, std::vector<LabelRect>& occupied,
                        float cx, float cy, float iconR, const std::string& text,
                        uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    if (text.empty()) return;
    const int n = FieldMapLogic::TexSize;
    const int scale = 1;
    const int textW = int(text.size()) * 6 * scale - scale;
    const int textH = 7 * scale;
    const int minX = FieldMapLogic::InnerMin + 3 + textW / 2;
    const int maxX = FieldMapLogic::InnerMax - 3 - textW / 2;
    const int minY = FieldMapLogic::InnerMin + 3;
    const int maxY = FieldMapLogic::InnerMax - 3 - textH;
    if (minX > maxX || minY > maxY) return;

    const std::array<std::pair<float, float>, 8> candidates{{
        {cx, cy + iconR + 5.f},
        {cx, cy - iconR - textH - 5.f},
        {cx + iconR + 4.f + textW * .5f, cy - textH * .5f},
        {cx - iconR - 4.f - textW * .5f, cy - textH * .5f},
        {cx, cy + iconR + textH + 10.f},
        {cx, cy - iconR - 2.f * textH - 10.f},
        {cx + (cx < n * .5f ? 18.f : -18.f), cy + iconR + 6.f},
        {cx + (cx < n * .5f ? 18.f : -18.f), cy - iconR - textH - 6.f}
    }};
    for (auto [candX, candY] : candidates) {
        int ix = std::clamp(int(std::lround(candX)), minX, maxX);
        int iy = std::clamp(int(std::lround(candY)), minY, maxY);
        LabelRect box{ix - textW / 2 - 2, iy - 2, ix + textW / 2 + 2, iy + textH + 2};
        bool clash = false;
        for (const auto& occ : occupied) {
            if (rectsOverlap(box, occ)) { clash = true; break; }
        }
        if (!clash) {
            occupied.push_back(box);
            outlinedText(px, n, n, ix, iy, scale, text, r, g, b, a, true);
            return;
        }
    }
}
void drawLandmarkIcon(std::vector<uint8_t>& px, const vhunt::Landmark& lm, float cx, float cy) {
    switch (lm.kind) {
        case vhunt::LandmarkKind::RockFormation: {
            // Jagged triple-peak slate crag cluster.
            const Rgb fill{.46f, .45f, .44f}, edge{.20f, .20f, .23f};
            auto peak = [&](float px0, float py0, float w, float h) {
                for (float dy = 0.f; dy <= h; dy += .5f) {
                    float half = w * (dy / std::max(1.f, h));
                    innerLine(px, px0 - half, py0 - h + dy, px0 + half, py0 - h + dy, .5f, fill, .85f, 82);
                }
                innerLine(px, px0, py0 - h, px0 - w, py0, .8f, edge, .95f, 88);
                innerLine(px, px0, py0 - h, px0 + w, py0, .8f, edge, .95f, 88);
                innerLine(px, px0 - w, py0, px0 + w, py0, .8f, edge, .95f, 88);
            };
            peak(cx - 4.0f, cy + 3.5f, 3.6f, 5.5f);
            peak(cx + 4.0f, cy + 3.5f, 3.6f, 5.5f);
            peak(cx,        cy + 4.0f, 4.8f, 8.2f);
            break;
        }
        case vhunt::LandmarkKind::GreatTree: {
            // Bold scalloped ancient-tree crown ring + central trunk dot.
            const Rgb crown{.14f, .38f, .18f}, crownFill{.22f, .48f, .24f}, trunk{.34f, .20f, .10f};
            innerDot(px, cx, cy, 5.8f, crownFill, .45f, 76);
            const int seg = 24;
            float px0 = 0.f, py0 = 0.f;
            for (int i = 0; i <= seg; ++i) {
                float a = kTwoPi * float(i) / seg;
                float r = 6.2f + .9f * std::sin(a * 6.f);
                float x = cx + r * std::cos(a), y = cy + r * std::sin(a);
                if (i > 0) innerLine(px, px0, py0, x, y, .95f, crown, .94f, 88);
                px0 = x; py0 = y;
            }
            innerDot(px, cx, cy, 2.2f, trunk, .96f, 90);
            break;
        }
        case vhunt::LandmarkKind::HuntingBlind: {
            // Dark-timber square stand with warm wood interior and pitched roof crossbar.
            const Rgb roof{.54f, .37f, .20f}, timber{.24f, .14f, .07f};
            const float s = 4.6f;
            for (float dy = -s; dy <= s; dy += .75f)
                innerLine(px, cx - s, cy + dy, cx + s, cy + dy, .5f, roof, .88f, 84);
            innerLine(px, cx - s, cy - s, cx + s, cy - s, .9f, timber, .96f, 92);
            innerLine(px, cx + s, cy - s, cx + s, cy + s, .9f, timber, .96f, 92);
            innerLine(px, cx + s, cy + s, cx - s, cy + s, .9f, timber, .96f, 92);
            innerLine(px, cx - s, cy + s, cx - s, cy - s, .9f, timber, .96f, 92);
            innerLine(px, cx - s, cy - s, cx + s, cy + s, .7f, timber, .90f, 90);
            innerLine(px, cx - s, cy + s, cx + s, cy - s, .7f, timber, .90f, 90);
            break;
        }
        case vhunt::LandmarkKind::SpringWaterfall: {
            // Vibrant blue spring eye with stepped white/azure cascade bars.
            const Rgb water{.12f, .50f, .86f}, rim{.08f, .30f, .58f}, foam{.92f, .97f, 1.0f};
            innerDot(px, cx, cy - 3.0f, 3.6f, water, .94f, 94);
            innerDot(px, cx, cy - 3.0f, 1.4f, foam, .88f, 96);
            innerLine(px, cx - 5.2f, cy + 1.2f, cx + 5.2f, cy + 1.2f, 1.1f, water, .92f, 94);
            innerLine(px, cx - 4.4f, cy + 1.2f, cx + 4.4f, cy + 1.2f, .55f, foam, .92f, 96);
            innerLine(px, cx - 4.2f, cy + 4.0f, cx + 4.2f, cy + 4.0f, 1.0f, rim, .90f, 92);
            innerLine(px, cx - 3.4f, cy + 4.0f, cx + 3.4f, cy + 4.0f, .55f, foam, .90f, 96);
            innerLine(px, cx - 2.8f, cy + 6.4f, cx + 2.8f, cy + 6.4f, .85f, water, .88f, 92);
            break;
        }
        case vhunt::LandmarkKind::Meadow: {
            // Subtle open-clearing cross-grass glyph (light sage ink).
            const Rgb sage{.42f, .52f, .34f};
            innerLine(px, cx - 3.5f, cy + 1.5f, cx + 3.5f, cy + 1.5f, .55f, sage, .55f, 70);
            innerLine(px, cx - 2.0f, cy + 1.5f, cx - 3.2f, cy - 2.0f, .5f, sage, .55f, 70);
            innerLine(px, cx,        cy + 1.5f, cx,        cy - 2.8f, .5f, sage, .55f, 70);
            innerLine(px, cx + 2.0f, cy + 1.5f, cx + 3.2f, cy - 2.0f, .5f, sage, .55f, 70);
            break;
        }
    }
}
// Places a label of `text` near (cx, cy) fully inside the inner frame.
// prefersAbove chooses the side; falls back to the inward side toward map centre.
void innerLabel(std::vector<uint8_t>& px, float cx, float yAbove, float yBelow, const std::string& text,
                int scale, uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    const int n = FieldMapLogic::TexSize;
    const int textW = int(text.size()) * 6 * scale - scale, textH = 7 * scale;
    const int lo = FieldMapLogic::InnerMin + 2, hi = FieldMapLogic::InnerMax - 2;
    const int titleBand = 30; // keep clear of the map title along the top edge
    float y = yAbove;
    if (y < float(lo + titleBand) || y + textH > float(hi)) y = yBelow;
    if (y < float(lo + titleBand) || y + textH > float(hi))
        y = (yAbove + yBelow) * .5f < n * .5f ? yBelow : yAbove;
    int iy = std::clamp(int(y), lo + titleBand, hi - textH - 1);
    int ix = std::clamp(int(cx), lo + textW / 2 + 2, hi - textW / 2 - 2);
    outlinedText(px, n, n, ix, iy, scale, text, r, g, b, a, true);
}

std::vector<uint8_t> buildTerrain() {
    const int n = FieldMapLogic::TexSize;
    const float span = 2.f * FieldMapLogic::ReserveHalfM / n;
    std::vector<float> height(static_cast<std::size_t>(n * n)), depth(height.size()), meadow(height.size());
    float lo = 1e9f, hi = -1e9f;
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) {
            float wx = -FieldMapLogic::ReserveHalfM + (x + .5f) * span;
            float wz = -FieldMapLogic::ReserveHalfM + (y + .5f) * span;
            std::size_t i = static_cast<std::size_t>(y * n + x);
            height[i] = vhunt::groundHeight(wx, wz);
            depth[i] = vhunt::waterDepth(wx, wz);
            meadow[i] = std::clamp(vhunt::meadowFactor(wx, wz), 0.f, 1.f);
            lo = std::min(lo, height[i]);
            hi = std::max(hi, height[i]);
        }
    auto H = [&](int x, int y) {
        x = std::clamp(x, 0, n - 1);
        y = std::clamp(y, 0, n - 1);
        return height[static_cast<std::size_t>(y * n + x)];
    };
    auto D = [&](int x, int y) {
        x = std::clamp(x, 0, n - 1);
        y = std::clamp(y, 0, n - 1);
        return depth[static_cast<std::size_t>(y * n + x)];
    };
    const float contour = 7.f;
    const Vec3 light = iron::unit(Vec3{-1.f, 1.7f, -1.f}); // from the north-west, as on paper maps
    std::vector<uint8_t> px(static_cast<std::size_t>(n * n * 4));
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) {
            float h = H(x, y);
            float dhdx = (H(x + 1, y) - H(x - 1, y)) / (2.f * span);
            float dhdz = (H(x, y + 1) - H(x, y - 1)) / (2.f * span);
            Vec3 normal = iron::unit(Vec3{-dhdx * 2.2f, 1.f, -dhdz * 2.2f});
            float shade = std::clamp(.62f + .48f * iron::dot(normal, light), .70f, 1.10f);
            float t = hi > lo ? (h - lo) / (hi - lo) : 0.f;
            float m = meadow[static_cast<std::size_t>(y * n + x)];
            // Forestry topo shading: muted pine-woodland green vs warm lighter meadow-buff clearings.
            Rgb forest{(.74f - .09f * t), (.80f - .12f * t), (.63f - .13f * t)};
            Rgb clearing{(.93f - .08f * t), (.90f - .10f * t), (.74f - .12f * t)};
            Rgb c{std::lerp(forest.r, clearing.r, m) * shade,
                  std::lerp(forest.g, clearing.g, m) * shade,
                  std::lerp(forest.b, clearing.b, m) * shade};
            float d = D(x, y);
            bool water = d > .02f;
            if (water) {
                float k = std::clamp(d / 1.6f, 0.f, 1.f);
                c = {.58f - .14f * k, .70f - .10f * k, .78f - .04f * k};
                bool edge = D(x + 1, y) <= .02f || D(x - 1, y) <= .02f || D(x, y + 1) <= .02f ||
                            D(x, y - 1) <= .02f;
                if (edge) c = {.30f, .44f, .58f};
            } else {
                int band = int(std::floor(h / contour));
                bool iso = band != int(std::floor(H(x + 1, y) / contour)) ||
                           band != int(std::floor(H(x, y + 1) / contour));
                if (iso) {
                    bool index = (band % 5) == 0;
                    float a = index ? .92f : .70f;
                    c = {c.r * (1 - a) + .45f * a, c.g * (1 - a) + .30f * a, c.b * (1 - a) + .17f * a};
                }
            }
            std::size_t o = static_cast<std::size_t>((y * n + x) * 4);
            px[o] = static_cast<uint8_t>(std::clamp(c.r, 0.f, 1.f) * 255.f);
            px[o + 1] = static_cast<uint8_t>(std::clamp(c.g, 0.f, 1.f) * 255.f);
            px[o + 2] = static_cast<uint8_t>(std::clamp(c.b, 0.f, 1.f) * 255.f);
            px[o + 3] = 52; // gentle self-illumination keeps the map readable at dusk
        }
    // Faint 250 m coordinate grid.
    const Rgb grid{.36f, .40f, .44f};
    for (float g = -500.f; g <= 500.f; g += 250.f) {
        float p = toPx(g);
        line(px, p, 0, p, float(n), .45f, grid, .35f, 52);
        line(px, 0, p, float(n), p, .45f, grid, .35f, 52);
    }
    // Neat frame border.
    const Rgb ink{.20f, .17f, .13f};
    line(px, 3, 3, n - 4.f, 3, 1.2f, ink, .9f, 70);
    line(px, 3, n - 4.f, n - 4.f, n - 4.f, 1.2f, ink, .9f, 70);
    line(px, 3, 3, 3, n - 4.f, 1.2f, ink, .9f, 70);
    line(px, n - 4.f, 3, n - 4.f, n - 4.f, 1.2f, ink, .9f, 70);
    // Title, North arrow and scale bar (crisp high-contrast sepia-black ink).
    canvasText(px, n, n, n / 2, 12, 2, "ALDER BECK RESERVE", 24, 19, 14, 255, true);
    float ax = 34.f, ay = 64.f;
    line(px, ax, ay + 26, ax, ay - 8, 1.4f, ink, .95f, 255);
    line(px, ax, ay - 12, ax - 8, ay + 2, 1.4f, ink, .95f, 255);
    line(px, ax, ay - 12, ax + 8, ay + 2, 1.4f, ink, .95f, 255);
    canvasText(px, n, n, int(ax), int(ay - 34), 2, "N", 24, 19, 14, 255, true);
    float bar = 250.f / (2.f * FieldMapLogic::ReserveHalfM) * n;
    float bx = 24.f, by = n - 30.f;
    line(px, bx, by, bx + bar, by, 1.6f, ink, .95f, 255);
    line(px, bx, by - 5, bx, by + 5, 1.2f, ink, .95f, 255);
    line(px, bx + bar, by - 5, bx + bar, by + 5, 1.2f, ink, .95f, 255);
    line(px, bx + bar * .5f, by - 3, bx + bar * .5f, by + 3, 1.f, ink, .95f, 255);
    canvasText(px, n, n, int(bx + bar + 8), int(by - 7), 2, "250 M", 24, 19, 14, 255, false);
    canvasText(px, n, n, n - 14, n - 22, 1, "CONTOURS 7 M", 28, 22, 16, 255, false);

    // Natural reserve landmarks: structural icons first, then meadow clearings,
    // with clamped non-overlapping cartographic labels inside InnerMin..InnerMax.
    std::vector<LabelRect> occupied{
        {0, 0, n, 36},            // top title bar
        {14, 24, 56, 98},         // north arrow
        {0, n - 44, n, n}         // bottom scale bar & contour legend
    };
    const auto& lms = vhunt::landmarks();
    auto renderPass = [&](bool meadowsPass) {
        for (const auto& lm : lms) {
            bool isMeadow = lm.kind == vhunt::LandmarkKind::Meadow;
            if (isMeadow != meadowsPass) continue;
            float cx = toPx(lm.pos.x), cy = toPx(lm.pos.z);
            drawLandmarkIcon(px, lm, cx, cy);
            float iconR = isMeadow ? 4.f : 7.5f;
            uint8_t lr = 18, lg = 15, lb = 12, la = 255;
            if (lm.kind == vhunt::LandmarkKind::SpringWaterfall) { lr = 10; lg = 52; lb = 114; }
            else if (isMeadow) { lr = 38; lg = 30; lb = 18; }
            else if (lm.kind == vhunt::LandmarkKind::GreatTree) { lr = 14; lg = 56; lb = 20; }
            placeLandmarkLabel(px, occupied, cx, cy, iconR, lm.name ? lm.name : "", lr, lg, lb, la);
        }
    };
    renderPass(false);
    renderPass(true);
    return px;
}

// ---- Procedural mesh builders (local units are metres) ---------------------
void tri(iron::WorldMesh& m, iron::WorldVertex a, iron::WorldVertex b, iron::WorldVertex c) {
    m.insert(m.end(), {a, b, c});
}
iron::WorldVertex cv(Vec3 p, Vec3 c) { return {p, c, 0.f, 0.f, 0.f, 0.f}; }
iron::WorldVertex tv(Vec3 p, float u, float v) { return {p, {1, 1, 1}, u, v, 1.f, 0.f}; }

iron::WorldMesh buildBoard() {
    const float h = FieldMapLogic::BoardSizeM * .5f;
    iron::WorldMesh m;
    auto a = tv({-h, -h, 0}, 0, 1), b = tv({h, -h, 0}, 1, 1), c = tv({h, h, 0}, 1, 0), d = tv({-h, h, 0}, 0, 0);
    tri(m, a, b, c);
    tri(m, a, c, d);
    return m;
}
iron::WorldMesh buildBacking() {
    // Sturdy canvas-backed board: parchment back plate and darker edge strips.
    const float h = FieldMapLogic::BoardSizeM * .5f + .004f;
    const float back = -.005f, front = -.0008f;
    const Vec3 canvas{.62f, .55f, .40f}, edge{.36f, .29f, .19f};
    iron::WorldMesh m;
    tri(m, cv({-h, -h, back}, canvas), cv({h, h, back}, canvas), cv({h, -h, back}, canvas));
    tri(m, cv({-h, -h, back}, canvas), cv({-h, h, back}, canvas), cv({h, h, back}, canvas));
    const Vec3 corners[4]{{-h, -h, 0}, {h, -h, 0}, {h, h, 0}, {-h, h, 0}};
    for (int i = 0; i < 4; ++i) {
        Vec3 p = corners[i], q = corners[(i + 1) % 4];
        Vec3 pb{p.x, p.y, back}, qb{q.x, q.y, back}, pf{p.x, p.y, front}, qf{q.x, q.y, front};
        tri(m, cv(pb, edge), cv(qb, edge), cv(qf, edge));
        tri(m, cv(pb, edge), cv(qf, edge), cv(pf, edge));
    }
    // Attached leather/brass side-edge clip tab bridging the right map border cleanly
    // to the off-map pocket compass so it never obscures the NE cartographic corner.
    const float cx = FieldMapLogic::CompassX, cy = FieldMapLogic::CompassY;
    const float cr = FieldMapLogic::CompassRadiusM + .0028f;
    const float tabX0 = h - .004f, tabX1 = cx;
    const float tabY0 = cy - cr * .82f, tabY1 = cy + cr * .82f;
    const Vec3 leather{.34f, .24f, .15f}, leatherDark{.24f, .17f, .10f};
    // Front & back faces of bridge tab
    tri(m, cv({tabX0, tabY0, front}, leather), cv({tabX1, tabY0, front}, leather), cv({tabX1, tabY1, front}, leather));
    tri(m, cv({tabX0, tabY0, front}, leather), cv({tabX1, tabY1, front}, leather), cv({tabX0, tabY1, front}, leather));
    tri(m, cv({tabX0, tabY0, back}, leatherDark), cv({tabX1, tabY1, back}, leatherDark), cv({tabX1, tabY0, back}, leatherDark));
    tri(m, cv({tabX0, tabY0, back}, leatherDark), cv({tabX0, tabY1, back}, leatherDark), cv({tabX1, tabY1, back}, leatherDark));
    // Top & bottom tab edges
    tri(m, cv({tabX0, tabY1, back}, leatherDark), cv({tabX1, tabY1, front}, leatherDark), cv({tabX1, tabY1, back}, leatherDark));
    tri(m, cv({tabX0, tabY1, back}, leatherDark), cv({tabX0, tabY1, front}, leatherDark), cv({tabX1, tabY1, front}, leatherDark));
    tri(m, cv({tabX0, tabY0, back}, leatherDark), cv({tabX1, tabY0, back}, leatherDark), cv({tabX1, tabY0, front}, leatherDark));
    tri(m, cv({tabX0, tabY0, back}, leatherDark), cv({tabX1, tabY0, front}, leatherDark), cv({tabX0, tabY0, front}, leatherDark));
    // Solid circular leather pad behind the brass compass housing
    const int seg = 32;
    for (int i = 0; i < seg; ++i) {
        float a0 = kTwoPi * i / seg, a1 = kTwoPi * (i + 1) / seg;
        Vec3 p0{cx + cr * std::cos(a0), cy + cr * std::sin(a0), front};
        Vec3 p1{cx + cr * std::cos(a1), cy + cr * std::sin(a1), front};
        Vec3 q0{p0.x, p0.y, back}, q1{p1.x, p1.y, back};
        tri(m, cv({cx, cy, front}, leather), cv(p0, leather), cv(p1, leather));
        tri(m, cv({cx, cy, back}, leatherDark), cv(q1, leatherDark), cv(q0, leatherDark));
        tri(m, cv(q0, leatherDark), cv(q1, leatherDark), cv(p1, leatherDark));
        tri(m, cv(q0, leatherDark), cv(p1, leatherDark), cv(p0, leatherDark));
    }
    return m;
}
iron::WorldMesh buildBezel() {
    // Brass bezel ring with outer wall, plus a thin bright glass-rim highlight.
    const float rIn = FieldMapLogic::CompassRadiusM - .0040f, rOut = FieldMapLogic::CompassRadiusM;
    const float zTop = .0062f;
    const Vec3 brass{.78f, .60f, .26f}, brassDark{.52f, .38f, .15f}, rim{.92f, .94f, .96f};
    iron::WorldMesh m;
    const int seg = 40;
    for (int i = 0; i < seg; ++i) {
        float a0 = kTwoPi * i / seg, a1 = kTwoPi * (i + 1) / seg;
        Vec3 i0{rIn * std::cos(a0), rIn * std::sin(a0), zTop}, i1{rIn * std::cos(a1), rIn * std::sin(a1), zTop};
        Vec3 o0{rOut * std::cos(a0), rOut * std::sin(a0), zTop}, o1{rOut * std::cos(a1), rOut * std::sin(a1), zTop};
        Vec3 b0{o0.x, o0.y, 0}, b1{o1.x, o1.y, 0};
        float lit = .82f + .18f * std::cos(a0 - 2.3f);
        tri(m, cv(i0, brass * lit), cv(o0, brass * lit), cv(o1, brass * lit));
        tri(m, cv(i0, brass * lit), cv(o1, brass * lit), cv(i1, brass * lit));
        tri(m, cv(b0, brassDark), cv(b1, brassDark), cv(o1, brassDark));
        tri(m, cv(b0, brassDark), cv(o1, brassDark), cv(o0, brassDark));
        float rr0 = rIn + .0004f, rr1 = rIn + .0011f;
        Vec3 g0{rr0 * std::cos(a0), rr0 * std::sin(a0), zTop + .0004f}, g1{rr0 * std::cos(a1), rr0 * std::sin(a1), zTop + .0004f};
        Vec3 h0{rr1 * std::cos(a0), rr1 * std::sin(a0), zTop + .0004f}, h1{rr1 * std::cos(a1), rr1 * std::sin(a1), zTop + .0004f};
        tri(m, cv(g0, rim), cv(h0, rim), cv(h1, rim));
        tri(m, cv(g0, rim), cv(h1, rim), cv(g1, rim));
    }
    return m;
}
iron::WorldMesh buildFace() {
    const float r = FieldMapLogic::CompassRadiusM - .0040f, z = .0030f;
    iron::WorldMesh m;
    const int seg = 40;
    for (int i = 0; i < seg; ++i) {
        float a0 = kTwoPi * i / seg, a1 = kTwoPi * (i + 1) / seg;
        Vec3 p0{r * std::cos(a0), r * std::sin(a0), z}, p1{r * std::cos(a1), r * std::sin(a1), z};
        tri(m, tv({0, 0, z}, .5f, .5f), tv(p0, .5f + .5f * std::cos(a0), .5f - .5f * std::sin(a0)),
            tv(p1, .5f + .5f * std::cos(a1), .5f - .5f * std::sin(a1)));
    }
    return m;
}
iron::WorldMesh buildNeedle() {
    // Magnetised needle: red north half, silver south half, brass pivot cap.
    const float len = FieldMapLogic::CompassRadiusM - .0062f, w = .0034f, z = .0050f;
    const Vec3 red{.86f, .10f, .08f}, redDark{.60f, .06f, .05f}, silver{.90f, .91f, .92f},
        silverDark{.66f, .67f, .70f}, brass{.80f, .62f, .28f};
    iron::WorldMesh m;
    tri(m, cv({0, len, z}, red), cv({-w, 0, z}, red), cv({0, 0, z + .0006f}, redDark));
    tri(m, cv({0, len, z}, redDark), cv({0, 0, z + .0006f}, redDark), cv({w, 0, z}, red));
    tri(m, cv({0, -len, z}, silver), cv({0, 0, z + .0006f}, silverDark), cv({-w, 0, z}, silver));
    tri(m, cv({0, -len, z}, silverDark), cv({w, 0, z}, silver), cv({0, 0, z + .0006f}, silverDark));
    const int seg = 12;
    const float cap = .0022f, zc = z + .0009f;
    for (int i = 0; i < seg; ++i) {
        float a0 = kTwoPi * i / seg, a1 = kTwoPi * (i + 1) / seg;
        tri(m, cv({0, 0, zc}, brass), cv({cap * std::cos(a0), cap * std::sin(a0), zc}, brass * .85f),
            cv({cap * std::cos(a1), cap * std::sin(a1), zc}, brass * .85f));
    }
    return m;
}
std::vector<uint8_t> buildCompassFace() {
    // 128x128 dark compass rose with crisp cardinal letters and degree ticks.
    const int n = 128;
    std::vector<uint8_t> px(static_cast<std::size_t>(n * n * 4), 0);
    auto put = [&](int x, int y, uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
        if (x < 0 || y < 0 || x >= n || y >= n) return;
        std::size_t o = static_cast<std::size_t>((y * n + x) * 4);
        px[o] = r; px[o + 1] = g; px[o + 2] = b; px[o + 3] = a;
    };
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) {
            float d = std::hypot(x + .5f - 64.f, y + .5f - 64.f) / 64.f;
            uint8_t v = static_cast<uint8_t>(26 + 10 * (1 - d));
            put(x, y, v, static_cast<uint8_t>(v + 3), static_cast<uint8_t>(v + 6), 40);
        }
    for (int t = 0; t < 72; ++t) {
        float a = kTwoPi * t / 72.f;
        bool major = t % 18 == 0, mid = t % 6 == 0;
        float r0 = major ? .70f : (mid ? .78f : .84f), r1 = .93f;
        for (float r = r0; r <= r1; r += .01f) {
            int x = int(64 + std::sin(a) * r * 62), y = int(64 - std::cos(a) * r * 62);
            put(x, y, 224, 220, 206, 150);
            if (major) put(x + 1, y, 224, 220, 206, 150);
        }
    }
    canvasText(px, n, n, 64, 18, 2, "N", 236, 64, 52, 210, true);
    canvasText(px, n, n, 64, 98, 2, "S", 228, 224, 212, 190, true);
    canvasText(px, n, n, 103, 58, 2, "E", 228, 224, 212, 190, true);
    canvasText(px, n, n, 25, 58, 2, "W", 228, 224, 212, 190, true);
    return px;
}

GLuint makeTexture(int w, int h, const std::vector<uint8_t>& px) {
    GLuint t = 0;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
    return t;
}
} // namespace

// ---- FieldMapLogic ----------------------------------------------------------
const std::vector<uint8_t>& FieldMapLogic::terrainRaster() {
    static const std::vector<uint8_t> raster = buildTerrain();
    return raster;
}

void FieldMapLogic::overlayZones(std::vector<uint8_t>& px, const std::vector<GameZone>& zones) {
    // Hand-drawn translucent red sharpie loops: two slightly different organic
    // strokes per zone with an overshooting tail, plus a scrawled species label.
    // Active Bear quests use a rough hand-drawn double-stroke sharpie 'X' (no text label).
    const Rgb sharpie{.80f, .09f, .08f};
    const Rgb crossInk{.64f, .07f, .07f};
    const Rgb crossDark{.24f, .06f, .06f};
    const float scale = TexSize / (2.f * ReserveHalfM);
    for (std::size_t zi = 0; zi < zones.size(); ++zi) {
        const auto& z = zones[zi];
        // Strict defense-in-depth: Brown Bear (species 5) NEVER gets a habitat circle or label;
        // only an explicit VagueCross emitted for an active Bear quest is drawn.
        if (z.species == 5 && z.markKind != ZoneMarkKind::VagueCross) continue;
        float cx = toPx(z.x), cy = toPx(z.z);
        float seed = 1.7f * float(zi) + .013f * (z.x - z.z);
        if (z.markKind == ZoneMarkKind::VagueCross) {
            const float arm = 16.5f;
            for (int diag = 0; diag < 2; ++diag) {
                const float sx = (diag == 0) ? 1.f : -1.f;
                const float sy = 1.f;
                for (int stroke = 0; stroke < 2; ++stroke) {
                    const float ph = seed + 2.7f * float(diag) + 1.9f * float(stroke);
                    const float offX = stroke ? (1.4f * std::cos(ph)) : 0.f;
                    const float offY = stroke ? (1.4f * std::sin(ph)) : 0.f;
                    const float rad = stroke ? 1.05f : 1.75f;
                    const float alpha = stroke ? .62f : .88f;
                    const Rgb col = stroke ? crossDark : crossInk;
                    float prevX = 0.f, prevY = 0.f;
                    const int steps = 28;
                    for (int i = 0; i <= steps; ++i) {
                        float u = -1.f + 2.f * (float(i) / float(steps));
                        // Organic hand-sketched wobble + slight taper/bow along each sharpie slash
                        float wob = 1.45f * std::sin(2.4f * u + ph) + .65f * std::cos(5.1f * u - ph);
                        float x = cx + offX + sx * arm * u - sy * wob * .65f;
                        float y = cy + offY + sy * arm * u + sx * wob * .65f;
                        if (i > 0) innerLine(px, prevX, prevY, x, y, rad, col, alpha, 108);
                        prevX = x;
                        prevY = y;
                    }
                }
            }
            continue;
        }
        float R = z.radius * scale;
        for (int stroke = 0; stroke < 2; ++stroke) {
            float ph = seed + 2.1f * stroke;
            float start = ph * .7f;
            float prevX = 0, prevY = 0;
            const int steps = 160;
            for (int i = 0; i <= steps; ++i) {
                float t = start + (kTwoPi + .42f) * i / steps;
                float rr = R * (1.f + .055f * std::sin(3.f * t + ph) + .030f * std::sin(5.f * t + 2.f * ph)) +
                           stroke * 2.2f;
                float x = cx + rr * std::cos(t), y = cy + rr * std::sin(t) * (.96f + .04f * stroke);
                if (i > 0) innerLine(px, prevX, prevY, x, y, stroke ? .9f : 1.3f, sharpie, stroke ? .55f : .78f, 96);
                prevX = x;
                prevY = y;
            }
        }
        const char* label = (z.species == 4) ? "FOX" : speciesName(z.species);
        std::string text = label ? label : "GAME";
        // Label above the loop when it fits, otherwise on the inward side; always inside the frame.
        innerLabel(px, cx, cy - R - 14.f, cy + R + 6.f, text, 1, 196, 26, 22, 110);
    }
}

void FieldMapLogic::overlayStart(std::vector<uint8_t>& px, iron::Vec3 worldPos) {
    // Green-filled ink-outlined diamond with a crosshair and a clamped START label.
    const Rgb green{.10f, .55f, .22f}, ink{.12f, .14f, .10f};
    float cx = std::clamp(toPx(worldPos.x), float(InnerMin + 14), float(InnerMax - 14));
    float cy = std::clamp(toPx(worldPos.z), float(InnerMin + 14), float(InnerMax - 14));
    const float s = 7.f;
    for (float dy = -s; dy <= s; dy += .5f) {
        float half = s - std::abs(dy);
        innerLine(px, cx - half, cy + dy, cx + half, cy + dy, .6f, green, .92f, 110);
    }
    innerLine(px, cx, cy - s, cx + s, cy, .8f, ink, .95f, 110);
    innerLine(px, cx + s, cy, cx, cy + s, .8f, ink, .95f, 110);
    innerLine(px, cx, cy + s, cx - s, cy, .8f, ink, .95f, 110);
    innerLine(px, cx - s, cy, cx, cy - s, .8f, ink, .95f, 110);
    innerLine(px, cx - s - 6.f, cy, cx - s - 1.f, cy, .6f, ink, .9f, 110);
    innerLine(px, cx + s + 1.f, cy, cx + s + 6.f, cy, .6f, ink, .9f, 110);
    innerLine(px, cx, cy - s - 6.f, cx, cy - s - 1.f, .6f, ink, .9f, 110);
    innerLine(px, cx, cy + s + 1.f, cx, cy + s + 6.f, .6f, ink, .9f, 110);
    innerLabel(px, cx, cy - s - 17.f, cy + s + 8.f, "START", 1, 22, 110, 44, 120);
}

void FieldMapLogic::placeBoard(const FieldMapInput& in) {
    Vec3 grip = in.left.position;
    Vec3 centre = grip + Vec3{0.f, .07f, 0.f};
    Vec3 hint = matFwd(in.left.grip);
    Vec3 right{1, 0, 0}, up{0, 1, 0}, n{0, 0, 1};
    for (int pass = 0; pass < 2; ++pass) {
        Vec3 toEye = in.eye - centre;
        n = iron::length(toEye) > 1e-3f ? iron::unit(toEye) : Vec3{0, 0, 1};
        // Map "north-up" follows the controller's pointing direction projected onto
        // the board plane, so turning the wrist rotates the map naturally.
        up = hint - n * iron::dot(n, hint);
        if (iron::length(up) < .2f) {
            Vec3 world{0, 1, 0};
            up = world - n * iron::dot(n, world);
        }
        if (iron::length(up) < 1e-3f) up = {0, 0, -1};
        up = iron::unit(up);
        right = iron::unit(iron::cross(up, n));
        // Seat the board so the offhand grips the outer lower-left (RH) / lower-right (LH)
        // wooden frame rim from slightly behind the backing, never clipping into the parchment.
        const float sideSign = in.leftHanded ? -1.f : 1.f;
        centre = grip + right * (.138f * sideSign) + up * .095f + n * .022f;
    }
    board_ = basis(right, up, n, centre);
}

avp::Matrix FieldMapLogic::compassPose() const {
    return avp::multiply(board_, avp::translation(CompassX, CompassY, 0.f));
}

iron::Vec3 FieldMapLogic::needleWorldDir() const {
    Vec3 local{-std::sin(needle_), std::cos(needle_), 0.f};
    return rotateBy(board_, local);
}

void FieldMapLogic::stepNeedle(float dt) {
    Vec3 n = matCol(board_, 2), bx = matCol(board_, 0), by = matCol(board_, 1);
    Vec3 north{0.f, 0.f, -1.f};
    Vec3 proj = north - n * iron::dot(n, north);
    if (iron::length(proj) > .08f) {
        needleTarget_ = std::atan2(-iron::dot(proj, bx), iron::dot(proj, by));
    }
    if (!needleInit_) {
        needle_ = needleTarget_;
        needleVel_ = 0.f;
        needleInit_ = true;
        return;
    }
    // Slightly under-damped magnetic needle: settles with a small natural swing.
    const float k = 42.f, c = 8.5f;
    float remaining = std::clamp(dt, 0.f, .25f);
    while (remaining > 1e-6f) {
        float h = std::min(remaining, 1.f / 240.f);
        float err = wrapAngle(needleTarget_ - needle_);
        needleVel_ += (k * err - c * needleVel_) * h;
        needle_ = wrapAngle(needle_ + needleVel_ * h);
        remaining -= h;
    }
}

void FieldMapLogic::updateWind(const FieldMapInput& in, float dt) {
    eye_ = in.eye;
    wind_ = in.wind;
    const auto& L = in.left;
    bool free = in.focused && L.valid && !held_ && !in.offhandBusy;
    bool extended = L.indexExtended && !in.leftTriggerHeld;
    float toMouth = iron::length(L.indexTip - in.mouthPos);
    bool raised = L.position.y > in.eye.y - .38f;
    if (windActive_) {
        bool broken = !free || !extended || L.indexDir.y < .42f || !raised;
        if (broken) {
            // One wet finger grants exactly one wind reading: ending the gesture
            // consumes it, so the player must touch the mouth again for another.
            windActive_ = false;
            wetted_ = false;
            wetTimer_ = 0.f;
            haptics_.push_back({0, .08f, 8});
        } else {
            windTip_ = L.indexTip;
            windClock_ += dt;
        }
        return;
    }
    if (wetted_) {
        wetTimer_ -= dt;
        if (wetTimer_ <= 0.f) wetted_ = false;
    }
    if (free && extended && toMouth < .20f) {
        if (!wetted_) haptics_.push_back({0, .10f, 12});
        wetted_ = true;
        wetTimer_ = 5.5f;
        return;
    }
    if (wetted_ && free && extended && toMouth > .12f && raised && L.indexDir.y > .55f) {
        windActive_ = true;
        windTip_ = L.indexTip;
        windClock_ = 0.f;
        haptics_.push_back({0, .14f, 18});
    }
}

void FieldMapLogic::update(const FieldMapInput& in, float dt) {
    const auto& L = in.left;
    bool usable = in.focused && L.valid;
    bool nearSlot = usable && iron::length(L.position - in.shoulderMapPos) < SlotRadiusM;
    if (held_) {
        hover_ = false;
        if (!usable || !in.leftSqueezeHeld) {
            held_ = false; // snaps straight back to the over-shoulder slot
            haptics_.push_back({0, .16f, 14});
        }
    } else {
        bool canGrab = nearSlot && !in.offhandBusy && !windActive_;
        if (canGrab && !hover_) haptics_.push_back({0, .12f, 10});
        hover_ = canGrab;
        if (canGrab && in.leftSqueezePressed) {
            held_ = true;
            hover_ = false;
            windActive_ = false;
            wetted_ = false;
            haptics_.push_back({0, .24f, 22});
        }
    }
    if (held_) placeBoard(in);
    stepNeedle(dt);
    updateWind(in, dt);
}

// ---- FieldMap (GPU) ---------------------------------------------------------
FieldMap::FieldMap(iron::MeshRenderer& renderer) : renderer_(renderer) {
    pixels_ = FieldMapLogic::terrainRaster();
    mapTexture_ = makeTexture(FieldMapLogic::TexSize, FieldMapLogic::TexSize, pixels_);
    faceTexture_ = makeTexture(128, 128, buildCompassFace());
    board_ = renderer_.upload(buildBoard());
    backing_ = renderer_.upload(buildBacking());
    bezel_ = renderer_.upload(buildBezel());
    face_ = renderer_.upload(buildFace());
    needle_ = renderer_.upload(buildNeedle());
    wispVerts_.assign(static_cast<std::size_t>(WispVertexCount), iron::WorldVertex{{0, 0, 0}, {0, 0, 0}});
    wisps_ = renderer_.upload(wispVerts_);
    wisps_.count = 0;
}

FieldMap::~FieldMap() {
    renderer_.release(board_);
    renderer_.release(backing_);
    renderer_.release(bezel_);
    renderer_.release(face_);
    renderer_.release(needle_);
    renderer_.release(wisps_);
    if (mapTexture_) glDeleteTextures(1, &mapTexture_);
    if (faceTexture_) glDeleteTextures(1, &faceTexture_);
}

void FieldMap::setGameZones(const std::vector<GameZone>& zones) {
    zones_ = zones;
    rebuildTexture();
}

void FieldMap::setStartPosition(iron::Vec3 worldPos) {
    start_ = worldPos;
    hasStart_ = true;
    rebuildTexture();
}

void FieldMap::rebuildTexture() {
    pixels_ = FieldMapLogic::terrainRaster();
    FieldMapLogic::overlayZones(pixels_, zones_);
    if (hasStart_) FieldMapLogic::overlayStart(pixels_, start_);
    glBindTexture(GL_TEXTURE_2D, mapTexture_);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, FieldMapLogic::TexSize, FieldMapLogic::TexSize, GL_RGBA,
                    GL_UNSIGNED_BYTE, pixels_.data());
}

void FieldMap::update(const FieldMapInput& in, float dt) {
    logic_.update(in, dt);
    if (logic_.windActive()) rebuildWisps();
}

void FieldMap::rebuildWisps() const {
    // Faint airy ribbons drifting across a 22 cm volume around the wet fingertip,
    // flowing along the live wind vector (gentle rising drift when calm).
    Vec3 tip = logic_.windTip(), eye = logic_.windEye(), wind = logic_.windVector();
    Vec3 flat{wind.x, 0.f, wind.z};
    float speed = iron::length(flat);
    Vec3 dir = speed > .15f ? flat * (1.f / speed) : iron::unit(Vec3{.25f, 1.f, 0.f});
    Vec3 up{0, 1, 0};
    Vec3 side = iron::cross(up, dir);
    side = iron::length(side) > .1f ? iron::unit(side) : Vec3{1, 0, 0};
    Vec3 lift = iron::unit(iron::cross(dir, side));
    float clock = logic_.windClock();
    float flow = .55f + .32f * std::min(speed, 8.f);
    std::size_t v = 0;
    for (int w = 0; w < WispCount; ++w) {
        float lateral = (w - 2) * .020f, vertical = .025f + ((w * 7) % 3 - 1) * .016f;
        float phase = 1.9f * w;
        float drift = std::fmod(clock * flow * .18f + .21f * w, .06f);
        auto at = [&](float s) {
            float wave = std::sin(kTwoPi * (1.4f * s - clock * flow * .9f) + phase);
            float wave2 = std::sin(kTwoPi * (2.3f * s - clock * flow * .6f) + 2.f * phase);
            return tip + dir * ((s - .5f) * .22f + drift - .03f) + side * (lateral + .010f * wave) +
                   lift * (vertical + .006f * wave2);
        };
        for (int s = 0; s < WispSegments; ++s) {
            float s0 = float(s) / WispSegments, s1 = float(s + 1) / WispSegments;
            Vec3 p0 = at(s0), p1 = at(s1);
            Vec3 tangent = p1 - p0;
            Vec3 view = eye - p0;
            Vec3 width = iron::cross(tangent, view);
            width = iron::length(width) > 1e-6f ? iron::unit(width) * .0022f : side * .0022f;
            auto glow = [&](float s) {
                float pulse = .55f + .45f * std::sin(kTwoPi * (s * 1.1f - clock * flow * .5f) + phase);
                float fade = std::sin(iron::pi * std::clamp(s, 0.f, 1.f));
                return Vec3{.26f, .30f, .33f} * (fade * pulse);
            };
            Vec3 c0 = glow(s0), c1 = glow(s1);
            wispVerts_[v++] = {p0 - width, c0};
            wispVerts_[v++] = {p0 + width, c0};
            wispVerts_[v++] = {p1 + width, c1};
            wispVerts_[v++] = {p0 - width, c0};
            wispVerts_[v++] = {p1 + width, c1};
            wispVerts_[v++] = {p1 - width, c1};
        }
    }
    auto& mesh = const_cast<iron::MeshRenderer::GpuMesh&>(wisps_);
    mesh.count = GLsizei(v);
    glBindBuffer(GL_ARRAY_BUFFER, mesh.vbo);
    glBufferSubData(GL_ARRAY_BUFFER, 0, GLsizeiptr(v * sizeof(iron::WorldVertex)), wispVerts_.data());
}

void FieldMap::draw(iron::MeshFrame frame) const {
    if (logic_.mapHeld()) {
        // Handheld paper map sits 30 cm from the eyes: never wash it out with world fog
        // or dim overcast tint, and sample via exact atlas (textured=1) for crisp contrast.
        auto boardFrame = frame;
        boardFrame.pose = logic_.boardPose();
        boardFrame.fogDensity = 0.f;
        boardFrame.gain = 1.f;
        boardFrame.tint = {std::max(frame.tint.x, .92f),
                           std::max(frame.tint.y, .92f),
                           std::max(frame.tint.z, .90f)};
        boardFrame.atlas = mapTexture_;
        boardFrame.psxAtlas = 0;
        renderer_.draw(board_, boardFrame);
        boardFrame.atlas = 0;
        boardFrame.tint = {std::max(frame.tint.x, .65f),
                           std::max(frame.tint.y, .65f),
                           std::max(frame.tint.z, .62f)};
        renderer_.draw(backing_, boardFrame);

        auto compass = frame;
        compass.pose = logic_.compassPose();
        compass.fogDensity = 0.f;
        compass.gain = 1.f;
        compass.tint = {std::max(frame.tint.x, .78f),
                        std::max(frame.tint.y, .78f),
                        std::max(frame.tint.z, .76f)};
        compass.atlas = 0;
        compass.psxAtlas = 0;
        renderer_.draw(bezel_, compass);
        compass.atlas = faceTexture_;
        compass.tint = {std::max(frame.tint.x, .94f),
                        std::max(frame.tint.y, .94f),
                        std::max(frame.tint.z, .94f)};
        renderer_.draw(face_, compass);
        compass.atlas = 0;
        compass.pose = avp::multiply(logic_.compassPose(), rotZ(logic_.needleAngle()));
        renderer_.draw(needle_, compass);
    }
    if (logic_.windActive() && wisps_.count > 0) {
        auto airy = frame;
        airy.pose = avp::identity;
        airy.psxAtlas = 0;
        airy.fogDensity = 0.f;
        glEnable(GL_BLEND);
        glDepthMask(GL_FALSE);
        glBlendFunc(GL_ONE, GL_ONE);
        renderer_.draw(wisps_, airy);
        glDisable(GL_BLEND);
        glDepthMask(GL_TRUE);
    }
}

// ---- Headless tests ---------------------------------------------------------
bool testFieldMap() {
    auto fail = [](const char* what) {
        std::fprintf(stderr, "testFieldMap: %s\n", what);
        return false;
    };
    const Vec3 eye{0.f, 1.6f, 0.f};
    auto handAt = [](Vec3 pos, float yaw) {
        HandState h;
        h.valid = true;
        h.grip = avp::multiply(avp::translation(pos.x, pos.y, pos.z), avp::rotation(yaw));
        h.aim = h.grip;
        h.position = pos;
        h.indexTip = pos + Vec3{0.f, .02f, -.08f};
        h.indexDir = {0.f, 0.f, -1.f};
        h.indexExtended = false;
        return h;
    };
    FieldMapInput in;
    in.eye = eye;
    in.shoulderMapPos = eye + Vec3{-.24f, .02f, .18f};
    in.mouthPos = eye + Vec3{0.f, -.07f, -.09f};
    in.wind = {3.f, 0.f, 1.f};

    // 1. Over-shoulder grab with hover tick, then immediate return on release.
    {
        FieldMapLogic m;
        in.left = handAt(in.shoulderMapPos + Vec3{.03f, -.02f, .02f}, 0.f);
        m.update(in, 1.f / 90);
        if (!m.hoveringSlot() || m.haptics().empty()) return fail("no hover tick at shoulder slot");
        in.leftSqueezePressed = in.leftSqueezeHeld = true;
        m.update(in, 1.f / 90);
        if (!m.mapHeld()) return fail("map not drawn from shoulder");
        in.leftSqueezePressed = false;
        in.left = handAt({-.12f, 1.32f, -.34f}, 0.f);
        m.update(in, 1.f / 90);
        Vec3 c = matPos(m.boardPose());
        Vec3 n = matCol(m.boardPose(), 2);
        if (!m.mapHeld() || iron::dot(n, iron::unit(eye - c)) < .95f) return fail("board does not face eye");
        if (iron::length(c - in.left.position) > .20f) return fail("board detached from hand");
        // Verify hand sits outside the parchment edge and behind the front canvas (both RH and LH).
        for (bool lh : {false, true}) {
            in.leftHanded = lh;
            m.update(in, 1.f / 90);
            auto inv = avp::inverseRigid(m.boardPose());
            auto lg = avp::point(inv, {in.left.position.x, in.left.position.y, in.left.position.z});
            const float expectedSign = lh ? 1.f : -1.f;
            if (lg[0] * expectedSign < FieldMapLogic::BoardSizeM * .5f || lg[2] > -.015f)
                return fail("hand clips inside map parchment");
        }
        in.leftHanded = false;
        in.leftSqueezeHeld = false;
        m.update(in, 1.f / 90);
        if (m.mapHeld()) return fail("map did not return on release");
        // Busy offhand (forend / ammo) cannot draw the map.
        in.offhandBusy = true;
        in.left = handAt(in.shoulderMapPos, 0.f);
        in.leftSqueezePressed = in.leftSqueezeHeld = true;
        m.update(in, 1.f / 90);
        if (m.mapHeld() || m.hoveringSlot()) return fail("busy offhand grabbed map");
        in.offhandBusy = false;
        in.leftSqueezePressed = in.leftSqueezeHeld = false;
    }

    // 2. Topographic raster: water, contours, and sharpie overlay.
    {
        const auto& terrain = FieldMapLogic::terrainRaster();
        if (terrain.size() != std::size_t(FieldMapLogic::TexSize) * FieldMapLogic::TexSize * 4)
            return fail("terrain raster size");
        int water = 0, contour = 0;
        for (std::size_t i = 0; i < terrain.size(); i += 4) {
            int r = terrain[i], g = terrain[i + 1], b = terrain[i + 2];
            if (b > r + 25 && b > 120) ++water;
            // Sepia contour ink is markedly less green than the parchment base.
            if (r > g && g > b && g < .84f * r) ++contour;
        }
        if (water < 200 || contour < 500) {
            std::fprintf(stderr, "testFieldMap: water=%d contour=%d\n", water, contour);
            return fail(water < 200 ? "no creeks or ponds on map" : "no contour isolines on map");
        }
        // Verify natural reserve landmarks render cleanly inside InnerMin..InnerMax.
        const auto& lms = vhunt::landmarks();
        if (lms.empty()) return fail("no reserve landmarks returned");
        std::array<bool, 5> kindSeen{};
        for (const auto& lm : lms) {
            int k = static_cast<int>(lm.kind);
            if (k >= 0 && k < 5) kindSeen[static_cast<std::size_t>(k)] = true;
            float cx = toPx(lm.pos.x), cy = toPx(lm.pos.z);
            if (cx < FieldMapLogic::InnerMin || cx > FieldMapLogic::InnerMax ||
                cy < FieldMapLogic::InnerMin || cy > FieldMapLogic::InnerMax) {
                return fail("landmark mapped outside inner frame");
            }
        }
        for (bool seen : kindSeen) if (!seen) return fail("missing landmark kind on map");
        // Verify open meadows shade noticeably warmer/lighter than deep woodland.
        float meadowLuma = 0.f, forestLuma = 0.f;
        int meadowN = 0, forestN = 0;
        const float span = 2.f * FieldMapLogic::ReserveHalfM / FieldMapLogic::TexSize;
        for (int y = FieldMapLogic::InnerMin + 36; y < FieldMapLogic::InnerMax - 44; y += 4)
            for (int x = FieldMapLogic::InnerMin + 8; x < FieldMapLogic::InnerMax - 8; x += 4) {
                float wx = -FieldMapLogic::ReserveHalfM + (x + .5f) * span;
                float wz = -FieldMapLogic::ReserveHalfM + (y + .5f) * span;
                if (vhunt::waterDepth(wx, wz) > .02f) continue;
                float mf = vhunt::meadowFactor(wx, wz);
                std::size_t o = static_cast<std::size_t>((y * FieldMapLogic::TexSize + x) * 4);
                float lum = (terrain[o] + terrain[o + 1] + terrain[o + 2]) / (3.f * 255.f);
                if (mf > .75f) { meadowLuma += lum; ++meadowN; }
                else if (mf < .05f) { forestLuma += lum; ++forestN; }
            }
        if (meadowN < 20 || forestN < 20 || (meadowLuma / meadowN) <= (forestLuma / forestN) + .04f)
            return fail("meadow shading not distinct from woodland");
        auto marked = terrain;
        std::vector<GameZone> zones{{-120.f, 80.f, 135.f, 0}, {260.f, -310.f, 150.f, 2}};
        FieldMapLogic::overlayZones(marked, zones);
        int red = 0;
        for (std::size_t i = 0; i < marked.size(); i += 4)
            if (marked[i] > 150 && marked[i + 1] < 90 && marked[i + 2] < 90) ++red;
        if (red < 400) return fail("sharpie circles missing");
        // Verify Fox (species 4) zones draw cleanly while Bear (species 5) produces ZERO pixels/labels.
        auto foxMarked = terrain;
        FieldMapLogic::overlayZones(foxMarked, {{120.f, -110.f, 130.f, 4}});
        int foxRed = 0;
        for (std::size_t i = 0; i < foxMarked.size(); i += 4)
            if (foxMarked[i] > 150 && foxMarked[i + 1] < 90 && foxMarked[i + 2] < 90) ++foxRed;
        if (foxRed < 200) return fail("fox zone sharpie circle missing");
        auto bearExcluded = terrain;
        FieldMapLogic::overlayZones(bearExcluded, {{0.f, 0.f, 145.f, 5}, {-220.f, 180.f, 130.f, 5}});
        if (bearExcluded != terrain) return fail("bear circle zone must never draw any pixels or labels on map");
        // Verify active Bear quest VagueCross draws a rough sharpie 'X' strictly inside the inner frame.
        auto bearCross = terrain;
        FieldMapLogic::overlayZones(bearCross, {{180.f, -240.f, 130.f, 5, ZoneMarkKind::VagueCross},
                                                {-742.f, 742.f, 130.f, 5, ZoneMarkKind::VagueCross}});
        int crossDiff = 0, crossOutside = 0;
        const int nCross = FieldMapLogic::TexSize;
        for (int y = 0; y < nCross; ++y)
            for (int x = 0; x < nCross; ++x) {
                std::size_t o = static_cast<std::size_t>((y * nCross + x) * 4);
                bool changed = bearCross[o] != terrain[o] || bearCross[o + 1] != terrain[o + 1] ||
                               bearCross[o + 2] != terrain[o + 2];
                if (!changed) continue;
                bool inner = x >= FieldMapLogic::InnerMin && x <= FieldMapLogic::InnerMax &&
                             y >= FieldMapLogic::InnerMin && y <= FieldMapLogic::InnerMax;
                (inner ? crossDiff : crossOutside)++;
            }
        if (crossOutside != 0 || crossDiff < 120) return fail("bear vague cross sharpie X failed or crossed border");
        // Edge and corner zones: strokes and labels must stay inside the inner frame.
        auto edged = terrain;
        std::vector<GameZone> edgeZones{{-745.f, -745.f, 160.f, 0}, {740.f, 0.f, 150.f, 1},
                                        {0.f, 748.f, 140.f, 2}, {0.f, -748.f, 140.f, 3}};
        FieldMapLogic::overlayZones(edged, edgeZones);
        const int n = FieldMapLogic::TexSize;
        int strayRed = 0, innerRed = 0;
        for (int y = 0; y < n; ++y)
            for (int x = 0; x < n; ++x) {
                std::size_t o = static_cast<std::size_t>((y * n + x) * 4);
                bool isRed = edged[o] > 150 && edged[o + 1] < 90 && edged[o + 2] < 90;
                if (!isRed) continue;
                bool inner = x >= FieldMapLogic::InnerMin && x <= FieldMapLogic::InnerMax &&
                             y >= FieldMapLogic::InnerMin && y <= FieldMapLogic::InnerMax;
                (inner ? innerRed : strayRed)++;
            }
        if (strayRed != 0 || innerRed < 150) {
            std::fprintf(stderr, "testFieldMap: strayRed=%d innerRed=%d\n", strayRed, innerRed);
            return fail("sharpie strokes/labels clipped outside the map frame");
        }
        // START marker: green diamond at the start pixel, also clamped for edge starts.
        auto started = terrain;
        FieldMapLogic::overlayStart(started, {120.f, 0.f, -260.f});
        FieldMapLogic::overlayStart(started, {-749.f, 0.f, 749.f});
        auto greenAt = [&](float wx, float wz) {
            int px = int(toPx(wx)), py = int(toPx(wz));
            std::size_t o = static_cast<std::size_t>((py * n + px) * 4);
            return started[o + 1] > started[o] + 40 && started[o + 1] > started[o + 2] + 40;
        };
        if (!greenAt(120.f, -260.f)) return fail("START marker missing");
        for (int y = 0; y < n; ++y)
            for (int x = 0; x < n; ++x) {
                bool inner = x >= FieldMapLogic::InnerMin && x <= FieldMapLogic::InnerMax &&
                             y >= FieldMapLogic::InnerMin && y <= FieldMapLogic::InnerMax;
                std::size_t o = static_cast<std::size_t>((y * n + x) * 4);
                if (!inner && started[o] != terrain[o]) return fail("START marker crossed map frame");
            }
    }

    // 3. Compass needle tracks world north regardless of map yaw.
    for (float yawDeg : {0.f, 60.f, 135.f, -100.f, 175.f}) {
        FieldMapLogic m;
        in.left = handAt(in.shoulderMapPos, 0.f);
        in.leftSqueezePressed = in.leftSqueezeHeld = true;
        m.update(in, 1.f / 90);
        in.leftSqueezePressed = false;
        in.left = handAt({-.10f, 1.30f, -.36f}, yawDeg * iron::pi / 180.f);
        for (int i = 0; i < 360; ++i) m.update(in, 1.f / 90);
        Vec3 n = matCol(m.boardPose(), 2);
        Vec3 north{0, 0, -1};
        Vec3 proj = iron::unit(north - n * iron::dot(n, north));
        if (iron::dot(m.needleWorldDir(), proj) < .995f) return fail("compass needle not pointing north");
        in.leftSqueezeHeld = false;
    }

    // 4. Two-step wet-finger wind gesture with immediate break.
    {
        FieldMapLogic m;
        HandState up = handAt(eye + Vec3{-.16f, .04f, -.26f}, 0.f);
        up.indexExtended = true;
        up.indexDir = {0.f, 1.f, 0.f};
        up.indexTip = up.position + Vec3{0.f, .09f, 0.f};
        in.left = up;
        m.update(in, 1.f / 90);
        if (m.windActive()) return fail("wind active without wetting finger");
        HandState mouth = handAt(in.mouthPos + Vec3{0.f, -.04f, -.06f}, 0.f);
        mouth.indexExtended = true;
        mouth.indexTip = in.mouthPos + Vec3{0.f, 0.f, -.03f};
        in.left = mouth;
        m.update(in, 1.f / 90);
        if (!m.fingerWetted() || m.windActive()) return fail("finger not wetted at mouth");
        in.left = up;
        m.update(in, 1.f / 90);
        if (!m.windActive()) return fail("raised wet finger did not show wind");
        Vec3 tipBefore = m.windTip();
        if (iron::length(tipBefore - up.indexTip) > 1e-4f) return fail("wind tip not at fingertip");
        HandState tilted = up;
        tilted.indexDir = iron::unit(Vec3{0.f, .30f, -.95f});
        in.left = tilted;
        m.update(in, 1.f / 90);
        if (m.windActive()) return fail("tilting finger did not break wind gesture");
        if (m.fingerWetted()) return fail("ending the gesture did not consume the wet finger");
        // One gesture per wetting: raising again without touching the mouth shows nothing.
        in.left = up;
        for (int i = 0; i < 30; ++i) m.update(in, 1.f / 90);
        if (m.windActive()) return fail("wind re-activated without re-wetting finger");
        // Re-wetting grants a fresh reading.
        in.left = mouth;
        m.update(in, 1.f / 90);
        in.left = up;
        m.update(in, 1.f / 90);
        if (!m.windActive()) return fail("re-wetted finger did not show wind");
        in.leftTriggerHeld = true;
        m.update(in, 1.f / 90);
        if (m.windActive() || m.fingerWetted()) return fail("trigger touch did not break and consume gesture");
        in.leftTriggerHeld = false;
        m.update(in, 1.f / 90);
        if (m.windActive()) return fail("wind re-activated after trigger break without re-wetting");
        // An unused wet finger dries after 5.5 s.
        in.left = mouth;
        m.update(in, 1.f / 90);
        HandState low = up;
        low.indexExtended = false;
        in.left = low;
        for (int i = 0; i < 600; ++i) m.update(in, 1.f / 90);
        in.left = up;
        m.update(in, 1.f / 90);
        if (m.windActive() || m.fingerWetted()) return fail("wet window never expired");
    }
    return true;
}

} // namespace reserve
