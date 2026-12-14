#include "vr_menu.hpp"
#include "math.hpp"
#include "wardrobe.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace reserve {
namespace {
using iron::Vec3;

struct Glyph {
    char ch;
    std::array<uint8_t, 7> rows; // 5-bit rows (bit 4 = leftmost pixel)
};

// Crisp 5x7 uppercase + digit + punctuation bitmap font for VR readability.
constexpr std::array<Glyph, 48> kFont{{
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
    {'5', {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E}},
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
    {'#', {0x0A,0x1F,0x0A,0x0A,0x1F,0x0A,0x00}}
}};

const std::array<uint8_t, 7>& lookupGlyph(char raw) {
    char c = static_cast<char>(std::toupper(static_cast<unsigned char>(raw)));
    for (const auto& g : kFont) {
        if (g.ch == c) return g.rows;
    }
    return kFont[0].rows;
}

struct Color4 { uint8_t r, g, b, a; };

void putPixel(std::vector<uint8_t>& buf, int w, int h, int x, int y, Color4 c) {
    if (x < 0 || y < 0 || x >= w || y >= h) return;
    std::size_t off = static_cast<std::size_t>((y * w + x) * 4);
    buf[off] = c.r;
    buf[off + 1] = c.g;
    buf[off + 2] = c.b;
    buf[off + 3] = c.a;
}

void fillRect(std::vector<uint8_t>& buf, int w, int h, int x0, int y0, int x1, int y1, Color4 c) {
    x0 = std::clamp(x0, 0, w);
    y0 = std::clamp(y0, 0, h);
    x1 = std::clamp(x1, 0, w);
    y1 = std::clamp(y1, 0, h);
    for (int y = y0; y < y1; ++y) {
        for (int x = x0; x < x1; ++x) {
            putPixel(buf, w, h, x, y, c);
        }
    }
}

void strokeRect(std::vector<uint8_t>& buf, int w, int h, int x0, int y0, int x1, int y1, int thick, Color4 c) {
    fillRect(buf, w, h, x0, y0, x1, y0 + thick, c);
    fillRect(buf, w, h, x0, y1 - thick, x1, y1, c);
    fillRect(buf, w, h, x0, y0, x0 + thick, y1, c);
    fillRect(buf, w, h, x1 - thick, y0, x1, y1, c);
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

Vec3 matPos(const avp::Matrix& m) { return {m[12], m[13], m[14]}; }
Vec3 matFwd(const avp::Matrix& m) { return {-m[8], -m[9], -m[10]}; }

avp::Matrix makeBeamPose(Vec3 a, Vec3 b, float radius) {
    Vec3 d = b - a;
    float len = iron::length(d);
    if (len < 1e-4f) return avp::scaling(0, 0, 0);
    Vec3 z = d * (1.f / len);
    Vec3 up = std::abs(z.y) < 0.85f ? Vec3{0, 1, 0} : Vec3{1, 0, 0};
    Vec3 x = iron::unit(iron::cross(up, z));
    Vec3 y = iron::cross(z, x);
    return {x.x * radius, x.y * radius, x.z * radius, 0,
            y.x * radius, y.y * radius, y.z * radius, 0,
            z.x * len,    z.y * len,    z.z * len,    0,
            a.x,          a.y,          a.z,          1};
}

iron::WorldMesh buildPanelQuad(float w, float h) {
    float hw = w * 0.5f, hh = h * 0.5f;
    // Front face facing +Z (toward the viewer in panel-local coordinates).
    // textured=1 samples frame.atlas 1:1 true-to-color without psxAtlas alpha blow-out.
    iron::WorldVertex bl{{-hw, -hh, 0.f}, {1, 1, 1}, 0.f, 1.f, 1.f, 0.f};
    iron::WorldVertex br{{ hw, -hh, 0.f}, {1, 1, 1}, 1.f, 1.f, 1.f, 0.f};
    iron::WorldVertex tr{{ hw,  hh, 0.f}, {1, 1, 1}, 1.f, 0.f, 1.f, 0.f};
    iron::WorldVertex tl{{-hw,  hh, 0.f}, {1, 1, 1}, 0.f, 0.f, 1.f, 0.f};
    // Subtle dark backing plane 3mm behind panel so back side is solid too.
    Vec3 backCol{0.10f, 0.13f, 0.11f};
    iron::WorldVertex bbl{{-hw, -hh, -0.003f}, backCol, 0, 0, 0, 0};
    iron::WorldVertex bbr{{ hw, -hh, -0.003f}, backCol, 0, 0, 0, 0};
    iron::WorldVertex btr{{ hw,  hh, -0.003f}, backCol, 0, 0, 0, 0};
    iron::WorldVertex btl{{-hw,  hh, -0.003f}, backCol, 0, 0, 0, 0};
    return {bl, br, tr, bl, tr, tl, bbl, btr, bbr, bbl, btl, btr};
}

iron::WorldMesh buildUnitBeam(Vec3 col) {
    iron::WorldMesh m;
    const int segs = 6;
    for (int i = 0; i < segs; ++i) {
        float a0 = i * (2.f * iron::pi / segs);
        float a1 = (i + 1) * (2.f * iron::pi / segs);
        Vec3 p0{std::cos(a0), std::sin(a0), 0.f};
        Vec3 p1{std::cos(a1), std::sin(a1), 0.f};
        Vec3 q0{std::cos(a0), std::sin(a0), 1.f};
        Vec3 q1{std::cos(a1), std::sin(a1), 1.f};
        m.push_back({p0, col, 0, 0, 0, 0});
        m.push_back({p1, col, 0, 0, 0, 0});
        m.push_back({q1, col, 0, 0, 0, 0});
        m.push_back({p0, col, 0, 0, 0, 0});
        m.push_back({q1, col, 0, 0, 0, 0});
        m.push_back({q0, col, 0, 0, 0, 0});
    }
    return m;
}

iron::WorldMesh buildReticleDot(Vec3 col) {
    iron::WorldMesh m;
    const int segs = 12;
    for (int i = 0; i < segs; ++i) {
        float a0 = i * (2.f * iron::pi / segs);
        float a1 = (i + 1) * (2.f * iron::pi / segs);
        m.push_back({{0, 0, 0.002f}, col, 0, 0, 0, 0});
        m.push_back({{std::cos(a0), std::sin(a0), 0.002f}, col, 0, 0, 0, 0});
        m.push_back({{std::cos(a1), std::sin(a1), 0.002f}, col, 0, 0, 0, 0});
    }
    return m;
}

std::string formatTime(float seconds) {
    int total = std::max(0, static_cast<int>(seconds));
    int mins = total / 60;
    int secs = total % 60;
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%02d:%02d", mins, secs);
    return buf;
}

} // namespace

void canvasText(std::vector<uint8_t>& rgba, int width, int height, int x, int y, int scale,
                const std::string& text, uint8_t r, uint8_t g, uint8_t b, uint8_t a, bool center) {
    drawText(rgba, width, height, x, y, scale, text, Color4{r, g, b, a}, center);
}

void VrMenuLogic::open(const XrPlayer& player) {
    open_ = true;
    page_ = Page::Main;
    hoveredIndex_ = -1;
    pointerHit_ = false;
    dirty_ = true;

    // Place panel 0.85 m in front of player's eyes, facing horizontal head yaw.
    Vec3 fwd = matFwd(player.head);
    float hz = std::hypot(fwd.x, fwd.z);
    Vec3 flatFwd = hz > 0.05f ? Vec3{fwd.x / hz, 0.f, fwd.z / hz} : Vec3{0.f, 0.f, -1.f};
    Vec3 center = player.eye + flatFwd * 0.85f + Vec3{0.f, -0.04f, 0.f};
    // Panel +Z faces BACK toward player (-flatFwd).
    Vec3 z = flatFwd * -1.f;
    Vec3 x = iron::unit(iron::cross(Vec3{0, 1, 0}, z));
    Vec3 y = iron::cross(z, x);
    panelPose_ = {x.x, x.y, x.z, 0,
                  y.x, y.y, y.z, 0,
                  z.x, z.y, z.z, 0,
                  center.x, center.y, center.z, 1};
}

void VrMenuLogic::close() {
    open_ = false;
    hoveredIndex_ = -1;
    pointerHit_ = false;
}

void VrMenuLogic::toggle(const XrPlayer& player) {
    if (open_) close();
    else open(player);
}

void VrMenuLogic::setStatus(const std::string& msg, float durationSec) {
    statusMsg_ = msg;
    statusTimer_ = durationSec;
    dirty_ = true;
}

std::vector<VrMenuLogic::Button> VrMenuLogic::buttonsFor(const VrMenuStats& stats) const {
    if (page_ == Page::Stats) {
        return {
            {0.18f, 0.86f, 0.82f, 0.94f, "BACK TO MENU", MenuAction::None, false, true, true, false, false}
        };
    }
    return {
        {0.08f, 0.12f, 0.92f, 0.19f, stats.inLodge ? "RESUME LODGE" : "RESUME HUNT", MenuAction::Resume, false, false, true, false, false},
        {0.08f, 0.205f, 0.92f, 0.275f, "PLAYER STATISTICS", MenuAction::None, true, false, true, false, false},
        {0.08f, 0.29f, 0.48f, 0.36f, "SAVE GAME", MenuAction::Save, false, false, !stats.inLodge, false, false},
        {0.52f, 0.29f, 0.92f, 0.36f, "LOAD GAME", MenuAction::Load, false, false, stats.saveAvailable, false, false},
        {0.08f, 0.51f, 0.92f, 0.58f, "RETURN TO LODGE", MenuAction::ReturnToLodge, false, false, !stats.inLodge, false, false},
        {0.08f, 0.595f, 0.48f, 0.665f, stats.smoothTurn ? "TURN: SMOOTH" : "TURN: SNAP", MenuAction::ToggleTurnMode, false, false, true, stats.smoothTurn, false},
        {0.52f, 0.595f, 0.92f, 0.665f, stats.leftHanded ? "HAND: LEFT" : "HAND: RIGHT", MenuAction::ToggleHandedness, false, false, true, stats.leftHanded, false},
        {0.08f, 0.68f, 0.92f, 0.75f, "CALIBRATE HGT", MenuAction::RecalibrateHeight, false, false, true, false, false},
        {0.08f, 0.765f, 0.92f, 0.845f, "QUIT GAME", MenuAction::Quit, false, false, true, false, true}
    };
}

MenuAction VrMenuLogic::update(const XrPlayer& player, const XrControls& controls,
                               const VrMenuStats& stats, float dt) {
    if (statusTimer_ > 0.f) {
        statusTimer_ = std::max(0.f, statusTimer_ - dt);
        if (statusTimer_ <= 0.f && !statusMsg_.empty()) {
            statusMsg_.clear();
            dirty_ = true;
        }
    }
    if (!open_) return MenuAction::None;

    int totalHarvests = stats.harvestsBySpecies[0] + stats.harvestsBySpecies[1]
                      + stats.harvestsBySpecies[2] + stats.harvestsBySpecies[3]
                      + stats.harvestsBySpecies[4] + stats.harvestsBySpecies[5];
    if (stats.equippedWeapon != lastEquipped_ || stats.totalAmmoRemaining != lastAmmoRemaining_ ||
        stats.saveAvailable != lastSaveAvail_ || stats.smoothTurn != lastSmoothTurn_ ||
        stats.leftHanded != lastLeftHanded_ || stats.inLodge != lastInLodge_ ||
        stats.activeAmmoLabel != lastAmmoLabel_ || stats.weaponLabel != lastWeaponLabel_ ||
        stats.questStatus != lastQuestStatus_ || stats.shotsFired != lastShots_ ||
        stats.tracksInspected != lastTracks_ || totalHarvests != lastHarvests_ ||
        stats.huntScore != lastHuntScore_ || stats.careerScore != lastCareerScore_ ||
        stats.unrecoveredWounded != lastUnrecovered_) {
        lastEquipped_ = stats.equippedWeapon;
        lastAmmoRemaining_ = stats.totalAmmoRemaining;
        lastSaveAvail_ = stats.saveAvailable;
        lastSmoothTurn_ = stats.smoothTurn;
        lastLeftHanded_ = stats.leftHanded;
        lastInLodge_ = stats.inLodge;
        lastAmmoLabel_ = stats.activeAmmoLabel;
        lastWeaponLabel_ = stats.weaponLabel;
        lastQuestStatus_ = stats.questStatus;
        lastShots_ = stats.shotsFired;
        lastTracks_ = stats.tracksInspected;
        lastHarvests_ = totalHarvests;
        lastHuntScore_ = stats.huntScore;
        lastCareerScore_ = stats.careerScore;
        lastUnrecovered_ = stats.unrecoveredWounded;
        dirty_ = true;
    }

    int prevHovered = hoveredIndex_;
    hoveredIndex_ = -1;
    pointerHit_ = false;

    // Prefer dominant hand aim ray (left when leftHanded, right when right-handed); fall back to offhand.
    const int dom = stats.leftHanded ? 0 : 1;
    const int off = 1 - dom;
    int ptrHand = player.hands[dom].valid ? dom : (player.hands[off].valid ? off : -1);
    if (ptrHand >= 0) {
        const auto& aim = player.hands[ptrHand].aim;
        Vec3 rayO = matPos(aim);
        Vec3 rayD = iron::unit(matFwd(aim));
        pointerOrigin_ = rayO;
        pointerEnd_ = rayO + rayD * 1.4f;

        auto invPanel = avp::inverseRigid(panelPose_);
        auto loA = avp::point(invPanel, {rayO.x, rayO.y, rayO.z});
        auto loB = avp::point(invPanel, {rayO.x + rayD.x, rayO.y + rayD.y, rayO.z + rayD.z});
        Vec3 localO{loA[0], loA[1], loA[2]};
        Vec3 localD{loB[0] - loA[0], loB[1] - loA[1], loB[2] - loA[2]};
        if (std::abs(localD.z) > 1e-5f) {
            float t = -localO.z / localD.z;
            if (t >= 0.05f && t <= 3.0f) {
                Vec3 hitLocal = localO + localD * t;
                float u = hitLocal.x / PanelWidthM + 0.5f;
                float v = 0.5f - hitLocal.y / PanelHeightM;
                if (u >= 0.f && u <= 1.f && v >= 0.f && v <= 1.f) {
                    pointerHit_ = true;
                    pointerEnd_ = rayO + rayD * t;
                    auto btns = buttonsFor(stats);
                    for (int i = 0; i < static_cast<int>(btns.size()); ++i) {
                        const auto& b = btns[i];
                        if (b.enabled && u >= b.x0 && u <= b.x1 && v >= b.y0 && v <= b.y1) {
                            hoveredIndex_ = i;
                            break;
                        }
                    }
                }
            }
        }
    }

    if (hoveredIndex_ != prevHovered) dirty_ = true;

    bool click = (ptrHand >= 0 && controls.hand[ptrHand].triggerPressed) || controls.fire;
    if (click && hoveredIndex_ >= 0) {
        auto btns = buttonsFor(stats);
        if (hoveredIndex_ < static_cast<int>(btns.size())) {
            const auto& b = btns[hoveredIndex_];
            if (b.isStatsNav) {
                page_ = Page::Stats;
                hoveredIndex_ = -1;
                dirty_ = true;
                return MenuAction::None;
            }
            if (b.isBackNav) {
                page_ = Page::Main;
                hoveredIndex_ = -1;
                dirty_ = true;
                return MenuAction::None;
            }
            if (b.action == MenuAction::Resume) {
                close();
            }
            return b.action;
        }
    }
    return MenuAction::None;
}

bool VrMenuLogic::rasterizeIfDirty(const VrMenuStats& stats, std::vector<uint8_t>& rgba) {
    if (!dirty_ && rgba.size() == static_cast<std::size_t>(TexWidth * TexHeight * 4)) {
        return false;
    }
    dirty_ = false;
    rgba.resize(static_cast<std::size_t>(TexWidth * TexHeight * 4));

    const Color4 bg{18, 26, 22, 165};
    const Color4 headerBg{28, 40, 33, 195};
    const Color4 border{196, 162, 96, 240};
    const Color4 titleCol{238, 222, 184, 250};
    const Color4 subCol{178, 190, 174, 225};
    const Color4 btnBg{34, 48, 40, 190};
    const Color4 btnHover{76, 102, 72, 235};
    const Color4 btnActive{56, 78, 52, 220};
    const Color4 btnDanger{78, 30, 28, 200};
    const Color4 btnDangerHover{126, 44, 38, 240};
    const Color4 btnDisabled{26, 32, 29, 130};
    const Color4 textCol{240, 244, 236, 250};
    const Color4 textDim{124, 136, 128, 170};
    const Color4 accent{240, 192, 92, 255};

    fillRect(rgba, TexWidth, TexHeight, 0, 0, TexWidth, TexHeight, bg);
    fillRect(rgba, TexWidth, TexHeight, 8, 8, TexWidth - 8, 70, headerBg);
    strokeRect(rgba, TexWidth, TexHeight, 4, 4, TexWidth - 4, TexHeight - 4, 4, border);
    strokeRect(rgba, TexWidth, TexHeight, 10, 70, TexWidth - 10, 73, 2, border);

    if (page_ == Page::Main) {
        drawText(rgba, TexWidth, TexHeight, TexWidth / 2, 24, 3, "ALDER BECK RESERVE", titleCol, true);
        // Active hunt status card: quest objective / free roam + single-weapon loadout & rounds left.
        fillRect(rgba, TexWidth, TexHeight, 40, 242, TexWidth - 40, 314, headerBg);
        strokeRect(rgba, TexWidth, TexHeight, 40, 242, TexWidth - 40, 314, 2, border);
        std::string qLine = stats.questStatus.empty() ? "FREE ROAM" : stats.questStatus;
        if (qLine.size() > 34) qLine.resize(34);
        Color4 qCol = qLine.find("COMPLETE") != std::string::npos
            ? Color4{126, 232, 138, 255} : accent;
        drawText(rgba, TexWidth, TexHeight, TexWidth / 2, 250, 2, qLine, qCol, true);
        std::string wLine = stats.weaponLabel.empty() ? "FIELD FIREARM" : stats.weaponLabel;
        if (wLine.size() > 34) wLine.resize(34);
        drawText(rgba, TexWidth, TexHeight, TexWidth / 2, 272, 2, wLine, textCol, true);
        char ammoBuf[64];
        if (!stats.activeAmmoLabel.empty()) {
            std::snprintf(ammoBuf, sizeof(ammoBuf), "%s  (%d RDS LEFT)",
                          stats.activeAmmoLabel.c_str(), std::max(0, stats.totalAmmoRemaining));
        } else {
            std::snprintf(ammoBuf, sizeof(ammoBuf), "%d RDS LEFT", std::max(0, stats.totalAmmoRemaining));
        }
        std::string ammoLine(ammoBuf);
        if (ammoLine.size() > 34) ammoLine.resize(34);
        Color4 ammoCol = stats.totalAmmoRemaining <= 3 ? Color4{245, 102, 82, 255} : subCol;
        drawText(rgba, TexWidth, TexHeight, TexWidth / 2, 294, 2, ammoLine, ammoCol, true);
    } else {
        drawText(rgba, TexWidth, TexHeight, TexWidth / 2, 24, 3, "HUNTER STATISTICS", titleCol, true);

        const Color4 scoreGood{126, 232, 138, 255};
        const Color4 scoreWarn{245, 102, 82, 255};
        fillRect(rgba, TexWidth, TexHeight, 22, 76, TexWidth - 22, 150, headerBg);
        strokeRect(rgba, TexWidth, TexHeight, 22, 76, TexWidth - 22, 150, 2, border);

        const std::string grade = stats.ethicalGrade.empty() ? "UNRATED" : stats.ethicalGrade;
        Color4 scoreCol = subCol;
        if (stats.huntScore < 0 || grade == "RECKLESS") scoreCol = scoreWarn;
        else if (grade == "MASTER" || grade == "ETHICAL") scoreCol = scoreGood;
        else if (grade == "FAIR") scoreCol = accent;

        char line[96];
        {
            const int pts = std::max(0, stats.careerScore);
            const char* rName = hunterRankName(pts);
            const int delta = pointsToNextRank(pts);
            std::snprintf(line, sizeof(line), "RANK: %s (%d PTS)", rName ? rName : "NOVICE", pts);
            drawText(rgba, TexWidth, TexHeight, 32, 82, 2, line, accent, false);
            char nextBuf[32];
            if (delta > 0) {
                std::snprintf(nextBuf, sizeof(nextBuf), "NEXT:+%d", delta);
            } else {
                std::snprintf(nextBuf, sizeof(nextBuf), "MAX RANK");
            }
            std::string nextStr(nextBuf);
            int nx = (TexWidth - 30) - static_cast<int>(nextStr.size()) * 12;
            drawText(rgba, TexWidth, TexHeight, nx, 82, 2, nextStr,
                     delta == 0 ? scoreGood : subCol, false);
        }

        drawText(rgba, TexWidth, TexHeight, 32, 106, 2, "HUNT SCORE:", subCol, false);
        if (stats.huntScore == 0) {
            std::snprintf(line, sizeof(line), "0  %s", grade.c_str());
        } else {
            std::snprintf(line, sizeof(line), "%+d  %s", stats.huntScore, grade.c_str());
        }
        drawText(rgba, TexWidth, TexHeight, 186, 106, 2, line, scoreCol, false);

        std::snprintf(line, sizeof(line), "1-SHOT:%d  MULTI:%d", stats.cleanKills, stats.multiShotKills);
        drawText(rgba, TexWidth, TexHeight, 32, 129, 2, line, textCol, false);
        std::snprintf(line, sizeof(line), "UNREC:%d", stats.unrecoveredWounded);
        drawText(rgba, TexWidth, TexHeight, 336, 129, 2, line,
                 stats.unrecoveredWounded > 0 ? scoreWarn : textCol, false);

        float acc = stats.shotsFired > 0
            ? (100.f * static_cast<float>(stats.shotsHit) / static_cast<float>(stats.shotsFired))
            : 0.f;
        int y = 158;
        auto row = [&](const char* k, const std::string& v, Color4 vc = Color4{240, 244, 236, 250}) {
            drawText(rgba, TexWidth, TexHeight, 28, y, 2, k, subCol, false);
            drawText(rgba, TexWidth, TexHeight, 320, y, 2, v, vc, false);
            y += 22;
        };

        std::snprintf(line, sizeof(line), "%d / %d (%.0f%%)", stats.shotsHit, stats.shotsFired, acc);
        row("HITS / SHOTS:", line, accent);
        std::snprintf(line, sizeof(line), "%d / %d", stats.vitalHits, stats.instantKills);
        row("VITALS / INSTANT:", line);
        std::snprintf(line, sizeof(line), "%.1f M", stats.longestKillM);
        row("LONGEST KILL:", line);

        y += 4;
        drawText(rgba, TexWidth, TexHeight, 28, y, 2, "HARVESTS", accent, false);
        y += 20;
        std::snprintf(line, sizeof(line), "STAG:%d  DOE:%d", stats.harvestsBySpecies[0], stats.harvestsBySpecies[1]);
        drawText(rgba, TexWidth, TexHeight, 36, y, 2, line, textCol, false);
        y += 20;
        std::snprintf(line, sizeof(line), "BOAR:%d  RABBIT:%d", stats.harvestsBySpecies[2], stats.harvestsBySpecies[3]);
        drawText(rgba, TexWidth, TexHeight, 36, y, 2, line, textCol, false);
        y += 20;
        if (stats.harvestsBySpecies[5] > 0) {
            std::snprintf(line, sizeof(line), "FOX:%d  BEAR:%d",
                          stats.harvestsBySpecies[4], stats.harvestsBySpecies[5]);
        } else {
            std::snprintf(line, sizeof(line), "FOX:%d", stats.harvestsBySpecies[4]);
        }
        drawText(rgba, TexWidth, TexHeight, 36, y, 2, line, textCol, false);

        y += 24;
        drawText(rgba, TexWidth, TexHeight, 28, y, 2, "ORGAN HITS", accent, false);
        y += 20;
        std::snprintf(line, sizeof(line), "CNS:%d  HEART:%d  LUNG:%d",
                      stats.organBrain + stats.organSpine, stats.organHeart, stats.organLungs);
        drawText(rgba, TexWidth, TexHeight, 36, y, 2, line, textCol, false);
        y += 20;
        std::snprintf(line, sizeof(line), "LIVER:%d GUT:%d BONE:%d",
                      stats.organLiver, stats.organGut, stats.organBone);
        drawText(rgba, TexWidth, TexHeight, 36, y, 2, line, textCol, false);

        y += 24;
        std::snprintf(line, sizeof(line), "%.0f M", stats.distanceWalkedM);
        row("DISTANCE WALKED:", line);
        row("TRACKS INSPECTED:", std::to_string(stats.tracksInspected));
        row("TIME IN RESERVE:", formatTime(stats.timePlayedSec));

        y += 4;
        drawText(rgba, TexWidth, TexHeight, 28, y, 2, "LAST TRACK:", accent, false);
        y += 20;
        std::string clue = stats.lastTrackClue.empty() ? "NONE INSPECTED" : stats.lastTrackClue;
        if (clue.size() > 36) clue.resize(36);
        drawText(rgba, TexWidth, TexHeight, 28, y, 2, clue, textCol, false);
    }

    auto btns = buttonsFor(stats);
    for (int i = 0; i < static_cast<int>(btns.size()); ++i) {
        const auto& b = btns[i];
        int x0 = static_cast<int>(b.x0 * TexWidth);
        int y0 = static_cast<int>(b.y0 * TexHeight);
        int x1 = static_cast<int>(b.x1 * TexWidth);
        int y1 = static_cast<int>(b.y1 * TexHeight);
        bool hov = (i == hoveredIndex_);
        Color4 fill = !b.enabled ? btnDisabled
            : b.danger ? (hov ? btnDangerHover : btnDanger)
            : hov ? btnHover
            : b.activeHighlight ? btnActive
            : btnBg;
        Color4 edge = hov ? accent : (b.activeHighlight ? accent : border);
        fillRect(rgba, TexWidth, TexHeight, x0, y0, x1, y1, fill);
        strokeRect(rgba, TexWidth, TexHeight, x0, y0, x1, y1, hov ? 4 : 2, edge);
        int scale = (x1 - x0) < 220 ? 2 : 3;
        int ty = (y0 + y1) / 2 - (7 * scale) / 2;
        drawText(rgba, TexWidth, TexHeight, (x0 + x1) / 2, ty, scale, b.label,
                 b.enabled ? textCol : textDim, true);
    }

    if (page_ == Page::Main) {
        std::string banner = !statusMsg_.empty() ? statusMsg_
            : (!stats.statusBanner.empty() ? stats.statusBanner : "AIM + TRIGGER TO SELECT");
        drawText(rgba, TexWidth, TexHeight, TexWidth / 2, 566, 2, banner,
                 !statusMsg_.empty() ? accent : subCol, true);
    }
    return true;
}

VrMenu::VrMenu(iron::MeshRenderer& renderer) : renderer_(renderer) {
    panelMesh_ = renderer_.upload(buildPanelQuad(VrMenuLogic::PanelWidthM, VrMenuLogic::PanelHeightM));
    beamMesh_ = renderer_.upload(buildUnitBeam({0.95f, 0.78f, 0.34f}));
    dotMesh_ = renderer_.upload(buildReticleDot({1.0f, 0.92f, 0.55f}));

    glGenTextures(1, &texture_);
    glBindTexture(GL_TEXTURE_2D, texture_);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    pixels_.assign(static_cast<std::size_t>(VrMenuLogic::TexWidth * VrMenuLogic::TexHeight * 4), 0);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, VrMenuLogic::TexWidth, VrMenuLogic::TexHeight,
                 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels_.data());
}

VrMenu::~VrMenu() {
    renderer_.release(panelMesh_);
    renderer_.release(beamMesh_);
    renderer_.release(dotMesh_);
    if (texture_) glDeleteTextures(1, &texture_);
}

MenuAction VrMenu::update(const XrPlayer& player, const XrControls& controls,
                          const VrMenuStats& stats, float dt) {
    MenuAction action = logic_.update(player, controls, stats, dt);
    if (logic_.isOpen() && logic_.rasterizeIfDirty(stats, pixels_)) {
        glBindTexture(GL_TEXTURE_2D, texture_);
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, VrMenuLogic::TexWidth, VrMenuLogic::TexHeight,
                        GL_RGBA, GL_UNSIGNED_BYTE, pixels_.data());
    }
    return action;
}

void VrMenu::draw(iron::MeshFrame frame) const {
    if (!logic_.isOpen()) return;
    auto panelFrame = frame;
    panelFrame.pose = logic_.panelPose();
    panelFrame.atlas = texture_;
    panelFrame.psxAtlas = 0;
    panelFrame.fogDensity = 0.f;
    panelFrame.tint = {1.f, 1.f, 1.f};
    panelFrame.gain = 1.f;
    renderer_.draw(panelMesh_, panelFrame);

    // Draw 3D laser pointer beam from right hand aim pose.
    auto beamFrame = frame;
    beamFrame.atlas = 0;
    beamFrame.psxAtlas = 0;
    beamFrame.fogDensity = 0.f;
    beamFrame.tint = {1.f, 1.f, 1.f};
    beamFrame.gain = 1.4f;
    beamFrame.pose = makeBeamPose(logic_.pointerOrigin(), logic_.pointerEnd(), 0.0028f);
    renderer_.draw(beamMesh_, beamFrame);

    if (logic_.pointerHit()) {
        auto dotFrame = beamFrame;
        auto pose = logic_.panelPose();
        Vec3 end = logic_.pointerEnd();
        pose[12] = end.x;
        pose[13] = end.y;
        pose[14] = end.z;
        dotFrame.pose = avp::multiply(pose, avp::scaling(0.011f, 0.011f, 1.f));
        renderer_.draw(dotMesh_, dotFrame);
    }
}

bool testVrMenu() {
    VrMenuLogic menu;
    XrPlayer player{};
    player.headValid = true;
    player.eye = {0.f, 1.6f, 0.f};
    player.head = avp::translation(0.f, 1.6f, 0.f); // looking along -Z
    player.hands[1].valid = true;

    VrMenuStats stats{};
    stats.shotsFired = 10;
    stats.shotsHit = 7;
    stats.vitalHits = 5;
    stats.huntScore = 235;
    stats.careerScore = 1120;
    stats.cleanKills = 3;
    stats.ethicalKills = 3;
    stats.multiShotKills = 1;
    stats.unrecoveredWounded = 0;
    stats.ethicalGrade = "MASTER";
    stats.harvestsBySpecies = {2, 1, 1, 3, 1, 0};
    stats.saveAvailable = true;
    stats.equippedWeapon = 0;
    stats.weaponLabel = "LEVER .30-30";
    stats.questStatus = "QUEST: RABBIT 1/2";
    stats.totalAmmoRemaining = 14;
    stats.activeAmmoLabel = ".30-30 150GR FN";
    stats.lastTrackClue = "STAG DROPPINGS FRESH";

    menu.open(player);
    if (!menu.isOpen()) return false;

    std::vector<uint8_t> mainPixels;
    if (!menu.rasterizeIfDirty(stats, mainPixels)) return false;
    if (mainPixels.size() != static_cast<std::size_t>(VrMenuLogic::TexWidth * VrMenuLogic::TexHeight * 4))
        return false;

    auto aimAtUv = [&](float u, float v, bool click) {
        float lx = (u - 0.5f) * VrMenuLogic::PanelWidthM;
        float ly = (0.5f - v) * VrMenuLogic::PanelHeightM;
        auto p = avp::point(menu.panelPose(), {lx, ly, 0.f});
        Vec3 target{p[0], p[1], p[2]};
        Vec3 origin{0.15f, 1.45f, -0.20f};
        Vec3 fwd = iron::unit(target - origin);
        Vec3 z = fwd * -1.f;
        Vec3 x = iron::unit(iron::cross(Vec3{0, 1, 0}, z));
        Vec3 y = iron::cross(z, x);
        player.hands[1].aim = {x.x, x.y, x.z, 0,
                               y.x, y.y, y.z, 0,
                               z.x, z.y, z.z, 0,
                               origin.x, origin.y, origin.z, 1};
        XrControls ctrl{};
        ctrl.hand[1].triggerPressed = click;
        return menu.update(player, ctrl, stats, 0.016f);
    };

    // Aim at SAVE GAME (u=0.28, v=0.325)
    if (aimAtUv(0.28f, 0.325f, false) != MenuAction::None || !menu.pointerHit() || menu.hoveredIndex() != 2)
        return false;
    if (aimAtUv(0.28f, 0.325f, true) != MenuAction::Save) return false;

    // Aim at RETURN TO LODGE (u=0.50, v=0.545)
    if (aimAtUv(0.50f, 0.545f, true) != MenuAction::ReturnToLodge) return false;

    // Aim at TURN: SMOOTH / SNAP toggle (u=0.28, v=0.63)
    if (aimAtUv(0.28f, 0.63f, true) != MenuAction::ToggleTurnMode) return false;
    // Aim at HAND: RIGHT / LEFT toggle (u=0.72, v=0.63)
    if (aimAtUv(0.72f, 0.63f, true) != MenuAction::ToggleHandedness) return false;
    stats.smoothTurn = false;
    stats.leftHanded = true;
    player.hands[0].valid = true;
    player.hands[0].aim = player.hands[1].aim;
    std::vector<uint8_t> snapPixels;
    if (!menu.rasterizeIfDirty(stats, snapPixels)) return false;
    if (snapPixels == mainPixels) return false;
    stats.leftHanded = false;

    // Navigate to Statistics page (u=0.50, v=0.24)
    if (aimAtUv(0.50f, 0.24f, true) != MenuAction::None || menu.page() != VrMenuLogic::Page::Stats)
        return false;
    std::vector<uint8_t> statsPixels;
    if (!menu.rasterizeIfDirty(stats, statsPixels) || statsPixels == mainPixels) return false;
    // Updating ethical hunt score / unrecovered wounded count must re-rasterize the stats page.
    stats.huntScore = -75;
    stats.unrecoveredWounded = 1;
    stats.ethicalGrade = "RECKLESS";
    aimAtUv(0.50f, 0.50f, false);
    std::vector<uint8_t> penaltyPixels;
    if (!menu.rasterizeIfDirty(stats, penaltyPixels) || penaltyPixels == statsPixels) return false;

    // Harvesting a Bear reveals BEAR count on the stats page and triggers re-rasterization.
    stats.harvestsBySpecies[5] = 1;
    aimAtUv(0.50f, 0.50f, false);
    std::vector<uint8_t> bearPixels;
    if (!menu.rasterizeIfDirty(stats, bearPixels) || bearPixels == penaltyPixels) return false;

    // Advancing careerScore to Master rank re-rasterizes the stats page header card.
    stats.careerScore = kMasterRankPoints;
    aimAtUv(0.50f, 0.50f, false);
    std::vector<uint8_t> masterPixels;
    if (!menu.rasterizeIfDirty(stats, masterPixels) || masterPixels == bearPixels) return false;

    // Navigate back to Main (u=0.50, v=0.90)
    if (aimAtUv(0.50f, 0.90f, true) != MenuAction::None || menu.page() != VrMenuLogic::Page::Main)
        return false;

    // Aim at QUIT GAME (u=0.50, v=0.805)
    if (aimAtUv(0.50f, 0.805f, true) != MenuAction::Quit) return false;

    // Inside Hunting Lodge: SAVE GAME and RETURN TO LODGE are disabled, while LOAD GAME stays enabled.
    stats.inLodge = true;
    if (aimAtUv(0.28f, 0.325f, true) != MenuAction::None) return false;
    if (aimAtUv(0.50f, 0.545f, true) != MenuAction::None) return false;
    if (aimAtUv(0.72f, 0.325f, true) != MenuAction::Load) return false;
    stats.inLodge = false;

    // Aim at RESUME (u=0.50, v=0.155) -> closes menu
    if (aimAtUv(0.50f, 0.155f, true) != MenuAction::Resume || menu.isOpen()) return false;

    return true;
}

} // namespace reserve
