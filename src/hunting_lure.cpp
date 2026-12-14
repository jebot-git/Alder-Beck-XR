#include "hunting_lure.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace reserve {
using iron::Vec3;

namespace {

Vec3 normalizeSafe(Vec3 v, Vec3 fallback = {0.f, 1.f, 0.f}) {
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

Vec3 handPosOf(const HandInput& h) {
    if (iron::length(h.pos) > 1e-5f) return h.pos;
    return {h.pose[12], h.pose[13], h.pose[14]};
}

Vec3 headPosOf(const LureInput& in) {
    if (iron::length(in.headPos) > 1e-5f) return in.headPos;
    return {in.head[12], in.head[13], in.head[14]};
}

Vec3 headFwdOf(const LureInput& in) {
    Vec3 fromMat{-in.head[8], -in.head[9], -in.head[10]};
    if (iron::length(fromMat) > 1e-4f) {
        const bool matIsIdentityRot =
            std::abs(in.head[0] - 1.f) < 1e-4f && std::abs(in.head[5] - 1.f) < 1e-4f &&
            std::abs(in.head[10] - 1.f) < 1e-4f && std::abs(in.head[8]) < 1e-4f;
        if (!matIsIdentityRot) return normalizeSafe(fromMat, {0.f, 0.f, -1.f});
    }
    return normalizeSafe(in.headForward, {0.f, 0.f, -1.f});
}

Vec3 pointOf(const avp::Matrix& m, Vec3 local) {
    auto p = avp::point(m, {local.x, local.y, local.z});
    return {p[0], p[1], p[2]};
}

// Gouraud-lit procedural mesh helpers (matching binoculars.cpp & weapon_art.cpp).
void pushTri(iron::WorldMesh& m, Vec3 a, Vec3 b, Vec3 c, Vec3 baseColor) {
    Vec3 n = normalizeSafe(iron::cross(b - a, c - a), {0.f, 1.f, 0.f});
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
                    Vec3 cap0Col = {-1.f, 0.f, 0.f}, Vec3 cap1Col = {-1.f, 0.f, 0.f}) {
    Vec3 c0 = cap0Col.x >= 0.f ? cap0Col : color;
    Vec3 c1 = cap1Col.x >= 0.f ? cap1Col : color;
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
        if (cap0 && r0 > 1e-5f) pushTri(m, offset + Vec3{0.f, 0.f, z0}, p01, p00, c0);
        if (cap1 && r1 > 1e-5f) pushTri(m, offset + Vec3{0.f, 0.f, z1}, p10, p11, c1);
    }
}

} // namespace

// --- Shared Gouraud 3D Lure Meshes ---

iron::WorldMesh buildDeerLureMesh() {
    // Slender turned-walnut & polished gold-brass deer reed call (~13.0 cm long):
    //   +Z (+0.058 m) = tapered dark mouthpiece tip
    //   -Z (-0.072 m) = gently flared walnut acoustic bell (Ø 4.8 cm)
    iron::WorldMesh m;
    constexpr int segs = 16;
    constexpr Vec3 walnutWarm{0.48f, 0.30f, 0.15f};
    constexpr Vec3 walnutRich{0.38f, 0.23f, 0.12f};
    constexpr Vec3 walnutDark{0.26f, 0.16f, 0.09f};
    constexpr Vec3 brassGold{0.84f, 0.68f, 0.26f};
    constexpr Vec3 goldInlay{0.92f, 0.74f, 0.24f};
    constexpr Vec3 ebonyBore{0.06f, 0.05f, 0.05f};
    constexpr Vec3 leather{0.24f, 0.15f, 0.09f};

    // Dark tapered mouthpiece tip (+0.044 -> +0.058) & warm walnut neck (+0.012 -> +0.044)
    appendFrustumZ(m, {}, 0.044f, 0.058f, 0.0098f, 0.0076f, segs, walnutDark, false, true, walnutDark, ebonyBore);
    appendFrustumZ(m, {}, 0.012f, 0.044f, 0.0132f, 0.0098f, segs, walnutWarm, false, false);

    // Polished gold-brass upper band (+0.005 -> +0.012)
    appendFrustumZ(m, {}, 0.005f, 0.012f, 0.0140f, 0.0140f, segs, brassGold, true, true);

    // Slender turned-walnut waist with recessed gold tuning ring (-0.022 -> +0.005)
    appendFrustumZ(m, {}, -0.004f,  0.005f, 0.0122f, 0.0134f, segs, walnutRich, false, false);
    appendFrustumZ(m, {}, -0.011f, -0.004f, 0.0134f, 0.0134f, segs, goldInlay,  true,  true);
    appendFrustumZ(m, {}, -0.022f, -0.011f, 0.0142f, 0.0122f, segs, walnutWarm, false, false);

    // Gracefully flared walnut bell (-0.066 -> -0.022)
    appendFrustumZ(m, {}, -0.046f, -0.022f, 0.0182f, 0.0142f, segs, walnutWarm, false, false);
    appendFrustumZ(m, {}, -0.066f, -0.046f, 0.0234f, 0.0182f, segs, walnutRich, false, false);

    // Gold-brass bell rim ferrule (-0.072 -> -0.066) with recessed dark reed chamber
    appendFrustumZ(m, {}, -0.072f, -0.066f, 0.0242f, 0.0238f, segs, brassGold, true, true, ebonyBore, brassGold);

    // Leather belt-clip loop + brass swivel ring on upper rear neck (+Y, +Z)
    appendBox(m, {-0.0032f, 0.011f, 0.017f}, {0.0032f, 0.024f, 0.027f}, leather);
    appendBox(m, {-0.0042f, 0.021f, 0.019f}, {0.0042f, 0.029f, 0.025f}, brassGold);
    return m;
}

iron::WorldMesh buildBoarLureMesh() {
    // Wider, chunkier corrugated dark-oak & buffalo-horn guttural boar grunter tube (~16.0 cm long):
    //   +Z (+0.066 m) = stout dark-oak mouthpiece
    //   mid (+0.014 -> -0.044 m) = 4 corrugated bellows resonance ribs
    //   -Z (-0.094 m) = wide flared dark-horn acoustic bell (Ø 6.4 cm) + russet copper ferrule
    iron::WorldMesh m;
    constexpr int segs = 16;
    constexpr Vec3 oakDark{0.21f, 0.14f, 0.10f};
    constexpr Vec3 oakSmoked{0.28f, 0.19f, 0.13f};
    constexpr Vec3 bellowsRib{0.15f, 0.14f, 0.13f};
    constexpr Vec3 bellowsTrough{0.10f, 0.09f, 0.09f};
    constexpr Vec3 hornDark{0.17f, 0.15f, 0.14f};
    constexpr Vec3 hornTip{0.24f, 0.21f, 0.18f};
    constexpr Vec3 copper{0.76f, 0.36f, 0.18f};
    constexpr Vec3 copperDeep{0.62f, 0.27f, 0.13f};
    constexpr Vec3 ebonyBore{0.05f, 0.05f, 0.05f};
    constexpr Vec3 leather{0.20f, 0.12f, 0.08f};

    // Stout dark-oak mouthpiece (+0.022 -> +0.066)
    appendFrustumZ(m, {}, 0.050f, 0.066f, 0.0128f, 0.0102f, segs, oakDark,   false, true, oakDark, ebonyBore);
    appendFrustumZ(m, {}, 0.022f, 0.050f, 0.0168f, 0.0128f, segs, oakSmoked, false, false);

    // Wide hammered russet-copper collar band (+0.012 -> +0.022)
    appendFrustumZ(m, {}, 0.012f, 0.022f, 0.0184f, 0.0180f, segs, copper, true, true);

    // 4 bold corrugated accordion bellows ribs (-0.044 -> +0.012) for unmistakable boar-grunter silhouette
    float zCur = 0.012f;
    constexpr float ribPitch = 0.014f;
    for (int r = 0; r < 4; ++r) {
        float zMid = zCur - ribPitch * 0.5f;
        float zNext = zCur - ribPitch;
        float rOuter = 0.0218f + float(r) * 0.0005f;
        float rInner = 0.0166f + float(r) * 0.0004f;
        appendFrustumZ(m, {}, zMid,  zCur,  rOuter, rInner, segs, bellowsRib,    false, false);
        appendFrustumZ(m, {}, zNext, zMid,  rInner, rOuter, segs, bellowsTrough, false, false);
        zCur = zNext;
    }

    // Secondary copper reinforcement ring at bell throat (-0.050 -> -0.044)
    appendFrustumZ(m, {}, -0.050f, -0.044f, 0.0205f, 0.0195f, segs, copperDeep, true, true);

    // Wide flared dark buffalo-horn acoustic bell (-0.087 -> -0.050)
    appendFrustumZ(m, {}, -0.069f, -0.050f, 0.0258f, 0.0202f, segs, hornDark, false, false);
    appendFrustumZ(m, {}, -0.087f, -0.069f, 0.0315f, 0.0258f, segs, hornTip,  false, false);

    // Hammered russet-copper bell rim ferrule (-0.094 -> -0.087) with deep dark chamber cap
    appendFrustumZ(m, {}, -0.094f, -0.087f, 0.0324f, 0.0318f, segs, copper, true, true, ebonyBore, copper);

    // Stout leather belt-clip tab + copper lanyard ring on upper rear neck (+Y, +Z)
    appendBox(m, {-0.0038f, 0.014f, 0.024f}, {0.0038f, 0.028f, 0.036f}, leather);
    appendBox(m, {-0.0048f, 0.025f, 0.026f}, {0.0048f, 0.034f, 0.034f}, copper);
    return m;
}

// --- HuntingLureLogic ---

avp::Matrix HuntingLureLogic::stowedPoseFor(const avp::Matrix& head, Vec3 hipAnchor) {
    Vec3 torsoFwd = normalizeSafe({-head[8], 0.f, -head[10]}, {0.f, 0.f, -1.f});
    Vec3 right = normalizeSafe(iron::cross(torsoFwd, {0.f, 1.f, 0.f}), {1.f, 0.f, 0.f});
    Vec3 up = normalizeSafe(iron::cross(right, torsoFwd), {0.f, 1.f, 0.f});
    // Hang naturally downward from the right-hip belt clip so bell points toward thigh.
    auto base = basisMatrix(right, up, torsoFwd * -1.f, hipAnchor);
    return avp::multiply(base, rotX(1.36f));
}

avp::Matrix HuntingLureLogic::heldPoseFor(const HandInput& hand) {
    avp::Matrix grip = hand.pose;
    Vec3 pos = handPosOf(hand);
    grip[12] = pos.x;
    grip[13] = pos.y;
    grip[14] = pos.z;
    // Match binoculars.cpp's verified Quest Pro palm-toward-face grip basis:
    // rotX(-14 deg) cancels natural palm pitch BEFORE trailing rotY(pi) flips +Z <-> -Z,
    // so the tapered mouthpiece (+Z) faces the player's lips and the flared bell (-Z) projects forward.
    static constexpr float kMountPitchRad = -14.f * (iron::pi / 180.f);
    const avp::Matrix localMount = avp::multiply(
        avp::multiply(rotX(kMountPitchRad), translate({0.f, 0.018f, -0.020f})),
        rotY(iron::pi));
    return avp::multiply(grip, localMount);
}

iron::Vec3 HuntingLureLogic::mouthpiecePos() const {
    const float mouthLocalZ = (callMode_ == 1) ? 0.064f : 0.058f;
    return pointOf(modelPose_, {0.f, 0.f, mouthLocalZ});
}

iron::Vec3 HuntingLureLogic::bellPos() const {
    const float bellLocalZ = (callMode_ == 1) ? -0.088f : -0.068f;
    return pointOf(modelPose_, {0.f, 0.f, bellLocalZ});
}

avp::Matrix HuntingLureLogic::worldPose(const avp::Matrix& head,
                                        const HandInput hands[2],
                                        Vec3 hipAnchor) const {
    if (held_ && (heldHand_ == 0 || heldHand_ == 1) && hands[heldHand_].valid) {
        return heldPoseFor(hands[heldHand_]);
    }
    return stowedPoseFor(head, hipAnchor);
}

void HuntingLureLogic::setCallMode(int mode) {
    callMode_ = std::clamp(mode, 0, CallModeCount - 1);
}

void HuntingLureLogic::stow() {
    held_ = false;
    heldHand_ = -1;
    hoverHip_ = false;
    cupped_ = false;
}

void HuntingLureLogic::reset() {
    stow();
    callMode_ = 0;
    blowCooldown_ = 0.f;
    activeInReserve_ = false;
    modelPose_ = avp::identity;
    hipAnchor_ = {};
}

LureOutput HuntingLureLogic::update(const LureInput& in, float dt) {
    LureOutput out{};
    const float clampedDt = std::clamp(dt, 0.f, 0.25f);
    blowCooldown_ = std::max(0.f, blowCooldown_ - clampedDt);

    activeInReserve_ = in.activeInReserve;
    hipAnchor_ = in.hipAnchor;

    if (!in.activeInReserve) {
        stow();
        out.callMode = callMode_;
        return out;
    }

    const Vec3 hPos = headPosOf(in);
    avp::Matrix effectiveHead;
    {
        const Vec3 f = headFwdOf(in);
        Vec3 torsoFwd = normalizeSafe({f.x, 0.f, f.z}, {0.f, 0.f, -1.f});
        Vec3 right = normalizeSafe(iron::cross(torsoFwd, {0.f, 1.f, 0.f}), {1.f, 0.f, 0.f});
        Vec3 up = normalizeSafe(iron::cross(right, torsoFwd), {0.f, 1.f, 0.f});
        effectiveHead = basisMatrix(right, up, torsoFwd * -1.f, hPos);
    }

    // 1. If currently held, enforce release / auto-stow rules first.
    if (held_) {
        const bool validHand = (heldHand_ == 0 || heldHand_ == 1) && in.hands[heldHand_].valid;
        const bool keepHeld = in.focused && in.bothHandsFree && validHand && in.hands[heldHand_].squeezeHeld;
        if (!keepHeld) {
            const int prevHand = (heldHand_ == 0 || heldHand_ == 1) ? heldHand_ : 1;
            if (in.focused) {
                out.haptics.push_back({prevHand, 0.16f, 12});
            }
            held_ = false;
            heldHand_ = -1;
            cupped_ = false;
            hoverHip_ = false;
            modelPose_ = stowedPoseFor(effectiveHead, in.hipAnchor);
            out.held = false;
            out.heldHand = -1;
            out.callMode = callMode_;
            return out;
        }
    }

    // 2. If not held, check literal right-hip holster proximity & strict both-hands-free grab rule.
    if (!held_) {
        int bestHand = -1;
        float bestDist = HipGrabRadiusM + 1.f;
        for (int h = 0; h < 2; ++h) {
            if (!in.hands[h].valid) continue;
            Vec3 hp = handPosOf(in.hands[h]);
            if (hp.y > hPos.y - HipMaxHeadDropM) continue;
            float d = iron::length(hp - in.hipAnchor);
            if (d <= HipGrabRadiusM && d < bestDist) {
                bestDist = d;
                bestHand = h;
            }
        }

        if (bestHand >= 0 && in.focused) {
            if (in.bothHandsFree) {
                if (!hoverHip_) {
                    hoverHip_ = true;
                    out.haptics.push_back({bestHand, 0.12f, 10});
                }
                if (in.hands[bestHand].squeezePressed) {
                    held_ = true;
                    heldHand_ = bestHand;
                    hoverHip_ = false;
                    out.haptics.push_back({bestHand, 0.24f, 18});
                }
            } else {
                hoverHip_ = false;
                if (in.hands[bestHand].squeezePressed) {
                    // Blocked: player must have both hands free (dull tactile rejection, zero HUD text).
                    out.haptics.push_back({bestHand, 0.10f, 18});
                }
            }
        } else {
            hoverHip_ = false;
        }
    }

    // 3. Update world pose & handle active in-hand blow + optional free-hand cupping.
    modelPose_ = worldPose(effectiveHead, in.hands, in.hipAnchor);

    if (held_ && (heldHand_ == 0 || heldHand_ == 1)) {
        const int other = 1 - heldHand_;
        const Vec3 lureCenter{modelPose_[12], modelPose_[13], modelPose_[14]};
        const Vec3 mpPos = mouthpiecePos();
        const Vec3 bPos = bellPos();

        const float distMouth = std::min(iron::length(mpPos - in.mouthPos),
                                         iron::length(lureCenter - in.mouthPos));
        const bool atMouth = distMouth <= MouthBlowRadiusM;

        const bool otherValid = in.hands[other].valid;
        const Vec3 otherPos = handPosOf(in.hands[other]);
        const float distOtherBell = otherValid ? iron::length(otherPos - bPos) : 99.f;
        cupped_ = otherValid && (distOtherBell <= CuppingRadiusM);

        // Blowing the call: bring mouthpiece within 24 cm of mouth + press held-hand trigger.
        if (atMouth && in.hands[heldHand_].triggerPressed && blowCooldown_ <= 0.f) {
            out.callTriggered = true;
            out.callMode = callMode_;
            out.cupped = cupped_;
            out.callOrigin = bPos;
            blowCooldown_ = BlowCooldownSec;
            if (cupped_) {
                out.haptics.push_back({heldHand_, 0.22f, 55});
                out.haptics.push_back({other, 0.14f, 45});
            } else {
                out.haptics.push_back({heldHand_, 0.18f, 45});
            }
        }
    } else {
        cupped_ = false;
    }

    out.held = held_;
    out.heldHand = heldHand_;
    out.callMode = callMode_;
    out.cupped = cupped_;
    return out;
}

// --- HuntingLure GPU Wrapper ---

HuntingLure::HuntingLure(iron::MeshRenderer& renderer) : renderer_(renderer) {
    lureMeshes_[0] = renderer_.upload(buildDeerLureMesh());
    lureMeshes_[1] = renderer_.upload(buildBoarLureMesh());
}

HuntingLure::~HuntingLure() {
    for (auto& m : lureMeshes_) renderer_.release(m);
}

LureOutput HuntingLure::update(const LureInput& in, float dt) {
    return logic_.update(in, dt);
}

void HuntingLure::setCallMode(int mode) {
    logic_.setCallMode(mode);
}

void HuntingLure::stow() {
    logic_.stow();
}

void HuntingLure::reset() {
    logic_.reset();
}

void HuntingLure::drawModel(iron::MeshFrame frame) const {
    if (!logic_.isActiveInReserve()) return;
    frame.pose = logic_.modelPose();
    const std::size_t modeIdx = static_cast<std::size_t>(
        std::clamp(logic_.callMode(), 0, HuntingLureLogic::CallModeCount - 1));
    renderer_.draw(lureMeshes_[modeIdx], frame);
}

// --- Headless Unit Tests ---

void testHuntingLure() {
    auto check = [](bool ok, const char* msg) {
        if (!ok) throw std::runtime_error(std::string("HuntingLure test failed: ") + msg);
    };

    // 0. Verify both procedural 3D meshes are valid, finite, and visually distinct
    {
        auto deerMesh = buildDeerLureMesh();
        auto boarMesh = buildBoarLureMesh();
        check(!deerMesh.empty() && deerMesh.size() % 3 == 0, "Deer lure mesh must be non-empty triangles");
        check(!boarMesh.empty() && boarMesh.size() % 3 == 0, "Boar lure mesh must be non-empty triangles");
        float deerMaxR = 0.f, boarMaxR = 0.f;
        float deerMinZ = 99.f, deerMaxZ = -99.f, boarMinZ = 99.f, boarMaxZ = -99.f;
        for (const auto& v : deerMesh) {
            check(std::isfinite(v.position.x) && std::isfinite(v.position.y) && std::isfinite(v.position.z),
                  "Deer lure vertices must be finite");
            deerMaxR = std::max(deerMaxR, std::hypot(v.position.x, v.position.y));
            deerMinZ = std::min(deerMinZ, v.position.z);
            deerMaxZ = std::max(deerMaxZ, v.position.z);
        }
        for (const auto& v : boarMesh) {
            check(std::isfinite(v.position.x) && std::isfinite(v.position.y) && std::isfinite(v.position.z),
                  "Boar lure vertices must be finite");
            boarMaxR = std::max(boarMaxR, std::hypot(v.position.x, v.position.y));
            boarMinZ = std::min(boarMinZ, v.position.z);
            boarMaxZ = std::max(boarMaxZ, v.position.z);
        }
        check(boarMaxR > deerMaxR + 0.004f, "Boar lure bell must be wider than slender Deer lure");
        check((boarMaxZ - boarMinZ) > (deerMaxZ - deerMinZ) + 0.015f,
              "Boar grunter tube must be longer than Deer reed call");
    }

    HuntingLureLogic lure;
    LureInput in{};
    in.activeInReserve = true;
    in.focused = true;
    in.headPos = {0.f, 1.66f, 0.f};
    in.head = translate(in.headPos);
    in.headForward = {0.f, 0.f, -1.f};
    in.hipAnchor = {0.20f, 1.22f, -0.02f};
    in.mouthPos = {0.f, 1.59f, -0.09f};

    // 1. Lodge-selected call mode clamping & persistence across stow()
    lure.setCallMode(1);
    check(lure.callMode() == 1, "setCallMode(1) must select Boar Lure");
    lure.stow();
    check(lure.callMode() == 1, "stow() must preserve Lodge-selected lure type");
    lure.setCallMode(99);
    check(lure.callMode() == 1, "setCallMode must clamp above Boar (1)");
    lure.setCallMode(-5);
    check(lure.callMode() == 0, "setCallMode must clamp below Deer (0)");

    // 2. Blocked grab when !bothHandsFree (e.g., holding rifle): must NOT grab, must emit dull haptic
    in.bothHandsFree = false;
    in.hands[1].valid = true;
    in.hands[1].pos = {0.21f, 1.22f, -0.03f};
    in.hands[1].pose = translate(in.hands[1].pos);
    in.hands[1].squeezePressed = true;
    in.hands[1].squeezeHeld = true;
    auto out = lure.update(in, 0.016f);
    check(!out.held && !lure.isHeld(), "must NOT grab lure when !bothHandsFree");
    check(out.haptics.size() == 1 && out.haptics[0].hand == 1 && out.haptics[0].amp <= 0.12f,
          "blocked grab must emit dull rejection haptic");

    // 3. Outside tight 11.5 cm hip radius must NOT grab even when bothHandsFree
    in.bothHandsFree = true;
    in.hands[1].pos = {0.36f, 1.22f, -0.02f};
    in.hands[1].pose = translate(in.hands[1].pos);
    out = lure.update(in, 0.016f);
    check(!out.held && !lure.isHoveringHip(), "must NOT grab outside 11.5 cm right-hip radius");

    // Natural Quest Pro palm-toward-face grip (matches testBinoculars() at binoculars.cpp:983):
    // grip rotated 180 deg around Y + 14 deg pitch -> trailing rotY(pi) points bell (-Z) straight forward!
    const avp::Matrix naturalGripRot = avp::multiply(rotY(iron::pi), rotX(14.f * iron::pi / 180.f));
    auto naturalGripAt = [&](Vec3 p) {
        avp::Matrix m = naturalGripRot;
        m[12] = p.x;
        m[13] = p.y;
        m[14] = p.z;
        return m;
    };

    // 4. Clean hover + fresh squeezePressed at right hip grabs lure (Boar Lure selected)
    lure.setCallMode(1);
    in.hands[1].pos = {0.21f, 1.23f, -0.03f};
    in.hands[1].pose = naturalGripAt(in.hands[1].pos);
    in.hands[1].squeezePressed = false;
    in.hands[1].squeezeHeld = false;
    out = lure.update(in, 0.016f);
    check(!out.held && lure.isHoveringHip() && !out.haptics.empty(), "hip hover should emit soft pulse");

    in.hands[1].squeezePressed = true;
    in.hands[1].squeezeHeld = true;
    out = lure.update(in, 0.016f);
    check(out.held && out.heldHand == 1 && lure.isHeld(), "squeeze at right hip with bothHandsFree must grab");
    check(out.callMode == 1, "held lure must retain Lodge-selected Boar mode");

    // Verify finite upright worldPose with bell projecting forward (-Z) and mouthpiece toward player (+Z)
    auto heldPose = lure.worldPose(in.head, in.hands, in.hipAnchor);
    for (int i = 0; i < 16; ++i) check(std::isfinite(heldPose[i]), "held worldPose must be finite");
    check(heldPose[5] > 0.95f, "held worldPose must stay upright (+Y)");
    {
        Vec3 bellFwd{-heldPose[8], -heldPose[9], -heldPose[10]};
        check(iron::dot(bellFwd, Vec3{0.f, 0.f, -1.f}) > 0.99f,
              "natural held grip must point flared bell forward (-Z), never flipped 180 deg");
        check(lure.mouthpiecePos().z > lure.bellPos().z + 0.14f,
              "Boar mouthpiece (+Z) must sit behind flared bell (-Z) toward player");
    }

    // 5. Squeezing free hand near lure must NOT switch mode in the field (selected in Lodge only)
    in.hands[1].squeezePressed = false;
    in.hands[1].pos = {0.10f, 1.38f, -0.30f};
    in.hands[1].pose = naturalGripAt(in.hands[1].pos);
    in.hands[0].valid = true;
    in.hands[0].pos = {0.06f, 1.38f, -0.30f};
    in.hands[0].pose = naturalGripAt(in.hands[0].pos);
    in.hands[0].squeezePressed = true;
    out = lure.update(in, 0.016f);
    check(out.callMode == 1 && lure.callMode() == 1,
          "in-field hand squeeze must NOT cycle lure type (chosen in Lodge)");
    in.hands[0].squeezePressed = false;

    // 6. Trigger away from mouth must NOT blow call
    in.hands[0].pos = {-0.35f, 1.20f, -0.20f};
    in.hands[0].pose = naturalGripAt(in.hands[0].pos);
    in.hands[1].triggerPressed = true;
    out = lure.update(in, 0.016f);
    check(!out.callTriggered, "trigger far from mouth must NOT blow call");

    // 7. Raise mouthpiece near mouth + press trigger -> blows Boar call (uncupped), starts 3.2s cooldown
    in.hands[1].pos = {0.0f, 1.57f, -0.18f};
    in.hands[1].pose = naturalGripAt(in.hands[1].pos);
    in.hands[1].triggerPressed = true;
    out = lure.update(in, 0.016f);
    check(out.callTriggered && !out.cupped && out.callMode == 1,
          "mouth-proximity trigger must blow selected Boar call");
    check(iron::length(lure.mouthpiecePos() - in.mouthPos) < iron::length(lure.bellPos() - in.mouthPos),
          "mouthpiece must be closer to player's mouth than flared bell when held up to face");
    check(iron::length(out.callOrigin - lure.bellPos()) < 1e-5f,
          "callOrigin must match logical & visual flared bell world position");
    check(lure.blowCooldownRemaining() >= 3.0f, "blow must enforce 3.2 s cooldown");
    check(out.haptics.size() == 1 && out.haptics[0].hand == 1, "single-hand blow should pulse held hand");

    // Immediate re-trigger during cooldown must NOT blow again
    out = lure.update(in, 0.5f);
    check(!out.callTriggered, "blow cooldown must block immediate re-trigger");

    // 8. Advance past cooldown + switch to Deer Lure + cup bell with free left hand -> cupped = true
    lure.setCallMode(0);
    in.hands[1].triggerPressed = false;
    for (int k = 0; k < 15; ++k) lure.update(in, 0.25f);
    check(lure.blowCooldownRemaining() <= 1e-4f, "blow cooldown must expire");
    check(lure.mouthpiecePos().z > lure.bellPos().z + 0.12f,
          "Deer mouthpiece (+Z) must sit closer to player than flared bell (-Z)");
    in.hands[0].pos = lure.bellPos() + Vec3{-0.03f, 0.f, -0.02f};
    in.hands[0].pose = naturalGripAt(in.hands[0].pos);
    in.hands[1].triggerPressed = true;
    out = lure.update(in, 0.016f);
    check(out.callTriggered && out.cupped && out.callMode == 0,
          "free hand near bell must set cupped = true and emit Deer call");
    check(out.haptics.size() == 2, "cupped blow must pulse both hands");

    // 9. Auto-stow if bothHandsFree drops mid-hold
    in.hands[1].triggerPressed = false;
    in.bothHandsFree = false;
    out = lure.update(in, 0.016f);
    check(!out.held && !lure.isHeld(), "dropping bothHandsFree mid-hold must auto-stow lure");
    auto stowedPose = lure.worldPose(in.head, in.hands, in.hipAnchor);
    for (int i = 0; i < 16; ++i) check(std::isfinite(stowedPose[i]), "stowed worldPose must be finite");
    check(iron::length(Vec3{stowedPose[12], stowedPose[13], stowedPose[14]} - in.hipAnchor) < 1e-4f,
          "stowed worldPose must sit at hipAnchor");

    // 10. Re-grab cleanly with Left hand (hand 0), verify release returns to hip, and reset() clears mode
    in.bothHandsFree = true;
    in.hands[0].pos = {0.20f, 1.22f, -0.02f};
    in.hands[0].pose = translate(in.hands[0].pos);
    in.hands[0].squeezePressed = true;
    in.hands[0].squeezeHeld = true;
    in.hands[1].squeezeHeld = false;
    out = lure.update(in, 0.016f);
    check(out.held && out.heldHand == 0, "left hand at right hip with bothHandsFree must grab lure");

    in.hands[0].squeezePressed = false;
    in.hands[0].squeezeHeld = false;
    out = lure.update(in, 0.016f);
    check(!out.held && !lure.isHeld(), "releasing squeeze must immediately return lure to right hip");

    lure.setCallMode(1);
    lure.reset();
    check(lure.callMode() == 0 && !lure.isHeld() && !lure.isActiveInReserve(),
          "reset() must clear held state and restore default Deer mode");
}

} // namespace reserve
