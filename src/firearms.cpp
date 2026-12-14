#include "firearms.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>

namespace reserve {
namespace {

constexpr float kPi = iron::pi;
constexpr float kLeverMaxRad = 68.f * kPi / 180.f;
constexpr float kBoltLiftMaxRad = 60.f * kPi / 180.f;
constexpr float kBoltSlideMaxM = 0.105f;
constexpr float kPumpTravelMaxM = 0.088f;
constexpr float kBeltSlotSpacingM = 0.085f; // matches WeaponArt::drawPouchBelt

inline float dot3(iron::Vec3 a, iron::Vec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline iron::Vec3 toVec3(const std::array<float, 3>& p) {
    return {p[0], p[1], p[2]};
}

inline iron::Vec3 transformPoint(const avp::Matrix& m, iron::Vec3 p) {
    return toVec3(avp::point(m, {p.x, p.y, p.z}));
}

inline iron::Vec3 transformDir(const avp::Matrix& m, iron::Vec3 d) {
    return {
        m[0] * d.x + m[4] * d.y + m[8] * d.z,
        m[1] * d.x + m[5] * d.y + m[9] * d.z,
        m[2] * d.x + m[6] * d.y + m[10] * d.z
    };
}

inline iron::Vec3 normalizeOr(iron::Vec3 v, iron::Vec3 fallback) {
    float len = iron::length(v);
    return len > 1e-6f ? v * (1.f / len) : fallback;
}

inline avp::Matrix rotX(float rad) {
    float c = std::cos(rad), s = std::sin(rad);
    return {1, 0, 0, 0, 0, c, s, 0, 0, -s, c, 0, 0, 0, 0, 1};
}

inline avp::Matrix rotZ(float rad) {
    float c = std::cos(rad), s = std::sin(rad);
    return {c, s, 0, 0, -s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
}

inline constexpr std::array<FirearmAnchors, 3> kAnchors{{
    // LeverRifle (gear[0], hunting.md3) — exact remodeled MD3 & [sights-zero] (#53)
    {
        {0.0000f,  0.0460f, -0.2650f}, // forend
        {0.0000f, -0.0200f,  0.0020f}, // actionGrip (lever loop closed)
        {0.0154f,  0.0500f, -0.0950f}, // loadingPort (side loading gate)
        {0.0000f,  0.0740f, -0.0880f}, // ejectionPort (top breech)
        {0.4500f,  1.5500f,  0.3500f}, // ejectionVel
        {0.0000f, -0.0300f, -0.0800f}, // magwell (unused)
        {0.0000f,  0.0680f, -0.0240f}, // safety (half-cock / hammer tang)
        {0.0000f,  0.0530f, -0.0360f}, // hammer pivot
        {0.0000f,  0.0050f,  0.3050f}, // buttstock
        {0.0002f,  0.0659f, -0.6835f}, // muzzle (#53)
        {0.0000f, -0.0200f,  0.0020f}, // actionRelease (unused on lever)
        {0.0003f,  0.0950f, -0.0650f}, // rearSight (#65 receiver bridge)
        {0.0003f,  0.0950f, -0.6650f}  // frontSight (#65, height-over-bore = 29.1mm)
    },
    // BoltRifle (gear[1], enfield.md3) — exact remodeled MD3 & [sights-zero] (#53)
    {
        {-0.0042f,  0.0380f, -0.2500f}, // forend
        { 0.0194f,  0.0582f,  0.0161f}, // actionGrip (bolt ball knob closed)
        {-0.0042f,  0.0700f, -0.0720f}, // loadingPort (top receiver)
        { 0.0120f,  0.0680f, -0.0660f}, // ejectionPort (open receiver)
        { 1.3500f,  0.9500f,  0.4000f}, // ejectionVel
        {-0.0042f, -0.0020f, -0.0766f}, // magwell (detachable box mag grab center)
        {-0.0165f,  0.0600f,  0.0075f}, // safety (rear left safety flag, #174/#177)
        {-0.0042f,  0.0615f,  0.0400f}, // hammer / striker cocking piece
        {-0.0042f, -0.0100f,  0.3080f}, // buttstock
        {-0.0042f,  0.0615f, -0.6899f}, // muzzle (#53)
        {-0.0042f, -0.0020f, -0.0766f}, // actionRelease (unused on bolt)
        {-0.0042f,  0.0855f,  0.0020f}, // rearSight (#53)
        {-0.0042f,  0.0855f, -0.6450f}  // frontSight (#53, height-over-bore = 24.0mm)
    },
    // PumpShotgun (gear[2], lightning.md3) — exact remodeled MD3 & [sights-zero] (#53/#177)
    {
        {0.0000f,  0.0527f, -0.2490f}, // forend (pump forward, slides +Z 8.8cm along mag tube)
        {0.0000f,  0.0527f, -0.2490f}, // actionGrip (same pump forend)
        {0.0000f,  0.0385f, -0.1150f}, // loadingPort (non-clipping lifter forward of trigger guard, #53)
        {0.0150f,  0.0680f, -0.0780f}, // ejectionPort (right combat port)
        {1.6500f,  0.7500f,  0.3500f}, // ejectionVel
        {0.0000f,  0.0385f, -0.1150f}, // magwell (unused)
        {0.0000f,  0.0560f, -0.0300f}, // safety (cross-bolt safety pin on receiver, #174/#177)
        {0.0000f,  0.0320f,  0.0150f}, // hammer (internal)
        {0.0000f, -0.0050f,  0.3080f}, // buttstock
        {0.0002f,  0.0717f, -0.6889f}, // muzzle (#65)
        {0.0000f,  0.0220f, -0.0360f}, // actionRelease (slide-unlock tab at trigger guard)
        {0.0002f,  0.0954f, -0.0700f}, // rearSight (#65 flush on receiver top)
        {0.0002f,  0.0954f, -0.6600f}  // frontSight (#65, height-over-bore = 23.7mm)
    }
}};

// Simulate exact Sim::tick (dt = 1/90s, calm air) vertical impact at targetRangeM
float simulateHeightAtRange(float theta, float speed, float drag, float targetRangeM) {
    constexpr float dt = 1.f / 90.f;
    iron::Vec3 p{0.f, 0.f, 0.f};
    iron::Vec3 v{0.f, speed * std::sin(theta), -speed * std::cos(theta)};
    for (int step = 0; step < 360; ++step) {
        iron::Vec3 prev = p;
        float spd = iron::length(v);
        float factor = std::min(0.45f, spd * drag * dt);
        v = v - v * factor;
        v.y -= 9.81f * dt;
        p = p + v * dt;
        if (-p.z >= targetRangeM) {
            float dz = prev.z - p.z;
            float alpha = (dz > 1e-6f) ? std::clamp((targetRangeM - (-prev.z)) / dz, 0.f, 1.f) : 1.f;
            return prev.y + (p.y - prev.y) * alpha;
        }
    }
    return p.y;
}

float solveZeroPitch(WeaponKind kind) {
    AmmoType zeroAmmo = AmmoType::Rifle3030FN150;
    if (kind == WeaponKind::BoltRifle) zeroAmmo = AmmoType::Rifle303SP180;
    else if (kind == WeaponKind::PumpShotgun) zeroAmmo = AmmoType::ShotgunSlug;

    const auto& spec = ballisticSpec(zeroAmmo);
    float range = zeroRangeMeters(kind);
    float targetY = sightHeightOverBore(kind);

    float lo = -0.02f;
    float hi = 0.06f;
    for (int i = 0; i < 28; ++i) {
        float mid = 0.5f * (lo + hi);
        float y = simulateHeightAtRange(mid, spec.muzzleSpeed, spec.drag, range);
        if (y < targetY) lo = mid;
        else hi = mid;
    }
    return 0.5f * (lo + hi);
}

FirearmState makeInitialWeapon(int gear) {
    FirearmState s{};
    s.kind = static_cast<WeaponKind>(std::clamp(gear, 0, 2));
    s.selectedAmmo = defaultAmmoForGear(gear);
    s.chamber = ChamberState::Live;
    s.chamberAmmo = s.selectedAmmo;
    s.magCapacity = profiles[static_cast<std::size_t>(s.kind)].capacity;
    s.magCount = std::max(0, s.magCapacity - 1);
    for (int i = 0; i < s.magCount; ++i)
        s.magRounds[static_cast<std::size_t>(i)] = s.selectedAmmo;
    for (int slot = 0; slot < 3; ++slot)
        s.spareBySlot[slot] = s.magCapacity;
    s.syncSpareTotal();
    s.magInserted = true;
    s.spareMags = (s.kind == WeaponKind::BoltRifle) ? 2 : 0;
    s.safetyOn = false;
    s.hammer = HammerState::FullCock;
    s.triggerReset = true;
    s.slideLocked = (s.kind == WeaponKind::PumpShotgun);
    return s;
}

FirearmState makeEmptyWeapon(int gear) {
    FirearmState s{};
    s.kind = static_cast<WeaponKind>(std::clamp(gear, 0, 2));
    s.selectedAmmo = defaultAmmoForGear(gear);
    s.chamber = ChamberState::Empty;
    s.chamberAmmo = s.selectedAmmo;
    s.magCapacity = profiles[static_cast<std::size_t>(s.kind)].capacity;
    s.magCount = 0;
    s.spareBySlot[0] = s.spareBySlot[1] = s.spareBySlot[2] = 0;
    s.spareAmmo = 0;
    s.magInserted = true;
    s.spareMags = 0;
    s.safetyOn = false;
    s.hammer = HammerState::Rest;
    s.triggerReset = true;
    s.slideLocked = false;
    return s;
}

} // namespace

const FirearmAnchors& firearmAnchors(WeaponKind kind) {
    auto idx = static_cast<std::size_t>(kind);
    return kAnchors[idx < kAnchors.size() ? idx : 0];
}

float sightHeightOverBore(WeaponKind kind) {
    const auto& a = firearmAnchors(kind);
    return a.frontSight.y - a.muzzle.y;
}

float zeroElevationRad(WeaponKind kind) {
    static const std::array<float, 3> kZeroAngles{{
        solveZeroPitch(WeaponKind::LeverRifle),
        solveZeroPitch(WeaponKind::BoltRifle),
        solveZeroPitch(WeaponKind::PumpShotgun)
    }};
    auto idx = static_cast<std::size_t>(kind);
    return kZeroAngles[idx < kZeroAngles.size() ? idx : 0];
}

bool FirearmState::isActionOpen() const {
    switch (kind) {
        case WeaponKind::LeverRifle:  return leverPos > 0.55f;
        case WeaponKind::BoltRifle:   return boltSlide > 0.70f;
        case WeaponKind::PumpShotgun: return pumpTravel > 0.65f;
    }
    return false;
}

bool FirearmState::isInBattery() const {
    switch (kind) {
        case WeaponKind::LeverRifle:  return leverPos < 0.12f;
        case WeaponKind::BoltRifle:   return boltSlide < 0.10f && boltRotate < 0.15f;
        case WeaponKind::PumpShotgun: return pumpTravel < 0.12f;
    }
    return false;
}

bool FirearmState::canFire() const {
    return !safetyOn &&
           hammer == HammerState::FullCock &&
           isInBattery() &&
           chamber == ChamberState::Live;
}

avp::Matrix RecoilState::localOffset() const {
    auto t = avp::translation(0.f, 0.f, kickZ);
    auto r = avp::multiply(rotX(pitchRad), rotZ(rollRad));
    return avp::multiply(t, r);
}

FirearmSystem::FirearmSystem() {
    reset();
}

void FirearmSystem::reset() {
    for (int i = 0; i < 3; ++i)
        weapons_[static_cast<std::size_t>(i)] = makeInitialWeapon(i);
    currentGear_ = 0;
    recoil_ = {};
    offhand_ = {};
    rightHand_ = {};
    carryMagStack_.fill(AmmoType::Rifle303SP180);
    grabStartLocal_ = {};
    grabStartAction_ = 0.f;
    grabStartRotate_ = 0.f;
    rightGrabStartLocal_ = {};
    rightGrabStartAction_ = 0.f;
    rightGrabStartRotate_ = 0.f;
    transferArmed_ = false;
    magPouchArmed_ = false;
    prevPumpZone_ = 0.f;
    weaponStashed_ = false;
    stashReleaseTimer_ = 0.f;
    slingHovered_ = false;
    syncAfterRestore();
    events_.clear();
    haptics_.clear();
}

void FirearmSystem::syncAfterRestore() {
    for (auto& w : weapons_) {
        int sum = std::max(0, w.spareBySlot[0]) + std::max(0, w.spareBySlot[1]) + std::max(0, w.spareBySlot[2]);
        if (sum == 0 && w.spareAmmo > 0) {
            // Migrate legacy save files that only serialized scalar spareAmmo
            int base = w.spareAmmo / 3;
            int rem = w.spareAmmo % 3;
            for (int s = 0; s < 3; ++s)
                w.spareBySlot[s] = base + (s < rem ? 1 : 0);
        } else {
            for (int s = 0; s < 3; ++s)
                w.spareBySlot[s] = std::max(0, w.spareBySlot[s]);
        }
        w.syncSpareTotal();
    }
    const auto& cur = weapons_[static_cast<std::size_t>(currentGear_)];
    boltWasLifted_ = cur.boltRotate > 0.80f;
    boltWasBack_ = cur.boltSlide > 0.85f;
    leverWasOpen_ = cur.leverPos > 0.85f;
    pumpWasBack_ = cur.pumpTravel > 0.85f;
}

void FirearmSystem::applyHuntLoadout(const WeaponLoadoutConfig& cfg) {
    int gear = std::clamp(static_cast<int>(cfg.weapon), 0, 2);
    auto kind = static_cast<WeaponKind>(gear);
    int maxTotal = maxLoadoutRounds(kind);

    int rem[3] = {
        std::max(0, cfg.counts[0]),
        std::max(0, cfg.counts[1]),
        std::max(0, cfg.counts[2])
    };
    int over = (rem[0] + rem[1] + rem[2]) - maxTotal;
    for (int s = 2; s >= 0 && over > 0; --s) {
        int cut = std::min(rem[s], over);
        rem[s] -= cut;
        over -= cut;
    }

    // Clear all 3 weapons to enforce single-weapon hunt deployment
    for (int i = 0; i < 3; ++i)
        weapons_[static_cast<std::size_t>(i)] = makeEmptyWeapon(i);

    auto& w = weapons_[static_cast<std::size_t>(gear)];
    w.spareMags = (kind == WeaponKind::BoltRifle) ? 2 : 0;

    // Pick primary ammo slot = largest non-empty slot (lowest slot wins ties)
    int primarySlot = 0;
    for (int s = 1; s < 3; ++s) {
        if (rem[s] > rem[primarySlot]) primarySlot = s;
    }
    w.selectedAmmo = ammoForBeltSlot(kind, primarySlot);

    // 1. Load chamber (1 live round) from primarySlot (or first non-empty slot)
    if (rem[primarySlot] > 0) {
        w.chamber = ChamberState::Live;
        w.chamberAmmo = ammoForBeltSlot(kind, primarySlot);
        w.hammer = HammerState::FullCock;
        w.slideLocked = (kind == WeaponKind::PumpShotgun);
        --rem[primarySlot];
    } else {
        for (int s = 0; s < 3; ++s) {
            if (rem[s] > 0) {
                w.chamber = ChamberState::Live;
                w.chamberAmmo = ammoForBeltSlot(kind, s);
                w.selectedAmmo = w.chamberAmmo;
                w.hammer = HammerState::FullCock;
                w.slideLocked = (kind == WeaponKind::PumpShotgun);
                --rem[s];
                break;
            }
        }
    }

    // 2. Load magazine/tube (up to magCapacity), keeping primarySlot rounds on top (LIFO)
    int toMagPrimary = std::min(w.magCapacity, rem[primarySlot]);
    rem[primarySlot] -= toMagPrimary;
    int magLeft = w.magCapacity - toMagPrimary;
    // Place secondary rounds at bottom of stack so primarySlot rounds feed first
    for (int s = 0; s < 3 && magLeft > 0; ++s) {
        if (s == primarySlot) continue;
        int take = std::min(magLeft, rem[s]);
        for (int k = 0; k < take; ++k)
            w.magRounds[static_cast<std::size_t>(w.magCount++)] = ammoForBeltSlot(kind, s);
        rem[s] -= take;
        magLeft -= take;
    }
    for (int k = 0; k < toMagPrimary; ++k)
        w.magRounds[static_cast<std::size_t>(w.magCount++)] = ammoForBeltSlot(kind, primarySlot);

    // 3. Remaining rounds go directly into per-ammo-type belt pockets
    for (int s = 0; s < 3; ++s)
        w.spareBySlot[s] = rem[s];
    w.syncSpareTotal();

    carryMagStack_.fill(w.selectedAmmo);
    weaponStashed_ = false;
    stashReleaseTimer_ = 0.f;
    slingHovered_ = false;
    events_.clear();
    haptics_.clear();
    setEquipped(gear);
}

void FirearmSystem::setWeaponStashed(bool stashed) {
    if (stashed) {
        auto& cur = weapons_[static_cast<std::size_t>(currentGear_)];
        if (offhand_.carry == OffhandCarry::Cartridge) {
            int s = beltSlotForAmmo(offhand_.carryAmmo);
            ++cur.spareBySlot[s];
            cur.syncSpareTotal();
        } else if (offhand_.carry == OffhandCarry::Magazine) {
            for (int i = 0; i < offhand_.carryMagRounds; ++i) {
                int s = beltSlotForAmmo(carryMagStack_[static_cast<std::size_t>(i)]);
                ++cur.spareBySlot[s];
            }
            cur.syncSpareTotal();
            ++cur.spareMags;
        }
        offhand_ = {};
        offhand_.disengageVirtualStock = true;
        rightHand_ = {};
    }
    weaponStashed_ = stashed;
    stashReleaseTimer_ = 0.f;
    slingHovered_ = false;
}

int FirearmSystem::totalRemainingAmmo(int gearIndex) const {
    int g = std::clamp(gearIndex, 0, 2);
    const auto& w = weapons_[static_cast<std::size_t>(g)];
    int total = w.totalLoaded() + w.spareBySlot[0] + w.spareBySlot[1] + w.spareBySlot[2];
    if (g == currentGear_) {
        if (offhand_.carry == OffhandCarry::Cartridge) total += 1;
        else if (offhand_.carry == OffhandCarry::Magazine) total += offhand_.carryMagRounds;
    }
    return total;
}

void FirearmSystem::setEquipped(int gearIndex) {
    currentGear_ = std::clamp(gearIndex, 0, 2);
    offhand_ = {};
    rightHand_ = {};
    recoil_ = {};
    transferArmed_ = false;
    magPouchArmed_ = false;
    syncAfterRestore();
}

void FirearmSystem::equip(int gearIndex) {
    int next = std::clamp(gearIndex, 0, 2);
    if (next == currentGear_) return;

    auto& prev = weapons_[static_cast<std::size_t>(currentGear_)];
    if (offhand_.carry == OffhandCarry::Cartridge) {
        int s = beltSlotForAmmo(offhand_.carryAmmo);
        ++prev.spareBySlot[s];
        prev.syncSpareTotal();
    } else if (offhand_.carry == OffhandCarry::Magazine) {
        for (int i = 0; i < offhand_.carryMagRounds; ++i) {
            int s = beltSlotForAmmo(carryMagStack_[static_cast<std::size_t>(i)]);
            ++prev.spareBySlot[s];
        }
        prev.syncSpareTotal();
        ++prev.spareMags;
    }

    setEquipped(next);
}

FirearmState& FirearmSystem::weapon(int gearIndex) {
    return weapons_[static_cast<std::size_t>(std::clamp(gearIndex, 0, 2))];
}

const FirearmState& FirearmSystem::weapon(int gearIndex) const {
    return weapons_[static_cast<std::size_t>(std::clamp(gearIndex, 0, 2))];
}

void FirearmSystem::clearEvents() {
    events_.clear();
    haptics_.clear();
}

void FirearmSystem::emit(FirearmEvent ev) {
    events_.push_back(ev);
}

void FirearmSystem::emitSimple(FirearmEventType type, WeaponKind w, AmmoType ammo, bool flag) {
    FirearmEvent ev{};
    ev.type = type;
    ev.weapon = w;
    ev.ammoType = ammo;
    ev.flag = flag;
    events_.push_back(ev);
}

void FirearmSystem::haptic(int hand, float amp, int ms) {
    haptics_.push_back({std::clamp(hand, 0, 1), std::clamp(amp, 0.f, 1.f), std::max(1, ms)});
}

iron::Vec3 FirearmSystem::muzzleLocalPos(int gearIndex) const {
    return firearmAnchors(static_cast<WeaponKind>(std::clamp(gearIndex, 0, 2))).muzzle;
}

iron::Vec3 FirearmSystem::beltRightAxis(const FirearmInput& in) {
    iron::Vec3 bodyRight{in.shoulderPos.x - in.headPos.x, 0.f, in.shoulderPos.z - in.headPos.z};
    if (iron::length(bodyRight) < 0.05f) {
        return {1.f, 0.f, 0.f};
    }
    return normalizeOr(bodyRight, {1.f, 0.f, 0.f});
}

bool FirearmSystem::isInHipPouchVolume(const FirearmInput& in, iron::Vec3 handWorldPos) const {
    if (in.offhandOccupiedExternally) return false;
    if (iron::length(handWorldPos - in.pouchPos) > 0.22f) return false;
    if (handWorldPos.y > in.headPos.y - 0.30f) return false;
    return true;
}

bool FirearmSystem::shouldDisengageVirtualStock() const {
    if (weaponStashed_) return true;
    const auto& w = weapons_[static_cast<std::size_t>(currentGear_)];
    if (offhand_.carry != OffhandCarry::None) return true;
    auto isReloadOrActionZone = [](GrabZone z) {
        switch (z) {
            case GrabZone::BoltHandle:
            case GrabZone::LeverLoop:
            case GrabZone::MagazineWell:
            case GrabZone::LoadingPort:
            case GrabZone::EjectionPort:
            case GrabZone::Safety:
            case GrabZone::Hammer:
            case GrabZone::ActionRelease:
            case GrabZone::AmmoPouch:
                return true;
            case GrabZone::None:
            case GrabZone::Forend:
            default:
                return false;
        }
    };
    if (isReloadOrActionZone(offhand_.activeGrab) || isReloadOrActionZone(offhand_.hoveredZone)) {
        return true;
    }
    if (rightHand_.operatingAction) return true;
    if (w.kind == WeaponKind::BoltRifle && (w.boltRotate > 0.15f || w.boltSlide > 0.08f)) {
        return true;
    }
    if (w.kind == WeaponKind::LeverRifle && w.leverPos > 0.15f) {
        return true;
    }
    if (w.kind == WeaponKind::PumpShotgun && !w.slideLocked && w.pumpTravel > 0.15f) {
        return true;
    }
    return false;
}

bool FirearmSystem::isPumpingShotgun() const {
    if (weaponStashed_) return false;
    const auto& w = weapons_[static_cast<std::size_t>(currentGear_)];
    return w.kind == WeaponKind::PumpShotgun &&
           offhand_.activeGrab == GrabZone::Forend &&
           !w.slideLocked &&
           w.pumpTravel > 0.15f;
}

int FirearmSystem::beltPouchSlot(const FirearmInput& in, iron::Vec3 handWorldPos) const {
    iron::Vec3 bodyRight = beltRightAxis(in);
    iron::Vec3 rel = handWorldPos - in.pouchPos;
    float lateral = dot3(rel, bodyRight);
    constexpr float kHalfSlot = kBeltSlotSpacingM * 0.5f; // +/- 4.25 cm
    if (lateral < -kHalfSlot) return 0; // Left pocket
    if (lateral >  kHalfSlot) return 2; // Right pocket
    return 1;                           // Center pocket
}

iron::Vec3 FirearmSystem::beltSlotWorldPos(const FirearmInput& in, int slot) const {
    int s = std::clamp(slot, 0, 2);
    return in.pouchPos + beltRightAxis(in) * (static_cast<float>(s - 1) * kBeltSlotSpacingM);
}

iron::Vec3 FirearmSystem::grabZoneLocalAnchor(int gearIndex, GrabZone zone) const {
    const auto& w = weapon(gearIndex);
    const auto& a = firearmAnchors(w.kind);
    switch (zone) {
        case GrabZone::Forend:
            if (w.kind == WeaponKind::PumpShotgun) {
                return {a.forend.x, a.forend.y, a.forend.z + w.pumpTravel * kPumpTravelMaxM};
            }
            return a.forend;
        case GrabZone::BoltHandle: {
            float angle = std::clamp(w.boltRotate, 0.f, 1.f) * kBoltLiftMaxRad;
            constexpr float kx = 0.0236f, ky = -0.0033f, kz = 0.0161f;
            float c = std::cos(angle), s = std::sin(angle);
            return {
                -0.0042f + kx * c - ky * s,
                 0.0615f + kx * s + ky * c,
                 kz + w.boltSlide * kBoltSlideMaxM
            };
        }
        case GrabZone::LeverLoop: {
            float theta = std::clamp(w.leverPos, 0.f, 1.f) * kLeverMaxRad;
            constexpr float hingeY =  0.0220f;
            constexpr float hingeZ = -0.1180f;
            constexpr float offY   = -0.0420f;
            constexpr float offZ   =  0.1200f;
            float c = std::cos(theta), s = std::sin(theta);
            return {
                0.f,
                hingeY + offY * c - offZ * s,
                hingeZ + offY * s + offZ * c
            };
        }
        case GrabZone::MagazineWell:  return a.magwell;
        case GrabZone::LoadingPort:   return a.loadingPort;
        case GrabZone::EjectionPort:  return a.ejectionPort;
        case GrabZone::Safety:        return a.safety;
        case GrabZone::ActionRelease: return a.actionRelease;
        case GrabZone::Hammer:        return a.hammer;
        case GrabZone::AmmoPouch:
        case GrabZone::None:
        default:
            return {};
    }
}

GrabZone FirearmSystem::probeGrabZone(int gearIndex, iron::Vec3 gunLocalPos) const {
    const auto& w = weapon(gearIndex);
    auto distTo = [&](GrabZone z) {
        return iron::length(gunLocalPos - grabZoneLocalAnchor(gearIndex, z));
    };

    switch (w.kind) {
        case WeaponKind::LeverRifle: {
            float dSafe = std::min(distTo(GrabZone::Safety), distTo(GrabZone::Hammer));
            float dLever = distTo(GrabZone::LeverLoop);
            if (dSafe < 0.052f && dSafe < dLever) return GrabZone::Safety;
            if (dLever < 0.095f) return GrabZone::LeverLoop;
            if (distTo(GrabZone::Forend) < 0.145f) return GrabZone::Forend;
            return GrabZone::None;
        }
        case WeaponKind::BoltRifle: {
            float dBolt = distTo(GrabZone::BoltHandle);
            float dSafe = distTo(GrabZone::Safety);
            if (dSafe < 0.055f && dSafe < dBolt) return GrabZone::Safety;
            if (dBolt < 0.095f) return GrabZone::BoltHandle;
            if (w.magInserted && distTo(GrabZone::MagazineWell) < 0.085f) return GrabZone::MagazineWell;
            if (distTo(GrabZone::Forend) < 0.145f) return GrabZone::Forend;
            return GrabZone::None;
        }
        case WeaponKind::PumpShotgun: {
            float dSafe = distTo(GrabZone::Safety);
            float dRel = distTo(GrabZone::ActionRelease);
            if (dSafe < 0.055f && dSafe < dRel) return GrabZone::Safety;
            if (dRel < 0.048f) return GrabZone::ActionRelease;
            if (distTo(GrabZone::Forend) < 0.155f) return GrabZone::Forend;
            return GrabZone::None;
        }
    }
    return GrabZone::None;
}

void FirearmSystem::ejectChamber(FirearmState& w, const avp::Matrix& weaponWorld) {
    if (w.chamber == ChamberState::Empty) return;
    const auto& a = firearmAnchors(w.kind);
    bool spent = (w.chamber == ChamberState::Spent);
    AmmoType ejectedAmmo = w.chamberAmmo;
    w.chamber = ChamberState::Empty;

    FirearmEvent ev{};
    ev.type = FirearmEventType::CasingEjected;
    ev.weapon = w.kind;
    ev.ammoType = ejectedAmmo;
    ev.flag = spent;
    ev.localPos = a.ejectionPort;
    ev.worldPos = transformPoint(weaponWorld, a.ejectionPort);
    ev.localVel = a.ejectionVel;
    ev.worldVel = transformDir(weaponWorld, a.ejectionVel);
    emit(ev);
}

void FirearmSystem::applyLeverPosition(FirearmState& w, float newPos,
                                       const avp::Matrix& weaponWorld, int hapticHand) {
    w.leverPos = std::clamp(newPos, 0.f, 1.f);

    if (w.leverPos > 0.85f && !w.leverLatchedOpen) {
        w.leverLatchedOpen = true;
        ejectChamber(w, weaponWorld);
        if (!w.safetyOn && w.hammer != HammerState::FullCock) {
            w.hammer = HammerState::FullCock;
            emitSimple(FirearmEventType::HammerCock, w.kind, w.selectedAmmo);
        }
        emitSimple(FirearmEventType::LeverOpen, w.kind, w.selectedAmmo);
        haptic(hapticHand, 0.50f, 24);
        haptic(hapticHand == 0 ? 1 : 0, 0.30f, 16);
    } else if (w.leverPos < 0.12f && w.leverLatchedOpen) {
        w.leverLatchedOpen = false;
        if (w.chamber == ChamberState::Empty && w.magCount > 0) {
            AmmoType next = w.magRounds[static_cast<std::size_t>(--w.magCount)];
            w.chamber = ChamberState::Live;
            w.chamberAmmo = next;
        }
        emitSimple(FirearmEventType::LeverClose, w.kind, w.chamberAmmo);
        haptic(hapticHand, 0.58f, 26);
        haptic(hapticHand == 0 ? 1 : 0, 0.38f, 20);
    }
    leverWasOpen_ = w.leverPos > 0.85f;
}

void FirearmSystem::applyBoltMotion(FirearmState& w, float newRotate, float newSlide,
                                    const avp::Matrix& weaponWorld, int hapticHand) {
    if (w.safetyOn && w.isInBattery()) {
        w.boltRotate = 0.f;
        w.boltSlide = 0.f;
        return;
    }

    float prevRot = w.boltRotate;
    float prevSlide = w.boltSlide;

    float clampedRot = std::clamp(newRotate, 0.f, 1.f);
    float clampedSlide = std::clamp(newSlide, 0.f, 1.f);

    if (prevSlide >= 0.08f) {
        clampedRot = 1.f;
    }
    if (clampedRot < 0.80f && prevSlide < 0.08f) {
        clampedSlide = 0.f;
    }
    if (clampedSlide >= 0.08f) {
        clampedRot = 1.f;
    }

    w.boltRotate = clampedRot;
    w.boltSlide = clampedSlide;

    if (prevRot <= 0.80f && w.boltRotate > 0.80f) {
        emitSimple(FirearmEventType::BoltLift, w.kind, w.selectedAmmo);
        haptic(hapticHand, 0.42f, 18);
    }

    if (w.boltSlide > 0.85f && !w.boltExtracted) {
        w.boltExtracted = true;
        ejectChamber(w, weaponWorld);
        if (w.hammer != HammerState::FullCock) {
            w.hammer = HammerState::FullCock;
            emitSimple(FirearmEventType::HammerCock, w.kind, w.selectedAmmo);
        }
        emitSimple(FirearmEventType::BoltBack, w.kind, w.selectedAmmo);
        haptic(hapticHand, 0.52f, 24);
        haptic(hapticHand == 0 ? 1 : 0, 0.30f, 16);
    }

    if (prevSlide >= 0.12f && w.boltSlide < 0.12f) {
        if (w.boltExtracted || prevSlide > 0.65f) {
            if (w.chamber == ChamberState::Empty && w.magInserted && w.magCount > 0) {
                AmmoType next = w.magRounds[static_cast<std::size_t>(--w.magCount)];
                w.chamber = ChamberState::Live;
                w.chamberAmmo = next;
            }
            w.boltExtracted = false;
            emitSimple(FirearmEventType::BoltForward, w.kind, w.chamberAmmo);
            haptic(hapticHand, 0.48f, 22);
        }
    }

    if (prevRot >= 0.15f && w.boltRotate < 0.15f && w.boltSlide < 0.10f) {
        emitSimple(FirearmEventType::BoltLock, w.kind, w.chamberAmmo);
        haptic(hapticHand, 0.60f, 26);
        haptic(hapticHand == 0 ? 1 : 0, 0.40f, 20);
    }

    boltWasLifted_ = w.boltRotate > 0.80f;
    boltWasBack_ = w.boltSlide > 0.85f;
}

void FirearmSystem::applyPumpPosition(FirearmState& w, float newTravel,
                                      const avp::Matrix& weaponWorld, int hapticHand) {
    float clamped = std::clamp(newTravel, 0.f, 1.f);

    if (w.slideLocked && w.pumpTravel < 0.12f) {
        if (clamped > 0.18f && prevPumpZone_ <= 0.18f) {
            haptic(hapticHand, 0.22f, 12);
        }
        prevPumpZone_ = clamped;
        w.pumpTravel = 0.f;
        return;
    }

    prevPumpZone_ = clamped;
    w.pumpTravel = clamped;

    if (w.pumpTravel > 0.85f && !w.pumpExtracted) {
        w.pumpExtracted = true;
        ejectChamber(w, weaponWorld);
        if (w.hammer != HammerState::FullCock) {
            w.hammer = HammerState::FullCock;
            emitSimple(FirearmEventType::HammerCock, w.kind, w.selectedAmmo);
        }
        if (!w.lifterLoaded && w.magCount > 0) {
            w.lifterAmmo = w.magRounds[static_cast<std::size_t>(--w.magCount)];
            w.lifterLoaded = true;
        }
        emitSimple(FirearmEventType::PumpBack, w.kind, w.selectedAmmo);
        haptic(hapticHand, 0.65f, 30);
        haptic(1, 0.42f, 22);
    } else if (w.pumpTravel < 0.12f && w.pumpExtracted) {
        w.pumpExtracted = false;
        if (w.chamber == ChamberState::Empty) {
            if (w.lifterLoaded) {
                w.chamber = ChamberState::Live;
                w.chamberAmmo = w.lifterAmmo;
                w.lifterLoaded = false;
            } else if (w.magCount > 0) {
                w.chamber = ChamberState::Live;
                w.chamberAmmo = w.magRounds[static_cast<std::size_t>(--w.magCount)];
            }
        }
        w.slideLocked = (w.hammer == HammerState::FullCock);
        emitSimple(FirearmEventType::PumpForward, w.kind, w.chamberAmmo);
        haptic(hapticHand, 0.70f, 32);
        haptic(1, 0.55f, 26);
    }
    pumpWasBack_ = w.pumpTravel > 0.85f;
}

bool FirearmSystem::toggleSafety() {
    auto& w = active();
    w.safetyOn = !w.safetyOn;
    if (w.kind == WeaponKind::LeverRifle) {
        if (w.safetyOn && w.hammer == HammerState::FullCock) {
            w.hammer = HammerState::HalfCock;
        } else if (!w.safetyOn && w.hammer == HammerState::HalfCock) {
            w.hammer = HammerState::FullCock;
        }
    }
    emitSimple(FirearmEventType::SafetyToggle, w.kind, w.selectedAmmo, w.safetyOn);
    haptic(0, 0.35f, 15);
    haptic(1, 0.25f, 12);
    return w.safetyOn;
}

void FirearmSystem::handlePhysicalHammerOrSafety(FirearmState& w, GrabZone zone) {
    if (w.kind == WeaponKind::LeverRifle && (zone == GrabZone::Safety || zone == GrabZone::Hammer)) {
        if (w.hammer == HammerState::Rest) {
            w.hammer = HammerState::FullCock;
            w.safetyOn = false;
            emitSimple(FirearmEventType::HammerCock, w.kind, w.selectedAmmo);
            haptic(0, 0.42f, 18);
            haptic(1, 0.28f, 14);
            return;
        }
        toggleSafety();
        if (!w.safetyOn && w.hammer == HammerState::FullCock) {
            emitSimple(FirearmEventType::HammerCock, w.kind, w.selectedAmmo);
        }
        return;
    }
    if (zone == GrabZone::Safety) {
        toggleSafety();
    }
}

bool FirearmSystem::triggerActionRelease() {
    auto& w = active();
    if (w.kind == WeaponKind::PumpShotgun) {
        if (!w.slideLocked) return false;
        w.slideLocked = false;
        emitSimple(FirearmEventType::SlideUnlock, w.kind, w.selectedAmmo);
        haptic(0, 0.38f, 18);
        haptic(1, 0.35f, 18);
        return true;
    }
    return false;
}

bool FirearmSystem::cycleShotgunAmmo() {
    auto& w = active();
    if (w.kind != WeaponKind::PumpShotgun) return false;
    w.selectedAmmo = nextShotgunAmmo(w.selectedAmmo);
    if (offhand_.carry == OffhandCarry::Cartridge) {
        offhand_.carryAmmo = w.selectedAmmo;
    }
    emitSimple(FirearmEventType::AmmoCycled, w.kind, w.selectedAmmo);
    haptic(0, 0.32f, 14);
    return true;
}

bool FirearmSystem::insertRoundIntoTubeOrMag(int gearIndex, AmmoType ammo) {
    auto& w = weapon(gearIndex);
    if (!ammoCompatibleWithGear(gearIndex, ammo)) return false;
    if (w.kind == WeaponKind::BoltRifle) {
        if (!w.magInserted || !w.isActionOpen()) return false;
    }
    if (w.magCount >= w.magCapacity) return false;

    w.magRounds[static_cast<std::size_t>(w.magCount++)] = ammo;
    if (w.kind == WeaponKind::LeverRifle || w.kind == WeaponKind::PumpShotgun) {
        w.loadingGateDepress = 1.f;
    }
    emitSimple(FirearmEventType::RoundInserted, w.kind, ammo, false);
    haptic(0, 0.42f, 20);
    haptic(1, 0.25f, 14);
    return true;
}

bool FirearmSystem::insertRoundIntoChamber(int gearIndex, AmmoType ammo) {
    auto& w = weapon(gearIndex);
    if (!ammoCompatibleWithGear(gearIndex, ammo)) return false;
    if (!w.isActionOpen() || w.chamber != ChamberState::Empty) return false;

    w.chamber = ChamberState::Live;
    w.chamberAmmo = ammo;
    emitSimple(FirearmEventType::RoundInserted, w.kind, ammo, true);
    haptic(0, 0.48f, 22);
    haptic(1, 0.30f, 16);
    return true;
}

bool FirearmSystem::detachMagazine(int gearIndex) {
    auto& w = weapon(gearIndex);
    if (w.kind != WeaponKind::BoltRifle || !w.magInserted) return false;

    w.magInserted = false;
    int rounds = w.magCount;
    for (int i = 0; i < rounds; ++i)
        carryMagStack_[static_cast<std::size_t>(i)] = w.magRounds[static_cast<std::size_t>(i)];
    w.magCount = 0;

    if (gearIndex == currentGear_) {
        if (offhand_.carry == OffhandCarry::Cartridge) {
            int s = beltSlotForAmmo(offhand_.carryAmmo);
            ++w.spareBySlot[s];
            w.syncSpareTotal();
        }
        offhand_.carry = OffhandCarry::Magazine;
        offhand_.carryAmmo = rounds > 0 ? carryMagStack_[static_cast<std::size_t>(rounds - 1)] : w.selectedAmmo;
        offhand_.carryMagRounds = rounds;
        offhand_.carryMagCapacity = w.magCapacity;
        offhand_.activeGrab = GrabZone::MagazineWell;
        magPouchArmed_ = true;
    }

    emitSimple(FirearmEventType::MagOut, w.kind, w.selectedAmmo);
    haptic(0, 0.52f, 26);
    haptic(1, 0.42f, 22);
    return true;
}

bool FirearmSystem::insertMagazine(int gearIndex, int rounds) {
    auto& w = weapon(gearIndex);
    if (w.kind != WeaponKind::BoltRifle || w.magInserted) return false;

    w.magInserted = true;
    w.magCount = std::clamp(rounds, 0, w.magCapacity);
    bool useCarryStack = (gearIndex == currentGear_ && offhand_.carry == OffhandCarry::Magazine &&
                          offhand_.carryMagRounds == w.magCount);
    for (int i = 0; i < w.magCount; ++i) {
        AmmoType a = useCarryStack ? carryMagStack_[static_cast<std::size_t>(i)] : w.selectedAmmo;
        if (!ammoCompatibleWithGear(gearIndex, a)) a = defaultAmmoForGear(gearIndex);
        w.magRounds[static_cast<std::size_t>(i)] = a;
    }

    if (gearIndex == currentGear_ && offhand_.carry == OffhandCarry::Magazine) {
        offhand_.carry = OffhandCarry::None;
        offhand_.carryMagRounds = 0;
        offhand_.activeGrab = GrabZone::None;
    }

    emitSimple(FirearmEventType::MagIn, w.kind, w.topMagAmmo());
    haptic(0, 0.62f, 30);
    haptic(1, 0.55f, 28);
    return true;
}

bool FirearmSystem::loadRoundIntoCarriedMag(AmmoType ammo) {
    auto& w = active();
    if (w.kind != WeaponKind::BoltRifle || offhand_.carry != OffhandCarry::Magazine) return false;
    if (offhand_.carryMagRounds >= offhand_.carryMagCapacity) return false;
    if (!ammoCompatibleWithGear(currentGear_, ammo)) ammo = w.selectedAmmo;
    int slot = beltSlotForAmmo(ammo);
    if (w.spareBySlot[slot] <= 0) {
        haptic(0, 0.12f, 16); // dull empty-pocket tap
        return false;
    }

    --w.spareBySlot[slot];
    w.syncSpareTotal();
    carryMagStack_[static_cast<std::size_t>(offhand_.carryMagRounds++)] = ammo;
    offhand_.carryAmmo = ammo;
    emitSimple(FirearmEventType::RoundInserted, w.kind, ammo, false);
    haptic(0, 0.36f, 16);
    return true;
}

bool FirearmSystem::loadRoundIntoCarriedMag() {
    return loadRoundIntoCarriedMag(active().selectedAmmo);
}

void FirearmSystem::applyRecoilImpulse(WeaponKind kind, AmmoType ammo,
                                       bool twoHanded, bool shoulderBraced) {
    const auto& spec = ballisticSpec(ammo);
    float scale = spec.recoilImpulse;
    if (twoHanded) scale *= 0.68f;
    if (shoulderBraced) scale *= 0.58f;

    recoil_.velZ += 0.52f * scale;
    recoil_.velPitch += 2.35f * scale;
    recoil_.velRoll += 0.32f * scale * (kind == WeaponKind::PumpShotgun ? 1.f : -0.7f);
}

void FirearmSystem::stepRecoil(float dt, bool twoHanded, bool shoulderBraced) {
    if (dt <= 0.f) return;
    int steps = std::max(1, static_cast<int>(std::ceil(dt / (1.f / 120.f))));
    float h = dt / static_cast<float>(steps);

    float kZ = (twoHanded || shoulderBraced) ? 260.f : 185.f;
    float cZ = 2.f * 0.84f * std::sqrt(kZ);
    float kP = (shoulderBraced ? 215.f : 140.f) * (twoHanded ? 1.25f : 1.0f);
    float cP = 2.f * 0.82f * std::sqrt(kP);
    float kR = 165.f;
    float cR = 2.f * 0.86f * std::sqrt(kR);

    for (int i = 0; i < steps; ++i) {
        float aZ = -kZ * recoil_.kickZ - cZ * recoil_.velZ;
        recoil_.velZ += aZ * h;
        recoil_.kickZ = std::clamp(recoil_.kickZ + recoil_.velZ * h, -0.010f, 0.085f);

        float aP = -kP * recoil_.pitchRad - cP * recoil_.velPitch;
        recoil_.velPitch += aP * h;
        recoil_.pitchRad = std::clamp(recoil_.pitchRad + recoil_.velPitch * h, -0.12f, 0.42f);

        float aR = -kR * recoil_.rollRad - cR * recoil_.velRoll;
        recoil_.velRoll += aR * h;
        recoil_.rollRad = std::clamp(recoil_.rollRad + recoil_.velRoll * h, -0.18f, 0.18f);
    }

    if (std::abs(recoil_.kickZ) < 1e-5f && std::abs(recoil_.velZ) < 1e-4f) {
        recoil_.kickZ = 0.f;
        recoil_.velZ = 0.f;
    }
    if (std::abs(recoil_.pitchRad) < 1e-5f && std::abs(recoil_.velPitch) < 1e-4f) {
        recoil_.pitchRad = 0.f;
        recoil_.velPitch = 0.f;
    }
    if (std::abs(recoil_.rollRad) < 1e-5f && std::abs(recoil_.velRoll) < 1e-4f) {
        recoil_.rollRad = 0.f;
        recoil_.velRoll = 0.f;
    }
}

void FirearmSystem::handleFire(FirearmState& w, const FirearmInput& in) {
    if (!w.triggerReset) return;
    w.triggerReset = false;

    if (!w.canFire()) {
        if (!w.safetyOn && w.isInBattery() && w.hammer == HammerState::FullCock) {
            w.hammer = HammerState::Rest;
            if (w.kind == WeaponKind::PumpShotgun) {
                w.slideLocked = false;
            }
        }
        emitSimple(FirearmEventType::DryFire, w.kind, w.selectedAmmo);
        haptic(1, 0.25f, 14);
        return;
    }

    AmmoType firedAmmo = w.chamberAmmo;
    w.chamber = ChamberState::Spent;
    w.hammer = HammerState::Rest;
    if (w.kind == WeaponKind::PumpShotgun) {
        w.slideLocked = false;
    }

    avp::Matrix recoilWorld = avp::multiply(in.weaponPose, recoil_.localOffset());
    iron::Vec3 muzzleLocal = in.hasCustomMuzzle ? in.customMuzzleLocal : muzzleLocalPos(currentGear_);
    iron::Vec3 muzzleWorld = transformPoint(recoilWorld, muzzleLocal);

    // Apply iron-sight zero elevation pitch so barrel converges onto iron sightline at zeroRangeMeters(w.kind)
    float zeroPitch = zeroElevationRad(w.kind);
    iron::Vec3 localDir{0.f, std::sin(zeroPitch), -std::cos(zeroPitch)};
    iron::Vec3 muzzleDir = normalizeOr(transformDir(recoilWorld, localDir), {0.f, 0.f, -1.f});

    FirearmEvent ev{};
    ev.type = FirearmEventType::ShotFired;
    ev.weapon = w.kind;
    ev.ammoType = firedAmmo;
    ev.localPos = muzzleLocal;
    ev.worldPos = muzzleWorld;
    ev.worldDir = muzzleDir;
    emit(ev);

    bool twoHanded = offhand_.forendTwoHanded;
    bool braced = in.shoulderBraced;
    applyRecoilImpulse(w.kind, firedAmmo, twoHanded, braced);

    float amp = std::clamp(0.65f + 0.22f * ballisticSpec(firedAmmo).recoilImpulse, 0.70f, 1.0f);
    haptic(1, amp, 55);
    if (twoHanded) haptic(0, amp * 0.65f, 40);
}

void FirearmSystem::updateOffhandCarry(FirearmState& w, const FirearmInput& in, iron::Vec3 leftLocal) {
    const auto& a = firearmAnchors(w.kind);

    if (offhand_.carry == OffhandCarry::Cartridge) {
        float dEject = iron::length(leftLocal - a.ejectionPort);
        float dLoad = iron::length(leftLocal - a.loadingPort);

        if (w.isActionOpen() && w.chamber == ChamberState::Empty && dEject < 0.11f) {
            if (insertRoundIntoChamber(currentGear_, offhand_.carryAmmo)) {
                offhand_.carry = OffhandCarry::None;
                offhand_.activeGrab = GrabZone::None;
                transferArmed_ = false;
                return;
            }
        }

        if (dLoad < 0.11f) {
            if (insertRoundIntoTubeOrMag(currentGear_, offhand_.carryAmmo)) {
                offhand_.carry = OffhandCarry::None;
                offhand_.activeGrab = GrabZone::None;
                transferArmed_ = false;
                return;
            }
        }
    } else if (offhand_.carry == OffhandCarry::Magazine) {
        float dMagwell = iron::length(leftLocal - a.magwell);
        if (dMagwell > 0.16f) transferArmed_ = true;

        if (transferArmed_ && !w.magInserted && dMagwell < 0.105f) {
            insertMagazine(currentGear_, offhand_.carryMagRounds);
            transferArmed_ = false;
            return;
        }

        float dPouch = iron::length(in.left.pos - in.pouchPos);
        if (dPouch > 0.28f) magPouchArmed_ = true;
        if (isInHipPouchVolume(in, in.left.pos) && (magPouchArmed_ || in.left.triggerPressed)) {
            int slot = beltPouchSlot(in, in.left.pos);
            AmmoType slotAmmo = ammoForBeltSlot(w.kind, slot);
            if (loadRoundIntoCarriedMag(slotAmmo)) {
                w.selectedAmmo = slotAmmo;
                magPouchArmed_ = false;
            }
        }
    }
}

void FirearmSystem::updateRightHandAction(FirearmState& w, const FirearmInput& in, iron::Vec3 rightLocal) {
    rightHand_.hasIkTarget = false;

    if (!in.right.valid || !offhand_.forendTwoHanded ||
        (w.kind != WeaponKind::LeverRifle && w.kind != WeaponKind::BoltRifle)) {
        if (rightHand_.operatingAction) {
            rightHand_.operatingAction = false;
            rightHand_.activeAction = GrabZone::None;
            w.triggerReset = false;
        }
        return;
    }

    bool rightGripFree = !in.right.squeezeHeld && in.right.squeeze < 0.25f;
    bool rightTriggerEngaged = in.right.triggerPressed || in.right.triggerHeld || in.right.trigger > 0.65f;
    bool rightTriggerReleased = !in.right.triggerPressed && !in.right.triggerHeld && in.right.trigger < 0.35f;
    bool rightReGrasped = in.right.squeezeHeld || in.right.squeeze > 0.45f;

    if (w.kind == WeaponKind::LeverRifle) {
        // Lever-Action right-hand cycling: engage ONLY when forendTwoHanded + right grip released
        // + right trigger held + trigger was cleanly cleared (w.triggerReset == true).
        if (!rightHand_.operatingAction) {
            if (rightGripFree && rightTriggerEngaged && w.triggerReset &&
                offhand_.activeGrab == GrabZone::Forend) {
                rightHand_.operatingAction = true;
                rightHand_.activeAction = GrabZone::LeverLoop;
                rightGrabStartLocal_ = rightLocal;
                rightGrabStartAction_ = w.leverPos;
                haptic(1, 0.20f, 10);
            }
        } else if (rightHand_.activeAction == GrabZone::LeverLoop) {
            if (rightReGrasped || rightTriggerReleased) {
                rightHand_.operatingAction = false;
                rightHand_.activeAction = GrabZone::None;
                w.triggerReset = false;
                return;
            }
        }

        if (rightHand_.operatingAction && rightHand_.activeAction == GrabZone::LeverLoop) {
            iron::Vec3 d = rightLocal - rightGrabStartLocal_;
            constexpr iron::Vec3 swingDir{0.f, -0.60f, -0.80f};
            float target = rightGrabStartAction_ + dot3(d, swingDir) / 0.115f;
            applyLeverPosition(w, target, in.weaponPose, 1);
            rightHand_.hasIkTarget = true;
            rightHand_.ikLocalPos = grabZoneLocalAnchor(0, GrabZone::LeverLoop);
            rightHand_.ikWorldPos = transformPoint(avp::multiply(in.weaponPose, recoil_.localOffset()),
                                                   rightHand_.ikLocalPos);
        }
        return;
    }

    if (w.kind == WeaponKind::BoltRifle) {
        // Bolt-Action right-hand 4-stage cycling: same grip-released + trigger-held + triggerReset gate!
        if (!rightHand_.operatingAction) {
            if (rightGripFree && rightTriggerEngaged && w.triggerReset &&
                offhand_.activeGrab == GrabZone::Forend) {
                rightHand_.operatingAction = true;
                rightHand_.activeAction = GrabZone::BoltHandle;
                rightGrabStartLocal_ = rightLocal;
                rightGrabStartAction_ = w.boltSlide;
                rightGrabStartRotate_ = w.boltRotate;
                haptic(1, 0.22f, 10);
            }
        } else if (rightHand_.activeAction == GrabZone::BoltHandle) {
            if (rightReGrasped || rightTriggerReleased) {
                rightHand_.operatingAction = false;
                rightHand_.activeAction = GrabZone::None;
                w.triggerReset = false;
                return;
            }
        }

        if (rightHand_.operatingAction && rightHand_.activeAction == GrabZone::BoltHandle) {
            float relLift = rightGrabStartRotate_ + (rightLocal.y - rightGrabStartLocal_.y) / 0.050f;
            float relSlide = rightGrabStartAction_ + (rightLocal.z - rightGrabStartLocal_.z) / kBoltSlideMaxM;
            float rotCmd = (w.boltSlide < 0.08f) ? relLift : 1.f;
            float slideCmd = (w.boltRotate >= 0.80f || rotCmd >= 0.80f) ? relSlide : 0.f;
            applyBoltMotion(w, rotCmd, slideCmd, in.weaponPose, 1);
            rightHand_.hasIkTarget = true;
            rightHand_.ikLocalPos = grabZoneLocalAnchor(1, GrabZone::BoltHandle);
            rightHand_.ikWorldPos = transformPoint(avp::multiply(in.weaponPose, recoil_.localOffset()),
                                                   rightHand_.ikLocalPos);
        }
        return;
    }
}

void FirearmSystem::update(const FirearmInput& in, float dt) {
    clearEvents();
    auto& w = active();

    if (w.loadingGateDepress > 0.f && dt > 0.f) {
        w.loadingGateDepress = std::max(0.f, w.loadingGateDepress - dt * 4.5f);
    }

    // While stashed on behind-shoulder sling: suppress all weapon interaction & watch for recovery
    if (weaponStashed_) {
        offhand_ = {};
        offhand_.disengageVirtualStock = true;
        rightHand_ = {};
        stepRecoil(dt, false, false);

        if (in.focused && in.right.valid && !in.dominantOccupiedExternally) {
            bool inSlingZone = iron::length(in.right.pos - in.weaponSlingPos) <= 0.22f;
            if (inSlingZone && !slingHovered_) {
                haptic(1, 0.14f, 8);
            }
            slingHovered_ = inSlingZone;
            if (inSlingZone && (in.right.squeezePressed || in.right.squeezeHeld)) {
                weaponStashed_ = false;
                stashReleaseTimer_ = 0.f;
                slingHovered_ = false;
                w.triggerReset = false;
                offhand_.disengageVirtualStock = shouldDisengageVirtualStock();
                emitSimple(FirearmEventType::WeaponUnstashed, w.kind, w.selectedAmmo);
                haptic(1, 0.36f, 28);
            }
        } else {
            slingHovered_ = false;
        }
        return;
    }

    avp::Matrix invWeapon = avp::inverseRigid(in.weaponPose);
    bool leftAvailable = in.left.valid && !in.offhandOccupiedExternally;
    iron::Vec3 leftLocal = leftAvailable ? transformPoint(invWeapon, in.left.pos) : iron::Vec3{0.f, 0.f, 10.f};
    iron::Vec3 rightLocal = in.right.valid ? transformPoint(invWeapon, in.right.pos) : iron::Vec3{0.f, 0.f, 10.f};

    // Update hovered grab zone & generalized 3-pocket waist belt hover for ALL 3 firearms
    GrabZone prevHover = offhand_.hoveredZone;
    int prevSlot = offhand_.hoveredPouchSlot;
    offhand_.hoveredPouchSlot = -1;

    if (leftAvailable && offhand_.activeGrab == GrabZone::None && offhand_.carry == OffhandCarry::None) {
        offhand_.hoveredZone = probeGrabZone(currentGear_, leftLocal);
        if (offhand_.hoveredZone == GrabZone::None && isInHipPouchVolume(in, in.left.pos)) {
            offhand_.hoveredZone = GrabZone::AmmoPouch;
            int slot = beltPouchSlot(in, in.left.pos);
            offhand_.hoveredPouchSlot = slot;
            if (slot != prevSlot) {
                AmmoType slotAmmo = ammoForBeltSlot(w.kind, slot);
                if (w.selectedAmmo != slotAmmo) {
                    w.selectedAmmo = slotAmmo;
                    emitSimple(FirearmEventType::AmmoCycled, w.kind, slotAmmo);
                }
                haptic(0, 0.18f, 8);
            }
        }
    } else {
        offhand_.hoveredZone = GrabZone::None;
    }
    if (offhand_.hoveredZone != prevHover && offhand_.hoveredZone != GrabZone::None) {
        FirearmEvent ev{};
        ev.type = FirearmEventType::GrabZoneChanged;
        ev.weapon = w.kind;
        ev.grabZone = offhand_.hoveredZone;
        emit(ev);
        if (offhand_.hoveredZone != GrabZone::AmmoPouch) {
            haptic(0, 0.14f, 8); // haptics-only subtle interaction highlight
        }
    }

    // Physical pinch/squeeze on small mechanical switches (Safety / Hammer / ActionRelease)
    bool physicalSwitchActuated = false;
    if (leftAvailable && offhand_.carry == OffhandCarry::None && offhand_.activeGrab == GrabZone::None &&
        (in.left.squeezePressed || in.left.triggerPressed)) {
        GrabZone hit = probeGrabZone(currentGear_, leftLocal);
        if (hit == GrabZone::Safety || hit == GrabZone::Hammer) {
            handlePhysicalHammerOrSafety(w, hit);
            physicalSwitchActuated = true;
        } else if (hit == GrabZone::ActionRelease && w.kind == WeaponKind::PumpShotgun) {
            triggerActionRelease();
            physicalSwitchActuated = true;
        }
    }

    // Handle offhand squeeze rising edge (grab weapon part OR draw ammo/mag from physical 3-pocket waist belt)
    if (leftAvailable && in.left.squeezePressed && !physicalSwitchActuated) {
        GrabZone hit = probeGrabZone(currentGear_, leftLocal);
        if (hit == GrabZone::MagazineWell && w.kind == WeaponKind::BoltRifle && w.magInserted) {
            detachMagazine(currentGear_);
            transferArmed_ = false;
        } else if (hit != GrabZone::None && hit != GrabZone::Safety &&
                   hit != GrabZone::Hammer && hit != GrabZone::ActionRelease) {
            offhand_.activeGrab = hit;
            grabStartLocal_ = leftLocal;
            if (w.kind == WeaponKind::PumpShotgun) grabStartAction_ = w.pumpTravel;
            else if (w.kind == WeaponKind::LeverRifle) grabStartAction_ = w.leverPos;
            else if (w.kind == WeaponKind::BoltRifle) {
                grabStartAction_ = w.boltSlide;
                grabStartRotate_ = w.boltRotate;
            }
            FirearmEvent ev{};
            ev.type = FirearmEventType::GrabZoneChanged;
            ev.weapon = w.kind;
            ev.grabZone = hit;
            emit(ev);
            haptic(0, 0.26f, 12);
        } else if (isInHipPouchVolume(in, in.left.pos)) {
            int slot = beltPouchSlot(in, in.left.pos);
            AmmoType slotAmmo = ammoForBeltSlot(w.kind, slot);
            if (w.kind == WeaponKind::BoltRifle && !w.magInserted && w.spareMags > 0) {
                if (w.spareBySlot[slot] > 0) {
                    int load = std::min(w.magCapacity, w.spareBySlot[slot]);
                    w.spareBySlot[slot] -= load;
                    w.syncSpareTotal();
                    --w.spareMags;
                    w.selectedAmmo = slotAmmo;
                    for (int i = 0; i < load; ++i)
                        carryMagStack_[static_cast<std::size_t>(i)] = slotAmmo;
                    offhand_.carry = OffhandCarry::Magazine;
                    offhand_.carryAmmo = slotAmmo;
                    offhand_.carryMagRounds = load;
                    offhand_.carryMagCapacity = w.magCapacity;
                    offhand_.activeGrab = GrabZone::AmmoPouch;
                    transferArmed_ = true;
                    magPouchArmed_ = false;
                    haptic(0, 0.38f, 18);
                } else {
                    haptic(0, 0.12f, 16); // dull empty-pocket tap
                }
            } else if (w.spareBySlot[slot] > 0) {
                if (w.selectedAmmo != slotAmmo) {
                    w.selectedAmmo = slotAmmo;
                    emitSimple(FirearmEventType::AmmoCycled, w.kind, slotAmmo);
                }
                offhand_.hoveredPouchSlot = slot;
                --w.spareBySlot[slot];
                w.syncSpareTotal();
                offhand_.carry = OffhandCarry::Cartridge;
                offhand_.carryAmmo = slotAmmo;
                offhand_.activeGrab = GrabZone::AmmoPouch;
                transferArmed_ = true;
                FirearmEvent ev{};
                ev.type = FirearmEventType::GrabZoneChanged;
                ev.weapon = w.kind;
                ev.grabZone = GrabZone::AmmoPouch;
                emit(ev);
                haptic(0, 0.30f, 15);
            } else {
                haptic(0, 0.12f, 16); // dull empty-pocket tap: refuse draw when slot is empty
            }
        }
    }

    // Handle offhand squeeze release (or external offhand yield to map/compass/wind gesture)
    if (!leftAvailable || in.left.squeezeReleased || !in.left.squeezeHeld) {
        if (offhand_.carry == OffhandCarry::Cartridge) {
            int s = beltSlotForAmmo(offhand_.carryAmmo);
            ++w.spareBySlot[s];
            w.syncSpareTotal();
            offhand_.carry = OffhandCarry::None;
        } else if (offhand_.carry == OffhandCarry::Magazine) {
            float dMagwell = iron::length(leftLocal - firearmAnchors(w.kind).magwell);
            if (leftAvailable && !w.magInserted && dMagwell < 0.13f) {
                insertMagazine(currentGear_, offhand_.carryMagRounds);
            } else {
                for (int i = 0; i < offhand_.carryMagRounds; ++i) {
                    int s = beltSlotForAmmo(carryMagStack_[static_cast<std::size_t>(i)]);
                    ++w.spareBySlot[s];
                }
                w.syncSpareTotal();
                ++w.spareMags;
                offhand_.carry = OffhandCarry::None;
                offhand_.carryMagRounds = 0;
            }
        }
        if (offhand_.activeGrab != GrabZone::None) {
            offhand_.activeGrab = GrabZone::None;
            FirearmEvent ev{};
            ev.type = FirearmEventType::GrabZoneChanged;
            ev.weapon = w.kind;
            ev.grabZone = GrabZone::None;
            emit(ev);
        }
    }

    // Active offhand manipulation
    offhand_.forendTwoHanded = false;
    offhand_.hasIkTarget = false;

    if (leftAvailable && in.left.squeezeHeld) {
        if (offhand_.carry != OffhandCarry::None) {
            updateOffhandCarry(w, in, leftLocal);
        } else if (offhand_.activeGrab == GrabZone::Forend) {
            offhand_.forendTwoHanded = true;
            if (w.kind == WeaponKind::PumpShotgun) {
                if (w.slideLocked && w.pumpTravel < 0.05f) {
                    // Continuously re-anchor forend origin while slide is locked so pre-fire
                    // shoulder/stance preload never trips pumpTravel > 0 the instant a shot fires.
                    grabStartLocal_ = leftLocal;
                    grabStartAction_ = 0.f;
                    applyPumpPosition(w, 0.f, in.weaponPose, 0);
                } else {
                    float deltaZ = leftLocal.z - grabStartLocal_.z;
                    float target = grabStartAction_ + deltaZ / kPumpTravelMaxM;
                    applyPumpPosition(w, target, in.weaponPose, 0);
                }
            }
            offhand_.hasIkTarget = true;
            offhand_.ikLocalPos = grabZoneLocalAnchor(currentGear_, GrabZone::Forend);
            offhand_.ikWorldPos = transformPoint(avp::multiply(in.weaponPose, recoil_.localOffset()),
                                                 offhand_.ikLocalPos);
        } else if (offhand_.activeGrab == GrabZone::LeverLoop && w.kind == WeaponKind::LeverRifle) {
            iron::Vec3 d = leftLocal - grabStartLocal_;
            constexpr iron::Vec3 swingDir{0.f, -0.60f, -0.80f};
            float target = grabStartAction_ + dot3(d, swingDir) / 0.115f;
            applyLeverPosition(w, target, in.weaponPose, 0);
            offhand_.hasIkTarget = true;
            offhand_.ikLocalPos = grabZoneLocalAnchor(currentGear_, GrabZone::LeverLoop);
            offhand_.ikWorldPos = transformPoint(avp::multiply(in.weaponPose, recoil_.localOffset()),
                                                 offhand_.ikLocalPos);
        } else if (offhand_.activeGrab == GrabZone::BoltHandle && w.kind == WeaponKind::BoltRifle) {
            float relLift = grabStartRotate_ + (leftLocal.y - grabStartLocal_.y) / 0.050f;
            float relSlide = grabStartAction_ + (leftLocal.z - grabStartLocal_.z) / kBoltSlideMaxM;
            float rotCmd = (w.boltSlide < 0.08f) ? relLift : 1.f;
            float slideCmd = (w.boltRotate >= 0.80f || rotCmd >= 0.80f) ? relSlide : 0.f;
            applyBoltMotion(w, rotCmd, slideCmd, in.weaponPose, 0);
            offhand_.hasIkTarget = true;
            offhand_.ikLocalPos = grabZoneLocalAnchor(currentGear_, GrabZone::BoltHandle);
            offhand_.ikWorldPos = transformPoint(avp::multiply(in.weaponPose, recoil_.localOffset()),
                                                 offhand_.ikLocalPos);
        }
    }

    // Update 3D floating ammo-type guide popup metadata (belt hover OR carrying round)
    offhand_.showAmmoGuide = false;
    offhand_.ammoGuideSlot = -1;
    if (leftAvailable && offhand_.carry == OffhandCarry::Cartridge) {
        int slot = beltSlotForAmmo(offhand_.carryAmmo);
        offhand_.showAmmoGuide = true;
        offhand_.ammoGuideWorldPos = in.left.pos;
        offhand_.ammoGuideType = offhand_.carryAmmo;
        offhand_.ammoGuideSpare = w.spareBySlot[slot];
        offhand_.ammoGuideSlot = -1;
    } else if (leftAvailable && offhand_.hoveredZone == GrabZone::AmmoPouch &&
               offhand_.hoveredPouchSlot >= 0) {
        int slot = offhand_.hoveredPouchSlot;
        offhand_.showAmmoGuide = true;
        offhand_.ammoGuideSlot = slot;
        offhand_.ammoGuideWorldPos = beltSlotWorldPos(in, slot);
        offhand_.ammoGuideType = ammoForBeltSlot(w.kind, slot);
        offhand_.ammoGuideSpare = w.spareBySlot[slot];
    }

    // Clear triggerReset only when right trigger is genuinely released while not operating action
    bool triggerCleanlyReleased = in.right.valid && !in.right.triggerHeld &&
                                  !in.right.triggerPressed && in.right.trigger < 0.25f;
    if (triggerCleanlyReleased && !rightHand_.operatingAction) {
        w.triggerReset = true;
    }

    // Physical right-hand lever/bolt cycling (grip released + trigger held + triggerReset)
    bool wasRightOperating = rightHand_.operatingAction;
    updateRightHandAction(w, in, rightLocal);
    if (wasRightOperating && !rightHand_.operatingAction) {
        w.triggerReset = false;
    }

    offhand_.disengageVirtualStock = shouldDisengageVirtualStock();

    // Dominant-hand trigger handling (suppressed while wading in water, operating/exiting action,
    // or while two-handed with right grip released on Lever/Bolt which belongs to action cycling)
    if (in.right.valid) {
        bool rightGripFree = !in.right.squeezeHeld && in.right.squeeze < 0.25f;
        bool actionCycleZone = offhand_.forendTwoHanded && rightGripFree &&
                               (w.kind == WeaponKind::LeverRifle || w.kind == WeaponKind::BoltRifle);
        bool triggerPulled = in.right.triggerPressed || (in.right.trigger > 0.72f && w.triggerReset);
        if (!rightHand_.operatingAction && !wasRightOperating && !actionCycleZone && triggerPulled) {
            if (in.inWater) {
                if (w.triggerReset) {
                    w.triggerReset = false;
                    haptic(1, 0.10f, 18); // soft dull tap: cannot fire while wading in water
                }
            } else {
                bool wasSlideLocked = (w.kind == WeaponKind::PumpShotgun && w.slideLocked);
                handleFire(w, in);
                if (wasSlideLocked && !w.slideLocked && offhand_.activeGrab == GrabZone::Forend) {
                    grabStartLocal_ = leftLocal;
                    grabStartAction_ = 0.f;
                }
                offhand_.disengageVirtualStock = shouldDisengageVirtualStock();
            }
        }
    }

    stepRecoil(dt, offhand_.forendTwoHanded, in.shoulderBraced);

    // Shoulder-sling stashing: when safety is ON and BOTH grips are intentionally released for 0.22s
    bool canStash = w.safetyOn && in.focused && dt > 0.f &&
                    !in.right.squeezeHeld && !in.left.squeezeHeld &&
                    !rightHand_.operatingAction && !in.right.triggerHeld &&
                    offhand_.activeGrab == GrabZone::None;
    if (canStash) {
        stashReleaseTimer_ += dt;
        if (stashReleaseTimer_ >= 0.22f) {
            setWeaponStashed(true);
            emitSimple(FirearmEventType::WeaponStashed, w.kind, w.selectedAmmo);
            haptic(1, 0.28f, 24);
        }
    } else {
        stashReleaseTimer_ = 0.f;
    }
}

void FirearmSystem::syncToKits(std::array<Loadout, 3>& kits) const {
    for (int i = 0; i < 3; ++i) {
        const auto& w = weapons_[static_cast<std::size_t>(i)];
        kits[static_cast<std::size_t>(i)] = {w.totalLoaded(), w.spareAmmo};
    }
}

// ---------------------------------------------------------------------------
// Comprehensive Physical-Only + Multi-Ammo + Zeroing Unit Test Suite
// ---------------------------------------------------------------------------
bool testFirearms() {
    auto fail = [](const char* msg) {
        std::cerr << "testFirearms FAILED: " << msg << "\n";
        return false;
    };
    auto hasEvent = [](const FirearmSystem& sys, FirearmEventType t) {
        for (const auto& e : sys.events())
            if (e.type == t) return true;
        return false;
    };

    // -----------------------------------------------------------------------
    // 0. Button-Lockout Regression: weapon buttons MUST NOT operate firearms!
    // -----------------------------------------------------------------------
    {
        FirearmSystem sys;
        for (int g = 0; g < 3; ++g) {
            sys.equip(g);
            const auto& w = sys.active();
            bool safeBefore = w.safetyOn;
            bool lockBefore = w.slideLocked;
            AmmoType ammoBefore = w.selectedAmmo;
            bool magBefore = w.magInserted;

            FirearmInput in{};
            in.right.valid = true;
            in.right.squeezeHeld = true;
            in.right.facePrimary = true;
            in.right.faceSecondary = true;
            in.right.faceSecondaryHeld = true;
            in.right.angVel = {-10.f, 0.f, 0.f};
            in.left.valid = true;
            in.left.pos = {-0.5f, -0.5f, 0.5f};
            in.left.facePrimary = true;
            in.left.faceSecondary = true;
            in.toggleSafety = true;
            in.actionRelease = true;
            in.cycleAmmo = true;
            in.quickActionMode = true;
            sys.update(in, 1.f / 60.f);

            if (w.safetyOn != safeBefore) return fail("button toggled safety!");
            if (w.slideLocked != lockBefore) return fail("button unlocked shotgun slide!");
            if (w.selectedAmmo != ammoBefore) return fail("button cycled ammo!");
            if (w.magInserted != magBefore) return fail("button detached magazine!");
            if (w.leverPos > 0.01f || w.boltRotate > 0.01f || w.boltSlide > 0.01f)
                return fail("button moved action!");
        }
    }

    // -----------------------------------------------------------------------
    // 0b. Generalized 3-Pocket Waist Belt + 3D Ammo Guide Popup for ALL 3 Firearms
    // -----------------------------------------------------------------------
    {
        FirearmSystem sys;
        for (int g = 0; g < 3; ++g) {
            sys.equip(g);
            auto kind = static_cast<WeaponKind>(g);
            FirearmInput in{};
            in.headPos = {0.f, 1.6f, 0.f};
            in.shoulderPos = {0.20f, 1.40f, 0.f}; // +X right
            in.pouchPos = {0.f, 1.0f, -0.15f};
            in.right.valid = true;
            in.right.squeezeHeld = true;
            in.left.valid = true;

            constexpr std::array<float, 3> offsets{{-0.085f, 0.f, +0.085f}};
            for (int slot = 0; slot < 3; ++slot) {
                AmmoType expected = ammoForBeltSlot(kind, slot);
                // Hover pocket -> showAmmoGuide active with exact pocket world pos & ammo type
                in.left.pos = {in.pouchPos.x + offsets[slot], in.pouchPos.y, in.pouchPos.z};
                in.left.squeezePressed = false;
                in.left.squeezeHeld = false;
                sys.update(in, 1.f / 90.f);
                const auto& oh = sys.offhand();
                if (!oh.showAmmoGuide || oh.ammoGuideSlot != slot || oh.ammoGuideType != expected)
                    return fail("belt hover ammo guide state mismatch");
                if (std::abs(oh.ammoGuideWorldPos.x - (in.pouchPos.x + offsets[slot])) > 1e-4f)
                    return fail("belt hover ammoGuideWorldPos mismatch");

                // Squeeze -> draws exact ammo type and switches guide to carrying (-1)
                in.left.squeezePressed = true;
                in.left.squeezeHeld = true;
                sys.update(in, 1.f / 90.f);
                if (sys.offhand().carry != OffhandCarry::Cartridge ||
                    sys.offhand().carryAmmo != expected ||
                    !sys.offhand().showAmmoGuide ||
                    sys.offhand().ammoGuideSlot != -1 ||
                    sys.offhand().ammoGuideType != expected)
                    return fail("belt draw ammo type or carrying guide mismatch");

                // Release returns round to spare cleanly
                in.left.squeezePressed = false;
                in.left.squeezeHeld = false;
                sys.update(in, 1.f / 90.f);
            }
        }
    }

    // -----------------------------------------------------------------------
    // 0c. Iron-Sight Zero Elevation Accuracy across all 3 Firearms
    // -----------------------------------------------------------------------
    {
        for (int g = 0; g < 3; ++g) {
            auto kind = static_cast<WeaponKind>(g);
            float theta = zeroElevationRad(kind);
            if (!(theta > 0.0001f && theta < 0.03f))
                return fail("zeroElevationRad out of plausible range");

            AmmoType zeroAmmo = (g == 0) ? AmmoType::Rifle3030FN150
                              : (g == 1 ? AmmoType::Rifle303SP180 : AmmoType::ShotgunSlug);
            const auto& spec = ballisticSpec(zeroAmmo);
            float y = simulateHeightAtRange(theta, spec.muzzleSpeed, spec.drag, zeroRangeMeters(kind));
            float expectedY = sightHeightOverBore(kind);
            if (std::abs(y - expectedY) > 0.002f)
                return fail("zeroElevationRad trajectory did not converge on iron sightline");
        }
    }

    // -----------------------------------------------------------------------
    // 1. Pump-Action Shotgun (gear[2]): physical safety, slide lock, physical
    //    action-release tab, short-stroke, full rack, open-port load, mixed tube
    // -----------------------------------------------------------------------
    {
        FirearmSystem sys;
        sys.equip(2);
        auto& w = sys.active();
        if (w.kind != WeaponKind::PumpShotgun) return fail("pump equip kind");
        if (!w.canFire() || !w.slideLocked) return fail("pump initial ready+slideLocked");

        FirearmInput in{};
        in.headPos = {0.f, 1.6f, 0.f};
        in.shoulderPos = {0.20f, 1.40f, 0.f};
        in.pouchPos = {0.f, 1.0f, -0.15f};
        in.right.valid = true;
        in.right.squeezeHeld = true;
        in.left.valid = true;
        // Exact visual shotgun safety pin location (#174/#177): must resolve to Safety (never ActionRelease)
        const iron::Vec3 shotgunSafetyPos{0.0f, 0.0560f, -0.0300f};
        if (sys.probeGrabZone(2, shotgunSafetyPos) != GrabZone::Safety)
            return fail("pump safety probe at {0, 0.0560, -0.0300} did not resolve to Safety");
        in.left.pos = shotgunSafetyPos;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (!w.safetyOn || w.canFire() || !hasEvent(sys, FirearmEventType::SafetyToggle))
            return fail("pump physical safety ON failed");

        in.left.squeezePressed = false;
        in.left.squeezeHeld = false;
        in.right.triggerPressed = true;
        in.right.triggerHeld = true;
        sys.update(in, 1.f / 90.f);
        if (hasEvent(sys, FirearmEventType::ShotFired) || !hasEvent(sys, FirearmEventType::DryFire))
            return fail("pump fired while physically on safe");

        in.right.triggerPressed = false;
        in.right.triggerHeld = false;
        in.left.pos = shotgunSafetyPos;
        in.left.triggerPressed = true;
        sys.update(in, 1.f / 90.f);
        in.left.triggerPressed = false;
        if (w.safetyOn || !w.canFire()) return fail("pump physical safety OFF failed");

        // Slide lock prevents pumping live cocked shell without physical action-release
        in.left.pos = firearmAnchors(WeaponKind::PumpShotgun).forend;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        in.left.squeezePressed = false;
        in.left.pos.z += 0.095f;
        sys.update(in, 1.f / 90.f);
        if (w.pumpTravel > 0.01f || sys.isPumpingShotgun())
            return fail("pump moved despite slide lock");

        // Physical ActionRelease tab unlocks slide
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);
        in.left.pos = firearmAnchors(WeaponKind::PumpShotgun).actionRelease;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (w.slideLocked || !hasEvent(sys, FirearmEventType::SlideUnlock))
            return fail("pump physical action-release tab failed");
        in.left.squeezePressed = false;
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);

        // Rack back 0.088m along mag-tube rail -> isPumpingShotgun() true & ejects live shell
        in.left.pos = firearmAnchors(WeaponKind::PumpShotgun).forend;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        in.left.squeezePressed = false;
        in.left.pos.z += 0.088f;
        sys.update(in, 1.f / 90.f);
        bool ejectedLive = false;
        for (const auto& e : sys.events())
            if (e.type == FirearmEventType::CasingEjected && !e.flag) ejectedLive = true;
        if (!hasEvent(sys, FirearmEventType::PumpBack) || !ejectedLive || !sys.isPumpingShotgun())
            return fail("pump live eject / isPumpingShotgun failed across 0.088m rail stroke");

        // Push forward -> chambers next shell, re-locks slide, and clears isPumpingShotgun()
        in.left.pos = firearmAnchors(WeaponKind::PumpShotgun).forend;
        sys.update(in, 1.f / 90.f);
        if (!hasEvent(sys, FirearmEventType::PumpForward) || w.chamber != ChamberState::Live ||
            !w.slideLocked || sys.isPumpingShotgun())
            return fail("pump forward chamber+lock failed");

        // Fire live shell -> chamber becomes Spent & slide unlocks automatically
        in.right.triggerPressed = true;
        in.right.triggerHeld = true;
        sys.update(in, 1.f / 90.f);
        if (!hasEvent(sys, FirearmEventType::ShotFired) || w.chamber != ChamberState::Spent || w.slideLocked)
            return fail("pump fire did not unlock slide & spend shell");
        in.right.triggerPressed = false;
        in.right.triggerHeld = false;
        sys.update(in, 1.f / 90.f);

        // Short-stroke test (~50% of 0.088m stroke)
        in.left.pos.z = firearmAnchors(WeaponKind::PumpShotgun).forend.z + 0.044f;
        sys.update(in, 1.f / 90.f);
        if (!sys.isPumpingShotgun()) return fail("isPumpingShotgun false mid-stroke");
        in.left.pos.z = firearmAnchors(WeaponKind::PumpShotgun).forend.z;
        sys.update(in, 1.f / 90.f);
        if (w.chamber != ChamberState::Spent || w.canFire())
            return fail("pump short-stroke wrongly cycled");

        // Full 0.088m rack -> ejects spent hull
        in.left.pos.z = firearmAnchors(WeaponKind::PumpShotgun).forend.z + 0.088f;
        sys.update(in, 1.f / 90.f);
        bool ejectedSpent = false;
        for (const auto& e : sys.events())
            if (e.type == FirearmEventType::CasingEjected && e.flag) ejectedSpent = true;
        if (!ejectedSpent) return fail("pump full rack did not eject spent hull");

        // Physically draw Slug from right pocket and drop into open ejection port
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);
        w.lifterLoaded = false;
        in.left.pos = {in.pouchPos.x + 0.085f, in.pouchPos.y, in.pouchPos.z};
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        in.left.squeezePressed = false;
        in.left.pos = firearmAnchors(WeaponKind::PumpShotgun).ejectionPort;
        sys.update(in, 1.f / 90.f);
        if (w.chamber != ChamberState::Live || w.chamberAmmo != AmmoType::ShotgunSlug)
            return fail("pump physical open-port slug load failed");
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);

        // Draw Bird4 from center pocket and load into underside tube port
        int beforeMag = w.magCount;
        in.left.pos = in.pouchPos;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        in.left.squeezePressed = false;
        in.left.pos = firearmAnchors(WeaponKind::PumpShotgun).loadingPort;
        sys.update(in, 1.f / 90.f);
        if (w.magCount != beforeMag + 1 || w.topMagAmmo() != AmmoType::ShotgunBird4 ||
            w.loadingGateDepress <= 0.f)
            return fail("pump physical tube load failed");
    }

    // -----------------------------------------------------------------------
    // 2. Lever-Action Rifle (gear[0]): mixed .30-30 loads, physical hammer/safety,
    //    trigger-hand-release lever cycling, no negligent discharge on trigger exit
    // -----------------------------------------------------------------------
    {
        FirearmSystem sys;
        sys.equip(0);
        auto& w = sys.active();
        if (w.kind != WeaponKind::LeverRifle || !w.canFire()) return fail("lever initial");

        FirearmInput in{};
        in.headPos = {0.f, 1.6f, 0.f};
        in.shoulderPos = {0.20f, 1.40f, 0.f};
        in.pouchPos = {-0.20f, -0.35f, 0.15f};
        in.right.valid = true;
        in.right.squeezeHeld = true;
        in.left.valid = true;

        // Physical hammer/safety toggle
        in.left.pos = firearmAnchors(WeaponKind::LeverRifle).safety;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (w.hammer != HammerState::HalfCock || !w.safetyOn || w.canFire())
            return fail("lever physical half-cock safety ON failed");
        in.left.squeezePressed = false;
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (w.hammer != HammerState::FullCock || w.safetyOn || !w.canFire())
            return fail("lever physical half-cock safety OFF failed");
        in.left.squeezePressed = false;
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);

        // Side loading gate pouch top-off with Subsonic from right pocket (+0.085)
        in.left.pos = {in.pouchPos.x + 0.085f, in.pouchPos.y, in.pouchPos.z};
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        in.left.squeezePressed = false;
        in.left.pos = firearmAnchors(WeaponKind::LeverRifle).loadingPort;
        sys.update(in, 1.f / 90.f);
        if (w.magCount != 5 || w.topMagAmmo() != AmmoType::Rifle3030Sub || w.loadingGateDepress <= 0.f)
            return fail("lever side gate subsonic top-off failed");
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);

        // Grab forend with left hand, fire live round with right hand
        in.left.pos = firearmAnchors(WeaponKind::LeverRifle).forend;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        in.left.squeezePressed = false;
        in.right.triggerPressed = true;
        in.right.triggerHeld = true;
        sys.update(in, 1.f / 90.f);
        if (!hasEvent(sys, FirearmEventType::ShotFired) || w.chamber != ChamberState::Spent ||
            w.hammer != HammerState::Rest)
            return fail("lever fire failed");

        // Releasing right grip WITHOUT releasing trigger after firing MUST NOT enter cycling!
        in.right.triggerPressed = false;
        in.right.squeezeHeld = false;
        in.right.pos = {0.f, -0.04f, 0.02f};
        sys.update(in, 1.f / 90.f);
        if (sys.rightHandOperatingAction() || w.leverPos > 0.01f)
            return fail("lever entered cycling after shot without clearing trigger first");

        // Releasing trigger alone (grip released, trigger released) MUST NOT enter cycling!
        in.right.triggerHeld = false;
        sys.update(in, 1.f / 90.f); // clears triggerReset = true
        if (sys.rightHandOperatingAction() || w.leverPos > 0.01f)
            return fail("lever entered cycling from grip release alone without holding trigger");
        in.right.pos = in.right.pos + iron::Vec3{0.f, -0.085f, -0.110f};
        sys.update(in, 1.f / 90.f);
        if (sys.rightHandOperatingAction() || w.leverPos > 0.01f || w.chamber != ChamberState::Spent)
            return fail("lever moved/ejected when grip released without trigger held");

        // Now hold trigger with grip released (after trigger clear) -> enters right-hand lever cycling!
        in.right.pos = {0.f, -0.04f, 0.02f};
        in.right.triggerPressed = true;
        in.right.triggerHeld = true;
        sys.update(in, 1.f / 90.f);
        if (!sys.rightHandOperatingAction() || !sys.hasRightIkTarget())
            return fail("lever grip-released + trigger-held did not enter cycling mode");
        if (hasEvent(sys, FirearmEventType::ShotFired) || hasEvent(sys, FirearmEventType::DryFire))
            return fail("lever fired/dry-fired while engaging right-hand cycling");
        in.right.triggerPressed = false;

        // Swing open -> ejects spent brass, cocks hammer
        in.right.pos = in.right.pos + iron::Vec3{0.f, -0.085f, -0.110f};
        sys.update(in, 1.f / 90.f);
        if (!hasEvent(sys, FirearmEventType::LeverOpen) ||
            !hasEvent(sys, FirearmEventType::CasingEjected) ||
            w.chamber != ChamberState::Empty || w.hammer != HammerState::FullCock)
            return fail("lever right-hand physical swing open failed");

        // Swing closed -> chambers the Subsonic round from top of tube!
        in.right.pos = {0.f, -0.04f, 0.02f};
        sys.update(in, 1.f / 90.f);
        if (!hasEvent(sys, FirearmEventType::LeverClose) || w.chamber != ChamberState::Live ||
            w.chamberAmmo != AmmoType::Rifle3030Sub)
            return fail("lever right-hand physical swing close failed to chamber Subsonic");

        // Exiting via re-grasping grip while still holding trigger MUST NOT negligently fire!
        in.right.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (sys.rightHandOperatingAction())
            return fail("lever grip re-grasp did not exit lever cycling mode");
        if (hasEvent(sys, FirearmEventType::ShotFired) || hasEvent(sys, FirearmEventType::DryFire))
            return fail("lever grip exit negligently fired/dry-fired on exit tick");
        // Holding trigger after exit still must not fire until released & freshly pulled
        sys.update(in, 1.f / 90.f);
        if (hasEvent(sys, FirearmEventType::ShotFired))
            return fail("lever fired without fresh trigger clear after exit");
        in.right.triggerHeld = false;
        sys.update(in, 1.f / 90.f); // clean trigger release
        if (!w.canFire())
            return fail("lever should be ready to fire after trigger clear");

        sys.equip(2);
        sys.equip(0);
        if (sys.active().chamber != ChamberState::Live || sys.active().magCount != 4)
            return fail("weapon switch did not preserve lever state");
    }

    // -----------------------------------------------------------------------
    // 3. Bolt-Action Rifle (gear[1]): physical safety, 4-stage bolt, mixed .303
    //    ammo in detachable box magazine, right-hand bolt cycling
    // -----------------------------------------------------------------------
    {
        FirearmSystem sys;
        sys.equip(1);
        auto& w = sys.active();
        if (w.kind != WeaponKind::BoltRifle || !w.canFire()) return fail("bolt initial");

        FirearmInput in{};
        in.headPos = {0.f, 1.6f, 0.f};
        in.shoulderPos = {0.20f, 1.40f, 0.f};
        in.pouchPos = {-0.20f, -0.35f, 0.15f};
        in.right.valid = true;
        in.right.squeezeHeld = true;
        in.right.triggerPressed = true;
        in.right.triggerHeld = true;
        sys.update(in, 1.f / 90.f);
        if (!hasEvent(sys, FirearmEventType::ShotFired) || w.chamber != ChamberState::Spent)
            return fail("bolt fire failed");
        in.right.triggerPressed = false;
        in.right.triggerHeld = false;
        sys.update(in, 1.f / 90.f);

        // Physical safety at exact visual Enfield flag {-0.0165, 0.0600, 0.0075} locks bolt
        const iron::Vec3 boltSafetyPos{-0.0165f, 0.0600f, 0.0075f};
        if (sys.probeGrabZone(1, boltSafetyPos) != GrabZone::Safety)
            return fail("bolt safety probe at {-0.0165, 0.0600, 0.0075} did not resolve to Safety");
        in.left.valid = true;
        in.left.pos = boltSafetyPos;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (!w.safetyOn) return fail("bolt physical safety ON failed");
        in.left.squeezePressed = false;
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);

        const iron::Vec3 closedKnob = sys.grabZoneLocalAnchor(1, GrabZone::BoltHandle);
        in.left.pos = closedKnob;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        in.left.squeezePressed = false;
        in.left.pos.y += 0.06f;
        sys.update(in, 1.f / 90.f);
        if (w.boltRotate > 0.01f) return fail("bolt rotated while safety ON");
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);

        // Physical safety OFF
        in.left.pos = firearmAnchors(WeaponKind::BoltRifle).safety;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        in.left.squeezePressed = false;
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);
        if (w.safetyOn) return fail("bolt physical safety OFF failed");

        // 4-stage physical offhand bolt cycle + FMJ top-load
        in.left.pos = closedKnob;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        in.left.squeezePressed = false;
        in.left.pos.y += 0.06f;
        sys.update(in, 1.f / 90.f);
        if (w.boltRotate < 0.85f || !hasEvent(sys, FirearmEventType::BoltLift))
            return fail("bolt lift failed");
        in.left.pos.z += 0.105f;
        sys.update(in, 1.f / 90.f);
        if (w.boltSlide < 0.85f || !hasEvent(sys, FirearmEventType::BoltBack) ||
            !hasEvent(sys, FirearmEventType::CasingEjected) || w.hammer != HammerState::FullCock)
            return fail("bolt pull/eject/cock failed");

        int magBefore = w.magCount;
        if (!sys.insertRoundIntoTubeOrMag(1, AmmoType::Rifle303FMJ174) || w.magCount != magBefore + 1)
            return fail("bolt FMJ top-load failed");

        in.left.pos.z = closedKnob.z;
        sys.update(in, 1.f / 90.f);
        if (w.boltSlide > 0.10f || !hasEvent(sys, FirearmEventType::BoltForward) ||
            w.chamber != ChamberState::Live || w.chamberAmmo != AmmoType::Rifle303FMJ174)
            return fail("bolt push/feed FMJ failed");

        if (w.canFire()) return fail("unlocked bolt allowed firing");

        in.left.pos.y = closedKnob.y;
        sys.update(in, 1.f / 90.f);
        if (w.boltRotate >= 0.15f || !hasEvent(sys, FirearmEventType::BoltLock) || !w.canFire())
            return fail("bolt lock failed");
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);

        // Physical MagazineWell detach, dip at center pocket (+0 -> Spitzer150), re-seat preserves Spitzer!
        int roundsBefore = w.magCount;
        in.left.pos = firearmAnchors(WeaponKind::BoltRifle).magwell;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        in.left.squeezePressed = false;
        if (w.magInserted || sys.offhand().carry != OffhandCarry::Magazine ||
            sys.offhand().carryMagRounds != roundsBefore)
            return fail("bolt physical mag detach failed");

        in.left.pos = in.pouchPos; // center pocket = Rifle303Spitzer150
        sys.update(in, 1.f / 90.f);
        if (roundsBefore < w.magCapacity &&
            (sys.offhand().carryMagRounds != roundsBefore + 1 ||
             sys.offhand().carryAmmo != AmmoType::Rifle303Spitzer150))
            return fail("bolt physical mag pouch Spitzer load failed");
        int loadedNow = sys.offhand().carryMagRounds;

        in.left.pos = firearmAnchors(WeaponKind::BoltRifle).magwell;
        sys.update(in, 1.f / 90.f);
        if (!w.magInserted || w.magCount != loadedNow ||
            w.topMagAmmo() != AmmoType::Rifle303Spitzer150 ||
            !hasEvent(sys, FirearmEventType::MagIn))
            return fail("bolt physical mag re-seat did not preserve Spitzer ammo");
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);

        // Right-hand physical bolt cycling: grip-released + trigger-held AFTER trigger clear
        in.left.pos = firearmAnchors(WeaponKind::BoltRifle).forend;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        in.left.squeezePressed = false;
        in.right.triggerPressed = true;
        in.right.triggerHeld = true;
        sys.update(in, 1.f / 90.f);
        if (!hasEvent(sys, FirearmEventType::ShotFired) || w.chamber != ChamberState::Spent)
            return fail("bolt 2nd fire failed");

        // Releasing grip while STILL holding trigger after shot MUST NOT enter bolt cycling
        in.right.triggerPressed = false;
        in.right.squeezeHeld = false;
        in.right.pos = closedKnob;
        sys.update(in, 1.f / 90.f);
        if (sys.rightHandOperatingAction() || w.boltRotate > 0.01f)
            return fail("bolt entered cycling after shot without clearing trigger");

        // Clearing trigger alone (grip released, trigger released) MUST NOT enter bolt cycling
        in.right.triggerHeld = false;
        sys.update(in, 1.f / 90.f);
        if (sys.rightHandOperatingAction())
            return fail("bolt entered cycling on grip release alone");

        // Holding trigger with grip released engages 4-stage right-hand bolt cycling
        in.right.triggerPressed = true;
        in.right.triggerHeld = true;
        sys.update(in, 1.f / 90.f);
        if (!sys.rightHandOperatingAction() || !sys.hasRightIkTarget())
            return fail("bolt right-hand cycling did not engage with grip released + trigger held");
        if (hasEvent(sys, FirearmEventType::ShotFired) || hasEvent(sys, FirearmEventType::DryFire))
            return fail("bolt fired/dry-fired while engaging right-hand cycling");
        in.right.triggerPressed = false;
        in.right.pos.y += 0.055f;
        sys.update(in, 1.f / 90.f);
        in.right.pos.z += 0.105f;
        sys.update(in, 1.f / 90.f);
        in.right.pos.z = closedKnob.z;
        sys.update(in, 1.f / 90.f);
        in.right.pos.y = closedKnob.y;
        sys.update(in, 1.f / 90.f);

        // Re-grasping grip while trigger still held exits cleanly WITHOUT firing!
        in.right.squeezePressed = true;
        in.right.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (sys.rightHandOperatingAction() || hasEvent(sys, FirearmEventType::ShotFired))
            return fail("bolt grip re-grasp exit failed or fired negligently");
        in.right.squeezePressed = false;
        // Must clear trigger before firing next live round
        sys.update(in, 1.f / 90.f);
        if (hasEvent(sys, FirearmEventType::ShotFired))
            return fail("bolt fired without trigger clear after cycling exit");
        in.right.triggerHeld = false;
        sys.update(in, 1.f / 90.f);
        if (!w.canFire() || w.chamber != ChamberState::Live ||
            w.chamberAmmo != AmmoType::Rifle303Spitzer150)
            return fail("bolt right-hand physical 4-stage cycle failed");
    }

    // -----------------------------------------------------------------------
    // 4. Recoil spring-mass damping
    // -----------------------------------------------------------------------
    {
        auto measurePeakPitch = [](bool twoHand, bool shoulder) {
            FirearmSystem sys;
            sys.equip(2);
            FirearmInput in{};
            in.right.valid = true;
            in.right.squeezeHeld = true;
            in.shoulderBraced = shoulder;
            if (twoHand) {
                in.left.valid = true;
                in.left.pos = firearmAnchors(WeaponKind::PumpShotgun).forend;
                in.left.squeezePressed = true;
                in.left.squeezeHeld = true;
                sys.update(in, 1.f / 90.f);
                in.left.squeezePressed = false;
            }
            in.right.triggerPressed = true;
            in.right.triggerHeld = true;
            sys.update(in, 1.f / 90.f);
            in.right.triggerPressed = false;
            in.right.triggerHeld = false;
            float peak = 0.f;
            for (int i = 0; i < 60; ++i) {
                sys.update(in, 1.f / 90.f);
                peak = std::max(peak, sys.recoil().pitchRad);
            }
            return peak;
        };
        float oneHand = measurePeakPitch(false, false);
        float twoHand = measurePeakPitch(true, false);
        float braced = measurePeakPitch(true, true);
        if (!(oneHand > twoHand && twoHand > braced && braced > 0.005f))
            return fail("recoil damping hierarchy failed");
    }

    // -----------------------------------------------------------------------
    // 5. Water Fire-Lock & External Offhand Yield (Map/Compass/Wind Gesture)
    // -----------------------------------------------------------------------
    {
        FirearmSystem sys;
        sys.equip(0);
        const auto& w = sys.active();
        int loadedBefore = w.totalLoaded();
        int spareBefore = w.spareAmmo;

        // Wading in water prevents firing AND prevents dry-fire, keeping chamber & hammer intact
        FirearmInput in{};
        in.headPos = {0.f, 1.6f, 0.f};
        in.shoulderPos = {0.20f, 1.40f, 0.f};
        in.pouchPos = {0.f, 1.0f, -0.15f};
        in.right.valid = true;
        in.right.squeezeHeld = true;
        in.right.triggerPressed = true;
        in.right.triggerHeld = true;
        in.inWater = true;
        sys.update(in, 1.f / 90.f);
        if (hasEvent(sys, FirearmEventType::ShotFired) || hasEvent(sys, FirearmEventType::DryFire))
            return fail("fired or dry-fired while inWater == true");
        if (w.chamber != ChamberState::Live || w.hammer != HammerState::FullCock ||
            w.totalLoaded() != loadedBefore)
            return fail("inWater altered chamber/hammer/ammo state");
        if (sys.haptics().empty() || sys.haptics().front().hand != 1 || sys.haptics().front().amp > 0.15f)
            return fail("inWater missing soft right-hand tap");

        // Leaving water and pulling trigger freshly allows normal firing
        in.inWater = false;
        in.right.triggerPressed = false;
        in.right.triggerHeld = false;
        sys.update(in, 1.f / 90.f);
        in.right.triggerPressed = true;
        in.right.triggerHeld = true;
        sys.update(in, 1.f / 90.f);
        if (!hasEvent(sys, FirearmEventType::ShotFired))
            return fail("failed to fire after exiting water");
        in.right.triggerPressed = false;
        in.right.triggerHeld = false;

        // External offhand yield: gripping forend, then holding map/wind releases forend & suppresses guide/grabs
        in.left.valid = true;
        in.left.pos = firearmAnchors(WeaponKind::LeverRifle).forend;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (!sys.offhand().forendTwoHanded) return fail("forend grab failed before external yield test");
        in.left.squeezePressed = false;
        in.offhandOccupiedExternally = true;
        sys.update(in, 1.f / 90.f);
        if (sys.offhand().forendTwoHanded || sys.offhand().activeGrab != GrabZone::None ||
            sys.offhand().showAmmoGuide)
            return fail("offhandOccupiedExternally did not release forend cleanly");

        // Trying to grab pouch while offhandOccupiedExternally must be ignored (no spare consumed, no guide)
        in.left.pos = in.pouchPos;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (sys.offhand().carry != OffhandCarry::None || sys.offhand().showAmmoGuide ||
            sys.offhand().hoveredZone != GrabZone::None || w.spareAmmo != spareBefore)
            return fail("offhandOccupiedExternally allowed pouch grab/guide");
    }

    // -----------------------------------------------------------------------
    // 6. Strict Hip-Only Ammo Grab & Virtual Stock Disengagement Signal
    // -----------------------------------------------------------------------
    {
        FirearmSystem sys;
        sys.equip(1); // Bolt-action rifle
        const auto& w = sys.active();
        int spareBefore = w.spareAmmo;

        FirearmInput in{};
        in.headPos = {0.f, 1.60f, 0.f};
        in.shoulderPos = {0.20f, 1.40f, 0.f};
        in.pouchPos = {0.f, 0.98f, -0.15f};
        in.right.valid = true;
        in.right.squeezeHeld = true;
        in.left.valid = true;

        // Normal aiming (hand away from gun & pouch): virtual stock stays engaged
        in.left.pos = {0.55f, 1.45f, -0.40f};
        sys.update(in, 1.f / 90.f);
        if (sys.shouldDisengageVirtualStock() || sys.offhand().disengageVirtualStock)
            return fail("virtual stock wrongly disengaged during normal 1-hand aiming");

        // Squeezing near face, chest, or mid-air MUST NEVER draw a spare round
        const std::array<iron::Vec3, 3> nonHipPositions{{
            {0.00f, 1.52f, -0.09f}, // mouth / wet-finger wind check
            {0.00f, 1.34f, -0.15f}, // chest (above headPos.y - 0.30 = 1.30)
            {0.55f, 1.45f, -0.40f}  // mid-air away from gun
        }};
        for (const auto& p : nonHipPositions) {
            in.left.pos = p;
            in.left.squeezePressed = true;
            in.left.squeezeHeld = true;
            sys.update(in, 1.f / 90.f);
            if (sys.offhand().carry != OffhandCarry::None || sys.offhand().showAmmoGuide ||
                w.spareAmmo != spareBefore)
                return fail("non-hip squeeze wrongly drew spare ammo!");
            in.left.squeezePressed = false;
            in.left.squeezeHeld = false;
            sys.update(in, 1.f / 90.f);
        }

        // Squeezing inside hip pouch volume DOES draw ammo & disengages virtual stock
        in.left.pos = in.pouchPos;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (sys.offhand().carry != OffhandCarry::Cartridge || !sys.offhand().showAmmoGuide ||
            !sys.shouldDisengageVirtualStock() || !sys.offhand().disengageVirtualStock)
            return fail("hip pouch squeeze failed to draw round or disengage virtual stock");
        in.left.squeezePressed = false;
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);

        // Grabbing bolt handle & lifting bolt disengages virtual stock; locking bolt re-enables it
        const iron::Vec3 closedKnob = sys.grabZoneLocalAnchor(1, GrabZone::BoltHandle);
        in.left.pos = closedKnob;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (!sys.shouldDisengageVirtualStock())
            return fail("virtual stock did not disengage while grabbing bolt handle");
        in.left.squeezePressed = false;
        in.left.pos.y += 0.055f; // lift bolt
        sys.update(in, 1.f / 90.f);
        in.left.squeezeHeld = false;
        in.left.pos = {0.55f, 1.45f, -0.40f}; // let go while bolt still lifted
        sys.update(in, 1.f / 90.f);
        if (!sys.shouldDisengageVirtualStock())
            return fail("virtual stock did not stay disengaged while bolt open/unlocked");

        // Close bolt back down -> virtual stock allowed again
        in.left.pos = sys.grabZoneLocalAnchor(1, GrabZone::BoltHandle);
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        in.left.squeezePressed = false;
        in.left.pos.y -= 0.055f;
        sys.update(in, 1.f / 90.f);
        in.left.squeezeHeld = false;
        in.left.pos = {0.55f, 1.45f, -0.40f};
        sys.update(in, 1.f / 90.f);
        if (sys.shouldDisengageVirtualStock())
            return fail("virtual stock stayed disengaged after bolt closed and locked");

        // Two-hand forend aiming on pump shotgun (closed) keeps virtual stock engaged,
        // even with a 10mm pre-fire rearward support-hand drift and right through firing!
        sys.equip(2);
        in.left.pos = firearmAnchors(WeaponKind::PumpShotgun).forend;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (!sys.offhand().forendTwoHanded || sys.shouldDisengageVirtualStock())
            return fail("virtual stock wrongly disengaged during normal 2-hand shotgun aiming");
        in.left.squeezePressed = false;
        // Pre-fire rearward support-hand preload (+10mm) while slide is locked
        in.left.pos.z += 0.010f;
        sys.update(in, 1.f / 90.f);
        if (sys.isPumpingShotgun() || sys.shouldDisengageVirtualStock())
            return fail("pre-fire locked shotgun preload wrongly engaged pumping or disengaged stock");
        // Fire live shell while holding forend with 10mm pre-fire drift -> virtual stock MUST stay engaged!
        in.right.triggerPressed = true;
        in.right.triggerHeld = true;
        sys.update(in, 1.f / 90.f);
        in.right.triggerPressed = false;
        in.right.triggerHeld = false;
        sys.update(in, 1.f / 90.f);
        if (sys.active().chamber != ChamberState::Spent || sys.active().slideLocked)
            return fail("pump shotgun fire test did not unlock slide");
        if (sys.isPumpingShotgun() || sys.shouldDisengageVirtualStock() || sys.offhand().disengageVirtualStock)
            return fail("virtual stock wrongly disengaged on firing pump shotgun!");
        // Slight post-shot recoil twitch (+8mm < 13mm breakaway) must still keep virtual stock engaged
        in.left.pos.z += 0.008f;
        sys.update(in, 1.f / 90.f);
        if (sys.isPumpingShotgun() || sys.shouldDisengageVirtualStock())
            return fail("minor post-shot twitch wrongly disengaged shotgun virtual stock");
        // Pulling pump rearward > 1.5cm (total +22mm from post-fire anchor) engages pumping & disengages stock
        in.left.pos.z += 0.014f;
        sys.update(in, 1.f / 90.f);
        if (!sys.isPumpingShotgun() || !sys.shouldDisengageVirtualStock() || !sys.offhand().disengageVirtualStock)
            return fail("deliberate rearward pump stroke did not engage pumping & disengage virtual stock");
        // Complete full rack back & push forward -> re-locks slide & re-engages virtual stock
        in.left.pos.z += 0.070f;
        sys.update(in, 1.f / 90.f);
        in.left.pos.z = firearmAnchors(WeaponKind::PumpShotgun).forend.z + 0.010f;
        sys.update(in, 1.f / 90.f);
        if (!sys.active().slideLocked || sys.isPumpingShotgun() || sys.shouldDisengageVirtualStock())
            return fail("returning pump forward did not re-lock slide & re-engage virtual stock");
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);

        // Lever-action right-hand cycling (grip released + trigger held) disengages virtual stock
        sys.equip(0);
        in.left.pos = firearmAnchors(WeaponKind::LeverRifle).forend;
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (sys.shouldDisengageVirtualStock())
            return fail("virtual stock wrongly disengaged during normal 2-hand lever aiming");
        in.left.squeezePressed = false;
        in.right.squeezeHeld = false;
        in.right.triggerPressed = true;
        in.right.triggerHeld = true;
        in.right.pos = {0.f, -0.04f, 0.02f};
        sys.update(in, 1.f / 90.f);
        if (!sys.rightHandOperatingAction() || !sys.shouldDisengageVirtualStock())
            return fail("virtual stock did not disengage during right-hand lever cycling");
    }

    // -----------------------------------------------------------------------
    // 7. Hunting Lodge Loadout Deployment, Per-Slot Spare Depletion/Refund,
    //    totalRemainingAmmo (incl. held cartridge & detached mag), & Legacy Sync
    // -----------------------------------------------------------------------
    {
        FirearmSystem sys;
        // Over-budget Lever loadout (15 + 15 + 10 = 40 -> clamped strictly to max 21!)
        WeaponLoadoutConfig overCfg{WeaponKind::LeverRifle, {15, 15, 10}};
        sys.applyHuntLoadout(overCfg);
        if (sys.equipped() != 0 || sys.totalRemainingAmmo(0) != 21)
            return fail("applyHuntLoadout did not clamp Lever loadout to max 21");
        if (sys.totalRemainingAmmo(1) != 0 || sys.totalRemainingAmmo(2) != 0)
            return fail("applyHuntLoadout did not clear non-equipped weapons");
        const auto& wl = sys.active();
        if (wl.chamber != ChamberState::Live || wl.magCount != 5 ||
            wl.spareAmmo != 15 || (wl.spareBySlot[0] + wl.spareBySlot[1] + wl.spareBySlot[2]) != 15)
            return fail("applyHuntLoadout chamber/mag/spare split mismatch");

        // Targeted Shotgun loadout: 8 Buck00 (slot 0), 0 Bird4 (slot 1), 2 Slug (slot 2) = 10 total
        // Chamber + 7 tube = 8 Buck00 -> spareBySlot = {0, 0, 2}!
        WeaponLoadoutConfig sgCfg{WeaponKind::PumpShotgun, {8, 0, 2}};
        sys.applyHuntLoadout(sgCfg);
        if (sys.equipped() != 2 || sys.totalRemainingAmmo(2) != 10)
            return fail("shotgun applyHuntLoadout total mismatch");
        const auto& ws = sys.active();
        if (ws.spareBySlot[0] != 0 || ws.spareBySlot[1] != 0 || ws.spareBySlot[2] != 2 ||
            ws.spareAmmo != 2)
            return fail("shotgun per-slot spare split mismatch");

        FirearmInput in{};
        in.headPos = {0.f, 1.60f, 0.f};
        in.shoulderPos = {0.20f, 1.40f, 0.f};
        in.pouchPos = {0.f, 0.98f, -0.15f};
        in.right.valid = true;
        in.right.squeezeHeld = true;
        in.left.valid = true;

        // Hover & squeeze empty slot 1 (Bird4, spareBySlot[1] == 0) -> guide shows 0, draw refused, dull tap
        in.left.pos = in.pouchPos;
        sys.update(in, 1.f / 90.f);
        if (!sys.offhand().showAmmoGuide || sys.offhand().ammoGuideSpare != 0 ||
            sys.offhand().ammoGuideType != AmmoType::ShotgunBird4)
            return fail("empty belt pocket guide did not show spare=0");
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (sys.offhand().carry != OffhandCarry::None || ws.spareBySlot[2] != 2 ||
            sys.haptics().empty() || sys.haptics().front().amp > 0.15f)
            return fail("empty belt pocket allowed draw or lacked dull tap");
        in.left.squeezePressed = false;
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);

        // Draw Slug from slot 2 (spareBySlot[2]: 2 -> 1), verify totalRemainingAmmo STILL == 10 while held!
        in.left.pos = {in.pouchPos.x + 0.085f, in.pouchPos.y, in.pouchPos.z};
        in.left.squeezePressed = true;
        in.left.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (sys.offhand().carry != OffhandCarry::Cartridge ||
            sys.offhand().carryAmmo != AmmoType::ShotgunSlug ||
            ws.spareBySlot[2] != 1 || sys.offhand().ammoGuideSpare != 1 ||
            sys.totalRemainingAmmo(2) != 10)
            return fail("slot 2 draw / totalRemainingAmmo while holding cartridge failed");

        // Release cartridge -> refunds back to spareBySlot[2] == 2 (not slot 0/1!)
        in.left.squeezePressed = false;
        in.left.squeezeHeld = false;
        sys.update(in, 1.f / 90.f);
        if (ws.spareBySlot[0] != 0 || ws.spareBySlot[1] != 0 || ws.spareBySlot[2] != 2 ||
            sys.totalRemainingAmmo(2) != 10)
            return fail("released cartridge did not refund strictly to slot 2");

        // Bolt rifle detached-mag totalRemainingAmmo test: 2 rounds total (1 chamber + 1 in mag, 0 spare)
        WeaponLoadoutConfig boltCfg{WeaponKind::BoltRifle, {2, 0, 0}};
        sys.applyHuntLoadout(boltCfg);
        if (sys.totalRemainingAmmo(1) != 2) return fail("bolt 2-rd loadout total mismatch");
        // Fire chambered round -> 1 round left (in box mag)
        in.left.valid = false;
        in.right.triggerPressed = true;
        in.right.triggerHeld = true;
        sys.update(in, 1.f / 90.f);
        if (sys.totalRemainingAmmo(1) != 1) return fail("bolt remaining after 1st shot != 1");
        // Detach magazine -> last live round is held in offhand detached mag -> totalRemainingAmmo MUST STILL BE 1!
        if (!sys.detachMagazine(1) || sys.totalRemainingAmmo(1) != 1)
            return fail("totalRemainingAmmo dropped to 0 while holding last round in detached mag!");

        // Legacy save migration: zero spareBySlot + spareAmmo=9 -> syncAfterRestore() distributes cleanly
        auto& wb = sys.weaponMut(0);
        wb.spareBySlot[0] = wb.spareBySlot[1] = wb.spareBySlot[2] = 0;
        wb.spareAmmo = 9;
        sys.syncAfterRestore();
        if (wb.spareBySlot[0] + wb.spareBySlot[1] + wb.spareBySlot[2] != 9 || wb.spareAmmo != 9)
            return fail("syncAfterRestore legacy spareAmmo migration failed");
    }

    // -----------------------------------------------------------------------
    // 8. Shoulder-Sling Weapon Stashing When Safety Engaged & Behind-Shoulder Recovery
    // -----------------------------------------------------------------------
    {
        FirearmSystem sys;
        sys.equip(0);
        auto& w = sys.active();

        FirearmInput in{};
        in.focused = true;
        in.headPos = {0.f, 1.60f, 0.f};
        in.shoulderPos = {0.20f, 1.40f, 0.f};
        in.pouchPos = {0.f, 0.98f, -0.15f};
        in.weaponSlingPos = {0.24f, 1.62f, 0.18f};
        in.right.valid = true;
        in.right.pos = {0.18f, 1.35f, -0.35f};
        in.right.squeezeHeld = false;
        in.left.valid = true;
        in.left.pos = {-0.25f, 1.30f, -0.30f};
        in.left.squeezeHeld = false;

        // Safety OFF + releasing both grips for 0.50s MUST NOT stash
        w.safetyOn = false;
        for (int i = 0; i < 45; ++i)
            sys.update(in, 1.f / 90.f);
        if (sys.isWeaponStashed())
            return fail("weapon stashed while safety was OFF");

        // Safety ON + releasing both grips for >= 0.22s DOES stash
        sys.toggleSafety();
        if (!w.safetyOn) return fail("failed to engage safety for stash test");
        bool sawStashEvent = false;
        for (int i = 0; i < 25; ++i) {
            sys.update(in, 1.f / 90.f);
            if (hasEvent(sys, FirearmEventType::WeaponStashed)) sawStashEvent = true;
        }
        if (!sys.isWeaponStashed() || !sawStashEvent || !sys.shouldDisengageVirtualStock())
            return fail("weapon failed to stash after releasing both grips with safety ON");

        // While stashed: trigger pull must not fire/dry-fire, and grabbing away from sling won't recover
        in.right.triggerPressed = true;
        in.right.triggerHeld = true;
        in.right.squeezePressed = true;
        in.right.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (!sys.isWeaponStashed() || hasEvent(sys, FirearmEventType::ShotFired) ||
            hasEvent(sys, FirearmEventType::DryFire))
            return fail("stashed weapon fired or recovered away from sling");

        // While dominantOccupiedExternally is true (e.g. holding hunting lure), raising hand to sling must NOT unstash
        in.right.triggerPressed = false;
        in.right.triggerHeld = false;
        in.right.pos = in.weaponSlingPos;
        in.dominantOccupiedExternally = true;
        in.right.squeezePressed = true;
        in.right.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (!sys.isWeaponStashed() || hasEvent(sys, FirearmEventType::WeaponUnstashed))
            return fail("dominantOccupiedExternally failed to suppress behind-shoulder weapon unstash");
        in.dominantOccupiedExternally = false;

        // Reach dominant hand behind shoulder to weaponSlingPos -> hover tick then squeeze recovers!
        in.right.squeezePressed = false;
        in.right.squeezeHeld = false;
        in.right.pos = in.weaponSlingPos;
        sys.update(in, 1.f / 90.f);
        if (!sys.isWeaponStashed() || sys.haptics().empty() || sys.haptics().front().hand != 1)
            return fail("sling zone hover tick missing while stashed");

        in.right.squeezePressed = true;
        in.right.squeezeHeld = true;
        sys.update(in, 1.f / 90.f);
        if (sys.isWeaponStashed() || !hasEvent(sys, FirearmEventType::WeaponUnstashed))
            return fail("dominant hand squeeze at sling did not recover weapon");

        // applyHuntLoadout always clears stashed state
        sys.setWeaponStashed(true);
        sys.applyHuntLoadout(defaultLoadoutConfig(WeaponKind::LeverRifle));
        if (sys.isWeaponStashed())
            return fail("applyHuntLoadout left weapon stashed");
    }

    return true;
}

} // namespace reserve
