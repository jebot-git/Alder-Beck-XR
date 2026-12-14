#pragma once
#include "equipment.hpp"
#include "matrix.hpp"
#include "vector.hpp"
#include <array>
#include <vector>

namespace reserve {

enum class ChamberState : int {
    Empty = 0,
    Live = 1,
    Spent = 2
};

enum class HammerState : int {
    Rest = 0,
    HalfCock = 1,
    FullCock = 2
};

enum class GrabZone : int {
    None = 0,
    Forend = 1,        // Rifle forend support OR shotgun pump forend
    BoltHandle = 2,    // Bolt-action handle / knob
    LeverLoop = 3,     // Lever-action under-grip finger loop
    MagazineWell = 4,  // Bolt-action detachable box magazine
    LoadingPort = 5,   // Side gate (lever), top receiver (bolt), underside tube (shotgun)
    EjectionPort = 6,  // Open breech / combat chamber load port
    AmmoPouch = 7,     // Waist / chest spare ammo pouch (3-pocket belt for all 3 firearms)
    Safety = 8,        // Physical safety switch / flag / cross-bolt / half-cock
    ActionRelease = 9, // Physical pump shotgun slide-release tab near trigger guard
    Hammer = 10        // Physical external hammer spur (lever rifle)
};

enum class OffhandCarry : int {
    None = 0,
    Cartridge = 1,     // Single live cartridge or 12ga shell
    Magazine = 2       // Detached bolt-action box magazine
};

enum class FirearmEventType : int {
    ShotFired = 0,
    DryFire,
    SafetyToggle,
    PumpBack,
    PumpForward,
    SlideUnlock,
    BoltLift,
    BoltBack,
    BoltForward,
    BoltLock,
    LeverOpen,
    LeverClose,
    HammerCock,
    RoundInserted,
    MagOut,
    MagIn,
    CasingEjected,
    GrabZoneChanged,
    AmmoCycled,
    WeaponStashed,
    WeaponUnstashed
};

struct FirearmEvent {
    FirearmEventType type = FirearmEventType::DryFire;
    WeaponKind weapon = WeaponKind::LeverRifle;
    AmmoType ammoType = AmmoType::Rifle3030FN150;
    bool flag = false;              // CasingEjected: spent; SafetyToggle: safetyOn; RoundInserted: directChamber
    GrabZone grabZone = GrabZone::None;
    iron::Vec3 localPos{};
    iron::Vec3 worldPos{};
    iron::Vec3 localVel{};
    iron::Vec3 worldVel{};
    iron::Vec3 worldDir{};          // ShotFired: world muzzle forward axis (with iron-sight zero elevation)
};

struct HapticEvent {
    int hand = 1;       // 0 = left (offhand), 1 = right (dominant)
    float amp = 0.5f;   // 0..1
    int ms = 25;        // duration in milliseconds
};

// Gun-local coordinates (+X right, +Y up, -Z forward; butt Z=+0.31, grip Z=0, muzzle Z=-0.69)
struct FirearmAnchors {
    iron::Vec3 forend;
    iron::Vec3 actionGrip;     // Lever loop / bolt handle (closed) / pump forend (forward)
    iron::Vec3 loadingPort;    // Side loading gate / top receiver / underside tube port
    iron::Vec3 ejectionPort;   // Breech / open ejection port
    iron::Vec3 ejectionVel;    // Nominal gun-local casing ejection velocity (m/s)
    iron::Vec3 magwell;        // Box magwell (BoltRifle)
    iron::Vec3 safety;         // Physical safety control anchor
    iron::Vec3 hammer;         // External hammer pivot (LeverRifle)
    iron::Vec3 buttstock;      // Shoulder virtual-stock contact point
    iron::Vec3 muzzle;         // Default barrel muzzle tip
    iron::Vec3 actionRelease;  // Physical slide-lock release tab (PumpShotgun)
    iron::Vec3 rearSight;      // Aligned iron rear sight notch/aperture
    iron::Vec3 frontSight;     // Aligned iron front sight blade/bead tip
};

const FirearmAnchors& firearmAnchors(WeaponKind kind);

// Iron-sight height over bore (frontSight.y - muzzle.y) and upward bore elevation pitch
// that converges the default hunting load onto the iron sightline at zeroRangeMeters(kind).
float sightHeightOverBore(WeaponKind kind);
float zeroElevationRad(WeaponKind kind);

struct FirearmState {
    static constexpr int MaxMagCapacity = 8;

    WeaponKind kind = WeaponKind::LeverRifle;
    ChamberState chamber = ChamberState::Live;
    AmmoType chamberAmmo = AmmoType::Rifle3030FN150;

    // LIFO stack of rounds in tube/box magazine: next round to feed is magRounds[magCount - 1]
    std::array<AmmoType, MaxMagCapacity> magRounds{};
    int magCount = 0;
    int magCapacity = 5;
    int spareBySlot[3] = {0, 0, 0};  // Per-ammo-type spare counts matching waist belt slots 0..2
    int spareAmmo = 15;              // Always synced to spareBySlot[0] + spareBySlot[1] + spareBySlot[2]
    AmmoType selectedAmmo = AmmoType::Rifle3030FN150;

    // Detachable box magazine (BoltRifle; always true for tube-fed weapons)
    bool magInserted = true;
    int spareMags = 2;

    // Safety & firing mechanism
    bool safetyOn = false;
    HammerState hammer = HammerState::FullCock;
    bool triggerReset = true;

    // Lever-action (hunting.md3) kinematics
    float leverPos = 0.0f;           // 0..1 -> 0..68 deg
    bool leverLatchedOpen = false;   // crossed >0.85 (extracted & cocked)
    float loadingGateDepress = 0.0f; // 0..1 visual gate/carrier depression

    // Bolt-action (enfield.md3) 4-stage kinematics
    float boltRotate = 0.0f;         // 0..1 -> 0..60 deg lift
    float boltSlide = 0.0f;          // 0..1 -> 0..10.5 cm rearward
    bool boltExtracted = false;      // crossed >0.85 (extracted & cocked)

    // Pump-action shotgun (lightning.md3) kinematics
    float pumpTravel = 0.0f;         // 0..1 -> 0..8.8 cm rearward along mag tube
    bool slideLocked = true;         // authentic slide lock when cocked & in battery
    bool pumpExtracted = false;      // crossed >0.85 (extracted & dropped tube shell to lifter)
    bool lifterLoaded = false;       // shell waiting on carrier/lifter
    AmmoType lifterAmmo = AmmoType::ShotgunBuck00;

    bool isActionOpen() const;
    bool isInBattery() const;
    bool canFire() const;
    int totalLoaded() const {
        return magCount + (chamber == ChamberState::Live ? 1 : 0) + (lifterLoaded ? 1 : 0);
    }
    void syncSpareTotal() {
        spareAmmo = spareBySlot[0] + spareBySlot[1] + spareBySlot[2];
    }
    AmmoType topMagAmmo() const { return magCount > 0 ? magRounds[magCount - 1] : selectedAmmo; }
};

struct RecoilState {
    float kickZ = 0.0f;      // rearward kick (+Z, m)
    float pitchRad = 0.0f;   // muzzle climb (+X rot, rad)
    float rollRad = 0.0f;    // subtle twist roll (Z rot, rad)
    float velZ = 0.0f;
    float velPitch = 0.0f;
    float velRoll = 0.0f;

    avp::Matrix localOffset() const;
};

struct HandInput {
    bool valid = false;
    avp::Matrix pose = avp::identity;
    iron::Vec3 pos{};
    iron::Vec3 vel{};
    iron::Vec3 angVel{};
    float trigger = 0.0f;
    float squeeze = 0.0f;
    bool triggerHeld = false;
    bool triggerPressed = false;
    bool squeezeHeld = false;
    bool squeezePressed = false;
    bool squeezeReleased = false;
    // Ignored for weapon operation (100% physical-only firearm control):
    bool facePrimary = false;
    bool faceSecondary = false;
    bool faceSecondaryHeld = false;
};

struct FirearmInput {
    avp::Matrix weaponPose = avp::identity; // world pose of weapon before recoil
    HandInput left{};                       // offhand (hand 0)
    HandInput right{};                      // dominant hand (hand 1)
    iron::Vec3 headPos{};
    iron::Vec3 pouchPos{};                  // world waist/chest ammo pouch anchor
    iron::Vec3 shoulderPos{};               // world right-shoulder anchor
    bool virtualStockActive = false;
    bool shoulderBraced = false;            // buttstock in contact with shoulder
    // Ignored for weapon operation (retained only for source compatibility; never acted on in update):
    bool toggleSafety = false;
    bool actionRelease = false;
    bool cycleAmmo = false;
    bool quickActionMode = false;
    bool hasCustomMuzzle = false;
    iron::Vec3 customMuzzleLocal{};
    bool inWater = false;                   // wading in water: cannot fire weapon
    bool offhandOccupiedExternally = false; // holding over-shoulder map/compass, binos, or wind check
    bool dominantOccupiedExternally = false;// dominant hand occupied by external tool (e.g. hunting lure)
    iron::Vec3 weaponSlingPos{};            // world position of dominant over-shoulder weapon sling
    bool focused = true;                    // XR session focused (gates stash release timer)
};

struct OffhandSnapshot {
    GrabZone activeGrab = GrabZone::None;
    GrabZone hoveredZone = GrabZone::None;
    int hoveredPouchSlot = -1;              // 3-pocket belt for ALL 3 firearms: 0=left, 1=center, 2=right
    OffhandCarry carry = OffhandCarry::None;
    AmmoType carryAmmo = AmmoType::Rifle3030FN150;
    int carryMagRounds = 0;
    int carryMagCapacity = 6;
    bool hasIkTarget = false;
    iron::Vec3 ikLocalPos{};
    iron::Vec3 ikWorldPos{};
    bool forendTwoHanded = false;

    // 3D floating ammo-type guide popup state (when hovering hip belt OR carrying a round)
    bool showAmmoGuide = false;
    iron::Vec3 ammoGuideWorldPos{};
    AmmoType ammoGuideType = AmmoType::Rifle3030FN150;
    int ammoGuideSpare = 0;                 // Remaining spare count for THIS specific ammo type
    int ammoGuideSlot = -1;                 // 0..2 when hovering belt pocket, -1 when carrying
    bool disengageVirtualStock = false;     // true during reload/action cycling so stock never fights operation
};

struct RightHandSnapshot {
    bool operatingAction = false;           // true while right hand physically swings lever or cycles bolt
    GrabZone activeAction = GrabZone::None; // LeverLoop or BoltHandle
    bool hasIkTarget = false;
    iron::Vec3 ikLocalPos{};
    iron::Vec3 ikWorldPos{};
};

class FirearmSystem {
public:
    FirearmSystem();

    void reset();
    void equip(int gearIndex);
    void setEquipped(int gearIndex);        // Save/Load restore without returning carried items
    void syncAfterRestore();
    void applyHuntLoadout(const WeaponLoadoutConfig& cfg);
    int equipped() const { return currentGear_; }
    WeaponKind equippedKind() const { return static_cast<WeaponKind>(currentGear_); }

    FirearmState& weapon(int gearIndex);
    const FirearmState& weapon(int gearIndex) const;
    FirearmState& weaponMut(int gearIndex) { return weapon(gearIndex); }
    FirearmState& active() { return weapons_[currentGear_]; }
    const FirearmState& active() const { return weapons_[currentGear_]; }

    // Exact live round count including chamber, mag/tube, lifter, all spareBySlot[0..2],
    // plus any carried cartridge or carried detached magazine rounds (for equipped gear).
    int totalRemainingAmmo(int gearIndex) const;
    int totalRemainingAmmo() const { return totalRemainingAmmo(currentGear_); }

    const RecoilState& recoil() const { return recoil_; }
    avp::Matrix recoilMatrix() const { return recoil_.localOffset(); }
    const OffhandSnapshot& offhand() const { return offhand_; }
    const RightHandSnapshot& rightHand() const { return rightHand_; }

    // Convenience accessors for Headset / Gloves right-hand action cycling & virtual stock
    bool rightHandOperatingAction() const { return rightHand_.operatingAction; }
    bool hasRightIkTarget() const { return rightHand_.hasIkTarget; }
    iron::Vec3 rightIkLocalPos() const { return rightHand_.ikLocalPos; }
    bool shouldDisengageVirtualStock() const;
    bool isPumpingShotgun() const;
    bool isWeaponStashed() const { return weaponStashed_; }
    void setWeaponStashed(bool stashed);

    // Gun-local spatial queries (usable by Headset grab arbitration & WeaponArt)
    GrabZone probeGrabZone(int gearIndex, iron::Vec3 gunLocalPos) const;
    iron::Vec3 grabZoneLocalAnchor(int gearIndex, GrabZone zone) const;
    iron::Vec3 muzzleLocalPos(int gearIndex) const;

    // Main per-tick update (100% physical interaction only — zero weapon buttons)
    void update(const FirearmInput& in, float dt);

    // Direct programmatic helpers (for internal physical triggers & unit tests)
    bool toggleSafety();
    bool triggerActionRelease();
    bool cycleShotgunAmmo();
    bool insertRoundIntoTubeOrMag(int gearIndex, AmmoType ammo);
    bool insertRoundIntoChamber(int gearIndex, AmmoType ammo);
    bool detachMagazine(int gearIndex);
    bool insertMagazine(int gearIndex, int rounds);
    bool loadRoundIntoCarriedMag();
    bool loadRoundIntoCarriedMag(AmmoType ammo);

    // Sync loaded/spare totals into legacy Sim::kits array
    void syncToKits(std::array<Loadout, 3>& kits) const;

    const std::vector<FirearmEvent>& events() const { return events_; }
    const std::vector<HapticEvent>& haptics() const { return haptics_; }
    void clearEvents();

private:
    std::array<FirearmState, 3> weapons_{};
    int currentGear_ = 0;
    RecoilState recoil_{};
    OffhandSnapshot offhand_{};
    RightHandSnapshot rightHand_{};
    std::array<AmmoType, FirearmState::MaxMagCapacity> carryMagStack_{};

    // Offhand grab / manipulation tracking
    iron::Vec3 grabStartLocal_{};
    float grabStartAction_ = 0.0f;
    float grabStartRotate_ = 0.0f;
    bool transferArmed_ = false;
    bool magPouchArmed_ = false;
    float prevPumpZone_ = 0.0f;
    bool boltWasLifted_ = false;
    bool boltWasBack_ = false;
    bool leverWasOpen_ = false;
    bool pumpWasBack_ = false;

    // Right-hand physical action cycling tracking (lever/bolt grip-released + trigger-held)
    iron::Vec3 rightGrabStartLocal_{};
    float rightGrabStartAction_ = 0.0f;
    float rightGrabStartRotate_ = 0.0f;

    // Shoulder-sling weapon stashing (when safety is engaged and both grips released)
    bool weaponStashed_ = false;
    float stashReleaseTimer_ = 0.0f;
    bool slingHovered_ = false;

    std::vector<FirearmEvent> events_;
    std::vector<HapticEvent> haptics_;

    void emit(FirearmEvent ev);
    void emitSimple(FirearmEventType type, WeaponKind w, AmmoType ammo, bool flag = false);
    void haptic(int hand, float amp, int ms);

    static iron::Vec3 beltRightAxis(const FirearmInput& in);
    bool isInHipPouchVolume(const FirearmInput& in, iron::Vec3 handWorldPos) const;
    int beltPouchSlot(const FirearmInput& in, iron::Vec3 handWorldPos) const;
    iron::Vec3 beltSlotWorldPos(const FirearmInput& in, int slot) const;

    void ejectChamber(FirearmState& w, const avp::Matrix& weaponWorld);
    void applyLeverPosition(FirearmState& w, float newPos, const avp::Matrix& weaponWorld, int hapticHand);
    void applyBoltMotion(FirearmState& w, float newRotate, float newSlide, const avp::Matrix& weaponWorld, int hapticHand);
    void applyPumpPosition(FirearmState& w, float newTravel, const avp::Matrix& weaponWorld, int hapticHand);
    void handlePhysicalHammerOrSafety(FirearmState& w, GrabZone zone);
    void handleFire(FirearmState& w, const FirearmInput& in);
    void applyRecoilImpulse(WeaponKind kind, AmmoType ammo, bool twoHanded, bool shoulderBraced);
    void stepRecoil(float dt, bool twoHanded, bool shoulderBraced);
    void updateOffhandCarry(FirearmState& w, const FirearmInput& in, iron::Vec3 leftLocal);
    void updateRightHandAction(FirearmState& w, const FirearmInput& in, iron::Vec3 rightLocal);
};

bool testFirearms();

} // namespace reserve
