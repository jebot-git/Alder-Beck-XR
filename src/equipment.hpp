#pragma once
#include <array>
#include <cstddef>

namespace reserve {
struct Sim;

struct Loadout {
    int rounds = 0;
    int spare = 0;
};

struct Profile {
    int capacity;
    float speed, resistance, delay;
};

inline constexpr std::array<Profile, 3> profiles{{
    {5, 68.f, .0018f, .55f},
    {6, 76.f, .0014f, .70f},
    {7, 56.f, .0025f, .39f}
}};

enum class WeaponKind : int {
    LeverRifle = 0,   // gear[0]: hunting.md3 (.30-30 Win)
    BoltRifle = 1,    // gear[1]: enfield.md3 (.303 British)
    PumpShotgun = 2   // gear[2]: lightning.md3 (12-gauge)
};

enum class AmmoType : int {
    Rifle3030FN150 = 0,      // .30-30 Win 150gr Flat-Nose (default lever load)
    Rifle3030 = 0,           // backward-compatible alias
    Rifle3030SP170 = 1,      // .30-30 Win 170gr Heavy Soft-Point
    Rifle3030Sub = 2,        // .30-30 Win 150gr Subsonic (quiet stalking)
    Rifle303SP180 = 3,       // .303 British 180gr Soft-Point (default bolt load)
    Rifle303 = 3,            // backward-compatible alias
    Rifle303Spitzer150 = 4,  // .303 British 150gr High-Velocity Spitzer
    Rifle303FMJ174 = 5,      // .303 British 174gr Full Metal Jacket (deep pen, non-expanding)
    ShotgunBuck00 = 6,       // 12ga 00 Buckshot (9 pellets)
    ShotgunBird4 = 7,        // 12ga #4 Birdshot (18 pellets, small game)
    ShotgunSlug = 8,         // 12ga 1oz Rifled Slug
    Count = 9
};

struct BallisticSpec {
    AmmoType ammoType;
    WeaponKind weapon;
    const char* name;
    const char* shortLabel;
    const char* detailLabel;
    const char* targetGameLabel;
    float muzzleSpeed;    // m/s
    float drag;           // quadratic drag coefficient (1/m)
    float massGrams;      // single projectile / pellet mass (g)
    int pellets;          // projectiles spawned per shot
    float spreadRad;      // angular cone / 1-sigma spread (rad)
    float penetrationCm;  // nominal soft-tissue penetration at muzzle (cm)
    float noiseRadius;    // wildlife gunshot spook radius (m)
    float recoilImpulse;  // normalized recoil impulse scale
    float woundRadius;    // nominal wound stain radius on medium game (m)
    bool isShotgunShell;
};

inline constexpr std::array<BallisticSpec, static_cast<std::size_t>(AmmoType::Count)> ballisticSpecs{{
    {AmmoType::Rifle3030FN150,     WeaponKind::LeverRifle,  ".30-30 150gr FN",
     ".30-30 150GR FN",  "34CM PEN | 728M/S | FLAT",   "DOE / BOAR",
     728.f, 0.00058f,  9.7f,  1, 0.00050f, 34.f, 185.f, 0.96f, 0.055f, false},
    {AmmoType::Rifle3030SP170,     WeaponKind::LeverRifle,  ".30-30 170gr SP",
     ".30-30 170GR SP",  "46CM PEN | 678M/S | HEAVY",  "STAG / DOE / BOAR",
     678.f, 0.00050f, 11.0f,  1, 0.00055f, 46.f, 190.f, 1.12f, 0.062f, false},
    {AmmoType::Rifle3030Sub,       WeaponKind::LeverRifle,  ".30-30 115gr Sub",
     ".30-30 115GR SUB", "16CM PEN | 315M/S | QUIET",  "RABBIT / FOX / DOE",
     315.f, 0.00072f,  9.7f,  1, 0.00065f, 16.f,  55.f, 0.42f, 0.036f, false},
    {AmmoType::Rifle303SP180,      WeaponKind::BoltRifle,   ".303 180gr SP",
     ".303 180GR SP",    "52CM PEN | 745M/S | EXPAND", "STAG / DOE / BOAR",
     745.f, 0.00038f, 11.7f,  1, 0.00035f, 52.f, 220.f, 1.24f, 0.065f, false},
    {AmmoType::Rifle303Spitzer150, WeaponKind::BoltRifle,   ".303 150gr SPZ",
     ".303 150GR SPZ",   "44CM PEN | 825M/S | LONG",   "STAG / DOE / BOAR",
     825.f, 0.00028f,  9.7f,  1, 0.00030f, 44.f, 235.f, 1.16f, 0.056f, false},
    {AmmoType::Rifle303FMJ174,     WeaponKind::BoltRifle,   ".303 174gr FMJ",
     ".303 174GR FMJ",   "64CM PEN | 745M/S | FMJ",    "BOAR / FOX / RABBIT",
     745.f, 0.00033f, 11.3f,  1, 0.00032f, 64.f, 220.f, 1.20f, 0.032f, false},
    {AmmoType::ShotgunBuck00,      WeaponKind::PumpShotgun, "12ga 00 Buck",
     "12GA 00 BUCK",     "26CM PEN | 400M/S | 9 PEL",  "DOE / BOAR / FOX",
     400.f, 0.00680f,  3.5f,  9, 0.02200f, 26.f, 210.f, 1.45f, 0.032f, true},
    {AmmoType::ShotgunBird4,       WeaponKind::PumpShotgun, "12ga #4 Bird",
     "12GA #4 BIRD",     "9CM PEN | 385M/S | 18 PEL",  "RABBIT",
     385.f, 0.01150f,  0.85f, 18, 0.03200f,  9.f, 185.f, 1.15f, 0.018f, true},
    {AmmoType::ShotgunSlug,        WeaponKind::PumpShotgun, "12ga 1oz Slug",
     "12GA 1OZ SLUG",    "54CM PEN | 475M/S | 1 SLUG", "STAG / DOE / BOAR",
     475.f, 0.00460f, 28.4f,  1, 0.00140f, 54.f, 220.f, 1.65f, 0.075f, true}
}};

inline constexpr const BallisticSpec& ballisticSpec(AmmoType type) {
    auto idx = static_cast<std::size_t>(type);
    return ballisticSpecs[idx < ballisticSpecs.size() ? idx : 0];
}

inline constexpr AmmoType defaultAmmoForGear(int gear) {
    switch (gear) {
        case 0: return AmmoType::Rifle3030FN150;
        case 1: return AmmoType::Rifle303SP180;
        case 2: return AmmoType::ShotgunBuck00;
        default: return AmmoType::Rifle3030FN150;
    }
}

inline constexpr AmmoType ammoForBeltSlot(WeaponKind kind, int slot) {
    int s = slot < 0 ? 0 : (slot > 2 ? 2 : slot);
    switch (kind) {
        case WeaponKind::LeverRifle:
            return s == 0 ? AmmoType::Rifle3030FN150
                 : (s == 1 ? AmmoType::Rifle3030SP170 : AmmoType::Rifle3030Sub);
        case WeaponKind::BoltRifle:
            return s == 0 ? AmmoType::Rifle303SP180
                 : (s == 1 ? AmmoType::Rifle303Spitzer150 : AmmoType::Rifle303FMJ174);
        case WeaponKind::PumpShotgun:
            return s == 0 ? AmmoType::ShotgunBuck00
                 : (s == 1 ? AmmoType::ShotgunBird4 : AmmoType::ShotgunSlug);
    }
    return AmmoType::Rifle3030FN150;
}

inline constexpr int beltSlotForAmmo(AmmoType type) {
    switch (type) {
        case AmmoType::Rifle3030FN150:
        case AmmoType::Rifle303SP180:
        case AmmoType::ShotgunBuck00:
            return 0;
        case AmmoType::Rifle3030SP170:
        case AmmoType::Rifle303Spitzer150:
        case AmmoType::ShotgunBird4:
            return 1;
        case AmmoType::Rifle3030Sub:
        case AmmoType::Rifle303FMJ174:
        case AmmoType::ShotgunSlug:
            return 2;
        default:
            return 0;
    }
}

inline constexpr const char* ammoShortLabel(AmmoType type) {
    return ballisticSpec(type).shortLabel;
}

inline constexpr const char* ammoDetailLabel(AmmoType type) {
    return ballisticSpec(type).detailLabel;
}

inline constexpr const char* ammoTargetGameLabel(AmmoType type) {
    return ballisticSpec(type).targetGameLabel;
}

// Single source of truth for ethical hunting caliber/load matching:
// species: 0 = Stag, 1 = Doe, 2 = Boar, 3 = Rabbit, 4 = Fox, 5 = Bear.
// Note: Bear ethical loads (deep-penetration heavy rounds) are intentionally NOT listed in
// targetGameLabel tooltips to preserve reserve mystery.
inline constexpr bool isEthicalAmmoForSpecies(AmmoType ammo, int species) {
    switch (ammo) {
        case AmmoType::Rifle3030FN150:
            return species == 1 || species == 2;                                // Doe / Boar
        case AmmoType::Rifle3030SP170:
            return species == 0 || species == 1 || species == 2 || species == 5;// Stag / Doe / Boar / Bear
        case AmmoType::Rifle3030Sub:
            return species == 1 || species == 3 || species == 4;                // Rabbit / Fox / close Doe
        case AmmoType::Rifle303SP180:
            return species == 0 || species == 1 || species == 2 || species == 5;// Stag / Doe / Boar / Bear
        case AmmoType::Rifle303Spitzer150:
            return species == 0 || species == 1 || species == 2;                // Long-range Stag / Doe / Boar
        case AmmoType::Rifle303FMJ174:
            return species == 2 || species == 3 || species == 4 || species == 5;// Boar / Fox / Rabbit / Bear
        case AmmoType::ShotgunBuck00:
            return species == 1 || species == 2 || species == 4;                // Doe / Boar / Fox (<40m)
        case AmmoType::ShotgunBird4:
            return species == 3;                                                // Rabbit small game
        case AmmoType::ShotgunSlug:
            return species == 0 || species == 1 || species == 2 || species == 5;// Stag / Doe / Boar / Bear (<85m)
        default:
            return false;
    }
}

// Maximum hunt loadout = full weapon (magCapacity + 1 chambered) + 3 full reloads:
// Lever (5+1 + 15) = 21, Bolt (6+1 + 18) = 25, Shotgun (7+1 + 21) = 29.
inline constexpr int maxLoadoutRounds(WeaponKind kind) {
    auto idx = static_cast<std::size_t>(kind);
    int cap = profiles[idx < profiles.size() ? idx : 0].capacity;
    return (cap + 1) + 3 * cap;
}

struct WeaponLoadoutConfig {
    WeaponKind weapon = WeaponKind::LeverRifle;
    int counts[3] = {0, 0, 0};
};

inline constexpr int loadoutTotalRounds(const WeaponLoadoutConfig& cfg) {
    return cfg.counts[0] + cfg.counts[1] + cfg.counts[2];
}

inline constexpr WeaponLoadoutConfig defaultLoadoutConfig(WeaponKind kind) {
    switch (kind) {
        case WeaponKind::LeverRifle:  return {WeaponKind::LeverRifle,  {8, 9, 4}};  // 21 rds
        case WeaponKind::BoltRifle:   return {WeaponKind::BoltRifle,   {10, 9, 6}}; // 25 rds
        case WeaponKind::PumpShotgun: return {WeaponKind::PumpShotgun, {10, 10, 9}};// 29 shells
    }
    return {WeaponKind::LeverRifle, {8, 9, 4}};
}

inline constexpr float zeroRangeMeters(WeaponKind kind) {
    switch (kind) {
        case WeaponKind::LeverRifle:  return 75.f;
        case WeaponKind::BoltRifle:   return 100.f;
        case WeaponKind::PumpShotgun: return 35.f;
    }
    return 75.f;
}

inline constexpr bool ammoCompatibleWithGear(int gear, AmmoType type) {
    auto idx = static_cast<int>(type);
    if (idx < 0 || idx >= static_cast<int>(AmmoType::Count)) return false;
    return static_cast<int>(ballisticSpecs[static_cast<std::size_t>(idx)].weapon) == gear;
}

inline constexpr AmmoType nextShotgunAmmo(AmmoType current) {
    switch (current) {
        case AmmoType::ShotgunBuck00: return AmmoType::ShotgunBird4;
        case AmmoType::ShotgunBird4:  return AmmoType::ShotgunSlug;
        case AmmoType::ShotgunSlug:
        default:                      return AmmoType::ShotgunBuck00;
    }
}

inline std::array<Loadout, 3> freshKits() {
    std::array<Loadout, 3> result{};
    for (std::size_t i = 0; i < profiles.size(); ++i)
        result[i] = {profiles[i].capacity, profiles[i].capacity * 3};
    return result;
}

bool reload(Sim&, int gear);
void checkEquipment();
} // namespace reserve
