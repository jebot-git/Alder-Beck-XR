#include "equipment.hpp"
#include "simulation.hpp"
#include <algorithm>
#include <cctype>
#include <stdexcept>
#include <string>
#include <string_view>

namespace reserve {

bool reload(Sim& sim, int gear) {
    auto& kit = sim.kits.at(gear);
    if (kit.rounds >= profiles.at(gear).capacity || !kit.spare) return false;
    --kit.spare;
    ++kit.rounds;
    return true;
}

void checkEquipment() {
    Sim sim;
    auto check = [](bool pass) {
        if (!pass) throw std::runtime_error("Equipment or weather regression");
    };

    // Validate all 9 ballistic specifications, ethics, target labels, and lodge loadout helpers
    for (int i = 0; i < static_cast<int>(AmmoType::Count); ++i) {
        auto ammo = static_cast<AmmoType>(i);
        const auto& spec = ballisticSpec(ammo);
        check(spec.ammoType == ammo && spec.muzzleSpeed >= 300.f && spec.drag > 0.f &&
              spec.massGrams > 0.f && spec.pellets >= 1 && spec.penetrationCm > 0.f &&
              spec.noiseRadius >= 50.f && spec.recoilImpulse > 0.f &&
              spec.shortLabel != nullptr && spec.detailLabel != nullptr &&
              spec.targetGameLabel != nullptr && ammoTargetGameLabel(ammo) != nullptr);
        std::string_view shortSv(spec.shortLabel);
        std::string_view detailSv(spec.detailLabel);
        std::string_view targetSv(spec.targetGameLabel);
        auto penPos = detailSv.find("CM PEN | ");
        auto velPos = detailSv.find("M/S | ");
        check(!shortSv.empty() && shortSv.size() <= 16);
        check(!targetSv.empty());
        check(penPos != std::string_view::npos && velPos != std::string_view::npos &&
              velPos > penPos && velPos + 6 < detailSv.size());
        // Verify targetGameLabel strictly reflects isEthicalAmmoForSpecies across public species 0..4
        constexpr const char* kSpTags[5] = {"STAG", "DOE", "BOAR", "RABBIT", "FOX"};
        for (int sp = 0; sp < 5; ++sp) {
            bool listed = targetSv.find(kSpTags[sp]) != std::string_view::npos;
            check(listed == isEthicalAmmoForSpecies(ammo, sp));
        }
        // Strict tooltip secrecy: "bear" must NEVER appear in any ammo label or tooltip string
        auto containsBearCI = [](std::string_view sv) {
            std::string lo;
            lo.reserve(sv.size());
            for (unsigned char ch : sv) lo.push_back(static_cast<char>(std::tolower(ch)));
            return lo.find("bear") != std::string::npos;
        };
        check(!containsBearCI(spec.name) && !containsBearCI(shortSv) &&
              !containsBearCI(detailSv) && !containsBearCI(targetSv));
        int slot = beltSlotForAmmo(ammo);
        check(slot >= 0 && slot <= 2 && ammoForBeltSlot(spec.weapon, slot) == ammo);
        check(ammoCompatibleWithGear(static_cast<int>(spec.weapon), ammo));
    }

    // Verify max loadout limits = (magCapacity + 1) + 3 * magCapacity -> 21, 25, 29
    check(maxLoadoutRounds(WeaponKind::LeverRifle) == 21);
    check(maxLoadoutRounds(WeaponKind::BoltRifle) == 25);
    check(maxLoadoutRounds(WeaponKind::PumpShotgun) == 29);
    for (int g = 0; g < 3; ++g) {
        auto kind = static_cast<WeaponKind>(g);
        auto def = defaultLoadoutConfig(kind);
        check(def.weapon == kind && loadoutTotalRounds(def) == maxLoadoutRounds(kind));
        check(def.counts[0] > 0 && def.counts[1] > 0 && def.counts[2] > 0);
        // Every weapon must be able to ethically hunt all 6 species (including Fox & Bear) across its 3 loads
        for (int sp = 0; sp < 6; ++sp) {
            bool anyEthical = false;
            for (int s = 0; s < 3; ++s) {
                if (isEthicalAmmoForSpecies(ammoForBeltSlot(kind, s), sp)) anyEthical = true;
            }
            check(anyEthical);
        }
    }

    // Spot-check key ethical species mappings (including Fox = 4 and Bear = 5)
    check(isEthicalAmmoForSpecies(AmmoType::ShotgunBird4, 3) &&
          !isEthicalAmmoForSpecies(AmmoType::ShotgunBird4, 0) &&
          !isEthicalAmmoForSpecies(AmmoType::ShotgunBird4, 2) &&
          !isEthicalAmmoForSpecies(AmmoType::ShotgunBird4, 4) &&
          !isEthicalAmmoForSpecies(AmmoType::ShotgunBird4, 5));
    check(isEthicalAmmoForSpecies(AmmoType::ShotgunBuck00, 4) &&
          !isEthicalAmmoForSpecies(AmmoType::ShotgunBuck00, 5));
    check(isEthicalAmmoForSpecies(AmmoType::ShotgunSlug, 0) &&
          isEthicalAmmoForSpecies(AmmoType::ShotgunSlug, 2) &&
          isEthicalAmmoForSpecies(AmmoType::ShotgunSlug, 5) &&
          !isEthicalAmmoForSpecies(AmmoType::ShotgunSlug, 3) &&
          !isEthicalAmmoForSpecies(AmmoType::ShotgunSlug, 4));
    check(isEthicalAmmoForSpecies(AmmoType::Rifle3030Sub, 3) &&
          isEthicalAmmoForSpecies(AmmoType::Rifle3030Sub, 4) &&
          !isEthicalAmmoForSpecies(AmmoType::Rifle3030Sub, 0) &&
          !isEthicalAmmoForSpecies(AmmoType::Rifle3030Sub, 5));
    check(!isEthicalAmmoForSpecies(AmmoType::Rifle3030FN150, 5) &&
          !isEthicalAmmoForSpecies(AmmoType::Rifle303Spitzer150, 5));
    check(isEthicalAmmoForSpecies(AmmoType::Rifle3030SP170, 0) &&
          isEthicalAmmoForSpecies(AmmoType::Rifle3030SP170, 2) &&
          isEthicalAmmoForSpecies(AmmoType::Rifle3030SP170, 5));
    check(isEthicalAmmoForSpecies(AmmoType::Rifle303SP180, 0) &&
          isEthicalAmmoForSpecies(AmmoType::Rifle303SP180, 5) &&
          isEthicalAmmoForSpecies(AmmoType::Rifle303FMJ174, 2) &&
          isEthicalAmmoForSpecies(AmmoType::Rifle303FMJ174, 3) &&
          isEthicalAmmoForSpecies(AmmoType::Rifle303FMJ174, 4) &&
          isEthicalAmmoForSpecies(AmmoType::Rifle303FMJ174, 5));

    check(ammoCompatibleWithGear(0, AmmoType::Rifle3030FN150) &&
          ammoCompatibleWithGear(0, AmmoType::Rifle3030SP170) &&
          ammoCompatibleWithGear(0, AmmoType::Rifle3030Sub) &&
          !ammoCompatibleWithGear(0, AmmoType::Rifle303SP180));
    check(ammoCompatibleWithGear(1, AmmoType::Rifle303SP180) &&
          ammoCompatibleWithGear(1, AmmoType::Rifle303Spitzer150) &&
          ammoCompatibleWithGear(1, AmmoType::Rifle303FMJ174) &&
          !ammoCompatibleWithGear(1, AmmoType::ShotgunSlug));
    check(ammoCompatibleWithGear(2, AmmoType::ShotgunBuck00) &&
          ammoCompatibleWithGear(2, AmmoType::ShotgunBird4) &&
          ammoCompatibleWithGear(2, AmmoType::ShotgunSlug) &&
          !ammoCompatibleWithGear(2, AmmoType::Rifle3030FN150));
    check(nextShotgunAmmo(AmmoType::ShotgunBuck00) == AmmoType::ShotgunBird4 &&
          nextShotgunAmmo(AmmoType::ShotgunBird4) == AmmoType::ShotgunSlug &&
          nextShotgunAmmo(AmmoType::ShotgunSlug) == AmmoType::ShotgunBuck00);
    check(zeroRangeMeters(WeaponKind::LeverRifle) == 75.f &&
          zeroRangeMeters(WeaponKind::BoltRifle) == 100.f &&
          zeroRangeMeters(WeaponKind::PumpShotgun) == 35.f);

    for (int gear = 0; gear < 3; gear++) {
        auto& kit = sim.kits[gear];
        int before = kit.rounds + kit.spare;
        sim.cooldown = 0;
        sim.fire({}, {0, 0, -1}, gear);
        check(!sim.shots.empty() && sim.shots.back().profile == gear &&
              kit.rounds == profiles[gear].capacity - 1);
        check(reload(sim, gear));
        check(!reload(sim, gear));
        check(kit.rounds == profiles[gear].capacity && kit.rounds + kit.spare == before - 1);
    }

    Weather weather;
    auto a = sim.shots.front(), b = a;
    float initialVy = a.v.y;
    weather.wind = {};
    weather.rain = 0;
    advanceShot(a, weather, .05f);
    weather.wind = {3, 0, 0};
    weather.rain = .9f;
    advanceShot(b, weather, .05f);
    check((a.p.y - initialVy * .05f) < 0 && b.p.x > a.p.x && b.p.z > a.p.z);
    weather.advance(162, 12);
    check(weather.daylight > .9f && weather.rain > .5f);
    weather.advance(320, 0);
    check(weather.daylight < .01f);
}

} // namespace reserve
