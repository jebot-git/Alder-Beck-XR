#include "wardrobe.hpp"
#include "paths.hpp"
#include "simulation.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string_view>

namespace reserve {
namespace {
using json = nlohmann::json;

bool isMasterGrade(const PlayerStats& stats) {
    if (stats.totalHarvests() <= 0) return false;
    const char* g = stats.ethicalGrade();
    return g != nullptr && std::string_view(g) == "MASTER";
}

} // namespace

bool isAchievementUnlocked(const WardrobeProfile& profile, AchievementId id) {
    if (id == AchievementId::None) return true;
    int idx = static_cast<int>(id);
    if (idx < 0 || idx >= kAchievementCount) return false;
    return profile.unlocked[idx];
}

bool isGlassesUnlocked(const WardrobeProfile& profile, int idx) {
    if (idx < 0 || idx >= kGlassesCount) return false;
    return isAchievementUnlocked(profile, kGlassesCatalog[static_cast<std::size_t>(idx)].requiredAchievement);
}

bool isHatUnlocked(const WardrobeProfile& profile, int idx) {
    if (idx < 0 || idx >= kHatsCount) return false;
    return isAchievementUnlocked(profile, kHatsCatalog[static_cast<std::size_t>(idx)].requiredAchievement);
}

int unlockedAchievementCount(const WardrobeProfile& profile) {
    int n = 0;
    for (int i = 0; i < kAchievementCount; ++i)
        if (profile.unlocked[i]) ++n;
    return n;
}

void sanitizeWardrobeSelection(WardrobeProfile& profile) {
    if (profile.sleeveColor < 0 || profile.sleeveColor >= kSleeveColorCount)
        profile.sleeveColor = 0;
    if (!isGlassesUnlocked(profile, profile.glassesIndex))
        profile.glassesIndex = 0;
    if (!isHatUnlocked(profile, profile.hatIndex))
        profile.hatIndex = 0;
}

void resetOutingTracking(WardrobeProfile& profile) {
    for (int s = 0; s < 4; ++s) profile.outingHarvestsSeen[s] = 0;
    profile.outingCleanKillsSeen = 0;
    profile.outingTracksSeen = 0;
    profile.outingQuestCounted = false;
}

int evaluateAchievements(WardrobeProfile& profile, const PlayerStats& outingStats, bool questCompleted) {
    // Merge per-outing deltas idempotently (auto-resets watermark if a new outing lowered counters)
    for (int s = 0; s < 4; ++s) {
        int cur = std::max(0, outingStats.harvestsBySpecies[static_cast<std::size_t>(s)]);
        if (cur < profile.outingHarvestsSeen[s]) profile.outingHarvestsSeen[s] = 0;
        profile.lifetimeHarvests[s] += (cur - profile.outingHarvestsSeen[s]);
        profile.outingHarvestsSeen[s] = cur;
    }

    int curClean = std::max(0, outingStats.cleanKills);
    if (curClean < profile.outingCleanKillsSeen) profile.outingCleanKillsSeen = 0;
    profile.lifetimeCleanKills += (curClean - profile.outingCleanKillsSeen);
    profile.outingCleanKillsSeen = curClean;

    int curTracks = std::max(0, outingStats.tracksInspected);
    if (curTracks < profile.outingTracksSeen) profile.outingTracksSeen = 0;
    profile.lifetimeTracksInspected += (curTracks - profile.outingTracksSeen);
    profile.outingTracksSeen = curTracks;

    if (!questCompleted) {
        profile.outingQuestCounted = false;
    } else if (!profile.outingQuestCounted) {
        ++profile.lifetimeQuestsCompleted;
        profile.outingQuestCounted = true;
    }

    profile.bestHuntScore = std::max(profile.bestHuntScore, outingStats.huntScore);
    profile.longestKillM = std::max(profile.longestKillM, outingStats.longestKillM);

    int totalHarvests = profile.lifetimeHarvests[0] + profile.lifetimeHarvests[1] +
                        profile.lifetimeHarvests[2] + profile.lifetimeHarvests[3];

    auto tryUnlock = [&](AchievementId id, bool cond) -> int {
        int idx = static_cast<int>(id);
        if (cond && !profile.unlocked[idx]) {
            profile.unlocked[idx] = true;
            return 1;
        }
        return 0;
    };

    int newlyUnlocked = 0;
    newlyUnlocked += tryUnlock(AchievementId::FirstHarvest, totalHarvests >= 1);
    newlyUnlocked += tryUnlock(AchievementId::CleanMarksman, profile.lifetimeCleanKills >= 1);
    newlyUnlocked += tryUnlock(AchievementId::QuestHunter, profile.lifetimeQuestsCompleted >= 1);
    newlyUnlocked += tryUnlock(AchievementId::LongShot, profile.longestKillM >= 75.f);
    newlyUnlocked += tryUnlock(AchievementId::Woodsman, profile.lifetimeTracksInspected >= 5);
    newlyUnlocked += tryUnlock(AchievementId::MasterEthics,
                               profile.bestHuntScore >= 300 || isMasterGrade(outingStats));
    newlyUnlocked += tryUnlock(AchievementId::GrandSlam,
                               profile.lifetimeHarvests[0] >= 1 &&
                               profile.lifetimeHarvests[1] >= 1 &&
                               profile.lifetimeHarvests[2] >= 1 &&
                               profile.lifetimeHarvests[3] >= 1);
    return newlyUnlocked;
}

std::string defaultProfilePath() {
    namespace fs = std::filesystem;
    return (fs::path(userDataDir()) / "profile.json").string();
}

bool saveWardrobeProfile(const std::string& path, const WardrobeProfile& profile) {
    namespace fs = std::filesystem;
    try {
        WardrobeProfile clean = profile;
        sanitizeWardrobeSelection(clean);

        fs::path target(path);
        if (target.has_parent_path()) {
            std::error_code ec;
            fs::create_directories(target.parent_path(), ec);
        }

        json unlockedArr = json::array();
        for (int i = 0; i < kAchievementCount; ++i)
            unlockedArr.push_back(clean.unlocked[i]);

        json harvestsArr = json::array();
        for (int s = 0; s < 4; ++s)
            harvestsArr.push_back(clean.lifetimeHarvests[s]);

        json root = {
            {"version", 1},
            {"sleeveColor", clean.sleeveColor},
            {"glassesIndex", clean.glassesIndex},
            {"hatIndex", clean.hatIndex},
            {"leftHanded", clean.leftHanded},
            {"unlocked", unlockedArr},
            {"lifetimeHarvests", harvestsArr},
            {"lifetimeCleanKills", clean.lifetimeCleanKills},
            {"lifetimeQuestsCompleted", clean.lifetimeQuestsCompleted},
            {"lifetimeTracksInspected", clean.lifetimeTracksInspected},
            {"bestHuntScore", clean.bestHuntScore},
            {"longestKillM", clean.longestKillM}
        };

        fs::path tmp = target;
        tmp += ".tmp";
        {
            std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
            if (!out) return false;
            out << root.dump(2) << "\n";
            out.flush();
            if (!out.good()) return false;
        }
        return atomicReplaceFile(tmp, target);
    } catch (...) {
        return false;
    }
}

bool loadWardrobeProfile(const std::string& path, WardrobeProfile& profile) {
    try {
        std::ifstream in(path, std::ios::binary);
        if (!in) return false;
        json root;
        in >> root;
        if (!root.is_object() || root.value("version", 0) != 1) return false;

        WardrobeProfile loaded{};
        loaded.sleeveColor = root.value("sleeveColor", 0);
        loaded.glassesIndex = root.value("glassesIndex", 0);
        loaded.hatIndex = root.value("hatIndex", 0);
        loaded.leftHanded = root.value("leftHanded", false);

        if (root.contains("unlocked") && root["unlocked"].is_array()) {
            const auto& arr = root["unlocked"];
            for (int i = 0; i < kAchievementCount && static_cast<std::size_t>(i) < arr.size(); ++i)
                loaded.unlocked[i] = arr[static_cast<std::size_t>(i)].get<bool>();
        }
        if (root.contains("lifetimeHarvests") && root["lifetimeHarvests"].is_array()) {
            const auto& arr = root["lifetimeHarvests"];
            for (int s = 0; s < 4 && static_cast<std::size_t>(s) < arr.size(); ++s)
                loaded.lifetimeHarvests[s] = std::max(0, arr[static_cast<std::size_t>(s)].get<int>());
        }
        loaded.lifetimeCleanKills = std::max(0, root.value("lifetimeCleanKills", 0));
        loaded.lifetimeQuestsCompleted = std::max(0, root.value("lifetimeQuestsCompleted", 0));
        loaded.lifetimeTracksInspected = std::max(0, root.value("lifetimeTracksInspected", 0));
        loaded.bestHuntScore = std::max(0, root.value("bestHuntScore", 0));
        loaded.longestKillM = std::max(0.f, root.value("longestKillM", 0.f));

        // Enforce bounds & unlock rules even if profile.json was edited manually
        sanitizeWardrobeSelection(loaded);
        resetOutingTracking(loaded);
        profile = loaded;
        return true;
    } catch (...) {
        return false;
    }
}

bool testWardrobe() {
    auto fail = [](const char* msg) {
        std::cerr << "testWardrobe FAILED: " << msg << "\n";
        return false;
    };

    // 1. Validate all 16 sleeve colors are distinct, named, and within [0,1]
    for (int i = 0; i < kSleeveColorCount; ++i) {
        const auto& c = kSleeveColors[static_cast<std::size_t>(i)];
        if (!c.name || !*c.name) return fail("empty sleeve color name");
        if (c.rgb.x < 0.f || c.rgb.x > 1.f || c.rgb.y < 0.f || c.rgb.y > 1.f ||
            c.rgb.z < 0.f || c.rgb.z > 1.f)
            return fail("sleeve RGB out of [0,1]");
        for (int j = i + 1; j < kSleeveColorCount; ++j) {
            const auto& o = kSleeveColors[static_cast<std::size_t>(j)];
            float d = iron::length(c.rgb - o.rgb);
            if (d < 0.05f) return fail("duplicate/indistinguishable sleeve color");
        }
    }

    // 2. Validate glasses & hats catalogs and default starter unlocks
    WardrobeProfile p{};
    if (unlockedAchievementCount(p) != 0) return fail("fresh profile had unlocked achievements");
    if (!isGlassesUnlocked(p, 0) || !isGlassesUnlocked(p, 1) || !isGlassesUnlocked(p, 2))
        return fail("starter glasses not unlocked");
    if (isGlassesUnlocked(p, 3) || isGlassesUnlocked(p, 4) || isGlassesUnlocked(p, 5))
        return fail("achievement glasses prematurely unlocked");
    if (isGlassesUnlocked(p, -1) || isGlassesUnlocked(p, kGlassesCount))
        return fail("glasses out-of-bounds returned unlocked");

    for (int i = 0; i <= 4; ++i)
        if (!isHatUnlocked(p, i)) return fail("starter hat not unlocked");
    for (int i = 5; i < kHatsCount; ++i)
        if (isHatUnlocked(p, i)) return fail("achievement hat prematurely unlocked");
    if (isHatUnlocked(p, -1) || isHatUnlocked(p, kHatsCount))
        return fail("hats out-of-bounds returned unlocked");

    // Locked-item sanitization check
    p.sleeveColor = 99;
    p.glassesIndex = 5; // locked Brass Round
    p.hatIndex = 9;     // locked Wizard Hat
    sanitizeWardrobeSelection(p);
    if (p.sleeveColor != 0 || p.glassesIndex != 0 || p.hatIndex != 0)
        return fail("sanitizeWardrobeSelection did not clamp invalid/locked items");

    // 3. Achievement unlock transitions & mid-outing idempotency
    PlayerStats s1{};
    s1.harvestsBySpecies = {0, 1, 0, 0};
    s1.cleanKills = 1;
    s1.tracksInspected = 3;
    int got1 = evaluateAchievements(p, s1, false);
    if (got1 != 2 || !p.unlocked[static_cast<int>(AchievementId::FirstHarvest)] ||
        !p.unlocked[static_cast<int>(AchievementId::CleanMarksman)])
        return fail("FirstHarvest + CleanMarksman unlock failed");
    if (!isHatUnlocked(p, 5) || !isGlassesUnlocked(p, 3))
        return fail("Robin Hood / Hunting Amber not unlocked after achievements");

    // Calling evaluateAchievements again with identical outing stats MUST be idempotent!
    int dup = evaluateAchievements(p, s1, false);
    if (dup != 0 || p.lifetimeTracksInspected != 3 || p.lifetimeHarvests[1] != 1)
        return fail("evaluateAchievements was not idempotent on repeated mid-outing calls");

    // Inspecting 2 more tracks in same outing (total 5) unlocks Woodsman (Santa Hat)
    s1.tracksInspected = 5;
    int got2 = evaluateAchievements(p, s1, true); // also complete quest -> QuestHunter (Aviator)
    if (got2 != 2 || !isHatUnlocked(p, 6) || !isGlassesUnlocked(p, 4))
        return fail("Woodsman + QuestHunter unlock failed");

    // New outing: harvest remaining 3 species (Stag, Boar, Rabbit) with 82m kill and 320 score
    resetOutingTracking(p);
    PlayerStats s2{};
    s2.harvestsBySpecies = {1, 0, 1, 1};
    s2.longestKillM = 82.5f;
    s2.huntScore = 320;
    int got3 = evaluateAchievements(p, s2, false);
    if (got3 != 3 || unlockedAchievementCount(p) != kAchievementCount)
        return fail("LongShot + MasterEthics + GrandSlam unlock failed");
    if (!isHatUnlocked(p, 7) || !isHatUnlocked(p, 8) || !isHatUnlocked(p, 9) || !isGlassesUnlocked(p, 5))
        return fail("final cosmetic items did not unlock");

    // 4. Atomic JSON save/load round-trip + locked-item enforcement on tampered file
    p.sleeveColor = 14;  // Blaze Orange
    p.glassesIndex = 5;  // Brass Round
    p.hatIndex = 9;      // Wizard Hat
    p.leftHanded = true;
    namespace fs = std::filesystem;
    fs::path tmpPath = fs::temp_directory_path() / "alder_beck_wardrobe_test.json";
    if (!saveWardrobeProfile(tmpPath.string(), p)) return fail("saveWardrobeProfile failed");

    WardrobeProfile loaded{};
    if (!loadWardrobeProfile(tmpPath.string(), loaded)) return fail("loadWardrobeProfile failed");
    if (loaded.sleeveColor != 14 || loaded.glassesIndex != 5 || loaded.hatIndex != 9 ||
        !loaded.leftHanded ||
        unlockedAchievementCount(loaded) != kAchievementCount ||
        loaded.lifetimeTracksInspected != 5 || loaded.bestHuntScore != 320 ||
        std::abs(loaded.longestKillM - 82.5f) > 0.01f)
        return fail("wardrobe save/load round-trip mismatch");

    // Older / tampered file lacking "leftHanded" defaults leftHanded=false and clamps locked cosmetics
    {
        std::ofstream tamper(tmpPath, std::ios::binary | std::ios::trunc);
        tamper << R"({"version":1,"sleeveColor":7,"glassesIndex":4,"hatIndex":8,"unlocked":[false,false,false,false,false,false,false]})";
    }
    WardrobeProfile clamped{};
    clamped.leftHanded = true;
    if (!loadWardrobeProfile(tmpPath.string(), clamped)) return fail("tampered load failed");
    if (clamped.sleeveColor != 7 || clamped.glassesIndex != 0 || clamped.hatIndex != 0 ||
        clamped.leftHanded)
        return fail("loadWardrobeProfile allowed locked cosmetics or failed leftHanded default");

    std::error_code ec;
    fs::remove(tmpPath, ec);
    return true;
}

} // namespace reserve
