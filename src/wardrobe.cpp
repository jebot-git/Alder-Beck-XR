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
} // namespace

int hunterRankIndex(int careerScore) {
    int pts = std::max(0, careerScore);
    int idx = 0;
    for (int i = 1; i < kHunterRankCount; ++i) {
        if (pts >= kHunterRanks[static_cast<std::size_t>(i)].minPoints) idx = i;
    }
    return idx;
}

const char* hunterRankName(int careerScore) {
    return kHunterRanks[static_cast<std::size_t>(hunterRankIndex(careerScore))].name;
}

int hunterRankMinPoints(int rankIndex) {
    int clamped = std::clamp(rankIndex, 0, kHunterRankCount - 1);
    return kHunterRanks[static_cast<std::size_t>(clamped)].minPoints;
}

int pointsToNextRank(int careerScore) {
    int idx = hunterRankIndex(careerScore);
    if (idx + 1 >= kHunterRankCount) return 0;
    int pts = std::max(0, careerScore);
    return std::max(0, kHunterRanks[static_cast<std::size_t>(idx + 1)].minPoints - pts);
}

const char* nextHunterRankName(int careerScore) {
    int idx = hunterRankIndex(careerScore);
    if (idx + 1 >= kHunterRankCount) return "";
    return kHunterRanks[static_cast<std::size_t>(idx + 1)].name;
}

bool isAchievementUnlocked(const WardrobeProfile& profile, AchievementId id) {
    if (id == AchievementId::None) return true;
    int idx = static_cast<int>(id);
    if (idx < 0 || idx >= kAchievementCount) return false;
    return profile.unlocked[idx];
}

bool isMasterHunter(const WardrobeProfile& profile) {
    return profile.careerScore >= kMasterRankPoints;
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
    for (int s = 0; s < 6; ++s) profile.outingHarvestsSeen[s] = 0;
    profile.outingCleanKillsSeen = 0;
    profile.outingTracksSeen = 0;
    profile.outingScoreSeen = 0;
    profile.outingQuestCounted = false;
}

int evaluateAchievements(WardrobeProfile& profile, const PlayerStats& outingStats, bool questCompleted) {
    // Merge per-outing deltas idempotently (auto-resets watermark if a new outing lowered counters)
    for (int s = 0; s < 6; ++s) {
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

    // Monotonic high-water accumulation of positive outing score prevents penalty/refund double-counting.
    int curScore = std::max(0, outingStats.huntScore);
    if (curScore > profile.outingScoreSeen) {
        profile.careerScore += (curScore - profile.outingScoreSeen);
        profile.outingScoreSeen = curScore;
    }

    profile.bestHuntScore = std::max(profile.bestHuntScore, outingStats.huntScore);
    profile.longestKillM = std::max(profile.longestKillM, outingStats.longestKillM);

    int totalHarvests = 0;
    for (int s = 0; s < 6; ++s) totalHarvests += profile.lifetimeHarvests[s];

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
    newlyUnlocked += tryUnlock(AchievementId::MasterEthics, profile.careerScore >= kMasterRankPoints);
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
        for (int s = 0; s < 6; ++s)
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
            {"careerScore", std::max(0, clean.careerScore)},
            {"longestKillM", clean.longestKillM},
            {"bearQuestCompleted", clean.bearQuestCompleted}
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
            for (int s = 0; s < 6 && static_cast<std::size_t>(s) < arr.size(); ++s)
                loaded.lifetimeHarvests[s] = std::max(0, arr[static_cast<std::size_t>(s)].get<int>());
        }
        loaded.lifetimeCleanKills = std::max(0, root.value("lifetimeCleanKills", 0));
        loaded.lifetimeQuestsCompleted = std::max(0, root.value("lifetimeQuestsCompleted", 0));
        loaded.lifetimeTracksInspected = std::max(0, root.value("lifetimeTracksInspected", 0));
        loaded.bestHuntScore = std::max(0, root.value("bestHuntScore", 0));
        if (root.contains("careerScore")) {
            loaded.careerScore = std::max(0, root.value("careerScore", 0));
        } else {
            // Backward-compatible upgrade for legacy v1 profile.json lacking careerScore.
            int totalH = 0;
            for (int s = 0; s < 6; ++s) totalH += loaded.lifetimeHarvests[s];
            int derived = std::max(loaded.bestHuntScore,
                                   totalH * 175 + loaded.lifetimeQuestsCompleted * 200);
            if (loaded.unlocked[static_cast<int>(AchievementId::MasterEthics)]) {
                derived = std::max(derived, kMasterRankPoints);
            }
            loaded.careerScore = std::max(0, derived);
        }
        loaded.longestKillM = std::max(0.f, root.value("longestKillM", 0.f));
        loaded.bearQuestCompleted = root.value("bearQuestCompleted", false);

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

    // 2b. Verify all 6 Hunter Rank boundaries and helper functions
    auto checkRank = [&](int pts, int expIdx, const char* expName, int expMin, int expDelta, const char* expNext) {
        return hunterRankIndex(pts) == expIdx &&
               std::string_view(hunterRankName(pts)) == expName &&
               hunterRankMinPoints(expIdx) == expMin &&
               pointsToNextRank(pts) == expDelta &&
               std::string_view(nextHunterRankName(pts)) == expNext;
    };
    if (!checkRank(-50,  0, "NOVICE",   0,    350, "TRACKER") ||
        !checkRank(0,    0, "NOVICE",   0,    350, "TRACKER") ||
        !checkRank(349,  0, "NOVICE",   0,      1, "TRACKER") ||
        !checkRank(350,  1, "TRACKER",  350,  550, "STALKER") ||
        !checkRank(899,  1, "TRACKER",  350,    1, "STALKER") ||
        !checkRank(900,  2, "STALKER",  900,  750, "WOODSMAN") ||
        !checkRank(1649, 2, "STALKER",  900,    1, "WOODSMAN") ||
        !checkRank(1650, 3, "WOODSMAN", 1650, 950, "MARKSMAN") ||
        !checkRank(2599, 3, "WOODSMAN", 1650,   1, "MARKSMAN") ||
        !checkRank(2600, 4, "MARKSMAN", 2600,1200, "MASTER") ||
        !checkRank(3799, 4, "MARKSMAN", 2600,   1, "MASTER") ||
        !checkRank(3800, 5, "MASTER",   3800,   0, "") ||
        !checkRank(5200, 5, "MASTER",   3800,   0, ""))
        return fail("Hunter Rank ladder boundary mismatch");

    // 3. Achievement unlock transitions, monotonic careerScore & mid-outing idempotency
    if (isMasterHunter(p)) return fail("fresh profile should not be Master hunter");
    PlayerStats s1{};
    s1.harvestsBySpecies = {0, 1, 0, 0, 0, 0};
    s1.cleanKills = 1;
    s1.tracksInspected = 3;
    s1.huntScore = 200;
    int got1 = evaluateAchievements(p, s1, false);
    if (got1 != 2 || !p.unlocked[static_cast<int>(AchievementId::FirstHarvest)] ||
        !p.unlocked[static_cast<int>(AchievementId::CleanMarksman)] || p.careerScore != 200)
        return fail("FirstHarvest + CleanMarksman unlock or careerScore accumulation failed");
    if (!isHatUnlocked(p, 5) || !isGlassesUnlocked(p, 3))
        return fail("Robin Hood / Hunting Amber not unlocked after achievements");

    // Calling evaluateAchievements again with identical outing stats MUST be idempotent!
    int dup = evaluateAchievements(p, s1, false);
    if (dup != 0 || p.lifetimeTracksInspected != 3 || p.lifetimeHarvests[1] != 1 || p.careerScore != 200)
        return fail("evaluateAchievements was not idempotent on repeated mid-outing calls");

    // Wound penalty (-75 -> 125) followed by recovery refund (+75 -> 200) MUST NOT double-count careerScore!
    s1.huntScore = 125;
    evaluateAchievements(p, s1, false);
    if (p.careerScore != 200) return fail("careerScore regressed on mid-outing wound penalty");
    s1.huntScore = 200;
    evaluateAchievements(p, s1, false);
    if (p.careerScore != 200) return fail("careerScore double-counted after penalty refund");

    // Inspecting 2 more tracks in same outing (total 5) + quest bonus (+180 -> 380) unlocks Woodsman & QuestHunter
    s1.tracksInspected = 5;
    s1.huntScore = 380;
    int got2 = evaluateAchievements(p, s1, true); // also complete quest -> QuestHunter (Aviator)
    if (got2 != 2 || !isHatUnlocked(p, 6) || !isGlassesUnlocked(p, 4) ||
        p.careerScore != 380 || hunterRankIndex(p.careerScore) != 1)
        return fail("Woodsman + QuestHunter unlock or Tracker rank transition failed");

    // New outing: harvest remaining base species + Fox & Bear with 82m kill and 320 score (total 700, still NOT Master!)
    resetOutingTracking(p);
    PlayerStats s2{};
    s2.harvestsBySpecies = {1, 0, 1, 1, 2, 1};
    s2.longestKillM = 82.5f;
    s2.huntScore = 320;
    int got3 = evaluateAchievements(p, s2, false);
    if (got3 != 2 || p.careerScore != 700 || isMasterHunter(p) ||
        isAchievementUnlocked(p, AchievementId::MasterEthics))
        return fail("LongShot + GrandSlam unlock failed or Master unlocked prematurely below 3800 pts");
    if (p.lifetimeHarvests[4] != 2 || p.lifetimeHarvests[5] != 1)
        return fail("Fox and Bear lifetime harvests did not accumulate");

    // Climb to 3799 pts (1 point short of Master) -> still Marksman, NOT Master!
    resetOutingTracking(p);
    PlayerStats s3{};
    s3.huntScore = 3099;
    evaluateAchievements(p, s3, false);
    if (p.careerScore != 3799 || hunterRankIndex(p.careerScore) != 4 || isMasterHunter(p) ||
        isAchievementUnlocked(p, AchievementId::MasterEthics))
        return fail("Master wrongly unlocked at 3799 careerScore");

    // 1 more point -> 3800 pts -> MASTER rank & MasterEthics unlocked!
    s3.huntScore = 3100;
    int gotMaster = evaluateAchievements(p, s3, false);
    if (gotMaster != 1 || p.careerScore != kMasterRankPoints || hunterRankIndex(p.careerScore) != 5 ||
        !isMasterHunter(p) || unlockedAchievementCount(p) != kAchievementCount)
        return fail("Master rank / MasterEthics failed to unlock cleanly at 3800 pts");
    if (!isHatUnlocked(p, 7) || !isHatUnlocked(p, 8) || !isHatUnlocked(p, 9) || !isGlassesUnlocked(p, 5))
        return fail("final cosmetic items did not unlock");

    // 4. Atomic JSON save/load round-trip + legacy v1 upgrade & locked-item enforcement
    p.sleeveColor = 14;  // Blaze Orange
    p.glassesIndex = 5;  // Brass Round
    p.hatIndex = 9;      // Wizard Hat
    p.leftHanded = true;
    p.bearQuestCompleted = true;
    namespace fs = std::filesystem;
    fs::path tmpPath = fs::temp_directory_path() / "alder_beck_wardrobe_test.json";
    if (!saveWardrobeProfile(tmpPath.string(), p)) return fail("saveWardrobeProfile failed");

    WardrobeProfile loaded{};
    if (!loadWardrobeProfile(tmpPath.string(), loaded)) return fail("loadWardrobeProfile failed");
    if (loaded.sleeveColor != 14 || loaded.glassesIndex != 5 || loaded.hatIndex != 9 ||
        !loaded.leftHanded || !loaded.bearQuestCompleted || !isMasterHunter(loaded) ||
        loaded.careerScore != kMasterRankPoints ||
        loaded.lifetimeHarvests[4] != 2 || loaded.lifetimeHarvests[5] != 1 ||
        unlockedAchievementCount(loaded) != kAchievementCount ||
        loaded.lifetimeTracksInspected != 5 || loaded.bestHuntScore != 3100 ||
        std::abs(loaded.longestKillM - 82.5f) > 0.01f)
        return fail("wardrobe save/load round-trip mismatch");

    // Older / tampered file lacking "leftHanded", "careerScore" & "bearQuestCompleted" with 4-element lifetimeHarvests
    // derives careerScore = max(0, 10*175) = 1750 (WOODSMAN, < Master), defaults bearQuestCompleted=false, and clamps locked cosmetics
    {
        std::ofstream tamper(tmpPath, std::ios::binary | std::ios::trunc);
        tamper << R"({"version":1,"sleeveColor":7,"glassesIndex":4,"hatIndex":8,"lifetimeHarvests":[2,3,1,4],"unlocked":[false,false,false,false,false,false,false]})";
    }
    WardrobeProfile clamped{};
    clamped.leftHanded = true;
    clamped.bearQuestCompleted = true;
    if (!loadWardrobeProfile(tmpPath.string(), clamped)) return fail("tampered load failed");
    if (clamped.sleeveColor != 7 || clamped.glassesIndex != 0 || clamped.hatIndex != 0 ||
        clamped.leftHanded || clamped.bearQuestCompleted || isMasterHunter(clamped) ||
        clamped.careerScore != 1750 || hunterRankIndex(clamped.careerScore) != 3 ||
        clamped.lifetimeHarvests[0] != 2 || clamped.lifetimeHarvests[3] != 4 ||
        clamped.lifetimeHarvests[4] != 0 || clamped.lifetimeHarvests[5] != 0)
        return fail("loadWardrobeProfile allowed locked cosmetics or failed legacy 4-species/careerScore/bearQuestCompleted upgrade");

    // Legacy Master file lacking "careerScore" but with unlocked[MasterEthics]==true floors cleanly to 3800
    {
        std::ofstream legMaster(tmpPath, std::ios::binary | std::ios::trunc);
        legMaster << R"({"version":1,"sleeveColor":2,"bestHuntScore":320,"lifetimeHarvests":[1,1,0,0],"unlocked":[true,true,false,false,false,true,false]})";
    }
    WardrobeProfile upgradedMaster{};
    if (!loadWardrobeProfile(tmpPath.string(), upgradedMaster)) return fail("legacy master load failed");
    if (upgradedMaster.careerScore != kMasterRankPoints || !isMasterHunter(upgradedMaster))
        return fail("legacy Master profile failed to floor careerScore to kMasterRankPoints");

    std::error_code ec;
    fs::remove(tmpPath, ec);
    return true;
}

} // namespace reserve
