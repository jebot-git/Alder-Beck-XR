#pragma once
#include "vector.hpp"
#include <array>
#include <string>

namespace reserve {

struct PlayerStats;

inline constexpr int kSleeveColorCount = 16;
inline constexpr int kGlassesCount = 6;
inline constexpr int kHatsCount = 10;
inline constexpr int kHunterRankCount = 6;
inline constexpr int kMasterRankPoints = 3800;

struct HunterRankDef {
    const char* name;
    int minPoints;
};

inline constexpr std::array<HunterRankDef, kHunterRankCount> kHunterRanks{{
    {"NOVICE",   0},
    {"TRACKER",  350},
    {"STALKER",  900},
    {"WOODSMAN", 1650},
    {"MARKSMAN", 2600},
    {"MASTER",   kMasterRankPoints}
}};

struct SleeveColor {
    const char* name;
    iron::Vec3 rgb;
};

inline constexpr std::array<SleeveColor, kSleeveColorCount> kSleeveColors{{
    {"Olive Drab",   {0.38f, 0.43f, 0.27f}},
    {"Forest Pine",  {0.18f, 0.34f, 0.22f}},
    {"Bark Brown",   {0.38f, 0.26f, 0.17f}},
    {"Field Khaki",  {0.62f, 0.56f, 0.39f}},
    {"Slate Grey",   {0.39f, 0.43f, 0.47f}},
    {"Charcoal",     {0.20f, 0.21f, 0.23f}},
    {"Autumn Rust",  {0.64f, 0.29f, 0.16f}},
    {"Ochre Tan",    {0.69f, 0.50f, 0.24f}},
    {"Waxed Navy",   {0.16f, 0.23f, 0.36f}},
    {"Crimson Wool", {0.58f, 0.16f, 0.18f}},
    {"Moss Sage",    {0.44f, 0.52f, 0.38f}},
    {"Sand Dune",    {0.76f, 0.69f, 0.55f}},
    {"Espresso",     {0.24f, 0.16f, 0.12f}},
    {"Deep Teal",    {0.14f, 0.36f, 0.38f}},
    {"Blaze Orange", {0.92f, 0.42f, 0.08f}},
    {"Ivory Canvas", {0.84f, 0.81f, 0.74f}}
}};

enum class AchievementId : int {
    None = -1,
    FirstHarvest = 0,
    CleanMarksman = 1,
    QuestHunter = 2,
    LongShot = 3,
    Woodsman = 4,
    MasterEthics = 5,
    GrandSlam = 6,
    Count = 7
};

inline constexpr int kAchievementCount = static_cast<int>(AchievementId::Count);

struct AchievementDef {
    AchievementId id;
    const char* name;
    const char* description;
};

inline constexpr std::array<AchievementDef, kAchievementCount> kAchievements{{
    {AchievementId::FirstHarvest,  "First Harvest",  "Harvest your first animal"},
    {AchievementId::CleanMarksman, "Clean Marksman", "1-shot ethical vital kill"},
    {AchievementId::QuestHunter,   "Quest Hunter",   "Complete 1 hunting quest"},
    {AchievementId::LongShot,      "Long Shot",      "Harvest from 75m+"},
    {AchievementId::Woodsman,      "Woodsman",       "Inspect 5 wildlife tracks"},
    {AchievementId::MasterEthics,  "Master Ethics",  "Reach Master rank (3800 pts)"},
    {AchievementId::GrandSlam,     "Grand Slam",     "Harvest all 4 species"}
}};

struct CosmeticItem {
    const char* name;
    const char* md3File;
    AchievementId requiredAchievement;
};

inline constexpr std::array<CosmeticItem, kGlassesCount> kGlassesCatalog{{
    {"None",          "",                    AchievementId::None},
    {"Round Wire",    "glasses_round.md3",   AchievementId::None},
    {"Wayfarer",      "glasses_square.md3",  AchievementId::None},
    {"Hunting Amber", "glasses_tactical.md3",AchievementId::CleanMarksman},
    {"Aviator",       "glasses_aviator.md3", AchievementId::QuestHunter},
    {"Brass Round",   "glasses_brass.md3",   AchievementId::MasterEthics}
}};

inline constexpr std::array<CosmeticItem, kHatsCount> kHatsCatalog{{
    {"None",         "",                  AchievementId::None},
    {"Flat Cap",     "hat_flatcap.md3",   AchievementId::None},
    {"Knit Beanie",  "hat_beanie.md3",    AchievementId::None},
    {"Army Cap",     "hat_army.md3",      AchievementId::None},
    {"Field Fedora", "hat_fedora.md3",    AchievementId::None},
    {"Robin Hood",   "hat_robinhood.md3", AchievementId::FirstHarvest},
    {"Santa Hat",    "hat_santa.md3",     AchievementId::Woodsman},
    {"Top Hat",      "hat_magician.md3",  AchievementId::LongShot},
    {"Witch Hat",    "hat_witch.md3",     AchievementId::MasterEthics},
    {"Wizard Hat",   "hat_wizard.md3",    AchievementId::GrandSlam}
}};

struct WardrobeProfile {
    int sleeveColor = 0;   // 0..15
    int glassesIndex = 0;  // 0..5
    int hatIndex = 0;      // 0..9
    bool leftHanded = false;
    bool unlocked[kAchievementCount] = {};

    // Cumulative lifetime progress across outings (persisted in profile.json)
    // Indexed by species: 0=Stag, 1=Doe, 2=Boar, 3=Rabbit, 4=Red Fox, 5=Brown Bear
    int lifetimeHarvests[6] = {0, 0, 0, 0, 0, 0};
    int lifetimeCleanKills = 0;
    int lifetimeQuestsCompleted = 0;
    int lifetimeTracksInspected = 0;
    int bestHuntScore = 0;
    int careerScore = 0;
    float longestKillM = 0.f;
    bool bearQuestCompleted = false;

    // Transient per-outing watermarks (not persisted; ensures evaluateAchievements is idempotent mid-outing)
    int outingHarvestsSeen[6] = {0, 0, 0, 0, 0, 0};
    int outingCleanKillsSeen = 0;
    int outingTracksSeen = 0;
    int outingScoreSeen = 0;
    bool outingQuestCounted = false;
};

inline constexpr const SleeveColor& sleeveColorDef(int idx) {
    int i = (idx >= 0 && idx < kSleeveColorCount) ? idx : 0;
    return kSleeveColors[static_cast<std::size_t>(i)];
}

inline constexpr const AchievementDef* achievementDef(AchievementId id) {
    int idx = static_cast<int>(id);
    if (idx < 0 || idx >= kAchievementCount) return nullptr;
    return &kAchievements[static_cast<std::size_t>(idx)];
}

bool isAchievementUnlocked(const WardrobeProfile& profile, AchievementId id);
bool isMasterHunter(const WardrobeProfile& profile);
int hunterRankIndex(int careerScore);
const char* hunterRankName(int careerScore);
int hunterRankMinPoints(int rankIndex);
int pointsToNextRank(int careerScore);
// Returns next rank title, or "" (empty string, never null) when already Master.
const char* nextHunterRankName(int careerScore);
bool isGlassesUnlocked(const WardrobeProfile& profile, int idx);
bool isHatUnlocked(const WardrobeProfile& profile, int idx);
int unlockedAchievementCount(const WardrobeProfile& profile);

// Clamps sleeveColor, glassesIndex, hatIndex to valid & unlocked entries.
void sanitizeWardrobeSelection(WardrobeProfile& profile);

// Call when deploying to a new Reserve outing so consecutive outings accumulate cleanly.
void resetOutingTracking(WardrobeProfile& profile);

// Merges outing stats idempotently into lifetime progress, unlocks newly earned achievements,
// and returns the number of newly unlocked achievements.
int evaluateAchievements(WardrobeProfile& profile, const PlayerStats& outingStats, bool questCompleted);

std::string defaultProfilePath();
bool saveWardrobeProfile(const std::string& path, const WardrobeProfile& profile);
bool loadWardrobeProfile(const std::string& path, WardrobeProfile& profile);

bool testWardrobe();

} // namespace reserve
