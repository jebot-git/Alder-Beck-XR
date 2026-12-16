#pragma once
#include "vector.hpp"
#include "weather.hpp"
#include "equipment.hpp"
#include "anatomy.hpp"
#include <array>
#include <vector>
#include <random>
#include <functional>
#include <optional>
#include <cstdint>
#include <string>

namespace reserve {
using iron::Vec3;
enum State { Idle, Walk, Run, Feed, Drink, Rest, Alert, Hurt, Fall, LayDown, GetUp };

enum class Stance : std::uint8_t {
    Standing = 0,
    Crouching = 1,
    Prone = 2
};

enum class SignKind : std::uint8_t {
    Footprint = 0,
    Droppings = 1,
    BrokenTwig = 2,
    Bed = 3,
    Blood = 4
};

enum class BearSpawnMode : std::uint8_t {
    None = 0,
    RandomFreeRoam = 1,
    GuaranteedQuest = 2
};

enum class AssaultState : std::uint8_t {
    None = 0,
    Warning = 1,
    Charging = 2
};

const char* signKindName(SignKind kind);
const char* speciesName(int species);

struct Wound {
    Vec3 localPos{};
    State state = Idle;
    float time = 0.f;
    float radius = 0.08f;
};

struct HitSummary {
    int hits = 0;
    Organ primaryOrgan = Organ::None;
    Organ fatalOrgan = Organ::None;
    AmmoType lastAmmo = AmmoType::Rifle3030;
    float lastDistanceM = 0.f;
    float lastPenetrationCm = 0.f;
    bool heartHit = false;
    bool doubleLung = false;
    bool instantKill = false;
    bool exited = false;
};

struct OrganStats {
    int brain = 0;
    int spine = 0;
    int heart = 0;
    int lungs = 0;
    int liver = 0;
    int gut = 0;
    int bone = 0;
    int flesh = 0;
};

struct PlayerStats {
    int shotsFired = 0;
    int shotsHit = 0;
    std::array<int, 3> shotsByWeapon{};
    int vitalHits = 0;
    int instantKills = 0;
    std::array<int, 6> harvestsBySpecies{};
    OrganStats organHits{};
    float longestKillM = 0.f;
    float distanceWalkedM = 0.f;
    int tracksInspected = 0;
    float timePlayedSec = 0.f;
    int huntScore = 0;
    int cleanKills = 0;
    int ethicalKills = 0;
    int multiShotKills = 0;
    int unrecoveredWounded = 0;
    int totalKillShots = 0;

    float accuracyPct() const {
        return shotsFired > 0 ? (100.f * float(shotsHit) / float(shotsFired)) : 0.f;
    }
    int totalHarvests() const {
        return harvestsBySpecies[0] + harvestsBySpecies[1] + harvestsBySpecies[2] +
               harvestsBySpecies[3] + harvestsBySpecies[4] + harvestsBySpecies[5];
    }
    const char* ethicalGrade() const;
};

struct SignInspection {
    bool valid = false;
    int species = 0;
    SignKind kind = SignKind::Footprint;
    BloodKind bloodKind = BloodKind::LightFlesh;
    float ageSec = 0.f;
    float yaw = 0.f;
    Vec3 worldPos{};
    std::uint32_t inspectSeq = 0;
};

struct Animal {
    static constexpr int maxWounds = 8;

    int species = 0;
    Vec3 p{}, goal{}, home{};
    float yaw = 0, time = 0, fear = 0, hunger = 0, thirst = 0, bleed = 0, health = 1, stride = 0, drip = 0, pause = 0;
    State state = Idle;
    bool recovered = false;
    Vec3 wound{};
    State woundState = Idle;
    float woundTime = 0;
    State intent = Idle;
    std::vector<Vec3> route; // Next waypoint is at the back.
    float rethink = 0;
    bool leftStep = false;
    Vec3 forage{}, threat{};
    int group = 0, natalGroup = 0;
    Vec3 nativeForage{}, nativeHome{};
    bool solitaryBoar = false, isolatesInSpring = false;
    float waterOffset = 0;
    float suspicion = 0, alarm = 0, nerve = 1, vitality = .5f, vigilance = 0;
    float circulation = 1, breath = 1, fatigue = 0, clot = 0, trauma = 0;

    // Extended anatomy & multi-wound state
    std::array<Wound, maxWounds> wounds{};
    int woundCount = 0;
    int woundCursor = 0;
    float mobility = 1.f;
    BloodKind bloodKind = BloodKind::LightFlesh;
    HitSummary hitSummary{};

    // Normal wildlife sign, alert-exit & vocalization timers
    float scatTimer = 40.f;
    float twigCooldown = 0.f;
    bool beddedSign = false;
    float callTimer = 28.f;
    float alarmCallCooldown = 0.f;
    float residualBloodTimer = 0.f;
    float alertHold = 0.f;
    float alertCooldown = 0.f;

    // 4 basic needs (hunger & thirst above) + slow migration & post-startle wariness
    float shelterNeed = 0.f;
    float mateNeed = 0.f;
    float waryTimer = 0.f;
    float fleeDistGoal = 0.f;
    float fledDist = 0.f;
    Vec3 migrationGoal{};
    float migrationTimer = 140.f;
    bool displaced = false;

    // Smooth cross-clip animation blending & sleeping breath phase
    State prevState = Idle;
    float prevTime = 0.f;
    float blendTime = 0.f;
    float blendDuration = 0.f;
    float sleepPhase = 0.f;
    State wakeTarget = Idle;
    std::uint32_t id = 0;
    bool woundedByPlayer = false;
    int playerShots = 0;
    bool vitalStruck = false;
    bool ethicalCaliber = true;
    float firstHitTime = -1.f;
    float deathTime = -1.f;
    bool penalizedUnrecovered = false;
    std::uint32_t lastHitDischargeId = 0;
    float panic = 0.f;
    bool emigrating = false;
    Vec3 progressOrigin{};
    float stuckTimer = 0.f;
    float bushSoundTimer = 0.f;
    float waterSplashTimer = 0.f;
    bool lureActive = false;
    Vec3 lureTarget{};
    float lureTimer = 0.f;
    int lureHeardCount = 0;
    float lureDecayTimer = 0.f;

    // Predator AI (Fox stalking / Bear territorial warning & aggressive assault)
    AssaultState assaultState = AssaultState::None;
    float assaultTimer = 0.f;
    float assaultRoarCooldown = 0.f;
    std::uint32_t preyAnimalId = 0;
};

struct Mark {
    Vec3 p{};
    float yaw = 0, age = 0;
    int species = 0;
    bool blood = false;
    float weathering = 0;
    BloodKind bloodKind = BloodKind::LightFlesh;
    SignKind kind = SignKind::Footprint;
    bool inspected = false;
    float scale = 1.f;
    std::uint32_t animalId = 0;
};

struct Shot {
    Vec3 p{}, v{};
    float age = 0;
    int profile = 0;
    AmmoType ammo = AmmoType::Rifle3030;
    Vec3 origin{};
    float muzzleSpeed = 0.f;    // >0 for ballistic shots from fire/fireBallistic; 0 for legacy synthetic shots
    float drag = 0.f;           // 0 => fallback to profile resistance
    float massGrams = 11.0f;
    float penetrationCm = 46.f;
    float woundRadius = 0.055f;
    std::uint32_t dischargeId = 0;
};

struct ImpactEvent {
    Vec3 worldPos{};
    Vec3 worldDir{0, 0, -1};
    int species = -1; // -1 = terrain/tree, 0..5 = animal
    Organ organ = Organ::None;
    bool antler = false;
    bool exited = false;
    BloodKind bloodKind = BloodKind::LightFlesh;
};

struct BrushStepEvent {
    Vec3 pos{};
    float intensity = 0.f;
    bool twigSnap = false;
    bool inBush = false;
    bool isAnimal = false;
};

struct AnimalSoundEvent {
    Vec3 pos{};
    int species = 0;
    bool alarm = false;
    float gain = 1.f;
};

struct WaterSplashEvent {
    Vec3 pos{};
    float intensity = 0.f;
};

enum class ZoneMarkKind : std::uint8_t {
    Circle = 0,     // standard hand-drawn red sharpie circle + species label
    VagueCross = 1  // vague hand-drawn sharpie 'X' for active Bear quest broad territory
};

struct GameZone {
    float x = 0.f;
    float z = 0.f;
    float radius = 135.f;
    int species = 0;
    ZoneMarkKind markKind = ZoneMarkKind::Circle;
};

struct PendingPack {
    int species = 0;
    int count = 1;
    float timer = 0.f;
    int departedEdge = -1; // 0=-X, 1=+X, 2=-Z, 3=+Z
};

struct QuestOffer {
    std::string title;
    int targetSpecies[2] = {-1, -1};
    int targetCount[2] = {0, 0};
    int objectiveCount = 0;
    int rewardBonus = 0;
    bool freeRoam = false;
    float startHour = 6.5f;
    WeatherPreset weatherPreset = WeatherPreset::ClearFair;
    bool adverseConditions = false;
};

struct ActiveQuest {
    bool active = false;
    bool freeRoam = true;
    std::string title;
    int targetSpecies[2] = {-1, -1};
    int targetCount[2] = {0, 0};
    int harvestedCount[2] = {0, 0};
    int objectiveCount = 0;
    int rewardBonus = 0;
    bool completed = false;
};

struct HuntSummary {
    bool valid = false;
    std::string reason;
    std::string questTitle;
    bool questCompleted = false;
    int harvests = 0;
    int huntScore = 0;
    int cleanKills = 0;
    int unrecovered = 0;
    const char* grade = "UNRATED";
};

QuestOffer generateFreeRoamOffer(std::uint32_t seed);
std::vector<QuestOffer> generateQuestOffers(std::uint32_t seed, bool masterUnlocked = false,
                                            bool bearQuestCompleted = false);

void advanceShot(Shot&, const Weather&, float);
// Shared erosion lifetime (seconds) for wildlife signs; protected (tracked / recently-tracked / wounded) trails last 4x.
float markLifetime(SignKind kind, bool protectedMark);

struct RecentTracked {
    std::uint32_t animalId = 0;
    float remainingSec = 0.f;
};

struct Sim {
    std::vector<Animal> animals;
    std::vector<Mark> marks;
    std::vector<Shot> shots;
    std::vector<ImpactEvent> impacts;
    std::vector<BrushStepEvent> brushEvents;
    std::vector<AnimalSoundEvent> animalSounds;
    std::vector<WaterSplashEvent> animalSplashes;
    std::mt19937 rng{6401};
    std::function<std::optional<float>(const Animal&, Vec3, Vec3)> modelContact;
    std::function<std::optional<MeshHit>(const Animal&, Vec3, Vec3)> anatomyContact;
    float hour = 6.25f, cooldown = 0, noise = 0, noiseRadius = 53.f;
    float playerStepDist = 0.f, brushNoise = 0.f, brushNoiseRange = 0.f;
    float playerTwigCooldown = 0.f;
    float callQuietTimer = 0.f;
    int yearDay = -1;
    bool autoTime = true;
    bool autoWeather = true;
    Weather weather;
    std::array<Loadout, 3> kits = freshKits();
    int recoveries = 0;
    float signTick = 0, signWear = 0;
    PlayerStats stats{};
    SignInspection lastSignInfo{};
    std::uint32_t nextDischargeId = 1;
    std::array<std::uint32_t, 16> hitDischarges{};
    int hitDischargeCursor = 0;
    std::uint32_t trackedAnimalId = 0;
    std::array<RecentTracked, 2> recentTrackedIds{};
    std::uint32_t nextAnimalId = 1;
    std::vector<PendingPack> pendingPacks;
    std::uint32_t migrationEpoch = 0;
    float simTime = 0.f;
    ActiveQuest activeQuest{};
    bool playerMauled = false;
    bool bearAssaultActive = false;

    explicit Sim(std::uint32_t seed = std::random_device{}(), int day = 272,
                 BearSpawnMode bearMode = BearSpawnMode::RandomFreeRoam);
    Sim(std::uint32_t seed, BearSpawnMode bearMode);
    void setDay(int day);
    void applyConditions(float startHour, WeatherPreset preset);
    void startQuest(const QuestOffer& offer);
    void tick(float dt, Vec3 eye, float moveSpeed, Stance stance);
    void tick(float dt, Vec3 eye, bool moving, bool crouch);
    // Legacy-compatible fire (uses kits[gear], cooldown, and defaultAmmoForGear(gear))
    void fire(Vec3 eye, Vec3 dir, int gear = 0);
    // Direct realistic ballistic discharge (called by FirearmSystem after chamber validation)
    void fireBallistic(Vec3 muzzlePos, Vec3 muzzleDir, AmmoType ammo, int gear = -1);
    // Sound a handheld hunting lure (0=Deer, 1=Boar); returns count of animals that heard & reacted.
    int useLure(Vec3 origin, int lureType, bool cupped = false);
    bool interact(Vec3 eye);
    // Gaze-ray FOV track selection (selects prints inside forward FOV before falling back to underfoot).
    bool interact(Vec3 eye, Vec3 lookDir);
    // Optical rangefinder raycast (animals, tree trunks, terrain); returns metres or -1 if sky/beyond maxDist.
    float measureRange(Vec3 origin, Vec3 dir, float maxDist = 700.f, int* hitSpecies = nullptr) const;
    // True if animalId is actively tracked, within recent-tracking grace (180s), or wounded by the player.
    bool isProtectedTrackAnimal(std::uint32_t animalId) const;
    // Relocate any animal within minDist of startPos so the player never spawns on top of game.
    void clearStartVicinity(Vec3 startPos, float minDist = 115.f);
    // Broad rough hunting habitat areas (4-6 clusters) for cartographic map circles.
    std::vector<GameZone> gameZones() const;
};

float planar(Vec3 a, Vec3 b);
int testSimulation();
} // namespace reserve
