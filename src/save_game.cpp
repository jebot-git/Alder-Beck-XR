#include "save_game.hpp"
#include "paths.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>

namespace reserve {
namespace {
using json = nlohmann::json;

json vecToJson(iron::Vec3 v) { return json::array({v.x, v.y, v.z}); }

iron::Vec3 jsonToVec(const json& j, iron::Vec3 fallback = {}) {
    if (!j.is_array() || j.size() < 3) return fallback;
    return {j[0].get<float>(), j[1].get<float>(), j[2].get<float>()};
}

json serializeWeather(const Weather& w) {
    return {
        {"wind", vecToJson(w.wind)},
        {"rain", w.rain},
        {"fog", w.fog},
        {"gust", w.gust},
        {"daylight", w.daylight},
        {"cloud", w.cloud},
        {"wetness", w.wetness},
        {"elapsed", w.elapsed},
        {"gustClock", w.gustClock}
    };
}

void deserializeWeather(const json& j, Weather& w) {
    w.wind = jsonToVec(j.value("wind", json::array()), w.wind);
    w.rain = j.value("rain", w.rain);
    w.fog = j.value("fog", w.fog);
    w.gust = j.value("gust", w.gust);
    w.daylight = j.value("daylight", w.daylight);
    w.cloud = j.value("cloud", w.cloud);
    w.wetness = j.value("wetness", w.wetness);
    w.elapsed = j.value("elapsed", w.elapsed);
    w.gustClock = j.value("gustClock", w.gustClock);
}

json serializeStats(const PlayerStats& s) {
    return {
        {"shotsFired", s.shotsFired},
        {"shotsHit", s.shotsHit},
        {"shotsByWeapon", s.shotsByWeapon},
        {"vitalHits", s.vitalHits},
        {"instantKills", s.instantKills},
        {"harvestsBySpecies", s.harvestsBySpecies},
        {"organHits", {
            {"brain", s.organHits.brain},
            {"spine", s.organHits.spine},
            {"heart", s.organHits.heart},
            {"lungs", s.organHits.lungs},
            {"liver", s.organHits.liver},
            {"gut", s.organHits.gut},
            {"bone", s.organHits.bone},
            {"flesh", s.organHits.flesh}
        }},
        {"longestKillM", s.longestKillM},
        {"distanceWalkedM", s.distanceWalkedM},
        {"tracksInspected", s.tracksInspected},
        {"timePlayedSec", s.timePlayedSec},
        {"huntScore", s.huntScore},
        {"cleanKills", s.cleanKills},
        {"ethicalKills", s.ethicalKills},
        {"multiShotKills", s.multiShotKills},
        {"unrecoveredWounded", s.unrecoveredWounded},
        {"totalKillShots", s.totalKillShots}
    };
}

void deserializeStats(const json& j, PlayerStats& s) {
    s = {};
    s.shotsFired = j.value("shotsFired", 0);
    s.shotsHit = j.value("shotsHit", 0);
    if (j.contains("shotsByWeapon") && j["shotsByWeapon"].is_array()) {
        for (size_t i = 0; i < 3 && i < j["shotsByWeapon"].size(); ++i)
            s.shotsByWeapon[i] = j["shotsByWeapon"][i].get<int>();
    }
    s.vitalHits = j.value("vitalHits", 0);
    s.instantKills = j.value("instantKills", 0);
    if (j.contains("harvestsBySpecies") && j["harvestsBySpecies"].is_array()) {
        for (size_t i = 0; i < 6 && i < j["harvestsBySpecies"].size(); ++i)
            s.harvestsBySpecies[i] = j["harvestsBySpecies"][i].get<int>();
    }
    if (j.contains("organHits") && j["organHits"].is_object()) {
        const auto& o = j["organHits"];
        s.organHits.brain = o.value("brain", 0);
        s.organHits.spine = o.value("spine", 0);
        s.organHits.heart = o.value("heart", 0);
        s.organHits.lungs = o.value("lungs", 0);
        s.organHits.liver = o.value("liver", 0);
        s.organHits.gut = o.value("gut", 0);
        s.organHits.bone = o.value("bone", 0);
        s.organHits.flesh = o.value("flesh", 0);
    }
    s.longestKillM = j.value("longestKillM", 0.f);
    s.distanceWalkedM = j.value("distanceWalkedM", 0.f);
    s.tracksInspected = j.value("tracksInspected", 0);
    s.timePlayedSec = j.value("timePlayedSec", 0.f);
    s.huntScore = j.value("huntScore", 0);
    s.cleanKills = j.value("cleanKills", 0);
    s.ethicalKills = j.value("ethicalKills", 0);
    s.multiShotKills = j.value("multiShotKills", 0);
    s.unrecoveredWounded = j.value("unrecoveredWounded", 0);
    s.totalKillShots = j.value("totalKillShots", 0);
}

json serializeAnimal(const Animal& a) {
    json route = json::array();
    for (const auto& wp : a.route) route.push_back(vecToJson(wp));

    json wounds = json::array();
    int nW = std::clamp(a.woundCount, 0, Animal::maxWounds);
    for (int i = 0; i < nW; ++i) {
        wounds.push_back({
            {"localPos", vecToJson(a.wounds[i].localPos)},
            {"state", int(a.wounds[i].state)},
            {"time", a.wounds[i].time},
            {"radius", a.wounds[i].radius}
        });
    }

    return {
        {"id", a.id},
        {"species", a.species},
        {"p", vecToJson(a.p)}, {"goal", vecToJson(a.goal)}, {"home", vecToJson(a.home)},
        {"yaw", a.yaw}, {"time", a.time}, {"fear", a.fear}, {"hunger", a.hunger},
        {"thirst", a.thirst}, {"bleed", a.bleed}, {"health", a.health}, {"stride", a.stride},
        {"drip", a.drip}, {"pause", a.pause},
        {"state", int(a.state)}, {"recovered", a.recovered},
        {"wound", vecToJson(a.wound)}, {"woundState", int(a.woundState)}, {"woundTime", a.woundTime},
        {"intent", int(a.intent)}, {"route", route}, {"rethink", a.rethink}, {"leftStep", a.leftStep},
        {"forage", vecToJson(a.forage)}, {"threat", vecToJson(a.threat)},
        {"group", a.group}, {"natalGroup", a.natalGroup},
        {"nativeForage", vecToJson(a.nativeForage)}, {"nativeHome", vecToJson(a.nativeHome)},
        {"solitaryBoar", a.solitaryBoar}, {"isolatesInSpring", a.isolatesInSpring},
        {"waterOffset", a.waterOffset},
        {"suspicion", a.suspicion}, {"alarm", a.alarm}, {"nerve", a.nerve},
        {"vitality", a.vitality}, {"vigilance", a.vigilance},
        {"circulation", a.circulation}, {"breath", a.breath}, {"fatigue", a.fatigue},
        {"clot", a.clot}, {"trauma", a.trauma},
        {"wounds", wounds}, {"woundCount", a.woundCount}, {"woundCursor", a.woundCursor},
        {"mobility", a.mobility}, {"bloodKind", int(a.bloodKind)},
        {"scatTimer", a.scatTimer}, {"twigCooldown", a.twigCooldown}, {"beddedSign", a.beddedSign},
        {"callTimer", a.callTimer}, {"alarmCallCooldown", a.alarmCallCooldown},
        {"shelterNeed", a.shelterNeed}, {"mateNeed", a.mateNeed}, {"waryTimer", a.waryTimer},
        {"fleeDistGoal", a.fleeDistGoal}, {"fledDist", a.fledDist},
        {"migrationGoal", vecToJson(a.migrationGoal)}, {"migrationTimer", a.migrationTimer},
        {"displaced", a.displaced},
        {"prevState", int(a.prevState)}, {"prevTime", a.prevTime},
        {"blendTime", a.blendTime}, {"blendDuration", a.blendDuration},
        {"sleepPhase", a.sleepPhase}, {"wakeTarget", int(a.wakeTarget)},
        {"woundedByPlayer", a.woundedByPlayer},
        {"playerShots", a.playerShots},
        {"vitalStruck", a.vitalStruck},
        {"ethicalCaliber", a.ethicalCaliber},
        {"firstHitTime", a.firstHitTime},
        {"deathTime", a.deathTime},
        {"penalizedUnrecovered", a.penalizedUnrecovered},
        {"panic", a.panic}, {"emigrating", a.emigrating},
        {"hitSummary", {
            {"hits", a.hitSummary.hits},
            {"primaryOrgan", int(a.hitSummary.primaryOrgan)},
            {"fatalOrgan", int(a.hitSummary.fatalOrgan)},
            {"lastAmmo", int(a.hitSummary.lastAmmo)},
            {"lastDistanceM", a.hitSummary.lastDistanceM},
            {"lastPenetrationCm", a.hitSummary.lastPenetrationCm},
            {"heartHit", a.hitSummary.heartHit},
            {"doubleLung", a.hitSummary.doubleLung},
            {"instantKill", a.hitSummary.instantKill},
            {"exited", a.hitSummary.exited}
        }}
    };
}

Animal deserializeAnimal(const json& j) {
    Animal a{};
    a.id = j.value("id", 0u);
    a.species = std::clamp(j.value("species", 0), 0, 5);
    a.p = jsonToVec(j.value("p", json::array()));
    a.goal = jsonToVec(j.value("goal", json::array()), a.p);
    a.home = jsonToVec(j.value("home", json::array()), a.p);
    a.yaw = j.value("yaw", 0.f);
    a.time = j.value("time", 0.f);
    a.fear = j.value("fear", 0.f);
    a.hunger = j.value("hunger", 0.f);
    a.thirst = j.value("thirst", 0.f);
    a.bleed = j.value("bleed", 0.f);
    a.health = j.value("health", 1.f);
    a.stride = j.value("stride", 0.f);
    a.drip = j.value("drip", 0.f);
    a.pause = j.value("pause", 0.f);
    a.state = static_cast<State>(std::clamp(j.value("state", 0), 0, int(GetUp)));
    a.recovered = j.value("recovered", false);
    a.wound = jsonToVec(j.value("wound", json::array()));
    a.woundState = static_cast<State>(std::clamp(j.value("woundState", 0), 0, int(GetUp)));
    a.woundTime = j.value("woundTime", 0.f);
    a.intent = static_cast<State>(std::clamp(j.value("intent", 0), 0, int(GetUp)));
    if (j.contains("route") && j["route"].is_array()) {
        for (const auto& wp : j["route"]) a.route.push_back(jsonToVec(wp));
    }
    a.rethink = j.value("rethink", 0.f);
    a.leftStep = j.value("leftStep", false);
    a.forage = jsonToVec(j.value("forage", json::array()), a.p);
    a.threat = jsonToVec(j.value("threat", json::array()));
    a.group = j.value("group", 0);
    a.natalGroup = j.value("natalGroup", 0);
    a.nativeForage = jsonToVec(j.value("nativeForage", json::array()), a.forage);
    a.nativeHome = jsonToVec(j.value("nativeHome", json::array()), a.home);
    a.solitaryBoar = j.value("solitaryBoar", false);
    a.isolatesInSpring = j.value("isolatesInSpring", false);
    a.waterOffset = j.value("waterOffset", 0.f);
    a.suspicion = j.value("suspicion", 0.f);
    a.alarm = j.value("alarm", 0.f);
    a.nerve = j.value("nerve", 1.f);
    a.vitality = j.value("vitality", 0.5f);
    a.vigilance = j.value("vigilance", 0.f);
    a.circulation = j.value("circulation", 1.f);
    a.breath = j.value("breath", 1.f);
    a.fatigue = j.value("fatigue", 0.f);
    a.clot = j.value("clot", 0.f);
    a.trauma = j.value("trauma", 0.f);
    a.woundCount = std::clamp(j.value("woundCount", 0), 0, Animal::maxWounds);
    a.woundCursor = std::clamp(j.value("woundCursor", 0), 0, Animal::maxWounds - 1);
    if (j.contains("wounds") && j["wounds"].is_array()) {
        int idx = 0;
        for (const auto& wj : j["wounds"]) {
            if (idx >= Animal::maxWounds) break;
            a.wounds[idx].localPos = jsonToVec(wj.value("localPos", json::array()));
            a.wounds[idx].state = static_cast<State>(std::clamp(wj.value("state", 0), 0, int(GetUp)));
            a.wounds[idx].time = wj.value("time", 0.f);
            a.wounds[idx].radius = wj.value("radius", 0.08f);
            ++idx;
        }
        a.woundCount = std::min(a.woundCount, idx);
    }
    a.mobility = j.value("mobility", 1.f);
    a.bloodKind = static_cast<BloodKind>(std::clamp(j.value("bloodKind", 0), 0, 3));
    a.scatTimer = j.value("scatTimer", 55.f);
    a.twigCooldown = j.value("twigCooldown", 0.f);
    a.beddedSign = j.value("beddedSign", false);
    a.callTimer = j.value("callTimer", 28.f);
    a.alarmCallCooldown = j.value("alarmCallCooldown", 0.f);
    a.shelterNeed = j.value("shelterNeed", 0.f);
    a.mateNeed = j.value("mateNeed", 0.f);
    a.waryTimer = j.value("waryTimer", 0.f);
    a.fleeDistGoal = j.value("fleeDistGoal", 0.f);
    a.fledDist = j.value("fledDist", 0.f);
    a.migrationGoal = jsonToVec(j.value("migrationGoal", json::array()), a.forage);
    a.migrationTimer = j.value("migrationTimer", 140.f);
    a.displaced = j.value("displaced", false);
    a.prevState = static_cast<State>(std::clamp(j.value("prevState", int(a.state)), 0, int(GetUp)));
    a.prevTime = j.value("prevTime", 0.f);
    a.blendTime = j.value("blendTime", 0.f);
    a.blendDuration = j.value("blendDuration", 0.f);
    a.sleepPhase = j.value("sleepPhase", 0.f);
    a.wakeTarget = static_cast<State>(std::clamp(j.value("wakeTarget", int(Idle)), 0, int(GetUp)));
    a.woundedByPlayer = j.value("woundedByPlayer", false);
    a.playerShots = j.value("playerShots", 0);
    a.vitalStruck = j.value("vitalStruck", false);
    a.ethicalCaliber = j.value("ethicalCaliber", true);
    a.firstHitTime = j.value("firstHitTime", -1.f);
    a.deathTime = j.value("deathTime", -1.f);
    a.penalizedUnrecovered = j.value("penalizedUnrecovered", false);
    a.panic = j.value("panic", 0.f);
    a.emigrating = j.value("emigrating", false);
    if (j.contains("hitSummary") && j["hitSummary"].is_object()) {
        const auto& h = j["hitSummary"];
        a.hitSummary.hits = h.value("hits", 0);
        a.hitSummary.primaryOrgan = static_cast<Organ>(std::clamp(h.value("primaryOrgan", 0), 0, int(Organ::Brain)));
        a.hitSummary.fatalOrgan = static_cast<Organ>(std::clamp(h.value("fatalOrgan", 0), 0, int(Organ::Brain)));
        a.hitSummary.lastAmmo = static_cast<AmmoType>(std::clamp(h.value("lastAmmo", 0), 0, int(AmmoType::Count) - 1));
        a.hitSummary.lastDistanceM = h.value("lastDistanceM", 0.f);
        a.hitSummary.lastPenetrationCm = h.value("lastPenetrationCm", 0.f);
        a.hitSummary.heartHit = h.value("heartHit", false);
        a.hitSummary.doubleLung = h.value("doubleLung", false);
        a.hitSummary.instantKill = h.value("instantKill", false);
        a.hitSummary.exited = h.value("exited", false);
    }
    return a;
}

json serializeMark(const Mark& m) {
    return {
        {"p", vecToJson(m.p)},
        {"yaw", m.yaw},
        {"age", m.age},
        {"species", m.species},
        {"blood", m.blood},
        {"weathering", m.weathering},
        {"bloodKind", int(m.bloodKind)},
        {"kind", int(m.kind)},
        {"inspected", m.inspected},
        {"scale", m.scale},
        {"animalId", m.animalId}
    };
}

Mark deserializeMark(const json& j) {
    Mark m{};
    m.p = jsonToVec(j.value("p", json::array()));
    m.yaw = j.value("yaw", 0.f);
    m.age = j.value("age", 0.f);
    m.species = std::clamp(j.value("species", 0), 0, 5);
    m.blood = j.value("blood", false);
    m.weathering = j.value("weathering", 0.f);
    m.bloodKind = static_cast<BloodKind>(std::clamp(j.value("bloodKind", 0), 0, 3));
    int defaultKind = m.blood ? int(SignKind::Blood) : int(SignKind::Footprint);
    m.kind = static_cast<SignKind>(std::clamp(j.value("kind", defaultKind), 0, int(SignKind::Blood)));
    m.blood = (m.kind == SignKind::Blood);
    m.inspected = j.value("inspected", false);
    m.scale = j.value("scale", 1.f);
    m.animalId = j.value("animalId", 0u);
    return m;
}

json serializeQuest(const ActiveQuest& q) {
    return {
        {"active", q.active},
        {"freeRoam", q.freeRoam},
        {"title", q.title},
        {"targetSpecies", json::array({q.targetSpecies[0], q.targetSpecies[1]})},
        {"targetCount", json::array({q.targetCount[0], q.targetCount[1]})},
        {"harvestedCount", json::array({q.harvestedCount[0], q.harvestedCount[1]})},
        {"objectiveCount", q.objectiveCount},
        {"rewardBonus", q.rewardBonus},
        {"completed", q.completed}
    };
}

void deserializeQuest(const json& j, ActiveQuest& q) {
    q = {};
    q.active = j.value("active", false);
    q.freeRoam = j.value("freeRoam", true);
    q.title = j.value("title", std::string{});
    if (j.contains("targetSpecies") && j["targetSpecies"].is_array()) {
        for (size_t i = 0; i < 2 && i < j["targetSpecies"].size(); ++i)
            q.targetSpecies[i] = std::clamp(j["targetSpecies"][i].get<int>(), -1, 5);
    }
    if (j.contains("targetCount") && j["targetCount"].is_array()) {
        for (size_t i = 0; i < 2 && i < j["targetCount"].size(); ++i)
            q.targetCount[i] = std::max(0, j["targetCount"][i].get<int>());
    }
    if (j.contains("harvestedCount") && j["harvestedCount"].is_array()) {
        for (size_t i = 0; i < 2 && i < j["harvestedCount"].size(); ++i)
            q.harvestedCount[i] = std::max(0, j["harvestedCount"][i].get<int>());
    }
    q.objectiveCount = std::clamp(j.value("objectiveCount", 0), 0, 2);
    q.rewardBonus = std::max(0, j.value("rewardBonus", 0));
    q.completed = j.value("completed", false);
}

json serializeFirearm(const FirearmState& w) {
    json mag = json::array();
    int n = std::clamp(w.magCount, 0, FirearmState::MaxMagCapacity);
    for (int i = 0; i < n; ++i) mag.push_back(int(w.magRounds[i]));
    return {
        {"kind", int(w.kind)},
        {"chamber", int(w.chamber)},
        {"chamberAmmo", int(w.chamberAmmo)},
        {"magRounds", mag},
        {"magCount", n},
        {"magCapacity", w.magCapacity},
        {"spareBySlot", json::array({w.spareBySlot[0], w.spareBySlot[1], w.spareBySlot[2]})},
        {"spareAmmo", w.spareAmmo},
        {"selectedAmmo", int(w.selectedAmmo)},
        {"magInserted", w.magInserted},
        {"spareMags", w.spareMags},
        {"safetyOn", w.safetyOn},
        {"hammer", int(w.hammer)},
        {"leverPos", w.leverPos},
        {"leverLatchedOpen", w.leverLatchedOpen},
        {"boltRotate", w.boltRotate},
        {"boltSlide", w.boltSlide},
        {"boltExtracted", w.boltExtracted},
        {"pumpTravel", w.pumpTravel},
        {"slideLocked", w.slideLocked},
        {"pumpExtracted", w.pumpExtracted},
        {"lifterLoaded", w.lifterLoaded},
        {"lifterAmmo", int(w.lifterAmmo)}
    };
}

void deserializeFirearm(const json& j, FirearmState& w) {
    w.chamber = static_cast<ChamberState>(std::clamp(j.value("chamber", int(ChamberState::Live)), 0, 2));
    w.chamberAmmo = static_cast<AmmoType>(std::clamp(j.value("chamberAmmo", int(w.chamberAmmo)), 0, int(AmmoType::Count) - 1));
    w.magCapacity = std::clamp(j.value("magCapacity", w.magCapacity), 1, FirearmState::MaxMagCapacity);
    w.magCount = std::clamp(j.value("magCount", 0), 0, w.magCapacity);
    if (j.contains("magRounds") && j["magRounds"].is_array()) {
        int idx = 0;
        for (const auto& r : j["magRounds"]) {
            if (idx >= w.magCapacity) break;
            w.magRounds[idx++] = static_cast<AmmoType>(std::clamp(r.get<int>(), 0, int(AmmoType::Count) - 1));
        }
        w.magCount = std::min(w.magCount, idx);
    }
    w.spareAmmo = std::max(0, j.value("spareAmmo", w.spareAmmo));
    w.selectedAmmo = static_cast<AmmoType>(std::clamp(j.value("selectedAmmo", int(w.selectedAmmo)), 0, int(AmmoType::Count) - 1));
    if (j.contains("spareBySlot") && j["spareBySlot"].is_array() && j["spareBySlot"].size() >= 3) {
        for (int i = 0; i < 3; ++i) {
            w.spareBySlot[i] = std::max(0, j["spareBySlot"][i].get<int>());
        }
        w.syncSpareTotal();
    } else {
        w.spareBySlot[0] = w.spareBySlot[1] = w.spareBySlot[2] = 0;
        int slot = beltSlotForAmmo(w.selectedAmmo);
        w.spareBySlot[slot] = w.spareAmmo;
        w.syncSpareTotal();
    }
    w.magInserted = j.value("magInserted", true);
    w.spareMags = std::max(0, j.value("spareMags", w.spareMags));
    w.safetyOn = j.value("safetyOn", false);
    w.hammer = static_cast<HammerState>(std::clamp(j.value("hammer", int(HammerState::FullCock)), 0, 2));
    w.triggerReset = true;
    w.leverPos = std::clamp(j.value("leverPos", 0.f), 0.f, 1.f);
    w.leverLatchedOpen = j.value("leverLatchedOpen", false);
    w.loadingGateDepress = 0.f;
    w.boltRotate = std::clamp(j.value("boltRotate", 0.f), 0.f, 1.f);
    w.boltSlide = std::clamp(j.value("boltSlide", 0.f), 0.f, 1.f);
    w.boltExtracted = j.value("boltExtracted", false);
    w.pumpTravel = std::clamp(j.value("pumpTravel", 0.f), 0.f, 1.f);
    w.slideLocked = j.value("slideLocked", true);
    w.pumpExtracted = j.value("pumpExtracted", false);
    w.lifterLoaded = j.value("lifterLoaded", false);
    w.lifterAmmo = static_cast<AmmoType>(std::clamp(j.value("lifterAmmo", int(AmmoType::ShotgunBuck00)), 0, int(AmmoType::Count) - 1));
}
} // namespace

std::string defaultSavePath() {
    namespace fs = std::filesystem;
    return (fs::path(userDataDir()) / "save.json").string();
}

bool saveExists(const std::string& path) {
    std::error_code ec;
    return !path.empty() && std::filesystem::is_regular_file(path, ec);
}

bool saveGame(const std::string& path,
              const SaveSnapshot& snap,
              const Sim& sim,
              const FirearmSystem& firearms,
              std::string* err) {
    try {
        namespace fs = std::filesystem;
        fs::path target(path);
        if (target.has_parent_path()) {
            std::error_code ec;
            fs::create_directories(target.parent_path(), ec);
            if (ec) {
                if (err) *err = "Failed to create save directory: " + ec.message();
                return false;
            }
        }

        json animals = json::array();
        for (const auto& a : sim.animals) animals.push_back(serializeAnimal(a));

        json marks = json::array();
        for (const auto& m : sim.marks) marks.push_back(serializeMark(m));

        json pendingPacks = json::array();
        for (const auto& p : sim.pendingPacks) {
            pendingPacks.push_back({
                {"species", p.species},
                {"count", p.count},
                {"timer", p.timer},
                {"departedEdge", p.departedEdge}
            });
        }

        json weapons = json::array();
        for (int i = 0; i < 3; ++i) weapons.push_back(serializeFirearm(firearms.weapon(i)));

        json root = {
            {"version", 1},
            {"player", {
                {"pos", vecToJson(snap.playerPos)},
                {"startPos", vecToJson(snap.startPos)},
                {"yaw", snap.playerYaw},
                {"equipped", snap.equipped},
                {"braced", snap.braced},
                {"blindIndex", snap.blindIndex},
                {"lureType", std::clamp(snap.lureType, 0, 1)}
            }},
            {"sim", {
                {"hour", sim.hour},
                {"yearDay", sim.yearDay},
                {"autoTime", sim.autoTime},
                {"autoWeather", sim.autoWeather},
                {"recoveries", sim.recoveries},
                {"signTick", sim.signTick},
                {"signWear", sim.signWear},
                {"noise", sim.noise},
                {"noiseRadius", sim.noiseRadius},
                {"trackedAnimalId", sim.trackedAnimalId},
                {"nextAnimalId", sim.nextAnimalId},
                {"migrationEpoch", sim.migrationEpoch},
                {"simTime", sim.simTime},
                {"activeQuest", serializeQuest(sim.activeQuest)},
                {"pendingPacks", pendingPacks},
                {"weather", serializeWeather(sim.weather)},
                {"stats", serializeStats(sim.stats)},
                {"lastSignInfo", {
                    {"valid", sim.lastSignInfo.valid},
                    {"species", sim.lastSignInfo.species},
                    {"kind", int(sim.lastSignInfo.kind)},
                    {"bloodKind", int(sim.lastSignInfo.bloodKind)},
                    {"ageSec", sim.lastSignInfo.ageSec},
                    {"yaw", sim.lastSignInfo.yaw},
                    {"worldPos", vecToJson(sim.lastSignInfo.worldPos)},
                    {"inspectSeq", sim.lastSignInfo.inspectSeq}
                }},
                {"animals", animals},
                {"marks", marks}
            }},
            {"firearms", {
                {"equipped", firearms.equipped()},
                {"weapons", weapons}
            }}
        };

        fs::path tmp = target;
        tmp += ".tmp";
        {
            std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
            if (!out) {
                if (err) *err = "Unable to open temp save file for writing";
                return false;
            }
            out << root.dump(2) << '\n';
            out.flush();
            if (!out.good()) {
                if (err) *err = "Write error while saving game";
                return false;
            }
        }
        if (!atomicReplaceFile(tmp, target, err)) {
            return false;
        }
        return true;
    } catch (const std::exception& e) {
        if (err) *err = e.what();
        return false;
    }
}

bool loadGame(const std::string& path,
              SaveSnapshot& snap,
              Sim& sim,
              FirearmSystem& firearms,
              std::string* err) {
    try {
        std::ifstream in(path, std::ios::binary);
        if (!in) {
            if (err) *err = "Save file not found";
            return false;
        }
        json root;
        in >> root;
        if (!root.is_object() || root.value("version", 0) != 1 ||
            !root.contains("player") || !root.contains("sim") || !root.contains("firearms")) {
            if (err) *err = "Invalid or unsupported save file schema";
            return false;
        }

        // Parse into temporary objects first so a corrupt file never mutates live state.
        SaveSnapshot newSnap{};
        const auto& pj = root["player"];
        newSnap.playerPos = jsonToVec(pj.value("pos", json::array()));
        newSnap.startPos = jsonToVec(pj.value("startPos", json::array()), newSnap.playerPos);
        newSnap.playerYaw = pj.value("yaw", 0.f);
        newSnap.equipped = std::clamp(pj.value("equipped", 0), 0, 2);
        newSnap.braced = pj.value("braced", false);
        newSnap.blindIndex = std::max(0, pj.value("blindIndex", 0));
        newSnap.lureType = std::clamp(pj.value("lureType", 0), 0, 1);

        const auto& sj = root["sim"];
        std::vector<Animal> newAnimals;
        if (sj.contains("animals") && sj["animals"].is_array()) {
            newAnimals.reserve(sj["animals"].size());
            int loadedBears = 0;
            for (const auto& aj : sj["animals"]) {
                Animal a = deserializeAnimal(aj);
                if (a.species == 5 && ++loadedBears > 1) continue; // Hard cap: <= 1 Bear on reserve
                newAnimals.push_back(std::move(a));
            }
        }
        std::vector<Mark> newMarks;
        if (sj.contains("marks") && sj["marks"].is_array()) {
            newMarks.reserve(sj["marks"].size());
            for (const auto& mj : sj["marks"]) newMarks.push_back(deserializeMark(mj));
        }
        Weather newWeather{};
        if (sj.contains("weather") && sj["weather"].is_object()) {
            deserializeWeather(sj["weather"], newWeather);
        }
        PlayerStats newStats{};
        if (sj.contains("stats") && sj["stats"].is_object()) {
            deserializeStats(sj["stats"], newStats);
        }
        ActiveQuest newQuest{};
        if (sj.contains("activeQuest") && sj["activeQuest"].is_object()) {
            deserializeQuest(sj["activeQuest"], newQuest);
        }
        SignInspection newSign{};
        if (sj.contains("lastSignInfo") && sj["lastSignInfo"].is_object()) {
            const auto& lj = sj["lastSignInfo"];
            newSign.valid = lj.value("valid", false);
            newSign.species = std::clamp(lj.value("species", 0), 0, 5);
            newSign.kind = static_cast<SignKind>(std::clamp(lj.value("kind", 0), 0, int(SignKind::Blood)));
            newSign.bloodKind = static_cast<BloodKind>(std::clamp(lj.value("bloodKind", 0), 0, 3));
            newSign.ageSec = lj.value("ageSec", 0.f);
            newSign.yaw = lj.value("yaw", 0.f);
            newSign.worldPos = jsonToVec(lj.value("worldPos", json::array()));
            newSign.inspectSeq = lj.value("inspectSeq", 0u);
        }

        const auto& fj = root["firearms"];
        std::array<FirearmState, 3> newWeapons;
        for (int i = 0; i < 3; ++i) newWeapons[i] = firearms.weapon(i);
        if (fj.contains("weapons") && fj["weapons"].is_array()) {
            for (int i = 0; i < 3 && size_t(i) < fj["weapons"].size(); ++i) {
                deserializeFirearm(fj["weapons"][i], newWeapons[i]);
            }
        }
        int newEquipped = std::clamp(fj.value("equipped", newSnap.equipped), 0, 2);

        // Commit atomically.
        snap = newSnap;
        snap.equipped = newEquipped;
        sim.hour = std::fmod(std::max(0.f, sj.value("hour", 9.5f)), 24.f);
        sim.yearDay = sj.value("yearDay", 272);
        sim.autoTime = sj.value("autoTime", false);
        sim.autoWeather = sj.value("autoWeather", false);
        sim.recoveries = sj.value("recoveries", 0);
        sim.signTick = sj.value("signTick", 0.f);
        sim.signWear = sj.value("signWear", 0.f);
        sim.noise = sj.value("noise", 0.f);
        sim.noiseRadius = sj.value("noiseRadius", 53.f);
        sim.trackedAnimalId = sj.value("trackedAnimalId", 0u);
        std::uint32_t maxId = 0;
        for (auto& a : newAnimals) {
            if (a.id == 0) a.id = ++maxId;
            else maxId = std::max(maxId, a.id);
            a.progressOrigin = a.p;
            a.stuckTimer = 0.f;
        }
        sim.nextAnimalId = std::max(sj.value("nextAnimalId", maxId + 1), maxId + 1);
        std::vector<PendingPack> newPendingPacks;
        if (sj.contains("pendingPacks") && sj["pendingPacks"].is_array()) {
            for (const auto& pj2 : sj["pendingPacks"]) {
                int sp = pj2.value("species", 0);
                if (sp == 5) continue; // Bears never immigrate via pending packs
                PendingPack p{};
                p.species = std::clamp(sp, 0, 4);
                p.count = std::clamp(pj2.value("count", 1), 1, 6);
                p.timer = std::max(0.f, pj2.value("timer", 30.f));
                p.departedEdge = std::clamp(pj2.value("departedEdge", -1), -1, 3);
                newPendingPacks.push_back(p);
            }
        }
        sim.migrationEpoch = sj.value("migrationEpoch", 0u);
        sim.simTime = sj.value("simTime", 0.f);
        sim.pendingPacks = std::move(newPendingPacks);
        sim.weather = newWeather;
        sim.stats = newStats;
        sim.activeQuest = std::move(newQuest);
        sim.lastSignInfo = newSign;
        sim.animals = std::move(newAnimals);
        sim.marks = std::move(newMarks);
        sim.shots.clear();
        sim.impacts.clear();
        sim.brushEvents.clear();
        sim.playerStepDist = 0.f;
        sim.brushNoise = 0.f;
        sim.brushNoiseRange = 0.f;
        sim.playerMauled = false;
        sim.bearAssaultActive = false;

        firearms.reset();
        for (int i = 0; i < 3; ++i) firearms.weaponMut(i) = newWeapons[i];
        firearms.setEquipped(newEquipped);
        firearms.syncAfterRestore();
        firearms.syncToKits(sim.kits);
        firearms.clearEvents();
        return true;
    } catch (const std::exception& e) {
        if (err) *err = e.what();
        return false;
    }
}

bool testSaveGame() {
    auto check = [](bool ok, const char* msg) {
        if (!ok) throw std::runtime_error(std::string("SaveGame test failed: ") + msg);
    };
    namespace fs = std::filesystem;
    const fs::path tmpPath = fs::temp_directory_path() / "alder_beck_lure_save_test.json";
    std::error_code ec;
    fs::remove(tmpPath, ec);

    Sim simOut(4242, BearSpawnMode::GuaranteedQuest);
    simOut.stats.harvestsBySpecies = {1, 0, 2, 1, 3, 1};
    FirearmSystem faOut;
    faOut.applyHuntLoadout(defaultLoadoutConfig(WeaponKind::BoltRifle));
    SaveSnapshot snapOut{};
    snapOut.playerPos = {12.f, 18.f, -25.f};
    snapOut.startPos = {10.f, 18.f, -20.f};
    snapOut.playerYaw = 0.75f;
    snapOut.equipped = 1;
    snapOut.braced = true;
    snapOut.blindIndex = 2;
    snapOut.lureType = 1; // Boar Lure

    std::string err;
    check(saveGame(tmpPath.string(), snapOut, simOut, faOut, &err), "saveGame failed");

    Sim simIn(1111, BearSpawnMode::None);
    FirearmSystem faIn;
    SaveSnapshot snapIn{};
    check(loadGame(tmpPath.string(), snapIn, simIn, faIn, &err), "loadGame failed");
    check(snapIn.lureType == 1, "loadGame did not round-trip lureType == 1 (Boar)");
    check(snapIn.blindIndex == 2 && snapIn.equipped == 1 && snapIn.braced,
          "loadGame did not preserve player snapshot fields");
    check(simIn.stats.harvestsBySpecies[4] == 3 && simIn.stats.harvestsBySpecies[5] == 1,
          "loadGame did not round-trip Fox & Bear harvestsBySpecies");
    int foxesLoaded = 0, bearsLoaded = 0;
    for (const auto& a : simIn.animals) {
        if (a.species == 4) ++foxesLoaded;
        if (a.species == 5) ++bearsLoaded;
    }
    check(foxesLoaded >= 1 && bearsLoaded == 1, "loadGame did not preserve Fox and single Bear");

    // Verify tampered save with 2 Bears is clamped strictly to <= 1 Bear on load,
    // and legacy 4-species saves missing lureType load cleanly.
    {
        json root;
        {
            std::ifstream in(tmpPath, std::ios::binary);
            in >> root;
        }
        root["player"].erase("lureType");
        root["sim"]["stats"]["harvestsBySpecies"] = json::array({1, 2, 0, 1});
        for (const auto& aj : root["sim"]["animals"]) {
            if (aj.value("species", 0) == 5) {
                json dupBear = aj;
                dupBear["id"] = 999999u;
                root["sim"]["animals"].push_back(dupBear);
                break;
            }
        }
        {
            std::ofstream out(tmpPath, std::ios::binary | std::ios::trunc);
            out << root.dump(2) << '\n';
        }
        SaveSnapshot legacySnap{};
        legacySnap.lureType = 1;
        check(loadGame(tmpPath.string(), legacySnap, simIn, faIn, &err), "legacy v1 loadGame failed");
        check(legacySnap.lureType == 0, "legacy save missing lureType must default to 0 (Deer)");
        check(simIn.stats.harvestsBySpecies[4] == 0 && simIn.stats.harvestsBySpecies[5] == 0,
              "legacy 4-species save must default Fox & Bear harvests to 0");
        int cappedBears = 0;
        for (const auto& a : simIn.animals) if (a.species == 5) ++cappedBears;
        check(cappedBears <= 1, "loadGame failed to enforce <= 1 Bear cap");
    }

    fs::remove(tmpPath, ec);
    return true;
}

} // namespace reserve
