#pragma once
#include "vector.hpp"
#include <array>
#include <cstdint>

namespace reserve {
using iron::Vec3;

enum class Organ : std::uint8_t {
    None = 0,
    Antler,
    Flesh,
    LimbBone,
    ShoulderBone,
    PelvisBone,
    SkullBone,
    Gut,
    Liver,
    LeftLung,
    RightLung,
    Heart,
    Spine,
    Brain
};

enum class BloodKind : std::uint8_t {
    LightFlesh = 0,
    DarkVisceral = 1,
    FrothyLung = 2,
    HeavyArterial = 3
};

// Rigid orthonormal coordinate frame for one anatomical region (Head, Thorax, Abdomen).
struct RigidFrame {
    Vec3 origin{};
    Vec3 x{1, 0, 0};
    Vec3 y{0, 1, 0};
    Vec3 z{0, 0, 1};
};

struct AnatomyPose {
    // 0 = Head, 1 = Thorax, 2 = Abdomen
    std::array<RigidFrame, 3> rest{};
    std::array<RigidFrame, 3> posed{};
    bool valid = false;
};

struct MeshHit {
    float tEnter = 0.f;        // [0, 1] along swept tick segment
    float tExit = 1.f;         // >= tEnter, may exceed 1.f when extended to mesh exit
    Vec3 localEntry{};         // entry point in animal-local XR64 coords
    Vec3 localExit{};          // exit point in animal-local XR64 coords
    Vec3 localDir{0, 0, -1};   // unit ray direction in animal-local coords
    float bodyChordM = 0.25f;  // distance through animal mesh in meters
    bool antlerOnly = false;   // ray clipped stag antler only and missed body
    bool grazedAntler = false; // ray clipped antler before/alongside body
    AnatomyPose pose{};
};

struct OrganHit {
    Organ organ = Organ::None;
    float enterCm = 0.f;
    float exitCm = 0.f;
    float pathCm = 0.f;
};

struct TerminalParams {
    float impactSpeed = 700.f;      // m/s at impact
    float massGrams = 9.7f;         // projectile mass (g)
    float penetrationBudgetCm = 45.f; // remaining tissue-equivalent penetration (cm)
    float woundScale = 1.0f;        // expansion / caliber scaling
    float vitality = 0.5f;          // animal resilience [0,1]
};

struct TerminalResult {
    bool hitBody = false;
    bool antlerOnly = false;
    bool exited = false;
    bool instantKill = false;
    bool heartHit = false;
    bool leftLungHit = false;
    bool rightLungHit = false;
    bool liverHit = false;
    bool gutHit = false;
    bool limbBroken = false;
    bool boneHit = false;
    float penetrationUsedCm = 0.f;
    float impactEnergyJ = 0.f;
    float traumaAdd = 0.f;
    float bleedAdd = 0.f;
    float breathDrop = 0.f;
    float mobilityScale = 1.f;
    BloodKind bloodKind = BloodKind::LightFlesh;
    Organ primaryOrgan = Organ::None;
    Vec3 localExit{};
    int hitCount = 0;
    std::array<OrganHit, 8> hits{};
};

// Build a right-handed orthonormal frame from three non-collinear points.
RigidFrame makeFrame(Vec3 origin, Vec3 forwardPt, Vec3 sidePt);

// Analytical pose fallback for headless simulation without MD3 meshes.
// state matches reserve::State (0=Idle..8=Fall).
AnatomyPose fallbackAnatomyPose(int species, int state, float time);

// Compute tissue-equivalent penetration budget (cm) at current velocity.
float effectivePenetrationCm(float nominalPenCm, float currentSpeed, float muzzleSpeed);

// Trace a projectile ray through species-specific internal organ volumes.
TerminalResult evaluateImpact(int species, const MeshHit& hit, const TerminalParams& params);

// Species- and caliber-appropriate visual wound stain radius (meters).
float woundStainRadius(int species, float woundScale);

const char* organName(Organ organ);

} // namespace reserve
