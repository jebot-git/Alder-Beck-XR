#pragma once

#include "mesh_renderer.hpp"
#include <cstdint>
#include <vector>

namespace vhunt {

inline constexpr float playLimit=750.f;
void checkHabitat();

enum class LandmarkKind : std::uint8_t {
    Meadow = 0,
    RockFormation = 1,
    GreatTree = 2,
    HuntingBlind = 3,
    SpringWaterfall = 4
};

struct Landmark {
    LandmarkKind kind = LandmarkKind::Meadow;
    iron::Vec3 pos{};
    float radius = 15.f;
    float yaw = 0.f;
    const char* name = "";
};

// All named natural and rustic landmarks across the reserve.
const std::vector<Landmark>& landmarks();
// 0..1 open meadow clearing factor (1 in meadow center, 0 in deep woodland) for cartographic shading.
float meadowFactor(float x, float z);

// Metres, Y up. Waterbank returns a point on the accessible western shore.
float groundHeight(float x, float z);
// Unit terrain surface normal at (x, z) computed from groundHeight.
iron::Vec3 groundNormal(float x, float z);
bool inWater(float x, float z);
// Standing water depth in metres (0 on dry land, ~0.65m in creek, up to ~1.65m in pond centers).
float waterDepth(float x, float z);
// True if (x, z) collides with any placed boulder/rock within pad metres.
bool rockBlocked(float x, float z, float pad = 0.35f);
// 0 outside placed shrubs/bushes, 0.3..1.0 inside a bush footprint (for player & wildlife rustle audio).
float bushDensity(float x, float z);
// World Y ceiling height of overhead rain shelter (hunting blind roofs, GreatTree & tree canopies),
// or 1e9f when open to the sky. Fast O(local cell) query for per-drop Rain::update culling.
float rainCeiling(float x, float z);
// Dry walkable terrain for wildlife navigation (blocked by water, steep slopes, rocks and trees).
bool walkable(float x, float z);
// Species-aware wildlife walkability: rabbits (3) require dry ground;
// stag (0), doe (1), and boar (2) may slowly wade shallow creeks (<= 0.95m depth)
// while staying blocked by deep pond centers (> 0.95m), steep slopes, rocks and trees.
bool animalWalkable(float x, float z, int species);
// Player-traversable terrain: allows wading across creeks and shallow water up to ~0.95m depth.
bool playerWalkable(float x, float z);
// Resolve a horizontal step from->to against bounds, trees, boulders, water, steep slopes,
// cliff drops, and (for the player) movement-gated downhill hill slide on steep embankments.
// Pass optional slideCarry (0..1) so hill slide activates only upon movement and decays
// cleanly to zero once movement ceases; stationary players with slideCarry == 0 never slide.
// Pass canWade = true for wading wildlife (stag/doe/boar) crossing shallow creeks (<= 0.95m).
// Returns resolved world position with y = groundHeight(x, z).
iron::Vec3 resolveMove(iron::Vec3 from, iron::Vec3 to, bool isPlayer, float dt,
                       float* slideCarry = nullptr, bool canWade = false);
// Pick a varied, scenic, dry, gentle-slope, rock/tree-free starting point (>= 120m from borders).
iron::Vec3 randomStartPosition(std::uint32_t seed);
// First segment contact in [0,1], or 2 if the segment clears every trunk.
float trunkContact(iron::Vec3 from, iron::Vec3 to);
iron::Vec3 waterBank(float z);
iron::Vec3 eastWaterBank(float z);
iron::Vec3 nearestWaterBank(float x,float z);
// Nearest point on the flowing creek bank (strictly excludes the 4 still ponds; ideal for stream audio).
iron::Vec3 nearestCreekBank(float x,float z);
float creekBankDistance(float x,float z);

class Habitat {
public:
    explicit Habitat(iron::MeshRenderer& renderer);
    ~Habitat();
    Habitat(const Habitat&) = delete;
    Habitat& operator=(const Habitat&) = delete;
    void draw(const iron::MeshFrame& frame, float hour = 6.25f, iron::Vec3 eye = {}, float cloud = 0,
              float rangeScale = 1.f, float animTime = 0.f, float rain = 0.f, float windSpeed = 0.f) const;
private:
    iron::MeshRenderer& renderer;
    struct Chunk {
        iron::MeshRenderer::GpuMesh bounds, ground, trees, distantTrees, understory;
        bool detailed=false, farTrees=false, cover=false;
    };
    mutable std::vector<Chunk> chunks;
    mutable int previousCell=-1;
    iron::MeshRenderer::GpuMesh sky, ridges, disc, stars;
    std::vector<iron::MeshRenderer::GpuMesh> landmarkMeshes;
    mutable iron::MeshRenderer::GpuMesh waterAnim;
    mutable size_t waterAnimCap = 0;
    mutable float waterAnimStamp = -1.f;
    mutable float waterFlowPhase = 0.f;
    mutable float pondDriftPhase = 0.f;
    mutable iron::Vec3 waterAnimEye{};
    GLuint atlas = 0;
};

}
