#pragma once
#include "equipment.hpp"
#include "headset.hpp"
#include "mesh_renderer.hpp"
#include <array>
#include <functional>

namespace reserve {
struct FirearmEvent;

enum class ImpactKind : int {
    Dust = 0,
    Wood = 1,
    Blood = 2
};

class Effects {
public:
    using TerrainHeightFn = std::function<float(float x, float z)>;
    using BounceCallback = std::function<void(iron::Vec3 pos, bool isShotgunHull, float speed)>;

    explicit Effects(iron::MeshRenderer&);
    ~Effects();
    Effects(const Effects&) = delete;
    Effects& operator=(const Effects&) = delete;

    void setTerrainHeight(TerrainHeightFn fn) { terrainHeight_ = std::move(fn); }
    void setBounceCallback(BounceCallback cb) { bounceCallback_ = std::move(cb); }

    // Legacy update signature preserved for compatibility
    void update(iron::Vec3 wind, float dt, bool fired, iron::Vec3 tip);

    // Rich caliber-scaled muzzle blast, casing ejection, and impact particles
    void triggerMuzzleBlast(iron::Vec3 muzzlePos, iron::Vec3 muzzleDir, AmmoType ammo);
    void spawnCasing(iron::Vec3 worldPos, iron::Vec3 worldVel, AmmoType ammo, bool spent);
    void spawnImpact(iron::Vec3 worldPos, iron::Vec3 normal, ImpactKind kind, float scale = 1.f);
    void handleFirearmEvent(const FirearmEvent& ev);

    void draw(iron::MeshFrame frame, const XrPlayer&, bool carryingLegacyToken = false) const;

private:
    static constexpr int MaxCasings = 24;
    static constexpr int MaxParticles = 32;

    struct Casing {
        bool active = false;
        bool spent = true;
        bool settled = false;
        int bounces = 0;
        AmmoType ammo = AmmoType::Rifle3030;
        iron::Vec3 pos{}, vel{};
        iron::Vec3 rot{}, angVel{};
        float age = 0.f;
        float floorFallback = 0.f;
    };

    struct Particle {
        bool active = false;
        ImpactKind kind = ImpactKind::Dust;
        iron::Vec3 pos{}, vel{};
        float age = 0.f;
        float life = 0.45f;
        float size = 0.03f;
    };

    iron::MeshRenderer& renderer;
    iron::MeshRenderer::GpuMesh flash{}, puff{}, token{};
    iron::MeshRenderer::GpuMesh dustPuff{}, woodChip{}, bloodPuff{};

    // Per-AmmoType spent (0) and live (1) casing/shell meshes
    std::array<std::array<iron::MeshRenderer::GpuMesh, 2>, static_cast<std::size_t>(AmmoType::Count)> casingMeshes{};

    // Active muzzle blast state
    iron::Vec3 origin{}, muzzleDir{0, 0, -1}, drift{};
    float age = 1.f;
    float flashDuration = 0.048f;
    float smokeDuration = 0.72f;
    float flashScale = 1.f;
    float smokeScale = 1.f;
    int puffCount = 4;

    std::array<Casing, MaxCasings> casings{};
    int nextCasing_ = 0;
    std::array<Particle, MaxParticles> particles{};
    int nextParticle_ = 0;
    unsigned rngState_ = 0x9e3779b9u;

    TerrainHeightFn terrainHeight_;
    BounceCallback bounceCallback_;

    float nextRand();
    void stepCasings(float dt);
    void stepParticles(iron::Vec3 wind, float dt);
};

} // namespace reserve
