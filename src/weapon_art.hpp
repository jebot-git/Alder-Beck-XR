#pragma once
#include "art.hpp"
#include "equipment.hpp"
#include "firearms.hpp"
#include "headset.hpp"
#include "mesh_renderer.hpp"
#include <array>
#include <memory>

namespace reserve {

class WeaponArt {
public:
    explicit WeaponArt(iron::MeshRenderer& renderer);
    ~WeaponArt();
    WeaponArt(const WeaponArt&) = delete;
    WeaponArt& operator=(const WeaponArt&) = delete;

    // Render remodeled OGA MD3 moving mechanical parts anchored to the equipped firearm's
    // world pose (pass recoil-adjusted pose: avp::multiply(player.gear, firearms.recoilMatrix())).
    void drawWeaponParts(iron::MeshFrame frame,
                         const avp::Matrix& weaponWorld,
                         const FirearmState& state,
                         const OffhandSnapshot& offhand) const;

    // Render realistic held 3D cartridge / shotgun shell / real detached enfield_mag.md3
    // in the player's offhand, plus the diegetic 3-slot waist ammo belt for all 3 firearms.
    void drawHeldAmmo(iron::MeshFrame frame,
                      const XrPlayer& player,
                      const OffhandSnapshot& offhand,
                      const FirearmState* activeState = nullptr) const;

    // Render a compact self-lit billboarded 3D ammo-type guide popup ~9.5 cm above the
    // shell/cartridge grab point whenever offhand hovers the waist belt or carries a round.
    void drawAmmoGuide(iron::MeshFrame frame,
                       const XrPlayer& player,
                       const OffhandSnapshot& offhand,
                       const FirearmState& activeState) const;

private:
    iron::MeshRenderer& renderer_;

    // Remodeled OGA CC0 MD3 articulated moving sub-parts (sharing original .tga textures)
    std::unique_ptr<ActorArt> huntingLever_;
    std::unique_ptr<ActorArt> huntingHammer_;
    std::unique_ptr<ActorArt> huntingBolt_;
    std::unique_ptr<ActorArt> huntingGate_;

    std::unique_ptr<ActorArt> enfieldBolt_;
    std::unique_ptr<ActorArt> enfieldMag_;
    std::unique_ptr<ActorArt> enfieldSafety_;

    std::unique_ptr<ActorArt> lightningPump_;
    std::unique_ptr<ActorArt> lightningBolt_;
    std::unique_ptr<ActorArt> lightningLifter_;
    std::unique_ptr<ActorArt> lightningSafety_;

    // Safety fire-ready red accents & crisp high-contrast front sight beads
    iron::MeshRenderer::GpuMesh boltSafetyDot_{};
    iron::MeshRenderer::GpuMesh crossBoltRedRing_{};
    iron::MeshRenderer::GpuMesh sightBead_{};
    iron::MeshRenderer::GpuMesh shotgunBead_{};

    // Detailed procedural 1:1 ammo meshes per AmmoType (9 loads): [0]=spent, [1]=live
    std::array<std::array<iron::MeshRenderer::GpuMesh, 2>, static_cast<std::size_t>(AmmoType::Count)> ammoMeshes_{};

    // Subtle diegetic warm metallic highlight ring for hovered physical grab zones
    iron::MeshRenderer::GpuMesh grabRing_{};

    // Floating billboarded ammo-type guide card (lazy RGBA8 upload)
    iron::MeshRenderer::GpuMesh guideQuad_{};
    mutable GLuint guideTex_ = 0;
    mutable int cachedGuideAmmo_ = -1;
    mutable int cachedGuideSpare_ = -1;
    mutable int cachedGuideSlot_ = -2;

    void drawLeverParts(iron::MeshFrame frame, const avp::Matrix& weaponWorld,
                        float lightYaw, const FirearmState& state) const;
    void drawBoltParts(iron::MeshFrame frame, const avp::Matrix& weaponWorld,
                       float lightYaw, const FirearmState& state) const;
    void drawPumpParts(iron::MeshFrame frame, const avp::Matrix& weaponWorld,
                       float lightYaw, const FirearmState& state) const;
    void drawGrabGlint(iron::MeshFrame frame, const avp::Matrix& weaponWorld,
                       const FirearmState& state, const OffhandSnapshot& offhand) const;
    void drawPouchBelt(iron::MeshFrame frame, const XrPlayer& player,
                       const OffhandSnapshot& offhand, const FirearmState& state) const;
    void drawAmmo(iron::MeshFrame frame, const avp::Matrix& pose, AmmoType ammo, bool spent) const;
    void updateGuideTexture(AmmoType ammo, int spare, int slot) const;
};

} // namespace reserve
