#pragma once
#include "art.hpp"
#include "equipment.hpp"
#include "headset.hpp"
#include "matrix.hpp"
#include "mesh_renderer.hpp"
#include "simulation.hpp"
#include "vector.hpp"
#include "wardrobe.hpp"
#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace reserve {

enum class LodgeAction : int {
    None = 0,
    Deploy,
    Quit
};

struct LodgeDeployRequest {
    WeaponLoadoutConfig loadout{};
    int blindIndex = 0; // 0..2 indexing LandmarkKind::HuntingBlind in vhunt::landmarks()
    QuestOffer quest{}; // selected harvest quest or freeRoam = true
    int lureType = 0;   // 0 = Deer Lure, 1 = Boar Lure
};

// Pure CPU logic, ray-station hit-testing, and RGBA8 canvas rasterizers for the 3D
// Hunting Lodge starting area (100% headless-testable in testLodge()).
class LodgeLogic {
public:
    static constexpr float RoomHalfX = 2.65f;
    static constexpr float RoomHalfZ = 1.95f;
    static constexpr iron::Vec3 StartPos{0.f, 0.f, 0.90f};

    static constexpr int LoadoutTexW  = 512;
    static constexpr int LoadoutTexH  = 600;
    static constexpr int MapTexSize   = 512;
    static constexpr int QuestTexW    = 512;
    static constexpr int QuestTexH    = 600;
    static constexpr int WardrobeTexW = 512;
    static constexpr int WardrobeTexH = 600;
    static constexpr int MirrorTexSize = 512;

    static constexpr float LoadoutW  = 1.02f;
    static constexpr float LoadoutH  = 1.12f;
    static constexpr float MapSizeM  = 0.84f;
    static constexpr float QuestW    = 1.06f;
    static constexpr float QuestH    = 1.14f;
    static constexpr float WardrobeW = 1.04f;
    static constexpr float WardrobeH = 1.16f;
    static constexpr float MirrorW   = 0.96f;
    static constexpr float MirrorH   = 1.36f;

    enum class Station : int { None = -1, Loadout = 0, Map = 1, Quest = 2, Wardrobe = 3 };

    struct BlindPin {
        int index = 0;
        std::string name;
        iron::Vec3 worldPos{};
        float u = 0.5f; // [0..1] map canvas coord
        float v = 0.5f;
    };

    LodgeLogic();

    void setQuestOffers(const std::vector<QuestOffer>& offers);
    void setFreeRoamOffer(const QuestOffer& offer);
    void setLastSummary(const HuntSummary& summary);
    void setProfile(const WardrobeProfile& profile);

    // Direct programmatic selectors (also exercised by testLodge)
    void selectWeapon(WeaponKind kind);
    void selectLure(int lureType); // 0 = Deer, 1 = Boar
    void adjustAmmoSlot(int slot, int delta);
    void setEvenAmmo();
    void setDefaultAmmo();
    void selectBlind(int index);
    void selectQuest(int index); // 0..2 = quest offer, 3 = Free Roam
    void selectSleeveColor(int index);
    void selectGlasses(int index);
    void stepGlasses(int delta);
    void selectHat(int index);
    void stepHat(int delta);

    LodgeAction update(const XrPlayer& player, const XrControls& controls, float dt);

    const WeaponLoadoutConfig& loadout() const { return loadout_; }
    int selectedLure() const { return lureType_; }
    const WardrobeProfile& profile() const { return profile_; }
    int browsedGlasses() const { return browseGlasses_; }
    int browsedHat() const { return browseHat_; }
    int selectedBlind() const { return blindIndex_; }
    int selectedQuestIndex() const { return selectedQuest_; }
    const std::vector<QuestOffer>& questOffers() const { return offers_; }
    const QuestOffer& freeRoamOffer() const { return freeRoamOffer_; }
    const std::vector<BlindPin>& blindPins() const { return blinds_; }
    const HuntSummary& lastSummary() const { return lastSummary_; }
    LodgeDeployRequest deployRequest() const;

    bool consumeHaptic();
    bool consumeWardrobeChanged();
    bool pointerHit() const { return pointerHit_; }
    iron::Vec3 pointerOrigin() const { return pointerOrigin_; }
    iron::Vec3 pointerEnd() const { return pointerEnd_; }
    Station hoveredStation() const { return hoveredStation_; }
    int hoveredButton() const { return hoveredButton_; }
    float animTime() const { return animTime_; }

    avp::Matrix loadoutBoardPose() const;
    avp::Matrix mapTablePose() const;
    avp::Matrix questBoardPose() const;
    avp::Matrix wardrobeBoardPose() const;
    avp::Matrix mirrorPose() const;

    bool rasterizeLoadoutIfDirty(std::vector<uint8_t>& rgba);
    bool rasterizeMapIfDirty(std::vector<uint8_t>& rgba);
    bool rasterizeQuestIfDirty(std::vector<uint8_t>& rgba);
    bool rasterizeWardrobeIfDirty(std::vector<uint8_t>& rgba);

private:
    struct RectBtn {
        float x0, y0, x1, y1; // normalized [0..1] canvas coords
        int id = 0;
    };

    WeaponLoadoutConfig loadout_{};
    int lureType_ = 0; // 0 = Deer, 1 = Boar
    WardrobeProfile profile_{};
    int browseGlasses_ = 0;
    int browseHat_ = 0;
    int blindIndex_ = 0;
    int selectedQuest_ = 0; // 0..2 = quest, 3 = Free Roam
    std::vector<QuestOffer> offers_;
    QuestOffer freeRoamOffer_{};
    std::vector<BlindPin> blinds_;
    HuntSummary lastSummary_{};

    Station hoveredStation_ = Station::None;
    int hoveredButton_ = -1;
    bool pointerHit_ = false;
    iron::Vec3 pointerOrigin_{};
    iron::Vec3 pointerEnd_{};
    bool hapticPending_ = false;
    bool wardrobeChanged_ = false;
    float animTime_ = 0.f;

    bool dirtyLoadout_ = true;
    bool dirtyMap_ = true;
    bool dirtyQuest_ = true;
    bool dirtyWardrobe_ = true;
    std::vector<uint8_t> mapBaseRgba_;

    void initBlinds();
    void ensureDefaultOffers();
    void buildMapBase();
    std::vector<RectBtn> loadoutButtons() const;
    std::vector<RectBtn> mapButtons() const;
    std::vector<RectBtn> questButtons() const;
    std::vector<RectBtn> wardrobeButtons() const;
};

class Lodge {
public:
    explicit Lodge(iron::MeshRenderer& renderer);
    ~Lodge();
    Lodge(const Lodge&) = delete;
    Lodge& operator=(const Lodge&) = delete;

    void setQuestOffers(const std::vector<QuestOffer>& offers) { logic_.setQuestOffers(offers); }
    void setFreeRoamOffer(const QuestOffer& offer) { logic_.setFreeRoamOffer(offer); }
    void setLastSummary(const HuntSummary& summary) { logic_.setLastSummary(summary); }
    void setProfile(const WardrobeProfile& profile) { logic_.setProfile(profile); }
    void selectLure(int lureType) { logic_.selectLure(lureType); }
    int selectedLure() const { return logic_.selectedLure(); }
    const WardrobeProfile& profile() const { return logic_.profile(); }
    bool consumeWardrobeChanged() { return logic_.consumeWardrobeChanged(); }

    LodgeAction update(const XrPlayer& player, const XrControls& controls, float dt);
    LodgeDeployRequest deployRequest() const { return logic_.deployRequest(); }
    const LodgeLogic& logic() const { return logic_; }
    LodgeLogic& logic() { return logic_; }
    bool consumeHaptic() { return logic_.consumeHaptic(); }

    // Render live planar reflection into the 512x512 mirror FBO (cabin interior, equipped MD3 glasses
    // & hat at tracked head pose, and live VR arms/sleeves + full hunting jacket via drawPlayerHands;
    // no visible head or legs). Call once per frame before the stereo eye loop in Lodge mode.
    void renderMirror(const XrPlayer& player, const WardrobeProfile& profile,
                      const std::vector<std::unique_ptr<ActorArt>>& gearArts,
                      const std::function<void(const iron::MeshFrame&)>& drawPlayerHands = {});

    // Render cozy 3D hunting cabin interior, mounted MD3 rifles, interactive stations, live mirror,
    // and optional laser pointer.
    void draw(iron::MeshFrame frame, const XrPlayer& player,
              const std::vector<std::unique_ptr<ActorArt>>& gearArts,
              bool showPointer = true) const;

    // Stereo-safe full-frustum matte-black fade transition overlay (alpha in [0, 1]; no-op if <= 0.001).
    void drawFadeOverlay(iron::MeshFrame frame, const avp::Matrix& eyeWorld,
                         const avp::Matrix& proj, float alpha) const;

private:
    iron::MeshRenderer& renderer_;
    mutable LodgeLogic logic_;

    iron::MeshRenderer::GpuMesh cabinMesh_{};
    iron::MeshRenderer::GpuMesh emberMesh_{};
    iron::MeshRenderer::GpuMesh flameMesh_{};
    iron::MeshRenderer::GpuMesh rackHighlightMesh_{};
    iron::MeshRenderer::GpuMesh lureHighlightMesh_{};
    iron::MeshRenderer::GpuMesh deerLureMesh_{};
    iron::MeshRenderer::GpuMesh boarLureMesh_{};
    mutable iron::MeshRenderer::GpuMesh ammoPileMesh_{};
    iron::MeshRenderer::GpuMesh loadoutQuad_{};
    iron::MeshRenderer::GpuMesh mapQuad_{};
    iron::MeshRenderer::GpuMesh questQuad_{};
    iron::MeshRenderer::GpuMesh wardrobeQuad_{};
    iron::MeshRenderer::GpuMesh mirrorQuad_{};
    iron::MeshRenderer::GpuMesh beamMesh_{};
    iron::MeshRenderer::GpuMesh dotMesh_{};
    iron::MeshRenderer::GpuMesh fadeQuad_{};

    GLuint loadoutTex_  = 0;
    GLuint mapTex_      = 0;
    GLuint questTex_    = 0;
    GLuint wardrobeTex_ = 0;

    GLuint mirrorFbo_   = 0;
    GLuint mirrorTex_   = 0;
    GLuint mirrorDepth_ = 0;

    mutable std::array<std::unique_ptr<ActorArt>, kGlassesCount> glassesArts_{};
    mutable std::array<std::unique_ptr<ActorArt>, kHatsCount> hatArts_{};

    mutable std::vector<uint8_t> loadoutRgba_;
    mutable std::vector<uint8_t> mapRgba_;
    mutable std::vector<uint8_t> questRgba_;
    mutable std::vector<uint8_t> wardrobeRgba_;
    mutable int cachedAmmoWeapon_ = -1;
    mutable std::array<int, 3> cachedAmmoCounts_{{-1, -1, -1}};

    void syncTextures() const;
    void syncAmmoPiles() const;
    ActorArt* ensureGlassesArt(int idx) const;
    ActorArt* ensureHatArt(int idx) const;
    void drawInteriorScene(iron::MeshFrame frame,
                           const std::vector<std::unique_ptr<ActorArt>>& gearArts,
                           bool includeSouthWallStations) const;
};

bool testLodge();

} // namespace reserve
