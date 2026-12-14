#pragma once
#include "headset.hpp"
#include "matrix.hpp"
#include "mesh_renderer.hpp"
#include "vector.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace reserve {

enum class MenuAction : int {
    None = 0,
    Resume,
    Save,
    Load,
    ReturnToLodge,
    ToggleTurnMode,
    ToggleHandedness,
    RecalibrateHeight,
    Quit
};

struct VrMenuStats {
    int shotsFired = 0;
    int shotsHit = 0;
    int vitalHits = 0;
    int instantKills = 0;
    std::array<int, 3> shotsByWeapon{};
    std::array<int, 6> harvestsBySpecies{}; // Stag, Doe, Boar, Rabbit, Fox, Bear
    int organBrain = 0, organSpine = 0, organHeart = 0, organLungs = 0;
    int organLiver = 0, organGut = 0, organBone = 0, organFlesh = 0;
    float longestKillM = 0.f;
    float distanceWalkedM = 0.f;
    float timePlayedSec = 0.f;
    int tracksInspected = 0;
    int huntScore = 0;
    int careerScore = 0;
    int cleanKills = 0;
    int ethicalKills = 0;
    int multiShotKills = 0;
    int unrecoveredWounded = 0;
    std::string ethicalGrade = "UNRATED";
    std::string lastTrackClue;
    int equippedWeapon = 0;
    int totalAmmoRemaining = 0;
    bool saveAvailable = false;
    bool smoothTurn = true;
    bool leftHanded = false;
    bool inLodge = false;
    std::string weaponLabel;
    std::string questStatus;
    std::string activeAmmoLabel;
    std::string statusBanner;
};

// Pure CPU state, ray-panel intersection, and RGBA8 canvas rasterizer
// (usable headlessly in --test as well as by GPU VrMenu renderer).
class VrMenuLogic {
public:
    static constexpr int TexWidth = 512;
    static constexpr int TexHeight = 640;
    static constexpr float PanelWidthM = 0.56f;
    static constexpr float PanelHeightM = 0.70f;

    enum class Page : int { Main = 0, Stats = 1 };

    struct Button {
        float x0, y0, x1, y1; // normalized [0..1] canvas coords (y=0 top, y=1 bottom)
        const char* label;
        MenuAction action;
        bool isStatsNav = false;
        bool isBackNav = false;
        bool enabled = true;
        bool activeHighlight = false;
        bool danger = false;
    };

    void open(const XrPlayer& player);
    void close();
    void toggle(const XrPlayer& player);
    bool isOpen() const { return open_; }
    Page page() const { return page_; }

    void setStatus(const std::string& msg, float durationSec = 3.0f);
    MenuAction update(const XrPlayer& player, const XrControls& controls,
                      const VrMenuStats& stats, float dt);

    const avp::Matrix& panelPose() const { return panelPose_; }
    bool pointerHit() const { return pointerHit_; }
    iron::Vec3 pointerOrigin() const { return pointerOrigin_; }
    iron::Vec3 pointerEnd() const { return pointerEnd_; }
    int hoveredIndex() const { return hoveredIndex_; }

    // Rasterizes the 512x640 RGBA8 menu texture when dirty; returns true if pixels updated.
    bool rasterizeIfDirty(const VrMenuStats& stats, std::vector<uint8_t>& rgba);

private:
    bool open_ = false;
    Page page_ = Page::Main;
    avp::Matrix panelPose_ = avp::identity;
    bool pointerHit_ = false;
    iron::Vec3 pointerOrigin_{};
    iron::Vec3 pointerEnd_{};
    int hoveredIndex_ = -1;
    bool dirty_ = true;
    std::string statusMsg_;
    float statusTimer_ = 0.f;
    int lastEquipped_ = -1;
    int lastAmmoRemaining_ = -1;
    bool lastSaveAvail_ = false;
    bool lastSmoothTurn_ = true;
    bool lastLeftHanded_ = false;
    bool lastInLodge_ = false;
    std::string lastAmmoLabel_;
    std::string lastWeaponLabel_;
    std::string lastQuestStatus_;
    int lastShots_ = -1;
    int lastTracks_ = -1;
    int lastHarvests_ = -1;
    int lastHuntScore_ = 0;
    int lastCareerScore_ = -1;
    int lastUnrecovered_ = -1;

    std::vector<Button> buttonsFor(const VrMenuStats& stats) const;
};

class VrMenu {
public:
    explicit VrMenu(iron::MeshRenderer& renderer);
    ~VrMenu();
    VrMenu(const VrMenu&) = delete;
    VrMenu& operator=(const VrMenu&) = delete;

    void open(const XrPlayer& player) { logic_.open(player); }
    void close() { logic_.close(); }
    void toggle(const XrPlayer& player) { logic_.toggle(player); }
    bool isOpen() const { return logic_.isOpen(); }
    void setStatus(const std::string& msg, float durationSec = 3.0f) { logic_.setStatus(msg, durationSec); }

    MenuAction update(const XrPlayer& player, const XrControls& controls,
                      const VrMenuStats& stats, float dt);
    void draw(iron::MeshFrame frame) const;

private:
    iron::MeshRenderer& renderer_;
    VrMenuLogic logic_;
    iron::MeshRenderer::GpuMesh panelMesh_{};
    iron::MeshRenderer::GpuMesh beamMesh_{};
    iron::MeshRenderer::GpuMesh dotMesh_{};
    GLuint texture_ = 0;
    std::vector<uint8_t> pixels_;
};

bool testVrMenu();

// Shared crisp 5x7 bitmap-font rasterizer for diegetic RGBA8 canvases
// (VR menu, field map). Glyphs are uppercase; lowercase input is upcased.
void canvasText(std::vector<uint8_t>& rgba, int width, int height, int x, int y, int scale,
                const std::string& text, uint8_t r, uint8_t g, uint8_t b, uint8_t a,
                bool center = false);

} // namespace reserve
