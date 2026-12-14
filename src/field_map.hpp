#pragma once
#include "headset.hpp"
#include "matrix.hpp"
#include "mesh_renderer.hpp"
#include "simulation.hpp"
#include "vector.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace reserve {

struct FieldHaptic {
    int hand = 0;
    float amp = 0.12f;
    int ms = 10;
};

// Per-frame inputs (world space). The offhand is always the left hand (0).
struct FieldMapInput {
    bool focused = true;
    HandState left{};
    bool leftSqueezePressed = false;
    bool leftSqueezeHeld = false;
    bool leftTriggerHeld = false;
    bool offhandBusy = false;          // left hand gripping weapon forend / ammo / mag / pouch
    iron::Vec3 eye{};
    iron::Vec3 shoulderMapPos{};
    iron::Vec3 mouthPos{};
    iron::Vec3 wind{};
    bool leftHanded = false;
};

// Pure CPU logic: over-shoulder grab/return, board pose, damped compass needle,
// and the 2-step wet-finger wind gesture. Usable headlessly in --test.
class FieldMapLogic {
public:
    static constexpr int TexSize = 512;
    static constexpr float BoardSizeM = 0.26f;
    static constexpr float ReserveHalfM = 750.f;
    static constexpr float SlotRadiusM = 0.20f;
    static constexpr float CompassRadiusM = 0.0275f;
    // Compass centre in board-local coordinates: clipped onto a side tab off the
    // right edge of the map board so 100% of the cartographic NE corner stays unobstructed.
    static constexpr float CompassX = 0.156f, CompassY = 0.086f;

    void update(const FieldMapInput& in, float dt);

    bool mapHeld() const { return held_; }
    bool hoveringSlot() const { return hover_; }
    bool fingerWetted() const { return wetted_; }
    bool windActive() const { return windActive_; }

    // Board world pose: local +X = map east, +Y = map north, +Z faces the viewer.
    const avp::Matrix& boardPose() const { return board_; }
    avp::Matrix compassPose() const;
    // Needle rotation about compass +Z; 0 means the red tip points along board +Y.
    float needleAngle() const { return needle_; }
    float needleTarget() const { return needleTarget_; }
    iron::Vec3 needleWorldDir() const;

    iron::Vec3 windTip() const { return windTip_; }
    iron::Vec3 windEye() const { return eye_; }
    iron::Vec3 windVector() const { return wind_; }
    float windClock() const { return windClock_; }

    const std::vector<FieldHaptic>& haptics() const { return haptics_; }
    void clearHaptics() { haptics_.clear(); }

    // Topographic rasters (RGBA8, TexSize x TexSize, row 0 = north edge).
    static const std::vector<uint8_t>& terrainRaster();
    static void overlayZones(std::vector<uint8_t>& rgba, const std::vector<GameZone>& zones);
    static void overlayStart(std::vector<uint8_t>& rgba, iron::Vec3 worldPos);
    // Inner drawable region (pixels) inside the neat frame; overlays never cross it.
    static constexpr int InnerMin = 9, InnerMax = TexSize - 10;

private:
    bool held_ = false, hover_ = false;
    bool wetted_ = false, windActive_ = false;
    float wetTimer_ = 0.f, windClock_ = 0.f;
    bool needleInit_ = false;
    float needle_ = 0.f, needleVel_ = 0.f, needleTarget_ = 0.f;
    avp::Matrix board_ = avp::identity;
    iron::Vec3 windTip_{}, eye_{}, wind_{};
    std::vector<FieldHaptic> haptics_;

    void placeBoard(const FieldMapInput& in);
    void stepNeedle(float dt);
    void updateWind(const FieldMapInput& in, float dt);
};

class FieldMap {
public:
    explicit FieldMap(iron::MeshRenderer& renderer);
    ~FieldMap();
    FieldMap(const FieldMap&) = delete;
    FieldMap& operator=(const FieldMap&) = delete;

    // Re-draws the red sharpie habitat circles and re-uploads the map texture.
    void setGameZones(const std::vector<GameZone>& zones);
    // Marks the session starting point with a green START diamond + crosshair.
    void setStartPosition(iron::Vec3 worldPos);
    void update(const FieldMapInput& in, float dt);

    bool isMapHeld() const { return logic_.mapHeld(); }
    bool isWindActive() const { return logic_.windActive(); }
    bool isOccupyingOffhand() const { return logic_.mapHeld() || logic_.windActive(); }
    const FieldMapLogic& logic() const { return logic_; }
    const std::vector<FieldHaptic>& haptics() const { return logic_.haptics(); }
    void clearHaptics() { logic_.clearHaptics(); }

    void draw(iron::MeshFrame frame) const;

private:
    static constexpr int WispCount = 5;
    static constexpr int WispSegments = 14;
    static constexpr int WispVertexCount = WispCount * WispSegments * 6;

    iron::MeshRenderer& renderer_;
    FieldMapLogic logic_;
    GLuint mapTexture_ = 0, faceTexture_ = 0;
    iron::MeshRenderer::GpuMesh board_{}, backing_{}, bezel_{}, face_{}, needle_{}, wisps_{};
    std::vector<uint8_t> pixels_;
    std::vector<GameZone> zones_;
    bool hasStart_ = false;
    iron::Vec3 start_{};
    mutable std::vector<iron::WorldVertex> wispVerts_;

    void rebuildTexture();

    void rebuildWisps() const;
};

bool testFieldMap();

} // namespace reserve
