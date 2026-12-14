#pragma once
#include "firearms.hpp"
#include "headset.hpp"
#include "matrix.hpp"
#include "mesh_renderer.hpp"
#include "vector.hpp"
#include <array>
#include <vector>

namespace reserve {

struct LureHaptic {
    int hand = 1;
    float amp = 0.2f;
    int ms = 14;
};

struct LureInput {
    avp::Matrix head = avp::identity;
    iron::Vec3 headPos{};
    iron::Vec3 headForward{0.f, 0.f, -1.f};
    HandInput hands[2]{};
    iron::Vec3 hipAnchor{};
    iron::Vec3 mouthPos{};
    bool bothHandsFree = false;
    bool focused = false;
    bool activeInReserve = false;
};

struct LureOutput {
    bool held = false;
    int heldHand = -1;
    bool callTriggered = false;
    int callMode = 0; // 0 = Deer, 1 = Boar
    bool cupped = false;
    iron::Vec3 callOrigin{};
    std::vector<LureHaptic> haptics;
};

// Procedural Gouraud-shaded 3D lure meshes reusable by both HuntingLure and the Hunting Lodge shelf.
// Local axes: +Z = tapered mouthpiece, -Z = flared acoustic bell, +Y = belt-clip lanyard top.
iron::WorldMesh buildDeerLureMesh();
iron::WorldMesh buildBoarLureMesh();

// Pure CPU VR interaction logic for the right-hip hunting lure (Deer or Boar, chosen in the Lodge).
// Strictly requires both hands free (weapon stashed, no map/binoculars/ammo held) with zero HUD text.
// Fully headless-testable via testHuntingLure().
class HuntingLureLogic {
public:
    static constexpr int CallModeCount = 2; // 0 = Deer, 1 = Boar
    static constexpr float HipGrabRadiusM = 0.115f;
    static constexpr float HipMaxHeadDropM = 0.28f;
    static constexpr float MouthBlowRadiusM = 0.24f;
    static constexpr float CuppingRadiusM = 0.20f;
    static constexpr float BlowCooldownSec = 3.2f;

    LureOutput update(const LureInput& in, float dt);
    void setCallMode(int mode);
    void stow();
    void reset();

    bool isHeld() const { return held_; }
    int heldHand() const { return heldHand_; }
    int callMode() const { return callMode_; }
    bool isActiveInReserve() const { return activeInReserve_; }
    bool isHoveringHip() const { return hoverHip_; }
    bool isCupped() const { return cupped_; }
    float blowCooldownRemaining() const { return blowCooldown_; }

    avp::Matrix worldPose(const avp::Matrix& head,
                          const HandInput hands[2],
                          iron::Vec3 hipAnchor) const;
    const avp::Matrix& modelPose() const { return modelPose_; }
    iron::Vec3 mouthpiecePos() const;
    iron::Vec3 bellPos() const;
    iron::Vec3 hipAnchor() const { return hipAnchor_; }

private:
    bool activeInReserve_ = false;
    bool held_ = false;
    int heldHand_ = -1;
    int callMode_ = 0; // 0 = Deer, 1 = Boar
    bool hoverHip_ = false;
    bool cupped_ = false;
    float blowCooldown_ = 0.f;

    avp::Matrix modelPose_ = avp::identity;
    iron::Vec3 hipAnchor_{};

    static avp::Matrix stowedPoseFor(const avp::Matrix& head, iron::Vec3 hipAnchor);
    static avp::Matrix heldPoseFor(const HandInput& hand);
};

// GPU renderer + logic wrapper matching Binoculars / FieldMap in Scenery (src/views.hpp).
class HuntingLure {
public:
    explicit HuntingLure(iron::MeshRenderer& renderer);
    ~HuntingLure();
    HuntingLure(const HuntingLure&) = delete;
    HuntingLure& operator=(const HuntingLure&) = delete;

    // Idempotent hook if caller invokes load() explicitly (meshes upload on construction).
    void load() {}

    LureOutput update(const LureInput& in, float dt);
    void setCallMode(int mode);
    void stow();
    void reset();

    bool isHeld() const { return logic_.isHeld(); }
    int heldHand() const { return logic_.heldHand(); }
    int callMode() const { return logic_.callMode(); }
    const HuntingLureLogic& logic() const { return logic_; }

    // Render active Deer or Boar lure at right hip (stowed) or gripped in hand (held).
    void drawModel(iron::MeshFrame frame) const;

private:
    iron::MeshRenderer& renderer_;
    HuntingLureLogic logic_;

    std::array<iron::MeshRenderer::GpuMesh, HuntingLureLogic::CallModeCount> lureMeshes_{};
};

// Headless unit test suite covering Lodge-selected Deer/Boar modes, strict both-hands-free
// enforcement, right-hip grab/release, mid-hold auto-stow, mouth blow + cooldown, cupping, and meshes.
void testHuntingLure();

} // namespace reserve
