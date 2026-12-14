#pragma once
#include "headset.hpp"
#include "matrix.hpp"
#include "mesh_renderer.hpp"
#include "simulation.hpp"
#include "vector.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace reserve {

struct OpticsHaptic {
    int hand = 0;
    float amp = 0.14f;
    int ms = 10;
};

struct BinocularsInput {
    bool focused = true;
    HandState left{};
    bool leftSqueezePressed = false;
    bool leftSqueezeHeld = false;
    bool offhandBusy = false;        // true when left hand holds weapon/ammo/map/wind
    iron::Vec3 eye{};
    iron::Vec3 headForward{0, 0, -1};
    iron::Vec3 headUp{0, 1, 0};
    iron::Vec3 chestBinoPos{};       // world chest-harness slot (from XrPlayer::chestBinoPos)
    bool leftHanded = false;         // true when offhand holding binoculars is the Right hand
};

// Pure CPU logic for chest-mounted 6x binoculars, stabilized optical basis, wristwatch
// kinematics, and floating track-freshness popup formatting/timeout (headless --test safe).
class BinocularsLogic {
public:
    static constexpr float ChestGrabRadiusM = 0.095f;
    static constexpr float EyeEnterDistM = 0.17f;
    static constexpr float EyeExitDistM = 0.21f;
    static constexpr float AlignEnterDot = 0.62f;
    static constexpr float AlignExitDot = 0.48f;
    static constexpr float Magnification = 6.0f;
    static constexpr float PopupDurationSec = 4.5f;

    void update(const BinocularsInput& in, float dt);

    bool isHeld() const { return held_; }
    bool isHoveringChest() const { return hoverChest_; }
    bool opticalActive() const { return opticalActive_; }
    bool hideModelForEyes() const { return hideModel_; }
    float magnification() const { return opticalActive_ ? Magnification : 1.0f; }

    // Stowed (chest) or held (left hand) world pose for rendering the 3D binoculars model.
    const avp::Matrix& modelPose() const { return modelPose_; }

    // Exponentially smoothed orthonormal optical orientation basis (zero translation;
    // columns = right, up, -forward) for tremor-free 6x stereo rendering.
    const avp::Matrix& opticalBasis() const { return opticalBasis_; }

    // Track freshness popup state
    void triggerTrackPopup(const SignInspection& info, iron::Vec3 worldPos);
    void updateTrackPopup(float dt);
    bool trackPopupActive() const { return popupTimer_ > 0.f && popupInfo_.valid; }
    const SignInspection& trackPopupInfo() const { return popupInfo_; }
    iron::Vec3 trackPopupWorldPos() const { return popupWorldPos_; }
    float trackPopupRemaining() const { return popupTimer_; }
    std::uint32_t trackPopupVersion() const { return popupVersion_; }

    const std::vector<OpticsHaptic>& haptics() const { return haptics_; }
    void clearHaptics() { haptics_.clear(); }

    // Pure helpers (also verified in testBinoculars)
    static avp::Matrix eyepieceMaskPose(const avp::Matrix& eyeWorld,
                                        const avp::Matrix& proj,
                                        const avp::Matrix& opticalBasis);
    static void watchHandAngles(float reserveHour, float& hourRad, float& minuteRad);
    static avp::Matrix watchWristBasis(iron::Vec3 forearmFwd, iron::Vec3 wristDorsal,
                                       iron::Vec3 watchCenter, int watchHand = 0);
    static std::string formatSignTitle(const SignInspection& info);
    static std::string formatFreshness(float ageSec);
    static std::string formatHeading(float yawRad);
    static bool isDirectionalSign(SignKind kind);

private:
    bool held_ = false;
    bool hoverChest_ = false;
    bool opticalActive_ = false;
    bool hideModel_ = false;
    bool basisInit_ = false;

    avp::Matrix modelPose_ = avp::identity;
    avp::Matrix opticalBasis_ = avp::identity;
    iron::Vec3 smoothFwd_{0, 0, -1};
    iron::Vec3 smoothUp_{0, 1, 0};

    SignInspection popupInfo_{};
    iron::Vec3 popupWorldPos_{};
    float popupTimer_ = 0.f;
    std::uint32_t popupVersion_ = 0;

    std::vector<OpticsHaptic> haptics_;

    void updateStowedPose(const BinocularsInput& in);
    void updateHeldPose(const BinocularsInput& in, float dt);
};

class Binoculars {
public:
    explicit Binoculars(iron::MeshRenderer& renderer);
    ~Binoculars();
    Binoculars(const Binoculars&) = delete;
    Binoculars& operator=(const Binoculars&) = delete;

    void update(const BinocularsInput& in, float dt);

    bool isHeld() const { return logic_.isHeld(); }
    bool opticalActive() const { return logic_.opticalActive(); }
    float magnification() const { return logic_.magnification(); }
    const avp::Matrix& opticalBasis() const { return logic_.opticalBasis(); }
    const BinocularsLogic& logic() const { return logic_; }

    const std::vector<OpticsHaptic>& haptics() const { return logic_.haptics(); }
    void clearHaptics() { logic_.clearHaptics(); }

    // Floating 3D track freshness popup
    void triggerTrackPopup(const SignInspection& info, iron::Vec3 worldPos);
    void triggerTrackPopup(const SignInspection& info);
    void updateTrackPopup(float dt) { logic_.updateTrackPopup(dt); }
    bool trackPopupActive() const { return logic_.trackPopupActive(); }

    // 1. Render 3D binoculars hanging on chest harness or held in offhand (auto-hidden at eyes)
    void drawModel(iron::MeshFrame frame) const;

    // 2. Render stereo-correct circular black optical eyepiece mask + rangefinder horizon ticks
    //    centered strictly on the optical infinity axis (0,0,-1) of opticalBasis for both eyes.
    void drawEyepieceMask(iron::MeshFrame frame, const avp::Matrix& eyeWorld, const avp::Matrix& proj) const;
    void drawEyepieceMask(iron::MeshFrame frame, const avp::Matrix& eyeWorld,
                          const avp::Matrix& proj, const avp::Matrix& opticalBasis) const;

    // 3. Render 3D analog field wristwatch on back of player's offhand wrist (0=Left, 1=Right)
    //    with live upright clockwise hour/minute hands (pass &hands.resolved()[watchHand]).
    void drawWristwatch(iron::MeshFrame frame, const XrPlayer& player, float reserveHour,
                        const vesper::hands::ArmPose* armOverride = nullptr,
                        int watchHand = 0) const;

    // 4. Render floating billboarded 3D track freshness popup ~0.45 m above inspected track
    void drawTrackPopup(iron::MeshFrame frame, const XrPlayer& player) const;

private:
    iron::MeshRenderer& renderer_;
    BinocularsLogic logic_;

    // 3D binoculars geometry
    iron::MeshRenderer::GpuMesh binoMesh_{};
    iron::MeshRenderer::GpuMesh maskRing_{};
    iron::MeshRenderer::GpuMesh maskReticle_{};

    // 3D analog wristwatch geometry + self-lit dial texture
    iron::MeshRenderer::GpuMesh watchCase_{};
    iron::MeshRenderer::GpuMesh watchDial_{};
    iron::MeshRenderer::GpuMesh watchHourHand_{};
    iron::MeshRenderer::GpuMesh watchMinHand_{};
    GLuint watchDialTex_ = 0;

    // Floating track freshness popup card + lazy RGBA8 texture
    iron::MeshRenderer::GpuMesh popupQuad_{};
    mutable GLuint popupTex_ = 0;
    mutable std::uint32_t cachedPopupVersion_ = 0;

    void uploadWatchDialTexture();
    void updatePopupTexture() const;
};

bool testBinoculars();

} // namespace reserve
