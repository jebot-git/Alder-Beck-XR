#pragma once
#include "matrix.hpp"
#include "rig.hpp"
#include <array>
#include <functional>
#include <memory>
struct SDL_Window;

namespace reserve {
struct XrHandControls {
    float trigger=0, squeeze=0;
    bool triggerHeld=false, triggerPressed=false, triggerReleased=false;
    bool squeezeHeld=false, squeezePressed=false, squeezeReleased=false;
    bool primaryHeld=false, primaryPressed=false;     // Touch: L=X, R=A
    bool secondaryHeld=false, secondaryPressed=false; // Touch: L=Y, R=B
    bool stickClicked=false;                          // Touch: L/R stick click
    bool triggerTouched=false;                        // Touch: capacitive index contact
    bool optical=false;
};
struct HandState {
    bool valid=false;
    avp::Matrix grip=avp::identity;
    avp::Matrix aim=avp::identity;
    iron::Vec3 position{};
    iron::Vec3 pinchPoint{};
    iron::Vec3 velocity{};
    iron::Vec3 angularVelocity{};
    // Index finger telemetry (world space) for pointing / wet-finger wind gestures.
    iron::Vec3 indexTip{};
    iron::Vec3 indexDir{0,0,-1};
    bool indexExtended=false;
};
struct XrControls {
    bool fire=false, interact=false, nextGear=false, reload=false, wait=false, stockToggle=false;
    bool menuToggle=false;
    bool offhandHeld=false, crouch=false, focused=false;
    int stance=0;               // 0 = Standing, 1 = Crouching, 2 = Prone
    float stanceHeightRatio=1.f;
    float side=0, forward=0, snapYaw=0, turnDeltaRad=0;
    std::array<XrHandControls,2> hand{};
};
struct XrPlayer {
    iron::Vec3 eye{}, aimOrigin{}, aimDirection{0,0,-1};
    avp::Matrix head=avp::identity, space=avp::identity, gear=avp::identity;
    bool headValid=false, rightValid=false, leftValid=false, braced=false, twoHanded=false;
    bool shoulderBraced=false;
    float forendSupport=0;
    iron::Vec3 shoulderPos{}, pouchPos{};
    // Pitch-invariant left over-shoulder map slot and mouth point (world space).
    iron::Vec3 shoulderMapPos{}, mouthPos{};
    // Pitch-invariant dominant over-shoulder weapon sling slot (Right shoulder RH / Left shoulder LH).
    iron::Vec3 weaponSlingPos{};
    // Pitch-invariant upper-chest binocular harness slot (world space): head + torsoYaw*(0,-0.28,-0.09).
    iron::Vec3 chestBinoPos{};
    // Pitch-invariant literal right-hip hunting lure holster (world space): head + torsoYaw*(+0.20,-0.44,-0.02).
    iron::Vec3 rightHipLurePos{};
    iron::Vec3 headUp{0,1,0}, headForward{0,0,-1};
    std::array<HandState,2> hands{};
    const std::array<vesper::hands::ArmPose,2>* arms=nullptr;
};
const vesper::hands::Skeleton& skeleton();
class Headset {
    struct Impl;
    std::unique_ptr<Impl> impl;
public:
    Headset();
    ~Headset();
    void open(SDL_Window*);
    bool begin();
    XrControls controls() const;
    XrPlayer pose(iron::Vec3 nominalEye,float bodyYaw) const;
    using Draw=std::function<void(const avp::Matrix& projection,const avp::Matrix& eyeWorld,
                                  int eye,int width,int height)>;
    void draw(iron::Vec3 nominalEye,float bodyYaw,const Draw&);
    void haptic();
    void haptic(int hand,float amplitude,int milliseconds=20);
    // Allows external firearm mechanics to arbitrate when the offhand is
    // holding the forend (two-hand carry) vs operating bolt/lever/ammo.
    void setExternalGripControl(bool enabled);
    void setForendCarry(bool active,iron::Vec3 forendLocal={0,0,-.25f},
                        bool offhandBusy=false,bool pumpSliding=false);
    // When right hand releases grip+trigger to physically cycle lever/bolt while
    // left hand holds the forend, keep the rifle anchored to the left hand & shoulder.
    void setRightHandOperatingAction(bool active);
    void setVirtualStock(bool enabled);
    // While reloading/cycling, release the shoulder anchor; it re-engages once
    // suppression clears and the buttstock is back in the shoulder pocket.
    void setVirtualStockSuppressed(bool suppressed);
    void setSmoothTurn(bool enabled);
    bool smoothTurn() const;
    void setLeftHanded(bool left);
    bool leftHanded() const;
    void recalibrateStandingHeight();
};
int testHeadset();
}
