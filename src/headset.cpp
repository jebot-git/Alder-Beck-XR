#include "headset.hpp"
#include "paths.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include "math.hpp"
#include "xr.hpp"

namespace reserve {
namespace hand=vesper::hands;
const hand::Skeleton& skeleton(){
    static const hand::Skeleton rig(assetPath("hands/rig.json"));
    return rig;
}
namespace {
using iron::Vec3;
Vec3 position(const avp::Matrix& m) { return {m[12],m[13],m[14]}; }
Vec3 forward(const avp::Matrix& m) { return {-m[8],-m[9],-m[10]}; }
Vec3 xyz(XrVector3f v) { return {v.x,v.y,v.z}; }
iron::Quaternion toQuat(XrQuaternionf q) { return {q.x,q.y,q.z,q.w}; }
Vec3 rotateVector(const avp::Matrix& m,Vec3 v) {
    return {m[0]*v.x+m[4]*v.y+m[8]*v.z,
            m[1]*v.x+m[5]*v.y+m[9]*v.z,
            m[2]*v.x+m[6]*v.y+m[10]*v.z};
}
Vec3 transformPoint(const avp::Matrix& m,Vec3 p) {
    return rotateVector(m,p)+position(m);
}

// Pitch-invariant torso yaw derived from head's right (+X) column so looking
// straight down at tracks or up at birds never hits atan2 gimbal spin.
float torsoYawOf(const avp::Matrix& torso) {
    float rx=torso[0], rz=torso[2];
    if(std::hypot(rx,rz)>.25f) return std::atan2(-rz,rx);
    return std::atan2(torso[8],torso[10]);
}

XrQuaternionf blend(XrQuaternionf a,XrQuaternionf b,float weight) {
    // Hemisphere correction keeps equivalent antipodal quaternion samples continuous.
    const float sign=a.x*b.x+a.y*b.y+a.z*b.z+a.w*b.w<0 ? -1.f : 1.f;
    float oldWeight=1-weight;
    XrQuaternionf q{a.x*oldWeight+sign*b.x*weight,a.y*oldWeight+sign*b.y*weight,
                    a.z*oldWeight+sign*b.z*weight,a.w*oldWeight+sign*b.w*weight};
    float length=std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);
    if(length<.00001f) return b;
    return {q.x/length,q.y/length,q.z/length,q.w/length};
}
XrQuaternionf quaternion(const avp::Matrix& m) {
    // Select the largest component to keep conversions stable near half turns.
    const std::array<float,4> diag{1+m[0]-m[5]-m[10],1-m[0]+m[5]-m[10],
                                   1-m[0]-m[5]+m[10],1+m[0]+m[5]+m[10]};
    int i=int(std::max_element(diag.begin(),diag.end())-diag.begin());
    float a=std::sqrt(std::max(0.f,diag[i]))*.5f;
    if(a<1e-6f) return {0,0,0,1};
    float b=.25f/a;
    switch(i) {
        case 0: return {a,(m[4]+m[1])*b,(m[8]+m[2])*b,(m[6]-m[9])*b};
        case 1: return {(m[4]+m[1])*b,a,(m[9]+m[6])*b,(m[8]-m[2])*b};
        case 2: return {(m[8]+m[2])*b,(m[9]+m[6])*b,a,(m[1]-m[4])*b};
        default:return {(m[6]-m[9])*b,(m[8]-m[2])*b,(m[1]-m[4])*b,a};
    }
}
Vec3 angularDelta(XrQuaternionf prev,XrQuaternionf cur) {
    auto dq=iron::compose(iron::normalized(toQuat(cur)),hand::inverse(iron::normalized(toQuat(prev))));
    if(dq.w<0){dq.x=-dq.x;dq.y=-dq.y;dq.z=-dq.z;dq.w=-dq.w;}
    Vec3 axis{dq.x,dq.y,dq.z};
    float s=iron::length(axis);
    if(s<1e-6f) return {};
    float angle=2.f*std::atan2(s,std::clamp(dq.w,-1.f,1.f));
    return axis*(angle/s);
}
avp::Matrix frameFromForward(Vec3 fwd,Vec3 upHint,Vec3 origin) {
    Vec3 z=unit(fwd*-1.f);
    Vec3 x=cross(upHint,z);
    if(iron::length(x)<.10f)
        x=cross(std::abs(z.y)<.8f?Vec3{0,1,0}:Vec3{0,0,1},z);
    x=unit(x);
    Vec3 y=cross(z,x);
    return {x.x,x.y,x.z,0,y.x,y.y,y.z,0,z.x,z.y,z.z,0,origin.x,origin.y,origin.z,1};
}

// Stateless, spin-free firearm aim frame from rear pivot to front support target.
// Roll is derived SOLELY from the upright-stabilized firing-hand up vector (never
// from the palm-up support hand), and the transverse forend offset (fx, fy, 0) is
// solved directly via 2 fixed-point iterations with zero feedback from previous frames.
bool firearmAimFrame(Vec3 rearPivot,Vec3 frontTarget,Vec3 upHint,Vec3 forendLocal,
                     Vec3 origin,avp::Matrix& outFrame) {
    Vec3 raw=frontTarget-rearPivot;
    if(iron::length(raw)<.07f) return false;
    Vec3 up=iron::length(upHint)>.1f ? unit(upHint) : Vec3{0,1,0};
    avp::Matrix frame=frameFromForward(raw,up,origin);
    if(std::abs(forendLocal.x)>1e-4f || std::abs(forendLocal.y)>1e-4f) {
        for(int it=0;it<2;++it) {
            Vec3 perp=rotateVector(frame,{forendLocal.x,forendLocal.y,0.f});
            Vec3 line=(frontTarget-perp)-rearPivot;
            if(iron::length(line)<.07f) break;
            frame=frameFromForward(line,up,origin);
        }
    }
    outFrame=frame;
    return true;
}

// Legacy rigid-prop frame used when externalGripControl is disabled.
bool carryFrame(const XrPosef& right,const XrPosef& left,avp::Matrix& frame) {
    Vec3 r=xyz(right.position), l=xyz(left.position);
    if(iron::length(r-l)<.07f) return false;
    auto mr=avp::poseMatrix(right), ml=avp::poseMatrix(left);
    Vec3 z=unit(r-l);
    Vec3 up=Vec3{mr[4],mr[5],mr[6]}+Vec3{ml[4],ml[5],ml[6]};
    Vec3 x=cross(up,z);
    if(iron::length(x)<.10f) {
        Vec3 oldX{frame[0],frame[1],frame[2]};
        x=oldX-z*dot(z,oldX);
        if(iron::length(x)<.10f)
            x=cross(std::abs(z.y)<.8f?Vec3{0,1,0}:Vec3{0,0,1},z);
    }
    x=unit(x);
    Vec3 y=cross(z,x);
    frame={x.x,x.y,x.z,0,y.x,y.y,y.z,0,z.x,z.y,z.z,0,r.x,r.y,r.z,1};
    return true;
}
struct Rig {
    avp::Tracking tracking{};
    XrPosef head{}, tool{};
    Vec3 origin{}, prevHeadPos{};
    bool calibrated=false, primed=false, stock=false, shoulderEngaged=false;
    bool smoothTurn=true, leftHanded=false;
    bool orientationSet=false, turned=false, transferArmed=false;
    bool externalGripControl=false, externalForendCarry=false, externalOffhandBusy=false;
    bool rightHandAction=false, actionHoldLatched=false, pumpSliding=false, pumpHoldLatched=false;
    bool stockSuppressed=false;
    Vec3 forendAnchor{0,0,-.25f};
    Vec3 heldRearOffset{}, heldUp{0,1,0};
    float heldForendZ=-.25f;
    XrQuaternionf pumpStartDomQ{0,0,0,1};
    XrQuaternionf pumpStartToolQ{0,0,0,1};
    int currentStance=0; // 0=Standing, 1=Crouching, 2=Prone
    enum class Grip { Released, Prop, Supply };
    Grip grip=Grip::Released;
    bool squeezeWasHeld=false;
    float releaseTime=0, latchTime=0;
    avp::Matrix handsFrame=avp::identity, relativeProp=avp::identity;
    enum Action { Fire, Interact, NextGear, Reload, Wait, Stock, Menu, ActionCount };
    std::array<bool,ActionCount> previous{};
    struct PrevHandButtons {
        bool trigger=false, squeeze=false, primary=false, secondary=false, stick=false;
    };
    std::array<PrevHandButtons,2> prevButtons{};
    std::array<bool,2> prevHandValid{};
    std::array<XrPosef,2> prevHandPose{};
    std::array<Vec3,2> handVel{}, handAngVel{};
    XrControls controls{};

    std::array<hand::ArmPose,2> arms{};
    std::array<std::array<bool,4>,2> pinch{};
    std::array<bool,2> wasOptical{};

    Vec3 localShoulder() const {
        auto torso=avp::poseMatrix(head);
        auto rot=avp::rotation(torsoYawOf(torso));
        float domSign=leftHanded?-1.f:1.f;
        return xyz(head.position)+rotateVector(rot,{.165f*domSign,-.185f,.055f});
    }
    Vec3 localPouch() const {
        auto torso=avp::poseMatrix(head);
        auto rot=avp::rotation(torsoYawOf(torso));
        float domSign=leftHanded?-1.f:1.f;
        return xyz(head.position)+rotateVector(rot,{-.15f*domSign,-.44f,-.10f});
    }
    // Offhand over-shoulder map slot: Left over-shoulder when RH, Right over-shoulder when LH,
    // using pitch-invariant torso yaw so looking down/up never moves the slot.
    Vec3 localShoulderMap() const {
        auto torso=avp::poseMatrix(head);
        auto rot=avp::rotation(torsoYawOf(torso));
        float domSign=leftHanded?-1.f:1.f;
        return xyz(head.position)+rotateVector(rot,{-.24f*domSign,.02f,.18f});
    }
    // Dominant over-shoulder weapon sling slot: Right over-shoulder when RH, Left over-shoulder when LH.
    Vec3 localWeaponSling() const {
        auto torso=avp::poseMatrix(head);
        auto rot=avp::rotation(torsoYawOf(torso));
        float domSign=leftHanded?-1.f:1.f;
        return xyz(head.position)+rotateVector(rot,{.24f*domSign,.02f,.18f});
    }
    // Mouth point: slightly below and in front of the head centre, following head pitch.
    Vec3 localMouth() const {
        auto hm=avp::poseMatrix(head);
        Vec3 up{hm[4],hm[5],hm[6]};
        return xyz(head.position)-up*.07f+forward(hm)*.09f;
    }
    // Upper-chest binocular harness: 0.28m below head, tucked 0.09m forward against the
    // sternum (torso yaw only) so crossing the chest while aiming never grabs them.
    Vec3 localChestBino() const {
        auto torso=avp::poseMatrix(head);
        auto rot=avp::rotation(torsoYawOf(torso));
        return xyz(head.position)+rotateVector(rot,{0.f,-.28f,-.09f});
    }
    // Literal right-hip hunting lure holster (torso yaw only, independent of handedness).
    Vec3 localRightHipLure() const {
        auto torso=avp::poseMatrix(head);
        auto rot=avp::rotation(torsoYawOf(torso));
        return xyz(head.position)+rotateVector(rot,{.20f,-.44f,-.02f});
    }

    void sampleHands(avp::Tracking& t,bool focused){
        auto pose=[](const XrPosef& p){
            auto q=p.orientation;
            return hand::Pose{xyz(p.position),{q.x,q.y,q.z,q.w}};
        };
        auto torso=avp::poseMatrix(head);
        float yaw=torsoYawOf(torso);
        for(int h=0;h<2;h++){
            auto input=t.fingers[h];
            if(t.valid[h])input.aim=pose(t.hands[h]);
            if(t.gripValid[h])input.grip=pose(t.grips[h]);
            else if(!input.grip)input.grip=input.aim;
            if(t.triggerHeld[h]&&input.trigger==0)input.trigger=1;
            if(t.squeezeHeld[h]&&input.squeeze==0)input.squeeze=1;
            arms[h]=hand::solve(skeleton(),hand::Side(h),input,xyz(head.position),yaw);
            bool optical=arms[h].source==hand::Source::Optical;
            if(!optical||!focused){
                wasOptical[h]=false;
                pinch[h]={};
                continue;
            }
            // Do not turn a held pinch into a new press when tracking recovers.
            const auto& g=t.gesture[h];
            bool system=g.status&XR_HAND_TRACKING_AIM_SYSTEM_GESTURE_BIT_FB;
            if(!wasOptical[h]||system)primed=false;
            wasOptical[h]=!system;
            constexpr int tips[]={hand::IndexTip,hand::MiddleTip,hand::RingTip,hand::LittleTip};
            constexpr XrHandTrackingAimFlagsFB flags[]={
                XR_HAND_TRACKING_AIM_INDEX_PINCHING_BIT_FB, XR_HAND_TRACKING_AIM_MIDDLE_PINCHING_BIT_FB,
                XR_HAND_TRACKING_AIM_RING_PINCHING_BIT_FB, XR_HAND_TRACKING_AIM_LITTLE_PINCHING_BIT_FB};
            const auto& thumb=input.optical[hand::ThumbTip];
            for(int i=0;i<4;i++){
                auto& pressed=pinch[h][i];
                const auto& tip=input.optical[tips[i]];
                if(system)pressed=false;
                else if(g.status&XR_HAND_TRACKING_AIM_VALID_BIT_FB)pressed=g.status&flags[i];
                else pressed=tip.positionValid&&thumb.positionValid&&
                    iron::length(tip.pose.p-thumb.pose.p)<(pressed?.034f:.021f);
            }
            auto gripPose=arms[h].weaponGrip;
            auto q=gripPose.q;
            t.valid[h]=t.gripValid[h]=true;
            t.grips[h]={{q.x,q.y,q.z,q.w},{gripPose.p.x,gripPose.p.y,gripPose.p.z}};
            t.hands[h]=t.grips[h];
            // Clean physical-only optical mapping (no weapon-button shortcuts):
            // Left: index=physical grab/squeeze, middle=walk (when idle), ring=virtual stock, little=menu.
            // Right: index=trigger/fire, middle=interact/recover, ring=grip/squeeze hold.
            if(h==0){
                t.squeezeHeld[0]=pinch[0][0];
                t.triggerHeld[0]=pinch[0][1];
                if(pinch[0][1]&&!externalForendCarry&&!externalOffhandBusy)t.move.y=.75f;
                t.inventory=pinch[0][2];
                t.menu=t.menu||pinch[0][3];
            }else{
                t.fire=pinch[1][0];
                t.triggerHeld[1]=pinch[1][0];
                t.activate=pinch[1][1];
                t.facePrimary[1]=pinch[1][1];
                t.squeezeHeld[1]=pinch[1][2];
            }
        }
    }

    void updateHandTelemetry(const avp::Tracking& t,bool focused,float step) {
        float alpha=1.f-std::exp(-step/.025f);
        for(int h=0;h<2;++h){
            auto& hi=controls.hand[h];
            auto& prev=prevButtons[h];
            bool optical=arms[h].source==hand::Source::Optical;
            hi.optical=optical;
            bool valid=t.gripValid[h]||t.valid[h];
            XrPosef cur=t.gripValid[h]?t.grips[h]:t.hands[h];
            if(valid&&prevHandValid[h]){
                Vec3 rawV=(xyz(cur.position)-xyz(prevHandPose[h].position))*(1.f/step);
                Vec3 rawW=angularDelta(prevHandPose[h].orientation,cur.orientation)*(1.f/step);
                handVel[h]=handVel[h]+(rawV-handVel[h])*alpha;
                handAngVel[h]=handAngVel[h]+(rawW-handAngVel[h])*alpha;
            }else{
                handVel[h]={};
                handAngVel[h]={};
            }
            prevHandValid[h]=valid;
            if(valid) prevHandPose[h]=cur;

            bool trigHeld=focused&&(t.triggerHeld[h]||t.fingers[h].trigger>.55f||(h==1&&t.fire));
            bool sqzHeld=focused&&(t.squeezeHeld[h]||t.fingers[h].squeeze>.65f);
            bool primHeld=focused&&(t.facePrimary[h]||(h==1&&t.activate));
            bool secHeld=focused&&(t.faceSecondary[h]||(h==0&&t.previousWeapon)||(h==1&&t.nextWeapon));
            bool stkHeld=focused&&(h==0?t.recenter:t.inventory);

            hi.trigger=std::max(t.fingers[h].trigger,trigHeld?1.f:0.f);
            hi.squeeze=std::max(t.fingers[h].squeeze,sqzHeld?1.f:0.f);
            hi.triggerHeld=trigHeld;
            hi.triggerPressed=primed&&trigHeld&&!prev.trigger;
            hi.triggerReleased=primed&&!trigHeld&&prev.trigger;
            hi.squeezeHeld=sqzHeld;
            hi.squeezePressed=primed&&sqzHeld&&!prev.squeeze;
            hi.squeezeReleased=primed&&!sqzHeld&&prev.squeeze;
            hi.primaryHeld=primHeld;
            hi.primaryPressed=primed&&primHeld&&!prev.primary;
            hi.secondaryHeld=secHeld;
            hi.secondaryPressed=primed&&secHeld&&!prev.secondary;
            hi.stickClicked=primed&&stkHeld&&!prev.stick;
            hi.triggerTouched=focused&&(t.fingers[h].triggerTouched||trigHeld);

            prev={trigHeld,sqzHeld,primHeld,secHeld,stkHeld};
        }
    }

    void update(const avp::Tracking& input,XrPosef currentHead,bool focused,float dt) {
        tracking=input;
        auto& t=tracking;
        head=currentHead;
        controls={};
        float step=std::clamp(dt,.001f,.1f);
        if(!t.headValid) {
            primed=turned=orientationSet=transferArmed=squeezeWasHeld=shoulderEngaged=false;
            actionHoldLatched=false;
            pumpHoldLatched=false;
            grip=Grip::Released;
            arms={};wasOptical={};pinch={};
            prevButtons={};prevHandValid={};handVel={};handAngVel={};
            releaseTime=0;latchTime=0;
            return;
        }
        sampleHands(t,focused);
        if(!calibrated) {
            origin=xyz(head.position);
            prevHeadPos=origin;
            calibrated=true;
        }
        const int dom=leftHanded?0:1;
        const int off=1-dom;
        const bool right=t.valid[dom], left=t.gripValid[off]||t.valid[off];
        const XrPosef offhand=t.gripValid[off]?t.grips[off]:t.hands[off];
        XrPosef sample=t.hands[dom];
        const XrPosef primaryGrip=t.gripValid[dom]?t.grips[dom]:sample;
        sample.position=primaryGrip.position;
        Grip oldGrip=grip;
        bool squeezed=focused&&left&&t.squeezeHeld[off];
        if(!externalGripControl && !squeezed) grip=Grip::Released;
        if(!focused) {
            // Held buttons on return from a system overlay require a fresh edge.
            primed=turned=transferArmed=false;
            updateHandTelemetry(t,false,step);
        } else {
            controls.focused=true;
            updateHandTelemetry(t,true,step);
            auto edge=[&](Action action,bool held){
                bool pressed=primed && held && !previous[action];
                previous[action]=held;
                return pressed;
            };
            bool domFireHeld=leftHanded?(t.triggerHeld[0]||t.fingers[0].trigger>.55f):t.fire;
            bool domInteractHeld=leftHanded?t.facePrimary[0]:(t.activate||t.facePrimary[1]);
            controls.fire=edge(Fire,domFireHeld&&right);
            controls.interact=edge(Interact,(domInteractHeld&&!domFireHeld)||(!t.triggerHeld[off]&&!t.vision&&t.use));
            controls.nextGear=edge(NextGear,t.nextWeapon);
            controls.wait=edge(Wait,t.previousWeapon);
            controls.stockToggle=edge(Stock,t.inventory);
            controls.menuToggle=edge(Menu,t.menu);
            if(controls.stockToggle) stock=!stock;

            if(externalGripControl) {
                if(externalForendCarry && right && left) {
                    if(grip!=Grip::Prop) {
                        grip=Grip::Prop;
                        latchTime=.065f;
                    }
                } else {
                    grip=Grip::Released;
                }
            } else if(squeezed&&!squeezeWasHeld&&primed) {
                grip=Grip::Supply;
                // Latch the context once. Taking a supply from empty space
                // stays a transfer even when that hand later touches the prop.
                if(right) {
                    auto prop=avp::poseMatrix(orientationSet?tool:sample);
                    prop[12]=sample.position.x;prop[13]=sample.position.y;prop[14]=sample.position.z;
                    auto handle=avp::point(prop,{forendAnchor.x,forendAnchor.y,forendAnchor.z});
                    Vec3 d=xyz(offhand.position)-Vec3{handle[0],handle[1],handle[2]};
                    if(iron::length(d)<.15f&&carryFrame(primaryGrip,offhand,handsFrame)) {
                        relativeProp=avp::multiply(avp::inverseRigid(handsFrame),prop);
                        grip=Grip::Prop;
                    }
                }
            }
            if(grip==Grip::Prop&&(!right||!left)) grip=Grip::Released;
            controls.offhandHeld=!externalGripControl && grip==Grip::Supply;

            // Standing / Crouching / Prone stance with hysteresis.
            float drop=origin.y-head.position.y;
            if(currentStance==0) {
                if(drop>.85f) currentStance=2;
                else if(drop>.30f) currentStance=1;
            } else if(currentStance==1) {
                if(drop<.24f) currentStance=0;
                else if(drop>.85f) currentStance=2;
            } else {
                if(drop<.24f) currentStance=0;
                else if(drop<.75f) currentStance=1;
            }
            controls.stance=currentStance;
            controls.crouch=currentStance!=0;
            controls.stanceHeightRatio=std::clamp(1.f-drop/1.55f,.15f,1.f);

            float radius=std::hypot(t.move.x,t.move.y);
            if(radius>.15f) {
                float magnitude=std::clamp((radius-.15f)/.85f,0.f,1.f)/radius;
                controls.side=t.move.x*magnitude;
                controls.forward=t.move.y*magnitude;
            }
            if(smoothTurn) {
                turned=false;
                float ax=std::abs(t.turn.x);
                if(ax>.18f && primed) {
                    float u=std::clamp((ax-.18f)/.82f,0.f,1.f);
                    float curve=u*(.35f+.65f*u);
                    constexpr float maxTurnRate=120.f*(iron::pi/180.f);
                    controls.turnDeltaRad=-std::copysign(curve*maxTurnRate*step,t.turn.x);
                }
            } else {
                if(std::abs(t.turn.x)<.35f) turned=false;
                if(std::abs(t.turn.x)>.72f&&!turned) {
                    controls.snapYaw=primed?-std::copysign(iron::pi/6,t.turn.x):0;
                    controls.turnDeltaRad=controls.snapYaw;
                    turned=true;
                }
            }
            // Touch the carried supply token to the other hand. A new
            // transfer starts only after the hands move apart again.
            bool transfer=false;
            if(controls.offhandHeld&&(right||t.gripValid[dom])) {
                auto p=t.gripValid[dom]?t.grips[dom].position:t.hands[dom].position;
                float distance=iron::length(xyz(offhand.position)-xyz(p));
                if(distance>.28f) transferArmed=true;
                else if(distance<.13f&&transferArmed) {
                    transfer=true;
                    transferArmed=false;
                }
            } else transferArmed=false;
            controls.reload=transfer;
            primed=true;
        }
        squeezeWasHeld=squeezed;
        if(oldGrip==Grip::Prop&&grip!=Grip::Prop) releaseTime=.15f;

        if(right || (externalGripControl && rightHandAction && left)) {
            // Compute upright-stabilized roll hint from dominant firing hand ONLY
            // (never from the palm-up left hand, preventing 180-deg roll flips).
            auto domMat=avp::poseMatrix(sample);
            Vec3 domUp{domMat[4],domMat[5],domMat[6]};
            Vec3 uprightHint=domUp*.72f+Vec3{0,1,0}*.28f;
            if(iron::length(uprightHint)<.15f) uprightHint={0,1,0};
            else uprightHint=unit(uprightHint);

            bool heldByOffhand=externalGripControl && rightHandAction && left && orientationSet;
            if(heldByOffhand) {
                if(!actionHoldLatched) {
                    auto curTool=avp::poseMatrix(tool);
                    Vec3 buttWorld=transformPoint(curTool,{0,0,.31f});
                    heldRearOffset=buttWorld-xyz(head.position);
                    heldUp=Vec3{curTool[4],curTool[5],curTool[6]}*.75f+Vec3{0,1,0}*.25f;
                    if(iron::length(heldUp)<.15f) heldUp={0,1,0};
                    else heldUp=unit(heldUp);
                    heldForendZ=forendAnchor.z;
                    actionHoldLatched=true;
                }
                Vec3 rearPivot=xyz(head.position)+heldRearOffset;
                Vec3 front=xyz(offhand.position);
                avp::Matrix holdFrame=avp::identity;
                if(firearmAimFrame(rearPivot,front,heldUp,forendAnchor,front,holdFrame)) {
                    // Place gun origin so gun-local forendAnchor sits exactly on offhand.position.
                    Vec3 anchorOffset=rotateVector(holdFrame,{forendAnchor.x,forendAnchor.y,heldForendZ});
                    Vec3 gunOrigin=front-anchorOffset;
                    sample.position={gunOrigin.x,gunOrigin.y,gunOrigin.z};
                    sample.orientation=quaternion(holdFrame);
                } else {
                    sample=tool;
                }
                releaseTime=0;
            } else {
                if(actionHoldLatched) {
                    actionHoldLatched=false;
                    releaseTime=.12f;
                }
                if(grip==Grip::Prop) {
                    if(externalGripControl) {
                        if(pumpSliding) {
                            // While racking the shotgun pump along its rail, preserve smooth orientation
                            // continuity from the pre-pump stabilized aim frame (applying only the dominant
                            // hand's relative rotation delta) so the barrel never jumps upward to raw controller tilt.
                            if(orientationSet) {
                                if(!pumpHoldLatched) {
                                    pumpStartDomQ=sample.orientation;
                                    pumpStartToolQ=tool.orientation;
                                    pumpHoldLatched=true;
                                }
                                auto dq=iron::normalized(iron::compose(
                                    iron::normalized(toQuat(sample.orientation)),
                                    hand::inverse(iron::normalized(toQuat(pumpStartDomQ)))));
                                auto qOut=iron::normalized(iron::compose(dq,iron::normalized(toQuat(pumpStartToolQ))));
                                sample.orientation={qOut.x,qOut.y,qOut.z,qOut.w};
                            }
                            latchTime=std::max(latchTime,.08f);
                        } else {
                            if(pumpHoldLatched) {
                                pumpHoldLatched=false;
                                latchTime=std::max(latchTime,.08f);
                            }
                            avp::Matrix aimFrame=avp::identity;
                            if(firearmAimFrame(xyz(primaryGrip.position),xyz(offhand.position),
                                               uprightHint,forendAnchor,xyz(sample.position),aimFrame)) {
                                sample.orientation=quaternion(aimFrame);
                            }
                        }
                    } else {
                        pumpHoldLatched=false;
                        carryFrame(primaryGrip,offhand,handsFrame);
                        sample.orientation=quaternion(avp::multiply(handsFrame,relativeProp));
                    }
                    releaseTime=0;
                } else {
                    pumpHoldLatched=false;
                }
                // Spin-free shoulder-anchored virtual stock:
                // - Uses pitch-invariant torsoYaw for shoulder pocket.
                // - Uses stateless firearmAimFrame with dominant-hand upright roll.
                // - Guards against folding behind shoulder (dot > 0.35).
                if(stock && focused && stockSuppressed) {
                    // Reloading / cycling: let go of the shoulder anchor and ease out.
                    if(shoulderEngaged) {
                        shoulderEngaged=false;
                        releaseTime=std::max(releaseTime,.15f);
                    }
                } else if(stock && focused) {
                    Vec3 shoulder=localShoulder();
                    auto curMat=avp::poseMatrix(sample);
                    Vec3 butt=transformPoint(curMat,{0,0,.31f});
                    float dShoulder=iron::length(butt-shoulder);
                    if(!shoulderEngaged && dShoulder<.26f) shoulderEngaged=true;
                    else if(shoulderEngaged && dShoulder>.36f) shoulderEngaged=false;
                    if(shoulderEngaged) {
                        Vec3 front=(grip==Grip::Prop && !pumpSliding)
                            ? xyz(offhand.position)
                            : transformPoint(curMat,{0,0,-.30f});
                        Vec3 line=front-shoulder;
                        Vec3 curFwd=forward(curMat);
                        if(iron::length(line)>.14f && dot(unit(line),curFwd)>.35f) {
                            Vec3 stockForend=(grip==Grip::Prop && !pumpSliding) ? forendAnchor : Vec3{};
                            avp::Matrix stockFrame=avp::identity;
                            if(firearmAimFrame(shoulder,front,uprightHint,stockForend,
                                               xyz(sample.position),stockFrame)) {
                                float w=std::clamp(1.f-(dShoulder-.10f)/.26f,.35f,.76f);
                                if(grip==Grip::Prop) w=std::min(.84f,w+.10f);
                                sample.orientation=blend(sample.orientation,quaternion(stockFrame),w);
                            }
                        }
                    }
                } else {
                    shoulderEngaged=false;
                }
                // Smooth transitions on stock comfort, release, or initial forend latch.
                if(orientationSet&&(stock||releaseTime>0||latchTime>0)) {
                    float tau=stock?.055f:(latchTime>0?.025f:.035f);
                    sample.orientation=blend(tool.orientation,sample.orientation,1-std::exp(-step/tau));
                }
            }
            releaseTime=std::max(0.f,releaseTime-step);
            latchTime=std::max(0.f,latchTime-step);
            tool=sample;
        } else {
            shoulderEngaged=false;
            actionHoldLatched=false;
            pumpHoldLatched=false;
        }
        prevHeadPos=xyz(head.position);
        orientationSet=(right || actionHoldLatched)&&focused;
    }

    avp::Matrix world(Vec3 eye,float yaw) const {
        auto body=avp::multiply(avp::translation(eye.x,eye.y,eye.z),avp::rotation(yaw));
        return avp::multiply(body,avp::translation(-origin.x,-origin.y,-origin.z));
    }
    XrPlayer pose(Vec3 eye,float yaw) const {
        XrPlayer result;
        result.eye=eye;
        auto base=world(eye,yaw);
        auto local=[&](const XrPosef& p){return avp::multiply(base,avp::poseMatrix(p));};
        if(!tracking.headValid) return result;
        result.headValid=true;
        result.head=local(head);
        result.eye=position(result.head);
        result.rightValid=tracking.valid[1]||(!leftHanded&&actionHoldLatched);
        result.leftValid=tracking.gripValid[0]||tracking.valid[0]||(leftHanded&&actionHoldLatched);
        result.braced=stock;
        result.shoulderBraced=shoulderEngaged;
        result.twoHanded=grip==Grip::Prop;
        result.forendSupport=result.twoHanded?1.f:0.f;
        result.shoulderPos=transformPoint(base,localShoulder());
        result.pouchPos=transformPoint(base,localPouch());
        result.shoulderMapPos=transformPoint(base,localShoulderMap());
        result.weaponSlingPos=transformPoint(base,localWeaponSling());
        result.mouthPos=transformPoint(base,localMouth());
        result.chestBinoPos=transformPoint(base,localChestBino());
        result.rightHipLurePos=transformPoint(base,localRightHipLure());
        result.headUp=rotateVector(result.head,{0,1,0});
        result.headForward=forward(result.head);
        result.arms=&arms;
        result.space=base;
        for(int h=0;h<2;++h){
            auto& hs=result.hands[h];
            bool valid=tracking.gripValid[h]||tracking.valid[h];
            hs.valid=valid;
            if(!valid) continue;
            XrPosef g=tracking.gripValid[h]?tracking.grips[h]:tracking.hands[h];
            XrPosef a=tracking.valid[h]?tracking.hands[h]:g;
            hs.grip=local(g);
            hs.aim=local(a);
            hs.position=position(hs.grip);
            if(arms[h].source!=hand::Source::Lost){
                Vec3 tipMid=(arms[h].bones[hand::IndexTip].pose.p+arms[h].bones[hand::ThumbTip].pose.p)*.5f;
                hs.pinchPoint=transformPoint(base,tipMid);
            }else{
                hs.pinchPoint=hs.position;
            }
            hs.velocity=rotateVector(base,handVel[h]);
            hs.angularVelocity=rotateVector(base,handAngVel[h]);
            // Index finger tip & pointing direction from the solved skeleton (works
            // for both Touch curl animation and optical joints).
            hs.indexTip=hs.position;
            hs.indexDir=forward(hs.aim);
            hs.indexExtended=false;
            if(arms[h].source!=hand::Source::Lost){
                const auto& b=arms[h].bones;
                Vec3 prox=b[hand::IndexProx].pose.p, mid=b[hand::IndexMid].pose.p;
                Vec3 dist=b[hand::IndexDist].pose.p, tip=b[hand::IndexTip].pose.p;
                Vec3 seg0=mid-prox, seg1=tip-dist;
                hs.indexTip=transformPoint(base,tip);
                Vec3 pointing=tip-prox;
                if(iron::length(pointing)>1e-4f) hs.indexDir=unit(rotateVector(base,pointing));
                if(arms[h].source==hand::Source::Optical){
                    // Straight optical index: proximal and distal segments nearly collinear.
                    hs.indexExtended=iron::length(seg0)>1e-4f&&iron::length(seg1)>1e-4f&&
                        dot(unit(seg0),unit(seg1))>.86f&&!pinch[h][0];
                }else{
                    // Touch: index lifted off the trigger (no capacitive contact, no pull).
                    const auto& f=tracking.fingers[h];
                    bool held=tracking.triggerHeld[h]||f.trigger>.15f;
                    hs.indexExtended=!held&&!f.triggerTouched;
                }
            }
        }
        const bool domValid=leftHanded?result.leftValid:result.rightValid;
        if(domValid) {
            result.gear=local(tool);
        }
        result.aimOrigin=position(domValid?result.gear:result.head);
        result.aimDirection=forward(domValid?result.gear:result.head);
        return result;
    }
};
}
struct Headset::Impl {
    std::unique_ptr<avp::XR> xr;
    Rig rig;
};
Headset::Headset():impl(std::make_unique<Impl>()) {}
Headset::~Headset()=default;
void Headset::open(SDL_Window* window) {
    impl->xr=std::make_unique<avp::XR>();
    impl->xr->initialize(window);
    impl->rig={};
}
bool Headset::begin() {
    auto& xr=*impl->xr;
    if(!xr.beginFrame())return false;
    auto head=xr.tracking().headValid?xr.headPose():XrPosef{};
    impl->rig.update(xr.tracking(),head,xr.focused(),float(xr.frameTiming().predictedDisplayPeriod)*1e-9f);
    return true;
}
XrControls Headset::controls() const { return impl->rig.controls; }
XrPlayer Headset::pose(Vec3 eye,float yaw) const { return impl->rig.pose(eye,yaw); }
void Headset::draw(Vec3 eye,float yaw,const Draw& drawEye) {
    auto base=impl->rig.world(eye,yaw);
    impl->xr->endFrame([&](const XrView& view,int i,int w,int h){
        drawEye(avp::projection(view.fov,.025f,720.f),
                avp::multiply(base,avp::poseMatrix(view.pose)),i,w,h);
    },false);
}
void Headset::haptic() { if(impl->xr&&impl->rig.controls.focused) impl->xr->haptic(); }
void Headset::haptic(int hand,float amplitude,int milliseconds) {
    if(impl->xr&&impl->rig.controls.focused) impl->xr->hapticHand(hand,amplitude,milliseconds);
}
void Headset::setExternalGripControl(bool enabled) {
    impl->rig.externalGripControl=enabled;
    if(!enabled) {
        impl->rig.externalForendCarry=impl->rig.externalOffhandBusy=false;
        impl->rig.rightHandAction=impl->rig.actionHoldLatched=impl->rig.pumpSliding=impl->rig.pumpHoldLatched=false;
    }
}
void Headset::setForendCarry(bool active,Vec3 forendLocal,bool offhandBusy,bool pumpSliding) {
    impl->rig.externalForendCarry=active;
    impl->rig.forendAnchor=forendLocal;
    impl->rig.externalOffhandBusy=offhandBusy;
    impl->rig.pumpSliding=active && pumpSliding;
}
void Headset::setRightHandOperatingAction(bool active) {
    impl->rig.rightHandAction=active;
}
void Headset::setVirtualStock(bool enabled) {
    impl->rig.stock=enabled;
    if(!enabled) impl->rig.shoulderEngaged=false;
}
void Headset::setVirtualStockSuppressed(bool suppressed) {
    impl->rig.stockSuppressed=suppressed;
}
void Headset::setSmoothTurn(bool enabled) {
    impl->rig.smoothTurn=enabled;
    impl->rig.turned=false;
}
bool Headset::smoothTurn() const {
    return impl->rig.smoothTurn;
}
void Headset::setLeftHanded(bool left) {
    if(impl->rig.leftHanded!=left) {
        impl->rig.leftHanded=left;
        impl->rig.shoulderEngaged=false;
        impl->rig.actionHoldLatched=false;
        impl->rig.pumpHoldLatched=false;
        impl->rig.orientationSet=false;
        impl->rig.grip=Rig::Grip::Released;
    }
}
bool Headset::leftHanded() const {
    return impl->rig.leftHanded;
}
void Headset::recalibrateStandingHeight() {
    if(impl->rig.tracking.headValid) {
        impl->rig.origin=xyz(impl->rig.head.position);
        impl->rig.currentStance=0;
    }
}

int testHeadset() {
    auto check=[](bool ok){if(!ok) throw std::runtime_error("Headset input regression");};
    Rig rig;
    avp::Tracking t{};
    XrPosef head{{0,0,0,1},{2,1.5f,-3}};
    t.headValid=true;
    t.valid[1]=t.gripValid[0]=true;
    t.hands[1]={{0,0,0,1},{2.25f,1.3f,-3.3f}};
    t.grips[0]={{0,0,0,1},{1.75f,1.3f,-3.3f}};
    auto sample=[&](bool focused=true){rig.update(t,head,focused,.011f);};
    sample();
    Vec3 eye{10,3,-4};
    auto p=rig.pose(eye,iron::pi/2);
    check(p.rightValid&&p.leftValid&&iron::length(p.eye-eye)<.0001f);
    check(iron::length(p.aimDirection-Vec3{-1,0,0})<.0001f);
    check(p.arms->at(0).source==hand::Source::Touch);
    check(p.hands[0].valid&&p.hands[1].valid);
    check(iron::length(p.shoulderPos-p.eye)>.15f&&iron::length(p.pouchPos-p.eye)>.35f);
    // Over-shoulder map slot sits ~0.30m from the head; mouth ~0.11m; Touch index
    // with no trigger contact reads as extended (wet-finger gesture precondition).
    check(std::abs(iron::length(p.shoulderMapPos-p.eye)-.3007f)<.01f);
    check(std::abs(iron::length(p.mouthPos-p.eye)-.114f)<.01f);
    check(p.hands[0].indexExtended&&p.hands[1].indexExtended);
    {
        // Slot must stay put when the player looks steeply down (pitch-invariant yaw).
        Rig pitchRig;
        avp::Tracking pt=t;
        XrPosef level=head, down=head;
        float a=-80.f*(iron::pi/180.f);
        down.orientation={std::sin(a*.5f),0,0,std::cos(a*.5f)};
        pitchRig.update(pt,level,true,.011f);
        auto slotLevel=pitchRig.pose(eye,0).shoulderMapPos;
        pitchRig.update(pt,down,true,.011f);
        auto slotDown=pitchRig.pose(eye,0).shoulderMapPos;
        check(iron::length(slotLevel-slotDown)<.002f);
        pt.fingers[0].triggerTouched=true;
        pitchRig.update(pt,level,true,.011f);
        check(!pitchRig.pose(eye,0).hands[0].indexExtended);
    }
    t.grips[0].orientation={0,0,std::sqrt(.5f),std::sqrt(.5f)};
    t.grips[0].position.y+=.4f;
    t.fire=t.squeezeHeld[0]=t.inventory=t.menu=true;
    t.facePrimary[0]=true;
    t.move={0,1};t.turn={1,0};
    sample();
    auto moved=rig.pose(eye,0);
    check(rig.controls.fire&&rig.controls.offhandHeld&&rig.controls.stockToggle&&rig.controls.menuToggle&&moved.braced);
    check(rig.controls.hand[0].squeezePressed&&rig.controls.hand[0].primaryPressed);
    check(rig.controls.hand[1].triggerPressed&&moved.hands[0].velocity.y>1.f);
    check(std::abs(moved.arms->at(0).weaponGrip.p.y-1.7f)<.0001f);
    // Default turning mode is Smooth Turn (continuous proportional yaw outside 0.18 deadzone).
    check(rig.smoothTurn&&rig.controls.snapYaw==0.f&&rig.controls.turnDeltaRad<-.015f&&rig.controls.turnDeltaRad>-.04f&&rig.controls.forward>.99f);
    t.turn={.10f,0}; // inside deadzone -> zero turn
    t.grips[0].position=t.hands[1].position;
    t.facePrimary[0]=false;
    t.menu=false;
    sample();
    check(rig.controls.reload&&!rig.controls.fire&&!rig.controls.stockToggle&&!rig.controls.menuToggle&&rig.controls.turnDeltaRad==0.f);
    // Toggle to Snap Turn -> 30-degree discrete step with hysteresis.
    rig.smoothTurn=false;
    t.turn={1,0};
    sample();
    check(rig.controls.snapYaw<-.5f&&rig.controls.turnDeltaRad==rig.controls.snapYaw);
    sample();
    check(rig.controls.snapYaw==0.f&&rig.controls.turnDeltaRad==0.f);
    rig.smoothTurn=true;
    t.turn={0,0};
    check(!rig.controls.hand[0].squeezePressed&&rig.controls.hand[0].squeezeHeld);
    sample();
    check(!rig.controls.reload);
    t.hands[1].orientation={0,.7071068f,0,.7071068f};
    sample();
    check(rig.pose(eye,0).aimDirection.x<0&&rig.pose(eye,0).aimDirection.x>-.95f);

    // Crouch & Prone stance detection with hysteresis.
    head.position.y=1.0f; // drop = 0.50m -> Crouching (1)
    sample();
    check(rig.controls.crouch&&rig.controls.stance==1&&rig.controls.stanceHeightRatio<.75f&&std::abs(rig.pose(eye,0).eye.y-2.5f)<.0001f);
    head.position.y=0.55f; // drop = 0.95m -> Prone (2)
    sample();
    check(rig.controls.crouch&&rig.controls.stance==2&&rig.controls.stanceHeightRatio<.45f);
    head.position.y=0.72f; // drop = 0.78m (>0.75 exit hysteresis) -> stays Prone
    sample();
    check(rig.controls.stance==2);
    head.position.y=0.80f; // drop = 0.70m -> Crouching
    sample();
    check(rig.controls.stance==1);
    head.position.y=1.40f; // drop = 0.10m -> Standing
    sample();
    check(!rig.controls.crouch&&rig.controls.stance==0);

    t.gripValid[0]=false;t.valid[1]=false;
    sample();check(!rig.controls.offhandHeld&&!rig.pose(eye,0).rightValid);
    sample(false);check(!rig.controls.focused&&!rig.controls.fire);
    t.valid[1]=true;sample();check(!rig.controls.fire);
    t.headValid=false;sample();check(!rig.pose(eye,0).headValid);

    // Legacy carry mode regression.
    Rig carry;
    head={{0,0,0,1},{0,1.6f,0}};
    t={};
    t.headValid=t.valid[1]=t.gripValid[0]=true;
    t.hands[1]={{0,0,0,1},{0,1.3f,-.2f}};
    t.grips[0]={{0,0,0,1},{0,1.3f,-.45f}};
    auto grabSample=[&](){carry.update(t,head,true,.011f);return carry.pose({},0);};
    grabSample();t.squeezeHeld[0]=true;
    auto grabbing=grabSample();
    check(grabbing.twoHanded&&!grabbing.braced&&!carry.controls.offhandHeld);
    check(iron::length(grabbing.aimDirection-Vec3{0,0,-1})<.0001f);
    t.grips[0].orientation={0,0,.7071068f,.7071068f};
    check(grabSample().gear[1]>.6f);
    t.grips[0].position.x+=.25f;
    auto carrying=grabSample();
    check(carrying.aimDirection.x>.6f&&!carry.controls.reload);
    t.squeezeHeld[0]=false;
    auto released=grabSample();
    check(!released.twoHanded&&released.aimDirection.x>.2f);
    for(int i=0;i<30;i++) released=grabSample();
    check(iron::length(released.aimDirection-Vec3{0,0,-1})<.0001f);

    // Shoulder-anchored virtual stock spin-regression test:
    // Sweep extreme head pitch (-85..+85 deg) AND palm-up left-hand roll (150..195 deg)
    // while shouldered and two-handed — must have ZERO spin/flip (quat dot > 0.9, up.y > 0.85).
    Rig vs;
    vs.externalGripControl=true;
    head={{0,0,0,1},{0,1.6f,0}};
    t={};
    t.headValid=t.valid[1]=t.gripValid[0]=true;
    t.hands[1]={{0,0,0,1},{.165f,1.415f,-.26f}};
    t.grips[0]={{0,0,0,1},{.165f,1.459f,-.525f}};
    vs.forendAnchor={0,.044f,-.265f};
    vs.update(t,head,true,.011f);
    t.inventory=true;
    vs.externalForendCarry=true;
    vs.update(t,head,true,.011f);
    auto bracedPose=vs.pose({},0);
    check(bracedPose.braced&&bracedPose.shoulderBraced&&bracedPose.twoHanded&&bracedPose.forendSupport>.9f);
    // Reload/cycling suppression releases the shoulder anchor; clearing it re-engages.
    vs.stockSuppressed=true;
    t.inventory=false;
    vs.update(t,head,true,.011f);
    check(vs.pose({},0).braced&&!vs.pose({},0).shoulderBraced);
    vs.update(t,head,true,.011f);
    check(!vs.pose({},0).shoulderBraced);
    vs.stockSuppressed=false;
    vs.update(t,head,true,.011f);
    check(vs.pose({},0).shoulderBraced);
    // Chest binocular slot: below the head, in front of the torso, apart from pouch/map slots.
    {
        auto cp=vs.pose({},0);
        check(cp.chestBinoPos.y<cp.eye.y-.25f&&cp.chestBinoPos.z<cp.eye.z-.05f&&cp.chestBinoPos.z>cp.eye.z-.12f);
        check(iron::length(cp.chestBinoPos-cp.pouchPos)>.15f&&iron::length(cp.chestBinoPos-cp.shoulderMapPos)>.30f);
    }
    t.inventory=false;
    XrQuaternionf prevToolQ=vs.tool.orientation;
    for(int stepIdx=0;stepIdx<=40;++stepIdx){
        float frac=float(stepIdx)/40.f;
        float headPitch=(-85.f+170.f*frac)*(iron::pi/180.f);
        float leftRoll=(150.f+45.f*frac)*(iron::pi/180.f);
        head.orientation={std::sin(headPitch*.5f),0,0,std::cos(headPitch*.5f)};
        t.grips[0].orientation={0,0,std::sin(leftRoll*.5f),std::cos(leftRoll*.5f)};
        vs.update(t,head,true,.011f);
        auto curQ=vs.tool.orientation;
        float qdot=std::abs(prevToolQ.x*curQ.x+prevToolQ.y*curQ.y+prevToolQ.z*curQ.z+prevToolQ.w*curQ.w);
        check(qdot>.95f);
        auto gpose=vs.pose({},0);
        check(gpose.gear[5]>.85f); // gun stays upright, never rolls upside down!
        check(gpose.aimDirection.z<-.90f);
        prevToolQ=curQ;
    }
    // Verify offhand-supported hold mode while right hand swings lever freely:
    // zero aim snap on entry AND zero whip while right hand moves.
    head.orientation={0,0,0,1};
    t.hands[1].position={.165f,1.415f,-.20f}; // slightly offset from shoulder so butt != localShoulder
    vs.update(t,head,true,.011f);
    auto holdBefore=vs.pose({},0).aimDirection;
    vs.rightHandAction=true;
    vs.update(t,head,true,.011f);
    auto holdStart=vs.pose({},0).aimDirection;
    check(iron::dot(holdBefore,holdStart)>.995f); // zero snap on entry while shouldered!
    t.hands[1].position={.165f,1.25f,-.18f};
    t.hands[1].orientation={-.5f,0,0,.8660254f};
    vs.update(t,head,true,.011f);
    auto holdDuring=vs.pose({},0).aimDirection;
    check(iron::dot(holdStart,holdDuring)>.99f); // gun stays rock-steady while right hand swings lever!
    vs.rightHandAction=false;

    // Move rifle far from shoulder -> virtual stock disengages gracefully.
    t.hands[1]={{0,0,0,1},{.165f,1.10f,-.90f}};
    t.grips[0]={{0,0,0,1},{.165f,1.144f,-1.15f}};
    vs.externalForendCarry=false;
    vs.update(t,head,true,.011f);
    auto unbraced=vs.pose({},0);
    check(unbraced.braced&&!unbraced.shoulderBraced&&!unbraced.twoHanded);

    // Pump-shotgun axial slide with elevated forend (Y=+0.044m) must not pitch-drift.
    Rig pump;
    pump.externalGripControl=true;
    head={{0,0,0,1},{0,1.6f,0}};
    t={};
    t.headValid=t.valid[1]=t.gripValid[0]=true;
    t.hands[1]={{0,0,0,1},{0,1.3f,-.20f}};
    t.grips[0]={{0,0,0,1},{0,1.344f,-.465f}};
    pump.update(t,head,true,.011f);
    pump.externalForendCarry=true;
    pump.forendAnchor={0,.044f,-.265f};
    pump.update(t,head,true,.011f);
    for(int stepIdx=1;stepIdx<=10;++stepIdx){
        float z=-.465f+.115f*(float(stepIdx)/10.f);
        t.grips[0].position={0,1.344f,z};
        pump.update(t,head,true,.011f);
    }
    auto pumped=pump.pose({},0);
    check(pumped.twoHanded&&std::abs(pumped.aimDirection.y)<.005f);
    // Active pumpSliding must ignore lateral/vertical left-hand wobble while racking.
    pump.pumpSliding=true;
    for(int stepIdx=1;stepIdx<=8;++stepIdx){
        float z=-.465f+.088f*(float(stepIdx)/8.f);
        t.grips[0].position={.035f,1.310f,z};
        pump.update(t,head,true,.011f);
    }
    auto pumpWobble=pump.pose({},0);
    check(pumpWobble.twoHanded&&std::abs(pumpWobble.aimDirection.x)<.01f&&std::abs(pumpWobble.aimDirection.y)<.01f);

    // Realistic +20 deg upward-pitched dominant controller grip with virtual stock engaged:
    // firing (pumpSliding == false) must keep stock engaged with ZERO pitch jump, AND transitioning
    // pumpSliding false -> true (deliberate rearward pump) must have < 1 deg pitch discontinuity!
    {
        Rig sg;
        sg.externalGripControl=true;
        XrPosef shHead{{0,0,0,1},{0,1.6f,0}};
        avp::Tracking st{};
        st.headValid=st.valid[1]=st.gripValid[0]=true;
        const float pitch20=20.f*(iron::pi/180.f);
        st.hands[1]={{std::sin(pitch20*.5f),0,0,std::cos(pitch20*.5f)},{.165f,1.415f,-.26f}};
        st.grips[0]={{0,0,0,1},{.165f,1.459f,-.525f}};
        sg.forendAnchor={0,.044f,-.265f};
        sg.update(st,shHead,true,.011f);
        st.inventory=true;
        sg.externalForendCarry=true;
        sg.update(st,shHead,true,.011f);
        st.inventory=false;
        for(int i=0;i<20;++i) sg.update(st,shHead,true,.011f);
        auto preFire=sg.pose({},0);
        check(preFire.braced&&preFire.shoulderBraced&&preFire.twoHanded);
        check(std::abs(preFire.aimDirection.y)<.03f); // leveled by two-hand + virtual stock despite +20 deg controller pitch

        // Fire shot (pumpSliding remains false, stockSuppressed remains false) -> ZERO upward jump!
        st.fire=true;
        sg.update(st,shHead,true,.011f);
        st.fire=false;
        sg.update(st,shHead,true,.011f);
        auto postFire=sg.pose({},0);
        check(postFire.shoulderBraced&&iron::dot(preFire.aimDirection,postFire.aimDirection)>.9998f);

        // Now player deliberately pulls pump rearward: pumpSliding & stockSuppressed engage simultaneously.
        sg.pumpSliding=true;
        sg.stockSuppressed=true;
        st.grips[0].position.z+=.040f;
        sg.update(st,shHead,true,.011f);
        auto pumpStart=sg.pose({},0);
        // Angle delta across false -> true pump transition must be < 1 deg (cos(1 deg) = 0.999848)
        check(!pumpStart.shoulderBraced&&iron::dot(postFire.aimDirection,pumpStart.aimDirection)>.9998f);
        // Continue pulling back with offhand wobble -> still no upward jump to +20 deg controller tilt!
        for(int i=0;i<6;++i){
            st.grips[0].position={.190f,1.430f,-.460f+.008f*float(i)};
            sg.update(st,shHead,true,.011f);
        }
        auto pumpMid=sg.pose({},0);
        check(iron::dot(postFire.aimDirection,pumpMid.aimDirection)>.999f&&std::abs(pumpMid.aimDirection.y)<.04f);
    }

    // Optical hand tracking: physical pinch, no weapon-button shortcuts, menu & stock.
    Rig optical;
    t={};
    t.headValid=true;
    auto& joints=t.fingers[1].optical;
    for(int i=0;i<hand::XrJoints;i++){
        joints[i].positionValid=true;
        joints[i].pose.p=skeleton().rest[1][i];
    }
    optical.update(t,head,true,.01f);
    check(optical.arms[1].source==hand::Source::Optical);
    joints[hand::ThumbTip].pose.p=joints[hand::IndexTip].pose.p;
    optical.update(t,head,true,.01f);
    check(optical.controls.fire&&optical.controls.hand[1].optical);
    optical.update(t,head,true,.01f);
    check(!optical.controls.fire);
    t.gesture[1].status=XR_HAND_TRACKING_AIM_VALID_BIT_FB|XR_HAND_TRACKING_AIM_RING_PINCHING_BIT_FB;
    optical.update(t,head,true,.01f);
    check(!optical.controls.nextGear&&optical.controls.hand[1].squeezeHeld&&!optical.controls.fire);
    t.gesture[1].status|=XR_HAND_TRACKING_AIM_SYSTEM_GESTURE_BIT_FB;
    optical.update(t,head,true,.01f);
    check(!optical.controls.hand[1].squeezeHeld&&!optical.controls.fire);

    // Optical left middle/ring/little pinches when offhand is busy.
    Rig optLeft;
    optLeft.externalGripControl=true;
    optLeft.externalOffhandBusy=true;
    t={};
    t.headValid=true;
    auto& lj=t.fingers[0].optical;
    for(int i=0;i<hand::XrJoints;i++){
        lj[i].positionValid=true;
        lj[i].pose.p=skeleton().rest[0][i];
    }
    optLeft.update(t,head,true,.01f);
    t.gesture[0].status=XR_HAND_TRACKING_AIM_VALID_BIT_FB
        |XR_HAND_TRACKING_AIM_MIDDLE_PINCHING_BIT_FB
        |XR_HAND_TRACKING_AIM_LITTLE_PINCHING_BIT_FB;
    optLeft.update(t,head,true,.01f);
    check(optLeft.controls.forward==0.f&&optLeft.controls.menuToggle&&optLeft.controls.hand[0].triggerHeld);

    // Left-handed mode: mirrored shoulder/map/sling/pouch slots and left-hand primary weapon gear.
    {
        Rig lh;
        lh.leftHanded=true;
        avp::Tracking lt{};
        XrPosef lhead{{0,0,0,1},{0,1.6f,0}};
        lt.headValid=lt.valid[0]=lt.gripValid[0]=lt.valid[1]=lt.gripValid[1]=true;
        lt.hands[0]={{0,0,0,1},{-.22f,1.3f,-.35f}};
        lt.grips[0]=lt.hands[0];
        lt.hands[1]={{0,0,0,1},{+.22f,1.3f,-.35f}};
        lt.grips[1]=lt.hands[1];
        lh.update(lt,lhead,true,.011f);
        auto lp=lh.pose({0,1.6f,0},0.f);
        check(lp.shoulderPos.x<0.f&&lp.pouchPos.x>0.f);
        check(lp.shoulderMapPos.x>0.f&&lp.weaponSlingPos.x<0.f);
        check(lp.rightHipLurePos.x>0.15f&&lp.rightHipLurePos.y<1.3f);
        check(std::abs(lp.gear[12]-(-.22f))<.01f);
        Rig rh;
        rh.update(lt,lhead,true,.011f);
        auto rp=rh.pose({0,1.6f,0},0.f);
        check(rp.rightHipLurePos.x>0.15f&&std::abs(rp.rightHipLurePos.x-lp.rightHipLurePos.x)<1e-4f);
    }
    return 0;
}
}
