#pragma once
#include "art.hpp"
#include "atmosphere.hpp"
#include "headset.hpp"
#include "gloves.hpp"
#include "effects.hpp"
#include "firearms.hpp"
#include "weapon_art.hpp"
#include "vr_menu.hpp"
#include "lodge.hpp"
#include "field_map.hpp"
#include "binoculars.hpp"
#include "hunting_lure.hpp"
#include "paths.hpp"
#include "habitat/habitat.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>

namespace reserve {

inline Vec3 location(const avp::Matrix& m){return {m[12],m[13],m[14]};}
inline float headingOf(const avp::Matrix& m){return std::atan2(m[8],m[10]);}
inline iron::Quaternion weaponMatrixToQuat(const avp::Matrix& m){
    const std::array<float,4> diag{1+m[0]-m[5]-m[10],1-m[0]+m[5]-m[10],
                                   1-m[0]-m[5]+m[10],1+m[0]+m[5]+m[10]};
    int i=int(std::max_element(diag.begin(),diag.end())-diag.begin());
    float a=std::sqrt(std::max(0.f,diag[i]))*.5f;
    if(a<1e-6f) return {0,0,0,1};
    float b=.25f/a;
    switch(i){
        case 0: return {a,(m[4]+m[1])*b,(m[8]+m[2])*b,(m[6]-m[9])*b};
        case 1: return {(m[4]+m[1])*b,a,(m[9]+m[6])*b,(m[8]-m[2])*b};
        case 2: return {(m[8]+m[2])*b,(m[9]+m[6])*b,a,(m[1]-m[4])*b};
        default:return {(m[6]-m[9])*b,(m[8]-m[2])*b,(m[1]-m[4])*b,a};
    }
}
inline bool visibleAnimal(const avp::Matrix& vp,Vec3 p,Vec3 eye,float density,float rangeLimit=175.f){
    // Use a conservative bounding sphere across all animation clips.
    float maxRange=density>1e-5f?std::min(rangeLimit,1.f/density):rangeLimit;
    if(planar(eye,p)>maxRange)return false;
    p.y+=1;
    for(int row=0;row<3;row++)for(float sign:{-1.f,1.f}){
        Vec3 n{vp[3]+sign*vp[row],vp[7]+sign*vp[row+4],vp[11]+sign*vp[row+8]};
        float d=n.x*p.x+n.y*p.y+n.z*p.z+vp[15]+sign*vp[12+row];
        if(d < -2.3f*iron::length(n))return false;
    }
    return true;
}
class Scenery {
    iron::MeshRenderer renderer;
    vhunt::Habitat habitat{renderer};
    GroundShadows shadows;
    Hands hands{renderer};
    Rain rain{renderer};
    Effects effects{renderer};
    WeaponArt weaponArt{renderer};
    VrMenu vrMenu{renderer};
    Lodge huntingLodge{renderer};
    FieldMap fieldMap{renderer};
    Binoculars binoculars{renderer};
    HuntingLure huntingLure{renderer};
    std::vector<std::unique_ptr<ActorArt>> gear;
    float animTime=0.f;
    bool leftHanded_=false;
public:
    std::vector<std::unique_ptr<ActorArt>> animals;
    Scenery(){
        auto assets=std::filesystem::path(assetPath());
        for(std::string name:{"stag","doe","boar","rabbit","fox","bear"})
            animals.emplace_back(std::make_unique<ActorArt>(renderer,assets/"animals"/(name+".md3")));
        for(std::string name:{"hunting","enfield","lightning"})
            gear.emplace_back(std::make_unique<ActorArt>(renderer,assets/"gear"/(name+".md3")));
        effects.setTerrainHeight([](float x,float z){return vhunt::groundHeight(x,z);});
        huntingLure.load();
    }
    VrMenu& menu(){return vrMenu;}
    const VrMenu& menu()const{return vrMenu;}
    Lodge& lodge(){return huntingLodge;}
    const Lodge& lodge()const{return huntingLodge;}
    void setSleeveColor(iron::Vec3 rgb){hands.setSleeveColor(rgb);}
    void setLeftHanded(bool left){leftHanded_=left;}
    FieldMap& map(){return fieldMap;}
    const FieldMap& map()const{return fieldMap;}
    Binoculars& optics(){return binoculars;}
    const Binoculars& optics()const{return binoculars;}
    HuntingLure& lure(){return huntingLure;}
    const HuntingLure& lure()const{return huntingLure;}
    void setCasingBounceCallback(Effects::BounceCallback cb){
        effects.setBounceCallback(std::move(cb));
    }
    void handleFirearmEvent(const FirearmEvent& ev){
        effects.handleFirearmEvent(ev);
    }
    void spawnImpact(Vec3 worldPos,Vec3 normal,ImpactKind kind,float scale=1.f){
        effects.spawnImpact(worldPos,normal,kind,scale);
    }
    Vec3 muzzleLocal(int equipped)const{
        auto end=gear.at(equipped)->endPoint();
        return {end[0],end[1],end[2]};
    }
    void update(const Sim& sim,const XrPlayer& player,int equipped,bool fired,float dt){
        animTime+=std::max(0.f,dt);
        hands.update(player);
        rain.update(sim.weather,player.eye,dt);
        auto end=avp::point(player.gear,gear.at(equipped)->endPoint());
        effects.update(sim.weather.wind,dt,fired,{end[0],end[1],end[2]});
    }
    void update(const Sim& sim,const XrPlayer& player,const FirearmSystem& firearms,float dt){
        animTime+=std::max(0.f,dt);
        auto weaponWorld=avp::multiply(player.gear,firearms.recoilMatrix());
        std::array<HandPoseOverride,2> overrides{};
        const int domIdx=leftHanded_?0:1;
        const int offIdx=1-domIdx;
        const bool domValid=leftHanded_?player.leftValid:player.rightValid;
        const bool offValid=leftHanded_?player.rightValid:player.leftValid;
        if(!vrMenu.isOpen()&&!firearms.isWeaponStashed()){
            auto weaponQuat=iron::normalized(weaponMatrixToQuat(weaponWorld));
            const auto& grip=weaponGripProfile(firearms.equipped());
            const auto& off=firearms.offhand();
            // While the offhand holds the map/binoculars/lure or reads the wind, it keeps its tracked pose.
            const bool offExternal=fieldMap.isOccupyingOffhand()||binoculars.isHeld()||huntingLure.isHeld();
            if(off.hasIkTarget&&offValid&&!offExternal){
                if(off.activeGrab==GrabZone::Forend){
                    // Cup the offhand palm (+78 deg LH-off / -78 deg RH-off) palm-up under
                    // this weapon's forend belly so knuckles stay below the sightline.
                    auto p=avp::point(weaponWorld,{off.ikLocalPos.x,grip.leftBellyY,off.ikLocalPos.z});
                    const float rollRad=leftHanded_?-grip.leftRollRad:grip.leftRollRad;
                    overrides[offIdx].active=true;
                    overrides[offIdx].worldPos={p[0],p[1],p[2]};
                    overrides[offIdx].overrideRot=true;
                    overrides[offIdx].worldRot=iron::normalized(
                        iron::compose(weaponQuat,vesper::hands::axisAngle({0,0,1},rollRad)));
                    overrides[offIdx].squeezeCurl=.78f;
                    overrides[offIdx].triggerCurl=.48f;
                    overrides[offIdx].thumbCurled=true;
                }else{
                    auto p=avp::point(weaponWorld,{off.ikLocalPos.x,off.ikLocalPos.y,off.ikLocalPos.z});
                    overrides[offIdx].active=true;
                    overrides[offIdx].worldPos={p[0],p[1],p[2]};
                    overrides[offIdx].squeezeCurl=.88f;
                    overrides[offIdx].triggerCurl=.40f;
                    overrides[offIdx].thumbCurled=true;
                }
            }
            if(domValid){
                if(firearms.hasRightIkTarget()){
                    auto rk=firearms.rightIkLocalPos();
                    auto p=avp::point(weaponWorld,{rk.x,rk.y,rk.z});
                    overrides[domIdx].active=true;
                    overrides[domIdx].worldPos={p[0],p[1],p[2]};
                    overrides[domIdx].squeezeCurl=.75f;
                    overrides[domIdx].triggerCurl=.42f;
                    overrides[domIdx].thumbCurled=true;
                }else{
                    // Seat the firing hand on this weapon's measured pistol-grip wrist,
                    // pitched with the grip rake, thumb tucked under the rear sight.
                    auto p=avp::point(weaponWorld,{grip.rightGrip.x,grip.rightGrip.y,grip.rightGrip.z});
                    overrides[domIdx].active=true;
                    overrides[domIdx].worldPos={p[0],p[1],p[2]};
                    overrides[domIdx].overrideRot=true;
                    overrides[domIdx].worldRot=iron::normalized(
                        iron::compose(weaponQuat,vesper::hands::axisAngle({1,0,0},grip.rightPitchRad)));
                    overrides[domIdx].squeezeCurl=.90f;
                    overrides[domIdx].triggerCurl=grip.rightTrigger;
                    overrides[domIdx].thumbCurled=true;
                }
            }
        }
        hands.update(player,overrides);
        rain.update(sim.weather,player.eye,dt);
        auto end=avp::point(weaponWorld,gear.at(firearms.equipped())->endPoint());
        effects.update(sim.weather.wind,dt,false,{end[0],end[1],end[2]});
    }
    void updateLodge(const XrPlayer& player,float dt){
        animTime+=std::max(0.f,dt);
        hands.update(player);
    }
    void renderLodgeMirror(const XrPlayer& player,const WardrobeProfile& profile,float hour=10.f){
        const int watchHand=leftHanded_?1:0;
        huntingLodge.renderMirror(player,profile,gear,[&](const iron::MeshFrame& mf){
            hands.draw(mf,player,true);
            binoculars.drawWristwatch(mf,player,hour,player.arms?&hands.resolved()[watchHand]:nullptr,watchHand);
        });
    }
    void renderLodge(const XrPlayer& player,const avp::Matrix& proj,const avp::Matrix& camera,
                     int w,int h,float hour=10.f,float fadeAlpha=0.f){
        iron::MeshFrame frame;
        frame.viewProjection=avp::multiply(proj,avp::inverseRigid(camera));
        frame.tint={.96f,.90f,.80f};
        frame.fog={.09f,.07f,.06f};
        frame.fogDensity=0.f;
        frame.gain=1.f;
        glViewport(0,0,w,h);
        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_TRUE);
        glClearColor(frame.fog.x,frame.fog.y,frame.fog.z,1.f);
        glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        const int watchHand=leftHanded_?1:0;
        huntingLodge.draw(frame,player,gear,!vrMenu.isOpen());
        hands.draw(frame,player,false);
        binoculars.drawWristwatch(frame,player,hour,player.arms?&hands.resolved()[watchHand]:nullptr,watchHand);
        vrMenu.draw(frame);
        if(fadeAlpha>.001f){
            huntingLodge.drawFadeOverlay(frame,camera,proj,fadeAlpha);
        }
    }
    // binocularsActive: proj/camera are the 6x stereo optical view. Only the far world,
    // tracks and popups are drawn (no hands/props that would fill the narrow field),
    // animals render out to 700 m, and the circular eyepiece mask frames each eye.
    void render(const Sim& sim,const XrPlayer& player,int equipped,bool supply,
                const avp::Matrix& proj,const avp::Matrix& camera,int w,int h,
                const FirearmSystem* firearms=nullptr,bool binocularsActive=false,
                float fadeAlpha=0.f){
        auto eye=location(camera);
        iron::MeshFrame frame;
        frame.viewProjection=avp::multiply(proj,avp::inverseRigid(camera));
        lighting(frame,sim.weather);
        if(sim.weather.fog<=.001f&&sim.weather.rain<=.001f)frame.fogDensity=0.f;
        glViewport(0,0,w,h);
        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_TRUE);
        glClearColor(frame.fog.x,frame.fog.y,frame.fog.z,1);
        glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        const float windSpeed=std::hypot(sim.weather.wind.x,sim.weather.wind.z);
        habitat.draw(frame,sim.hour,eye,sim.weather.cloud,binocularsActive?2.8f:1.f,
                     animTime,sim.weather.rain,windSpeed);
        shadows.draw(renderer,frame,sim,eye);
        drawSign(renderer,frame,sim,eye);
        for(const auto& a:sim.animals){
            if(a.recovered||a.species<0||a.species>=int(animals.size())||
               !visibleAnimal(frame.viewProjection,a.p,eye,frame.fogDensity,
                              binocularsActive?700.f:175.f))continue;
            auto actor=frame;
            actor.pose=animalWorldPose(a);
            // Always pass &a so healthy animals also animate LayDown/Rest/GetUp blends, breathing & terrain slope alignment.
            animals[a.species]->draw(actor,animation(a),a.yaw,&a);
        }
        rain.draw(frame);
        if(binocularsActive&&!vrMenu.isOpen()){
            effects.draw(frame,player,false);
            binoculars.drawTrackPopup(frame,player);
            binoculars.drawEyepieceMask(frame,camera,proj,binoculars.opticalBasis());
            if(fadeAlpha>.001f){
                huntingLodge.drawFadeOverlay(frame,camera,proj,fadeAlpha);
            }
            return;
        }
        const bool domValid=leftHanded_?player.leftValid:player.rightValid;
        const bool weaponStashed=firearms&&firearms->isWeaponStashed();
        if(domValid&&!weaponStashed){
            if(firearms){
                int eq=firearms->equipped();
                auto weaponWorld=avp::multiply(player.gear,firearms->recoilMatrix());
                auto held=frame;
                held.pose=weaponWorld;
                gear.at(eq)->draw(held,0,headingOf(weaponWorld));
                weaponArt.drawWeaponParts(frame,weaponWorld,firearms->active(),firearms->offhand());
                XrPlayer artPlayer=player;
                std::array<vesper::hands::ArmPose,2> swappedArms{};
                if(leftHanded_){
                    std::swap(artPlayer.hands[0],artPlayer.hands[1]);
                    std::swap(artPlayer.leftValid,artPlayer.rightValid);
                    if(player.arms){
                        swappedArms={(*player.arms)[1],(*player.arms)[0]};
                        artPlayer.arms=&swappedArms;
                    }
                }
                weaponArt.drawHeldAmmo(frame,artPlayer,firearms->offhand(),&firearms->active());
                weaponArt.drawAmmoGuide(frame,artPlayer,firearms->offhand(),firearms->active());
            }else{
                auto held=frame;
                held.pose=player.gear;
                gear.at(equipped)->draw(held,0,headingOf(player.gear));
            }
        }
        hands.draw(frame,player,false);
        effects.draw(frame,player,firearms==nullptr&&supply);
        fieldMap.draw(frame);
        binoculars.drawModel(frame);
        huntingLure.drawModel(frame);
        // Mount the watch on the offhand wrist as actually rendered (including any
        // forend/bolt/lever grip override), mirroring cleanly to the right wrist in LH mode.
        const int watchHand=leftHanded_?1:0;
        binoculars.drawWristwatch(frame,player,sim.hour,player.arms?&hands.resolved()[watchHand]:nullptr,watchHand);
        binoculars.drawTrackPopup(frame,player);
        vrMenu.draw(frame);
        if(fadeAlpha>.001f){
            huntingLodge.drawFadeOverlay(frame,camera,proj,fadeAlpha);
        }
    }
    size_t armVertices()const{return hands.vertices();}
    size_t jacketVertices()const{return hands.jacketVertices();}
};
}
