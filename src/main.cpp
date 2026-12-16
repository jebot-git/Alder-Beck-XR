#include "views.hpp"
#include "paths.hpp"
#include "save_game.hpp"
#include "sound.hpp"
#include "math.hpp"
#include "graphics.hpp"
#include <SDL.h>
#ifdef __ANDROID__
#include <android/log.h>
#endif
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>

namespace reserve {
namespace {
// XR64 needs a current GL context for swapchains. The host surface is never shown.
class Context {
    SDL_GLContext context=nullptr;
public:
    SDL_Window* window=nullptr;
    Context(){
        if(SDL_Init(SDL_INIT_VIDEO|SDL_INIT_TIMER))throw std::runtime_error(SDL_GetError());
        SDL_InitSubSystem(SDL_INIT_AUDIO);
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION,3);
#ifdef __ANDROID__
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION,0);
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK,SDL_GL_CONTEXT_PROFILE_ES);
        SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE,24);
        window=SDL_CreateWindow("Alder Beck",0,0,800,600,SDL_WINDOW_OPENGL);
#else
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION,3);
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK,SDL_GL_CONTEXT_PROFILE_CORE);
        SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE,24);
        window=SDL_CreateWindow("Alder Beck",0,0,800,600,SDL_WINDOW_OPENGL|SDL_WINDOW_HIDDEN);
#endif
        if(!window)throw std::runtime_error(SDL_GetError());
        context=SDL_GL_CreateContext(window);
        if(!context)throw std::runtime_error(SDL_GetError());
#if defined(_WIN32)
        glewExperimental=GL_TRUE;
        if(glewInit()!=GLEW_OK)throw std::runtime_error("Could not initialise OpenGL entry points");
        glGetError();
#endif
        SDL_GL_SetSwapInterval(0);
    }
    ~Context(){
        SDL_GL_DeleteContext(context);
        SDL_DestroyWindow(window);
        SDL_Quit();
    }
};

HandInput makeHandInput(const HandState& state,const XrHandControls& ctrl){
    HandInput out{};
    out.valid=state.valid;
    out.pose=state.grip;
    out.pos=state.position;
    out.vel=state.velocity;
    out.angVel=state.angularVelocity;
    out.trigger=ctrl.trigger;
    out.squeeze=ctrl.squeeze;
    out.triggerHeld=ctrl.triggerHeld;
    out.triggerPressed=ctrl.triggerPressed;
    out.squeezeHeld=ctrl.squeezeHeld;
    out.squeezePressed=ctrl.squeezePressed;
    out.squeezeReleased=ctrl.squeezeReleased;
    // Physical-only weapon interaction: never route controller face buttons into firearms.
    out.facePrimary=false;
    out.faceSecondary=false;
    out.faceSecondaryHeld=false;
    return out;
}

const char* compassHeading(float yawRad){
    static constexpr const char* dirs[8]={"N","NW","W","SW","S","SE","E","NE"};
    float deg=std::fmod(yawRad*(180.f/iron::pi)+360.f,360.f);
    int idx=int(std::lround(deg/45.f))%8;
    return dirs[idx];
}

const char* weaponDisplayName(int idx){
    static constexpr const char* names[3]={"LEVER .30-30","BOLT .303","PUMP 12GA"};
    return names[std::clamp(idx,0,2)];
}

std::string formatQuestStatus(const ActiveQuest& q){
    if(!q.active||q.freeRoam) return "FREE ROAM";
    if(q.completed) return "QUEST COMPLETE!";
    std::string out="QUEST: ";
    for(int i=0;i<q.objectiveCount&&i<2;++i){
        if(i>0) out+="  ";
        char buf[32];
        std::snprintf(buf,sizeof(buf),"%s %d/%d",
                      speciesName(q.targetSpecies[i]),
                      std::min(q.harvestedCount[i],q.targetCount[i]),
                      q.targetCount[i]);
        out+=buf;
    }
    return out;
}

vhunt::Landmark blindLandmarkFor(int blindIndex){
    std::vector<vhunt::Landmark> blinds;
    for(const auto& lm:vhunt::landmarks()){
        if(lm.kind==vhunt::LandmarkKind::HuntingBlind) blinds.push_back(lm);
    }
    if(!blinds.empty()){
        return blinds[static_cast<std::size_t>(std::clamp(blindIndex,0,int(blinds.size())-1))];
    }
    return {vhunt::LandmarkKind::HuntingBlind,{0.f,vhunt::groundHeight(0.f,12.f),12.f},6.f,0.f,"Reserve Start"};
}

VrMenuStats buildMenuStats(const Sim& sim,const FirearmSystem& firearms,bool smoothTurn,
                           const std::string& savePath,bool inLodge=false,bool leftHanded=false,
                           int careerScore=0){
    VrMenuStats out{};
    out.shotsFired=sim.stats.shotsFired;
    out.shotsHit=sim.stats.shotsHit;
    out.vitalHits=sim.stats.vitalHits;
    out.instantKills=sim.stats.instantKills;
    out.shotsByWeapon=sim.stats.shotsByWeapon;
    out.harvestsBySpecies=sim.stats.harvestsBySpecies;
    out.organBrain=sim.stats.organHits.brain;
    out.organSpine=sim.stats.organHits.spine;
    out.organHeart=sim.stats.organHits.heart;
    out.organLungs=sim.stats.organHits.lungs;
    out.organLiver=sim.stats.organHits.liver;
    out.organGut=sim.stats.organHits.gut;
    out.organBone=sim.stats.organHits.bone;
    out.organFlesh=sim.stats.organHits.flesh;
    out.longestKillM=sim.stats.longestKillM;
    out.distanceWalkedM=sim.stats.distanceWalkedM;
    out.timePlayedSec=sim.stats.timePlayedSec;
    out.tracksInspected=sim.stats.tracksInspected;
    out.huntScore=sim.stats.huntScore;
    out.careerScore=careerScore;
    out.cleanKills=sim.stats.cleanKills;
    out.ethicalKills=sim.stats.ethicalKills;
    out.multiShotKills=sim.stats.multiShotKills;
    out.unrecoveredWounded=sim.stats.unrecoveredWounded;
    out.ethicalGrade=sim.stats.ethicalGrade();
    if(sim.lastSignInfo.valid){
        char buf[96];
        const char* freshness=sim.lastSignInfo.ageSec<30.f?"FRESH"
            :(sim.lastSignInfo.ageSec<120.f?"RECENT":"OLD");
        std::snprintf(buf,sizeof(buf),"%s %s %s %s",
                      speciesName(sim.lastSignInfo.species),
                      signKindName(sim.lastSignInfo.kind),
                      freshness,
                      compassHeading(sim.lastSignInfo.yaw));
        out.lastTrackClue=buf;
    }
    out.equippedWeapon=firearms.equipped();
    out.totalAmmoRemaining=firearms.totalRemainingAmmo(firearms.equipped());
    out.weaponLabel=weaponDisplayName(firearms.equipped());
    out.questStatus=inLodge?"HUNTING LODGE":formatQuestStatus(sim.activeQuest);
    out.saveAvailable=saveExists(savePath);
    out.smoothTurn=smoothTurn;
    out.leftHanded=leftHanded;
    out.inLodge=inLodge;
    const auto& act=firearms.active();
    AmmoType shownAmmo=(act.chamber==ChamberState::Live)?act.chamberAmmo:act.selectedAmmo;
    out.activeAmmoLabel=ammoShortLabel(shownAmmo);
    return out;
}

// Stereo-correct binocular eye pose: keep each eye's real OpenXR position (IPD),
// replace the head orientation by the stabilized optical basis while preserving any
// per-eye canting relative to the head.
avp::Matrix binocularEye(const avp::Matrix& eyeWorld,const avp::Matrix& head,const avp::Matrix& basis){
    avp::Matrix headRot=head, eyeRot=eyeWorld, optic=basis;
    for(int i=12;i<15;++i){headRot[i]=0.f;eyeRot[i]=0.f;optic[i]=0.f;}
    auto view=avp::multiply(optic,avp::multiply(avp::inverseRigid(headRot),eyeRot));
    view[12]=eyeWorld[12];view[13]=eyeWorld[13];view[14]=eyeWorld[14];
    return view;
}
// Magnified asymmetric projection: dividing every frustum tangent by M scales the
// focal terms by M while the off-axis centre terms (r+l)/(r-l), (t+b)/(t-b) stay put,
// so stereo convergence is unchanged.
avp::Matrix magnifiedProjection(avp::Matrix proj,float magnification){
    proj[0]*=magnification;
    proj[5]*=magnification;
    return proj;
}

enum class GameMode : int { Lodge = 0, Reserve = 1 };
enum class FadeTarget : int { None = 0, ToReserve = 1, ToLodge = 2 };

struct Outing {
    Sim sim;
    FirearmSystem firearms;
    GameMode mode=GameMode::Lodge;
    int equipped=0;
    int activeBlindIndex=0;
    int activeLureType=0; // 0 = Deer Lure, 1 = Boar Lure
    std::uint32_t sessionSeed=0;
    Vec3 player{LodgeLogic::StartPos.x,1.6f,LodgeLogic::StartPos.z};
    Vec3 lastRoomPosition=player;
    Vec3 startPos{0,vhunt::groundHeight(0,12),12};
    float yaw=0, accumulator=0, wadeStride=0, slopeSlideCarry=0;
    float fadeAlpha=0.f, fadeDir=0.f, returnDelay=0.f;
    FadeTarget fadeTarget=FadeTarget::None;
    LodgeDeployRequest pendingDeploy{};
    bool returnPending=false;
    std::string pendingReturnReason;
    bool quitRequested=false, suppressTriggerUntilRelease=false;
    std::uint32_t lastInspectSeq=0, seenMigrationEpoch=0;
    std::string savePath=defaultSavePath();
    std::string profilePath=defaultProfilePath();
    WardrobeProfile profile{};

    void wireSimCallbacks(Scenery& scene){
        sim.anatomyContact=[&scene](const Animal& a,Vec3 from,Vec3 to){
            return scene.animals[a.species]->traceHit(a,from,to);
        };
        sim.modelContact=[&scene](const Animal& a,Vec3 from,Vec3 to){
            return scene.animals[a.species]->contact(a,from,to);
        };
    }

    void stowOffhandTools(Scenery& scene,const XrPlayer& tracking,float dt){
        const int offIdx=profile.leftHanded?1:0;
        FieldMapInput mapIn{};
        mapIn.focused=false;
        mapIn.left=tracking.hands[offIdx];
        mapIn.eye=tracking.eye;
        mapIn.shoulderMapPos=tracking.shoulderMapPos;
        mapIn.mouthPos=tracking.mouthPos;
        mapIn.leftHanded=profile.leftHanded;
        scene.map().update(mapIn,dt);
        scene.map().clearHaptics();
        BinocularsInput optIn{};
        optIn.focused=false;
        optIn.left=tracking.hands[offIdx];
        optIn.eye=tracking.eye;
        optIn.headForward=tracking.headForward;
        optIn.headUp=tracking.headUp;
        optIn.chestBinoPos=tracking.chestBinoPos;
        optIn.leftHanded=profile.leftHanded;
        scene.optics().update(optIn,dt);
        scene.optics().clearHaptics();
        scene.lure().stow();
    }

    explicit Outing(Scenery& scene,std::uint32_t seed=std::random_device{}())
        : sessionSeed(seed){
        wireSimCallbacks(scene);
        // Start inside the cozy Hunting Lodge facing the gun rack, blind map, and quest board.
        mode=GameMode::Lodge;
        player={LodgeLogic::StartPos.x,1.6f,LodgeLogic::StartPos.z};
        lastRoomPosition=player;
        yaw=0.f;
        sim.autoTime=false;
        sim.autoWeather=false;
        sim.hour=10.f;
        sim.weather.rain=0.f;
        sim.weather.wind={.2f,0.f,0.f};
        sim.animals.clear();
        loadWardrobeProfile(profilePath,profile);
        scene.lodge().setQuestOffers(generateQuestOffers(sessionSeed,isMasterHunter(profile),profile.bearQuestCompleted));
        scene.lodge().setFreeRoamOffer(generateFreeRoamOffer(sessionSeed));
        scene.setSleeveColor(sleeveColorDef(profile.sleeveColor).rgb);
        scene.setLeftHanded(profile.leftHanded);
        scene.lodge().setProfile(profile);
        firearms.applyHuntLoadout(defaultLoadoutConfig(WeaponKind::LeverRifle));
        equipped=firearms.equipped();
        firearms.syncToKits(sim.kits);
        std::cerr<<"Alder Beck: Hunting Lodge ready (seed "<<sessionSeed<<")\n";
    }

    void deployToReserve(Headset& headset,Scenery& scene,const LodgeDeployRequest& req){
        ++sessionSeed;
        const bool targetsBear=!req.quest.freeRoam
            &&((req.quest.objectiveCount>=1&&req.quest.targetCount[0]>0&&req.quest.targetSpecies[0]==5)
               ||(req.quest.objectiveCount>=2&&req.quest.targetCount[1]>0&&req.quest.targetSpecies[1]==5));
        const BearSpawnMode bearMode=targetsBear?BearSpawnMode::GuaranteedQuest
            :(req.quest.freeRoam?BearSpawnMode::RandomFreeRoam:BearSpawnMode::None);
        sim=Sim(sessionSeed,bearMode);
        wireSimCallbacks(scene);
        sim.applyConditions(req.quest.startHour,req.quest.weatherPreset);

        activeBlindIndex=std::clamp(req.blindIndex,0,2);
        activeLureType=std::clamp(req.lureType,0,1);
        auto blind=blindLandmarkFor(activeBlindIndex);
        startPos=blind.pos;
        sim.clearStartVicinity(startPos,115.f);
        sim.startQuest(req.quest);
        resetOutingTracking(profile);

        firearms.applyHuntLoadout(req.loadout);
        equipped=firearms.equipped();
        firearms.syncToKits(sim.kits);

        player={startPos.x,vhunt::groundHeight(startPos.x,startPos.z)+1.6f,startPos.z};
        yaw=iron::wrap(-blind.yaw); // face straight out the blind's front shooting window
        auto tracking=headset.pose(player,yaw);
        lastRoomPosition=tracking.eye;
        slopeSlideCarry=0.f;
        wadeStride=0.f;
        accumulator=0.f;
        lastInspectSeq=0;
        returnPending=false;
        returnDelay=0.f;
        pendingReturnReason.clear();
        suppressTriggerUntilRelease=true;
        scene.menu().close();
        stowOffhandTools(scene,tracking,.02f);
        scene.lure().reset();
        scene.lure().setCallMode(activeLureType);
        scene.map().setGameZones(sim.gameZones());
        seenMigrationEpoch=sim.migrationEpoch;
        scene.map().setStartPosition(startPos);
        mode=GameMode::Reserve;

        std::cerr<<"Alder Beck: Deployed to "<<blind.name<<" ("<<weatherPresetLabel(req.quest.weatherPreset)
                 <<" at "<<formatClockHHMM(sim.hour)
                 <<", "<<weaponDisplayName(equipped)<<", "<<firearms.totalRemainingAmmo(equipped)
                 <<" rds, "<<formatQuestStatus(sim.activeQuest)<<")\n";
    }

    void returnToLodge(Headset& headset,Scenery& scene,const std::string& reason){
        HuntSummary summary{};
        summary.valid=true;
        summary.reason=reason.empty()?"RETURNED TO LODGE":reason;
        summary.questTitle=(!sim.activeQuest.active||sim.activeQuest.freeRoam)
            ?"FREE ROAM":sim.activeQuest.title;
        summary.questCompleted=!sim.playerMauled&&sim.activeQuest.active&&!sim.activeQuest.freeRoam&&sim.activeQuest.completed;
        const bool completedBearContract=summary.questCompleted
            &&((sim.activeQuest.objectiveCount>=1&&sim.activeQuest.targetCount[0]>0&&sim.activeQuest.targetSpecies[0]==5)
               ||(sim.activeQuest.objectiveCount>=2&&sim.activeQuest.targetCount[1]>0&&sim.activeQuest.targetSpecies[1]==5));
        if(completedBearContract) profile.bearQuestCompleted=true;
        summary.harvests=sim.stats.totalHarvests();
        summary.huntScore=sim.stats.huntScore;
        summary.cleanKills=sim.stats.cleanKills;
        summary.unrecovered=sim.stats.unrecoveredWounded;
        summary.grade=sim.stats.ethicalGrade();
        evaluateAchievements(profile,sim.stats,summary.questCompleted);
        saveWardrobeProfile(profilePath,profile);
        scene.lodge().setProfile(profile);
        scene.lodge().selectLure(activeLureType);
        scene.lodge().setLastSummary(summary);
        ++sessionSeed;
        scene.lodge().setQuestOffers(generateQuestOffers(sessionSeed,isMasterHunter(profile),profile.bearQuestCompleted));
        scene.lodge().setFreeRoamOffer(generateFreeRoamOffer(sessionSeed));

        scene.menu().close();
        firearms.setWeaponStashed(false);
        headset.setForendCarry(false,{0,0,-.25f},false,false);
        headset.setRightHandOperatingAction(false);
        headset.setVirtualStockSuppressed(false);
        auto curTrack=headset.pose(player,yaw);
        stowOffhandTools(scene,curTrack,.02f);
        scene.lure().reset();

        player={LodgeLogic::StartPos.x,1.6f,LodgeLogic::StartPos.z};
        yaw=0.f;
        lastRoomPosition=headset.pose(player,yaw).eye;
        accumulator=0.f;
        slopeSlideCarry=0.f;
        wadeStride=0.f;
        returnPending=false;
        returnDelay=0.f;
        pendingReturnReason.clear();
        suppressTriggerUntilRelease=true;
        // Silence outdoor weather/wildlife ambience inside the cabin.
        sim.weather.rain=0.f;
        sim.weather.wind={.2f,0.f,0.f};
        sim.animals.clear();
        sim.playerMauled=false;
        sim.bearAssaultActive=false;
        mode=GameMode::Lodge;
        std::cerr<<"Alder Beck: Returned to Hunting Lodge ("<<summary.reason
                 <<", score "<<summary.huntScore<<" "<<summary.grade<<")\n";
    }

    void stepFade(Headset& headset,Scenery& scene,float dt){
        if(fadeDir>0.f){
            float duration=(fadeTarget==FadeTarget::ToLodge)?.85f:.75f;
            fadeAlpha=std::min(1.f,fadeAlpha+dt/duration);
            if(fadeAlpha>=1.f){
                FadeTarget target=fadeTarget;
                fadeTarget=FadeTarget::None;
                fadeDir=-1.f;
                if(target==FadeTarget::ToReserve){
                    deployToReserve(headset,scene,pendingDeploy);
                }else if(target==FadeTarget::ToLodge){
                    returnToLodge(headset,scene,pendingReturnReason);
                }
            }
        }else if(fadeDir<0.f){
            fadeAlpha=std::max(0.f,fadeAlpha-dt/.75f);
            if(fadeAlpha<=0.f) fadeDir=0.f;
        }
    }

    void update(Headset& headset,Scenery& scene,Sound& sound,const XrControls& controls,float dt){
        if(!controls.focused)return;
        stepFade(headset,scene,dt);
        auto tracking=headset.pose(player,yaw);

        const int domIdx=profile.leftHanded?0:1;
        const int offIdx=1-domIdx;
        if(controls.menuToggle&&fadeTarget==FadeTarget::None){
            scene.menu().toggle(tracking);
            headset.haptic(offIdx,.18f,20);
        }
        if(scene.menu().isOpen()){
            suppressTriggerUntilRelease=true;
            headset.setForendCarry(false,{0,0,-.25f},false,false);
            headset.setRightHandOperatingAction(false);
            // Opening the menu stows binoculars (leaving the 6x view) and returns the map /
            // clears the wind gesture, so the menu is always visible and reachable.
            stowOffhandTools(scene,tracking,dt);
            const bool inLodge=(mode==GameMode::Lodge);
            auto stats=buildMenuStats(sim,firearms,headset.smoothTurn(),savePath,inLodge,
                                      profile.leftHanded,profile.careerScore);
            MenuAction act=scene.menu().update(tracking,controls,stats,dt);
            switch(act){
                case MenuAction::Save:{
                    if(inLodge) break;
                    SaveSnapshot snap{player,startPos,yaw,equipped,tracking.braced,activeBlindIndex,activeLureType};
                    std::string err;
                    if(saveGame(savePath,snap,sim,firearms,&err)){
                        scene.menu().setStatus("GAME SAVED!");
                        headset.haptic(domIdx,.28f,30);
                    }else{
                        scene.menu().setStatus("SAVE FAILED");
                        std::cerr<<"Save error: "<<err<<"\n";
                    }
                    break;
                }
                case MenuAction::Load:{
                    SaveSnapshot snap{};
                    std::string err;
                    if(loadGame(savePath,snap,sim,firearms,&err)){
                        wireSimCallbacks(scene);
                        firearms.setWeaponStashed(false);
                        activeLureType=std::clamp(snap.lureType,0,1);
                        scene.lure().reset();
                        scene.lure().setCallMode(activeLureType);
                        scene.lodge().selectLure(activeLureType);
                        player=snap.playerPos;
                        yaw=snap.playerYaw;
                        equipped=std::clamp(snap.equipped,0,int(profiles.size())-1);
                        activeBlindIndex=std::clamp(snap.blindIndex,0,2);
                        lastRoomPosition=headset.pose(player,yaw).eye;
                        headset.setVirtualStock(snap.braced);
                        startPos=snap.startPos;
                        slopeSlideCarry=0.f;
                        returnPending=false;
                        returnDelay=0.f;
                        pendingReturnReason.clear();
                        mode=GameMode::Reserve;
                        scene.map().setGameZones(sim.gameZones());
                        seenMigrationEpoch=sim.migrationEpoch;
                        scene.map().setStartPosition(startPos);
                        lastInspectSeq=sim.lastSignInfo.inspectSeq;
                        // Seed outing watermarks from loaded save so pre-save progress is not double-counted.
                        for(int s=0;s<6;++s)
                            profile.outingHarvestsSeen[s]=sim.stats.harvestsBySpecies[static_cast<std::size_t>(s)];
                        profile.outingCleanKillsSeen=sim.stats.cleanKills;
                        profile.outingTracksSeen=sim.stats.tracksInspected;
                        profile.outingScoreSeen=std::max(0,sim.stats.huntScore);
                        profile.outingQuestCounted=sim.activeQuest.active&&!sim.activeQuest.freeRoam&&sim.activeQuest.completed;
                        if(inLodge){
                            scene.menu().close();
                        }else{
                            scene.menu().setStatus("GAME LOADED!");
                        }
                        headset.haptic(domIdx,.28f,30);
                    }else{
                        scene.menu().setStatus("LOAD FAILED");
                        std::cerr<<"Load error: "<<err<<"\n";
                    }
                    break;
                }
                case MenuAction::ReturnToLodge:
                    if(inLodge) break;
                    scene.menu().close();
                    pendingReturnReason="RETURNED TO LODGE";
                    fadeTarget=FadeTarget::ToLodge;
                    fadeDir=1.f;
                    headset.haptic(domIdx,.28f,30);
                    break;
                case MenuAction::ToggleTurnMode:{
                    bool next=!headset.smoothTurn();
                    headset.setSmoothTurn(next);
                    scene.menu().setStatus(next?"TURN: SMOOTH":"TURN: SNAP");
                    headset.haptic(domIdx,.20f,22);
                    break;
                }
                case MenuAction::ToggleHandedness:{
                    profile.leftHanded=!profile.leftHanded;
                    headset.setLeftHanded(profile.leftHanded);
                    scene.setLeftHanded(profile.leftHanded);
                    scene.lodge().setProfile(profile);
                    saveWardrobeProfile(profilePath,profile);
                    scene.menu().setStatus(profile.leftHanded?"HAND: LEFT":"HAND: RIGHT");
                    headset.haptic(profile.leftHanded?0:1,.22f,25);
                    break;
                }
                case MenuAction::RecalibrateHeight:
                    headset.recalibrateStandingHeight();
                    scene.menu().setStatus("HEIGHT CALIBRATED");
                    headset.haptic(domIdx,.22f,25);
                    break;
                case MenuAction::Quit:
                    quitRequested=true;
                    headset.haptic(domIdx,.30f,35);
                    break;
                case MenuAction::Resume:
                    headset.haptic(domIdx,.18f,20);
                    break;
                case MenuAction::None:
                    break;
            }
            return;
        }

        if(mode==GameMode::Lodge){
            headset.setForendCarry(false,{0,0,-.25f},false,false);
            headset.setRightHandOperatingAction(false);
            headset.setVirtualStockSuppressed(false);
            if(controls.turnDeltaRad!=0.f){
                yaw=iron::wrap(yaw+controls.turnDeltaRad);
                player=player+(tracking.eye-headset.pose(player,yaw).eye);
                tracking=headset.pose(player,yaw);
            }
            // Allow comfortable walking inside the cabin interior, bounded strictly inside walls.
            float direction=headingOf(tracking.head);
            float dx=(controls.side*std::cos(direction)-controls.forward*std::sin(direction))*dt*1.8f;
            float dz=(-controls.forward*std::cos(direction)-controls.side*std::sin(direction))*dt*1.8f;
            player.x+=dx;
            player.z+=dz;
            player.y=1.6f;
            tracking=headset.pose(player,yaw);
            float cx=std::clamp(tracking.eye.x,-LodgeLogic::RoomHalfX,LodgeLogic::RoomHalfX);
            float cz=std::clamp(tracking.eye.z,-LodgeLogic::RoomHalfZ,LodgeLogic::RoomHalfZ);
            if(std::abs(cx-tracking.eye.x)>1e-5f||std::abs(cz-tracking.eye.z)>1e-5f){
                player.x+=cx-tracking.eye.x;
                player.z+=cz-tracking.eye.z;
                tracking=headset.pose(player,yaw);
            }
            lastRoomPosition=tracking.eye;

            XrControls lodgeCtrl=controls;
            if(fadeTarget!=FadeTarget::None){
                // Ignore extra clicks while fading out to the reserve.
                lodgeCtrl.fire=false;
                lodgeCtrl.hand[0].triggerPressed=false;
                lodgeCtrl.hand[1].triggerPressed=false;
            }
            LodgeAction act=scene.lodge().update(tracking,lodgeCtrl,dt);
            if(scene.lodge().consumeWardrobeChanged()){
                profile=scene.lodge().profile();
                scene.setSleeveColor(sleeveColorDef(profile.sleeveColor).rgb);
                saveWardrobeProfile(profilePath,profile);
            }
            if(scene.lodge().consumeHaptic()) headset.haptic(domIdx,.16f,16);
            if(act==LodgeAction::Deploy&&fadeTarget==FadeTarget::None){
                pendingDeploy=scene.lodge().deployRequest();
                fadeTarget=FadeTarget::ToReserve;
                fadeDir=1.f;
                headset.haptic(domIdx,.30f,35);
            }else if(act==LodgeAction::Quit){
                quitRequested=true;
                headset.haptic(domIdx,.30f,35);
            }
            return;
        }

        if(controls.turnDeltaRad!=0.f){
            yaw=iron::wrap(yaw+controls.turnDeltaRad);
            player=player+(tracking.eye-headset.pose(player,yaw).eye);
            tracking=headset.pose(player,yaw);
        }
        auto delta=tracking.eye-lastRoomPosition;
        float roomDist=std::hypot(delta.x,delta.z);
        bool roomMotion=roomDist>.025f;
        // Physical room walking is resolved against trees, boulders, deep water, steep
        // slopes and drops; any blocked remainder is pushed back onto the body anchor.
        if(roomMotion){
            // Passive HMD room-motion resolves wall/rock/slope boundaries without triggering
            // or double-integrating hill slide (which runs once per tick in the 90 Hz step).
            Vec3 resolved=vhunt::resolveMove(lastRoomPosition,tracking.eye,true,0.f,nullptr);
            float pushX=resolved.x-tracking.eye.x, pushZ=resolved.z-tracking.eye.z;
            if(std::abs(pushX)>1e-5f||std::abs(pushZ)>1e-5f){
                player.x+=pushX;
                player.z+=pushZ;
                tracking=headset.pose(player,yaw);
                roomDist=std::hypot(resolved.x-lastRoomPosition.x,resolved.z-lastRoomPosition.z);
            }
        }
        if(roomMotion){
            lastRoomPosition=tracking.eye;
            sim.stats.distanceWalkedM+=roomDist;
        }
        const float waterDepth=vhunt::waterDepth(tracking.eye.x,tracking.eye.z);
        const bool wading=waterDepth>.04f;
        if(wading&&roomMotion) wadeStride+=roomDist;

        if(controls.stockToggle) headset.haptic(domIdx,.18f,20);

        // Dominant primary button (A when RH, X when LH): inspect wildlife track or recover downed game.
        if(!sim.playerMauled&&controls.interact&&sim.interact(tracking.eye,tracking.headForward)){
            headset.haptic(domIdx,.28f,30);
            const bool qDone=sim.activeQuest.active&&!sim.activeQuest.freeRoam&&sim.activeQuest.completed;
            if(evaluateAchievements(profile,sim.stats,qDone)>0){
                scene.lodge().setProfile(profile);
                saveWardrobeProfile(profilePath,profile);
                headset.haptic(offIdx,.28f,30);
            }
        }
        // Every inspection (even re-inspecting) pops a freshness card above the track.
        if(sim.lastSignInfo.valid&&sim.lastSignInfo.inspectSeq!=lastInspectSeq){
            lastInspectSeq=sim.lastSignInfo.inspectSeq;
            scene.optics().triggerTrackPopup(sim.lastSignInfo);
        }

        // Right-hip woodland hunting lure (requires both hands free: weapon stashed,
        // no map/binoculars/wind/ammo held) + over-shoulder map, wind check, and chest binoculars.
        bool lureHeld=false;
        {
            const auto& off=firearms.offhand();
            const bool weaponBusy=!firearms.isWeaponStashed()
                &&(off.activeGrab!=GrabZone::None||off.carry!=OffhandCarry::None);
            const bool bothHandsFree=
                mode==GameMode::Reserve&&
                controls.focused&&
                fadeTarget==FadeTarget::None&&
                !scene.menu().isOpen()&&
                firearms.isWeaponStashed()&&
                off.activeGrab==GrabZone::None&&
                off.carry==OffhandCarry::None&&
                !scene.map().isOccupyingOffhand()&&
                !scene.optics().isHeld();

            LureInput lureIn{};
            lureIn.head=tracking.head;
            lureIn.headPos=tracking.eye;
            lureIn.headForward=tracking.headForward;
            lureIn.hands[0]=makeHandInput(tracking.hands[0],controls.hand[0]);
            lureIn.hands[1]=makeHandInput(tracking.hands[1],controls.hand[1]);
            lureIn.hipAnchor=tracking.rightHipLurePos;
            lureIn.mouthPos=tracking.mouthPos;
            lureIn.bothHandsFree=bothHandsFree;
            lureIn.focused=controls.focused&&fadeTarget==FadeTarget::None;
            lureIn.activeInReserve=(mode==GameMode::Reserve);
            LureOutput lureOut=scene.lure().update(lureIn,dt);
            for(const auto& h:lureOut.haptics) headset.haptic(h.hand,h.amp,h.ms);
            if(lureOut.callTriggered){
                sound.playLureCall(lureOut.callMode,lureOut.cupped);
                sim.useLure(lureOut.callOrigin,lureOut.callMode,lureOut.cupped);
            }
            lureHeld=lureOut.held;

            const bool externallyOccupied=scene.map().isOccupyingOffhand()||scene.optics().isHeld()||lureHeld;
            FieldMapInput mapIn{};
            mapIn.focused=controls.focused;
            mapIn.left=tracking.hands[offIdx];
            mapIn.leftSqueezePressed=controls.hand[offIdx].squeezePressed;
            mapIn.leftSqueezeHeld=controls.hand[offIdx].squeezeHeld;
            mapIn.leftTriggerHeld=controls.hand[offIdx].triggerHeld;
            mapIn.offhandBusy=(weaponBusy&&!externallyOccupied)||scene.optics().isHeld()||lureHeld;
            mapIn.eye=tracking.eye;
            mapIn.shoulderMapPos=tracking.shoulderMapPos;
            mapIn.mouthPos=tracking.mouthPos;
            mapIn.wind=sim.weather.wind;
            mapIn.leftHanded=profile.leftHanded;
            scene.map().update(mapIn,dt);
            for(const auto& h:scene.map().haptics()) headset.haptic(offIdx,h.amp,h.ms);
            scene.map().clearHaptics();

            BinocularsInput optIn{};
            optIn.focused=controls.focused;
            optIn.left=tracking.hands[offIdx];
            optIn.leftSqueezePressed=controls.hand[offIdx].squeezePressed;
            optIn.leftSqueezeHeld=controls.hand[offIdx].squeezeHeld;
            optIn.offhandBusy=(weaponBusy&&!externallyOccupied)||scene.map().isOccupyingOffhand()||lureHeld;
            optIn.eye=tracking.eye;
            optIn.headForward=tracking.headForward;
            optIn.headUp=tracking.headUp;
            optIn.chestBinoPos=tracking.chestBinoPos;
            optIn.leftHanded=profile.leftHanded;
            scene.optics().update(optIn,dt);
            for(const auto& h:scene.optics().haptics()) headset.haptic(offIdx,h.amp,h.ms);
            scene.optics().clearHaptics();
        }

        // 100% physical-only VR firearm manipulation snapshot (no weapon buttons).
        FirearmInput fin{};
        fin.focused=controls.focused;
        fin.weaponPose=tracking.gear;
        fin.left=makeHandInput(tracking.hands[offIdx],controls.hand[offIdx]);
        fin.right=makeHandInput(tracking.hands[domIdx],controls.hand[domIdx]);
        if(suppressTriggerUntilRelease||fadeTarget!=FadeTarget::None||sim.playerMauled){
            if(fadeTarget==FadeTarget::None&&!sim.playerMauled&&!controls.hand[domIdx].triggerHeld&&controls.hand[domIdx].trigger<.25f){
                suppressTriggerUntilRelease=false;
            }else{
                fin.right.trigger=0.f;
                fin.right.triggerHeld=false;
                fin.right.triggerPressed=false;
            }
        }
        fin.headPos=tracking.eye;
        fin.pouchPos=tracking.pouchPos;
        fin.shoulderPos=tracking.shoulderPos;
        fin.weaponSlingPos=tracking.weaponSlingPos;
        fin.virtualStockActive=tracking.braced;
        fin.shoulderBraced=tracking.shoulderBraced;
        fin.hasCustomMuzzle=true;
        fin.customMuzzleLocal=scene.muzzleLocal(equipped);
        // A wading hunter cannot fire; map/binos/lure own the hands while active.
        fin.inWater=wading;
        fin.offhandOccupiedExternally=scene.map().isOccupyingOffhand()||scene.optics().isHeld()||lureHeld;
        fin.dominantOccupiedExternally=lureHeld;

        firearms.update(fin,dt);
        firearms.syncToKits(sim.kits);
        const bool offhandBusy=!firearms.isWeaponStashed()
            &&(firearms.offhand().activeGrab!=GrabZone::None
               || firearms.offhand().carry!=OffhandCarry::None);
        // Pass the static closed forend anchor so racking the pump never feeds a shifting
        // local anchor back into firearmAimFrame, and stabilize the receiver while pumping.
        headset.setForendCarry(!firearms.isWeaponStashed()&&firearms.offhand().forendTwoHanded,
                               firearmAnchors(firearms.active().kind).forend,
                               offhandBusy,
                               firearms.isPumpingShotgun());
        headset.setRightHandOperatingAction(!firearms.isWeaponStashed()&&firearms.rightHandOperatingAction());
        // Release the virtual-stock shoulder anchor while reloading, cycling, or weapon is stashed.
        headset.setVirtualStockSuppressed(firearms.shouldDisengageVirtualStock());

        for(const auto& h:firearms.haptics())
            headset.haptic(h.hand==0?offIdx:domIdx,h.amp,h.ms);
        for(const auto& ev:firearms.events()){
            sound.handleFirearmEvent(ev);
            scene.handleFirearmEvent(ev);
            if(ev.type==FirearmEventType::ShotFired){
                sim.fireBallistic(ev.worldPos,ev.worldDir,ev.ammoType,int(ev.weapon));
            }
        }
        firearms.clearEvents();

        auto stance=static_cast<Stance>(std::clamp(controls.stance,0,2));
        float maxSpeed=sim.playerMauled?0.f:(stance==Stance::Prone?.45f:(stance==Stance::Crouching?1.05f:2.40f));
        if(wading) maxSpeed*=.48f;
        float stickMag=std::hypot(controls.side,controls.forward);
        float roomSpeed=dt>.001f?(roomDist/dt):0.f;
        float moveSpeed=std::max(stickMag*maxSpeed,roomMotion?roomSpeed:0.f);
        float direction=headingOf(tracking.head);

        sim.stats.timePlayedSec+=dt;
        accumulator+=dt;
        constexpr float step=1.f/90.f;
        while(accumulator>=step){
            float dx=(controls.side*std::cos(direction)-controls.forward*std::sin(direction))*step*maxSpeed;
            float dz=(-controls.forward*std::cos(direction)-controls.side*std::sin(direction))*step*maxSpeed;
            auto pos=headset.pose(player,yaw).eye;
            auto start=pos;
            // Trees, boulders, deep water, steep uphill, cliff drops, plus movement-gated hill slide.
            Vec3 resolved=vhunt::resolveMove(pos,{pos.x+dx,pos.y,pos.z+dz},true,step,&slopeSlideCarry);
            player.x+=resolved.x-pos.x;
            player.z+=resolved.z-pos.z;
            pos.x=resolved.x;
            pos.z=resolved.z;
            auto moved=pos-start;
            float movedDist=std::hypot(moved.x,moved.z);
            sim.stats.distanceWalkedM+=movedDist;
            lastRoomPosition=lastRoomPosition+moved;
            player.y=vhunt::groundHeight(pos.x,pos.z)+1.6f;
            // Splashing wading strides at the water surface.
            float depthHere=vhunt::waterDepth(pos.x,pos.z);
            if(depthHere>.04f){
                wadeStride+=movedDist;
                float stride=stance==Stance::Standing?.62f:.50f;
                if(wadeStride>=stride){
                    wadeStride=0.f;
                    float surface=vhunt::groundHeight(pos.x,pos.z)+depthHere;
                    float intensity=std::clamp(.30f+.85f*depthHere,.25f,1.f)
                        *std::clamp(moveSpeed/1.2f,.35f,1.f);
                    sound.playWaterStep({pos.x,surface,pos.z},intensity);
                }
            }else{
                wadeStride=0.f;
            }
            sim.tick(step,headset.pose(player,yaw).eye,moveSpeed,stance);
            for(const auto& b:sim.brushEvents){
                sound.playBrushRustle(b.pos,b.intensity,b.twigSnap,b.inBush);
            }
            for(const auto& s:sim.animalSplashes){
                sound.playWaterStep(s.pos,s.intensity);
            }
            for(const auto& call:sim.animalSounds){
                sound.playAnimalCall(call.species,call.pos,call.alarm,call.gain);
            }
            for(const auto& imp:sim.impacts){
                Vec3 normal=imp.worldDir*-1.f;
                if(imp.species>=0){
                    if(imp.antler){
                        scene.spawnImpact(imp.worldPos,normal,ImpactKind::Wood,.65f);
                        sound.playMechanical(MechSound::BrassBounce,imp.worldPos,.55f,false,.75f);
                    }else{
                        scene.spawnImpact(imp.worldPos,normal,ImpactKind::Blood,imp.exited?1.25f:.9f);
                    }
                }else{
                    scene.spawnImpact(imp.worldPos,normal,ImpactKind::Dust,.9f);
                }
            }
            sim.impacts.clear();
            accumulator-=step;
        }
        // Refresh the red sharpie game-zone overlays whenever a herd emigrates or immigrates.
        if(sim.migrationEpoch!=seenMigrationEpoch){
            seenMigrationEpoch=sim.migrationEpoch;
            scene.map().setGameZones(sim.gameZones());
        }
        // Automatic return to Hunting Lodge on bear assault (hunt failure), quest completion, or out of ammo.
        if(sim.playerMauled&&fadeTarget==FadeTarget::None&&
           (!returnPending||pendingReturnReason!="HUNT FAILED - BEAR ATTACK")){
            returnPending=true;
            returnDelay=.85f;
            pendingReturnReason="HUNT FAILED - BEAR ATTACK";
            headset.haptic(0,.95f,180);
            headset.haptic(1,.95f,180);
        }else if(!returnPending&&fadeTarget==FadeTarget::None){
            if(sim.activeQuest.active&&!sim.activeQuest.freeRoam&&sim.activeQuest.completed){
                returnPending=true;
                returnDelay=2.2f;
                pendingReturnReason="QUEST COMPLETE";
                headset.haptic(0,.35f,40);
                headset.haptic(1,.35f,40);
            }else if(firearms.totalRemainingAmmo(equipped)==0&&sim.shots.empty()){
                returnPending=true;
                returnDelay=2.2f;
                pendingReturnReason="AMMUNITION SPENT";
            }
        }else if(returnPending&&fadeTarget==FadeTarget::None){
            returnDelay-=dt;
            if(returnDelay<=0.f){
                returnPending=false;
                fadeTarget=FadeTarget::ToLodge;
                fadeDir=1.f;
            }
        }
    }
};

int run(int limit){
    Context context;
    Headset headset;
    headset.open(context.window);
    headset.setExternalGripControl(true);
    Scenery scene;
    Sound sound;
    scene.setCasingBounceCallback([&sound](Vec3 pos,bool isHull,float speed){
        sound.playMechanical(isHull?MechSound::HullBounce:MechSound::BrassBounce,
                             pos,std::clamp(speed*.35f,.25f,1.f),false);
    });
    Outing outing(scene);
    headset.setLeftHanded(outing.profile.leftHanded);
    auto previous=SDL_GetPerformanceCounter();
    int stereo=0;
    for(int frame=0;limit==0||frame<limit;++frame){
        for(SDL_Event ev;SDL_PollEvent(&ev);)if(ev.type==SDL_QUIT)return 0;
        if(!headset.begin())break;
        auto now=SDL_GetPerformanceCounter();
        float dt=std::min(.15,double(now-previous)/SDL_GetPerformanceFrequency());
        previous=now;
        auto controls=headset.controls();
        outing.update(headset,scene,sound,controls,dt);
        if(outing.quitRequested)return 0;
        auto tracking=headset.pose(outing.player,outing.yaw);
        if(tracking.headValid){
            auto eye=tracking.eye;
            if(outing.mode==GameMode::Lodge){
                sound.update(eye,headingOf(tracking.head),{1e4f,0.f,1e4f},outing.sim,false,dt,true);
                scene.updateLodge(tracking,dt);
                scene.renderLodgeMirror(tracking,outing.profile,outing.sim.hour);
            }else{
                // Flowing-water audio follows the creek only; still ponds stay silent.
                sound.update(eye,headingOf(tracking.head),vhunt::nearestCreekBank(eye.x,eye.z),outing.sim,false,dt);
                scene.update(outing.sim,tracking,outing.firearms,dt);
            }
        }
        headset.draw(outing.player,outing.yaw,[&](const auto& proj,const auto& eyeWorld,int index,int w,int h){
            if(outing.mode==GameMode::Lodge){
                scene.renderLodge(tracking,proj,eyeWorld,w,h,outing.sim.hour,outing.fadeAlpha);
            }else{
                const auto& optics=scene.optics();
                if(optics.opticalActive()&&tracking.headValid&&!scene.menu().isOpen()){
                    // 6x binoculars: true per-eye stereo along the stabilized optical axis.
                    scene.render(outing.sim,tracking,outing.equipped,false,
                                 magnifiedProjection(proj,optics.magnification()),
                                 binocularEye(eyeWorld,tracking.head,optics.opticalBasis()),
                                 w,h,&outing.firearms,true,outing.fadeAlpha);
                }else{
                    scene.render(outing.sim,tracking,outing.equipped,false,proj,eyeWorld,w,h,
                                 &outing.firearms,false,outing.fadeAlpha);
                }
            }
            if(index==1)++stereo;
        });
        if(!tracking.headValid)SDL_Delay(5);
    }
    if(limit&&stereo==0){
        std::cerr<<"OpenXR supplied no renderable stereo frames during the probe.\n";
        return 2;
    }
    return 0;
}

int testRender(){
    Context context;
    Scenery scene;
    Sim sim(6401,BearSpawnMode::GuaranteedQuest);
    for(int i=0;i<6;i++){
        Animal actor{};
        actor.species=i;
        actor.yaw=.75f;
        actor.p={3,1,2};
        for(State state:{Idle,Run,LayDown,Rest,GetUp,Fall}){
            actor.state=state;
            actor.time=.74f;
            bool hit=false;
            for(float h=.05f;!hit&&h<2.8f;h+=.08f)for(float z=-1.4f;!hit&&z<1.4f;z+=.10f){
                hit=scene.animals[i]->contact(actor,actor.p+Vec3{-2,h,z},actor.p+Vec3{2,h,z}).has_value();
            }
            if(!hit)throw std::runtime_error("No posed mesh contact for species "+std::to_string(i));
        }
        actor.state=Idle;
        actor.time=0.f;
        bool traced=false;
        for(float h=.05f;!traced&&h<2.0f;h+=.08f)for(float z=-.8f;!traced&&z<.8f;z+=.10f){
            traced=scene.animals[i]->traceHit(actor,actor.p+Vec3{-2,h,z},actor.p+Vec3{2,h,z}).has_value();
        }
        if(!traced)throw std::runtime_error("No anatomy traceHit for species "+std::to_string(i));
    }
    namespace hand=vesper::hands;
    std::array<hand::ArmPose,2> arms;
    XrPlayer rig;
    rig.arms=&arms;
    rig.eye={0,vhunt::groundHeight(0,12)+1.6f,12};
    rig.head=rig.space=avp::translation(rig.eye.x,rig.eye.y,rig.eye.z);
    rig.rightValid=rig.leftValid=rig.headValid=true;
    for(int h=0;h<2;h++){
        hand::Input input;
        input.grip=hand::Pose{{h?.18f:-.19f,-.21f,-.42f},{}};
        input.squeeze=h?.84f:.32f;
        arms[h]=hand::solve(skeleton(),hand::Side(h),input,{},0.f);
        rig.hands[h].valid=true;
        rig.hands[h].position=rig.eye+Vec3{h?.18f:-.19f,-.21f,-.42f};
        rig.hands[h].pinchPoint=rig.hands[h].position;
        rig.hands[h].grip=avp::translation(rig.hands[h].position.x,rig.hands[h].position.y,rig.hands[h].position.z);
        rig.hands[h].aim=rig.hands[h].grip;
    }
    rig.pouchPos=rig.eye+Vec3{-.15f,-.44f,-.10f};
    rig.shoulderPos=rig.eye+Vec3{.165f,-.185f,.055f};
    rig.gear=avp::multiply(rig.head,avp::translation(.18f,-.21f,-.42f));
    FirearmSystem firearms;
    for(int gear=0;gear<3;gear++){
        firearms.equip(gear);
        sim.weather.elapsed=gear*162.f;
        sim.weather.advance(.01f,gear==2?23:10);
        if(gear==1){
            FirearmInput fin{};
            fin.weaponPose=rig.gear;
            fin.right.valid=true;
            fin.right.triggerPressed=true;
            fin.right.trigger=1.f;
            fin.headPos=rig.eye;
            fin.pouchPos=rig.pouchPos;
            fin.shoulderPos=rig.shoulderPos;
            fin.hasCustomMuzzle=true;
            fin.customMuzzleLocal=scene.muzzleLocal(gear);
            firearms.update(fin,.02f);
            for(const auto& ev:firearms.events()) scene.handleFirearmEvent(ev);
            firearms.clearEvents();
        }else if(gear==2){
            // Hover offhand over waist ammo belt to exercise floating 3D AmmoGuide GL upload/draw.
            FirearmInput fin{};
            fin.weaponPose=rig.gear;
            fin.left.valid=true;
            fin.left.pos=rig.pouchPos;
            fin.right.valid=true;
            fin.headPos=rig.eye;
            fin.pouchPos=rig.pouchPos;
            fin.shoulderPos=rig.shoulderPos;
            firearms.update(fin,.02f);
            firearms.clearEvents();
        }
        scene.update(sim,rig,firearms,.02f);
        if(scene.armVertices()!=6384)throw std::runtime_error("Missing skinned arm geometry");
        std::array<unsigned char,96*96*4> left{},right{};
        for(float dx:{-.032f,.032f}){
            auto stereo=avp::multiply(rig.head,avp::translation(dx,0,0));
            auto proj=avp::projection({-.8f,.8f,.65f,-.65f},.025f,720);
            scene.render(sim,rig,gear,false,proj,stereo,800,600,&firearms);
            glReadPixels(352,252,96,96,GL_RGBA,GL_UNSIGNED_BYTE,dx<0?left.data():right.data());
        }
        if(left==right||glGetError()!=GL_NO_ERROR)throw std::runtime_error("Stereo render check failed");
    }
    // Explicitly render Red Fox (4) and Brown Bear (5) in front of the camera alongside the Full Player Jacket.
    {
        Sim wildlifeSim=sim;
        wildlifeSim.animals.clear();
        for(int sp:{4,5}){
            Animal a{};
            a.species=sp;
            a.state=Idle;
            a.yaw=.5f;
            float px=(sp==4)?-1.1f:1.3f;
            float pz=rig.eye.z-((sp==4)?4.2f:6.2f);
            a.p={px,vhunt::groundHeight(px,pz),pz};
            wildlifeSim.animals.push_back(a);
        }
        auto proj=avp::projection({-.8f,.8f,.65f,-.65f},.025f,720);
        scene.render(wildlifeSim,rig,0,false,proj,rig.head,800,600,&firearms);
        if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("Fox/Bear GL render check failed");
    }
    // Verify 3D VrMenu GPU texture upload & stereo draw with GL_NO_ERROR.
    scene.menu().open(rig);
    XrControls menuCtrl{};
    VrMenuStats menuStats{};
    menuStats.shotsFired=5;menuStats.shotsHit=4;menuStats.saveAvailable=true;
    scene.menu().update(rig,menuCtrl,menuStats,.02f);
    scene.render(sim,rig,0,false,avp::projection({-.8f,.8f,.65f,-.65f},.025f,720),rig.head,800,600,&firearms);
    if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("VrMenu GL render check failed");
    scene.menu().close();

    // Verify FieldMap (topo board + sharpie zones + compass) and wind wisps GL draws.
    {
        scene.map().setGameZones(sim.gameZones());
        rig.shoulderMapPos=rig.eye+Vec3{-.24f,.02f,.18f};
        rig.mouthPos=rig.eye+Vec3{0.f,-.07f,-.09f};
        FieldMapInput mapIn{};
        mapIn.eye=rig.eye;
        mapIn.shoulderMapPos=rig.shoulderMapPos;
        mapIn.mouthPos=rig.mouthPos;
        mapIn.wind={2.5f,0.f,1.f};
        mapIn.left=rig.hands[0];
        mapIn.left.position=rig.shoulderMapPos;
        mapIn.leftSqueezePressed=mapIn.leftSqueezeHeld=true;
        scene.map().update(mapIn,.02f);
        mapIn.leftSqueezePressed=false;
        mapIn.left=rig.hands[0];
        scene.map().update(mapIn,.02f);
        if(!scene.map().isMapHeld())throw std::runtime_error("FieldMap not drawn from shoulder");
        scene.update(sim,rig,firearms,.02f);
        if(scene.armVertices()!=6384)throw std::runtime_error("Arm geometry lost while holding map");
        scene.render(sim,rig,0,false,avp::projection({-.8f,.8f,.65f,-.65f},.025f,720),rig.head,800,600,&firearms);
        if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("FieldMap GL render check failed");
        // Release returns the map; then wet the finger and raise it for wind wisps.
        mapIn.leftSqueezeHeld=false;
        scene.map().update(mapIn,.02f);
        if(scene.map().isMapHeld())throw std::runtime_error("FieldMap did not return to shoulder");
        mapIn.left.indexExtended=true;
        mapIn.left.indexTip=rig.mouthPos;
        scene.map().update(mapIn,.02f);
        mapIn.left.position=rig.eye+Vec3{-.16f,.04f,-.26f};
        mapIn.left.indexTip=mapIn.left.position+Vec3{0.f,.09f,0.f};
        mapIn.left.indexDir={0.f,1.f,0.f};
        scene.map().update(mapIn,.02f);
        if(!scene.map().isWindActive())throw std::runtime_error("Wind wisps did not activate");
        scene.render(sim,rig,0,false,avp::projection({-.8f,.8f,.65f,-.65f},.025f,720),rig.head,800,600,&firearms);
        if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("Wind wisp GL render check failed");
        mapIn.left.indexDir={0.f,0.f,-1.f};
        scene.map().update(mapIn,.02f);
        scene.map().clearHaptics();
    }

    // Verify chest binoculars: grab, 6x stereo optics with eyepiece mask, wristwatch, track popup.
    {
        rig.chestBinoPos=rig.eye+Vec3{0.f,-.28f,-.09f};
        rig.headForward={0.f,0.f,-1.f};
        rig.headUp={0.f,1.f,0.f};
        BinocularsInput optIn{};
        optIn.eye=rig.eye;
        optIn.headForward=rig.headForward;
        optIn.headUp=rig.headUp;
        optIn.chestBinoPos=rig.chestBinoPos;
        optIn.left=rig.hands[0];
        optIn.left.position=rig.chestBinoPos;
        optIn.left.grip=avp::translation(rig.chestBinoPos.x,rig.chestBinoPos.y,rig.chestBinoPos.z);
        optIn.left.aim=optIn.left.grip;
        optIn.leftSqueezePressed=optIn.leftSqueezeHeld=true;
        scene.optics().update(optIn,.02f);
        if(!scene.optics().isHeld())throw std::runtime_error("Binoculars not taken from chest");
        optIn.leftSqueezePressed=false;
        Vec3 atEyes=rig.eye+Vec3{-.032f,-.010f,-.10f};
        optIn.left.position=atEyes;
        // Natural palm-toward-face Quest Pro hold (rotY(pi) pairs with binoculars' rotY(pi) mount).
        optIn.left.grip=avp::multiply(avp::translation(atEyes.x,atEyes.y,atEyes.z),avp::rotation(iron::pi));
        optIn.left.aim=optIn.left.grip;
        for(int i=0;i<4;++i) scene.optics().update(optIn,.02f);
        if(!scene.optics().opticalActive())throw std::runtime_error("Binocular optics did not engage at the eyes");
        SignInspection sign{};
        sign.valid=true;
        sign.kind=SignKind::Footprint;
        sign.ageSec=12.f;
        sign.worldPos=rig.eye+Vec3{.4f,-1.5f,-2.f};
        sign.inspectSeq=1;
        scene.optics().triggerTrackPopup(sign);
        auto proj=avp::projection({-.8f,.8f,.65f,-.65f},.025f,720);
        std::array<unsigned char,96*96*4> left{},right{};
        for(int eyeIdx=0;eyeIdx<2;++eyeIdx){
            float dx=eyeIdx==0?-.032f:.032f;
            // Realistic asymmetric OpenXR eye frustums (opposite proj[8] signs).
            XrFovf asymFov=eyeIdx==0?XrFovf{-.88f,.72f,.65f,-.65f}:XrFovf{-.72f,.88f,.65f,-.65f};
            auto eyeProj=avp::projection(asymFov,.025f,720);
            auto eyeWorld=avp::multiply(rig.head,avp::translation(dx,0,0));
            auto magProj=magnifiedProjection(eyeProj,scene.optics().magnification());
            if(std::abs(magProj[8]-eyeProj[8])>1e-6f||std::abs(magProj[0]-eyeProj[0]*6.f)>1e-4f)
                throw std::runtime_error("Binocular projection not a pure 6x focal scale");
            auto view=binocularEye(eyeWorld,rig.head,scene.optics().opticalBasis());
            if(std::abs(view[12]-eyeWorld[12])>1e-6f)throw std::runtime_error("Binocular eye lost its IPD position");
            scene.render(sim,rig,0,false,magProj,view,800,600,&firearms,true);
            glReadPixels(352,252,96,96,GL_RGBA,GL_UNSIGNED_BYTE,eyeIdx==0?left.data():right.data());
        }
        if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("Binocular stereo render check failed");
        // Release returns them to the chest; normal view draws the stowed model, watch and popup.
        optIn.leftSqueezeHeld=false;
        scene.optics().update(optIn,.02f);
        if(scene.optics().isHeld())throw std::runtime_error("Binoculars did not return to chest");
        scene.update(sim,rig,firearms,.02f);
        scene.render(sim,rig,0,false,proj,rig.head,800,600,&firearms);
        if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("Wristwatch/popup GL render check failed");
        // Opening the VR menu while looking through the binoculars must stow them (the
        // menu path feeds an unfocused update) so the 6x view never hides the menu.
        optIn.left.position=rig.chestBinoPos;
        optIn.left.grip=avp::translation(rig.chestBinoPos.x,rig.chestBinoPos.y,rig.chestBinoPos.z);
        optIn.left.aim=optIn.left.grip;
        optIn.leftSqueezePressed=optIn.leftSqueezeHeld=true;
        scene.optics().update(optIn,.02f);
        optIn.leftSqueezePressed=false;
        optIn.left.position=atEyes;
        optIn.left.grip=avp::multiply(avp::translation(atEyes.x,atEyes.y,atEyes.z),avp::rotation(iron::pi));
        optIn.left.aim=optIn.left.grip;
        for(int i=0;i<4;++i) scene.optics().update(optIn,.02f);
        if(!scene.optics().opticalActive())throw std::runtime_error("Binocular optics did not re-engage");
        BinocularsInput menuStow=optIn;
        menuStow.focused=false;
        scene.optics().update(menuStow,.02f);
        if(scene.optics().opticalActive()||scene.optics().isHeld())
            throw std::runtime_error("Menu did not stow binoculars");
        scene.optics().clearHaptics();
    }

    // Verify Right-Hip Hunting Lure (both Deer and Boar models) renders cleanly stowed and held with GL_NO_ERROR.
    {
        auto proj=avp::projection({-.8f,.8f,.65f,-.65f},.025f,720);
        for(int lureMode=0;lureMode<2;++lureMode){
            scene.lure().reset();
            scene.lure().setCallMode(lureMode);
            LureInput li{};
            li.head=rig.head;
            li.headPos=rig.eye;
            li.headForward={0.f,0.f,-1.f};
            li.activeInReserve=true;
            li.focused=true;
            li.bothHandsFree=true;
            li.hipAnchor=rig.eye+Vec3{.20f,-.44f,-.02f};
            li.mouthPos=rig.eye+Vec3{0.f,-.10f,-.08f};
            for(int h=0;h<2;++h){
                li.hands[h].valid=true;
                li.hands[h].pos=rig.hands[h].position;
                li.hands[h].pose=rig.hands[h].grip;
            }
            // Stowed right-hip render
            scene.lure().update(li,.02f);
            scene.render(sim,rig,0,false,proj,rig.head,800,600,&firearms);
            if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("Stowed hunting lure GL render check failed");

            // Held + blown at mouth render
            li.hands[1].pos=li.hipAnchor;
            li.hands[1].pose=avp::translation(li.hipAnchor.x,li.hipAnchor.y,li.hipAnchor.z);
            li.hands[1].squeezePressed=li.hands[1].squeezeHeld=true;
            auto lo=scene.lure().update(li,.02f);
            if(!lo.held)throw std::runtime_error("Hunting lure did not grab when both hands free");
            li.hands[1].squeezePressed=false;
            li.hands[1].pos=li.mouthPos;
            li.hands[1].pose=avp::translation(li.mouthPos.x,li.mouthPos.y,li.mouthPos.z);
            li.hands[1].triggerPressed=li.hands[1].triggerHeld=true;
            lo=scene.lure().update(li,.02f);
            if(!lo.callTriggered||lo.callMode!=lureMode)
                throw std::runtime_error("Hunting lure did not trigger expected call mode at mouth");
            scene.render(sim,rig,0,false,proj,rig.head,800,600,&firearms);
            if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("Held hunting lure GL render check failed");
            scene.lure().stow();
        }
        scene.lure().reset();
    }

    // Verify Hunting Lodge 3D interior, MD3 gun rack, wardrobe cosmetics, live mirror FBO, and stereo fade overlay.
    {
        XrPlayer lodgeRig=rig;
        lodgeRig.eye={LodgeLogic::StartPos.x,1.6f,LodgeLogic::StartPos.z};
        lodgeRig.head=avp::translation(lodgeRig.eye.x,lodgeRig.eye.y,lodgeRig.eye.z);
        for(int h=0;h<2;++h){
            Vec3 hp=lodgeRig.eye+Vec3{h?.18f:-.19f,-.21f,-.42f};
            lodgeRig.hands[h].position=hp;
            lodgeRig.hands[h].grip=avp::translation(hp.x,hp.y,hp.z);
            lodgeRig.hands[h].aim=lodgeRig.hands[h].grip;
        }
        WardrobeProfile testProfile{};
        testProfile.sleeveColor=14; // Blaze Orange
        testProfile.glassesIndex=1; // Round Wire (starter)
        testProfile.hatIndex=1;     // Flat Cap (starter)
        scene.setSleeveColor(sleeveColorDef(testProfile.sleeveColor).rgb);
        scene.lodge().setProfile(testProfile);
        scene.lodge().setQuestOffers(generateQuestOffers(6401,true,false));
        scene.lodge().setFreeRoamOffer(generateFreeRoamOffer(6401));
        XrControls lodgeCtrl{};
        scene.lodge().update(lodgeRig,lodgeCtrl,.02f);
        scene.updateLodge(lodgeRig,.02f);
        if(scene.armVertices()!=6384)throw std::runtime_error("Arm geometry lost in Hunting Lodge");
        if(scene.jacketVertices()==0)throw std::runtime_error("Full Player Jacket mesh missing");
        // Lodge Mirror FBO renders Full Player Jacket (drawJacketBody = true) without shoulder egg-caps.
        scene.renderLodgeMirror(lodgeRig,testProfile,10.f);
        if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("Hunting Lodge mirror FBO render check failed");
        auto proj=avp::projection({-.8f,.8f,.65f,-.65f},.025f,720);
        // First-person Lodge renders hands/sleeves only (drawJacketBody = false) for unobstructed view.
        scene.renderLodge(lodgeRig,proj,lodgeRig.head,800,600,10.f,0.f);
        if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("Hunting Lodge GL render check failed");
        auto lookDown=avp::multiply(lodgeRig.head,avp::Matrix{
            1.f,0.f,0.f,0.f,
            0.f,.70710678f,-.70710678f,0.f,
            0.f,.70710678f,.70710678f,0.f,
            0.f,0.f,0.f,1.f
        });
        scene.renderLodge(lodgeRig,proj,lookDown,800,600,10.f,0.f);
        if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("First-person Lodge downward GL render check failed");
        scene.renderLodge(lodgeRig,proj,lodgeRig.head,800,600,10.f,1.f);
        std::array<unsigned char,32*32*4> black{};
        glReadPixels(384,284,32,32,GL_RGBA,GL_UNSIGNED_BYTE,black.data());
        for(size_t i=0;i<black.size();i+=4){
            if(black[i]!=0||black[i+1]!=0||black[i+2]!=0)
                throw std::runtime_error("Fadeout overlay did not reach matte black");
        }
        if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("Fadeout overlay GL render check failed");
        scene.setSleeveColor(kSleeveColors[0].rgb);
    }

    // Verify DQS + progressive forearm twist preserves wrist cross-section volume under +120 deg roll,
    // and rounded shoulder dome caps are generated cleanly while keeping 6384 arm vertices.
    {
        iron::MeshRenderer rigRenderer;
        Hands rigHands(rigRenderer);
        std::array<hand::ArmPose,2> rigArms{};
        XrPlayer testRig=rig;
        testRig.arms=&rigArms;
        testRig.space=avp::identity;
        testRig.head=avp::translation(0.f,1.66f,0.f);
        auto solvePair=[&](float rollRad){
            for(int h=0;h<2;++h){
                hand::Input inp;
                auto q=hand::axisAngle({0.f,0.f,-1.f},h==0?rollRad:0.f);
                inp.grip=hand::Pose{{h?.18f:-.19f,1.45f,-.42f},q};
                inp.aim=inp.grip;
                inp.squeeze=.6f;
                rigArms[h]=hand::solve(skeleton(),hand::Side(h),inp,{0.f,1.66f,0.f},0.f);
            }
            rigHands.update(testRig);
        };
        solvePair(0.f);
        if(rigHands.vertices()!=6384)throw std::runtime_error("Hands DQS altered arm vertex count");
        if(rigHands.shoulderCapVertices()<200)throw std::runtime_error("Missing rounded shoulder dome caps");
        Vec3 el0=rigArms[0].bones[hand::Forearm].pose.p;
        Vec3 wr0=rigArms[0].bones[hand::Wrist].pose.p;
        Vec3 ax0=iron::unit(wr0-el0);
        std::vector<size_t> wristBand;
        float rSum0=0.f;
        const auto& pv0=rigHands.posedVertices();
        for(size_t i=0;i<pv0.size();++i){
            Vec3 d=pv0[i].position-wr0;
            float along=iron::dot(d,ax0);
            if(along>-.055f&&along<-.008f&&iron::length(d)<.075f){
                float rad=iron::length(d-ax0*along);
                if(rad>.015f&&rad<.055f){
                    wristBand.push_back(i);
                    rSum0+=rad;
                }
            }
        }
        if(wristBand.size()<20)throw std::runtime_error("Failed to sample wrist cross-section");
        float twist0=rigArms[0].forearmTwistRad;
        float meanR0=rSum0/float(wristBand.size());

        // Test extreme pronation/supination (+120 deg and -120 deg from grip) —
        // swing-twist must track the roll delta AND DQS must preserve >=85% cross-section radius.
        for(float deg:{120.f,-120.f}){
            solvePair(deg*(iron::pi/180.f));
            float deltaTwist=iron::wrap(rigArms[0].forearmTwistRad-twist0);
            if(std::abs(deltaTwist)<1.0f)
                throw std::runtime_error("Swing-twist failed to track forearm pronation/supination");
            Vec3 el1=rigArms[0].bones[hand::Forearm].pose.p;
            Vec3 wr1=rigArms[0].bones[hand::Wrist].pose.p;
            Vec3 ax1=iron::unit(wr1-el1);
            float rSum1=0.f;
            const auto& pv1=rigHands.posedVertices();
            for(size_t i:wristBand){
                Vec3 d=pv1[i].position-wr1;
                float along=iron::dot(d,ax1);
                rSum1+=iron::length(d-ax1*along);
            }
            float meanR1=rSum1/float(wristBand.size());
            if(meanR1<meanR0*.85f)
                throw std::runtime_error("Wrist cross-section collapsed under +/-120 deg roll");
        }
    }

    arms[0]={};
    rig.leftValid=false;
    scene.update(sim,rig,0,false,.01f);
    if(scene.armVertices()!=3192)throw std::runtime_error("Lost hand remained visible");
    return 0;
}
}
}
int main(int argc,char** argv){
    try{
        std::string_view mode="--xr";
        bool hasMode=false;
        std::string_view rootOverride;
        std::string_view dataOverride;
        for(int i=1;i<argc;++i){
            std::string_view arg=argv[i];
            if(arg=="--root"&&i+1<argc){
                rootOverride=argv[++i];
            }else if(arg=="--data"&&i+1<argc){
                dataOverride=argv[++i];
            }else if(!hasMode){
                mode=arg;
                hasMode=true;
            }else{
                throw std::runtime_error("Usage: vhunt [--xr | --probe-xr | --test | --check-runtime] [--root DIR] [--data DIR]");
            }
        }
        reserve::initRuntimePaths(argc>0?argv[0]:"",rootOverride,dataOverride);
#ifdef __ANDROID__
        if(rootOverride.empty()){
            if(const char* internal=SDL_AndroidGetInternalStoragePath();internal&&*internal){
                std::string base(internal);
                reserve::setRuntimePaths(base+"/assets",dataOverride.empty()?base+"/data":std::string{});
            }
        }
#endif
        if(mode=="--test"){
            reserve::checkEquipment();
            if(!reserve::testFirearms())return 1;
            if(!reserve::testVrMenu())return 1;
            if(!reserve::testWardrobe())return 1;
            if(!reserve::testLodge())return 1;
            if(!reserve::testFieldMap())return 1;
            if(!reserve::testBinoculars())return 1;
            if(!reserve::testSaveGame())return 1;
            reserve::testHuntingLure();
            vhunt::checkHabitat();
            if(reserve::testHeadset()||reserve::testSound())return 1;
            return reserve::testSimulation();
        }
        if(mode=="--check-runtime")return reserve::testRender();
        if(mode=="--xr")return reserve::run(0);
        if(mode=="--probe-xr")return reserve::run(120);
        throw std::runtime_error("Usage: vhunt [--xr | --probe-xr | --test | --check-runtime] [--root DIR] [--data DIR]");
    }catch(const std::exception& e){
#ifdef __ANDROID__
        __android_log_print(ANDROID_LOG_ERROR,"AlderBeck","%s",e.what());
#endif
        std::cerr<<"Alder Beck: "<<e.what()<<"\n";
        return 1;
    }
}
