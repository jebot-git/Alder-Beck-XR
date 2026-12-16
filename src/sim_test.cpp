#include "simulation.hpp"
#include "atmosphere.hpp"
#include "save_game.hpp"
#include "habitat/habitat.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include <stdexcept>

namespace reserve {
namespace {
constexpr Vec3 distantObserver{3000,10,3000};
constexpr float step=.1f;

void require(bool condition,const char* message) {
    if(!condition)throw std::runtime_error(message);
}
Vec3 ground(float x,float z) {
    return {x,vhunt::groundHeight(x,z),z};
}
Sim single(int species,Vec3 pos) {
    Sim sim(6401);
    auto it=std::find_if(sim.animals.begin(),sim.animals.end(),[&](const Animal& a){return a.species==species;});
    Animal a=*it;
    a.p=a.goal=pos;a.state=a.intent=Idle;a.time=a.pause=a.thirst=a.hunger=0;
    a.forage=a.nativeForage=species==2?ground(-16,-20):species==3?ground(-6,-2):ground(-4,-11);
    a.home=a.nativeHome=species==3?ground(-8,-5):ground(-23,-21);
    a.group=a.natalGroup=1;a.nerve=1;a.waterOffset=0;
    sim.animals={a};
    sim.marks.clear();
    return sim;
}
void quietTick(Sim& sim) {
    sim.tick(step,distantObserver,false,true);
    for(const Animal& a:sim.animals)require(vhunt::animalWalkable(a.p.x,a.p.z,a.species),"Animal entered an obstacle or impassable water");
}
void testNeeds() {
    for(int s=0;s<4;++s) {
        auto sim=single(s,ground(-3,-8));
        auto& a=sim.animals.front();
        sim.hour=12;a.hunger=.2f;
        for(int i=0;i<1000 && a.state!=Rest;++i)quietTick(sim);
        require(a.state==Rest && planar(a.p,a.home)<.1f,"Failed to bed at home during daytime rest period");
        sim.hour=(s==2?22.f:18.f);a.hunger=.85f;
        for(int i=0;i<1000 && a.state!=Feed;++i)quietTick(sim);
        require(a.state==Feed,"Failed to reach a feeding patch in active period");
        Vec3 patch=s==2?ground(-16,-20):s==3?ground(-6,-2):ground(-4,-11);
        require(std::abs(a.p.x-patch.x)<=11.1f && std::abs(a.p.z-patch.z)<=11.1f,"Feeding outside species habitat");
        float before=a.hunger;quietTick(sim);
        require(a.hunger<before,"Forage did not relieve hunger");
    }
}
void testBankTrip() {
    // The eastern side is separated from the drinking site by a stream.
    // Reaching the western bank requires a detour through the northern ford.
    auto sim=single(1,ground(28,-12));
    auto& a=sim.animals.front();
    a.thirst=1;
    float north=a.p.z;
    for(int i=0;i<2000 && a.state!=Drink;++i) {
        quietTick(sim);north=std::min(north,a.p.z);
        require(a.state!=Feed && a.state!=Rest,"Travel changed into an unrelated activity");
    }
    require(a.state==Drink && planar(a.p,vhunt::waterBank(a.p.z))<.2f,"Failed to reach western water bank");
    require(north<-30,"Animal bypassed the ford");
    float before=a.thirst;quietTick(sim);
    require(a.thirst<before,"Bank visit did not relieve thirst");
    require(!sim.marks.empty(),"Walking failed to leave tracks");
}
void testPerception() {
    auto sim=single(0,ground(-3,-8));
    auto& a=sim.animals.front();
    auto observer=ground(-3,-1);observer.y+=1.55f;
    a.pause=10;a.yaw=iron::pi;
    sim.tick(step,observer,false,false);
    require(a.state==Idle,"An uncertain sighting must take time to identify");
    for(int i=0;i<5 && a.state!=Alert;++i)sim.tick(step,observer,false,false);
    require(a.state==Alert,"Visible distant observer failed to elicit alert");
    observer=a.p+Vec3{1.f,1.55f,0};
    float before=planar(a.p,observer);
    for(int i=0;i<24;++i)sim.tick(step,observer,true,false);
    require(a.state==Run && planar(a.p,observer)>before+2,"Close observer failed to cause flight");
}
void testInjury() {
    auto sim=single(0,ground(-3,-8));
    auto& a=sim.animals.front();
    a.vitality=.03f;
    // Start the synthetic contact inside the game's abstract collision volume.
    sim.shots.push_back({a.p+Vec3{0,.65f,0},{0,0,0}});
    quietTick(sim);
    require(a.state==Hurt && a.bleed>0 && sim.shots.empty(),"Contact did not trigger a hurt reaction");
    for(int i=0;i<350 && a.state!=Fall;++i)quietTick(sim);
    require(a.state==Fall,"Persistent injury did not finish its game-state transition");
    auto first=std::find_if(sim.marks.begin(),sim.marks.end(),[](const Mark& m){return m.blood;});
    require(first!=sim.marks.end(),"Missing blood sign");
    bool trail=std::any_of(first,sim.marks.end(),[&](const Mark& m){return m.blood && planar(first->p,m.p)>1;});
    require(trail,"Injury failed to leave a moving trail");
    require(sim.interact(a.p),"New recovery failed to signal an interaction");
    sim.marks.clear();require(!sim.interact(a.p),"Recovered animal retained interaction");
    require(a.recovered && sim.recoveries==1,"Recovery must be counted once");
}
void testClotting() {
    auto sim=single(2,ground(-3,-8));
    auto& a=sim.animals[0];a.vitality=.98f;
    sim.shots.push_back({a.p+Vec3{0,.4f,0},{}});
    quietTick(sim);
    float low=a.circulation;
    for(int i=0;i<1200;++i){quietTick(sim);low=std::min(low,a.circulation);}
    require(a.state!=Fall && a.bleed==0 && a.clot>.1f && a.circulation>low+.025f,
            "A mild injury failed to clot and stabilize");
}
void testWindAndWeather() {
    auto scent=[](bool inPlume){
        auto sim=single(2,ground(-10,-8));sim.hour=1;
        auto& a=sim.animals[0];a.pause=12;
        auto wind=sim.weather.wind;
        auto dir=wind*(1/iron::length(wind));
        Vec3 observer=a.p+dir*(inPlume?-15.f:15.f);
        observer.y=vhunt::groundHeight(observer.x,observer.z)+.75f;
        for(int i=0;i<12;++i)sim.tick(step,observer,false,true);
        return a.suspicion;
    };
    require(scent(true)>scent(false)+.45f,"Wind direction failed to carry scent");
    auto sight=[](float hour,float front) {
        auto sim=single(0,ground(-8,-15));sim.hour=hour;sim.weather.elapsed=front;
        sim.weather.advance(0,hour);
        Vec3 wind=sim.weather.wind;
        auto dir=wind*(1/iron::length(wind));
        auto& a=sim.animals[0];a.pause=10;a.yaw=std::atan2(-dir.x,-dir.z);
        Vec3 observer=a.p+dir*52.f;
        observer.y=vhunt::groundHeight(observer.x,observer.z)+1.6f;
        for(int i=0;i<8;++i)sim.tick(step,observer,false,false);
        return a.suspicion;
    };
    float clearDay=sight(12,0);
    require(clearDay>sight(1,0)+.20f && clearDay>sight(12,162)+.20f,
            "Darkness or a passing weather front failed to reduce visibility");
    auto erosion=[](float front){
        Sim sim(6401);sim.animals.clear();sim.marks.clear();sim.weather.elapsed=front;
        sim.marks.push_back({{},0,0,1,false});
        for(int i=0;i<30;++i)quietTick(sim);
        return sim.marks.front().weathering;
    };
    require(erosion(162)>erosion(0)*1.5f,"Rain failed to weather field sign");
}
void testHearingAndHerd() {
    // At night a crouched observer behind the animals is both out of sight
    // and downwind. One animal can hear movement while the second receives
    // only its companion's alarm.
    auto hearing=[](bool moving) {
        auto sim=single(3,ground(-3,-8));auto& a=sim.animals[0];
        sim.hour=1;a.pause=8;
        Vec3 wind=sim.weather.wind;
        auto dir=wind*(1/iron::length(wind));
        a.yaw=std::atan2(dir.x,dir.z);
        Vec3 observer=a.p+dir*6.5f;
        observer.y=vhunt::groundHeight(observer.x,observer.z)+.6f;
        for(int i=0;i<4;++i)sim.tick(step,observer,moving,false);
        return a.suspicion;
    };
    require(hearing(true)>hearing(false)+.15f,"Footsteps failed to carry in darkness");
    auto sim=single(1,ground(-3,-8));
    auto mate=sim.animals[0];mate.p=ground(-14,-8);mate.pause=6;
    sim.animals.push_back(mate);
    auto observer=ground(-2,-8)+Vec3{0,1.55f,0};
    for(int i=0;i<16;++i)sim.tick(step,observer,true,false);
    require(sim.animals[1].alarm>0 || sim.animals[1].state==Run,"Flight failed to alert nearby family");
}

void testRegionalRanges() {
    Sim sim(6401);
    int east=0, west=0, north=0, south=0;
    for(const auto& a:sim.animals) {
        east+=a.forage.x>80;west+=a.forage.x<-80;
        north+=a.forage.z<-150;south+=a.forage.z>150;
        require(vhunt::walkable(a.home.x,a.home.z) && vhunt::walkable(a.p.x,a.p.z),
                "A regional home or spawn lies in an obstacle");
        require(planar(a.forage,a.home)<45,"Animal assigned a remote feeding home");
    }
    require(east>=4 && west>=4 && north>=2 && south>=2,"Regional wildlife distribution is incomplete");
    // Make a far range visit its own meadow without returning to the start.
    Animal a=sim.animals.back();a.home=a.p;a.pause=0;a.hunger=1;a.thirst=0;
    sim.animals={a};sim.hour=19.5f;
    for(int i=0;i<700 && sim.animals[0].state!=Feed;++i)quietTick(sim);
    require(sim.animals[0].state==Feed && planar(sim.animals[0].p,a.forage)<12,
            "Distant animal returned to the starting meadow");
}
void testDensityAndSpacing() {
    std::array<int,4> populations{};
    constexpr float bodyRadius[6]={.95f,.84f,.78f,.30f,.42f,1.12f};
    constexpr unsigned seeds[]={6401,2561,17,193};
    for(size_t run=0;run<populations.size();++run) {
        Sim sim(seeds[run]);
        populations[run]=int(sim.animals.size());
        int close=0;bool outer[4]{};
        for(const auto& a:sim.animals){
            close+=planar(a.p,{0,0,12})<45;
            if(std::abs(a.nativeForage.x)>480 && std::abs(a.nativeForage.z)>480)
                outer[(a.nativeForage.x<0)*2+(a.nativeForage.z<0)]=true;
        }
        require(close==1,"Entry clearing must offer a solitary encounter");
        require(std::all_of(std::begin(outer),std::end(outer),[](bool present){return present;}),
                "An outer quadrant lacks a home range");
        for(int i=0;i<4320;++i) {
            sim.tick(.5f,distantObserver,false,true);
            for(size_t j=0;j<sim.animals.size();++j) {
                const auto& a=sim.animals[j];
                require(vhunt::animalWalkable(a.p.x,a.p.z,a.species),"Animal crossed blocked ground over a full day");
                for(size_t k=0;k<j;++k) {
                    const auto& b=sim.animals[k];
                    float gap=bodyRadius[a.species]+bodyRadius[b.species];
                    require(planar(a.p,b.p)+.0001f>=gap,"Live animals overlapped over a full day");
                }
            }
        }
        require(sim.yearDay==273,"Calendar failed to advance at midnight");
    }
    auto [low,high]=std::minmax_element(populations.begin(),populations.end());
    require(*high-*low>=4,"Every session has the same density");
}
void testSeasonalGroups() {
    Sim sim(6401,200);
    auto visitors=[&](int species,int hostSpecies) {
        int n=0;
        for(const auto& a:sim.animals)if(a.species==species && a.group && a.group!=a.natalGroup) {
            require(std::any_of(sim.animals.begin(),sim.animals.end(),[&](const Animal& b){
                return b.species==hostSpecies && b.natalGroup==a.group;
            }),"Seasonal guest assigned to an inappropriate family");
            ++n;
        }
        return n;
    };
    std::vector<Vec3> positions;
    for(const auto& a:sim.animals)positions.push_back(a.p);
    sim.setDay(275);
    require(visitors(0,1)>0 && visitors(2,2)==0,"Autumn deer association failed");
    sim.setDay(350);
    require(visitors(0,1)==0 && visitors(2,2)>0,"Winter sounder association failed");
    sim.setDay(150);
    require(std::any_of(sim.animals.begin(),sim.animals.end(),[](const Animal& a){
        return a.isolatesInSpring && a.group==0 && planar(a.home,a.nativeHome)>10;
    }),"Calving-season dispersal failed");
    sim.setDay(200);
    for(size_t i=0;i<positions.size();++i) {
        const auto& a=sim.animals[i];
        require(a.group==a.natalGroup && planar(a.forage,a.nativeForage)<.001f,
                "Visitor failed to restore its natal range");
        require(planar(a.p,positions[i])<.001f,"Calendar transition teleported an animal");
    }
}

void testModelContact() {
    auto sim=single(1,ground(-3,-8));
    auto& a=sim.animals[0];
    a.yaw=iron::pi/2;a.pause=2;
    Vec3 start=a.p+Vec3{.1f,.6f,.2f};
    sim.modelContact=[](const Animal&,Vec3,Vec3)->std::optional<float>{return std::nullopt;};
    sim.shots.push_back({start,{}});
    quietTick(sim);
    require(!sim.shots.empty() && a.bleed==0,"Rejected mesh contact fell through to broad collision");
    sim.shots.clear();
    sim.modelContact=[](const Animal&,Vec3,Vec3)->std::optional<float>{return 0.f;};
    sim.shots.push_back({start,{}});
    quietTick(sim);
    require(a.bleed>0 && iron::length(a.wound-Vec3{-.2f,.6f,.1f})<.001f,"Mesh contact failed to store a local wound");
}
void testTreeOcclusion() {
    // The pair of birches beside the starting meadow includes a trunk at -7,8.
    Vec3 start=ground(-8.1f,8)+Vec3{0,.42f,0};
    auto sim=single(2,ground(-6.1f,8));
    sim.shots.push_back({start,{22,0,0}});
    quietTick(sim);
    require(sim.shots.empty() && sim.animals[0].bleed==0,"A tree failed to stop a segment before the animal");
}
void testTerrainOcclusion() {
    // Find a short ground ridge entirely within one deliberately coarse update.
    // Both endpoints are above ground, so endpoint-only collision cannot pass.
    for(int z=-32;z<30;z+=2)for(int x=-15;x<10;++x) {
        Vec3 start=ground(x,z)+Vec3{0,.17f,0}, end=ground(x+9,z)+Vec3{0,.22f,0};
        if(!vhunt::walkable(end.x,end.z))continue;
        bool ridge=false;
        for(int i=1;i<17;++i) {
            Vec3 p=start+(end-start)*(i/18.f);
            if(vhunt::groundHeight(p.x,p.z)>p.y+.09f)ridge=true;
        }
        if(!ridge)continue;
        auto sim=single(3,ground(end.x,end.z));
        constexpr float dt=.22f;
        sim.weather.wind={};sim.weather.rain=0;
        sim.modelContact=[](const Animal&,Vec3,Vec3)->std::optional<float>{return .99f;};
        sim.shots.push_back({start,(end-start)*(1/dt)+Vec3{0,2.2f,0}});
        sim.tick(dt,distantObserver,false,true);
        require(sim.shots.empty() && sim.animals[0].bleed==0,"Terrain ridge failed to occlude an animal");
        return;
    }
    throw std::runtime_error("No terrain ridge fixture found");
}
void testBallisticsProfiles() {
    Sim sim(6401);
    sim.animals.clear();
    sim.weather.wind = {};
    sim.weather.rain = 0;

    // .303 British 180gr SP & 174gr FMJ & 150gr Spitzer
    sim.fireBallistic({0, 10, 0}, {0, 0, -1}, AmmoType::Rifle303SP180, 1);
    require(sim.shots.size() == 1, ".303 British should spawn 1 projectile");
    auto rifleShot = sim.shots.back();
    require(iron::length(rifleShot.v) > 730.f && rifleShot.penetrationCm >= 45.f,
            ".303 SP muzzle velocity or penetration out of range");
    float dist = 0.f;
    while (dist < 100.f && rifleShot.age < 1.f) {
        advanceShot(rifleShot, sim.weather, 1.f / 90.f);
        rifleShot.age += 1.f / 90.f;
        dist = -rifleShot.p.z;
    }
    float drop100m = 10.f - rifleShot.p.y;
    require(drop100m > 0.04f && drop100m < 0.25f, "Unrealistic .303 drop at 100m");

    // Verify all 9 ammo types have distinct realistic profiles (e.g. Subsonic quiet vs Spitzer fast vs FMJ deep pen)
    require(ballisticSpec(AmmoType::Rifle303Spitzer150).muzzleSpeed > 800.f, "150gr Spitzer should exceed 800 m/s");
    require(ballisticSpec(AmmoType::Rifle303FMJ174).penetrationCm > ballisticSpec(AmmoType::Rifle303SP180).penetrationCm,
            "FMJ should penetrate deeper than expanding Soft-Point");
    require(ballisticSpec(AmmoType::Rifle3030Sub).noiseRadius < 75.f &&
            ballisticSpec(AmmoType::Rifle3030Sub).muzzleSpeed < 340.f,
            ".30-30 Subsonic should be quiet and subsonic");
    require(ballisticSpec(AmmoType::Rifle3030SP170).penetrationCm > ballisticSpec(AmmoType::Rifle3030FN150).penetrationCm,
            "170gr SP should penetrate deeper than 150gr FN");

    // 12ga 00 Buckshot: 9 pellets with angular cone spread
    sim.shots.clear();
    sim.fireBallistic({0, 10, 0}, {0, 0, -1}, AmmoType::ShotgunBuck00, 2);
    require(sim.shots.size() == 9, "12ga 00 Buckshot should spawn 9 pellets");
    float maxSpread = 0.f;
    for (const auto& s : sim.shots) {
        Vec3 u = s.v * (1.f / iron::length(s.v));
        maxSpread = std::max(maxSpread, std::hypot(u.x, u.y));
    }
    require(maxSpread > 0.004f && maxSpread < 0.06f, "00 Buckshot pattern spread out of range");

    // 12ga #4 Birdshot: 18 pellets, faster drag deceleration than .303
    sim.shots.clear();
    sim.fireBallistic({0, 10, 0}, {0, 0, -1}, AmmoType::ShotgunBird4, 2);
    require(sim.shots.size() == 18, "12ga #4 Birdshot should spawn 18 pellets");
    auto bird = sim.shots.front();
    float v0 = iron::length(bird.v);
    for (int i = 0; i < 15; ++i) advanceShot(bird, sim.weather, 1.f / 90.f);
    require(iron::length(bird.v) < v0 * 0.72f, "Birdshot should shed velocity quickly over distance");

    // Caliber-scaled gunshot spook radius (> 100m)
    auto spookSim = single(0, ground(-3, -8));
    auto& stag = spookSim.animals[0];
    stag.pause = 20;
    Vec3 shooter = stag.p + Vec3{0, 1.6f, 120.f};
    spookSim.fireBallistic(shooter, {0, 0, -1}, AmmoType::Rifle303, 1);
    spookSim.shots.clear(); // test acoustic spook only
    spookSim.tick(step, shooter, false, true);
    require(stag.fear > 0.f, "Centerfire rifle report failed to spook stag at 120m");
}

void testAnatomyOrgans() {
    // 1. Direct Brain CNS hit -> instant drop (Fall, zero flee)
    {
        MeshHit mh;
        mh.localEntry = {-0.10f, 1.23f, -0.47f};
        mh.localExit = {0.10f, 1.23f, -0.47f};
        mh.localDir = {1.f, 0.f, 0.f};
        mh.bodyChordM = 0.20f;
        mh.pose = fallbackAnatomyPose(0, Idle, 0.f);
        TerminalResult res = evaluateImpact(0, mh, {740.f, 11.3f, 58.f, 1.1f, 0.85f});
        require(res.instantKill && res.primaryOrgan == Organ::Brain && res.exited,
                "Rifle brain shot failed to register instant CNS kill");
    }

    // 2. Stag antler graze -> zero biological damage
    {
        auto sim = single(0, ground(-3, -8));
        auto& stag = sim.animals[0];
        stag.yaw = 0.f;
        stag.state = Idle;
        stag.vitality = 0.10f;
        Vec3 start = stag.p + Vec3{-0.8f, 1.60f, -0.20f};
        sim.fireBallistic(start, {1.f, 0.f, 0.f}, AmmoType::Rifle303, 1);
        sim.tick(1.f / 90.f, distantObserver, false, true);
        require(stag.bleed == 0.f && stag.trauma == 0.f && stag.health == 1.f && stag.state != Fall,
                "Grazing stag antlers wrongly injured or killed the animal");
        require(!sim.impacts.empty() && sim.impacts.back().antler,
                "Stag antler graze failed to emit antler impact event");
    }

    // 3. Broadside .30-30 170gr SP through stag heart -> arterial blood, exit wound, fast lethal bleed
    {
        auto sim = single(0, ground(-3, -8));
        auto& stag = sim.animals[0];
        stag.yaw = 0.f;
        stag.state = Idle;
        stag.vitality = 0.85f;
        Vec3 start = stag.p + Vec3{-1.2f, 0.68f, -0.10f};
        sim.fireBallistic(start, {1.f, 0.f, 0.f}, AmmoType::Rifle3030SP170, 0);
        sim.tick(1.f / 90.f, distantObserver, false, true);
        require(stag.hitSummary.heartHit && stag.hitSummary.exited && stag.bloodKind == BloodKind::HeavyArterial,
                "Broadside heart shot failed to register heart/exit/arterial blood");
        require(stag.woundCount == 2, "Pass-through heart shot should record entry and exit wounds");
        for (int i = 0; i < 120 && stag.state != Fall; ++i) quietTick(sim);
        require(stag.state == Fall, "Heart shot failed to kill stag rapidly");
    }

    // 4. Broadside .303 through doe double lungs -> frothy lung blood, breath collapse, lethal
    {
        auto sim = single(1, ground(-3, -8));
        auto& doe = sim.animals[0];
        doe.yaw = 0.f;
        doe.state = Idle;
        doe.vitality = 0.80f;
        Vec3 start = doe.p + Vec3{-1.2f, 0.77f, 0.01f};
        sim.fireBallistic(start, {1.f, 0.f, 0.f}, AmmoType::Rifle303, 1);
        sim.tick(1.f / 90.f, distantObserver, false, true);
        require(doe.hitSummary.doubleLung && doe.bloodKind == BloodKind::FrothyLung && doe.breath < 0.45f,
                "Double-lung shot failed to register frothy blood and breath collapse");
        bool hasFrothyMark = std::any_of(sim.marks.begin(), sim.marks.end(), [](const Mark& m) {
            return m.blood && m.bloodKind == BloodKind::FrothyLung;
        });
        require(hasFrothyMark, "Double-lung shot failed to spawn frothy lung blood sign");
        for (int i = 0; i < 200 && doe.state != Fall; ++i) quietTick(sim);
        require(doe.state == Fall, "Double-lung shot failed to drop doe");
    }

    // 5. Boar shoulder penetration: #4 birdshot stops short vs 12ga slug punches into vitals
    {
        MeshHit boarShoulder;
        boarShoulder.localEntry = {-0.24f, 0.46f, -0.14f};
        boarShoulder.localExit = {0.24f, 0.46f, -0.14f};
        boarShoulder.localDir = {1.f, 0.f, 0.f};
        boarShoulder.bodyChordM = 0.48f;
        boarShoulder.pose = fallbackAnatomyPose(2, Idle, 0.f);

        const auto& bird = ballisticSpec(AmmoType::ShotgunBird4);
        TerminalResult birdRes = evaluateImpact(2, boarShoulder, {280.f, bird.massGrams, 5.f, 0.35f, 0.85f});
        require(!birdRes.heartHit && !birdRes.leftLungHit && !birdRes.rightLungHit && !birdRes.exited,
                "Low-penetration #4 birdshot wrongly penetrated boar shoulder into vitals");

        const auto& slug = ballisticSpec(AmmoType::ShotgunSlug);
        TerminalResult slugRes = evaluateImpact(2, boarShoulder, {450.f, slug.massGrams, 48.f, 1.35f, 0.85f});
        require(slugRes.boneHit && slugRes.limbBroken && (slugRes.heartHit || slugRes.leftLungHit || slugRes.rightLungHit),
                "12ga rifled slug failed to penetrate boar shoulder into thorax vitals");
    }

    // 6. Small game (rabbit): species-scaled stain radius & #4 birdshot lethality
    {
        require(woundStainRadius(3, 1.0f) < 0.05f && woundStainRadius(0, 1.0f) > woundStainRadius(3, 1.0f) * 2.f,
                "Wound stain radius not properly scaled for rabbit vs stag");
        MeshHit rabbitChest;
        rabbitChest.localEntry = {-0.07f, 0.125f, -0.02f};
        rabbitChest.localExit = {0.07f, 0.125f, -0.02f};
        rabbitChest.localDir = {1.f, 0.f, 0.f};
        rabbitChest.bodyChordM = 0.14f;
        rabbitChest.pose = fallbackAnatomyPose(3, Idle, 0.f);
        TerminalResult res = evaluateImpact(3, rabbitChest, {320.f, 0.85f, 7.f, 0.35f, 0.6f});
        require(res.heartHit || res.leftLungHit || res.rightLungHit,
                "#4 birdshot failed to reach rabbit chest vitals");
    }

    // 7. Pose tracking: feeding stag lowers brain to ground level
    {
        MeshHit feedHead;
        feedHead.localEntry = {-0.10f, 0.41f, -0.57f};
        feedHead.localExit = {0.10f, 0.41f, -0.57f};
        feedHead.localDir = {1.f, 0.f, 0.f};
        feedHead.bodyChordM = 0.20f;
        feedHead.pose = fallbackAnatomyPose(0, Feed, 0.5f);
        TerminalResult lowRes = evaluateImpact(0, feedHead, {740.f, 11.3f, 58.f, 1.1f, 0.5f});
        require(lowRes.instantKill && lowRes.primaryOrgan == Organ::Brain,
                "Feeding pose failed to track stag brain to grazing height");
    }

    // 8. Multi-wound ring buffer stays bounded under close-range 00 buckshot blast
    {
        auto sim = single(0, ground(-3, -8));
        auto& stag = sim.animals[0];
        stag.yaw = 0.f;
        stag.state = Idle;
        stag.vitality = 0.8f;
        Vec3 start = stag.p + Vec3{-1.0f, 0.78f, 0.05f};
        sim.fireBallistic(start, {1.f, 0.f, 0.f}, AmmoType::ShotgunBuck00, 2);
        sim.tick(1.f / 90.f, distantObserver, false, true);
        require(stag.woundCount >= 2 && stag.woundCount <= Animal::maxWounds,
                "Multi-pellet buckshot blast failed multi-wound ring buffer check");
    }
}

void testStaticTimeAndWeather() {
    Sim sim(6401);
    sim.animals.clear();
    sim.autoTime = false;
    sim.autoWeather = false;
    sim.hour = 9.5f;
    sim.weather.elapsed = 0.f;
    sim.weather.advance(0.f, sim.hour);
    float initDaylight = sim.weather.daylight;
    float initCloud = sim.weather.cloud;
    for (int i = 0; i < 1800; ++i) {
        sim.tick(step, distantObserver, 0.f, Stance::Standing);
    }
    require(std::abs(sim.hour - 9.5f) < 1e-5f, "Time drifted while autoTime=false");
    require(sim.weather.elapsed == 0.f && sim.weather.rain == 0.f && sim.weather.fog == 0.f,
            "Weather front switched or left permanent haze while autoWeather=false on Fair front");
    iron::MeshFrame frame{};
    lighting(frame, sim.weather);
    require(frame.fogDensity == 0.f, "Clear Fair weather retained non-zero renderer fogDensity");
    require(std::abs(sim.weather.daylight - initDaylight) < 1e-4f &&
            std::abs(sim.weather.cloud - initCloud) < 1e-4f,
            "Daylight or cloud cover changed while frozen");
    require(sim.weather.gustClock > 100.f, "Static weather failed to advance gentle gust clock");
}

void testWeaponZeroing() {
    struct ZeroCase {
        WeaponKind kind;
        AmmoType ammo;
    };
    constexpr ZeroCase cases[] = {
        {WeaponKind::LeverRifle, AmmoType::Rifle3030FN150},
        {WeaponKind::BoltRifle,  AmmoType::Rifle303SP180},
        {WeaponKind::PumpShotgun, AmmoType::ShotgunSlug},
    };
    Weather calm{};
    calm.wind = {};
    calm.rain = 0.f;
    for (const auto& tc : cases) {
        const float rangeM = zeroRangeMeters(tc.kind);
        const float hob = sightHeightOverBore(tc.kind);
        const float elev = zeroElevationRad(tc.kind);
        const auto& spec = ballisticSpec(tc.ammo);
        constexpr float sightY = 10.f;

        Shot s{};
        s.p = {0.f, sightY - hob, 0.f};
        s.origin = s.p;
        s.v = Vec3{0.f, std::sin(elev), -std::cos(elev)} * spec.muzzleSpeed;
        s.profile = int(tc.kind);
        s.ammo = tc.ammo;
        s.muzzleSpeed = spec.muzzleSpeed;
        s.drag = spec.drag;
        s.massGrams = spec.massGrams;
        s.penetrationCm = spec.penetrationCm;
        s.woundRadius = spec.woundRadius;

        constexpr float dt = 1.f / 90.f;
        Vec3 prev = s.p;
        bool crossed = false;
        for (int i = 0; i < 360; ++i) {
            prev = s.p;
            advanceShot(s, calm, dt);
            if (-s.p.z >= rangeM) {
                float frac = (rangeM - (-prev.z)) / std::max(1e-6f, (-s.p.z) - (-prev.z));
                Vec3 hit = prev + (s.p - prev) * std::clamp(frac, 0.f, 1.f);
                float dy = std::abs(hit.y - sightY);
                float dx = std::abs(hit.x);
                require(dy < 0.025f && dx < 0.005f,
                        "Zeroed iron-sight trajectory missed point of aim at zero range");
                crossed = true;
                break;
            }
        }
        require(crossed, "Zeroing test projectile never reached zero range");
    }
}

void testBrushFootstepsAndStartle() {
    // Place stag 22m away in darkness downwind so ONLY brisk brush/twig footsteps can reach it.
    auto runBrushWalk = [](Stance stance, float speed, int ticks, int& totalEvents, int& twigSnaps, float& maxIntensity, float& minSnapGapSec) {
        auto sim = single(0, ground(-7, -14));
        sim.hour = 1.f;
        sim.weather.elapsed = 0.f;
        sim.weather.rain = 0.f;
        sim.weather.advance(0.f, 1.f);
        auto& stag = sim.animals[0];
        stag.pause = 60.f;
        // Player walks near birch trunks & a dry broken twig at (-7.5, 8) (22m from stag)
        Vec3 walkPos = ground(-7.5f, 8.f);
        sim.marks.push_back({walkPos, 0.f, 5.f, 0, false, 0.f, BloodKind::LightFlesh, SignKind::BrokenTwig, false, 1.f});
        Vec3 eye = walkPos + Vec3{0.f, stance == Stance::Prone ? .45f : stance == Stance::Crouching ? 1.0f : 1.6f, 0.f};
        stag.yaw = 0.f; // facing -Z, away from player at +Z
        totalEvents = twigSnaps = 0;
        maxIntensity = 0.f;
        minSnapGapSec = 999.f;
        float lastSnapTime = -999.f;
        float maxSuspicion = 0.f;
        for (int i = 0; i < ticks; ++i) {
            sim.tick(step, eye, speed, stance);
            maxSuspicion = std::max(maxSuspicion, stag.suspicion);
            totalEvents += int(sim.brushEvents.size());
            for (const auto& ev : sim.brushEvents) {
                if (ev.twigSnap) {
                    float tNow = i * step;
                    if (lastSnapTime >= 0.f) minSnapGapSec = std::min(minSnapGapSec, tNow - lastSnapTime);
                    lastSnapTime = tNow;
                    ++twigSnaps;
                }
                maxIntensity = std::max(maxIntensity, ev.intensity);
            }
        }
        return maxSuspicion;
    };
    int standEv = 0, standTwigs = 0, crouchEv = 0, crouchTwigs = 0, proneEv = 0, proneTwigs = 0;
    float standInt = 0.f, crouchInt = 0.f, proneInt = 0.f;
    float standGap = 999.f, crouchGap = 999.f, proneGap = 999.f;
    float standSusp = runBrushWalk(Stance::Standing, 2.4f, 350, standEv, standTwigs, standInt, standGap);
    float crouchSusp = runBrushWalk(Stance::Crouching, 1.05f, 120, crouchEv, crouchTwigs, crouchInt, crouchGap);
    float proneSusp = runBrushWalk(Stance::Prone, 0.45f, 120, proneEv, proneTwigs, proneInt, proneGap);
    require(standEv >= 40 && standTwigs >= 1 && standTwigs <= 9,
            "Woodland twig snaps should be rare and organic (not missing or spamming)");
    require(standGap >= 3.8f, "Twig snaps fired too rapidly/periodically (violated cooldown)");
    require(standInt > crouchInt + 0.25f && crouchInt > proneInt + 0.05f,
            "Brush step intensity did not scale Prone < Crouching < Standing");
    require(standSusp > crouchSusp + 0.15f && crouchSusp >= proneSusp,
            "Brisk woodland brush/twig noise failed to alert distant stag more than crouching/prone");
}

void testStanceStealth() {
    // Visual detection at ~34m in daylight: Prone < Crouching < Standing
    auto sightSuspicion = [](Stance stance, float eyeH) {
        auto sim = single(0, ground(-8, -22));
        sim.hour = 12.f;
        sim.weather.elapsed = 0.f;
        sim.weather.advance(0.f, 12.f);
        auto& stag = sim.animals[0];
        stag.pause = 20.f;
        stag.yaw = iron::pi; // facing +Z toward observer
        Vec3 obs = ground(-8, 12);
        obs.y += eyeH;
        for (int i = 0; i < 6; ++i) sim.tick(step, obs, 0.f, stance);
        return stag.suspicion;
    };
    float standSight = sightSuspicion(Stance::Standing, 1.6f);
    float crouchSight = sightSuspicion(Stance::Crouching, 1.05f);
    float proneSight = sightSuspicion(Stance::Prone, 0.45f);
    require(standSight > crouchSight + 0.10f && crouchSight > proneSight + 0.10f,
            "Visual stealth did not scale Prone < Crouching < Standing");

    // Auditory detection in darkness downwind at 14m: Prone crawl < Crouch < Stand
    auto hearSuspicion = [](Stance stance, float speed) {
        auto sim = single(3, ground(-3, -8));
        sim.hour = 1.f;
        auto& rabbit = sim.animals[0];
        rabbit.pause = 20.f;
        Vec3 wind = sim.weather.wind;
        Vec3 dir = wind * (1.f / iron::length(wind));
        rabbit.yaw = std::atan2(dir.x, dir.z); // facing away from observer
        Vec3 obs = rabbit.p + dir * 14.f;
        obs.y = vhunt::groundHeight(obs.x, obs.z) + 0.5f;
        for (int i = 0; i < 5; ++i) sim.tick(step, obs, speed, stance);
        return rabbit.suspicion;
    };
    float standHear = hearSuspicion(Stance::Standing, 2.4f);
    float crouchHear = hearSuspicion(Stance::Crouching, 1.05f);
    float proneHear = hearSuspicion(Stance::Prone, 0.45f);
    float stillHear = hearSuspicion(Stance::Prone, 0.f);
    require(standHear > crouchHear + 0.10f && crouchHear > proneHear + 0.05f && stillHear < 0.01f,
            "Auditory stealth did not scale Still < Prone < Crouching < Standing");
}

void testWildlifeSignsAndInspection() {
    auto sim = single(0, ground(-3, -8));
    auto& stag = sim.animals[0];
    stag.scatTimer = 0.05f;
    stag.twigCooldown = 0.f;
    stag.hunger = 0.85f;
    sim.hour = 12.f;

    // 1. Droppings during Idle/Feed
    quietTick(sim);
    bool hasDroppings = std::any_of(sim.marks.begin(), sim.marks.end(),
                                    [](const Mark& m) { return m.kind == SignKind::Droppings; });
    require(hasDroppings, "Animal failed to deposit droppings sign");

    // 2. Bedding sign on Rest
    stag.state = Rest;
    stag.beddedSign = false;
    quietTick(sim);
    bool hasBed = std::any_of(sim.marks.begin(), sim.marks.end(),
                              [](const Mark& m) { return m.kind == SignKind::Bed; });
    require(hasBed, "Resting animal failed to leave flattened bed sign");

    // 3. Broken twig + footprints on bolting into Run
    stag.state = Idle;
    stag.fear = 6.f;
    stag.threat = stag.p + Vec3{1.f, 0.f, 0.f};
    stag.twigCooldown = 0.f;
    for (int i = 0; i < 15; ++i) quietTick(sim);
    bool hasTwig = std::any_of(sim.marks.begin(), sim.marks.end(),
                               [](const Mark& m) { return m.kind == SignKind::BrokenTwig; });
    bool hasFoot = std::any_of(sim.marks.begin(), sim.marks.end(),
                               [](const Mark& m) { return m.kind == SignKind::Footprint; });
    require(hasTwig && hasFoot, "Bolting stag failed to leave broken twigs and footprints");

    // 4. Track inspection increments tracksInspected once per unique mark and fills lastSignInfo
    Vec3 dropPos{};
    for (const auto& m : sim.marks) if (m.kind == SignKind::Droppings) { dropPos = m.p; break; }
    sim.marks.erase(std::remove_if(sim.marks.begin(), sim.marks.end(),
                                   [&](const Mark& m) { return m.kind != SignKind::Droppings; }),
                    sim.marks.end());
    require(sim.interact(dropPos), "Interact failed on nearby droppings sign");
    require(sim.stats.tracksInspected == 1 && sim.lastSignInfo.valid &&
            sim.lastSignInfo.kind == SignKind::Droppings && sim.lastSignInfo.species == 0 &&
            sim.lastSignInfo.inspectSeq == 1 && planar(sim.lastSignInfo.worldPos, dropPos) < 0.01f,
            "Track inspection failed to record stats, worldPos or inspectSeq");
    // Re-inspecting same mark should not double-count tracksInspected, but MUST bump inspectSeq for 3D popup!
    require(sim.interact(dropPos) && sim.stats.tracksInspected == 1 && sim.lastSignInfo.inspectSeq == 2,
            "Re-inspecting track failed to preserve deduplicated count or bump inspectSeq");
}

void testSaveLoadAndStats() {
    auto sim = single(0, ground(-3, -8));
    sim.autoTime = false;
    sim.autoWeather = false;
    sim.hour = 14.25f;
    sim.yearDay = 280;
    sim.weather.elapsed = 0.f;
    sim.weather.advance(0.f, sim.hour);

    auto& stag = sim.animals[0];
    stag.yaw = 0.f;
    stag.state = Idle;
    stag.vitality = 0.5f;

    // 1. Close 00 Buckshot blast (9 pellets) counts as 1 shot fired & 1 shot hit (<= 100% accuracy)
    Vec3 shooter = stag.p + Vec3{-1.0f, 0.78f, 0.02f};
    sim.fireBallistic(shooter, {1.f, 0.f, 0.f}, AmmoType::ShotgunBuck00, 2);
    sim.tick(1.f / 90.f, distantObserver, 0.f, Stance::Standing);
    require(sim.stats.shotsFired == 1 && sim.stats.shotsHit == 1 &&
            sim.stats.accuracyPct() <= 100.01f && sim.stats.accuracyPct() >= 99.9f,
            "Multi-pellet shot accuracy was not deduplicated per discharge");

    // Drop & recover stag for harvest stats
    stag.state = Fall;
    stag.hitSummary.lastDistanceM = 47.5f;
    require(sim.interact(stag.p), "Failed to recover fallen stag");
    require(sim.stats.harvestsBySpecies[0] == 1 && sim.stats.totalHarvests() == 1 &&
            std::abs(sim.stats.longestKillM - 47.5f) < 0.01f,
            "Harvest statistics not updated on recovery");

    sim.stats.distanceWalkedM = 215.5f;
    sim.stats.timePlayedSec = 312.0f;
    sim.marks.push_back({ground(-5, -9), 1.2f, 12.f, 2, false, 1.f, BloodKind::LightFlesh, SignKind::BrokenTwig, true, 1.f});

    FirearmSystem fw;
    fw.equip(1);
    fw.weapon(0).selectedAmmo = AmmoType::Rifle3030Sub;
    fw.weapon(1).safetyOn = true;
    fw.weapon(1).magCount = 3;
    fw.weapon(1).magRounds[0] = AmmoType::Rifle303FMJ174;
    fw.weapon(1).magRounds[1] = AmmoType::Rifle303Spitzer150;
    fw.weapon(1).magRounds[2] = AmmoType::Rifle303SP180;
    fw.weapon(1).spareBySlot[0] = 5;
    fw.weapon(1).spareBySlot[1] = 4;
    fw.weapon(1).spareBySlot[2] = 2;
    fw.weapon(1).syncSpareTotal();
    fw.weapon(2).selectedAmmo = AmmoType::ShotgunSlug;
    fw.syncToKits(sim.kits);

    SaveSnapshot snap{{12.5f, 3.2f, -18.4f}, {-42.0f, 1.5f, 64.0f}, 1.35f, 1, true};
    std::string tmpPath = (std::filesystem::temp_directory_path() / "alder_beck_test_save.json").string();
    std::string err;
    require(saveGame(tmpPath, snap, sim, fw, &err), ("saveGame failed: " + err).c_str());
    require(saveExists(tmpPath), "saveExists returned false after saveGame");

    Sim loadedSim(1);
    FirearmSystem loadedFw;
    SaveSnapshot loadedSnap{};
    require(loadGame(tmpPath, loadedSnap, loadedSim, loadedFw, &err), ("loadGame failed: " + err).c_str());
    std::error_code ec;
    std::filesystem::remove(tmpPath, ec);

    require(iron::length(loadedSnap.playerPos - snap.playerPos) < 1e-4f &&
            iron::length(loadedSnap.startPos - snap.startPos) < 1e-4f &&
            std::abs(loadedSnap.playerYaw - snap.playerYaw) < 1e-4f &&
            loadedSnap.equipped == 1 && loadedSnap.braced,
            "Loaded player/startPos snapshot mismatch");
    require(std::abs(loadedSim.hour - 14.25f) < 1e-4f && loadedSim.yearDay == 280 &&
            !loadedSim.autoTime && !loadedSim.autoWeather && loadedSim.recoveries == 1,
            "Loaded simulation clock/flags/recoveries mismatch");
    require(loadedSim.stats.shotsFired == 1 && loadedSim.stats.shotsHit == 1 &&
            loadedSim.stats.harvestsBySpecies[0] == 1 &&
            std::abs(loadedSim.stats.distanceWalkedM - 215.5f) < 1e-2f &&
            std::abs(loadedSim.stats.longestKillM - 47.5f) < 1e-2f,
            "Loaded PlayerStats mismatch");
    require(loadedSim.animals.size() == 1 && loadedSim.animals[0].recovered &&
            loadedSim.animals[0].woundCount == stag.woundCount,
            "Loaded animals/wounds mismatch");
    require(loadedSim.marks.size() == sim.marks.size() &&
            loadedSim.marks.back().kind == SignKind::BrokenTwig && loadedSim.marks.back().inspected,
            "Loaded marks/SignKind mismatch");
    require(loadedFw.equipped() == 1 && loadedFw.weapon(1).safetyOn &&
            loadedFw.weapon(0).selectedAmmo == AmmoType::Rifle3030Sub &&
            loadedFw.weapon(1).magCount == 3 &&
            loadedFw.weapon(1).magRounds[0] == AmmoType::Rifle303FMJ174 &&
            loadedFw.weapon(1).magRounds[1] == AmmoType::Rifle303Spitzer150 &&
            loadedFw.weapon(1).spareAmmo == 11 &&
            loadedFw.weapon(2).selectedAmmo == AmmoType::ShotgunSlug,
            "Loaded FirearmSystem state mismatch");
}

void testWaterWading() {
    // At z = -12 (away from the northern ford at z = -39), crossing from west bank to east bank
    // must traverse standing creek water (~0.65m deep) with playerWalkable == true all the way across,
    // while wildlife walkable == false in mid-creek and deep pond centers remain blocked.
    Vec3 west = vhunt::waterBank(-12.f);
    Vec3 east = vhunt::eastWaterBank(-12.f);
    require(vhunt::waterDepth(west.x, west.z) == 0.f && vhunt::playerWalkable(west.x, west.z),
            "West creek bank not dry/walkable");
    bool sawWater = false;
    bool wildlifeBlocked = false;
    for (float x = west.x; x <= east.x; x += 0.25f) {
        float d = vhunt::waterDepth(x, -12.f);
        if (d > 0.30f && d < 0.90f) sawWater = true;
        if (!vhunt::walkable(x, -12.f)) wildlifeBlocked = true;
        require(vhunt::playerWalkable(x, -12.f), "Player was blocked while wading across creek");
    }
    require(sawWater && wildlifeBlocked, "Creek transect failed to measure water depth");
    // Deep pond center (-410, -445) should exceed 1.0m and block playerWalkable.
    require(vhunt::waterDepth(-410.f, -445.f) > 1.2f && !vhunt::playerWalkable(-410.f, -445.f),
            "Deep pond center failed to block wading");
}

void testAnimalCallsAndGameZones() {
    // 1. Casual calls for Stag, Doe, Boar
    for (int sp : {0, 1, 2}) {
        auto sim = single(sp, ground(-3, -8));
        sim.callQuietTimer = 0.f;
        auto& a = sim.animals[0];
        a.state = Idle;
        a.pause = 20.f;
        a.callTimer = 0.05f;
        quietTick(sim);
        bool heardCalm = std::any_of(sim.animalSounds.begin(), sim.animalSounds.end(), [&](const AnimalSoundEvent& e) {
            return e.species == sp && !e.alarm && e.gain > 0.4f;
        });
        require(heardCalm, "Calm wildlife failed to emit spatial call event");
    }

    // 2. Sudden startle emits alarm calls across all 4 species
    for (int sp = 0; sp < 4; ++sp) {
        auto sim = single(sp, ground(-3, -8));
        auto& a = sim.animals[0];
        a.pause = 20.f;
        a.alarmCallCooldown = 0.f;
        Vec3 closeObs = a.p + Vec3{1.0f, 1.55f, 0.f};
        bool heardAlarm = false;
        for (int i = 0; i < 25 && !heardAlarm; ++i) {
            sim.tick(step, closeObs, 2.4f, Stance::Standing);
            for (const auto& e : sim.animalSounds) {
                if (e.species == sp && e.alarm) heardAlarm = true;
            }
        }
        require(heardAlarm, "Startled animal failed to emit alarm vocalization");
    }

    // 3. Broad cartographic hunting zones cover active reserve wildlife
    Sim fullSim(6401);
    auto zones = fullSim.gameZones();
    require(zones.size() >= 4 && zones.size() <= 6, "Expected 4-6 broad hunting habitat zones");
    for (const auto& z : zones) {
        require(z.radius >= 115.f && z.radius <= 160.f, "GameZone radius out of expected broad range");
        require(std::abs(z.x) < vhunt::playLimit && std::abs(z.z) < vhunt::playLimit,
                "GameZone center outside reserve bounds");
        require(z.species >= 0 && z.species <= 4, "Invalid GameZone species (Bear must never appear on map)");
    }
}

void testRealisticSensesAndRelocation() {
    // 1. 100m+ downwind scent plume detects observer, upwind does not
    auto scentAt = [](bool downwind) {
        auto sim = single(2, ground(-10, -8));
        sim.hour = 1.f;
        auto& boar = sim.animals[0];
        boar.pause = 20.f;
        Vec3 wind = sim.weather.wind;
        Vec3 dir = wind * (1.f / iron::length(wind));
        Vec3 obs = boar.p + dir * (downwind ? -105.f : 105.f);
        obs.y = vhunt::groundHeight(obs.x, obs.z) + 1.6f;
        for (int i = 0; i < 12; ++i) sim.tick(step, obs, 0.f, Stance::Standing);
        return boar.suspicion;
    };
    require(scentAt(true) > 0.35f && scentAt(false) < 0.01f,
            "105m downwind scent plume failed vs upwind");

    // 2. Post-startle permanent home relocation (never snaps back to spawn)
    auto sim = single(0, ground(-3, -8));
    auto& stag = sim.animals[0];
    Vec3 spawnPos = stag.p;
    Vec3 threat = stag.p + Vec3{2.f, 1.6f, 0.f};
    for (int i = 0; i < 25; ++i) sim.tick(step, threat, 2.4f, Stance::Standing);
    require(stag.displaced && stag.waryTimer >= 150.f && planar(stag.home, spawnPos) > 100.f,
            "Startled stag failed to permanently relocate home away from threat");
    for (int i = 0; i < 400; ++i) quietTick(sim);
    require(planar(stag.p, spawnPos) > 45.f && planar(stag.home, spawnPos) > 100.f,
            "Relocated stag snapped back to its starting spot");
}

void testNeedsMigrationAndWarmupTracks() {
    // 1. Reserve-wide warm-up tracks pre-seeded at minute 0
    Sim full(6401);
    require(full.marks.size() >= 60, "Fresh reserve failed to pre-seed reserve-wide wildlife tracks");
    bool hasFoot = false, hasDrop = false, hasBed = false, hasTwig = false;
    for (const auto& m : full.marks) {
        if (m.kind == SignKind::Footprint) hasFoot = true;
        if (m.kind == SignKind::Droppings) hasDrop = true;
        if (m.kind == SignKind::Bed) hasBed = true;
        if (m.kind == SignKind::BrokenTwig) hasTwig = true;
    }
    require(hasFoot && hasDrop && hasBed && hasTwig, "Pre-seeded tracks missing sign varieties");

    // 2. Shelter need rises in rain and mateNeed rises over time; migrationTimer drifts forage
    auto sim = single(0, ground(-3, -8));
    sim.autoWeather = false;
    sim.weather.elapsed = 162.f; // heavy rain front
    sim.weather.advance(0.f, 12.f);
    auto& stag = sim.animals[0];
    stag.shelterNeed = 0.2f;
    stag.mateNeed = 0.2f;
    stag.migrationTimer = 0.2f;
    Vec3 initForage = stag.forage;
    for (int i = 0; i < 20; ++i) quietTick(sim);
    require(stag.shelterNeed > 0.22f && stag.mateNeed > 0.20f,
            "Basic shelter/mate needs failed to evolve over time");
    require(planar(stag.migrationGoal, initForage) > 1.f || stag.migrationTimer > 50.f,
            "Slow migration timer failed to cycle");
}

void testCreekAudioStartClearAndDoeTrails() {
    // 1. nearestCreekBank excludes all 4 still ponds while hugging the flowing creek
    Vec3 creekShore = vhunt::waterBank(-12.f);
    require(vhunt::creekBankDistance(creekShore.x, creekShore.z) < 2.5f,
            "nearestCreekBank failed at actual creek bank");
    // Pond centers (-410,-445), (435,-320), (-480,360), (395,460) are far from the creek
    for (Vec3 pond : {Vec3{-410, 0, -445}, Vec3{435, 0, -320}, Vec3{-480, 0, 360}, Vec3{395, 0, 460}}) {
        require(vhunt::creekBankDistance(pond.x, pond.z) > 150.f,
                "nearestCreekBank wrongly snapped to a still pond");
    }

    // 2. clearStartVicinity guarantees zero animals within 115m of startPos
    Sim sim(6401);
    Vec3 startPos = vhunt::randomStartPosition(42);
    // Also test right on the entry-meadow doe (-4, -19)
    sim.clearStartVicinity(ground(-4.f, -19.f), 115.f);
    for (const auto& a : sim.animals) {
        if (a.state == Fall || a.recovered) continue;
        require(planar(a.p, ground(-4.f, -19.f)) >= 115.f,
                "clearStartVicinity left an animal within 115m of player start");
    }
    sim.clearStartVicinity(startPos, 115.f);
    for (const auto& a : sim.animals) {
        if (a.state == Fall || a.recovered) continue;
        require(planar(a.p, startPos) >= 115.f,
                "clearStartVicinity left an animal within 115m of randomStartPosition");
    }

    // 3. Does (species == 1) and distant animals (>300m from player) leave active persistent trails
    //    even during midday after 90s without being evicted by rabbits.
    Sim trailSim(6401);
    trailSim.autoTime = false;
    trailSim.autoWeather = false;
    trailSim.hour = 12.5f; // midday session
    trailSim.marks.clear();
    Vec3 playerEye{0.f, vhunt::groundHeight(0.f, 12.f) + 1.6f, 12.f};
    for (int i = 0; i < 450; ++i) { // 90 seconds at dt = 0.2s
        trailSim.tick(0.2f, playerEye, 0.f, Stance::Standing);
    }
    int doeFoot = 0, doeOther = 0, distantMarks = 0;
    for (const auto& m : trailSim.marks) {
        if (m.species == 1) {
            if (m.kind == SignKind::Footprint) ++doeFoot;
            else ++doeOther;
        }
        if (planar(m.p, playerEye) > 300.f) ++distantMarks;
    }
    require(doeFoot >= 10 && doeOther >= 2,
            "Does (species==1) failed to leave persistent footprint/activity trails over 90s");
    require(distantMarks >= 30,
            "Distant animals (>300m from player) failed to leave persistent trails");
}

void testLandmarksAndSleepLifecycle() {
    // 1. Landmarks API covers all 5 LandmarkKinds on valid terrain
    std::array<int, 5> kindCounts{};
    for (const auto& lm : vhunt::landmarks()) {
        require(lm.name && lm.name[0] != '\0' && std::abs(lm.pos.x) < vhunt::playLimit,
                "Invalid landmark entry");
        kindCounts[int(lm.kind)]++;
    }
    for (int k = 0; k < 5; ++k) require(kindCounts[k] >= 2, "Missing landmark category");

    // 2. Smooth LayDown -> Rest (sleeping breath + Bed mark) -> calm GetUp -> Walk
    auto sim = single(1, ground(-3, -8));
    auto& doe = sim.animals[0];
    sim.hour = 12.f;
    doe.hunger = 0.15f;
    bool sawLayDown = false;
    for (int i = 0; i < 600 && doe.state != Rest; ++i) {
        quietTick(sim);
        if (doe.state == LayDown) {
            sawLayDown = true;
            require(doe.blendDuration >= 1.4f, "LayDown blendDuration too short");
        }
    }
    require(sawLayDown && doe.state == Rest, "Doe failed to smoothly LayDown before entering Rest");
    float phase0 = doe.sleepPhase;
    for (int i = 0; i < 15; ++i) quietTick(sim);
    require(doe.sleepPhase > phase0 + 1.0f, "Sleeping Rest state failed to advance breath sleepPhase");
    bool hasBed = std::any_of(sim.marks.begin(), sim.marks.end(), [](const Mark& m) { return m.kind == SignKind::Bed; });
    require(hasBed, "Settling into Rest after LayDown failed to leave a Bed sign");

    // Calm wake-up via hunger/evening
    sim.hour = 18.f;
    doe.hunger = 0.85f;
    doe.shelterNeed = 0.f;
    quietTick(sim);
    require(doe.state == GetUp && doe.blendDuration >= 0.9f, "Calm wake-up skipped smooth GetUp state");
    for (int i = 0; i < 20 && doe.state == GetUp; ++i) quietTick(sim);
    require(doe.state != GetUp && doe.state != Rest, "Doe failed to finish calm GetUp");

    // 3. Startled wake-up from Rest uses fast GetUp (~0.48s) -> Run (never snaps in 1 tick!)
    sim.hour = 12.f;
    doe.hunger = 0.15f;
    doe.shelterNeed = 0.8f;
    doe.suspicion = 0.f;
    doe.state = Rest;
    doe.time = 5.f;
    doe.fear = 0.f;
    Vec3 closeThreat = doe.p + Vec3{1.5f, 1.5f, 0.f};
    bool sawFastGetUp = false;
    bool reachedRun = false;
    for (int i = 0; i < 40 && !reachedRun; ++i) {
        sim.tick(step, closeThreat, 2.4f, Stance::Standing);
        if (doe.state == GetUp) {
            sawFastGetUp = true;
            require(doe.blendDuration <= 0.60f, "Startled GetUp was too slow");
        }
        if (doe.state == Run) reachedRun = true;
    }
    require(sawFastGetUp && reachedRun, "Startled bedded doe failed to transition Rest -> fast GetUp -> Run");
}

void testTerrainSlideUnstuckAndFovTracking() {
    // 1. All 3 hunting blinds have flat terrain pads (< 0.10m drop) and both waterfalls reach creek water
    int blindCount = 0, fallCount = 0;
    for (const auto& lm : vhunt::landmarks()) {
        float c = std::cos(lm.yaw), s = std::sin(lm.yaw);
        if (lm.kind == vhunt::LandmarkKind::HuntingBlind) {
            ++blindCount;
            float minY = vhunt::groundHeight(lm.pos.x, lm.pos.z), maxY = minY;
            for (float sx : {-1.25f, 1.25f}) for (float sz : {-1.25f, 1.25f}) {
                float wx = lm.pos.x + sx * c - sz * s;
                float wz = lm.pos.z + sx * s + sz * c;
                float gh = vhunt::groundHeight(wx, wz);
                minY = std::min(minY, gh);
                maxY = std::max(maxY, gh);
            }
            require(maxY - minY < 0.10f, "Hunting blind pad slope drop exceeded 0.10m");
        } else if (lm.kind == vhunt::LandmarkKind::SpringWaterfall) {
            ++fallCount;
            float headX = lm.pos.x + 2.6f * s, headZ = lm.pos.z - 2.6f * c;
            float spoutX = lm.pos.x - 3.8f * s, spoutZ = lm.pos.z + 3.8f * c;
            require(!vhunt::inWater(headX, headZ), "Waterfall headwall in water");
            require(vhunt::waterDepth(spoutX, spoutZ) > 0.f, "Waterfall spout failed to reach creek water");
        }
    }
    require(blindCount == 3 && fallCount == 2, "Expected 3 blinds and 2 waterfalls");

    // 2. Movement-gated slope slide: stationary = 0 slide, moving charges slide, stopping decays to 0 within 0.5s
    bool testedSlide = false;
    for (float z = -500.f; z <= 500.f && !testedSlide; z += 9.f) {
        for (float x = -500.f; x <= 500.f && !testedSlide; x += 9.f) {
            Vec3 n = vhunt::groundNormal(x, z);
            if (n.y < .882f && n.y > .838f && vhunt::playerWalkable(x, z)) {
                Vec3 p = ground(x, z);
                float carry = 0.f;
                for (int k = 0; k < 10; ++k) {
                    Vec3 still = vhunt::resolveMove(p, p, true, 0.05f, &carry);
                    require(planar(still, p) < 1e-5f && carry == 0.f,
                            "Stationary player slid on steep slope without input");
                }
                float dl = std::hypot(n.x, n.z);
                Vec3 stepTo{p.x + (n.x / dl) * 0.12f, p.y, p.z + (n.z / dl) * 0.12f};
                Vec3 moved = vhunt::resolveMove(p, stepTo, true, 0.08f, &carry);
                if (carry > 0.05f && moved.y < p.y - 0.005f) {
                    // Stop input -> carry must decay completely to 0 within 0.5s (10 ticks @ 0.05s)
                    Vec3 cur = moved;
                    for (int k = 0; k < 10; ++k) cur = vhunt::resolveMove(cur, cur, true, 0.05f, &carry);
                    require(carry <= 1e-4f, "Slope slide carry did not decay to zero within 0.5s after stopping");
                    Vec3 settled = vhunt::resolveMove(cur, cur, true, 0.05f, &carry);
                    require(planar(settled, cur) < 1e-5f, "Player kept sliding after carry decayed to zero");
                    testedSlide = true;
                }
            }
        }
    }
    require(testedSlide, "Failed to locate ~30 deg slope for movement-gated slide test");

    // 3. Steep-slope (>37 deg) unstuck escape for both hare (species=3) and stag (species=0)
    Vec3 steepPos{};
    bool foundSteep = false;
    for (float z = -550.f; z <= 550.f && !foundSteep; z += 7.f) {
        for (float x = -550.f; x <= 550.f && !foundSteep; x += 7.f) {
            if (!vhunt::inWater(x, z) && vhunt::groundNormal(x, z).y < 0.798f) {
                steepPos = ground(x, z);
                foundSteep = true;
            }
        }
    }
    require(foundSteep, "Could not locate >37 deg slope to test wildlife unstuck escape");
    for (int sp : {3, 0}) {
        auto sim = single(sp, steepPos);
        auto& a = sim.animals[0];
        a.progressOrigin = steepPos;
        a.fear = 12.f;
        a.threat = steepPos + Vec3{0.f, 1.6f, 2.f};
        for (int i = 0; i < 60; ++i) {
            sim.tick(step, a.threat, 2.4f, Stance::Standing);
        }
        require(planar(a.p, steepPos) > 4.f && vhunt::walkable(a.p.x, a.p.z),
                "Hare/Stag remained stuck on >37 deg steep hillside while fleeing");
    }

    // 4. FOV track selection: looking at a track 2.0m ahead beats a track 0.15m directly underfoot
    {
        auto sim = single(0, ground(-3.f, -8.f));
        Vec3 base = ground(0.f, 0.f);
        Vec3 eye = base + Vec3{0.f, 1.6f, 0.f};
        Vec3 underfootPos = ground(0.15f, 0.f);
        Vec3 aheadPos = ground(0.f, -2.0f);
        sim.marks.push_back({underfootPos, 0.f, 10.f, 3, false, 0.f, BloodKind::LightFlesh, SignKind::Footprint, false, 1.f, 101u});
        sim.marks.push_back({aheadPos, 0.f, 25.f, 0, false, 0.f, BloodKind::LightFlesh, SignKind::Footprint, false, 1.f, 202u});
        // Look slightly down toward aheadPos (0, -2.0)
        Vec3 lookAhead = aheadPos - eye;
        require(sim.interact(eye, lookAhead), "FOV interact failed to select ahead track");
        require(sim.lastSignInfo.species == 0 && sim.trackedAnimalId == 202u,
                "FOV interact wrongly picked underfoot track over track 2.0m ahead in gaze cone");

        // Looking straight opposite (+Z, no track in FOV) should fall back to underfoot (< 1.0m)
        require(sim.interact(eye, Vec3{0.f, -0.2f, 1.f}), "Fallback interact failed for underfoot track");
        require(sim.lastSignInfo.species == 3 && sim.trackedAnimalId == 101u,
                "Fallback interact did not pick underfoot track when FOV was empty");
    }

    // 5. Active trail protection: trackedAnimalId marks survive 3x lifetime and 2200-mark flood
    {
        auto sim = single(0, ground(-3.f, -8.f));
        sim.autoTime = false;
        sim.autoWeather = false;
        Vec3 p = ground(0.f, 0.f);
        sim.trackedAnimalId = 777u;
        sim.marks.push_back({p, 0.f, markLifetime(SignKind::Footprint, false) + 120.f, 0, false, 0.f, BloodKind::LightFlesh, SignKind::Footprint, true, 1.f, 777u});
        // Untracked footprint past base lifetime should expire; tracked footprint past base lifetime must survive 4x protection
        sim.marks.push_back({p, 0.f, markLifetime(SignKind::Footprint, false) + 15.f, 0, false, 0.f, BloodKind::LightFlesh, SignKind::Footprint, false, 1.f, 888u});
        // Flood with 2200 fresh marks from other animals across all species
        for (int i = 0; i < 2200; ++i) {
            sim.marks.push_back({p, 0.f, 1.f, i % 4, false, 0.f, BloodKind::LightFlesh, SignKind::Footprint, false, 1.f, 900u + std::uint32_t(i % 50)});
        }
        sim.signTick = 0.6f;
        sim.tick(0.1f, distantObserver, 0.f, Stance::Standing);
        bool trackedSurvived = false;
        bool oldUntrackedGone = true;
        for (const auto& m : sim.marks) {
            if (m.animalId == 777u) trackedSurvived = true;
            if (m.animalId == 888u) oldUntrackedGone = false;
        }
        require(trackedSurvived, "Tracked animal mark was prematurely eroded or evicted under mark flood");
        require(oldUntrackedGone, "Expired untracked footprint was not pruned");
    }
}

void testSleepStabilityWoundedTrailsAndEmigration() {
    // 1. Midday deer with hunger in [0.55, 0.72] and drained shelterNeed must NOT oscillate LayDown <-> GetUp
    for (float h0 : {0.55f, 0.68f, 0.80f}) {
        auto sim = single(1, ground(-23.f, -21.f));
        sim.autoTime = false;
        sim.autoWeather = false;
        sim.hour = 12.5f;
        auto& doe = sim.animals[0];
        doe.home = doe.nativeHome = ground(-23.f, -21.f);
        doe.p = doe.goal = doe.home;
        doe.hunger = h0;
        doe.shelterNeed = 0.05f;
        int layCount = 0, getUpCount = 0;
        State prev = doe.state;
        for (int i = 0; i < 600; ++i) { // 60 seconds
            quietTick(sim);
            if (doe.state == LayDown && prev != LayDown) ++layCount;
            if (doe.state == GetUp && prev != GetUp) ++getUpCount;
            prev = doe.state;
        }
        require(layCount <= 1 && getUpCount <= 1,
                "Midday deer oscillated between LayDown and GetUp");
    }

    // 2. Startled rabbit near its warren ducks into cover without looping LayDown <-> GetUp
    {
        auto sim = single(3, ground(-8.f, -5.f));
        sim.autoTime = false;
        auto& hare = sim.animals[0];
        hare.home = hare.nativeHome = ground(-8.f, -5.f);
        hare.p = hare.goal = hare.home;
        hare.fear = 8.f;
        hare.threat = hare.home + Vec3{12.f, 1.6f, 0.f};
        int layCount = 0, getUpCount = 0;
        State prev = hare.state;
        for (int i = 0; i < 200; ++i) { // 20 seconds with standing threat visible 12m away
            sim.tick(step, hare.threat, 1.0f, Stance::Standing);
            if (hare.state == LayDown && prev != LayDown) ++layCount;
            if (hare.state == GetUp && prev != GetUp) ++getUpCount;
            prev = hare.state;
        }
        require(layCount <= 1 && getUpCount == 0,
                "Warren rabbit oscillated LayDown <-> GetUp while hiding");
    }

    // 3. Player-wounded animal tracks survive 3x lifetime and 2200-mark flood even when trackedAnimalId == 0
    {
        auto sim = single(0, ground(-3.f, -8.f));
        sim.autoTime = false;
        sim.autoWeather = false;
        sim.trackedAnimalId = 0;
        auto& stag = sim.animals[0];
        stag.id = 555u;
        stag.woundedByPlayer = true;
        Vec3 p = ground(0.f, 0.f);
        sim.marks.push_back({p, 0.f, markLifetime(SignKind::Footprint, false) + 120.f, 0, false, 0.f, BloodKind::LightFlesh, SignKind::Footprint, false, 1.f, 555u});
        sim.marks.push_back({p, 0.f, markLifetime(SignKind::Footprint, false) + 15.f, 0, false, 0.f, BloodKind::LightFlesh, SignKind::Footprint, false, 1.f, 666u});
        for (int i = 0; i < 2200; ++i) {
            sim.marks.push_back({p, 0.f, 1.f, i % 4, false, 0.f, BloodKind::LightFlesh, SignKind::Footprint, false, 1.f, 900u + std::uint32_t(i % 40)});
        }
        sim.signTick = 0.6f;
        sim.tick(0.1f, distantObserver, 0.f, Stance::Standing);
        bool woundedSurvived = false, otherExpired = true;
        for (const auto& m : sim.marks) {
            if (m.animalId == 555u) woundedSurvived = true;
            if (m.animalId == 666u) otherExpired = false;
        }
        require(woundedSurvived, "Player-wounded animal track was evicted or eroded prematurely");
        require(otherExpired, "Expired healthy untracked footprint was not pruned");
    }

    // 4. Severely startled healthy pack emigrates off reserve border and fresh replacement pack migrates in
    //    from a different edge, while a player-wounded animal NEVER emigrates off-map.
    {
        Vec3 nearEast = ground(705.f, 40.f);
        while (!vhunt::walkable(nearEast.x, nearEast.z)) nearEast = ground(nearEast.x - 2.f, nearEast.z + 2.f);
        auto sim = single(1, nearEast);
        sim.autoTime = false;
        sim.autoWeather = false;
        Animal mate = sim.animals[0];
        mate.id = 91u;
        mate.p = mate.goal = ground(nearEast.x - 4.f, nearEast.z + 3.f);
        if (!vhunt::walkable(mate.p.x, mate.p.z)) mate.p = mate.goal = ground(nearEast.x - 5.f, nearEast.z - 5.f);
        Animal wounded = sim.animals[0];
        wounded.id = 92u;
        wounded.group = wounded.natalGroup = 0;
        wounded.woundedByPlayer = true;
        wounded.trauma = 0.25f;
        wounded.p = wounded.goal = ground(nearEast.x - 10.f, nearEast.z);
        sim.animals[0].id = 90u;
        sim.animals.push_back(mate);
        sim.animals.push_back(wounded);

        // Two close shots from west of the pack push healthy pack panic >= 1.0 -> emigration off east edge
        Vec3 shooter{nearEast.x - 35.f, vhunt::groundHeight(nearEast.x - 35.f, nearEast.z) + 1.6f, nearEast.z};
        sim.fireBallistic(shooter, Vec3{0.f, 0.6f, -1.f}, AmmoType::Rifle3030, 0);
        sim.fireBallistic(shooter, Vec3{0.f, 0.6f, -1.f}, AmmoType::Rifle3030, 0);
        require(sim.animals[0].emigrating && sim.animals[1].emigrating,
                "Severely startled healthy pack failed to trigger emigration");
        require(!sim.animals[2].emigrating, "Player-wounded animal wrongly triggered off-map emigration");

        std::uint32_t epoch0 = sim.migrationEpoch;
        bool sawPending = false;
        int departedEdge = -1;
        for (int i = 0; i < 400; ++i) {
            sim.tick(0.2f, shooter, 0.f, Stance::Standing);
            if (!sim.pendingPacks.empty()) {
                sawPending = true;
                departedEdge = sim.pendingPacks.front().departedEdge;
                break;
            }
        }
        require(sawPending && sim.migrationEpoch > epoch0,
                "Emigrating healthy pack failed to depart off reserve border");

        // Advance time until replacement pack migrates in from a different border edge
        std::uint32_t epochAfterDepart = sim.migrationEpoch;
        for (int i = 0; i < 400 && !sim.pendingPacks.empty(); ++i) {
            sim.tick(0.2f, shooter, 0.f, Stance::Standing);
        }
        require(sim.pendingPacks.empty() && sim.migrationEpoch > epochAfterDepart,
                "Replacement pack failed to immigrate into the reserve");

        // Verify wounded animal stayed on the reserve and at least one fresh immigrant spawned on a different edge
        bool woundedStillPresent = false;
        bool foundFreshImmigrant = false;
        for (const auto& a : sim.animals) {
            if (a.id == 92u) woundedStillPresent = true;
            if (a.id != 90u && a.id != 91u && a.id != 92u) {
                foundFreshImmigrant = true;
                int spawnEdge = (a.p.x < -600.f) ? 0 : (a.p.x > 600.f) ? 1 : (a.p.z < -600.f) ? 2 : (a.p.z > 600.f) ? 3 : -1;
                require(spawnEdge != departedEdge, "Immigrant pack spawned on the exact same edge it departed from");
            }
        }
        require(woundedStillPresent, "Player-wounded animal disappeared during healthy pack emigration");
        require(foundFreshImmigrant, "No fresh immigrant animal spawned after pendingPack timer expired");
    }
}

void testBoarFlightAlarmSpamWeatherAndBlinds() {
    // 1. Wounded limping boar fleeing on open hillside moves monotonically away (zero 3m square-looping)
    {
        Vec3 start = ground(130.f, 88.f);
        auto sim = single(2, start);
        sim.autoTime = false;
        sim.autoWeather = false;
        auto& boar = sim.animals[0];
        boar.woundedByPlayer = true;
        boar.trauma = 0.35f;
        boar.mobility = 0.48f;
        boar.bleed = 0.004f; // slow bleed so it survives 30s flight test
        boar.fear = 25.f;
        Vec3 hunter = ground(110.f, 88.f) + Vec3{0.f, 1.6f, 0.f};
        boar.threat = hunter;
        boar.displaced = true;
        boar.home = ground(295.f, 95.f);
        float d0 = planar(boar.p, hunter);
        float maxD = d0;
        int reversals = 0;
        Vec3 prevPos = boar.p;
        Vec3 prevDir{};
        for (int i = 0; i < 300; ++i) { // 30 seconds
            sim.tick(step, hunter, 1.0f, Stance::Standing);
            float dNow = planar(boar.p, hunter);
            maxD = std::max(maxD, dNow);
            Vec3 delta = boar.p - prevPos;
            float dl = std::hypot(delta.x, delta.z);
            if (dl > 0.05f) {
                Vec3 dir{delta.x / dl, 0.f, delta.z / dl};
                if (std::hypot(prevDir.x, prevDir.z) > 0.5f &&
                    (dir.x * prevDir.x + dir.z * prevDir.z) < -0.45f) {
                    ++reversals;
                }
                prevDir = dir;
                prevPos = boar.p;
            }
        }
        require(planar(boar.p, hunter) > d0 + 35.f && reversals <= 2,
                "Wounded limping boar circled or backtracked instead of fleeing steadily away");
    }

    // 2. Pursued wounded doe must NOT spam repeated alarm snorts every 10s
    {
        auto sim = single(1, ground(-3.f, -8.f));
        sim.autoTime = false;
        sim.autoWeather = false;
        auto& doe = sim.animals[0];
        doe.woundedByPlayer = true;
        doe.trauma = 0.35f;
        doe.fear = 6.f;
        int alarmCount = 0;
        for (int i = 0; i < 300; ++i) { // 30s continuous close pursuit
            Vec3 pursuer = doe.p + Vec3{-10.f, 1.6f, 0.f};
            sim.tick(step, pursuer, 2.2f, Stance::Standing);
            for (const auto& ev : sim.animalSounds) {
                if (ev.species == 1 && ev.alarm) ++alarmCount;
            }
        }
        require(alarmCount == 0, "Pursued wounded doe spammed repeated alarm calls");
    }

    // 3. Weather effects: rain accelerates track erosion & shelterNeed vs clear dry; high wind boosts alertness
    {
        auto drySim = single(0, ground(-3.f, -8.f));
        auto rainSim = single(0, ground(-3.f, -8.f));
        drySim.autoTime = rainSim.autoTime = false;
        drySim.autoWeather = rainSim.autoWeather = false;
        drySim.hour = rainSim.hour = 12.f;
        drySim.weather.elapsed = 0.f;    // Front 0: clear dry calm (rain=0, speed=1.3)
        rainSim.weather.elapsed = 162.f; // Front 2: heavy rain squall (rain~0.85, speed~5.1)
        drySim.weather.advance(0.f, 12.f);
        rainSim.weather.advance(0.f, 12.f);
        Vec3 p = ground(0.f, 0.f);
        drySim.marks.push_back({p, 0.f, 0.f, 0, false, 0.f, BloodKind::LightFlesh, SignKind::Footprint, false, 1.f, 1u});
        rainSim.marks.push_back({p, 0.f, 0.f, 0, false, 0.f, BloodKind::LightFlesh, SignKind::Footprint, false, 1.f, 1u});
        drySim.animals[0].shelterNeed = rainSim.animals[0].shelterNeed = 0.1f;
        for (int i = 0; i < 100; ++i) {
            drySim.tick(step, distantObserver, 0.f, Stance::Standing);
            rainSim.tick(step, distantObserver, 0.f, Stance::Standing);
        }
        require(!drySim.marks.empty() && !rainSim.marks.empty() &&
                rainSim.marks[0].weathering > drySim.marks[0].weathering + 15.f,
                "Rain failed to accelerate track erosion vs clear weather");
        require(rainSim.animals[0].shelterNeed > drySim.animals[0].shelterNeed + 0.20f,
                "Rain failed to accelerate animal shelterNeed");

        // Compare alertness rise rate in calm weather (elapsed=0, speed~1.3) vs windy squall (elapsed=162, speed~5.5)
        // using equal alarm stimulus so sight/rain occlusion doesn't confound windNerves riseRate.
        auto calmSim = single(0, ground(-3.f, -8.f));
        auto windSim = single(0, ground(-3.f, -8.f));
        calmSim.autoTime = windSim.autoTime = false;
        calmSim.autoWeather = windSim.autoWeather = false;
        calmSim.hour = windSim.hour = 12.f;
        calmSim.weather.elapsed = 0.f;
        windSim.weather.elapsed = 162.f;
        calmSim.weather.advance(0.f, 12.f);
        windSim.weather.advance(0.f, 12.f);
        calmSim.animals[0].alarm = windSim.animals[0].alarm = 2.0f;
        calmSim.animals[0].pause = windSim.animals[0].pause = 20.f;
        for (int i = 0; i < 3; ++i) {
            calmSim.tick(step, distantObserver, 0.f, Stance::Standing);
            windSim.tick(step, distantObserver, 0.f, Stance::Standing);
        }
        require(windSim.animals[0].suspicion > calmSim.animals[0].suspicion * 1.12f,
                "High wind failed to elevate deer alertness/suspicion build rate");
    }

    // 4. All 3 hunting blinds well spaced (>= 320m pairwise) across outer/mid quadrants
    std::vector<Vec3> blinds;
    for (const auto& lm : vhunt::landmarks()) {
        if (lm.kind == vhunt::LandmarkKind::HuntingBlind) blinds.push_back(lm.pos);
    }
    require(blinds.size() == 3, "Expected 3 hunting blinds");
    for (size_t i = 0; i < blinds.size(); ++i) {
        for (size_t j = i + 1; j < blinds.size(); ++j) {
            require(planar(blinds[i], blinds[j]) >= 320.f, "Hunting blinds clustered too close");
        }
    }
}

void testBushAudioIntermittentTrailsRangeAndEthics() {
    // 1. Find an actual placed shrub/bush via bushDensity and verify player + animal emit inBush events
    Vec3 bushPos{};
    bool foundBush = false;
    for (float z = -220.f; z <= 220.f && !foundBush; z += 1.5f) {
        for (float x = -220.f; x <= 220.f && !foundBush; x += 1.5f) {
            if (vhunt::bushDensity(x, z) >= 0.65f && vhunt::walkable(x, z)) {
                bushPos = ground(x, z);
                foundBush = true;
            }
        }
    }
    require(foundBush, "Could not locate a walkable bush via vhunt::bushDensity");
    {
        auto sim = single(0, ground(bushPos.x + 80.f, bushPos.z));
        bool playerBushEvent = false;
        Vec3 eye = bushPos + Vec3{0.f, 1.6f, 0.f};
        for (int i = 0; i < 15; ++i) {
            sim.tick(step, eye, 2.2f, Stance::Standing);
            for (const auto& ev : sim.brushEvents) {
                if (ev.inBush && !ev.isAnimal) playerBushEvent = true;
            }
        }
        require(playerBushEvent, "Player walking through bush failed to emit BrushStepEvent with inBush=true");

        // Animal walking through the bush within 65m of player emits inBush=true, isAnimal=true
        auto& stag = sim.animals[0];
        stag.p = ground(bushPos.x - 1.2f, bushPos.z);
        stag.state = Walk;
        stag.route = {ground(bushPos.x + 2.5f, bushPos.z)};
        stag.bushSoundTimer = 0.f;
        Vec3 nearbyEye = bushPos + Vec3{0.f, 1.6f, 20.f};
        bool animalBushEvent = false;
        for (int i = 0; i < 30; ++i) {
            sim.tick(step, nearbyEye, 0.f, Stance::Standing);
            for (const auto& ev : sim.brushEvents) {
                if (ev.inBush && ev.isAnimal) animalBushEvent = true;
            }
        }
        require(animalBushEvent, "Animal moving through bush failed to emit BrushStepEvent(inBush=true, isAnimal=true)");
    }

    // 2. Intermittent trails on dry upland vs denser trails in wet/rainy mud + BrokenTwig tracking lock
    {
        auto drySim = single(1, ground(-260.f, -200.f));
        auto wetSim = single(1, vhunt::waterBank(-50.f));
        drySim.autoTime = wetSim.autoTime = false;
        drySim.autoWeather = wetSim.autoWeather = false;
        drySim.weather.elapsed = 0.f;   drySim.weather.advance(0.f, 12.f);
        wetSim.weather.elapsed = 162.f; wetSim.weather.advance(0.f, 12.f);
        auto walkLine = [](Sim& s, Vec3 a, Vec3 b) {
            auto& d = s.animals[0];
            d.p = a; d.state = Walk; d.intent = Feed; d.hunger = 0.f; d.thirst = 0.f;
            d.route = {b};
            for (int i = 0; i < 80 && !d.route.empty(); ++i) {
                s.tick(step, distantObserver, 0.f, Stance::Standing);
            }
        };
        walkLine(drySim, ground(-260.f, -200.f), ground(-260.f, -150.f));
        walkLine(wetSim, vhunt::waterBank(-50.f), vhunt::waterBank(-10.f));
        int dryPrints = 0, wetPrints = 0;
        for (const auto& m : drySim.marks) if (m.kind == SignKind::Footprint) ++dryPrints;
        for (const auto& m : wetSim.marks) if (m.kind == SignKind::Footprint) ++wetPrints;
        require(wetPrints > dryPrints, "Wet/mud trail failed to hold denser footprints than dry upland");

        // Inspecting a BrokenTwig locks trackedAnimalId
        drySim.marks.push_back({ground(0.f, -1.5f), 0.7f, 12.f, 0, false, 0.f, BloodKind::LightFlesh, SignKind::BrokenTwig, false, 1.f, 444u});
        Vec3 eye = ground(0.f, 0.f) + Vec3{0.f, 1.6f, 0.f};
        require(drySim.interact(eye, ground(0.f, -1.5f) - eye) && drySim.trackedAnimalId == 444u &&
                drySim.lastSignInfo.kind == SignKind::BrokenTwig,
                "Inspecting BrokenTwig failed to lock trackedAnimalId");
    }

    // 3. Optical rangefinder Sim::measureRange (animal, terrain, sky)
    {
        auto sim = single(0, ground(0.f, -60.f));
        Vec3 origin = ground(0.f, 0.f) + Vec3{0.f, 1.6f, 0.f};
        Vec3 toStag = (sim.animals[0].p + Vec3{0.f, 1.0f, 0.f}) - origin;
        int hitSp = -1;
        float rAnimal = sim.measureRange(origin, toStag, 700.f, &hitSp);
        require(rAnimal > 55.f && rAnimal < 65.f && hitSp == 0,
                "Sim::measureRange failed to measure distance to stag");
        float rSky = sim.measureRange(origin, Vec3{0.f, 1.f, 0.f}, 700.f, &hitSp);
        require(rSky < 0.f && hitSp == -1, "Sim::measureRange did not return -1 for open sky");
        float rGround = sim.measureRange(origin, Vec3{0.f, -0.35f, 1.f}, 700.f, &hitSp);
        require(rGround > 1.f && rGround < 30.f && hitSp == -1, "Sim::measureRange failed on terrain");
    }

    // 4. Ethical hunting scoring: clean 1-shot vital > multi-shot non-vital; unrecovered penalty + harvest refund
    {
        auto cleanSim = single(0, ground(-3.f, -8.f));
        auto& s1 = cleanSim.animals[0];
        s1.woundedByPlayer = true;
        s1.playerShots = 1;
        s1.vitalStruck = true;
        s1.ethicalCaliber = true;
        s1.firstHitTime = 10.f;
        s1.deathTime = 18.f;
        s1.state = Fall;
        require(cleanSim.interact(s1.p + Vec3{0.f, 1.6f, 0.f}), "Clean harvest interact failed");
        require(cleanSim.stats.huntScore == 235 && cleanSim.stats.cleanKills == 1 &&
                cleanSim.stats.ethicalKills == 1 && std::string(cleanSim.stats.ethicalGrade()) == "MASTER",
                "Clean 1-shot vital stag harvest scoring mismatch");

        auto sloppySim = single(0, ground(-3.f, -8.f));
        auto& s2 = sloppySim.animals[0];
        s2.woundedByPlayer = true;
        s2.playerShots = 3;
        s2.vitalStruck = false;
        s2.ethicalCaliber = false;
        s2.firstHitTime = 10.f;
        s2.deathTime = 85.f;
        s2.state = Fall;
        require(sloppySim.interact(s2.p + Vec3{0.f, 1.6f, 0.f}), "Sloppy harvest interact failed");
        require(sloppySim.stats.huntScore < cleanSim.stats.huntScore && sloppySim.stats.multiShotKills == 1,
                "Sloppy multi-shot non-vital harvest failed to score lower than clean harvest");

        // Wounded animal clotting & surviving > 45s incurs -75 unrecovered penalty, refunded upon eventual harvest
        auto penSim = single(1, ground(-3.f, -8.f));
        penSim.autoTime = false;
        auto& doe = penSim.animals[0];
        doe.woundedByPlayer = true;
        doe.playerShots = 1;
        doe.vitalStruck = false;
        doe.ethicalCaliber = true;
        doe.bleed = 0.f; // clotted
        doe.firstHitTime = 0.f;
        penSim.simTime = 50.f;
        penSim.tick(0.1f, distantObserver, 0.f, Stance::Standing);
        require(doe.penalizedUnrecovered && penSim.stats.huntScore == -75 && penSim.stats.unrecoveredWounded == 1,
                "Unrecovered wounded animal failed to apply -75 ethical penalty");

        // Later tracking down and harvesting refunds the -75 penalty
        doe.state = Fall;
        doe.deathTime = 60.f;
        require(penSim.interact(doe.p + Vec3{0.f, 1.6f, 0.f}), "Delayed harvest interact failed");
        require(!doe.penalizedUnrecovered && penSim.stats.unrecoveredWounded == 0 && penSim.stats.huntScore > 0,
                "Harvesting previously penalized animal failed to refund unrecovered penalty");
    }
}

void testQuestAndAmmoBalance() {
    // 1. All 9 balanced ammo loads x 4 species: canonical isEthicalAmmoForSpecies + anatomy penetration
    {
        for (int ai = 0; ai < int(AmmoType::Count); ++ai) {
            AmmoType ammo = static_cast<AmmoType>(ai);
            const auto& spec = ballisticSpec(ammo);
            require(spec.targetGameLabel && spec.targetGameLabel[0] != '\0',
                    "Missing targetGameLabel on BallisticSpec");
            bool anyEthical = false;
            for (int sp = 0; sp < 4; ++sp) {
                if (isEthicalAmmoForSpecies(ammo, sp)) anyEthical = true;
            }
            require(anyEthical, "AmmoType has zero ethical target species");
        }
        // Specific ethical matrix alignment checks
        require( isEthicalAmmoForSpecies(AmmoType::ShotgunBird4, 3) &&
                !isEthicalAmmoForSpecies(AmmoType::ShotgunBird4, 0) &&
                !isEthicalAmmoForSpecies(AmmoType::ShotgunBird4, 1) &&
                !isEthicalAmmoForSpecies(AmmoType::ShotgunBird4, 2),
                "#4 Birdshot ethical species mismatch");
        require( isEthicalAmmoForSpecies(AmmoType::Rifle3030Sub, 3) &&
                 isEthicalAmmoForSpecies(AmmoType::Rifle3030Sub, 1) &&
                !isEthicalAmmoForSpecies(AmmoType::Rifle3030Sub, 0) &&
                !isEthicalAmmoForSpecies(AmmoType::Rifle3030Sub, 2),
                ".30-30 Subsonic ethical species mismatch");
        require( isEthicalAmmoForSpecies(AmmoType::Rifle3030FN150, 1) &&
                 isEthicalAmmoForSpecies(AmmoType::Rifle3030FN150, 2) &&
                !isEthicalAmmoForSpecies(AmmoType::Rifle3030FN150, 0) &&
                !isEthicalAmmoForSpecies(AmmoType::Rifle3030FN150, 3),
                ".30-30 150gr FN ethical species mismatch");
        require( isEthicalAmmoForSpecies(AmmoType::Rifle3030SP170, 0) &&
                 isEthicalAmmoForSpecies(AmmoType::Rifle303SP180, 0) &&
                 isEthicalAmmoForSpecies(AmmoType::Rifle303Spitzer150, 0) &&
                 isEthicalAmmoForSpecies(AmmoType::ShotgunSlug, 0) &&
                !isEthicalAmmoForSpecies(AmmoType::ShotgunSlug, 3),
                "Big-game ethical species mismatch");
        require( isEthicalAmmoForSpecies(AmmoType::Rifle303FMJ174, 2) &&
                 isEthicalAmmoForSpecies(AmmoType::Rifle303FMJ174, 3) &&
                !isEthicalAmmoForSpecies(AmmoType::Rifle303FMJ174, 0),
                ".303 FMJ ethical species mismatch");
        require( isEthicalAmmoForSpecies(AmmoType::ShotgunBuck00, 1) &&
                 isEthicalAmmoForSpecies(AmmoType::ShotgunBuck00, 2) &&
                !isEthicalAmmoForSpecies(AmmoType::ShotgunBuck00, 0) &&
                !isEthicalAmmoForSpecies(AmmoType::ShotgunBuck00, 3),
                "00 Buckshot ethical species mismatch");

        // Penetration matrix against actual anatomy volumes across all 9 balanced loads
        auto evalLoad = [](int species, const MeshHit& mh, AmmoType ammo, float distM) {
            const auto& spec = ballisticSpec(ammo);
            float v = spec.muzzleSpeed * std::exp(-spec.drag * distM);
            float pen = effectivePenetrationCm(spec.penetrationCm, v, spec.muzzleSpeed);
            return evaluateImpact(species, mh, {v, spec.massGrams, pen, spec.woundRadius / 0.055f, 0.80f});
        };

        MeshHit stagShoulder{};
        stagShoulder.localEntry = {-0.24f, 0.69f, -0.18f};
        stagShoulder.localExit  = { 0.24f, 0.69f, -0.18f};
        stagShoulder.localDir   = {1.f, 0.f, 0.f};
        stagShoulder.bodyChordM = 0.48f;
        stagShoulder.pose       = fallbackAnatomyPose(0, Idle, 0.f);

        MeshHit doeThorax{};
        doeThorax.localEntry = {-0.18f, 0.77f, 0.01f};
        doeThorax.localExit  = { 0.18f, 0.77f, 0.01f};
        doeThorax.localDir   = {1.f, 0.f, 0.f};
        doeThorax.bodyChordM = 0.36f;
        doeThorax.pose       = fallbackAnatomyPose(1, Idle, 0.f);

        MeshHit boarShoulder{};
        boarShoulder.localEntry = {-0.24f, 0.46f, -0.14f};
        boarShoulder.localExit  = { 0.24f, 0.46f, -0.14f};
        boarShoulder.localDir   = {1.f, 0.f, 0.f};
        boarShoulder.bodyChordM = 0.48f;
        boarShoulder.pose       = fallbackAnatomyPose(2, Idle, 0.f);

        MeshHit rabbitChest{};
        rabbitChest.localEntry = {-0.07f, 0.125f, -0.02f};
        rabbitChest.localExit  = { 0.07f, 0.125f, -0.02f};
        rabbitChest.localDir   = {1.f, 0.f, 0.f};
        rabbitChest.bodyChordM = 0.14f;
        rabbitChest.pose       = fallbackAnatomyPose(3, Idle, 0.f);

        // #4 Birdshot stops shallow on stag & boar shoulder, drops rabbit cleanly
        TerminalResult birdStag = evalLoad(0, stagShoulder, AmmoType::ShotgunBird4, 15.f);
        TerminalResult birdBoar = evalLoad(2, boarShoulder, AmmoType::ShotgunBird4, 15.f);
        TerminalResult birdRab  = evalLoad(3, rabbitChest,  AmmoType::ShotgunBird4, 18.f);
        require(!birdStag.heartHit && !birdStag.leftLungHit && !birdStag.rightLungHit && !birdStag.exited,
                "#4 Birdshot wrongly penetrated stag shoulder into vitals");
        require(!birdBoar.heartHit && !birdBoar.leftLungHit && !birdBoar.rightLungHit && !birdBoar.exited,
                "#4 Birdshot wrongly penetrated boar shoulder into vitals");
        require(birdRab.heartHit || birdRab.leftLungHit || birdRab.rightLungHit,
                "#4 Birdshot failed to reach rabbit chest vitals at 18m");

        // .30-30 Subsonic drops rabbit cleanly, reaches close doe lungs, stops short on heavy boar shoulder
        TerminalResult subRab  = evalLoad(3, rabbitChest,  AmmoType::Rifle3030Sub, 25.f);
        TerminalResult subDoe  = evalLoad(1, doeThorax,    AmmoType::Rifle3030Sub, 30.f);
        TerminalResult subBoar = evalLoad(2, boarShoulder, AmmoType::Rifle3030Sub, 30.f);
        require(subRab.instantKill, ".30-30 Subsonic failed to drop rabbit cleanly at 25m");
        require(subDoe.leftLungHit || subDoe.rightLungHit || subDoe.heartHit,
                ".30-30 Subsonic failed to reach close doe broadside vitals at 30m");
        require(!subBoar.heartHit && !subBoar.leftLungHit && !subBoar.rightLungHit,
                ".30-30 Subsonic wrongly punched heavy boar shoulder shield");

        // Heavy loads punch boar shield & stag shoulder reliably
        for (AmmoType heavy : {AmmoType::ShotgunSlug, AmmoType::Rifle3030SP170,
                               AmmoType::Rifle303SP180, AmmoType::Rifle303FMJ174}) {
            float rangeM = (heavy == AmmoType::ShotgunSlug) ? 35.f : 65.f;
            TerminalResult rBoar = evalLoad(2, boarShoulder, heavy, rangeM);
            TerminalResult rStag = evalLoad(0, stagShoulder, heavy, rangeM);
            require(rBoar.heartHit || rBoar.leftLungHit || rBoar.rightLungHit,
                    "Heavy hunting load failed to penetrate boar shoulder into vitals");
            require(rStag.heartHit || rStag.leftLungHit || rStag.rightLungHit,
                    "Heavy hunting load failed to penetrate stag shoulder into vitals");
        }

        // Medium loads reliably reach broadside doe thorax vitals
        for (AmmoType med : {AmmoType::Rifle3030FN150, AmmoType::Rifle303Spitzer150, AmmoType::ShotgunBuck00}) {
            float rangeM = (med == AmmoType::ShotgunBuck00) ? 25.f : 75.f;
            TerminalResult rDoe = evalLoad(1, doeThorax, med, rangeM);
            require(rDoe.heartHit || rDoe.leftLungHit || rDoe.rightLungHit,
                    "Medium hunting load failed to reach broadside doe thorax vitals");
        }

        // Live Sim ethical tagging uses canonical isEthicalAmmoForSpecies
        {
            auto sim = single(0, ground(-3.f, -8.f));
            auto& stag = sim.animals[0];
            stag.yaw = 0.f;
            stag.state = Idle;
            Vec3 start = stag.p + Vec3{-1.2f, 0.72f, -0.05f};
            sim.fireBallistic(start, {1.f, 0.f, 0.f}, AmmoType::Rifle3030FN150, 0);
            sim.tick(1.f / 90.f, distantObserver, false, true);
            require(stag.woundedByPlayer && !stag.ethicalCaliber,
                    "Sim failed to mark .30-30 150gr FN on Stag as unethical via isEthicalAmmoForSpecies");
        }
        {
            auto sim = single(0, ground(-3.f, -8.f));
            auto& stag = sim.animals[0];
            stag.yaw = 0.f;
            stag.state = Idle;
            Vec3 start = stag.p + Vec3{-1.2f, 0.72f, -0.05f};
            sim.fireBallistic(start, {1.f, 0.f, 0.f}, AmmoType::Rifle3030SP170, 0);
            sim.tick(1.f / 90.f, distantObserver, false, true);
            require(stag.woundedByPlayer && stag.ethicalCaliber,
                    "Sim wrongly marked .30-30 170gr SP on Stag as unethical");
        }
    }

    // 2. generateQuestOffers(seed) produces 3 valid, distinct harvest quests
    {
        auto offers = generateQuestOffers(2026u);
        require(offers.size() == 3, "generateQuestOffers must return exactly 3 offers");
        std::set<std::string> titles;
        for (const auto& q : offers) {
            require(!q.title.empty() && !q.freeRoam, "Generated quest offer missing title or marked freeRoam");
            require(q.objectiveCount >= 1 && q.objectiveCount <= 2, "Quest objectiveCount out of range");
            require(q.rewardBonus > 0, "Quest offer rewardBonus must be positive");
            for (int i = 0; i < q.objectiveCount; ++i) {
                require(q.targetSpecies[i] >= 0 && q.targetSpecies[i] <= 4 && q.targetCount[i] >= 1,
                        "Quest offer targetSpecies or targetCount invalid");
            }
            titles.insert(q.title);
        }
        require(titles.size() == 3, "generateQuestOffers produced duplicate quests");
    }

    // 3. Active quest progression, completion rewardBonus, and Free Roam never auto-completes
    {
        auto sim = single(0, ground(-3.f, -8.f));
        sim.animals.clear();
        QuestOffer contract{"BOAR & HARE", {2, 3}, {1, 2}, 2, 260, false};
        sim.startQuest(contract);
        require(sim.activeQuest.active && !sim.activeQuest.freeRoam && !sim.activeQuest.completed &&
                sim.activeQuest.objectiveCount == 2 && sim.activeQuest.rewardBonus == 260,
                "Sim::startQuest failed to initialize activeQuest");

        auto addFallen = [&](int sp, Vec3 pos) {
            Animal a{};
            a.id = sim.nextAnimalId++;
            a.species = sp;
            a.p = a.goal = pos;
            a.state = Fall;
            a.woundedByPlayer = true;
            a.playerShots = 1;
            a.vitalStruck = true;
            a.ethicalCaliber = true;
            a.firstHitTime = 5.f;
            a.deathTime = 8.f;
            sim.animals.push_back(a);
        };

        // Non-matching species (Stag) does not advance Boar & Hare quest
        Vec3 p0 = ground(0.f, 0.f);
        addFallen(0, p0);
        require(sim.interact(p0 + Vec3{0.f, 1.6f, 0.f}), "Harvesting non-matching stag failed");
        require(sim.activeQuest.harvestedCount[0] == 0 && sim.activeQuest.harvestedCount[1] == 0 &&
                !sim.activeQuest.completed,
                "Non-matching harvest wrongly advanced quest");

        // Harvest 1 Boar + 1 Rabbit -> still incomplete
        Vec3 p1 = ground(10.f, 0.f);
        Vec3 p2 = ground(20.f, 0.f);
        Vec3 p3 = ground(30.f, 0.f);
        Vec3 p4 = ground(40.f, 0.f);
        addFallen(2, p1);
        addFallen(3, p2);
        addFallen(3, p3);
        addFallen(3, p4);

        require(sim.interact(p1 + Vec3{0.f, 1.6f, 0.f}), "Harvesting boar failed");
        require(sim.activeQuest.harvestedCount[0] == 1 && !sim.activeQuest.completed,
                "Boar harvest failed to advance objective 0");

        require(sim.interact(p2 + Vec3{0.f, 1.6f, 0.f}), "Harvesting 1st rabbit failed");
        require(sim.activeQuest.harvestedCount[1] == 1 && !sim.activeQuest.completed,
                "1st rabbit harvest failed to advance objective 1");

        int scoreBeforeFinal = sim.stats.huntScore;
        require(sim.interact(p3 + Vec3{0.f, 1.6f, 0.f}), "Harvesting 2nd rabbit failed");
        require(sim.activeQuest.harvestedCount[1] == 2 && sim.activeQuest.completed,
                "Final matching harvest failed to complete activeQuest");
        // Rabbit clean ethical kill = 60 + 50 + 40 + 25 = 175, plus 260 quest rewardBonus = 435
        require(sim.stats.huntScore == scoreBeforeFinal + 175 + 260,
                "Quest completion failed to award exact rewardBonus");

        int scoreAfterComplete = sim.stats.huntScore;
        require(sim.interact(p4 + Vec3{0.f, 1.6f, 0.f}), "Post-completion rabbit harvest failed");
        require(sim.stats.huntScore == scoreAfterComplete + 175,
                "Completed quest double-awarded rewardBonus on extra harvest");

        // Free Roam never auto-completes on harvests
        QuestOffer freeRoam{"FREE ROAM", {-1, -1}, {0, 0}, 0, 0, true};
        sim.startQuest(freeRoam);
        require(sim.activeQuest.active && sim.activeQuest.freeRoam && !sim.activeQuest.completed,
                "Free Roam quest init mismatch");
        Vec3 p5 = ground(50.f, 0.f);
        addFallen(1, p5);
        require(sim.interact(p5 + Vec3{0.f, 1.6f, 0.f}), "Free Roam doe harvest failed");
        require(!sim.activeQuest.completed, "Free Roam wrongly auto-completed on harvest");
    }

    // 4. Save/Load round-trip of spareBySlot[3], activeQuest, and blindIndex (+ legacy spareBySlot migration)
    {
        auto sim = single(1, ground(-3.f, -8.f));
        QuestOffer contract{"TIMBER HARVEST", {1, 3}, {1, 2}, 2, 220, false};
        sim.startQuest(contract);
        sim.activeQuest.harvestedCount[0] = 1;
        sim.activeQuest.harvestedCount[1] = 1;

        FirearmSystem fw;
        WeaponLoadoutConfig cfg{WeaponKind::BoltRifle, {10, 9, 6}};
        fw.applyHuntLoadout(cfg);
        fw.weapon(0).spareBySlot[0] = 4; fw.weapon(0).spareBySlot[1] = 5; fw.weapon(0).spareBySlot[2] = 2;
        fw.weapon(0).syncSpareTotal();

        SaveSnapshot snap;
        snap.playerPos = ground(15.f, -20.f);
        snap.startPos = ground(0.f, 0.f);
        snap.playerYaw = 1.25f;
        snap.equipped = 1;
        snap.braced = true;
        snap.blindIndex = 2;

        std::filesystem::path tmpPath = std::filesystem::temp_directory_path() / "alder_beck_quest_save_test.json";
        std::string err;
        require(saveGame(tmpPath.string(), snap, sim, fw, &err), "saveGame failed in quest/loadout round-trip test");

        SaveSnapshot loadedSnap{};
        Sim loadedSim(999u);
        FirearmSystem loadedFw;
        require(loadGame(tmpPath.string(), loadedSnap, loadedSim, loadedFw, &err),
                "loadGame failed in quest/loadout round-trip test");

        require(loadedSnap.blindIndex == 2, "Save/Load failed to round-trip SaveSnapshot::blindIndex");
        require(loadedSim.activeQuest.active && !loadedSim.activeQuest.freeRoam &&
                loadedSim.activeQuest.title == "TIMBER HARVEST" &&
                loadedSim.activeQuest.objectiveCount == 2 &&
                loadedSim.activeQuest.targetSpecies[0] == 1 && loadedSim.activeQuest.targetSpecies[1] == 3 &&
                loadedSim.activeQuest.targetCount[0] == 1 && loadedSim.activeQuest.targetCount[1] == 2 &&
                loadedSim.activeQuest.harvestedCount[0] == 1 && loadedSim.activeQuest.harvestedCount[1] == 1 &&
                loadedSim.activeQuest.rewardBonus == 220 && !loadedSim.activeQuest.completed,
                "Save/Load failed to round-trip Sim::activeQuest");

        for (int g = 0; g < 3; ++g) {
            for (int s = 0; s < 3; ++s) {
                require(loadedFw.weapon(g).spareBySlot[s] == fw.weapon(g).spareBySlot[s],
                        "Save/Load failed to round-trip FirearmState::spareBySlot");
            }
            require(loadedFw.weapon(g).spareAmmo == fw.weapon(g).spareAmmo,
                    "Save/Load spareAmmo out of sync with spareBySlot");
        }

        // Legacy compatibility: remove "spareBySlot" lines from JSON and verify loadGame migrates spareAmmo
        std::ifstream in(tmpPath);
        std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        in.close();
        size_t pos = 0;
        while ((pos = text.find("\"spareBySlot\"")) != std::string::npos) {
            size_t endBracket = text.find("],", pos);
            require(endBracket != std::string::npos, "Could not strip spareBySlot for legacy save test");
            text.erase(pos, endBracket + 2 - pos);
        }
        std::filesystem::path legacyPath = std::filesystem::temp_directory_path() / "alder_beck_legacy_save_test.json";
        {
            std::ofstream out(legacyPath, std::ios::binary | std::ios::trunc);
            out << text;
        }
        SaveSnapshot legSnap{};
        Sim legSim(777u);
        FirearmSystem legFw;
        require(loadGame(legacyPath.string(), legSnap, legSim, legFw, &err),
                "loadGame failed on legacy save lacking spareBySlot");
        int boltSlot = beltSlotForAmmo(legFw.weapon(1).selectedAmmo);
        require(legFw.weapon(1).spareBySlot[boltSlot] == fw.weapon(1).spareAmmo &&
                legFw.weapon(1).spareAmmo == fw.weapon(1).spareAmmo,
                "Legacy save migration failed to map spareAmmo into spareBySlot[selectedSlot]");

        std::error_code ec;
        std::filesystem::remove(tmpPath, ec);
        std::filesystem::remove(legacyPath, ec);
    }
}

void testRiverCrossingAndSlowWading() {
    // Non-ford river stretch at z = 105 (nearest dry fords are z = -39 and z = 238).
    constexpr float zTest = 105.f;
    Vec3 westBank = vhunt::waterBank(zTest);
    Vec3 eastBank = vhunt::eastWaterBank(zTest);
    Vec3 startWest = ground(westBank.x - 3.f, zTest);
    Vec3 hunterPos = ground(westBank.x - 20.f, zTest) + Vec3{0.f, 1.6f, 0.f};
    Vec3 farEastGoal = ground(eastBank.x + 42.f, zTest);

    // 1. Fleeing Stag, Doe, Boar, Red Fox, and Brown Bear smoothly wade across the non-ford creek
    //    at slow pace and emit WaterSplashEvent within 65m of the hunter without stalling on the bank.
    for (int sp : {0, 1, 2, 4, 5}) {
        auto sim = single(sp, startWest);
        sim.autoTime = false;
        sim.autoWeather = false;
        auto& a = sim.animals[0];
        // For Bear (5), keep unwounded and observer at ~33m so Bear flees east across creek rather than charging west.
        Vec3 obsPos = (sp == 5) ? (ground(westBank.x - 36.f, zTest) + Vec3{0.f, 1.6f, 0.f}) : hunterPos;
        if (sp != 5) {
            a.woundedByPlayer = true;
            a.trauma = 0.20f;
            a.mobility = 0.80f;
            a.bleed = 0.002f;
        }
        a.fear = 25.f;
        a.threat = obsPos;
        a.displaced = true;
        a.home = farEastGoal;

        bool enteredWater = false;
        bool emittedSplash = false;
        bool reachedEastBank = false;
        float wetDist = 0.f, wetTime = 0.f;
        float dryDist = 0.f, dryTime = 0.f;

        for (int i = 0; i < 300; ++i) { // 30s
            Vec3 prev = a.p;
            float prevWd = vhunt::waterDepth(prev.x, prev.z);
            sim.tick(step, obsPos, 1.0f, Stance::Standing);
            float moved = planar(a.p, prev);
            if (prevWd > 0.35f) {
                enteredWater = true;
                wetDist += moved;
                wetTime += step;
            } else if (prevWd == 0.f && a.state == Run) {
                dryDist += moved;
                dryTime += step;
            }
            if (!sim.animalSplashes.empty()) emittedSplash = true;
            if (a.p.x > eastBank.x + 2.f && !vhunt::inWater(a.p.x, a.p.z)) {
                reachedEastBank = true;
                break;
            }
        }
        require(enteredWater, "Fleeing stag/doe/boar/fox/bear failed to enter shallow creek at non-ford crossing");
        require(reachedEastBank, "Fleeing stag/doe/boar/fox/bear stalled at river bank instead of reaching far shore");
        require(emittedSplash, "Wading stag/doe/boar/fox/bear failed to emit WaterSplashEvent within 65m");
        if (wetTime > 0.25f && dryTime > 0.25f) {
            float wetSpeed = wetDist / wetTime;
            float drySpeed = dryDist / dryTime;
            require(wetSpeed < drySpeed * 0.72f, "Wading speed across creek was not slowed relative to dry ground");
        }
    }

    // 2. Rabbit refuses to enter creek water even when startled right at the riverbank.
    {
        auto sim = single(3, startWest);
        sim.autoTime = false;
        sim.autoWeather = false;
        auto& rab = sim.animals[0];
        rab.fear = 18.f;
        rab.threat = hunterPos;
        rab.home = ground(westBank.x - 4.f, zTest + 16.f);
        for (int i = 0; i < 150; ++i) {
            sim.tick(step, hunterPos, 1.0f, Stance::Standing);
            require(vhunt::waterDepth(rab.p.x, rab.p.z) == 0.f,
                    "Rabbit wrongly waded into creek water");
        }
    }
}

void testHuntingLureAI() {
    // Place hunter in open Alder Meadow (-5, -8) and calm wildlife ~55m south on clear walkable ground.
    Vec3 callOrigin = ground(-5.f, -8.f) + Vec3{0.f, 1.55f, 0.f};
    Vec3 stagStart  = ground(-5.f, 47.f);
    while (!vhunt::walkable(stagStart.x, stagStart.z)) stagStart = ground(stagStart.x - 2.f, stagStart.z);

    // 1. Calm stag hears matching Deer lure (mode=0), pauses in Alert, then walks cautiously
    //    toward a target 14..22m short of origin (stopping at shooting range, never into player).
    {
        auto sim = single(0, stagStart);
        sim.autoTime = false;
        sim.autoWeather = false;
        sim.weather.wind = {};
        sim.weather.rain = 0.f;
        sim.weather.gust = 0.f;
        auto& stag = sim.animals[0];
        stag.pause = 20.f;
        float d0 = planar(stag.p, callOrigin);
        int heard = sim.useLure(callOrigin, 0, true);
        require(heard == 1 && stag.lureActive && stag.state == Alert,
                "Calm stag failed to hear matching Deer lure and enter Alert");
        float tgtDist = planar(stag.lureTarget, callOrigin);
        require(tgtDist >= 12.f && tgtDist <= 26.f,
                "Lure investigation target was not 14..22m short of call origin");

        // Tick with distant observer so player visibility doesn't spook the approaching stag.
        bool walkedToward = false;
        for (int i = 0; i < 450; ++i) { // 45s
            quietTick(sim);
            if (stag.state == Walk && stag.lureActive) walkedToward = true;
            if (!stag.lureActive && walkedToward) break;
        }
        float dEnd = planar(stag.p, callOrigin);
        require(walkedToward && dEnd < d0 - 12.f && dEnd >= 11.5f,
                "Lured stag failed to approach cautiously and stop short of call origin");
    }

    // 2. Fleeing, wounded, or high-suspicion animals ignore the lure.
    {
        auto sim = single(0, stagStart);
        sim.autoTime = false;
        sim.weather.wind = {};
        sim.weather.rain = 0.f;
        auto& stag = sim.animals[0];
        stag.fear = 8.f;
        stag.state = Run;
        require(sim.useLure(callOrigin, 0, true) == 0 && !stag.lureActive,
                "Fleeing stag wrongly reacted to lure");

        stag.fear = 0.f;
        stag.state = Idle;
        stag.woundedByPlayer = true;
        require(sim.useLure(callOrigin, 0, true) == 0 && !stag.lureActive,
                "Wounded stag wrongly reacted to lure");

        stag.woundedByPlayer = false;
        stag.suspicion = 0.80f * stag.nerve;
        require(sim.useLure(callOrigin, 0, true) == 0 && !stag.lureActive,
                "High-suspicion stag wrongly reacted to lure");
    }

    // 3. Species-specific Deer (0) & Boar (1) lures: Deer pulls Stag/Doe & ignores Boar/Rabbit;
    //    Boar pulls Boar & ignores Stag/Doe/Rabbit; Rabbit ignores both.
    {
        auto stagSim = single(0, stagStart);
        stagSim.autoTime = false;
        stagSim.autoWeather = false;
        stagSim.weather.wind = {};
        stagSim.weather.rain = 0.f;
        stagSim.weather.gust = 0.f;
        require(stagSim.useLure(callOrigin, 1, true) == 0 && !stagSim.animals[0].lureActive,
                "Stag wrongly reacted to Boar lure");

        auto doeSim = single(1, stagStart);
        doeSim.autoTime = false;
        doeSim.autoWeather = false;
        doeSim.weather.wind = {};
        doeSim.weather.rain = 0.f;
        doeSim.weather.gust = 0.f;
        require(doeSim.useLure(callOrigin, 1, true) == 0 && !doeSim.animals[0].lureActive,
                "Doe wrongly reacted to Boar lure");
        require(doeSim.useLure(callOrigin, 0, false) == 1 && doeSim.animals[0].lureActive,
                "Calm doe failed to react to matching Deer lure");

        auto boarSim = single(2, stagStart);
        boarSim.autoTime = false;
        boarSim.autoWeather = false;
        boarSim.weather.wind = {};
        boarSim.weather.rain = 0.f;
        boarSim.weather.gust = 0.f;
        require(boarSim.useLure(callOrigin, 0, true) == 0 && !boarSim.animals[0].lureActive,
                "Boar wrongly reacted to Deer lure");
        require(boarSim.useLure(callOrigin, 1, false) == 1 && boarSim.animals[0].lureActive,
                "Calm boar failed to react to matching Boar lure");

        auto rabSim = single(3, stagStart);
        rabSim.autoTime = false;
        rabSim.autoWeather = false;
        rabSim.weather.wind = {};
        rabSim.weather.rain = 0.f;
        rabSim.weather.gust = 0.f;
        require(rabSim.useLure(callOrigin, 0, true) == 0 && rabSim.useLure(callOrigin, 1, true) == 0 &&
                !rabSim.animals[0].lureActive,
                "Rabbit wrongly reacted to Deer or Boar lure");
    }

    // 4. Rapid over-calling spam (>= 3 calls inside 20s) spikes suspicion & wariness instead of attracting.
    {
        auto sim = single(1, stagStart);
        sim.autoTime = false;
        sim.autoWeather = false;
        sim.weather.wind = {};
        sim.weather.rain = 0.f;
        sim.weather.gust = 0.f;
        auto& doe = sim.animals[0];
        require(sim.useLure(callOrigin, 0, false) == 1 && doe.lureActive, "1st lure call failed");
        require(sim.useLure(callOrigin, 0, false) == 1 && doe.lureActive, "2nd lure call failed");
        float suspBefore = doe.suspicion;
        require(sim.useLure(callOrigin, 0, false) == 1, "3rd spam call did not register");
        require(!doe.lureActive && doe.waryTimer >= 20.f && doe.suspicion > suspBefore + 0.20f,
                "Rapid lure spam failed to cancel attraction and raise wariness/suspicion");
    }
}

void testPredatorsFoxAndBear() {
    // 1. All 9 ammo loads tested against Fox (species 4) & Bear (species 5) pose-tracked anatomy
    {
        auto evalLoad = [](int species, const MeshHit& mh, AmmoType ammo, float distM) {
            const auto& spec = ballisticSpec(ammo);
            float v = spec.muzzleSpeed * std::exp(-spec.drag * distM);
            float pen = effectivePenetrationCm(spec.penetrationCm, v, spec.muzzleSpeed);
            return evaluateImpact(species, mh, {v, spec.massGrams, pen, spec.woundRadius / 0.055f, 0.80f});
        };

        // Bear broadside behind-the-shoulder vital shot (clears shoulder blade into Lungs & Heart)
        MeshHit bearChest{};
        bearChest.localEntry = {-0.38f, 0.70f, -0.15f};
        bearChest.localDir = {1.f, 0.f, 0.f};
        bearChest.bodyChordM = 0.76f;
        bearChest.localExit = {0.38f, 0.70f, -0.15f};
        bearChest.pose = fallbackAnatomyPose(5, 0, 0.f);

        // Bear frontal/broadside cranium shot into Brain (Y=0.99, Z=-0.69)
        MeshHit bearHead{};
        bearHead.localEntry = {-0.14f, 0.99f, -0.69f};
        bearHead.localDir = {1.f, 0.f, 0.f};
        bearHead.bodyChordM = 0.28f;
        bearHead.localExit = {0.14f, 0.99f, -0.69f};
        bearHead.pose = fallbackAnatomyPose(5, 0, 0.f);

        // Fox broadside thorax shot into Heart/Lungs (Y=0.25, Z=-0.17)
        MeshHit foxChest{};
        foxChest.localEntry = {-0.12f, 0.25f, -0.17f};
        foxChest.localDir = {1.f, 0.f, 0.f};
        foxChest.bodyChordM = 0.24f;
        foxChest.localExit = {0.12f, 0.25f, -0.17f};
        foxChest.pose = fallbackAnatomyPose(4, 0, 0.f);

        // Heavy Bear-ranked loads penetrate cleanly into Bear Heart/Lungs AND Bear Brain
        for (AmmoType heavy : {AmmoType::Rifle3030SP170, AmmoType::Rifle303SP180,
                               AmmoType::Rifle303FMJ174, AmmoType::ShotgunSlug}) {
            require(isEthicalAmmoForSpecies(heavy, 5), "Heavy bear load must be ethical for Bear");
            TerminalResult rChest = evalLoad(5, bearChest, heavy, 35.f);
            require(rChest.heartHit || rChest.leftLungHit || rChest.rightLungHit,
                    "Bear-ranked heavy load failed to penetrate Bear thorax vitals");
            TerminalResult rHead = evalLoad(5, bearHead, heavy, 25.f);
            require(rHead.instantKill, "Bear-ranked heavy load failed to penetrate Bear cranium/brain at 25m");
        }
        // Light loads fail Bear ethics and fail to reach deep Bear Heart/Brain
        for (AmmoType light : {AmmoType::ShotgunBird4, AmmoType::Rifle3030Sub}) {
            require(!isEthicalAmmoForSpecies(light, 5), "Light load wrongly marked ethical for Bear");
            TerminalResult rChest = evalLoad(5, bearChest, light, 25.f);
            require(!rChest.heartHit, "Light load wrongly reached Bear heart through deep chest");
            TerminalResult rHead = evalLoad(5, bearHead, light, 25.f);
            require(!rHead.instantKill, "Light load wrongly penetrated thick Bear skull into brain");
        }
        // Fox-ranked loads are ethical for Fox and strike Fox vitals cleanly
        for (AmmoType foxAmmo : {AmmoType::Rifle3030Sub, AmmoType::Rifle303FMJ174, AmmoType::ShotgunBuck00}) {
            require(isEthicalAmmoForSpecies(foxAmmo, 4), "Fox-ranked load must be ethical for Red Fox");
            TerminalResult rFox = evalLoad(4, foxChest, foxAmmo, 25.f);
            require(rFox.heartHit || rFox.leftLungHit || rFox.rightLungHit,
                    "Fox-ranked load failed to strike Fox thorax vitals");
        }
    }

    // 2. Red Fox small-predator AI: stalks active Rabbit, Rabbit detects Fox (<16m) & bolts to warren; Fox never assaults player
    {
        Sim sim(6401, BearSpawnMode::None);
        int foxCount = 0;
        for (const auto& a : sim.animals) if (a.species == 4) ++foxCount;
        require(foxCount == 3, "Expected 3 solitary Red Foxes in reserve");

        sim.animals.clear();
        sim.marks.clear();
        sim.autoTime = false;
        sim.autoWeather = false;
        sim.hour = 6.5f;
        sim.weather.wind = {};
        sim.weather.rain = 0.f;

        Vec3 base = ground(-180.f, -150.f);
        Animal fox{};
        fox.id = sim.nextAnimalId++;
        fox.species = 4;
        fox.p = fox.goal = fox.home = fox.forage = fox.nativeHome = fox.nativeForage = fox.progressOrigin = base;
        fox.hunger = 0.7f;
        fox.nerve = 1.f;
        fox.vitality = 0.6f;

        Animal rab{};
        rab.id = sim.nextAnimalId++;
        rab.species = 3;
        rab.p = rab.goal = rab.forage = rab.nativeForage = rab.progressOrigin = ground(base.x + 19.f, base.z);
        rab.home = rab.nativeHome = ground(base.x + 31.f, base.z);
        rab.pause = 25.f;
        rab.nerve = 1.f;
        rab.vitality = 0.6f;
        sim.animals = {fox, rab};

        bool rabSpookedByFox = false;
        bool rabHidAtWarren = false;
        for (int i = 0; i < 240; ++i) {
            sim.tick(0.25f, distantObserver, false, true);
            const auto& r = sim.animals[1];
            if (r.fear > 0.f || r.state == Run) rabSpookedByFox = true;
            if (rabSpookedByFox && planar(r.p, r.home) < 1.2f && (r.state == LayDown || r.state == Rest)) {
                rabHidAtWarren = true;
                break;
            }
        }
        require(rabSpookedByFox && rabHidAtWarren, "Rabbit failed to detect stalking Red Fox and retreat to warren");

        // Fox confronted close by player flees and NEVER assaults or mauls player
        Vec3 nearPlayer = ground(sim.animals[0].p.x - 8.f, sim.animals[0].p.z) + Vec3{0.f, 1.6f, 0.f};
        for (int i = 0; i < 40; ++i) sim.tick(0.15f, nearPlayer, 2.4f, Stance::Standing);
        require(!sim.playerMauled && !sim.bearAssaultActive && sim.animals[0].assaultState == AssaultState::None,
                "Red Fox wrongly assaulted player");
    }

    // 3. Bear single-trophy cap, Free Roam non-guarantee, GuaranteedQuest & None modes
    {
        int freeRoamWithBear = 0;
        for (std::uint32_t seed = 1001u; seed < 1031u; ++seed) {
            Sim fr(seed, BearSpawnMode::RandomFreeRoam);
            int bears = 0;
            for (const auto& a : fr.animals) if (a.species == 5) ++bears;
            require(bears <= 1, "RandomFreeRoam spawned more than 1 Brown Bear");
            if (bears == 1) ++freeRoamWithBear;
        }
        require(freeRoamWithBear > 0 && freeRoamWithBear < 30,
                "RandomFreeRoam Bear spawn must be probabilistic (neither 0% nor 100%)");

        for (std::uint32_t seed : {101u, 202u, 303u, 404u}) {
            Sim qSim(seed, BearSpawnMode::GuaranteedQuest);
            int qBears = 0;
            for (const auto& a : qSim.animals) if (a.species == 5) ++qBears;
            require(qBears == 1, "GuaranteedQuest failed to spawn exactly 1 Brown Bear");

            Sim nSim(seed, BearSpawnMode::None);
            int nBears = 0;
            for (const auto& a : nSim.animals) if (a.species == 5) ++nBears;
            require(nBears == 0, "BearSpawnMode::None wrongly spawned a Brown Bear");
        }
    }

    // 4. Bear Assault State Machine:
    //    (A) Wounded provocation -> immediate Charge -> playerMauled
    //    (B) Close Warning -> back away stands down vs stay close -> Charge -> playerMauled
    //    (C) Lethal shot mid-charge stops assault cleanly (!playerMauled, !bearAssaultActive)
    {
        auto makeBearSim = [](Vec3 bearPos) {
            Sim sim(6401, BearSpawnMode::None);
            sim.animals.clear();
            sim.marks.clear();
            sim.autoTime = false;
            sim.autoWeather = false;
            sim.hour = 9.0f;
            sim.weather.wind = {};
            sim.weather.rain = 0.f;
            Animal bear{};
            bear.id = sim.nextAnimalId++;
            bear.species = 5;
            bear.p = bear.goal = bear.home = bear.forage = bear.nativeHome = bear.nativeForage = bear.progressOrigin = bearPos;
            bear.yaw = 0.f;
            bear.nerve = 1.1f;
            bear.vitality = 0.85f;
            bear.pause = 30.f;
            sim.animals.push_back(bear);
            return sim;
        };

        Vec3 bearStart = ground(-5.f, -20.f);
        Vec3 hunterPos = ground(-5.f, -4.f) + Vec3{0.f, 1.6f, 0.f}; // 16m south of bear

        // (A) Non-fatal hit provokes immediate charge & maul
        {
            Sim sim = makeBearSim(bearStart);
            // Fire a light subsonic flesh shot into bear hip/flank to wound without instant-kill
            Vec3 aimPos = bearStart + Vec3{0.20f, 0.65f, 0.35f};
            Vec3 shotDelta = aimPos - hunterPos;
            Vec3 shotDir = shotDelta * (1.f / iron::length(shotDelta));
            sim.fireBallistic(hunterPos, shotDir, AmmoType::Rifle3030Sub, 0);
            bool sawCharge = false, sawRoar = false;
            for (int i = 0; i < 160 && !sim.playerMauled; ++i) {
                sim.tick(0.05f, hunterPos, 0.f, Stance::Standing);
                if (sim.bearAssaultActive || sim.animals[0].assaultState == AssaultState::Charging) sawCharge = true;
                for (const auto& ev : sim.animalSounds)
                    if (ev.species == 5 && ev.alarm) sawRoar = true;
            }
            require(sawCharge && sawRoar && sim.playerMauled,
                    "Wounded Bear failed to roar, charge, and maul stationary hunter");
        }

        // (B) Uninjured close encounter -> Warning -> backing away stands down; staying close -> Charge -> maul
        {
            Sim sim = makeBearSim(bearStart);
            Vec3 warnEye = ground(-5.f, -1.f) + Vec3{0.f, 1.6f, 0.f}; // 19m away
            bool sawWarning = false, sawWoof = false;
            for (int i = 0; i < 12; ++i) {
                sim.tick(0.1f, warnEye, 1.8f, Stance::Standing);
                if (sim.animals[0].assaultState == AssaultState::Warning) sawWarning = true;
                for (const auto& ev : sim.animalSounds)
                    if (ev.species == 5 && !ev.alarm) sawWoof = true;
            }
            require(sawWarning && sawWoof && !sim.playerMauled,
                    "Close uninjured Bear failed to issue Warning woof before charging");

            // Back away calmly past 30m -> Bear stands down
            Vec3 safeEye = ground(-5.f, 14.f) + Vec3{0.f, 1.6f, 0.f}; // 34m away
            for (int i = 0; i < 10; ++i) sim.tick(0.1f, safeEye, 1.5f, Stance::Standing);
            require(sim.animals[0].assaultState == AssaultState::None && !sim.playerMauled,
                    "Bear failed to stand down when hunter backed away past 28m");

            // Now hold ground face-to-face at 19m past warning duration -> commits to Charge & mauls
            Sim sim2 = makeBearSim(bearStart);
            sim2.animals[0].yaw = iron::pi; // facing +Z directly toward hunter at 19m
            bool sawWarn2 = false, sawCharge2 = false;
            for (int i = 0; i < 180 && !sim2.playerMauled; ++i) {
                sim2.tick(0.05f, warnEye, 0.f, Stance::Standing);
                if (sim2.animals[0].assaultState == AssaultState::Warning) sawWarn2 = true;
                if (sim2.animals[0].assaultState == AssaultState::Charging) sawCharge2 = true;
            }
            require(sawWarn2 && sawCharge2 && sim2.playerMauled,
                    "Cornered Bear failed to escalate Warning to Charge and maul");
        }

        // (C) Lethal shot mid-charge stops assault cleanly (!playerMauled, !bearAssaultActive)
        {
            Sim sim = makeBearSim(bearStart);
            auto& bear = sim.animals[0];
            bear.assaultState = AssaultState::Charging;
            bear.assaultTimer = 15.f;
            sim.tick(0.05f, hunterPos, 0.f, Stance::Standing);
            require(sim.bearAssaultActive && !sim.playerMauled, "Bear should be actively charging");

            // Place lethal .303 180gr SP straight into charging Bear's brain/head
            Vec3 brainWorld = bear.p + Vec3{0.f, 0.99f, 0.69f}; // bear yaw faces +Z toward hunter
            // Direct anatomy contact ensures exact head hit regardless of heading
            sim.anatomyContact = [](const Animal& a, Vec3 from, Vec3 to) -> std::optional<MeshHit> {
                (void)a;
                Vec3 d = to - from;
                float len = iron::length(d);
                if (len < 1e-4f) return std::nullopt;
                MeshHit mh{};
                mh.tEnter = 0.5f;
                mh.tExit = 0.6f;
                mh.localEntry = {-0.14f, 0.99f, -0.69f};
                mh.localDir = {1.f, 0.f, 0.f};
                mh.bodyChordM = 0.28f;
                mh.localExit = {0.14f, 0.99f, -0.69f};
                mh.pose = fallbackAnatomyPose(5, int(a.state), a.time);
                return mh;
            };
            Vec3 headDelta = brainWorld - hunterPos;
            sim.fireBallistic(hunterPos, headDelta * (1.f / iron::length(headDelta)), AmmoType::Rifle303SP180, 1);
            for (int i = 0; i < 20; ++i) sim.tick(0.05f, hunterPos, 0.f, Stance::Standing);
            require(sim.animals[0].state == Fall && !sim.bearAssaultActive && !sim.playerMauled,
                    "Lethal shot mid-charge failed to stop Bear assault cleanly");
        }
    }

    // 5. Quest-aware Map Markings: Fox Quest Circle, Bear Quest VagueCross (stationary) & Free-Roam Bear Exclusion
    {
        // (a) Free Roam & non-Bear quest emit ZERO Bear zones even when a Bear is alive on the reserve
        Sim qSim(6401, BearSpawnMode::GuaranteedQuest);
        auto zones = qSim.gameZones();
        require(!zones.empty(), "Expected habitat zones in reserve");
        for (const auto& z : zones) {
            require(z.species != 5, "Brown Bear MUST NEVER appear in Sim::gameZones() without Bear quest");
        }
        qSim.startQuest(generateFreeRoamOffer(6401u));
        for (const auto& z : qSim.gameZones()) {
            require(z.species != 5, "Free Roam wrongly emitted a Bear map marker");
        }
        qSim.startQuest({"TROPHY STAG", {0, -1}, {1, 0}, 1, 240, false});
        for (const auto& z : qSim.gameZones()) {
            require(z.species != 5, "Non-Bear quest wrongly emitted a Bear map marker");
        }

        // (b) Active Red Fox quest guarantees at least one FOX Circle zone on the full reserve map
        qSim.startQuest({"RED FOX STALK", {4, -1}, {1, 0}, 1, 200, false});
        auto foxQuestZones = qSim.gameZones();
        bool hasFoxCircle = std::any_of(foxQuestZones.begin(), foxQuestZones.end(), [](const GameZone& z) {
            return z.species == 4 && z.markKind == ZoneMarkKind::Circle;
        });
        require(hasFoxCircle, "Active Red Fox quest failed to guarantee a FOX circle on Sim::gameZones()");

        // (c) Active Bear quest emits a stationary VagueCross offset 35..65m from bear.nativeHome (NEVER tracks live a.p)
        qSim.startQuest({"APEX TROPHY", {5, -1}, {1, 0}, 1, 450, false});
        Animal* bearPtr = nullptr;
        for (auto& a : qSim.animals) if (a.species == 5) { bearPtr = &a; break; }
        require(bearPtr != nullptr, "Expected live Bear in GuaranteedQuest reserve");
        auto bearZones1 = qSim.gameZones();
        GameZone cross1{};
        int bearMarkCount = 0;
        for (const auto& z : bearZones1) {
            if (z.species == 5) {
                ++bearMarkCount;
                cross1 = z;
            }
        }
        require(bearMarkCount == 1 && cross1.markKind == ZoneMarkKind::VagueCross,
                "Active Bear quest must emit exactly one VagueCross Bear marker");
        float dFromHome = std::hypot(cross1.x - bearPtr->nativeHome.x, cross1.z - bearPtr->nativeHome.z);
        require(dFromHome >= 30.f && dFromHome <= 70.f,
                "Bear VagueCross marker was not broadly offset (~35..65m) from bear.nativeHome");
        // Move live bear 120m away -> VagueCross coordinates MUST stay completely stationary!
        bearPtr->p = ground(std::clamp(bearPtr->p.x + 120.f, -500.f, 500.f), bearPtr->p.z);
        bearPtr->forage = bearPtr->p;
        auto bearZones2 = qSim.gameZones();
        GameZone cross2{};
        for (const auto& z : bearZones2) if (z.species == 5) cross2 = z;
        require(std::abs(cross2.x - cross1.x) < 1e-3f && std::abs(cross2.z - cross1.z) < 1e-3f,
                "Bear VagueCross marker wrongly live-tracked moving bear instead of anchoring to nativeHome");

        // Bear-only reserve without Bear quest still produces ZERO zones
        Sim bearOnly(6401, BearSpawnMode::GuaranteedQuest);
        std::erase_if(bearOnly.animals, [](const Animal& a) { return a.species != 5; });
        require(bearOnly.animals.size() == 1 && bearOnly.gameZones().empty(),
                "Bear-only reserve without Bear quest wrongly produced a map GameZone");

        // Fox-only reserve produces Fox (species 4) map zone
        Sim foxOnly(6401, BearSpawnMode::None);
        std::erase_if(foxOnly.animals, [](const Animal& a) { return a.species != 4; });
        auto foxZones = foxOnly.gameZones();
        require(!foxZones.empty() && std::all_of(foxZones.begin(), foxZones.end(),
                [](const GameZone& z) { return z.species == 4; }),
                "Red Fox failed to appear in Sim::gameZones()");
    }

    // 6. Master Quest Gating: 0 Bear quests when !masterUnlocked across 100 seeds; Master ALWAYS gets Bear quest
    {
        bool sawFoxRegular = false;
        for (std::uint32_t seed = 1u; seed <= 100u; ++seed) {
            auto offers = generateQuestOffers(seed, false);
            require(offers.size() == 3, "Non-master generateQuestOffers must return 3 offers");
            for (const auto& q : offers) {
                for (int i = 0; i < q.objectiveCount; ++i) {
                    require(q.targetSpecies[i] != 5, "Non-master hunter was wrongly offered a Bear quest");
                    if (q.targetSpecies[i] == 4) sawFoxRegular = true;
                }
            }
        }
        require(sawFoxRegular, "Regular quest pool never offered a Red Fox contract across 100 seeds");

        for (std::uint32_t seed = 1u; seed <= 20u; ++seed) {
            auto offers = generateQuestOffers(seed, true, false);
            require(offers.size() == 3, "Master generateQuestOffers must return 3 offers");
            bool hasBear = false;
            bool hasAdverseNonBear = false;
            for (const auto& q : offers) {
                bool qBear = false;
                for (int i = 0; i < q.objectiveCount; ++i) {
                    if (q.targetSpecies[i] == 5) qBear = true;
                }
                if (qBear) hasBear = true;
                else if (q.adverseConditions) hasAdverseNonBear = true;
            }
            require(hasBear, "Master hunter (before Bear completion) was not offered pinned Brown Bear quest");
            require(hasAdverseNonBear, "Master hunter (before Bear completion) lacked higher-reward adverse non-Bear quest");
        }
    }

    // 7. Randomized Free Roam conditions, Sim::applyConditions, Adverse High-Reward & Post-Bear Rotation
    {
        // Free Roam randomizes startHour (05:30..19:30) and WeatherPreset across seeds
        std::set<int> frPresets;
        float minH = 24.f, maxH = 0.f;
        for (std::uint32_t seed = 100u; seed < 140u; ++seed) {
            auto fr = generateFreeRoamOffer(seed);
            require(fr.freeRoam && fr.startHour >= 5.49f && fr.startHour <= 19.51f,
                    "generateFreeRoamOffer out-of-range hour or not freeRoam");
            frPresets.insert(static_cast<int>(fr.weatherPreset));
            minH = std::min(minH, fr.startHour);
            maxH = std::max(maxH, fr.startHour);
        }
        require(frPresets.size() >= 4 && (maxH - minH) >= 6.f,
                "generateFreeRoamOffer failed to diversify weather presets and start hours");

        // Sim::applyConditions sets exact hour, locks autoTime/autoWeather, and applies weather physics
        {
            Sim cSim(6401, BearSpawnMode::None);
            cSim.applyConditions(13.25f, WeatherPreset::HeavyRain);
            require(!cSim.autoTime && !cSim.autoWeather && std::abs(cSim.hour - 13.25f) < 0.01f &&
                    cSim.weather.rain > 0.45f, "Sim::applyConditions failed for HeavyRain");
            cSim.applyConditions(10.0f, WeatherPreset::ClearFair);
            require(std::abs(cSim.hour - 10.0f) < 0.01f && cSim.weather.rain < 0.01f && cSim.weather.fog < 0.02f,
                    "Sim::applyConditions failed for ClearFair");
            cSim.applyConditions(7.0f, WeatherPreset::DenseFog);
            require(cSim.weather.fog > 0.45f && cSim.weather.rain < 0.01f,
                    "Sim::applyConditions failed for DenseFog");
        }

        // Non-Master always gets 2 regular species-ideal (!adverseConditions, fair weather) + 1 adverse high-reward
        for (std::uint32_t seed = 1u; seed <= 30u; ++seed) {
            auto offers = generateQuestOffers(seed, false, false);
            require(offers.size() == 3, "Non-master offers size != 3");
            require(!offers[0].adverseConditions && !isAdverseWeather(offers[0].weatherPreset) &&
                    !offers[1].adverseConditions && !isAdverseWeather(offers[1].weatherPreset),
                    "Regular non-Master quest slots wrongly assigned adverse weather");
            require(offers[2].adverseConditions && isAdverseWeather(offers[2].weatherPreset) &&
                    offers[2].rewardBonus >= 290,
                    "Non-Master Slot 2 failed to provide guaranteed higher-reward adverse non-Bear quest");
        }

        // Post-completion Bear rotation (masterUnlocked=true, bearQuestCompleted=true):
        // Bear rotates organically into Slot 2 (appears on > 0 and < 40 of 40 seeds),
        // with adverse non-Bear high-reward quests on the remaining seeds!
        int postBearCount = 0, postAdverseNonBearCount = 0;
        for (std::uint32_t seed = 500u; seed < 540u; ++seed) {
            auto offers = generateQuestOffers(seed, true, true);
            require(offers.size() == 3, "Post-Bear Master offers size != 3");
            require(!offers[0].adverseConditions && !isAdverseWeather(offers[0].weatherPreset) &&
                    !offers[1].adverseConditions && !isAdverseWeather(offers[1].weatherPreset),
                    "Post-Bear regular slots wrongly assigned adverse weather");
            require(offers[2].adverseConditions && isAdverseWeather(offers[2].weatherPreset),
                    "Post-Bear Slot 2 must be an adverse high-reward rotation contract");
            bool slot2Bear = (offers[2].objectiveCount >= 1 && offers[2].targetSpecies[0] == 5);
            if (slot2Bear) ++postBearCount;
            else ++postAdverseNonBearCount;
        }
        require(postBearCount > 0 && postBearCount < 40 && postAdverseNonBearCount > 0,
                "Post-completion Bear quest failed to rotate organically with adverse non-Bear high-reward quests");
    }
}

void testTrackPersistenceBloodAndGrace() {
    // 1. Immediate hit-site blood on DarkVisceral (gut/liver) AND LightFlesh hits
    auto hitCheck = [](Vec3 localOffset, BloodKind expectedBlood) {
        auto sim = single(0, ground(0.f, -25.f));
        sim.autoTime = false;
        sim.autoWeather = false;
        sim.marks.clear();
        auto& stag = sim.animals[0];
        stag.yaw = iron::pi * .5f; // broadside facing -X so +X/+Z maps cleanly
        stag.state = Idle;
        stag.pause = 30.f;
        // Aim from +Z (side of stag) into desired anatomical local offset
        Vec3 c = stag.p + localOffset;
        Vec3 muzzle = {c.x, c.y, c.z + 18.f};
        Vec3 dir = c - muzzle;
        sim.fireBallistic(muzzle, dir, AmmoType::Rifle3030, 0);
        for (int i = 0; i < 6; ++i) {
            sim.tick(0.02f, distantObserver, 0.f, Stance::Standing);
            if (stag.woundedByPlayer) break;
        }
        require(stag.woundedByPlayer, "Test shot failed to hit stag");
        bool sawImpactBlood = false;
        for (const auto& m : sim.marks) {
            if (m.animalId == stag.id && (m.blood || m.kind == SignKind::Blood)) {
                sawImpactBlood = true;
                if (expectedBlood != BloodKind::LightFlesh) {
                    require(m.bloodKind == expectedBlood || m.bloodKind == BloodKind::HeavyArterial ||
                            m.bloodKind == BloodKind::FrothyLung,
                            "Unexpected blood kind on impact mark");
                }
            }
        }
        require(sawImpactBlood, "Non-instant-kill hit failed to drop immediate hit-site blood mark");
    };
    // Gut/visceral rear torso offset (+X in world when yaw=pi/2 corresponds to +Z rear in local)
    hitCheck({0.34f, 0.80f, 0.f}, BloodKind::DarkVisceral);
    // Peripheral hindquarter flesh offset
    hitCheck({0.64f, 0.72f, 0.f}, BloodKind::LightFlesh);

    // 2. Stalked (trackedAnimalId) & wounded prey leave a substantially denser trail on dry upland than untracked healthy prey
    {
        auto runDryWalk = [](bool tracked, bool wounded) {
            auto sim = single(1, ground(-260.f, -200.f));
            sim.autoTime = false;
            sim.autoWeather = false;
            sim.weather.elapsed = 0.f;
            sim.weather.advance(0.f, 12.f);
            sim.marks.clear();
            auto& doe = sim.animals[0];
            doe.p = ground(-260.f, -200.f);
            doe.state = wounded ? Run : Walk;
            doe.intent = Feed;
            doe.hunger = 0.f;
            doe.thirst = 0.f;
            if (tracked) sim.trackedAnimalId = doe.id;
            if (wounded) {
                doe.woundedByPlayer = true;
                doe.bleed = 0.016f;
                doe.bloodKind = BloodKind::DarkVisceral;
                doe.fear = 20.f;
                doe.threat = ground(-260.f, -240.f);
            }
            doe.route = {ground(-260.f, -145.f)};
            for (int i = 0; i < 500 && !doe.route.empty(); ++i) {
                sim.tick(step, distantObserver, 0.f, Stance::Standing);
            }
            int prints = 0, bloods = 0;
            float maxFootGap = 0.f;
            Vec3 prevFoot{};
            bool hasPrevFoot = false;
            for (const auto& m : sim.marks) {
                if (m.kind == SignKind::Footprint && !m.blood) {
                    ++prints;
                    if (hasPrevFoot) maxFootGap = std::max(maxFootGap, planar(prevFoot, m.p));
                    prevFoot = m.p;
                    hasPrevFoot = true;
                }
                if (m.blood || m.kind == SignKind::Blood) ++bloods;
            }
            return std::tuple<int, int, float>{prints, bloods, maxFootGap};
        };
        auto [untrackedPrints, untrackedBlood, untrackedGap] = runDryWalk(false, false);
        auto [trackedPrints, trackedBlood, trackedGap] = runDryWalk(true, false);
        auto [woundedPrints, woundedBlood, woundedGap] = runDryWalk(false, true);
        (void)untrackedBlood;
        (void)trackedBlood;
        (void)untrackedGap;
        (void)trackedGap;
        require(trackedPrints > untrackedPrints + 3,
                "Actively tracked prey failed to leave denser dry-upland footprints than untracked prey");
        // Wounded fleeing prey over 55m dry upland must be reliably trackable yet organically intermittent
        // (clusters + bare gaps >= 4m, NOT an unbroken every-meter rail or continuous blood carpet).
        require(woundedPrints > untrackedPrints + 4 && woundedPrints < 45 && woundedGap >= 4.0f,
                "Wounded fleeing prey trail was either too sparse or an unbroken continuous rail");
        require(woundedBlood >= 2 && woundedBlood <= 12,
                "Wounded fleeing prey blood trail spacing out of organic range");
    }

    // 3. Protected trails survive 5+ min (320s) of heavy rain AND survive inspecting a stray animal's track (180s grace)
    {
        auto sim = single(0, ground(-45.f, -45.f));
        sim.autoTime = false;
        sim.autoWeather = false;
        sim.weather.elapsed = 162.f; // heavy rain squall
        sim.weather.advance(0.f, 12.f);
        sim.marks.clear();
        auto& stag = sim.animals[0];
        stag.id = 700u;
        stag.woundedByPlayer = true;
        stag.pause = 400.f;

        Vec3 p = ground(0.f, -1.5f);
        Vec3 eye = ground(0.f, 0.f) + Vec3{0.f, 1.6f, 0.f};
        // Tracked healthy stag (id=701) + wounded stag (id=700) + stray rabbit (id=702)
        sim.trackedAnimalId = 701u;
        sim.marks.push_back({p, 0.f, 0.f, 0, false, 0.f, BloodKind::LightFlesh, SignKind::Footprint, true, 1.f, 701u});
        sim.marks.push_back({p, 0.f, 0.f, 0, true,  0.f, BloodKind::DarkVisceral, SignKind::Blood, false, 1.f, 700u});
        sim.marks.push_back({p, 0.f, 0.f, 0, false, 0.f, BloodKind::LightFlesh, SignKind::Footprint, false, 1.f, 700u});

        // Simulate 320s (> 5 min) of heavy rain!
        for (int i = 0; i < 640; ++i) {
            sim.tick(0.5f, distantObserver, 0.f, Stance::Standing);
        }
        bool trackedFootAlive = false, woundedFootAlive = false, woundedBloodAlive = false;
        for (const auto& m : sim.marks) {
            if (m.animalId == 701u && m.kind == SignKind::Footprint) trackedFootAlive = true;
            if (m.animalId == 700u && m.kind == SignKind::Footprint) woundedFootAlive = true;
            if (m.animalId == 700u && (m.blood || m.kind == SignKind::Blood)) woundedBloodAlive = true;
        }
        require(trackedFootAlive && woundedFootAlive && woundedBloodAlive,
                "Protected tracked/wounded marks vanished before 5+ min of heavy rain");

        // Now inspect a stray rabbit print (id=702) off to the East (+X) so it is unambiguously in gaze cone:
        // trackedAnimalId switches to 702, while 701 MUST remain protected during the 180s recent-tracking grace!
        Vec3 strayPos = ground(2.0f, 0.f);
        sim.marks.push_back({strayPos, 0.f, 2.f, 3, false, 0.f, BloodKind::LightFlesh, SignKind::Footprint, false, 1.f, 702u});
        require(sim.interact(eye, strayPos - eye) && sim.trackedAnimalId == 702u,
                "Failed to inspect stray rabbit track");
        require(sim.isProtectedTrackAnimal(702u) && sim.isProtectedTrackAnimal(701u) && sim.isProtectedTrackAnimal(700u),
                "isProtectedTrackAnimal failed to protect current, recently-tracked grace, and wounded IDs");

        // Tick 60s (< 180s grace) in heavy rain: 701's mark (now well past base 360s age+weathering!) MUST STILL survive!
        for (int i = 0; i < 120; ++i) {
            sim.tick(0.5f, distantObserver, 0.f, Stance::Standing);
        }
        bool graceSurvived = std::any_of(sim.marks.begin(), sim.marks.end(), [](const Mark& m) {
            return m.animalId == 701u && m.kind == SignKind::Footprint;
        });
        require(graceSurvived, "Previously stalked trail was wiped when inspecting a stray track during 180s grace");
    }

    // 4. Residual blood spotting continues briefly after clotting finishes on a wounded animal
    {
        auto sim = single(0, ground(0.f, -10.f));
        sim.autoTime = false;
        sim.autoWeather = false;
        sim.marks.clear();
        auto& stag = sim.animals[0];
        stag.woundedByPlayer = true;
        stag.bleed = 0.002f;
        stag.clot = 0.95f;
        stag.vitality = 0.9f;
        stag.trauma = 0.25f;
        stag.bloodKind = BloodKind::LightFlesh;
        stag.drip = 0.5f;
        stag.pause = 40.f;
        // Tick until bleed clots to 0, then continue ticking ~18s to verify 2-3 residual blood spots appear
        bool clotted = false;
        int marksAtClot = 0;
        for (int i = 0; i < 240; ++i) {
            sim.tick(step, distantObserver, 0.f, Stance::Standing);
            if (!clotted && stag.bleed <= 0.001f) {
                clotted = true;
                require(stag.residualBloodTimer > 18.f, "Clotting did not arm ~22s residualBloodTimer");
                for (const auto& m : sim.marks) if (m.blood || m.kind == SignKind::Blood) ++marksAtClot;
            }
        }
        int marksAfter = 0;
        for (const auto& m : sim.marks) if (m.blood || m.kind == SignKind::Blood) ++marksAfter;
        require(clotted && marksAfter > marksAtClot && (marksAfter - marksAtClot) <= 5,
                "Wounded animal failed to drop 1-5 sparse residual blood spots after clotting");
    }

    // 5. Bounded Alert exit: animal smelling a stationary upwind hunter in mid-suspicion band holds Alert <= 7.5s
    //    and then actively slips away instead of staying frozen in Alert for 20s; cleared stimulus resumes grazing.
    {
        auto sim = single(0, ground(-10.f, -8.f));
        sim.autoTime = false;
        sim.autoWeather = false;
        sim.hour = 1.f; // night so sight is minimal; pure downwind scent drives mid-band suspicion
        auto& stag = sim.animals[0];
        stag.pause = 40.f;
        stag.hunger = 0.25f;
        stag.thirst = 0.10f;
        Vec3 startPos = stag.p;
        Vec3 wind = sim.weather.wind;
        Vec3 wDir = wind * (1.f / std::max(1e-4f, iron::length(wind)));
        // Upwind observer at 85m -> steady downwind scent stimulus ~0.65..0.95 (mid-band Alert, below 1.36 Run)
        Vec3 obs = stag.p - wDir * 85.f;
        obs.y = vhunt::groundHeight(obs.x, obs.z) + 1.6f;
        const float initObsDist = planar(stag.p, obs);

        bool sawAlert = false;
        bool exitedAlert = false;
        float continuousAlertSec = 0.f;
        float maxContinuousAlertSec = 0.f;
        for (int i = 0; i < 200; ++i) { // 20.0 seconds
            sim.tick(step, obs, 0.f, Stance::Standing);
            if (stag.state == Alert) {
                sawAlert = true;
                continuousAlertSec += step;
                maxContinuousAlertSec = std::max(maxContinuousAlertSec, continuousAlertSec);
            } else {
                if (sawAlert) exitedAlert = true;
                continuousAlertSec = 0.f;
            }
        }
        require(sawAlert, "Downwind stag failed to enter Alert from upwind hunter scent");
        require(exitedAlert && maxContinuousAlertSec <= 7.6f,
                "Stag remained frozen in stationary Alert past bounded ~7s scan window");
        require(planar(stag.p, startPos) > 5.f && planar(stag.p, obs) > initObsDist + 3.f,
                "Stag failed to calmly slip away from threat after bounded Alert expired");

        // Cleared stimulus: grazing stag alerted briefly returns smoothly to Feed/Idle without ping-ponging
        auto sim2 = single(0, ground(-10.f, -8.f));
        sim2.autoTime = false;
        sim2.autoWeather = false;
        sim2.hour = 7.5f;
        auto& s2 = sim2.animals[0];
        s2.state = Feed;
        s2.intent = Feed;
        s2.hunger = 0.72f;
        s2.pause = 25.f;
        Vec3 briefObs = s2.p - wDir * 75.f;
        briefObs.y = vhunt::groundHeight(briefObs.x, briefObs.z) + 1.6f;
        for (int i = 0; i < 15 && s2.state != Alert; ++i) {
            sim2.tick(step, briefObs, 0.f, Stance::Standing);
        }
        require(s2.state == Alert, "Grazing stag did not enter Alert from brief scent stimulus");
        // Remove stimulus -> must leave Alert cleanly to Feed/Idle and NOT suspicion-ping-pong
        // back into Alert even if a faint wind-sway whiff arrives during alertCooldown!
        bool returnedCalm = false;
        int suspicionReAlerts = 0;
        for (int i = 0; i < 60; ++i) { // 6s
            // After returning calm, tickle with a brief whiff at 95m during cooldown to verify no ping-pong
            Vec3 testObs = (returnedCalm && i % 10 == 0) ? (s2.p - wDir * 95.f + Vec3{0.f, 1.6f, 0.f}) : distantObserver;
            sim2.tick(step, testObs, 0.f, Stance::Standing);
            if (!returnedCalm && (s2.state == Feed || s2.state == Idle)) {
                returnedCalm = true;
                require(s2.alertCooldown > 4.f, "Exiting suspicion Alert did not arm anti-ping-pong alertCooldown");
            } else if (returnedCalm && s2.state == Alert && s2.alertHold > 0.f) {
                ++suspicionReAlerts;
            }
        }
        require(returnedCalm && suspicionReAlerts == 0,
                "Stag failed to return calmly to grazing or ping-ponged back into suspicion Alert after stimulus cleared");
    }
}
}
int testSimulation() {
    try {
        testNeeds();testBankTrip();testPerception();testInjury();testModelContact();testRegionalRanges();testDensityAndSpacing();testSeasonalGroups();testClotting();testWindAndWeather();testHearingAndHerd();testTreeOcclusion();testTerrainOcclusion();testBallisticsProfiles();testAnatomyOrgans();testStaticTimeAndWeather();testWeaponZeroing();testBrushFootstepsAndStartle();testStanceStealth();testWildlifeSignsAndInspection();testSaveLoadAndStats();testWaterWading();testAnimalCallsAndGameZones();testRealisticSensesAndRelocation();testNeedsMigrationAndWarmupTracks();testCreekAudioStartClearAndDoeTrails();testLandmarksAndSleepLifecycle();testTerrainSlideUnstuckAndFovTracking();testSleepStabilityWoundedTrailsAndEmigration();testBoarFlightAlarmSpamWeatherAndBlinds();testBushAudioIntermittentTrailsRangeAndEthics();testQuestAndAmmoBalance();testRiverCrossingAndSlowWading();testHuntingLureAI();testPredatorsFoxAndBear();testTrackPersistenceBloodAndGrace();
        std::cout<<"Wildlife ranges, perception, weathering, navigation, contact, ballistics, anatomy, stealth, sign, stats, save/load, wading, calls, ecology, predators and recovery checks passed.\n";
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<"Simulation check failed: "<<e.what()<<"\n";
        return 1;
    }
}
}
