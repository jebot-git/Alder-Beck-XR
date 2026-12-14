#pragma once
#include "vector.hpp"
#include <memory>

namespace reserve {
struct Sim;
struct FirearmEvent;

enum class MechSound {
    PumpBack,
    PumpForward,
    SlideUnlock,
    BoltLift,
    BoltBack,
    BoltForward,
    BoltLock,
    LeverOpen,
    LeverClose,
    HammerCock,
    ShellInsert,
    CartridgeInsert,
    MagOut,
    MagIn,
    SafetyToggle,
    DryFire,
    BrassBounce,
    HullBounce,
    SlingStash,
    SlingUnstash,
    Count
};

class Sound {
    struct Impl;
    std::unique_ptr<Impl> impl;
public:
    Sound();
    ~Sound();
    Sound(const Sound&)=delete;
    Sound& operator=(const Sound&)=delete;
    void update(iron::Vec3 listener,float heading,iron::Vec3 nearestWater,
                const Sim&,bool fired,float dt,bool indoor=false);
    void playFirearmReport(int weapon,iron::Vec3 muzzlePos,float caliberScale=1.f);
    void playMechanical(MechSound sound,iron::Vec3 worldPos,float gain=1.f,
                        bool local=false,float pitchScale=1.f);
    void playBrushRustle(iron::Vec3 worldPos,float intensity,bool twigSnap=false,bool inBush=false);
    void playAnimalCall(int species,iron::Vec3 worldPos,bool alarm,float gain=1.f);
    void playWaterStep(iron::Vec3 worldPos,float intensity);
    void playLureCall(int lureType,bool cupped=false);
    void handleFirearmEvent(const FirearmEvent& ev);
};
int testSound();
}
