#include "atmosphere.hpp"
#include "habitat/habitat.hpp"
#include <algorithm>
#include <cmath>
#include <random>

namespace reserve {
using iron::Vec3;
void lighting(iron::MeshFrame& frame,const Weather& w){
    float sun=w.daylight;
    // Smooth overcast & rain transitions: clear Fair weather (cloud <= 0.35, rain == 0) stays
    // crisp and bright with zero fog, while cloudy/rainy weather shifts cleanly into cool,
    // diffused slate-grey storm lighting (never sunny golden daylight during rain!).
    float cloudCover=std::clamp((w.cloud-.35f)/.50f,0.f,1.f);
    float rainCover=std::clamp((w.rain-.02f)/.25f,0.f,1.f);
    float overcast=std::max(cloudCover,rainCover);
    float storm=std::clamp(w.rain*1.15f+std::max(0.f,w.cloud-.65f)*.60f,0.f,1.f);

    Vec3 sunTint{.19f+.86f*sun,.25f+.78f*sun,.39f+.61f*sun};
    Vec3 coolTint{.13f+.44f*sun,.16f+.48f*sun,.22f+.51f*sun};
    Vec3 sunFog{.075f+.62f*sun,.10f+.61f*sun,.16f+.53f*sun};
    Vec3 coolFog{.060f+.38f*sun,.078f+.42f*sun,.115f+.46f*sun};

    auto lerp3=[](Vec3 a,Vec3 b,float t){return a*(1.f-t)+b*t;};
    float dim=(1.f-.22f*storm)*(1.f-.10f*w.wetness);
    frame.tint=lerp3(sunTint,coolTint,overcast)*dim;
    frame.fog=lerp3(sunFog,coolFog,overcast)*(1.f-.18f*storm);
    if(w.fog<=.001f && w.rain<=.001f){
        frame.fogDensity=0.f;
    }else{
        frame.fogDensity=.0095f*w.fog+.007f*w.rain;
    }
}
void Rain::update(const Weather& w,Vec3 eye,float seconds){
    renderer.release(drops);
    rainLevel=std::clamp(w.rain,0.f,1.f);
    if(rainLevel<.03f)return;
    float dt=std::clamp(seconds,0.f,.25f);
    splashClock+=dt;

    // Tighter 16 m world-space repeat volume keeps high near/mid-field streak density in both eyes.
    constexpr float tile=16.f;
    Vec3 fallVel=Vec3{0.f,-12.5f,0.f}+w.wind*1.15f;
    drift=drift+fallVel*dt;
    auto wrap=[](float v){return std::remainder(v,tile);};
    drift={wrap(drift.x),wrap(drift.y),wrap(drift.z)};

    std::minstd_rand rng(197);
    std::uniform_real_distribution<float> random(0.f,tile);
    // Smooth sqrt(rain) curve keeps light drizzle and heavy downpours both clearly readable.
    int count=int(std::clamp(std::sqrt(rainLevel)*2800.f,380.f,3200.f));
    iron::WorldMesh mesh;
    mesh.reserve(size_t(count)*6+160*6);

    Vec3 tail=fallVel*-0.034f; // ~0.42 m wind-slanted motion streak
    constexpr Vec3 headCol{.93f,.97f,1.00f};
    constexpr Vec3 tailCol{.70f,.79f,.88f};

    for(int i=0;i<count;i++){
        Vec3 p=eye+Vec3{wrap(random(rng)+drift.x-eye.x),
                        wrap(random(rng)+drift.y-eye.y),
                        wrap(random(rng)+drift.z-eye.z)};
        Vec3 v=p-eye;
        float range=std::hypot(v.x,v.z);
        if(range<.65f||range>9.5f)continue;
        Vec3 top=p+tail;
        // Clip drops cleanly against hunting blind roofs & overhead tree canopies.
        float ceilY=vhunt::rainCeiling(p.x,p.z);
        if(ceilY<1e8f){
            if(top.y<=ceilY)continue;
            if(p.y<ceilY){
                float frac=(ceilY-p.y)/std::max(1e-4f,top.y-p.y);
                p=p+tail*std::clamp(frac,0.f,1.f);
            }
        }
        // 2-triangle ribbon quad: ~9 mm base width up close, subtly widened with range so streaks
        // stay >= 1.5 px wide in Quest Pro stereo instead of disappearing into sub-pixel gaps.
        float hw=0.0044f+0.00055f*range;
        Vec3 side=Vec3{-v.z,0.f,v.x}*(hw/range);
        Vec3 topSide=side*0.52f;
        Vec3 a0=p-side, b0=p+side;
        Vec3 a1=top-topSide, b1=top+topSide;
        mesh.push_back({a0,headCol});
        mesh.push_back({b0,headCol});
        mesh.push_back({b1,tailCol});
        mesh.push_back({a0,headCol});
        mesh.push_back({b1,tailCol});
        mesh.push_back({a1,tailCol});
    }

    // Subtle ground raindrop splash flecks around the player during active rain.
    if(rainLevel>.15f){
        int splashes=int(std::clamp((rainLevel-.12f)*155.f,24.f,140.f));
        std::minstd_rand srng(491);
        std::uniform_real_distribution<float> u01(0.f,1.f);
        constexpr Vec3 splashCol{.90f,.95f,1.00f};
        for(int i=0;i<splashes;++i){
            float phase=std::fmod(splashClock*4.2f+u01(srng)*7.f,1.f);
            float seedSlot=std::floor(splashClock*4.2f+u01(srng)*7.f);
            float ang=std::fmod(seedSlot*2.39996f+float(i)*1.713f,2.f*iron::pi);
            float rad=1.1f+7.2f*std::sqrt(std::fmod(seedSlot*0.618034f+float(i)*0.271f,1.f));
            float sx=eye.x+std::cos(ang)*rad;
            float sz=eye.z+std::sin(ang)*rad;
            // Keep floors inside hunting blinds & beneath dense tree crowns bone dry.
            if(vhunt::rainCeiling(sx,sz)<1e8f)continue;
            float sy=vhunt::groundHeight(sx,sz)+0.025f;
            float spread=0.018f+0.055f*phase;
            float rise=0.045f*std::sin(phase*iron::pi);
            Vec3 c{sx,sy+rise,sz};
            Vec3 toEye{eye.x-sx,0.f,eye.z-sz};
            float d=std::max(0.25f,std::hypot(toEye.x,toEye.z));
            Vec3 right=Vec3{-toEye.z,0.f,toEye.x}*(spread/d);
            Vec3 up{0.f,0.012f+0.016f*(1.f-phase),0.f};
            mesh.push_back({c-right,splashCol});
            mesh.push_back({c+right,splashCol});
            mesh.push_back({c+up,tailCol});
        }
    }
    drops=renderer.upload(mesh);
}
void Rain::draw(const iron::MeshFrame& frame)const{
    if(!drops.count)return;
    // Lift rain specular tint & reduce fog extinction so bright silver-white rain streaks
    // pop crisply against both dark pine canopy and overcast grey sky (never blending away).
    auto rf=frame;
    rf.tint={
        std::clamp(frame.tint.x*1.18f+0.18f,0.f,1.f),
        std::clamp(frame.tint.y*1.22f+0.20f,0.f,1.f),
        std::clamp(frame.tint.z*1.26f+0.24f,0.f,1.f)
    };
    rf.gain=frame.gain*1.32f;
    rf.fogDensity=frame.fogDensity*0.30f;

    float alpha=std::clamp(0.48f+0.20f*std::sqrt(rainLevel),0.48f,0.68f);
    glDepthMask(GL_FALSE);
    glEnable(GL_BLEND);
    glBlendColor(0,0,0,alpha);
    glBlendFunc(GL_CONSTANT_ALPHA,GL_ONE_MINUS_CONSTANT_ALPHA);
    renderer.draw(drops,rf);
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
}
}
