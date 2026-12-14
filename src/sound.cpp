#include "sound.hpp"
#include "paths.hpp"
#include "audio_format.hpp"
#include "firearms.hpp"
#include "habitat/habitat.hpp"
#include "simulation.hpp"
#include <SDL.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <span>
#include <stdexcept>
#include <vector>

namespace reserve {
namespace {
constexpr int rate=iron::audio::rate;
constexpr int mechCount=static_cast<int>(MechSound::Count);

enum Clip {
    Birds,Water,Wind,Rain,Insects,
    Call,Stag=Call+6,Boar=Stag+2,Rustle=Boar+2,Report=Rustle+2,Thunder=Report+4,
    LureDeer=Thunder+1,LureBoar=LureDeer+2,
    WavCount=LureBoar+2,
    MechBase=WavCount,
    ShotBoom=MechBase+mechCount,
    ShotCrack,
    TwigSnap,
    StagBark,
    DoeBleat,
    DoeSnort,
    RabbitThump,
    RabbitSqueak,
    FoxBark,
    FoxYip,
    BearWoof,
    BearGrowl,
    WaterStep1,
    WaterStep2,
    BushCrash1,
    BushCrash2,
    Count
};

constexpr std::array<const char*,WavCount> filenames{
    "birds","stream","wind","rain","insects",
    "call1","call2","call3","call4","call5","call6",
    "stag1","stag2","boar1","boar2","rustle1","rustle2",
    "report1","report2","report3","report4","thunder",
    "lure_deer1","lure_deer2","lure_boar1","lure_boar2"
};

struct Biquad {
    float b0=1,b1=0,b2=0,a1=0,a2=0,z1=0,z2=0;
    static Biquad bandpass(float freq,float q) {
        float w0=2.f*iron::pi*std::clamp(freq,30.f,rate*.45f)/float(rate);
        float alpha=std::sin(w0)/(2.f*std::max(.2f,q));
        float a0=1.f+alpha;
        return {alpha/a0,0.f,-alpha/a0,-2.f*std::cos(w0)/a0,(1.f-alpha)/a0,0,0};
    }
    static Biquad lowpass(float freq,float q=.707f) {
        float w0=2.f*iron::pi*std::clamp(freq,30.f,rate*.45f)/float(rate);
        float c=std::cos(w0);
        float alpha=std::sin(w0)/(2.f*std::max(.2f,q));
        float a0=1.f+alpha;
        return {((1.f-c)*.5f)/a0,(1.f-c)/a0,((1.f-c)*.5f)/a0,-2.f*c/a0,(1.f-alpha)/a0,0,0};
    }
    static Biquad highpass(float freq,float q=.707f) {
        float w0=2.f*iron::pi*std::clamp(freq,30.f,rate*.45f)/float(rate);
        float c=std::cos(w0);
        float alpha=std::sin(w0)/(2.f*std::max(.2f,q));
        float a0=1.f+alpha;
        return {((1.f+c)*.5f)/a0,-(1.f+c)/a0,((1.f+c)*.5f)/a0,-2.f*c/a0,(1.f-alpha)/a0,0,0};
    }
    float process(float x) {
        float y=b0*x+z1;
        z1=b1*x-a1*y+z2;
        z2=b2*x-a2*y;
        return y;
    }
};

float noiseSample(std::mt19937& rng) {
    return std::uniform_real_distribution<float>(-1.f,1.f)(rng);
}

void normalizePeak(std::vector<float>& buf,float targetPeak=.88f) {
    float peak=0;
    for(float s:buf) peak=std::max(peak,std::abs(s));
    if(peak>1e-5f) {
        float scale=targetPeak/peak;
        for(float& s:buf) s=std::clamp(s*scale,-1.f,1.f);
    }
}

using Bank=std::array<std::vector<float>,Count>;

// Sample a real recorded PCM clip with linear interpolation.
float sampleLinear(const std::vector<float>& src,float idx) {
    if(src.size()<2) return 0.f;
    float wrapped=std::fmod(std::max(0.f,idx),float(src.size()-1));
    size_t k=size_t(wrapped);
    return std::lerp(src[k],src[k+1],wrapped-float(k));
}

// Find peak-onset sample index in a recorded transient clip (e.g. report1..4.wav).
float findTransientOnset(const std::vector<float>& src) {
    float peak=0;
    size_t peakIdx=0;
    size_t limit=std::min(src.size(),size_t(rate/5));
    for(size_t i=0;i<limit;++i) {
        float a=std::abs(src[i]);
        if(a>peak){peak=a;peakIdx=i;}
    }
    return float(peakIdx>16?peakIdx-16:0);
}

// Layer a crisp, dry mechanical snap derived from real recorded PCM transient impulses
// shaped via cascaded bandpass/highpass filters (ZERO sine sweeps / cartoon chirps).
void addRecordedSnap(std::vector<float>& buf,const std::vector<float>& src,
                     float startSec,float durSec,float amp,float rateScale,
                     float bpHz,float bpQ,float hpHz,float decayRate,float onsetOffset=0.f) {
    int start=std::max(0,int(startSec*rate));
    int end=std::min(int(buf.size()),start+int(durSec*rate));
    float base=findTransientOnset(src)+onsetOffset;
    auto hp=Biquad::highpass(hpHz,.75f);
    auto bp1=Biquad::bandpass(bpHz,bpQ);
    auto bp2=Biquad::bandpass(bpHz*1.45f,bpQ*.85f);
    float invRate=1.f/float(rate);
    for(int i=start;i<end;++i) {
        float t=(i-start)*invRate;
        float att=std::min(1.f,t/.00035f);
        float env=att*std::exp(-t*decayRate);
        float raw=sampleLinear(src,base+float(i-start)*rateScale);
        float shaped=hp.process(raw);
        float s=bp1.process(shaped)+.55f*bp2.process(shaped);
        buf[i]+=amp*env*s;
    }
}

// Layer dry sliding steel-on-steel or forend-on-tube friction built from real recorded
// broadband organic texture (rustle1..2.wav) time-compressed and bandpass-sculpted.
void addRecordedSlide(std::vector<float>& buf,const std::vector<float>& src,
                      float startSec,float durSec,float amp,float rateScale,
                      float freqLo,float freqHi,float q,float srcStartFrac=.15f) {
    int start=std::max(0,int(startSec*rate));
    int end=std::min(int(buf.size()),start+int(durSec*rate));
    float invDur=1.f/std::max(1e-4f,durSec);
    float invRate=1.f/float(rate);
    float srcBase=srcStartFrac*float(src.size());
    auto bpLo=Biquad::bandpass(freqLo,q);
    auto bpHi=Biquad::bandpass(freqHi,q);
    auto hp=Biquad::highpass(320.f,.7f);
    for(int i=start;i<end;++i) {
        float u=(i-start)*invRate*invDur;
        float env=std::sin(iron::pi*std::clamp(u,0.f,1.f));
        float raw=sampleLinear(src,srcBase+float(i-start)*rateScale);
        float clean=hp.process(raw);
        float s=(1.f-u)*bpLo.process(clean)+u*bpHi.process(clean);
        buf[i]+=amp*env*s;
    }
}

// Layer a short dry broadband impact (zero sine oscillators) for crisp mechanical body weight.
void addDryNoiseTap(std::vector<float>& buf,std::mt19937& rng,float startSec,float durSec,
                    float amp,float centerHz,float q,float decayRate) {
    int start=std::max(0,int(startSec*rate));
    int end=std::min(int(buf.size()),start+int(durSec*rate));
    auto bp=Biquad::bandpass(centerHz,q);
    float invRate=1.f/float(rate);
    for(int i=start;i<end;++i) {
        float t=(i-start)*invRate;
        float att=std::min(1.f,t/.0003f);
        buf[i]+=amp*att*std::exp(-t*decayRate)*bp.process(noiseSample(rng));
    }
}

std::vector<float> buildMechFromSamples(MechSound kind,const Bank& bank,std::mt19937& rng) {
    auto make=[](float sec){return std::vector<float>(size_t(sec*rate),0.f);};
    const auto& r0=bank[Report+0];
    const auto& r1=bank[Report+1];
    const auto& r2=bank[Report+2];
    const auto& r3=bank[Report+3];
    const auto& fr0=bank[Rustle+0];
    const auto& fr1=bank[Rustle+1];
    std::vector<float> b;

    switch(kind) {
    case MechSound::PumpBack:
        // Dry shotgun forend unlock + tube slide ("chk") + solid steel rear stop clack
        b=make(.18f);
        addRecordedSnap(b,r0,.000f,.022f,.85f,2.6f,1650.f,1.4f,450.f,155.f);
        addRecordedSlide(b,fr0,.006f,.082f,.95f,3.1f,850.f,2100.f,1.5f,.10f);
        addDryNoiseTap(b,rng,.004f,.030f,.45f,620.f,1.1f,95.f);
        addRecordedSnap(b,r1,.076f,.034f,1.15f,2.1f,1950.f,1.6f,520.f,110.f);
        addRecordedSnap(b,r2,.089f,.024f,.65f,2.9f,2900.f,1.8f,900.f,150.f);
        addDryNoiseTap(b,rng,.077f,.028f,.55f,440.f,1.0f,90.f);
        normalizePeak(b,.90f);
        break;
    case MechSound::PumpForward:
        // Forward tube slide + shell carrier click + heavy breech bolt lockup ("clack")
        b=make(.17f);
        addRecordedSlide(b,fr1,.000f,.062f,.88f,3.4f,1100.f,2500.f,1.5f,.22f);
        addRecordedSnap(b,r3,.046f,.018f,.62f,3.2f,3100.f,1.7f,1100.f,190.f);
        addRecordedSnap(b,r1,.060f,.040f,1.25f,1.85f,1550.f,1.4f,360.f,95.f);
        addDryNoiseTap(b,rng,.060f,.032f,.68f,380.f,1.0f,85.f);
        addRecordedSnap(b,r0,.074f,.020f,.55f,3.1f,2750.f,1.9f,950.f,170.f);
        normalizePeak(b,.92f);
        break;
    case MechSound::SlideUnlock:
        // Crisp dry steel slide-release detent click
        b=make(.045f);
        addRecordedSnap(b,r2,.000f,.016f,1.0f,3.5f,3400.f,1.7f,1400.f,240.f);
        addDryNoiseTap(b,rng,.001f,.012f,.45f,2200.f,1.5f,220.f);
        normalizePeak(b,.76f);
        break;
    case MechSound::BoltLift:
        // Tight dry steel cam-unlock + striker cocking click ("k-tik")
        b=make(.085f);
        addRecordedSnap(b,r0,.000f,.022f,.95f,2.8f,2400.f,1.6f,800.f,175.f);
        addRecordedSlide(b,fr0,.006f,.030f,.55f,4.2f,2000.f,3600.f,1.8f,.35f);
        addRecordedSnap(b,r2,.024f,.024f,1.05f,3.1f,3100.f,1.8f,1100.f,165.f);
        normalizePeak(b,.84f);
        break;
    case MechSound::BoltBack:
        // Machined steel-on-steel rail slide + sharp rear bolt-stop stop clunk
        b=make(.15f);
        addRecordedSlide(b,fr1,.000f,.088f,.95f,4.0f,2100.f,3900.f,1.9f,.12f);
        addRecordedSnap(b,r1,.082f,.032f,1.15f,2.3f,1850.f,1.5f,480.f,120.f);
        addDryNoiseTap(b,rng,.083f,.024f,.58f,580.f,1.1f,105.f);
        normalizePeak(b,.86f);
        break;
    case MechSound::BoltForward:
        // Steel rail forward glide + crisp brass rim strip + chamber seating tap
        b=make(.14f);
        addRecordedSlide(b,fr0,.000f,.076f,.85f,3.8f,2300.f,3700.f,1.8f,.45f);
        addRecordedSnap(b,r3,.026f,.015f,.58f,3.6f,3800.f,1.9f,1500.f,230.f);
        addRecordedSnap(b,r0,.072f,.028f,1.05f,2.4f,1650.f,1.5f,450.f,130.f);
        normalizePeak(b,.85f);
        break;
    case MechSound::BoltLock:
        // Heavy downward locking-lug cam clack-thud
        b=make(.095f);
        addRecordedSnap(b,r1,.000f,.032f,1.20f,1.9f,1450.f,1.4f,340.f,115.f);
        addDryNoiseTap(b,rng,.001f,.026f,.65f,420.f,1.0f,95.f);
        addRecordedSnap(b,r2,.012f,.020f,.72f,3.2f,2950.f,1.8f,1050.f,185.f);
        normalizePeak(b,.90f);
        break;
    case MechSound::LeverOpen:
        // Dry steel toggle-link snap + brief steel glide + hammer cam click
        b=make(.15f);
        addRecordedSnap(b,r0,.000f,.022f,.95f,2.7f,2250.f,1.6f,700.f,160.f);
        addRecordedSlide(b,fr0,.010f,.068f,.78f,3.6f,1600.f,3200.f,1.7f,.25f);
        addRecordedSnap(b,r2,.068f,.026f,1.10f,2.6f,2550.f,1.7f,820.f,140.f);
        addDryNoiseTap(b,rng,.070f,.022f,.48f,680.f,1.1f,110.f);
        normalizePeak(b,.87f);
        break;
    case MechSound::LeverClose:
        // Fast closing link glide + solid locking-block snap-shut
        b=make(.12f);
        addRecordedSlide(b,fr1,.000f,.044f,.72f,3.5f,1750.f,3100.f,1.7f,.50f);
        addRecordedSnap(b,r1,.038f,.034f,1.20f,2.0f,1650.f,1.5f,420.f,110.f);
        addDryNoiseTap(b,rng,.039f,.025f,.62f,480.f,1.0f,100.f);
        addRecordedSnap(b,r3,.050f,.018f,.60f,3.3f,3100.f,1.8f,1200.f,190.f);
        normalizePeak(b,.90f);
        break;
    case MechSound::HammerCock:
        // Sharp dry spring-loaded sear notch click
        b=make(.050f);
        addRecordedSnap(b,r2,.000f,.016f,1.05f,3.6f,3650.f,1.9f,1500.f,240.f);
        addDryNoiseTap(b,rng,.001f,.010f,.42f,2500.f,1.5f,250.f);
        normalizePeak(b,.80f);
        break;
    case MechSound::ShellInsert:
        // Muffled hull-into-tube thump + crisp spring retention catch click
        b=make(.11f);
        addRecordedSnap(b,r3,.000f,.032f,.90f,1.4f,540.f,1.1f,160.f,95.f);
        addDryNoiseTap(b,rng,.002f,.028f,.55f,420.f,1.0f,90.f);
        addRecordedSnap(b,r2,.042f,.018f,.85f,3.3f,2950.f,1.8f,1100.f,210.f);
        normalizePeak(b,.82f);
        break;
    case MechSound::CartridgeInsert:
        // Crisp brass-on-steel feed-lip snick
        b=make(.080f);
        addRecordedSnap(b,r0,.000f,.018f,.95f,3.4f,3450.f,1.9f,1400.f,210.f);
        addRecordedSnap(b,r3,.022f,.016f,.65f,2.9f,2150.f,1.6f,780.f,190.f);
        normalizePeak(b,.80f);
        break;
    case MechSound::MagOut:
        // Latch release tick + hollow sheet-steel box slide
        b=make(.15f);
        addRecordedSnap(b,r2,.000f,.018f,.90f,3.1f,2750.f,1.7f,950.f,200.f);
        addRecordedSlide(b,fr0,.016f,.095f,.95f,2.8f,950.f,2100.f,1.6f,.18f);
        addDryNoiseTap(b,rng,.020f,.035f,.38f,560.f,1.3f,75.f);
        normalizePeak(b,.82f);
        break;
    case MechSound::MagIn:
        // Magwell slide + decisive steel retention latch clack
        b=make(.14f);
        addRecordedSlide(b,fr1,.000f,.060f,.82f,2.9f,1050.f,2250.f,1.6f,.30f);
        addRecordedSnap(b,r1,.056f,.034f,1.22f,2.1f,1750.f,1.5f,440.f,115.f);
        addDryNoiseTap(b,rng,.057f,.028f,.62f,480.f,1.1f,95.f);
        addRecordedSnap(b,r2,.070f,.016f,.62f,3.4f,3300.f,1.8f,1300.f,210.f);
        normalizePeak(b,.90f);
        break;
    case MechSound::SafetyToggle:
        // Ultra-crisp compact steel detent tick
        b=make(.040f);
        addRecordedSnap(b,r3,.000f,.014f,1.0f,3.8f,3900.f,1.8f,1700.f,270.f);
        normalizePeak(b,.72f);
        break;
    case MechSound::DryFire:
        // Razor-sharp firing-pin / striker snap
        b=make(.060f);
        addRecordedSnap(b,r0,.000f,.022f,1.20f,3.2f,3100.f,1.6f,1100.f,195.f);
        addDryNoiseTap(b,rng,.000f,.014f,.65f,1450.f,1.3f,210.f);
        normalizePeak(b,.88f);
        break;
    case MechSound::BrassBounce:
        // Dry crisp high-register brass-on-dirt clink (zero ringing sine bell)
        b=make(.055f);
        addRecordedSnap(b,r2,.000f,.022f,.95f,4.1f,4600.f,2.2f,2600.f,180.f);
        addDryNoiseTap(b,rng,.002f,.016f,.42f,6200.f,2.0f,190.f);
        normalizePeak(b,.66f);
        break;
    case MechSound::HullBounce:
        // Light hollow polymer shotgun hull tap on soil
        b=make(.070f);
        addRecordedSnap(b,r3,.000f,.024f,.85f,2.0f,1150.f,1.3f,320.f,135.f);
        addDryNoiseTap(b,rng,.001f,.020f,.52f,680.f,1.1f,120.f);
        normalizePeak(b,.64f);
        break;
    case MechSound::SlingStash:
        // Authentic leather rifle-sling draw over canvas jacket + soft steel swivel settle
        b=make(.22f);
        addRecordedSlide(b,fr0,.000f,.145f,.92f,1.35f,520.f,1280.f,1.1f,.22f);
        addRecordedSlide(b,fr1,.035f,.120f,.55f,1.65f,950.f,1850.f,1.3f,.48f);
        addRecordedSnap(b,r2,.118f,.022f,.72f,3.0f,2650.f,1.8f,1050.f,175.f);
        addDryNoiseTap(b,rng,.130f,.032f,.42f,420.f,1.0f,85.f);
        normalizePeak(b,.76f);
        break;
    case MechSound::SlingUnstash:
        // Crisp steel sling-swivel lift click + swift leather strap draw off shoulder
        b=make(.20f);
        addRecordedSnap(b,r3,.000f,.020f,.78f,3.2f,2950.f,1.8f,1150.f,185.f);
        addRecordedSlide(b,fr1,.014f,.135f,.94f,1.55f,680.f,1580.f,1.15f,.34f);
        addDryNoiseTap(b,rng,.075f,.028f,.48f,580.f,1.1f,95.f);
        normalizePeak(b,.78f);
        break;
    case MechSound::Count:
        b=make(.02f);
        break;
    }
    return b;
}

std::vector<float> synthShotBoom(const Bank& bank,std::mt19937& rng) {
    // Deep heavy 12ga chest-thump derived from low-passed real gunshot + sub pressure roar
    std::vector<float> b(size_t(.42f*rate),0.f);
    auto lp=Biquad::lowpass(290.f,.80f);
    const auto& r=bank[Report+0];
    float onset=findTransientOnset(r);
    float invRate=1.f/float(rate);
    for(size_t i=0;i<b.size();++i) {
        float t=i*invRate;
        float att=std::min(1.f,t/.0018f);
        float src=sampleLinear(r,onset+float(i)*.62f);
        float roar=lp.process(src*.75f+noiseSample(rng)*.35f*std::exp(-t*9.f));
        b[i]=att*roar*std::exp(-t*4.5f);
    }
    normalizePeak(b,.90f);
    return b;
}

std::vector<float> synthShotCrack(const Bank& bank,std::mt19937& rng) {
    // High-velocity rifle supersonic whip-crack transient
    std::vector<float> b(size_t(.15f*rate),0.f);
    auto hp=Biquad::highpass(1600.f,.8f);
    auto bp=Biquad::bandpass(3400.f,1.1f);
    const auto& r=bank[Report+2];
    float onset=findTransientOnset(r);
    float invRate=1.f/float(rate);
    for(size_t i=0;i<b.size();++i) {
        float t=i*invRate;
        float att=std::min(1.f,t/.00035f);
        float n=sampleLinear(r,onset+float(i)*1.35f)*.7f+noiseSample(rng)*.3f;
        float snap=hp.process(n)*std::exp(-t*45.f)+.65f*bp.process(n)*std::exp(-t*22.f);
        b[i]=att*snap;
    }
    normalizePeak(b,.88f);
    return b;
}

std::vector<float> buildTwigSnap(const Bank& bank,std::mt19937& rng) {
    // Crisp dry wood twig crack built from organic brush/rustle + dry wood splinter taps
    // (zero gunshot Report PCM).
    std::vector<float> b(size_t(.095f*rate),0.f);
    addDryNoiseTap(b,rng,.000f,.022f,.95f,2250.f,1.8f,165.f);
    addDryNoiseTap(b,rng,.002f,.018f,.68f,3400.f,2.0f,195.f);
    addRecordedSlide(b,bank[Rustle+0],.000f,.032f,.55f,2.8f,1400.f,3100.f,1.5f,.22f);
    addDryNoiseTap(b,rng,.015f,.018f,.58f,2750.f,1.9f,185.f);
    addRecordedSlide(b,bank[Rustle+1],.014f,.028f,.42f,3.1f,1600.f,3300.f,1.6f,.40f);
    normalizePeak(b,.76f);
    return b;
}

std::vector<float> buildStagBark(const Bank& bank) {
    // Sharp alarm bark carved from the real red-deer stag1 recording, pitch-raised slightly
    const auto& src=bank[Stag+0];
    std::vector<float> b(size_t(.42f*rate),0.f);
    auto bp=Biquad::bandpass(520.f,1.0f);
    float startIdx=float(src.size())*.18f;
    float invRate=1.f/float(rate);
    for(size_t i=0;i<b.size();++i) {
        float t=i*invRate;
        float att=std::min(1.f,t/.012f);
        float rel=t>.24f?std::max(0.f,1.f-(t-.24f)/.18f):1.f;
        float s=sampleLinear(src,startIdx+float(i)*1.28f);
        b[i]=att*rel*(.65f*s+.55f*bp.process(s));
    }
    normalizePeak(b,.88f);
    return b;
}

std::vector<float> buildDoeBleat(const Bank& bank) {
    // Soft nasal doe contact bleat derived by pitch-shifting & formant-shaping real stag2 recording
    const auto& src=bank[Stag+1];
    std::vector<float> b(size_t(.62f*rate),0.f);
    auto hp=Biquad::highpass(340.f,.75f);
    auto bp=Biquad::bandpass(780.f,1.5f);
    float startIdx=float(src.size())*.25f;
    float invRate=1.f/float(rate);
    for(size_t i=0;i<b.size();++i) {
        float t=i*invRate;
        float env=std::min(1.f,t/.055f)*std::min(1.f,std::max(0.f,(.62f-t)/.16f));
        float s=hp.process(sampleLinear(src,startIdx+float(i)*1.72f));
        b[i]=env*(.45f*s+.75f*bp.process(s));
    }
    normalizePeak(b,.82f);
    return b;
}

std::vector<float> buildDoeSnort(const Bank& bank,std::mt19937& rng) {
    // Organic nasal deer alarm blow/wheeze: soft 45 ms breath onset + nostril flutter carved
    // from stag2.wav + airy high-band nasal exhale (zero explosive gunshot transient).
    std::vector<float> b(size_t(.48f*rate),0.f);
    const auto& deer=bank[Stag+1];
    const auto& air=bank[Rustle+0];
    auto hpAir=Biquad::highpass(1350.f,.8f);
    auto bpAir=Biquad::bandpass(2450.f,1.6f);
    auto bpNasal=Biquad::bandpass(540.f,1.8f);
    float deerStart=float(deer.size())*.28f;
    float invRate=1.f/float(rate);
    for(size_t i=0;i<b.size();++i) {
        float t=i*invRate;
        // Smooth bell-shaped breath swell (peaks gently around ~0.12 s, never a sharp bang)
        float p1=std::sin(iron::pi*std::clamp(t/.28f,0.f,1.f));
        p1=p1*p1;
        // Soft secondary nostril exhale puff (0.24..0.46 s)
        float p2=(t>.24f&&t<.46f)?std::sin(iron::pi*(t-.24f)/.22f):0.f;
        p2=p2*p2*.48f;
        float env=p1+p2;
        float flutter=.78f+.22f*std::sin(2.f*iron::pi*26.f*t);
        float nasal=bpNasal.process(sampleLinear(deer,deerStart+float(i)*1.85f));
        float rawAir=sampleLinear(air,float(i)*1.35f)*.65f+noiseSample(rng)*.35f;
        float exhale=bpAir.process(hpAir.process(rawAir));
        b[i]=env*(flutter*nasal*.55f+exhale*.65f);
    }
    normalizePeak(b,.68f);
    return b;
}

std::vector<float> buildRabbitThump(const Bank& bank,std::mt19937& rng) {
    // Muffled hind-foot warning thump on mossy earth (zero gunshot Report PCM).
    std::vector<float> b(size_t(.15f*rate),0.f);
    addDryNoiseTap(b,rng,.000f,.065f,1.05f,140.f,1.3f,48.f);
    addDryNoiseTap(b,rng,.003f,.050f,.65f,230.f,1.1f,62.f);
    addRecordedSlide(b,bank[Rustle+1],.005f,.045f,.32f,1.5f,450.f,1050.f,1.2f,.10f);
    normalizePeak(b,.74f);
    return b;
}

std::vector<float> buildRabbitSqueak(const Bank& bank) {
    // Subtle high-register rabbit contact chitter carved from soft call onset
    const auto& src=bank[Call+0];
    std::vector<float> b(size_t(.18f*rate),0.f);
    auto bp=Biquad::bandpass(2850.f,1.6f);
    float invRate=1.f/float(rate);
    for(size_t i=0;i<b.size();++i) {
        float t=i*invRate;
        float env=std::min(1.f,t/.015f)*std::min(1.f,std::max(0.f,(.18f-t)/.05f));
        b[i]=env*bp.process(sampleLinear(src,float(rate)*.35f+float(i)*1.35f));
    }
    normalizePeak(b,.68f);
    return b;
}

std::vector<float> buildFoxBark(const Bank& bank) {
    // Sharp, raspy European Red Fox alarm bark sculpted from real stag1/boar2 vocal recordings
    // (zero synthetic sine waves): crisp double-syllable vulpine bark with upper-mid vocal rasp.
    const auto& stag=bank[Stag+0];
    const auto& boar=bank[Boar+1];
    std::vector<float> b(size_t(.38f*rate),0.f);
    auto hp=Biquad::highpass(460.f,.85f);
    auto bpMain=Biquad::bandpass(1180.f,1.45f);
    auto bpRasp=Biquad::bandpass(2250.f,1.8f);
    float stagStart=float(stag.size())*.22f;
    float boarStart=float(boar.size())*.16f;
    float invRate=1.f/float(rate);
    for(size_t i=0;i<b.size();++i) {
        float t=i*invRate;
        // Two brisk vulpine bark pulses (0.00..0.15s and 0.19..0.37s)
        float p1=(t<.155f)?std::min(1.f,t/.012f)*std::min(1.f,std::max(0.f,(.155f-t)/.065f)):0.f;
        float p2=(t>.185f&&t<.375f)?std::min(1.f,(t-.185f)/.014f)*std::min(1.f,std::max(0.f,(.375f-t)/.085f))*.82f:0.f;
        float env=p1+p2;
        float s=sampleLinear(stag,stagStart+float(i)*2.15f)*.62f
               +sampleLinear(boar,boarStart+float(i)*2.35f)*.48f;
        float f=hp.process(s);
        b[i]=env*(bpMain.process(f)*.85f+bpRasp.process(f)*.55f);
    }
    normalizePeak(b,.84f);
    return b;
}

std::vector<float> buildFoxYip(const Bank& bank) {
    // Subtle, short territorial fox contact yip carved from real stag2 recording pitch-raised
    const auto& src=bank[Stag+1];
    std::vector<float> b(size_t(.24f*rate),0.f);
    auto hp=Biquad::highpass(620.f,.80f);
    auto bp=Biquad::bandpass(1520.f,1.7f);
    float startIdx=float(src.size())*.30f;
    float invRate=1.f/float(rate);
    for(size_t i=0;i<b.size();++i) {
        float t=i*invRate;
        float env=std::min(1.f,t/.018f)*std::min(1.f,std::max(0.f,(.24f-t)/.09f));
        float s=hp.process(sampleLinear(src,startIdx+float(i)*2.45f));
        b[i]=env*(.35f*s+.85f*bp.process(s));
    }
    normalizePeak(b,.74f);
    return b;
}

std::vector<float> buildBearWoof(const Bank& bank,std::mt19937& rng) {
    // Low, heavy chesty brown-bear warning woof/huff sculpted from real boar1 & rustle1 recordings
    // (deep chest resonance + forceful breath huff; zero synthetic sine oscillators).
    const auto& boar=bank[Boar+0];
    const auto& air=bank[Rustle+0];
    std::vector<float> b(size_t(.52f*rate),0.f);
    auto lpChest=Biquad::lowpass(290.f,.95f);
    auto bpThroat=Biquad::bandpass(210.f,1.25f);
    auto bpHuff=Biquad::bandpass(540.f,1.1f);
    float boarStart=float(boar.size())*.14f;
    float invRate=1.f/float(rate);
    for(size_t i=0;i<b.size();++i) {
        float t=i*invRate;
        float att=std::min(1.f,t/.026f);
        float rel=t>.16f?std::exp(-(t-.16f)*7.2f):1.f;
        float env=att*rel;
        float raw=sampleLinear(boar,boarStart+float(i)*.56f);
        float chest=lpChest.process(raw)*1.15f+bpThroat.process(raw)*.75f;
        float huffSrc=sampleLinear(air,float(i)*.72f)*.70f+noiseSample(rng)*.30f;
        float huff=bpHuff.process(huffSrc)*std::min(1.f,t/.018f)*std::exp(-t*10.f);
        b[i]=env*chest+huff*.42f;
    }
    normalizePeak(b,.88f);
    return b;
}

std::vector<float> buildBearGrowl(const Bank& bank,std::mt19937& rng) {
    // Deep guttural brown-bear threat growl / charge roar sculpted from pitch-dropped stag1 & boar2
    // recordings with heavy chest sub-body and gravelly throat rasp.
    const auto& stag=bank[Stag+0];
    const auto& boar=bank[Boar+1];
    const auto& air=bank[Rustle+1];
    std::vector<float> b(size_t(.92f*rate),0.f);
    auto lpSub=Biquad::lowpass(240.f,1.05f);
    auto bpCore=Biquad::bandpass(320.f,1.15f);
    auto bpRasp=Biquad::bandpass(740.f,1.35f);
    float stagStart=float(stag.size())*.14f;
    float boarStart=float(boar.size())*.10f;
    float invRate=1.f/float(rate);
    for(size_t i=0;i<b.size();++i) {
        float t=i*invRate;
        float att=std::min(1.f,t/.045f);
        float rel=t>.62f?std::max(0.f,1.f-(t-.62f)/.30f):1.f;
        // Organic throat surge (aggressive guttural swell)
        float surge=.80f+.20f*std::sin(2.f*iron::pi*4.5f*t);
        float env=att*rel*surge;
        float low=sampleLinear(stag,stagStart+float(i)*.47f)*.72f
                 +sampleLinear(boar,boarStart+float(i)*.54f)*.68f;
        float breath=sampleLinear(air,float(i)*.68f)*.65f+noiseSample(rng)*.35f;
        float body=lpSub.process(low)*1.20f+bpCore.process(low)*.85f;
        float rasp=bpRasp.process(low*.65f+breath*.35f)*.60f;
        b[i]=env*(body+rasp);
    }
    normalizePeak(b,.92f);
    return b;
}

std::vector<float> buildWaterStep(const Bank& bank,float offsetFrac,std::mt19937& rng) {
    // Natural wading splash built from real recorded stream.wav + rustle splash texture
    const auto& water=bank[Water];
    const auto& leaf=bank[Rustle+0];
    std::vector<float> b(size_t(.38f*rate),0.f);
    float baseW=offsetFrac*float(water.size());
    auto bpLow=Biquad::bandpass(520.f,1.0f);
    auto bpSplash=Biquad::bandpass(1950.f,1.1f);
    auto hp=Biquad::highpass(160.f,.75f);
    float invRate=1.f/float(rate);
    for(size_t i=0;i<b.size();++i) {
        float t=i*invRate;
        // Initial foot-entry plash (0..120ms) + trailing water swirl (80..360ms)
        float plash=std::min(1.f,t/.012f)*std::exp(-t*18.f);
        float swirl=(t>.04f)?std::min(1.f,(t-.04f)/.045f)*std::exp(-(t-.04f)*7.5f):0.f;
        float wSample=hp.process(sampleLinear(water,baseW+float(i)*1.12f));
        float lSample=sampleLinear(leaf,float(i)*1.45f)*.35f+noiseSample(rng)*.15f;
        b[i]=plash*(bpLow.process(wSample+lSample)*1.1f+bpSplash.process(wSample)*.85f)
            +swirl*(bpSplash.process(wSample)*.65f+wSample*.45f);
    }
    normalizePeak(b,.86f);
    return b;
}

std::vector<float> buildBushCrash(const Bank& bank,float offsetFrac,std::mt19937& rng) {
    // Distinct dense leafy shrubbery & woody branch-crashing foley built from real rustle1..2.wav
    // (thicker, woodier multi-burst foliage sweep than soft meadow grass swish).
    const auto& r0=bank[Rustle+0];
    const auto& r1=bank[Rustle+1];
    std::vector<float> b(size_t(.58f*rate),0.f);
    // Layer 1: full-bodied low-mid woody foliage sweep (time-stretched slightly for heavier shrub leaves)
    addRecordedSlide(b,r0,.000f,.44f,.85f,.86f,320.f,980.f,1.0f,offsetFrac);
    addRecordedSlide(b,r1,.060f,.46f,.75f,.92f,420.f,1250.f,1.1f,std::fmod(offsetFrac+.37f,1.f));
    // Layer 2: staggered dense leafy branch-scrape bursts as body/antlers push through twigs
    addRecordedSlide(b,r1,.015f,.18f,.68f,1.55f,1150.f,2450.f,1.3f,std::fmod(offsetFrac+.18f,1.f));
    addRecordedSlide(b,r0,.125f,.20f,.62f,1.65f,1300.f,2750.f,1.4f,std::fmod(offsetFrac+.52f,1.f));
    addRecordedSlide(b,r1,.255f,.22f,.50f,1.45f,1050.f,2350.f,1.3f,std::fmod(offsetFrac+.73f,1.f));
    // Layer 3: subtle dry woody branch micro-creaks/flicks (zero gunshot PCM)
    addDryNoiseTap(b,rng,.045f,.022f,.42f,1950.f,1.7f,145.f);
    addDryNoiseTap(b,rng,.170f,.025f,.36f,2650.f,1.8f,155.f);
    addDryNoiseTap(b,rng,.305f,.022f,.28f,1750.f,1.6f,140.f);
    normalizePeak(b,.84f);
    return b;
}

struct Gains {float l=0,r=0;};
Gains stereo(float gain,float pan) {
    pan=std::clamp(pan,-.96f,.96f);
    return {gain*std::sqrt(.5f*(1-pan)),gain*std::sqrt(.5f*(1+pan))};
}
struct Listener {
    Vec3 eye{},right{1,0,0};
    float pan(Vec3 source) const {
        auto d=source-eye;
        return (d.x*right.x+d.z*right.z)/std::max(.35f,iron::length(d));
    }
    Gains spatial(Vec3 source,float gain,float reach) const {
        float distance=iron::length(source-eye)/reach;
        return stereo(gain/(1+distance*distance),pan(source));
    }
};

Bank readBank() {
    Bank bank;
    for(int i=0;i<WavCount;i++) {
        auto path=std::filesystem::path(assetPath("audio"))/(std::string(filenames[i])+".wav");
        bank[i]=iron::audio::loadMonoWav(path,i<Call);
        if(bank[i].size()<100) throw std::runtime_error("Empty field sample "+path.string());
    }
    std::mt19937 synthRng(0x5a7f3c19u);
    for(int m=0;m<mechCount;++m)
        bank[MechBase+m]=buildMechFromSamples(static_cast<MechSound>(m),bank,synthRng);
    bank[ShotBoom]=synthShotBoom(bank,synthRng);
    bank[ShotCrack]=synthShotCrack(bank,synthRng);
    bank[TwigSnap]=buildTwigSnap(bank,synthRng);
    bank[StagBark]=buildStagBark(bank);
    bank[DoeBleat]=buildDoeBleat(bank);
    bank[DoeSnort]=buildDoeSnort(bank,synthRng);
    bank[RabbitThump]=buildRabbitThump(bank,synthRng);
    bank[RabbitSqueak]=buildRabbitSqueak(bank);
    bank[FoxBark]=buildFoxBark(bank);
    bank[FoxYip]=buildFoxYip(bank);
    bank[BearWoof]=buildBearWoof(bank,synthRng);
    bank[BearGrowl]=buildBearGrowl(bank,synthRng);
    bank[WaterStep1]=buildWaterStep(bank,.14f,synthRng);
    bank[WaterStep2]=buildWaterStep(bank,.57f,synthRng);
    bank[BushCrash1]=buildBushCrash(bank,.11f,synthRng);
    bank[BushCrash2]=buildBushCrash(bank,.49f,synthRng);
    return bank;
}
float random(std::mt19937& rng,float low,float high) {
    return std::uniform_real_distribution<float>(low,high)(rng);
}
int pick(std::mt19937& rng,int first,int count,int previous) {
    if(previous<first||previous>=first+count)
        return std::uniform_int_distribution<int>(first,first+count-1)(rng);
    int index=std::uniform_int_distribution<int>(first,first+count-2)(rng);
    return index>=previous?index+1:index;
}
struct Bed {
    unsigned cursor=0,incoming=0;
    int untilSplice=rate*10,fade=0;
    Gains current{},target{};
    void mix(const std::vector<float>& sound,std::span<float> out,std::mt19937& rng) {
        const auto size=unsigned(sound.size());
        for(size_t i=0;i<out.size();i+=2) {
            if(--untilSplice<=0) {
                incoming=std::uniform_int_distribution<unsigned>(0,size-1)(rng);
                fade=rate;
                untilSplice=std::uniform_int_distribution<int>(rate*7,rate*16)(rng);
            }
            float sample=sound[cursor++];
            if(cursor==size)cursor=0;
            if(fade>0) {
                float t=1-float(fade)/rate;
                t=t*t*(3-2*t);
                sample=(1-t)*sample+t*sound[incoming++];
                if(incoming==size)incoming=0;
                if(--fade==0) cursor=incoming;
            }
            current.l+=(target.l-current.l)*.00014f;
            current.r+=(target.r-current.r)*.00014f;
            out[i]+=sample*current.l;
            out[i+1]+=sample*current.r;
        }
    }
};
struct Voice {
    int clip=-1,actor=-1;
    Vec3 source{};
    bool local=false;
    float cursor=0,rateScale=1,level=1,reach=15,filtered=0,cutoff=1;
    Gains gain{};
};
struct ActorClock { float rustle=0,call=0; };
struct Mixer {
    Bank bank=readBank();
    std::array<Bed,Call> beds{};
    std::array<Voice,32> voices{};
    std::vector<ActorClock> clocks;
    std::mt19937 events,splices;
    Listener listener{};
    float nextBird=9.0f,nextThunder=8,disturbance=0;
    std::array<int,Count> previous{};
    explicit Mixer(unsigned seed):events(seed),splices(seed^0x165bd34du) {
        previous.fill(-1);
        for(int i=0;i<Call;i++) {
            beds[i].cursor=std::uniform_int_distribution<unsigned>(0,bank[i].size()-1)(splices);
            beds[i].untilSplice=int(random(splices,6,16)*rate);
        }
    }
    void position(Voice& voice) const {
        if(voice.local) {
            voice.gain=stereo(voice.level,.05f);
            voice.cutoff=1.f;
            return;
        }
        voice.gain=listener.spatial(voice.source,voice.level,voice.reach);
        float distance=iron::length(voice.source-listener.eye);
        voice.cutoff=distance<1.2f?1.f:(.14f+.84f/(1+.012f*distance));
    }
    Voice* start(int first,int count,Vec3 source,float gain,float reach,int actor=-1,
                 bool local=false,float pitchScale=1.f) {
        auto slot=std::find_if(voices.begin(),voices.end(),[](auto& v){return v.clip<0;});
        if(slot==voices.end()) {
            slot=std::min_element(voices.begin(),voices.end(),[](auto& a,auto& b){
                return a.gain.l+a.gain.r<b.gain.l+b.gain.r;
            });
            if(!local&&slot->gain.l+slot->gain.r>gain*.8f) return nullptr;
        }
        int clip=count==1?first:pick(events,first,count,previous[first]);
        previous[first]=clip;
        *slot={};
        slot->clip=clip;slot->actor=actor;slot->source=source;slot->local=local;
        slot->level=gain;slot->reach=reach;
        slot->rateScale=std::clamp(pitchScale*random(events,.975f,1.025f),.55f,1.75f);
        position(*slot);
        return &*slot;
    }
    void playFirearmReport(int weapon,Vec3 muzzlePos,float caliberScale) {
        float scale=std::clamp(caliberScale,.4f,1.5f);
        // Loudness-normalized gunshot stage: full-power reports deliver commanding +18..22 dB
        // punch above calm woodland/rain ambience (transparently shaped by master soft-limiter);
        // intentionally subsonic .30-30 (scale < 0.65) remains distinctly quieter.
        if(weapon==2) {
            start(Report,4,muzzlePos,2.05f*scale,1,-1,true,.80f);
            start(ShotBoom,1,muzzlePos,1.15f*scale,1,-1,true,.96f);
        } else if(weapon==1) {
            start(Report,4,muzzlePos,1.98f*scale,1,-1,true,1.12f);
            start(ShotCrack,1,muzzlePos,.88f*scale,1,-1,true,1.04f);
        } else {
            bool subsonic=scale<.65f;
            start(Report,4,muzzlePos,(subsonic?1.10f:1.92f)*scale,1,-1,true,subsonic?.84f:1.04f);
            if(!subsonic) start(ShotCrack,1,muzzlePos,.62f*scale,1,-1,true,.92f);
        }
        disturbance=random(events,scale<.65f?2.0f:4.5f,scale<.65f?4.0f:9.5f);
        nextBird=std::max(nextBird,disturbance);
    }
    void playMechanical(MechSound sound,Vec3 worldPos,float gain,bool local,float pitchScale) {
        int idx=static_cast<int>(sound);
        if(idx<0||idx>=mechCount) return;
        float reach=(sound==MechSound::BrassBounce||sound==MechSound::HullBounce)?3.2f:5.5f;
        float baseGain=(sound==MechSound::BrassBounce||sound==MechSound::HullBounce)?.32f:.42f;
        start(MechBase+idx,1,worldPos,std::clamp(baseGain*gain,0.f,1.0f),reach,-1,local,pitchScale);
    }
    void playBrushRustle(Vec3 worldPos,float intensity,bool twigSnap,bool inBush=false) {
        float clamped=std::clamp(intensity,.05f,1.5f);
        float pitch=random(events,.86f,1.14f)*(0.92f+0.12f*std::min(clamped,1.f));
        if(inBush) {
            start(BushCrash1,2,worldPos,clamped*.46f,18.f,-1,false,pitch*.95f);
            start(Rustle,2,worldPos,clamped*.20f,11.f,-1,false,pitch*1.06f);
        } else {
            start(Rustle,2,worldPos,clamped*.32f,8.f,-1,false,pitch);
        }
        if(twigSnap) {
            float snapGain=std::clamp(.32f+clamped*.26f,.22f,.72f);
            start(TwigSnap,1,worldPos,snapGain,14.f,-1,false,random(events,.90f,1.14f));
        }
    }
    void playAnimalCall(int species,Vec3 worldPos,bool alarm,float gain) {
        float g=std::clamp(gain,.1f,1.6f);
        switch(species) {
        case 0: // Stag: resonant bugle/bellow or sharp alarm bark
            if(alarm) start(StagBark,1,worldPos+Vec3{0,1.2f,0},.48f*g,42.f,-1,false,random(events,.95f,1.08f));
            else      start(Stag,2,worldPos+Vec3{0,1.2f,0},.44f*g,52.f,-1,false,random(events,.95f,1.05f));
            break;
        case 1: // Doe: soft nasal contact bleat or organic breathy alarm blow/wheeze
            if(alarm) start(DoeSnort,1,worldPos+Vec3{0,1.0f,0},.38f*g,24.f,-1,false,random(events,.93f,1.07f));
            else      start(DoeBleat,1,worldPos+Vec3{0,1.0f,0},.34f*g,28.f,-1,false,random(events,.94f,1.06f));
            break;
        case 2: // Boar: rooting grunts or startled alarm woof/squeal
            if(alarm) start(Boar,2,worldPos+Vec3{0,.45f,0},.46f*g,34.f,-1,false,random(events,1.18f,1.32f));
            else      start(Boar,2,worldPos+Vec3{0,.45f,0},.32f*g,24.f,-1,false,random(events,.93f,1.05f));
            break;
        case 3: // Rabbit: sharp hind-foot warning thump or subtle contact squeak
            if(alarm) start(RabbitThump,1,worldPos+Vec3{0,.1f,0},.38f*g,18.f,-1,false,random(events,.90f,1.12f));
            else      start(RabbitSqueak,1,worldPos+Vec3{0,.2f,0},.22f*g,12.f,-1,false,random(events,.94f,1.08f));
            break;
        case 4: // Red Fox: sharp raspy alarm bark or subtle territorial contact yip
            if(alarm) start(FoxBark,1,worldPos+Vec3{0,.40f,0},.42f*g,36.f,-1,false,random(events,.93f,1.08f));
            else      start(FoxYip,1,worldPos+Vec3{0,.40f,0},.28f*g,26.f,-1,false,random(events,.94f,1.06f));
            break;
        case 5: // Brown Bear: deep guttural threat growl/charge roar or low chesty warning woof
            if(alarm) start(BearGrowl,1,worldPos+Vec3{0,.95f,0},.64f*g,75.f,-1,false,random(events,.94f,1.05f));
            else      start(BearWoof,1,worldPos+Vec3{0,.95f,0},.52f*g,48.f,-1,false,random(events,.93f,1.06f));
            break;
        default:
            break;
        }
    }
    void playWaterStep(Vec3 worldPos,float intensity) {
        float clamped=std::clamp(intensity,.1f,1.5f);
        float pitch=random(events,.88f,1.12f)*(0.94f+0.10f*std::min(clamped,1.f));
        start(WaterStep1,2,worldPos,clamped*.38f,11.f,-1,false,pitch);
    }
    void playLureCall(int lureType,bool cupped) {
        int base=(std::clamp(lureType,0,1)==0)?LureDeer:LureBoar;
        // Alternate naturally between the 2 real-sample WAV variations; cupping adds warm body & projection.
        float gain=cupped?.62f:.52f;
        float pitch=cupped?.94f:1.01f;
        start(base,2,listener.eye,gain,1.f,-1,true,pitch);
    }
    void wildlife(std::span<const Animal> animals,float dt) {
        while(clocks.size()<animals.size())
            clocks.push_back({random(events,.4f,2.4f),random(events,5,24)});
        for(size_t i=0;i<animals.size();i++) {
            const auto& a=animals[i];
            if(a.recovered||a.state==Fall||a.state==Rest)continue;
            float distance=iron::length(a.p-listener.eye);
            if(distance>72)continue;
            auto& time=clocks[i];
            time.rustle-=dt;
            bool fleeing=a.state==Run||a.state==Hurt;
            bool moving=fleeing||a.state==Walk||a.state==Feed||a.state==Drink;
            if(moving&&time.rustle<=0) {
                float gap=fleeing?.49f:a.state==Walk?1.35f:3.3f;
                time.rustle=gap*random(events,.72f,1.6f);
                if(distance<29) {
                    float spRustle=(a.species==3)?.10f:(a.species==4)?.14f:(a.species==5)?.38f:.27f;
                    float reach=(a.species==5)?14.f:8.f;
                    start(Rustle,2,a.p,spRustle*(fleeing?1.4f:1.f),reach,i);
                }
            }
            time.call-=dt;
            if(time.call>0||disturbance>0||fleeing) continue;
            time.call=random(events,35,95);
            if(a.species==0&&(a.state==Idle||a.state==Alert||a.state==Walk))
                start(Stag,2,a.p+Vec3{0,1.2f,0},.47f,27,i);
            if(a.species==2&&(a.state==Feed||a.state==Alert||a.state==Idle))
                start(Boar,2,a.p+Vec3{0,.45f,0},.35f,14,i);
            if(a.species==4&&(a.state==Idle||a.state==Alert))
                start(FoxYip,1,a.p+Vec3{0,.40f,0},.24f,24,i);
            if(a.species==5&&(a.state==Idle||a.state==Alert||a.state==Walk))
                start(BearWoof,1,a.p+Vec3{0,.95f,0},.36f,42,i);
        }
    }
    void update(Vec3 eye,float heading,Vec3 water,const Weather& w,std::span<const Animal> animals,
                bool fired,float dt,bool indoor=false) {
        listener={eye,{std::cos(heading),0,-std::sin(heading)}};
        for(auto& v:voices) if(v.clip>=0) {
            if(v.actor>=0&&size_t(v.actor)<animals.size()) v.source=animals[v.actor].p;
            position(v);
        }
        dt=std::clamp(dt,0.f,.25f);
        if(indoor) {
            // Cozy indoor Hunting Lodge acoustics: mute outdoor birds, insects, rain, creek, thunder & wildlife.
            beds[Birds].target={0.f,0.f};
            beds[Water].target={0.f,0.f};
            beds[Wind].target=stereo(.010f,0.f);
            beds[Rain].target={0.f,0.f};
            beds[Insects].target={0.f,0.f};
            return;
        }
        if(fired) {
            start(Report,4,eye,1.95f,1,-1,true);
            disturbance=random(events,4.0f,9.0f);
            nextBird=std::max(nextBird,disturbance);
        }
        disturbance=std::max(0.f,disturbance-dt);
        float quiet=disturbance>0?.20f:1.f;
        // Steep rain suppression: birds & insects fall silent as soon as rain begins (0 for rain >= 0.14).
        float rainQuiet=std::clamp(1.f-w.rain*7.5f,0.f,1.f);
        // Loudness-normalized environmental beds (~8-12 dB below full scale so gunshots retain
        // commanding +18..22 dB dynamic headroom).
        beds[Birds].target=stereo(.058f*w.daylight*rainQuiet*quiet,-.13f);
        beds[Water].target=listener.spatial(water,.21f,15.f);
        float windSpeed=iron::length(w.wind);
        float windPan=listener.pan(eye+w.wind)*.52f;
        float windGain=.018f+std::min(.055f,windSpeed*.008f)+.025f*w.rain*w.rain;
        beds[Wind].target=stereo(windGain,windPan);
        beds[Rain].target=stereo(.24f*w.rain,-.16f*windPan);
        beds[Insects].target=stereo((1.f-.92f*w.daylight)*rainQuiet*.085f,.26f);
        wildlife(animals,dt);
        nextBird-=dt;
        if(nextBird<=0) {
            // Natural sparse forest: long 12-30 s intervals; completely silenced in rain >= 0.12.
            float rainSlow=(w.rain>.02f)?3.0f:1.0f;
            nextBird=random(events,12.0f,30.0f)*rainSlow/(.25f+.75f*w.daylight);
            if(w.daylight>.15f&&disturbance<=0&&w.rain<.12f&&rainQuiet>.05f) {
                float x=(std::floor(eye.x/24)+random(events,-1.5f,2.5f))*24;
                float z=(std::floor(eye.z/24)+random(events,-1.5f,2.5f))*24;
                start(Call,6,{x,eye.y+random(events,3,8),z},random(events,.065f,.115f)*rainQuiet,20);
            }
        }
        nextThunder-=dt;
        if(w.rain>.52f&&w.cloud>.7f&&nextThunder<=0) {
            nextThunder=random(events,35,86);
            float theta=random(events,0,2*iron::pi);
            start(Thunder,1,eye+Vec3{90*std::cos(theta),18,90*std::sin(theta)},.55f,90);
        }
    }
    void mix(std::span<float> stereoOut) {
        std::fill(stereoOut.begin(),stereoOut.end(),0);
        for(int i=0;i<Call;i++) beds[i].mix(bank[i],stereoOut,splices);
        for(auto& v:voices) if(v.clip>=0) {
            const auto& sample=bank[v.clip];
            for(size_t i=0;i<stereoOut.size();i+=2) {
                auto k=size_t(v.cursor);
                if(k+1>=sample.size()) {v.clip=-1;break;}
                float s=std::lerp(sample[k],sample[k+1],v.cursor-float(k));
                v.filtered+=v.cutoff*(s-v.filtered);
                stereoOut[i]+=v.filtered*v.gain.l;
                stereoOut[i+1]+=v.filtered*v.gain.r;
                v.cursor+=v.rateScale;
            }
        }
        // Transparent master soft-limiter: strictly linear below 0.72, smoothly saturating
        // high-energy firearm transients to <= 0.995 with zero harsh flat-top digital clipping.
        for(auto& s:stereoOut) {
            constexpr float knee=0.72f;
            constexpr float headroom=0.275f;
            float ax=std::abs(s);
            if(ax>knee) {
                float shaped=knee+headroom*std::tanh((ax-knee)/headroom);
                s=(s<0.f)?-shaped:shaped;
            }
            s=std::clamp(s,-1.f,1.f);
        }
    }
};
}
struct Sound::Impl {
    Mixer mixer{std::random_device{}()};
    SDL_AudioDeviceID device=0;
    static void callback(void* ptr,Uint8* bytes,int count) {
        auto& self=*static_cast<Impl*>(ptr);
        self.mixer.mix({reinterpret_cast<float*>(bytes),size_t(count)/sizeof(float)});
    }
    Impl() {
        SDL_AudioSpec want{};
        want.freq=rate;want.channels=2;want.format=AUDIO_F32SYS;want.samples=1024;
        want.userdata=this;want.callback=callback;
        device=SDL_OpenAudioDevice(nullptr,0,&want,nullptr,0);
        if(device)SDL_PauseAudioDevice(device,0);
        else std::cerr<<"Audio output unavailable: "<<SDL_GetError()<<"\n";
    }
    ~Impl(){if(device)SDL_CloseAudioDevice(device);}
};
Sound::Sound():impl(std::make_unique<Impl>()) {}
Sound::~Sound()=default;
void Sound::update(Vec3 eye,float heading,Vec3 /*nearestWater*/,const Sim& sim,bool fired,float dt,bool indoor) {
    if(!impl->device)return;
    // Sample ONLY flowing creeks for stream.wav (still ponds must never produce river audio).
    Vec3 creekBank=indoor?eye:vhunt::nearestCreekBank(eye.x,eye.z);
    SDL_LockAudioDevice(impl->device);
    impl->mixer.update(eye,heading,creekBank,sim.weather,sim.animals,fired,dt,indoor);
    SDL_UnlockAudioDevice(impl->device);
}
void Sound::playFirearmReport(int weapon,Vec3 muzzlePos,float caliberScale) {
    if(!impl->device)return;
    SDL_LockAudioDevice(impl->device);
    impl->mixer.playFirearmReport(weapon,muzzlePos,caliberScale);
    SDL_UnlockAudioDevice(impl->device);
}
void Sound::playMechanical(MechSound sound,Vec3 worldPos,float gain,bool local,float pitchScale) {
    if(!impl->device)return;
    SDL_LockAudioDevice(impl->device);
    impl->mixer.playMechanical(sound,worldPos,gain,local,pitchScale);
    SDL_UnlockAudioDevice(impl->device);
}
void Sound::playBrushRustle(Vec3 worldPos,float intensity,bool twigSnap,bool inBush) {
    if(!impl->device)return;
    SDL_LockAudioDevice(impl->device);
    impl->mixer.playBrushRustle(worldPos,intensity,twigSnap,inBush);
    SDL_UnlockAudioDevice(impl->device);
}
void Sound::playAnimalCall(int species,Vec3 worldPos,bool alarm,float gain) {
    if(!impl->device)return;
    SDL_LockAudioDevice(impl->device);
    impl->mixer.playAnimalCall(species,worldPos,alarm,gain);
    SDL_UnlockAudioDevice(impl->device);
}
void Sound::playWaterStep(Vec3 worldPos,float intensity) {
    if(!impl->device)return;
    SDL_LockAudioDevice(impl->device);
    impl->mixer.playWaterStep(worldPos,intensity);
    SDL_UnlockAudioDevice(impl->device);
}
void Sound::playLureCall(int lureType,bool cupped) {
    if(!impl->device)return;
    SDL_LockAudioDevice(impl->device);
    impl->mixer.playLureCall(lureType,cupped);
    SDL_UnlockAudioDevice(impl->device);
}
void Sound::handleFirearmEvent(const FirearmEvent& ev) {
    bool hasPos=iron::length(ev.worldPos)>1e-4f;
    bool local=!hasPos;
    switch(ev.type) {
    case FirearmEventType::ShotFired: {
        float scale=1.f;
        if(ev.ammoType==AmmoType::ShotgunSlug) scale=1.14f;
        else if(ev.ammoType==AmmoType::ShotgunBuck00) scale=1.06f;
        else if(ev.ammoType==AmmoType::ShotgunBird4) scale=.92f;
        else if(ev.ammoType==AmmoType::Rifle3030Sub) scale=.52f;
        else if(ev.ammoType==AmmoType::Rifle3030SP170) scale=1.08f;
        else if(ev.ammoType==AmmoType::Rifle303Spitzer150) scale=1.08f;
        playFirearmReport(static_cast<int>(ev.weapon),ev.worldPos,scale);
        break;
    }
    case FirearmEventType::DryFire:
        playMechanical(MechSound::DryFire,ev.worldPos,1.f,local);
        break;
    case FirearmEventType::SafetyToggle:
        playMechanical(MechSound::SafetyToggle,ev.worldPos,.85f,local,ev.flag?.93f:1.07f);
        break;
    case FirearmEventType::PumpBack:
        playMechanical(MechSound::PumpBack,ev.worldPos,1.f,local);
        break;
    case FirearmEventType::PumpForward:
        playMechanical(MechSound::PumpForward,ev.worldPos,1.f,local);
        break;
    case FirearmEventType::SlideUnlock:
        playMechanical(MechSound::SlideUnlock,ev.worldPos,.85f,local);
        break;
    case FirearmEventType::BoltLift:
        playMechanical(MechSound::BoltLift,ev.worldPos,.95f,local);
        break;
    case FirearmEventType::BoltBack:
        playMechanical(MechSound::BoltBack,ev.worldPos,.95f,local);
        break;
    case FirearmEventType::BoltForward:
        playMechanical(MechSound::BoltForward,ev.worldPos,.95f,local);
        break;
    case FirearmEventType::BoltLock:
        playMechanical(MechSound::BoltLock,ev.worldPos,1.f,local);
        break;
    case FirearmEventType::LeverOpen:
        playMechanical(MechSound::LeverOpen,ev.worldPos,.95f,local);
        break;
    case FirearmEventType::LeverClose:
        playMechanical(MechSound::LeverClose,ev.worldPos,1.f,local);
        break;
    case FirearmEventType::HammerCock:
        playMechanical(MechSound::HammerCock,ev.worldPos,.90f,local);
        break;
    case FirearmEventType::RoundInserted: {
        bool isShell=ballisticSpec(ev.ammoType).isShotgunShell;
        playMechanical(isShell?MechSound::ShellInsert:MechSound::CartridgeInsert,
                       ev.worldPos,.95f,local,ev.flag?1.08f:.98f);
        break;
    }
    case FirearmEventType::MagOut:
        playMechanical(MechSound::MagOut,ev.worldPos,.95f,local);
        break;
    case FirearmEventType::MagIn:
        playMechanical(MechSound::MagIn,ev.worldPos,1.f,local);
        break;
    case FirearmEventType::WeaponStashed:
        playMechanical(MechSound::SlingStash,ev.worldPos,.88f,local);
        break;
    case FirearmEventType::WeaponUnstashed:
        playMechanical(MechSound::SlingUnstash,ev.worldPos,.92f,local);
        break;
    // Strictly ZERO audio on hover / highlight / ammo-cycle UI cues (haptics only)
    case FirearmEventType::AmmoCycled:
    case FirearmEventType::CasingEjected:
    case FirearmEventType::GrabZoneChanged:
        break;
    }
}
int testSound() {
    Mixer m(17);
    auto check=[](bool pass){if(!pass)throw std::runtime_error("Field audio mixer regression");};
    std::array<float,4096> output{};
    Weather w;w.daylight=1;w.rain=0;
    m.update({},0,{9,0,0},w,{},false,.1f);
    check(m.beds[Water].target.r>m.beds[Water].target.l&&m.beds[Rain].target.r==0);
    float dayBirds=m.beds[Birds].target.l;
    w.daylight=0;w.rain=0.f;w.cloud=.2f;
    m.update({},iron::pi,{9,0,0},w,{},false,.1f);
    check(m.beds[Water].target.l>m.beds[Water].target.r&&m.beds[Birds].target.l<dayBirds);
    check(m.beds[Insects].target.r>0&&m.beds[Rain].target.l==0);
    w.rain=.8f;w.cloud=.9f;
    m.update({},iron::pi,{9,0,0},w,{},false,.1f);
    check(m.beds[Rain].target.l>0&&m.beds[Birds].target.l==0&&m.beds[Insects].target.r==0);
    std::array<Animal,1> a{};
    a[0].species=2;a[0].state=Feed;a[0].p={8,0,0};
    m.clocks={{1,0}};
    m.update({},0,{9,0,0},w,a,false,.01f);
    auto& animal=m.voices[0];
    check(animal.clip>=Boar&&animal.clip<Boar+2&&animal.gain.r>animal.gain.l);
    m.update({},iron::pi,{9,0,0},w,a,false,.01f);
    check(animal.gain.r<animal.gain.l);
    for(int i=0;i<8;i++){
        int previous=m.previous[Report];
        m.update({},0,{9,0,0},w,{},true,.1f);
        check(m.previous[Report]!=previous);
        m.mix(output);
        float energy=0;
        for(float s:output){check(std::isfinite(s)&&std::abs(s)<=1);energy+=s*s;}
        check(energy>.01f);
    }
    m.beds[Wind].untilSplice=1;m.mix(output);
    check(m.beds[Wind].fade>0);

    // Verify real-sample-based mechanical foley clips & per-firearm report layering.
    for(int k=0;k<mechCount;++k){
        const auto& clip=m.bank[MechBase+k];
        check(clip.size()>500);
        float energy=0;
        for(float s:clip){check(std::isfinite(s)&&std::abs(s)<=1.f);energy+=s*s;}
        check(energy>.02f);
    }
    for(auto& v:m.voices) v.clip=-1;
    m.update({},0,{9,0,0},w,{},false,.01f);
    m.playMechanical(MechSound::BrassBounce,{1.5f,0,0},1.f,false,1.f);
    check(m.voices[0].clip==MechBase+static_cast<int>(MechSound::BrassBounce));
    check(m.voices[0].gain.r>m.voices[0].gain.l);
    m.playMechanical(MechSound::PumpBack,{-1.2f,0,0},1.f,false,1.f);
    check(m.voices[1].gain.l>m.voices[1].gain.r);
    m.mix(output);
    float mechEnergy=0;
    for(float s:output){check(std::isfinite(s)&&std::abs(s)<=1.f);mechEnergy+=s*s;}
    check(mechEnergy>.002f);

    for(int weapon=0;weapon<3;++weapon){
        for(auto& v:m.voices) v.clip=-1;
        m.disturbance=0;
        m.playFirearmReport(weapon,{0,0,-.7f},1.f);
        check(m.disturbance>0.f);
        check(m.voices[0].clip>=Report&&m.voices[0].clip<Report+4);
        check(m.voices[1].clip==(weapon==2?ShotBoom:ShotCrack));
        m.mix(output);
        float e=0;
        for(float s:output){check(std::isfinite(s)&&std::abs(s)<=1.f);e+=s*s;}
        check(e>.02f);
    }

    // Verify brush rustle + twig snap playback & spatial panning.
    {
        const auto& twig=m.bank[TwigSnap];
        check(twig.size()>500);
        float te=0;
        for(float s:twig){check(std::isfinite(s)&&std::abs(s)<=1.f);te+=s*s;}
        check(te>.02f);
        for(auto& v:m.voices) v.clip=-1;
        m.update({},0,{9,0,0},w,{},false,.01f);
        m.playBrushRustle({1.4f,-1.f,0},.85f,true);
        check(m.voices[0].clip>=Rustle&&m.voices[0].clip<Rustle+2);
        check(m.voices[1].clip==TwigSnap);
        check(m.voices[1].gain.r>m.voices[1].gain.l);
        m.mix(output);
        float be=0;
        for(float s:output){check(std::isfinite(s)&&std::abs(s)<=1.f);be+=s*s;}
        check(be>.005f);

        // Verify distinct thick bush-crashing foley (inBush=true)
        for(int k=0;k<2;++k){
            const auto& bc=m.bank[BushCrash1+k];
            check(bc.size()>10000);
            float bce=0;
            for(float s:bc){check(std::isfinite(s)&&std::abs(s)<=1.f);bce+=s*s;}
            check(bce>.10f);
        }
        for(auto& v:m.voices) v.clip=-1;
        m.update({},0,{9,0,0},w,{},false,.01f);
        m.playBrushRustle({-3.0f,0.f,0.f},.90f,true,true);
        check(m.voices[0].clip>=BushCrash1&&m.voices[0].clip<BushCrash1+2);
        check(m.voices[0].gain.l>m.voices[0].gain.r);
        m.mix(output);
        float bushMixE=0;
        for(float s:output){check(std::isfinite(s)&&std::abs(s)<=1.f);bushMixE+=s*s;}
        check(bushMixE>.005f);
    }

    // Verify spatial animal calls (all 6 species, calm + alarm) and water wading steps.
    for(int sp=0;sp<6;++sp){
        for(bool alarm:{false,true}){
            for(auto& v:m.voices) v.clip=-1;
            m.update({},0,{9,0,0},w,{},false,.01f);
            m.playAnimalCall(sp,{6.f,0,0},alarm,1.f);
            check(m.voices[0].clip>=0&&m.voices[0].gain.r>m.voices[0].gain.l);
            m.mix(output);
            float ae=0;
            for(float s:output){check(std::isfinite(s)&&std::abs(s)<=1.f);ae+=s*s;}
            check(ae>.002f);
        }
    }
    {
        for(auto& v:m.voices) v.clip=-1;
        m.update({},0,{9,0,0},w,{},false,.01f);
        m.playWaterStep({-1.5f,-1.f,0},.9f);
        check((m.voices[0].clip==WaterStep1||m.voices[0].clip==WaterStep2)&&m.voices[0].gain.l>m.voices[0].gain.r);
        m.mix(output);
        float we=0;
        for(float s:output){check(std::isfinite(s)&&std::abs(s)<=1.f);we+=s*s;}
        check(we>.002f);
    }
    // Verify flowing creek audio plays at creek bank and stays quiet at distant still pond.
    {
        Vec3 creek=vhunt::nearestCreekBank(0.f,0.f);
        m.update(creek,0,vhunt::nearestCreekBank(creek.x,creek.z),w,{},false,.01f);
        float creekGain=m.beds[Water].target.l+m.beds[Water].target.r;
        check(creekGain>.22f);
        // Far from creek (pond/hillside): nearestCreekBank keeps stream bed very quiet
        Vec3 farPos{creek.x+240.f,creek.y,creek.z};
        m.update(farPos,0,vhunt::nearestCreekBank(farPos.x,farPos.z),w,{},false,.01f);
        float farGain=m.beds[Water].target.l+m.beds[Water].target.r;
        check(farGain<.03f);
    }
    // Verify bird & insect ambience and perched bird calls are silenced during rain (>= 0.20).
    {
        Weather wr{};wr.daylight=1.f;wr.rain=.25f;wr.cloud=.85f;wr.wind={3.f,0,0};
        for(auto& v:m.voices) v.clip=-1;
        m.disturbance=0;m.nextBird=0;
        m.update({},0,{200,0,0},wr,{},false,.1f);
        check(m.beds[Birds].target.l==0.f&&m.beds[Birds].target.r==0.f);
        check(m.beds[Insects].target.l==0.f&&m.beds[Insects].target.r==0.f);
        for(const auto& v:m.voices) check(!(v.clip>=Call&&v.clip<Call+6));
    }
    // Verify loudness normalization: full-power rifle/shotgun report 50 ms RMS exceeds rainy
    // ambient bed RMS by >= 15 dB while staying smoothly bounded (|sample| <= 1.0).
    {
        Mixer mNorm(42);
        Weather wr{};wr.daylight=1.f;wr.rain=.55f;wr.cloud=.9f;wr.wind={4.f,0,0};
        mNorm.update({},0,{40,0,0},wr,{},false,.1f);
        // Settle beds directly to target gains for steady-state ambient RMS measurement
        for(int i=0;i<Call;++i) mNorm.beds[i].current=mNorm.beds[i].target;
        std::array<float,3200> ambBuf{}; // 50 ms stereo at 32 kHz (1600 frames * 2)
        mNorm.mix(ambBuf);
        double ambSq=0;
        for(float s:ambBuf) ambSq+=double(s)*double(s);
        double ambRms=std::sqrt(ambSq/double(ambBuf.size()));

        for(int weapon=0;weapon<3;++weapon){
            for(auto& v:mNorm.voices) v.clip=-1;
            mNorm.playFirearmReport(weapon,{0,0,-.7f},1.f);
            std::array<float,3200> shotBuf{};
            mNorm.mix(shotBuf);
            double shotSq=0;
            for(float s:shotBuf){
                check(std::isfinite(s)&&std::abs(s)<=1.f);
                shotSq+=double(s)*double(s);
            }
            double shotRms=std::sqrt(shotSq/double(shotBuf.size()));
            double deltaDb=20.0*std::log10(std::max(shotRms,1e-7)/std::max(ambRms,1e-7));
            check(deltaDb>=15.0);
        }
    }
    // Verify NO gunshot report WAV contains a secondary phantom bang (> 0.12 after 0.28 s).
    for(int r=0;r<4;++r){
        const auto& clip=m.bank[Report+r];
        size_t after=size_t(.28f*rate);
        for(size_t i=after;i<clip.size();++i)
            check(std::abs(clip[i])<=.12f);
    }
    // Verify DoeSnort has a gentle organic breath onset (zero explosive gunshot spike in first 20 ms).
    {
        const auto& snort=m.bank[DoeSnort];
        size_t earlyEnd=std::min(snort.size(),size_t(.020f*rate));
        float earlyPeak=0.f, fullPeak=0.f;
        for(size_t i=0;i<snort.size();++i){
            float a=std::abs(snort[i]);
            fullPeak=std::max(fullPeak,a);
            if(i<earlyEnd) earlyPeak=std::max(earlyPeak,a);
        }
        check(fullPeak>.50f && earlyPeak<fullPeak*.20f);
    }
    // Verify indoor Hunting Lodge mode silences all outdoor beds & perched bird calls.
    {
        Weather wf{};wf.daylight=1.f;wf.rain=.4f;wf.cloud=.6f;wf.wind={5.f,0,0};
        for(auto& v:m.voices) v.clip=-1;
        m.disturbance=0;m.nextBird=0;
        m.update({},0,{2,0,0},wf,{},false,.1f,true);
        check(m.beds[Birds].target.l==0.f&&m.beds[Water].target.l==0.f&&
              m.beds[Rain].target.l==0.f&&m.beds[Insects].target.l==0.f);
        check(m.beds[Wind].target.l>0.f&&m.beds[Wind].target.l<.015f);
        for(const auto& v:m.voices) check(v.clip<0);
    }
    // Verify real-sample hunting lure WAVs (lure_deer1..2, lure_boar1..2) load cleanly,
    // have immediate non-silent onset, and play cleanly for both uncupped & cupped calls.
    for(int c : {int(LureDeer), int(LureDeer+1), int(LureBoar), int(LureBoar+1)}) {
        check(m.bank[c].size()>=size_t(.8f*rate));
        float pk=0.f;
        double earlySq=0.0;
        size_t earlyN=std::min(m.bank[c].size(),size_t(.15f*rate));
        for(size_t i=0;i<m.bank[c].size();++i) {
            float s=m.bank[c][i];
            check(std::isfinite(s));
            pk=std::max(pk,std::abs(s));
            if(i<earlyN) earlySq+=double(s)*double(s);
        }
        check(pk>.70f && pk<=.90f && std::sqrt(earlySq/double(earlyN))>.04f);
    }
    for(int lureType : {0, 1}) {
        for(bool cupped : {false, true}) {
            for(auto& v:m.voices) v.clip=-1;
            m.playLureCall(lureType,cupped);
            std::array<float,2048> lb{};
            m.mix(lb);
            float pk=0.f;
            for(float s:lb) pk=std::max(pk,std::abs(s));
            check(pk>.01f && pk<=1.f);
        }
    }
    return 0;
}
}
