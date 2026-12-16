#include "habitat.hpp"
#include "texture_mips.hpp"
#include <algorithm>
#include <array>
#include <bitset>
#include <stdexcept>
#include <cmath>
#include <cstdint>
#include <vector>

namespace vhunt {
namespace {
using iron::Vec3;
using iron::WorldMesh;
using iron::WorldVertex;
constexpr float tau = 2 * iron::pi;
constexpr float step = 1.5f;
constexpr int chunkSize=30, chunkCount=54;
constexpr float extent=chunkSize*chunkCount*.5f;
constexpr int gridWidth=int(2*extent/step)+1;
int cell(float coordinate) {
    return std::clamp(int(std::floor((coordinate+extent)/chunkSize)),0,chunkCount-1);
}
int chunkAt(float x,float z) { return cell(z)*chunkCount+cell(x); }
float saturate(float t) { return std::clamp(t,0.f,1.f); }
float smooth(float a,float b,float value) {
    float t = saturate((value-a)/(b-a));
    return t*t*(3-2*t);
}
Vec3 mix(Vec3 a,Vec3 b,float t) { return a*(1-t)+b*t; }
struct Rand {
    uint32_t state;
    float unit() { state=1664525u*state+1013904223u; return (state>>8)*(1.f/16777216.f); }
    float range(float a,float b) { return a+(b-a)*unit(); }
};
constexpr std::array<float,6> crossings{-632,-345,-39,238,551,701};
float river(float z) {
    float bends=smooth(55,220,std::abs(z));
    return 12+5*std::sin(z*.055f+.4f)+2.4f*std::sin(z*.1f)
        +bends*(28*std::sin(z*.011f)+11*std::sin(z*.021f+.7f));
}
float width(float z) { return 3.65f+.95f*std::sin(.1f*z-.8f)+smooth(90,310,z)*1.6f; }
float level(float z) { return -.1f-.007f*z; }
float naturalGround(float x,float z) {
    float channel=river(z);
    float d=std::abs(x-channel)-width(z);
    float hillside=2.2f+.95f*std::sin(.082f*x+.034f*z)+1.4f*std::sin(.052f*z-.029f*x)
        +.36f*std::cos(.16f*x-.115f*z)+.27f*std::sin(.18f*z);
    hillside+=5*smooth(38,88,std::abs(x-channel))*(1+.5f*std::sin(z*.08f));
    float upland=smooth(32,90,std::abs(x-channel));
    float spine=std::sin(.025f*x+.013f*z+.75f*std::sin(.025f*z));
    hillside+=upland*(4.5f+11.f*spine*spine+3.f*std::cos(.037f*z));
    float highMoor=smooth(210,580,-z)*smooth(65,250,std::abs(x-channel));
    hillside+=highMoor*(12+13*std::sin(x*.010f-z*.013f)+7*std::cos(z*.018f));
    hillside+=9.f*smooth(playLimit+1,extent-3,std::max(std::abs(x),std::abs(z)));
    float bank=level(z)-.65f+smooth(-2,1.3f,d)*1.12f+smooth(0,17,d)*hillside;
    if(d>2.f) return bank;
    for(float crossing:crossings) {
        float ford=1-smooth(1.7f,4.2f,std::abs(z-crossing-.22f*(x-channel)));
        bank=std::max(bank,level(z)-.67f+.99f*ford);
    }
    return bank;
}
struct Pool { float x,z,rx,rz,surface=0; };
const auto pools=[] {
    std::array<Pool,4> basins{{{-410,-445,36,22},{435,-320,24,36},{-480,360,39,25},{395,460,31,22}}};
    for(auto& pond:basins) {
        float floor=naturalGround(pond.x,pond.z);
        for(int j=0;j<20;++j) {
            float a=tau*j/20;
            floor=std::min(floor,naturalGround(pond.x+1.55f*pond.rx*std::cos(a),pond.z+1.55f*pond.rz*std::sin(a)));
        }
        pond.surface=floor-.48f;
    }
    return basins;
}();
float shoreScale(const Pool& p,float angle) {
    return 1.f+.057f*std::sin(3*angle+p.x*.03f)+.031f*std::sin(5*angle-p.z*.02f);
}
float poolRadius(const Pool& p,float x,float z) {
    float dx=(x-p.x)/p.rx,dz=(z-p.z)/p.rz;
    return std::hypot(dx,dz)/shoreScale(p,std::atan2(dz,dx));
}
struct BlindSite { float x, z, yaw; const char* name; };
constexpr std::array<BlindSite, 3> blindSites{{
    {  315.f, -385.f,  2.31f, "North Blind"},
    {  -51.f,  420.f,  1.57f, "Creek Blind"},
    { -455.f,  260.f, -2.12f, "Ridge Blind"}
}};
float shape(float x,float z) {
    float result=naturalGround(x,z);
    for(const auto& p:pools) {
        if(std::abs(x-p.x)>p.rx*2.15f || std::abs(z-p.z)>p.rz*2.15f) continue;
        float rad=poolRadius(p,x,z);
        if(rad>=1.97f) continue;
        float bowl=p.surface-1.65f+2.35f*smooth(.65f,1.08f,rad);
        float blend=smooth(1.10f,1.97f,rad);
        result=(1-blend)*bowl+blend*result;
        break;
    }
    // Smooth level earthen pads under the 3 hunting blinds so walls never bury on slopes
    // and the rear walk-in doorway meets the floor flush.
    for(const auto& b:blindSites) {
        float dist=std::hypot(x-b.x,z-b.z);
        if(dist<6.0f) {
            float padY=naturalGround(b.x,b.z);
            float blend=1.f-smooth(2.6f,6.0f,dist);
            result=(1.f-blend)*result+blend*padY;
        }
    }
    return result;
}
struct HabitatWeights { float pine,heath,marsh; };
HabitatWeights weights(float x,float z) {
    float d=std::abs(x-river(z))-width(z);
    float margin=1-smooth(2,12,d);
    for(const auto& p:pools) {
        if(std::abs(x-p.x)<p.rx+18 && std::abs(z-p.z)<p.rz+18)
            margin=std::max(margin,1-smooth(.97f,1.42f,poolRadius(p,x,z)));
    }
    float heath=smooth(180,530,-z)*smooth(40,150,std::abs(x-river(z)))*
        (.70f+.30f*std::sin(x*.017f+z*.015f));
    return {smooth(45,180,-x)*(1-heath),heath,margin};
}
const std::vector<float>& heights() {
    static const auto grid=[] {
        std::vector<float> h(gridWidth*gridWidth);
        for(int z=0;z<gridWidth;++z) for(int x=0;x<gridWidth;++x)
            h[z*gridWidth+x]=shape(step*x-extent,step*z-extent);
        return h;
    }();
    return grid;
}
float trail(float z) { return -1.5f+2.9f*std::sin(z*.071f)+1.1f*std::sin(z*.17f+.8f)+
        smooth(55,220,std::abs(z))*(28*std::sin(z*.011f)+11*std::sin(z*.021f+.7f)); }
float meadowDistance(float x,float z) {
    constexpr std::array<Vec3,15> clearings{{{-5,1.0f,-8},{-101,1.45f,82},{96,1.18f,-116},{147,1.38f,98},{-162,1.1f,-95},
        {-358,1.75f,-390},{349,1.65f,-354},{-499,1.55f,287},{366,1.7f,405},
        {-601,2.1f,-611},{595,1.8f,-554},{-611,1.8f,587},{616,1.9f,602},{95,1.55f,-626},{-139,1.65f,611}}};
    float nearest=100;
    for(auto c:clearings) {
        float a=(x-c.x)/(19.f*c.y),b=(z-c.z)/(25.f*c.y);
        nearest=std::min(nearest,a*a+b*b);
    }
    return nearest;
}
enum Tile { Meadow, Soil, Bark, Birch, Needle, Leaf, Rock, Ripple, Straw, Count };
GLuint makeAtlas() {
    // Every material has a 28px seamless interior and two wrapped border texels.
    // XR64's packed-model sampler stops at LOD 5, where each tile is one texel.
    std::array<unsigned char,256*256*4> atlas{};
    for(int k=0;k<Count;++k) {
        Rand r{0x48155u+unsigned(k)*0x400};
        std::array<float,28*28> tile{};
        for(int y=0;y<28;++y) for(int x=0;x<28;++x) {
            float grain=r.range(-.055f,.055f);
            float n=std::sin(tau*(x/28.f+2*y/28.f))*.018f;
            tile[y*28+x]=.91f+grain+n;
        }
        auto mark=[&](int x,int y,float value) {
            tile[((y%28+28)%28)*28+(x%28+28)%28]=value;
        };
        int marks=k==Rock?34:88;
        for(int i=0;i<marks;++i) {
            int x=int(r.unit()*28),y=int(r.unit()*28);
            int len=int(r.range(2,7));
            float light=r.range(k==Meadow?.75f:.65f,.99f);
            if(k==Birch) light=r.range(.28f,.8f);
            for(int j=0;j<len;++j) {
                switch(k) {
                case Meadow: case Straw: case Needle: mark(x+j/3,y+j,light); break;
                case Soil: mark(x+j/2,y+j/3,light); break;
                case Bark: mark(x+j/5,y+j,light); break;
                case Birch: case Ripple: mark(x+j,y+j/6,light); break;
                case Leaf: mark(x+j/2,y+j/3,light); mark(x+j/2,y+j/3+1,light*.96f); break;
                case Rock: mark(x+j,y+j/3,light*.95f); break;
                default: break;
                }
            }
        }
        for(int y=0;y<32;++y) for(int x=0;x<32;++x) {
            float v=tile[((y+26)%28)*28+(x+26)%28];
            auto p=4*((k/8*32+y)*256+k%8*32+x);
            atlas[p]=atlas[p+1]=atlas[p+2]=static_cast<unsigned char>(saturate(v)*255);
            atlas[p+3]=0; // The model atlas alpha controls emission.
        }
    }
    GLuint id;
    glGenTextures(1,&id);
    glBindTexture(GL_TEXTURE_2D,id);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_CLAMP_TO_EDGE);
    iron::uploadModelAtlas(atlas.data());
    return id;
}
WorldVertex tex(Vec3 p,Vec3 c,float u,float v,Tile tile) {
    return {p,c,u,v,3,static_cast<float>(tile)};
}
WorldVertex solid(Vec3 p,Vec3 c) { return {p,c}; }
void tri(WorldMesh& m, WorldVertex a,WorldVertex b,WorldVertex c) { m.insert(m.end(),{a,b,c}); }
void quad(WorldMesh& m,WorldVertex a,WorldVertex b,WorldVertex c,WorldVertex d) { tri(m,a,b,c); tri(m,a,c,d); }
struct Tree { float x,z,size,angle; int kind; int variant=0; float shade=1; };
WorldMesh treeModel(int kind,int variant);
float crownRadius(const Tree& tree) {
    static const auto radii=[] {
        std::array<float,12> r{};
        for(int i=0;i<12;++i)
            for(const auto& v:treeModel(i/4,i%4))
                r[i]=std::max(r[i],std::hypot(v.position.x,v.position.z));
        return r;
    }();
    return tree.size*radii[tree.kind*4+tree.variant];
}
const std::vector<Tree>& trees() {
    static const auto result=[] {
        std::vector<Tree> list;
        Rand r{86388},instances{9367};
        std::array<std::vector<unsigned>,chunkCount*chunkCount> buckets;
        auto add=[&](Tree t) {
            if(std::abs(t.x-river(t.z))<width(t.z)+3.f || std::abs(t.x-trail(t.z))<2.8f) return;
            for(const auto& p:pools)
                if(std::abs(t.x-p.x)<p.rx*1.3f && std::abs(t.z-p.z)<p.rz*1.3f && poolRadius(p,t.x,t.z)<1.26f) return;
            // Keep space between neighboring crowns, while leaving the creek,
            // its accessible shore, and physical landmarks clear of clipping trees.
            t.variant=int(instances.unit()*4);
            const float myCrown=crownRadius(t);
            for(const auto& lm:landmarks()) {
                if(lm.kind==LandmarkKind::Meadow) continue;
                float clear=(lm.kind==LandmarkKind::GreatTree)     ? (8.5f+myCrown)
                          : (lm.kind==LandmarkKind::RockFormation) ? (7.5f+.6f*myCrown)
                          : (lm.kind==LandmarkKind::HuntingBlind)  ? (6.0f+.7f*myCrown)
                                                                   : (6.5f+.6f*myCrown);
                if(std::hypot(t.x-lm.pos.x,t.z-lm.pos.z)<clear) return;
            }
            for(int z=cell(t.z-18);z<=cell(t.z+18);++z) for(int x=cell(t.x-18);x<=cell(t.x+18);++x)
                for(unsigned j:buckets[z*chunkCount+x]) {
                    const auto& other=list[j];
                    if(std::hypot(other.x-t.x,other.z-t.z)<crownRadius(other)+myCrown) return;
                }
            t.shade=instances.range(.86f,1.07f);
            buckets[chunkAt(t.x,t.z)].push_back(list.size());
            list.push_back(t);
        };
        // Framing trees use the same bank, path and spacing rules as the forest.
        for(Tree t:std::array<Tree,5>{{{-7,8,1.1f,.4f,2},{-15,2,1.1f,3,0},
            {9,2,1.05f,2,2},{5,-20,.9f,1,2},{-21,-18,1,1,0}}}) add(t);
        for(int iz=-100;iz<=100;++iz) for(int ix=-100;ix<=100;++ix) {
            float x=8*ix+r.range(-3,3),z=8*iz+r.range(-3,3);
            float meadow=meadowDistance(x,z);
            if(meadow<1.17f) continue;
            float density=.63f+.20f*std::sin(.09f*z+.13f*x);
            auto brush=weights(x,z);
            density*=1-.76f*brush.heath;
            density*=1-.27f*smooth(90,260,x);
            if(r.unit()>density) continue;
            int kind=int(r.unit()*3);
            if(r.unit()<brush.pine) kind=0;
            if(brush.marsh>.55f || (x>180 && r.unit()<.43f)) kind=2;
            add({x,z,r.range(.69f,1.32f),r.range(0,tau),kind});
        }
        return list;
    }();
    return result;
}
const auto& treeCells() {
    static const auto index=[] {
        std::array<std::vector<size_t>,chunkCount*chunkCount> cells;
        const auto& forest=trees();
        for(size_t i=0;i<forest.size();++i) cells[chunkAt(forest[i].x,forest[i].z)].push_back(i);
        return cells;
    }();
    return index;
}
// Keep height and quantized ground color in memory; triangle batches exist
// only around the camera. Neighboring chunks read the same boundary samples.
struct Color8 { uint8_t r,g,b; };
const std::vector<Color8>& groundColors() {
    static const auto result=[] {
        std::vector<uint8_t> shadows(gridWidth*gridWidth);
        for(const Tree& t:trees()) {
            for(int iz=std::max(0,int((t.z-5+extent)/step));iz<=std::min(gridWidth-1,int((t.z+13+extent)/step));++iz)
                for(int ix=std::max(0,int((t.x-14+extent)/step));ix<=std::min(gridWidth-1,int((t.x+4+extent)/step));++ix) {
                    float dx=ix*step-extent-t.x, dz=iz*step-extent-t.z;
                    float along=(-dx*.80f+dz*.60f)/(13*t.size),cross=(dx*.60f+dz*.80f)/(3*t.size);
                    uint8_t amount=uint8_t(255*saturate(1-cross*cross-(along-.41f)*(along-.41f)*3.1f));
                    auto& shadow=shadows[iz*gridWidth+ix]; shadow=std::max(shadow,amount);
                }
        }
        const auto& h=heights();
        std::vector<Color8> colors(gridWidth*gridWidth);
        for(int iz=0;iz<gridWidth;++iz) for(int ix=0;ix<gridWidth;++ix) {
            float x=ix*step-extent,z=iz*step-extent;
            int k=iz*gridWidth+ix;
            float wash=.5f+.25f*std::sin(.16f*x+.09f*z)+.25f*std::cos(.12f*z-.17f*x);
            auto biome=weights(x,z);
            Vec3 c=mix({.46f,.48f,.25f},{.70f,.64f,.35f},wash);
            c=mix(c,mix({.35f,.38f,.25f},{.55f,.49f,.31f},wash),biome.pine*.84f);
            c=mix(c,mix({.47f,.37f,.33f},{.69f,.59f,.39f},wash),biome.heath);
            c=mix(c,{.41f,.49f,.35f},biome.marsh*.78f);
            float d=std::abs(x-river(z))-width(z);
            c=mix({.63f,.54f,.39f},c,smooth(0,3.8f,d));
            float path=1-smooth(.4f,1.9f,std::abs(x-trail(z)));
            c=mix(c,{.63f,.52f,.35f},path*.90f);
            float slope=(h[iz*gridWidth+std::min(ix+1,gridWidth-1)]-h[iz*gridWidth+std::max(ix-1,0)])/(2*step);
            c=mix(c,{.22f,.30f,.22f},shadows[k]*(.72f/255))*std::clamp(.99f+.16f*slope,.81f,1.10f);
            colors[k]={uint8_t(255*saturate(c.x)),uint8_t(255*saturate(c.y)),uint8_t(255*saturate(c.z))};
        }
        return colors;
    }();
    return result;
}
WorldMesh terrainChunk(int cx,int cz) {
    constexpr int side=int(chunkSize/step);
    const auto& colors=groundColors();
    const auto& h=heights();
    std::array<WorldVertex,(side+1)*(side+1)> vertices;
    for(int z=0;z<=side;++z) for(int x=0;x<=side;++x) {
        int ix=cx*side+x,iz=cz*side+z,k=iz*gridWidth+ix;
        float px=ix*step-extent,pz=iz*step-extent;
        auto c=colors[k];
        vertices[z*(side+1)+x]=tex({px,h[k],pz},{c.r/255.f,c.g/255.f,c.b/255.f},px*.55f,pz*.55f,Meadow);
    }
    WorldMesh mesh;
    mesh.reserve(6*side*side);
    for(int z=0;z<side;++z) for(int x=0;x<side;++x) {
        int a=z*(side+1)+x;
        quad(mesh,vertices[a],vertices[a+side+1],vertices[a+side+2],vertices[a+1]);
    }
    return mesh;
}
void stem(WorldMesh& m,Vec3 base,Vec3 tip,float r0,float r1,Tile tile,Vec3 pigment,int sides) {
    Vec3 axis=tip-base;
    float height=iron::length(axis);
    if(height<.001f) return;
    axis=axis*(1/height);
    Vec3 span=std::abs(axis.y)>.9f ? Vec3{1,0,0}:Vec3{axis.z,0,-axis.x};
    span=span*(1/iron::length(span));
    Vec3 side{axis.y*span.z-axis.z*span.y,axis.z*span.x-axis.x*span.z,axis.x*span.y-axis.y*span.x};
    span={side.y*axis.z-side.z*axis.y,side.z*axis.x-side.x*axis.z,side.x*axis.y-side.y*axis.x};
    auto at=[&](int i,bool upper) {
        float a=tau*i/sides;
        Vec3 normal=span*std::cos(a)+side*std::sin(a);
        float light=.76f+.19f*normal.x-.13f*normal.z;
        return tex((upper?tip:base)+normal*(upper?r1:r0),pigment*(light*(upper?1:.91f)),
                   float(i)*r0*tau/sides,upper?height*.85f:0,tile);
    };
    for(int i=0;i<sides;++i) quad(m,at(i,false),at(i+1,false),at(i+1,true),at(i,true));
}
void crown(WorldMesh& m,Vec3 base,float widthX,float widthZ,float h,Vec3 color,Rand& r,Tile tile,bool pointed) {
    constexpr int n=12;
    std::array<WorldVertex,n> rim,upper;
    float turn=r.range(0,tau);
    for(int i=0;i<n;++i) {
        float a=tau*i/n+turn;
        float x=std::cos(a),z=std::sin(a);
        float rad=r.range(.82f,1.08f);
        if(pointed && i%2) rad*=.76f;
        float y=pointed?(i%2?.18f:-.06f):r.range(-.17f,.12f);
        Vec3 p=base+Vec3{x*rad*widthX,y*h,z*rad*widthZ};
        float sun=.78f+.16f*x-.13f*z;
        rim[i]=tex(p,color*(sun*r.range(.84f,1.02f)),p.x*.6f+p.z*.4f,p.y*.65f,tile);
        p=base+Vec3{x*rad*widthX*(pointed?.35f:.81f),h*r.range(.45f,.68f),z*rad*widthZ*(pointed?.35f:.81f)};
        upper[i]=tex(p,color*(sun+.12f),p.x*.6f+p.z*.4f,p.y*.65f,tile);
    }
    Vec3 peak=base+Vec3{r.range(-.16f,.16f)*widthX,h,r.range(-.18f,.18f)*widthZ};
    auto top=tex(peak,color*1.12f,peak.x*.6f+peak.z*.4f,peak.y*.65f,tile);
    auto bottom=tex(base+Vec3{0,-h*(pointed?.06f:.45f),0},color*.66f,1,1,tile);
    for(int i=0;i<n;++i) {
        int j=(i+1)%n;
        quad(m,rim[j],rim[i],upper[i],upper[j]);
        tri(m,upper[j],upper[i],top);
        tri(m,rim[i],rim[j],bottom);
    }
}
void groundCrown(WorldMesh& m,float x,float z,float widthX,float widthZ,float h,
                 Vec3 color,Rand& r,Tile tile,float slopeAlign,float embed) {
    constexpr int n=12;
    Vec3 gn=groundNormal(x,z);
    Vec3 up=mix({0,1,0},gn,slopeAlign);
    float upLen=iron::length(up);
    up=upLen>1e-5f?up*(1.f/upLen):Vec3{0,1,0};
    Vec3 tX{up.y, -up.x, 0.f}; // cross(up, {0,0,1})
    float tXLen=iron::length(tX);
    tX=tXLen>1e-5f?tX*(1.f/tXLen):Vec3{1,0,0};
    Vec3 tZ{tX.y*up.z-tX.z*up.y, tX.z*up.x-tX.x*up.z, tX.x*up.y-tX.y*up.x};

    Vec3 base{x,groundHeight(x,z),z};
    std::array<WorldVertex,n> rim,upper;
    float turn=r.range(0,tau);
    float minGround=base.y;
    for(int i=0;i<n;++i) {
        float a=tau*i/n+turn;
        float cx=std::cos(a),cz=std::sin(a);
        float rad=r.range(.82f,1.08f);
        float yOff=r.range(-.14f,.06f);
        Vec3 p=base+tX*(cx*rad*widthX)+tZ*(cz*rad*widthZ)+up*(yOff*h);
        float gRim=groundHeight(p.x,p.z);
        minGround=std::min(minGround,gRim);
        // Seat every perimeter rim vertex cleanly into the local terrain surface so no edge floats on slopes.
        p.y=std::min(p.y,gRim-embed);
        float sun=.78f+.16f*cx-.13f*cz;
        rim[i]=tex(p,color*(sun*r.range(.84f,1.02f)),p.x*.6f+p.z*.4f,p.y*.65f,tile);

        Vec3 pu=base+tX*(cx*rad*widthX*.81f)+tZ*(cz*rad*widthZ*.81f)+up*(h*r.range(.45f,.68f));
        float gUpper=groundHeight(pu.x,pu.z);
        pu.y=std::max(pu.y,gUpper+h*.22f);
        upper[i]=tex(pu,color*(sun+.12f),pu.x*.6f+pu.z*.4f,pu.y*.65f,tile);
    }
    Vec3 peak=base+tX*(r.range(-.16f,.16f)*widthX)+tZ*(r.range(-.18f,.18f)*widthZ)+up*h;
    peak.y=std::max(peak.y,groundHeight(peak.x,peak.z)+h*.42f);
    auto top=tex(peak,color*1.12f,peak.x*.6f+peak.z*.4f,peak.y*.65f,tile);
    auto bottom=tex({x,minGround-h*.45f-embed,z},color*.66f,1,1,tile);
    for(int i=0;i<n;++i) {
        int j=(i+1)%n;
        quad(m,rim[j],rim[i],upper[i],upper[j]);
        tri(m,upper[j],upper[i],top);
        tri(m,rim[i],rim[j],bottom);
    }
}
Vec3 treeAxis(int kind,Rand& r) {
    float height=(kind==0?13.f:kind==1?10.f:11.f)*r.range(.90f,1.1f);
    return {r.range(-.55f,.55f),height,r.range(-.55f,.55f)};
}
Rand treeRandom(int kind, int variant) {
    return {uint32_t(2389+variant*781+kind*2994)};
}
WorldMesh treeModel(int kind,int variant) {
    Rand r=treeRandom(kind,variant);
    Vec3 lean=treeAxis(kind,r);
    float height=lean.y;
    WorldMesh m;
    if(kind<2) {
        // Terminate conifer trunk cleanly inside the upper canopy so leaning stems never pierce the narrow cone apex.
        stem(m,{},lean*.78f,.28f,.03f,Bark,{.46f,.34f,.23f},7);
        Vec3 leaf=kind==0?Vec3{.23f,.39f,.32f}:Vec3{.31f,.43f,.27f};
        for(int i=0;i<5;++i) {
            float t=(i==4)?.74f:(i+1)*.153f;
            float w=(1-t)*height*r.range(.22f,.28f);
            crown(m,lean*t,w,w*.95f,height*(i==4?.27f:.33f),leaf*(.84f+.052f*i),r,Needle,true);
        }
    } else {
        Vec3 bark{.91f,.86f,.69f};
        stem(m,{},lean*.53f,.21f,.14f,Birch,bark,8);
        // Terminate birch upper trunk inside the top foliage cluster so white bark never pokes above the crown.
        stem(m,lean*.53f,lean*.90f,.14f,.025f,Birch,bark,7);
        float initial=r.range(0,tau);
        Vec3 color=mix({.53f,.60f,.26f},{.79f,.67f,.28f},r.unit());
        for(int i=0;i<6;++i) {
            float t=.37f+i*.077f, a=initial+i*2.39f, len=(1-t)*r.range(3.2f,4.6f);
            Vec3 end=lean*t+Vec3{std::cos(a)*len,height*.22f,std::sin(a)*len};
            stem(m,lean*t,end,.105f-i*.01f,.025f,Birch,bark,5);
            crown(m,end,len*.81f+.45f,len*.73f+.44f,2.1f,color*r.range(.88f,1.08f),r,Leaf,false);
        }
        crown(m,lean*.90f,r.range(1.45f,1.85f),1.65f,2.3f,color*1.04f,r,Leaf,false);
    }
    return m;
}
WorldMesh distantTree(int kind,int variant) {
    Rand r=treeRandom(kind,variant);
    Vec3 axis=treeAxis(kind,r);
    WorldMesh mesh;
    stem(mesh,{},axis*.75f,.25f,.10f,kind==2?Birch:Bark,kind==2?Vec3{.8f,.77f,.63f}:Vec3{.42f,.34f,.23f},4);
    int tiers=kind==2?1:2;
    for(int tier=0;tier<tiers;++tier) {
        float base=kind==2?.54f:.19f+tier*.32f;
        float width=kind==2?3.4f:(tier==0?2.8f:1.75f);
        Vec3 foliage=kind==2?Vec3{.62f,.60f,.27f}:kind==0?Vec3{.25f,.38f,.31f}:Vec3{.32f,.44f,.29f};
        for(int i=0;i<7;++i) {
            auto rim=[&](int j,bool upper) {
                float a=tau*j/7;
                float scale=upper?.71f:1.f;
                Vec3 p=axis*(base+(upper?.32f:0))+Vec3{std::cos(a)*width*scale,0,std::sin(a)*width*scale};
                Vec3 c=foliage*(.85f+.14f*std::cos(a)-.10f*std::sin(a)+(upper?.09f:0));
                return tex(p,c,p.x*.6f+p.z*.4f,p.y*.65f,kind==2?Leaf:Needle);
            };
            auto top=tex(axis*(kind==2?1.13f:base+.50f),foliage*1.04f,0,1,kind==2?Leaf:Needle);
            if(kind==2) {
                quad(mesh,rim(i+1,false),rim(i,false),rim(i,true),rim(i+1,true));
                tri(mesh,rim(i+1,true),rim(i,true),top);
            } else tri(mesh,rim(i+1,false),rim(i,false),top);
        }
    }
    return mesh;
}
float minTreeBaseY(float x, float z, float radius) {
    float low = groundHeight(x, z);
    for (int k = 0; k < 8; ++k) {
        float a = tau * float(k) / 8.f;
        low = std::min(low, groundHeight(x + radius * std::cos(a), z + radius * std::sin(a)));
    }
    return low;
}
WorldMesh forestChunk(size_t bucket,bool distant) {
    static const auto models=[] {
        std::array<WorldMesh,24> m;
        for(int i=0;i<12;++i) { m[i]=treeModel(i/4,i%4); m[12+i]=distantTree(i/4,i%4); }
        return m;
    }();
    WorldMesh out;
    for(size_t i:treeCells()[bucket]) {
        const Tree& t=trees()[i];
        const auto& model=models[(distant?12:0)+t.kind*4+t.variant];
        float baseR = (t.kind == 2 ? .24f : .32f) * t.size;
        Vec3 origin{t.x, minTreeBaseY(t.x, t.z, baseR) - .65f, t.z};
        float c=std::cos(t.angle),s=std::sin(t.angle),shade=t.shade;
        for(auto v:model) {
            auto p=v.position;
            v.position=origin+Vec3{p.x*c-p.z*s,p.y,p.z*c+p.x*s}*t.size;
            v.color=v.color*shade;
            out.push_back(v);
        }
    }
    return out;
}
void addWater(WorldMesh& m,int cx,int cz) {
    float x0=cx*chunkSize-extent,z0=cz*chunkSize-extent;
    Rand r{uint32_t(6624+cz*3877+cx*983)};
    if(std::abs(x0+chunkSize*.5f-river(z0+chunkSize*.5f))<45.f) {
        auto vertex=[](float z,float across) {
            float x=river(z)+across*(width(z)+1.4f);
            float v=.94f+.055f*std::sin(z*.54f+across*4);
            Vec3 c=mix({.25f,.42f,.41f},{.49f,.59f,.51f},std::pow(std::abs(across),1.65f));
            return tex({x,level(z),z},c*v,x*.23f,z*.86f,Ripple);
        };
        for(int z=int(z0);z<int(z0)+chunkSize;++z) for(int j=0;j<8;++j) {
            float a=(j-4)*.25f,b=a+.25f;
            float mid=river(z+.5f)+(a+b)*.5f*(width(z+.5f)+1.4f);
            if(cell(mid)!=cx) continue;
            auto v0=vertex(z,a), v1=vertex(z+1,a), v2=vertex(z+1,b), v3=vertex(z,b);
            // Skip quads completely buried under dry ford crests or steep bank dirt.
            if(groundHeight(v0.position.x,v0.position.z)>v0.position.y+.02f &&
               groundHeight(v1.position.x,v1.position.z)>v1.position.y+.02f &&
               groundHeight(v2.position.x,v2.position.z)>v2.position.y+.02f &&
               groundHeight(v3.position.x,v3.position.z)>v3.position.y+.02f) continue;
            quad(m,v0,v1,v2,v3);
        }
        for(int i=0;i<165;++i) {
            float z=r.range(z0,z0+chunkSize),x=river(z)+r.range(-.92f,.92f)*width(z);
            if(cell(x)!=cx || waterDepth(x,z)<=.04f) continue;
            float y=level(z)+.013f,w=r.range(.11f,.86f),l=r.range(.018f,.075f);
            Vec3 c=mix({.42f,.55f,.52f},{.73f,.74f,.60f},r.unit());
            auto water=[&](float dx,float dz){return solid({x+dx,y-.007f*dz,z+dz},c);};
            quad(m,water(-w,0),water(-w*.26f,l),water(w,0),water(w*.12f,-l*.4f));
        }
    }
    for(const auto& pool:pools) {
        if(pool.x+1.2f*pool.rx<x0 || pool.x-1.2f*pool.rx>x0+chunkSize ||
           pool.z+1.2f*pool.rz<z0 || pool.z-1.2f*pool.rz>z0+chunkSize) continue;
        float y=pool.surface;
        auto surface=[&](float x,float z) {
            float shore=smooth(.52f,1.f,poolRadius(pool,x,z));
            auto c=mix({.26f,.39f,.39f},{.47f,.54f,.43f},shore);
            return tex({x,y,z},c*(.98f+.035f*std::sin(z*.78f+x*.14f)),x*.27f,z*.91f,Ripple);
        };
        for(int iz=0;iz<chunkSize;iz+=2) for(int ix=0;ix<chunkSize;ix+=2) {
            float x=x0+ix,z=z0+iz;
            if(poolRadius(pool,x+1,z+1)>1.12f) continue;
            quad(m,surface(x,z),surface(x,z+2),surface(x+2,z+2),surface(x+2,z));
        }
        for(int i=0;i<95;++i) {
            float x=r.range(x0,x0+chunkSize),z=r.range(z0,z0+chunkSize);
            if(poolRadius(pool,x,z)>.90f || std::sin(z*.58f+x*.14f)<.24f) continue;
            float w=r.range(.15f,.83f),l=r.range(.025f,.075f);
            Vec3 glint=mix({.36f,.51f,.47f},{.65f,.67f,.55f},r.unit());
            tri(m,solid({x-w,y+.014f,z},glint),solid({x,y+.014f,z+l},glint),
                  solid({x+w,y+.014f,z-l*.32f},glint));
        }
    }
}
struct ChunkProp {
    float x, z, wx, wz, h, radius, colorMix;
    bool isRock;
    uint32_t seed;
};
struct RockCollider { float x, z, radius; };

std::vector<ChunkProp> chunkProps(int cx, int cz) {
    Rand pr{uint32_t(418279 + 7919 * cx + 30103 * cz)};
    float x0 = cx * chunkSize - extent, z0 = cz * chunkSize - extent;
    struct Footprint { float x, z, r; };
    std::vector<Footprint> placed;
    std::vector<ChunkProp> out;
    auto reserve = [&](float x, float z, float radius) {
        if (std::hypot(x, z - 12.f) < radius + 5.f) return false;
        float west = river(z) - width(z) - .86f, east = river(z) + width(z) + .86f;
        if (std::min(std::abs(x - west), std::abs(x - east)) < radius + .60f) return false;
        for (float ford : crossings) {
            float middle = river(ford);
            if (std::abs(z - ford - .22f * (x - middle)) < radius + 4.5f &&
                std::abs(x - middle) < width(ford) + radius + 3.5f) return false;
        }
        for (const auto& p : pools) {
            if (std::abs(x - p.x) < p.rx * 1.3f && std::abs(z - p.z) < p.rz * 1.3f &&
                std::abs(poolRadius(p, x, z) - .956f) * std::min(p.rx, p.rz) < radius + .65f) return false;
        }
        for (const auto& lm : landmarks()) {
            if (lm.kind == LandmarkKind::Meadow) continue;
            float clear = (lm.kind == LandmarkKind::RockFormation)   ? 7.0f
                        : (lm.kind == LandmarkKind::SpringWaterfall) ? 6.0f
                        : (lm.kind == LandmarkKind::GreatTree)       ? 4.8f
                                                                     : 4.2f;
            if (std::hypot(x - lm.pos.x, z - lm.pos.z) < clear + radius) return false;
        }
        for (int iz = cell(z - radius - 3); iz <= cell(z + radius + 3); ++iz)
            for (int ix = cell(x - radius - 3); ix <= cell(x + radius + 3); ++ix) {
                for (size_t id : treeCells()[iz * chunkCount + ix]) {
                    const auto& t = trees()[id];
                    if (std::hypot(t.x - x, t.z - z) < radius + .32f * t.size) return false;
                }
            }
        for (const auto& item : placed)
            if (std::hypot(item.x - x, item.z - z) < radius + item.r) return false;
        placed.push_back({x, z, radius});
        return true;
    };
    for (int i = 0; i < 6; ++i) {
        float x = pr.range(x0 + 2.6f, x0 + chunkSize - 2.6f);
        float z = pr.range(z0 + 2.6f, z0 + chunkSize - 2.6f);
        auto env = weights(x, z);
        float w = pr.range(.42f, 1.52f);
        float wzScale = pr.range(.62f, 1.23f);
        float cMix = pr.unit();
        uint32_t seed = pr.state ^ uint32_t(i * 2654435761u);
        if (i < 2) {
            if (inWater(x, z) || std::abs(x - trail(z)) < w + 1.5f || !reserve(x, z, w * 1.4f)) continue;
            float wz = w * wzScale;
            float colR = std::max(w, wz) * 0.88f;
            out.push_back({x, z, w, wz, w * .55f, colR, cMix, true, seed});
        } else {
            if (inWater(x, z) || std::abs(x - trail(z)) < 2.f || !reserve(x, z, w * 1.12f)) continue;
            out.push_back({x, z, w, w * .78f, w * (.69f - .33f * env.heath), w * .85f, cMix, false, seed});
        }
    }
    return out;
}

const std::array<std::vector<RockCollider>, chunkCount * chunkCount>& rockCells() {
    static const auto cells = [] {
        std::array<std::vector<RockCollider>, chunkCount * chunkCount> table;
        for (int cz = 0; cz < chunkCount; ++cz) {
            for (int cx = 0; cx < chunkCount; ++cx) {
                auto& dst = table[cz * chunkCount + cx];
                for (const auto& p : chunkProps(cx, cz)) {
                    if (p.isRock) dst.push_back({p.x, p.z, p.radius});
                }
            }
        }
        auto addCollider = [&](float x, float z, float r) {
            int cx = cell(x), cz = cell(z);
            table[cz * chunkCount + cx].push_back({x, z, r});
        };
        for (const auto& lm : landmarks()) {
            if (lm.kind == LandmarkKind::RockFormation) {
                addCollider(lm.pos.x, lm.pos.z, 2.8f);
                float c = std::cos(lm.yaw), s = std::sin(lm.yaw);
                for (auto off : std::array<std::pair<float, float>, 3>{{{3.0f, 1.2f}, {-2.8f, 1.5f}, {.4f, -3.1f}}}) {
                    float rx = lm.pos.x + off.first * c - off.second * s;
                    float rz = lm.pos.z + off.first * s + off.second * c;
                    addCollider(rx, rz, 1.8f);
                }
            } else if (lm.kind == LandmarkKind::GreatTree) {
                addCollider(lm.pos.x, lm.pos.z, 1.05f);
            } else if (lm.kind == LandmarkKind::HuntingBlind) {
                // 4 corner posts + 3 solid waist-high walls; rear doorway (+Z local) left open so player can enter!
                float c = std::cos(lm.yaw), s = std::sin(lm.yaw);
                auto wallPt = [&](float lx, float lz, float rad) {
                    addCollider(lm.pos.x + lx * c - lz * s, lm.pos.z + lx * s + lz * c, rad);
                };
                for (float sx : {-1.22f, 1.22f}) {
                    for (float sz : {-1.22f, 1.22f}) wallPt(sx, sz, .22f);
                    wallPt(sx, 0.f, .22f);
                }
                wallPt(0.f, -1.22f, .32f); // front wall
            } else if (lm.kind == LandmarkKind::SpringWaterfall) {
                float c = std::cos(lm.yaw), s = std::sin(lm.yaw);
                // Upper rock headwall at local (0, -2.6f) behind the spring (leaving creek shore accessible).
                addCollider(lm.pos.x + 2.6f * s, lm.pos.z - 2.6f * c, 1.8f);
            }
        }
        return table;
    }();
    return cells;
}

const std::array<std::vector<RockCollider>, chunkCount * chunkCount>& bushCells() {
    static const auto cells = [] {
        std::array<std::vector<RockCollider>, chunkCount * chunkCount> table;
        for (int cz = 0; cz < chunkCount; ++cz) {
            for (int cx = 0; cx < chunkCount; ++cx) {
                auto& dst = table[cz * chunkCount + cx];
                for (const auto& p : chunkProps(cx, cz)) {
                    if (!p.isRock) dst.push_back({p.x, p.z, std::max(p.wx, p.wz)});
                }
            }
        }
        return table;
    }();
    return cells;
}

struct TreeCanopy {
    float x, z, r2, canopyY;
};
const std::array<std::vector<TreeCanopy>, chunkCount * chunkCount>& canopyCells() {
    static const auto cells = [] {
        std::array<float, 12> modelCanopyY{};
        for (int i = 0; i < 12; ++i) {
            float lo = 1e9f;
            for (const auto& v : treeModel(i / 4, i % 4)) {
                if (std::hypot(v.position.x, v.position.z) > .45f) lo = std::min(lo, v.position.y);
            }
            modelCanopyY[i] = (lo < 1e8f) ? lo : 2.5f;
        }
        std::array<std::vector<TreeCanopy>, chunkCount * chunkCount> table;
        for (const auto& t : trees()) {
            float cr = crownRadius(t) * .90f;
            float baseR = (t.kind == 2 ? .24f : .32f) * t.size;
            float originY = minTreeBaseY(t.x, t.z, baseR) - .65f;
            float cy = originY + modelCanopyY[t.kind * 4 + t.variant] * t.size;
            table[chunkAt(t.x, t.z)].push_back({t.x, t.z, cr * cr, cy});
        }
        return table;
    }();
    return cells;
}

void boxMesh(WorldMesh& m, Vec3 center, float hx, float hy, float hz, float yaw, Vec3 col, Tile tile) {
    float c = std::cos(yaw), s = std::sin(yaw);
    auto pt = [&](float lx, float ly, float lz) -> Vec3 {
        return {center.x + lx * c - lz * s, center.y + ly, center.z + lx * s + lz * c};
    };
    Vec3 p000 = pt(-hx, -hy, -hz), p100 = pt(hx, -hy, -hz), p101 = pt(hx, -hy, hz), p001 = pt(-hx, -hy, hz);
    Vec3 p010 = pt(-hx,  hy, -hz), p110 = pt(hx,  hy, -hz), p111 = pt(hx,  hy, hz), p011 = pt(-hx,  hy, hz);
    auto v = [&](Vec3 p, float shade) { return tex(p, col * shade, p.x * .65f + p.z * .35f, p.y * .7f, tile); };
    quad(m, v(p000, .92f), v(p100, .92f), v(p110, 1.0f), v(p010, 1.0f)); // -Z
    quad(m, v(p101, .86f), v(p001, .86f), v(p011, .95f), v(p111, .95f)); // +Z
    quad(m, v(p001, .82f), v(p000, .82f), v(p010, .92f), v(p011, .92f)); // -X
    quad(m, v(p100, .98f), v(p101, .98f), v(p111, 1.05f), v(p110, 1.05f)); // +X
    quad(m, v(p010, 1.08f), v(p110, 1.08f), v(p111, 1.08f), v(p011, 1.08f)); // +Y
}

WorldMesh buildLandmarkMesh(const Landmark& lm) {
    WorldMesh m;
    Rand r{uint32_t((13579 + int(lm.pos.x * 17)) ^ int(lm.pos.z * 31) ^ (int(lm.kind) * 997))};
    float c = std::cos(lm.yaw), s = std::sin(lm.yaw);
    auto worldXZ = [&](float lx, float lz) -> std::pair<float, float> {
        return {lm.pos.x + lx * c - lz * s, lm.pos.z + lx * s + lz * c};
    };

    if (lm.kind == LandmarkKind::RockFormation) {
        // Multi-tier stacked granite crag outcrop deeply seated into sloped ground.
        groundCrown(m, lm.pos.x, lm.pos.z, 3.3f, 2.7f, 4.4f, {.42f, .43f, .40f}, r, Rock, .85f, .25f);
        auto [x1, z1] = worldXZ(2.9f, 1.1f);
        groundCrown(m, x1, z1, 2.2f, 1.9f, 2.7f, {.38f, .40f, .36f}, r, Rock, .90f, .22f);
        auto [x2, z2] = worldXZ(-2.7f, 1.4f);
        groundCrown(m, x2, z2, 2.1f, 2.3f, 3.1f, {.47f, .46f, .41f}, r, Rock, .88f, .22f);
        auto [x3, z3] = worldXZ(0.4f, -3.0f);
        groundCrown(m, x3, z3, 1.9f, 1.7f, 2.1f, {.35f, .38f, .33f}, r, Rock, .92f, .20f);
        auto [x4, z4] = worldXZ(-0.6f, 0.5f);
        groundCrown(m, x4, z4, 1.6f, 1.4f, 5.2f, {.49f, .49f, .45f}, r, Rock, .65f, .30f);
    } else if (lm.kind == LandmarkKind::GreatTree) {
        // Towering ancient veteran tree (~23m tall, 2.2x girth, flare roots & broad multi-lobe crown).
        float baseY = minTreeBaseY(lm.pos.x, lm.pos.z, 1.15f);
        Vec3 root{lm.pos.x, baseY - .65f, lm.pos.z};
        Vec3 trunkTop = root + Vec3{r.range(-.4f, .4f), 17.8f, r.range(-.4f, .4f)};
        Vec3 bark{.39f, .30f, .21f};
        stem(m, root, root + Vec3{0, 2.9f, 0}, 1.05f, .68f, Bark, bark * .92f, 9);
        stem(m, root + Vec3{0, 2.5f, 0}, trunkTop, .68f, .34f, Bark, bark, 9);
        // Embedded flare buttress roots hugging the terrain slope
        for (int k = 0; k < 5; ++k) {
            float a = tau * k / 5.f + lm.yaw;
            float rx = lm.pos.x + 1.85f * std::cos(a), rz = lm.pos.z + 1.85f * std::sin(a);
            Vec3 rTip{rx, groundHeight(rx, rz) - .50f, rz};
            stem(m, rTip, root + Vec3{0, 2.5f, 0}, .24f, .36f, Bark, bark * .88f, 5);
        }
        Vec3 leaf = (lm.name[0] == 'T') ? Vec3{.22f, .38f, .29f} : Vec3{.34f, .48f, .22f};
        for (int b = 0; b < 7; ++b) {
            float a = tau * b / 7.f + lm.yaw;
            float hFrac = .54f + .065f * b;
            float reach = 4.8f + (b % 2) * 1.4f;
            Vec3 bStart = mix(root, trunkTop, hFrac);
            Vec3 bEnd = bStart + Vec3{std::cos(a) * reach, 2.4f + .4f * (b % 3), std::sin(a) * reach};
            stem(m, bStart, bEnd, .24f, .10f, Bark, bark * .95f, 6);
            crown(m, bEnd, 3.6f, 3.3f, 2.9f, leaf * r.range(.88f, 1.08f), r, Leaf, false);
        }
        crown(m, trunkTop + Vec3{0, 1.5f, 0}, 5.2f, 4.9f, 4.4f, leaf * 1.06f, r, Leaf, false);
    } else if (lm.kind == LandmarkKind::HuntingBlind) {
        // Rustic timber-framed 2.4x2.4m ground hunting blind on a level earthen pad:
        // flush timber floor, comfortable waist-high (1.05m) shooting sill, 2.02m eave,
        // open front/side shooting windows, open rear walk-in doorway (+Z local), and pitched roof.
        float minY = groundHeight(lm.pos.x, lm.pos.z);
        for (float sx : {-1.25f, 1.25f}) for (float sz : {-1.25f, 1.25f}) {
            auto [wx, wz] = worldXZ(sx, sz);
            minY = std::min(minY, groundHeight(wx, wz));
        }
        float floorY = groundHeight(lm.pos.x, lm.pos.z);
        float wallTopY = floorY + 1.01f; // sill ledge adds +0.04m -> 1.05m rifle rest height
        float eaveY = floorY + 2.02f;
        Vec3 postCol{.38f, .28f, .18f};
        Vec3 plankCol{.49f, .38f, .25f};
        Vec3 floorCol{.43f, .34f, .22f};
        Vec3 roofCol{.32f, .26f, .19f};
        // Flush low timber plank floor (top at floorY + 0.03m, embedded below minY)
        float floorBot = minY - .12f;
        float floorTop = floorY + .03f;
        boxMesh(m, {lm.pos.x, (floorBot + floorTop) * .5f, lm.pos.z}, 1.24f, (floorTop - floorBot) * .5f, 1.24f, lm.yaw, floorCol, Bark);
        // 4 sturdy corner posts driven below lowest corner ground so zero posts float
        float postBot = minY - .35f;
        for (float sx : {-1.2f, 1.2f}) for (float sz : {-1.2f, 1.2f}) {
            auto [wx, wz] = worldXZ(sx, sz);
            boxMesh(m, {wx, (postBot + eaveY) * .5f, wz}, .08f, (eaveY - postBot) * .5f, .08f, lm.yaw, postCol, Bark);
        }
        // Waist-high horizontal timber planks on front (-Z), left (-X), right (+X)
        float wallBot = minY - .15f;
        float wallH = wallTopY - wallBot;
        float wallMidY = (wallBot + wallTopY) * .5f;
        auto [fx, fz] = worldXZ(0.f, -1.2f);
        boxMesh(m, {fx, wallMidY, fz}, 1.22f, wallH * .5f, .06f, lm.yaw, plankCol, Bark);
        // Shooting sill ledge on front window (top sits cleanly at floorY + 1.05m)
        boxMesh(m, {fx, wallTopY + .01f, fz}, 1.28f, .03f, .12f, lm.yaw, postCol * 1.1f, Bark);
        auto [lx, lz] = worldXZ(-1.2f, 0.f);
        boxMesh(m, {lx, wallMidY, lz}, .06f, wallH * .5f, 1.22f, lm.yaw, plankCol * .94f, Bark);
        auto [rx, rz] = worldXZ(1.2f, 0.f);
        boxMesh(m, {rx, wallMidY, rz}, .06f, wallH * .5f, 1.22f, lm.yaw, plankCol * .98f, Bark);
        // Rear doorway flanking jambs (+Z local, leaving center 1.1m wide open walk-in entrance)
        for (float sx : {-.90f, .90f}) {
            auto [bx, bz] = worldXZ(sx, 1.2f);
            boxMesh(m, {bx, wallMidY, bz}, .32f, wallH * .5f, .06f, lm.yaw, plankCol * .92f, Bark);
        }
        // Upper window header lintels
        boxMesh(m, {fx, eaveY - .10f, fz}, 1.25f, .10f, .07f, lm.yaw, postCol, Bark);
        boxMesh(m, {lx, eaveY - .10f, lz}, .07f, .10f, 1.25f, lm.yaw, postCol, Bark);
        boxMesh(m, {rx, eaveY - .10f, rz}, .07f, .10f, 1.25f, lm.yaw, postCol, Bark);
        // Sloped timber shed roof (higher in front, sloping gently toward rear with overhang)
        auto roofPt = [&](float lx2, float ly2, float lz2) -> Vec3 {
            return {lm.pos.x + lx2 * c - lz2 * s, eaveY + ly2, lm.pos.z + lx2 * s + lz2 * c};
        };
        auto rv = [&](Vec3 p, float shade) { return tex(p, roofCol * shade, p.x * .6f, p.z * .6f, Bark); };
        Vec3 rFL = roofPt(-1.48f, .26f, -1.48f), rFR = roofPt(1.48f, .26f, -1.48f);
        Vec3 rBL = roofPt(-1.48f, -.04f, 1.48f), rBR = roofPt(1.48f, -.04f, 1.48f);
        quad(m, rv(rFL, 1.06f), rv(rFR, 1.06f), rv(rBR, .94f), rv(rBL, .94f));
        // Roof fascia underside thickness
        Vec3 uFL = rFL + Vec3{0, -.08f, 0}, uFR = rFR + Vec3{0, -.08f, 0};
        Vec3 uBL = rBL + Vec3{0, -.08f, 0}, uBR = rBR + Vec3{0, -.08f, 0};
        quad(m, rv(uFL, .72f), rv(uBL, .72f), rv(uBR, .72f), rv(uFR, .72f));
        quad(m, rv(uFL, .85f), rv(uFR, .85f), rv(rFR, .95f), rv(rFL, .95f));
        quad(m, rv(uBL, .80f), rv(rBL, .88f), rv(rBR, .88f), rv(uBR, .80f));
    } else if (lm.kind == LandmarkKind::SpringWaterfall) {
        // Natural rocky headwater spring & stepped bedrock chute blending seamlessly into the main creek (+Z local).
        auto [hx, hz] = worldXZ(0.f, -2.8f);
        groundCrown(m, hx, hz, 2.5f, 1.9f, 2.5f, {.29f, .32f, .31f}, r, Rock, .82f, .40f);
        auto [sx1, sz1] = worldXZ(-2.0f, -1.2f);
        groundCrown(m, sx1, sz1, 1.55f, 1.65f, 1.6f, {.31f, .35f, .33f}, r, Rock, .88f, .38f);
        auto [sx2, sz2] = worldXZ(2.0f, -1.2f);
        groundCrown(m, sx2, sz2, 1.55f, 1.65f, 1.5f, {.28f, .32f, .31f}, r, Rock, .88f, .38f);
        auto [bx1, bz1] = worldXZ(-1.75f, 1.2f);
        groundCrown(m, bx1, bz1, 1.20f, 1.25f, 0.90f, {.30f, .34f, .32f}, r, Rock, .92f, .38f);
        auto [bx2, bz2] = worldXZ(1.75f, 1.2f);
        groundCrown(m, bx2, bz2, 1.20f, 1.25f, 0.85f, {.27f, .31f, .30f}, r, Rock, .92f, .38f);
        // Low shoreline cobbles tucked right at the creek bank corners (eliminates dark under-rock gaps)
        auto [cx1, cz1] = worldXZ(-1.95f, 2.45f);
        groundCrown(m, cx1, cz1, 0.95f, 1.05f, 0.55f, {.26f, .30f, .29f}, r, Rock, .95f, .38f);
        auto [cx2, cz2] = worldXZ(1.95f, 2.45f);
        groundCrown(m, cx2, cz2, 0.95f, 1.05f, 0.52f, {.25f, .29f, .28f}, r, Rock, .95f, .38f);
        // Continuous stepped bedrock chute & plunge apron extending deep into the creek centerline (-2.2m -> +5.6m)
        Vec3 foam{.76f, .86f, .89f};
        Vec3 cascade{.34f, .52f, .54f};
        Vec3 creekCol{.27f, .44f, .43f};
        Vec3 wetRock{.22f, .25f, .24f};
        Vec3 prevL{}, prevR{}, prevWallL{}, prevWallR{}, prevBotL{}, prevBotR{};
        Vec3 prevCol{};
        constexpr int steps = 12;
        for (int stepIdx = 0; stepIdx <= steps; ++stepIdx) {
            float t = float(stepIdx) / float(steps);
            float lz = std::lerp(-2.2f, 5.6f, t);
            float halfW = std::lerp(.62f, 2.35f, std::pow(t, .85f));
            float rimW = halfW + .38f;
            auto [lx, lzz] = worldXZ(-halfW, lz);
            auto [rx, rzz] = worldXZ(halfW, lz);
            auto [wlx, wlzz] = worldXZ(-rimW, lz);
            auto [wrx, wrzz] = worldXZ(rimW, lz);
            float gL = groundHeight(lx, lzz), gR = groundHeight(rx, rzz);
            float gWL = groundHeight(wlx, wlzz), gWR = groundHeight(wrx, wrzz);
            float bankFade = 1.f - smooth(.42f, .78f, t);
            float ledge = bankFade * bankFade * .24f;
            float yL = std::max(level(lzz) + .015f, gL + .040f * bankFade + ledge);
            float yR = std::max(level(rzz) + .015f, gR + .040f * bankFade + ledge);
            // Smoothly settle flush with the creek water surface over the final merge apron
            float mergeT = smooth(.62f, .96f, t);
            yL = std::lerp(yL, level(lzz) + .014f, mergeT);
            yR = std::lerp(yR, level(rzz) + .014f, mergeT);
            Vec3 curL{lx, yL, lzz}, curR{rx, yR, rzz};
            // Embedded wet-stone side curbs tapering cleanly into submerged stream stones (zero gap)
            float curbDrop = smooth(.50f, .82f, t);
            float wallYL = std::lerp(std::max(yL + .025f, gWL + .02f), level(wlzz) - .12f, curbDrop);
            float wallYR = std::lerp(std::max(yR + .025f, gWR + .02f), level(wrzz) - .12f, curbDrop);
            Vec3 curWallL{wlx, wallYL, wlzz};
            Vec3 curWallR{wrx, wallYR, wrzz};
            Vec3 curBotL{wlx, std::min(gWL, level(wlzz)) - .26f, wlzz};
            Vec3 curBotR{wrx, std::min(gWR, level(wrzz)) - .26f, wrzz};
            // Smooth color gradient from headwater foam into exact creek water color
            Vec3 baseCol = mix(foam, cascade, smooth(.0f, .52f, t));
            Vec3 curCol = mix(baseCol, creekCol, smooth(.54f, .95f, t));
            if (stepIdx > 0) {
                quad(m, tex(prevL, prevCol, 0, t * 2.5f, Ripple), tex(prevR, prevCol, 1, t * 2.5f, Ripple),
                        tex(curR, curCol, 1, t * 2.5f + .24f, Ripple), tex(curL, curCol, 0, t * 2.5f + .24f, Ripple));
                if (stepIdx <= 9) {
                    quad(m, tex(prevWallL, wetRock * 1.05f, 0, t, Rock), tex(prevL, wetRock * .85f, .4f, t, Rock),
                            tex(curL, wetRock * .85f, .4f, t + .2f, Rock), tex(curWallL, wetRock * 1.05f, 0, t + .2f, Rock));
                    quad(m, tex(prevBotL, wetRock * .72f, 0, t, Rock), tex(prevWallL, wetRock * .95f, .4f, t, Rock),
                            tex(curWallL, wetRock * .95f, .4f, t + .2f, Rock), tex(curBotL, wetRock * .72f, 0, t + .2f, Rock));
                    quad(m, tex(prevR, wetRock * .85f, 0, t, Rock), tex(prevWallR, wetRock * 1.05f, .4f, t, Rock),
                            tex(curWallR, wetRock * 1.05f, .4f, t + .2f, Rock), tex(curR, wetRock * .85f, 0, t + .2f, Rock));
                    quad(m, tex(prevWallR, wetRock * .95f, 0, t, Rock), tex(prevBotR, wetRock * .72f, .4f, t, Rock),
                            tex(curBotR, wetRock * .72f, .4f, t + .2f, Rock), tex(curWallR, wetRock * .95f, 0, t + .2f, Rock));
                }
            }
            prevL = curL; prevR = curR;
            prevWallL = curWallL; prevWallR = curWallR;
            prevBotL = curBotL; prevBotR = curBotR;
            prevCol = curCol;
        }
    }
    return m;
}

bool clearForFlora(float x, float z) {
    if (waterDepth(x, z) > 0.f) return false;
    if (std::abs(x - trail(z)) < 1.15f) return false;
    if (groundNormal(x, z).y < .72f) return false;
    if (rockBlocked(x, z, .25f)) return false;
    for (const auto& lm : landmarks()) {
        if (lm.kind == LandmarkKind::SpringWaterfall && std::hypot(x - lm.pos.x, z - lm.pos.z) < 5.5f) return false;
        if (lm.kind == LandmarkKind::HuntingBlind    && std::hypot(x - lm.pos.x, z - lm.pos.z) < 2.6f) return false;
        if (lm.kind == LandmarkKind::RockFormation   && std::hypot(x - lm.pos.x, z - lm.pos.z) < 6.5f) return false;
        if (lm.kind == LandmarkKind::GreatTree       && std::hypot(x - lm.pos.x, z - lm.pos.z) < 2.4f) return false;
    }
    return true;
}

float chunkMaxMeadow(float x0, float z0) {
    float best = 0.f;
    for (float dz : {5.f, 15.f, 25.f})
        for (float dx : {5.f, 15.f, 25.f})
            best = std::max(best, meadowFactor(x0 + dx, z0 + dz));
    return best;
}

float waterBankDist(float x, float z) {
    float d = std::max(0.f, std::abs(x - river(z)) - width(z));
    for (const auto& p : pools) {
        if (std::abs(x - p.x) > p.rx * 1.6f + 16.f || std::abs(z - p.z) > p.rz * 1.6f + 16.f) continue;
        float pr = poolRadius(p, x, z);
        float approxDist = std::max(0.f, (pr - .956f) * std::min(p.rx, p.rz));
        d = std::min(d, approxDist);
    }
    return d;
}

float chunkMinWaterDist(float x0, float z0) {
    float best = 1e9f;
    for (float dz : {5.f, 15.f, 25.f})
        for (float dx : {5.f, 15.f, 25.f})
            best = std::min(best, waterBankDist(x0 + dx, z0 + dz));
    return best;
}

bool chunkNearTrail(float x0, float z0) {
    for (float dz : {0.f, 15.f, 30.f}) {
        float tx = trail(z0 + dz);
        if (tx >= x0 - 6.f && tx <= x0 + chunkSize + 6.f) return true;
    }
    return false;
}

void emitGrassTuft(WorldMesh& m, float x, float z, float h, Vec3 green, int blades, float spread, Rand& r, float widthScale = 1.f) {
    float baseAngle = r.range(0, tau);
    for (int j = 0; j < blades; ++j) {
        float a = baseAngle + tau * float(j) / float(blades) + r.range(-.38f, .38f);
        float px = x + r.range(-spread, spread), pz = z + r.range(-spread, spread);
        if (waterDepth(px, pz) > 0.f || std::abs(px - trail(pz)) < 1.10f) continue;
        Vec3 gn = groundNormal(px, pz);
        Vec3 upBlade = mix({0, 1, 0}, gn, .60f);
        float uLen = iron::length(upBlade);
        upBlade = uLen > 1e-5f ? upBlade * (1.f / uLen) : Vec3{0, 1, 0};
        float halfW = (.034f + .012f * r.unit()) * widthScale;
        float sx = halfW * std::cos(a), sz = halfW * std::sin(a);
        Vec3 pL{px - sx, groundHeight(px - sx, pz - sz) - .03f, pz - sz};
        Vec3 pR{px + sx, groundHeight(px + sx, pz + sz) - .03f, pz + sz};
        Vec3 foot{px, std::min(pL.y, pR.y), pz};
        float bh = h * r.range(.68f, 1.18f);
        Vec3 tip = foot + upBlade * bh + Vec3{std::sin(a) * bh * .38f, 0, std::cos(a) * bh * .38f};
        tri(m, solid(pL, green * .65f), solid(pR, green * .74f), solid(tip, green * 1.24f));
    }
}

WorldMesh buildGrassAndProps(int cx, int cz) {
    // All decoration comes from the chunk coordinates; a revisited chunk
    // recovers exactly the same geometry after its GPU buffers are released.
    Rand r{uint32_t(920984 + 7919 * cx + 30103 * cz)};
    float x0 = cx * chunkSize - extent, z0 = cz * chunkSize - extent;
    WorldMesh m;
    // 1. Natural sparse forest/marsh understory grass tufts (deep pine interiors stay sparse).
    int count = 180 + int(70 * weights(x0 + 15, z0 + 15).marsh);
    for (int i = 0; i < count; ++i) {
        float x = r.range(x0, x0 + chunkSize), z = r.range(z0, z0 + chunkSize);
        auto env = weights(x, z);
        if ((env.pine > .7f && r.unit() < .26f) || !clearForFlora(x, z)) continue;
        float h = r.range(.14f, .46f) * (1.f + env.marsh * 1.15f);
        Vec3 green = mix({.36f, .42f, .21f}, {.62f, .60f, .31f}, r.unit());
        green = mix(green, {.51f, .40f, .38f}, env.heath * r.unit());
        emitGrassTuft(m, x, z, h, green, 4, .14f, r, 1.f);
    }
    // 2. Lush meadow carpet & feathered glade margins (smooth transition from meadowFactor 0.05..1.0).
    float maxMf = chunkMaxMeadow(x0, z0);
    if (maxMf > .05f) {
        int meadowTufts = int(880.f * saturate(maxMf * 1.15f));
        for (int i = 0; i < meadowTufts; ++i) {
            float x = r.range(x0, x0 + chunkSize), z = r.range(z0, z0 + chunkSize);
            float mf = meadowFactor(x, z);
            if (mf <= .05f || r.unit() > smooth(.05f, .60f, mf) || !clearForFlora(x, z)) continue;
            float wave = .5f + .5f * std::sin(.19f * x + .13f * z + .7f * std::cos(.11f * z));
            Vec3 green = mix({.31f, .48f, .19f}, {.61f, .64f, .27f}, saturate(.22f + .58f * wave + .25f * (r.unit() - .5f)));
            float h = r.range(.18f, .45f) * (.84f + .30f * mf);
            int blades = (mf > .55f) ? 6 : 5;
            emitGrassTuft(m, x, z, h, green, blades, .24f, r, 1.18f + .16f * mf);
        }
    }
    // 3. Riparian creek banks & pond shorelines: tall lush waterside sedges & deep-green grass (< 14m).
    float minWd = chunkMinWaterDist(x0, z0);
    if (minWd < 20.f) {
        int ripAttempts = int(540.f * saturate(1.f - minWd / 22.f));
        for (int i = 0; i < ripAttempts; ++i) {
            float x = r.range(x0, x0 + chunkSize), z = r.range(z0, z0 + chunkSize);
            float wd = waterBankDist(x, z);
            if (wd >= 14.f || !clearForFlora(x, z)) continue;
            float ripW = 1.f - smooth(2.5f, 14.f, wd);
            if (r.unit() > ripW) continue;
            float wave = .5f + .5f * std::sin(.22f * x - .17f * z);
            Vec3 sedgeCol = mix({.22f, .44f, .20f}, {.42f, .55f, .24f}, saturate(.25f + .50f * wave + .25f * (r.unit() - .5f)));
            float h = r.range(.26f, .52f) * (.76f + .32f * ripW);
            int blades = (wd < 5.5f) ? 6 : 5;
            emitGrassTuft(m, x, z, h, sedgeCol, blades, .20f, r, 1.24f);
        }
    }
    // 4. Sunlit forest edges & open canopy gaps (sky-open moderate slopes; dark pine interiors stay sparse).
    {
        int gapAttempts = 250;
        for (int i = 0; i < gapAttempts; ++i) {
            float x = r.range(x0, x0 + chunkSize), z = r.range(z0, z0 + chunkSize);
            if (meadowFactor(x, z) > .45f || !clearForFlora(x, z)) continue;
            if (groundNormal(x, z).y < .80f) continue;
            auto env = weights(x, z);
            if (env.pine > .72f) continue;
            if (rainCeiling(x, z) < 1e8f) continue; // Under tree canopy -> keep shady duff sparse
            float patch = .5f + .5f * std::sin(.15f * x + .18f * z + .9f * std::cos(.12f * x - .14f * z));
            float prob = (1.f - smooth(.38f, .72f, env.pine)) * (.40f + .55f * patch);
            if (r.unit() > prob) continue;
            Vec3 gladeCol = mix({.33f, .46f, .21f}, {.55f, .58f, .27f}, saturate(.25f + .50f * patch + .25f * (r.unit() - .5f)));
            gladeCol = mix(gladeCol, {.50f, .41f, .36f}, env.heath * .65f);
            float h = r.range(.18f, .39f);
            emitGrassTuft(m, x, z, h, gladeCol, 5, .20f, r, 1.18f);
        }
    }
    // 5. Trailside verges (1.25m..4.8m beside dirt footpath, strictly keeping the 1.15m tread clear).
    if (chunkNearTrail(x0, z0)) {
        for (int i = 0; i < 240; ++i) {
            float z = r.range(z0, z0 + chunkSize);
            float side = (r.unit() < .5f) ? -1.f : 1.f;
            float off = r.range(1.25f, 4.8f);
            float x = trail(z) + side * off;
            if (x < x0 || x >= x0 + chunkSize || !clearForFlora(x, z)) continue;
            float vergeW = 1.f - smooth(2.1f, 4.8f, off);
            if (r.unit() > (.35f + .65f * vergeW)) continue;
            Vec3 vergeCol = mix({.34f, .47f, .21f}, {.58f, .59f, .29f}, r.unit());
            float h = r.range(.18f, .38f) * (.85f + .22f * vergeW);
            emitGrassTuft(m, x, z, h, vergeCol, 5, .15f, r, 1.16f);
        }
    }
    // 6. Chunk rocks & shrubs.
    for (const auto& p : chunkProps(cx, cz)) {
        Rand pr{p.seed};
        if (p.isRock) {
            groundCrown(m, p.x, p.z, p.wx, p.wz, p.h,
                        mix({.34f, .37f, .32f}, {.54f, .51f, .40f}, p.colorMix), pr, Rock, .92f, .08f);
        } else {
            auto env = weights(p.x, p.z);
            Vec3 c = mix({.29f, .42f, .23f}, {.48f, .51f, .26f}, p.colorMix);
            c = mix(c, {.54f, .38f, .46f}, env.heath * .91f);
            groundCrown(m, p.x, p.z, p.wx, p.wz, p.h, c, pr, Leaf, .65f, .06f);
        }
    }
    return m;
}

WorldMesh buildMeadowFlowers(int cx, int cz) {
    WorldMesh m;
    float x0 = cx * chunkSize - extent, z0 = cz * chunkSize - extent;
    float maxMf = chunkMaxMeadow(x0, z0);
    if (maxMf <= .38f) return m;

    struct FlowerPalette { Vec3 petal, center; float minH, maxH, minR, maxR; };
    static constexpr std::array<FlowerPalette, 4> palettes{{
        {{.94f, .79f, .18f}, {.76f, .46f, .08f}, .18f, .30f, .056f, .084f}, // Golden Buttercup
        {{.95f, .93f, .83f}, {.92f, .73f, .16f}, .20f, .35f, .062f, .092f}, // Meadow Daisy Cream
        {{.36f, .50f, .88f}, {.22f, .28f, .66f}, .22f, .38f, .058f, .086f}, // Wild Bluebell / Cornflower
        {{.86f, .45f, .64f}, {.94f, .74f, .34f}, .18f, .31f, .058f, .084f}  // Wild Clover / Meadow Rose
    }};

    Rand r{uint32_t(551923 + 11497 * cx + 43913 * cz)};
    int bedAttempts = std::clamp(int(std::round(8.f + 9.f * maxMf)), 7, 17);
    for (int b = 0; b < bedAttempts; ++b) {
        float bx = r.range(x0 + 1.5f, x0 + chunkSize - 1.5f);
        float bz = r.range(z0 + 1.5f, z0 + chunkSize - 1.5f);
        if (meadowFactor(bx, bz) <= .38f || !clearForFlora(bx, bz)) continue;
        // Smooth spatial bed mask so flowers form organic meadow patches with grass breathing room.
        float bedNoise = .5f + .5f * std::sin(.23f * bx - .17f * bz + 1.3f * std::cos(.14f * bx + .19f * bz));
        if (bedNoise < .18f) continue;

        int domPal = int(r.unit() * 4.f) % 4;
        int accPal = (domPal + 1 + int(r.unit() * 3.f)) % 4;
        float rx = r.range(1.25f, 2.85f);
        float rz = r.range(1.15f, 2.55f);
        float rot = r.range(0.f, tau);
        float cR = std::cos(rot), sR = std::sin(rot);
        int blossoms = int(r.range(15.f, 27.99f));

        for (int k = 0; k < blossoms; ++k) {
            float ang = r.range(0.f, tau);
            float rad = std::sqrt(r.unit());
            float lx = std::cos(ang) * rx * rad;
            float lz = std::sin(ang) * rz * rad;
            float fx = bx + lx * cR - lz * sR;
            float fz = bz + lx * sR + lz * cR;
            if (fx < x0 + .2f || fx > x0 + chunkSize - .2f ||
                fz < z0 + .2f || fz > z0 + chunkSize - .2f) continue;
            if (meadowFactor(fx, fz) <= .38f || !clearForFlora(fx, fz)) continue;

            const auto& pal = palettes[r.unit() < .80f ? domPal : accPal];
            Vec3 gn = groundNormal(fx, fz);
            Vec3 up = mix({0, 1, 0}, gn, .65f);
            float uLen = iron::length(up);
            up = uLen > 1e-5f ? up * (1.f / uLen) : Vec3{0, 1, 0};
            Vec3 tX{up.y, -up.x, 0.f};
            float tXLen = iron::length(tX);
            tX = tXLen > 1e-5f ? tX * (1.f / tXLen) : Vec3{1, 0, 0};
            Vec3 tZ{tX.y * up.z - tX.z * up.y, tX.z * up.x - tX.x * up.z, tX.x * up.y - tX.y * up.x};

            float gy = groundHeight(fx, fz);
            Vec3 leafDark{.22f, .39f, .16f};
            Vec3 leafLit{.42f, .57f, .24f};

            // 1) 3-leaf low-poly rosette anchored -0.025m into terrain (3 tris = 9 verts).
            float rosSpin = r.range(0.f, tau);
            for (int lf = 0; lf < 3; ++lf) {
                float la = rosSpin + tau * float(lf) / 3.f + r.range(-.25f, .25f);
                Vec3 outDir = tX * std::cos(la) + tZ * std::sin(la);
                Vec3 sideDir = tX * (-std::sin(la)) + tZ * std::cos(la);
                Vec3 bL = Vec3{fx, gy, fz} - sideDir * .032f;
                Vec3 bR = Vec3{fx, gy, fz} + sideDir * .032f;
                bL.y = groundHeight(bL.x, bL.z) - .025f;
                bR.y = groundHeight(bR.x, bR.z) - .025f;
                float lReach = r.range(.085f, .135f);
                float lLift = r.range(.055f, .105f);
                Vec3 tip = Vec3{fx, gy, fz} + outDir * lReach + up * lLift;
                tri(m, solid(bL, leafDark * .82f), solid(bR, leafDark * .92f), solid(tip, leafLit));
            }

            // 2) Crossed slender stem anchored -0.025m into terrain (2 tris = 6 verts).
            float stemH = r.range(pal.minH, pal.maxH);
            float leanA = r.range(0.f, tau);
            float leanM = r.range(.008f, .038f);
            Vec3 bloomPos = Vec3{fx, gy, fz} + up * stemH + (tX * std::cos(leanA) + tZ * std::sin(leanA)) * leanM;
            for (int st = 0; st < 2; ++st) {
                float sa = rosSpin + float(st) * (iron::pi * .5f);
                Vec3 sSide = (tX * std::cos(sa) + tZ * std::sin(sa)) * .011f;
                Vec3 sL = Vec3{fx, gy, fz} - sSide;
                Vec3 sR = Vec3{fx, gy, fz} + sSide;
                sL.y = groundHeight(sL.x, sL.z) - .025f;
                sR.y = groundHeight(sR.x, sR.z) - .025f;
                tri(m, solid(sL, leafDark * .78f), solid(sR, leafDark * .88f), solid(bloomPos, leafLit * .95f));
            }

            // 3) Faceted 5-petal star/cup wildflower bloom (5 tris = 15 verts).
            Vec3 bloomUp = up + (tX * std::cos(leanA) + tZ * std::sin(leanA)) * .22f;
            float buLen = iron::length(bloomUp);
            bloomUp = buLen > 1e-5f ? bloomUp * (1.f / buLen) : Vec3{0, 1, 0};
            Vec3 bX{bloomUp.y, -bloomUp.x, 0.f};
            float bxLen = iron::length(bX);
            bX = bxLen > 1e-5f ? bX * (1.f / bxLen) : Vec3{1, 0, 0};
            Vec3 bZ{bX.y * bloomUp.z - bX.z * bloomUp.y, bX.z * bloomUp.x - bX.x * bloomUp.z, bX.x * bloomUp.y - bX.y * bloomUp.x};

            float petR = r.range(pal.minR, pal.maxR);
            float cupLift = petR * .28f;
            float shadeVar = r.range(.90f, 1.08f);
            Vec3 cCol = pal.center * shadeVar;
            float pSpin = r.range(0.f, tau);
            for (int pt = 0; pt < 5; ++pt) {
                float pa = pSpin + tau * float(pt) / 5.f;
                float aL = pa - .42f;
                float aR = pa + .42f;
                Vec3 dirL = bX * std::cos(aL) + bZ * std::sin(aL);
                Vec3 dirR = bX * std::cos(aR) + bZ * std::sin(aR);
                Vec3 pL = bloomPos + dirL * petR + bloomUp * cupLift;
                Vec3 pR = bloomPos + dirR * petR + bloomUp * cupLift;
                float sun = .88f + .16f * std::cos(pa) - .10f * std::sin(pa);
                Vec3 pCol = pal.petal * (shadeVar * sun);
                tri(m, solid(bloomPos, cCol), solid(pL, pCol * .96f), solid(pR, pCol * 1.05f));
            }
        }
    }
    return m;
}

WorldMesh groundCover(int cx, int cz) {
    WorldMesh m = buildGrassAndProps(cx, cz);
    WorldMesh flowers = buildMeadowFlowers(cx, cz);
    m.insert(m.end(), flowers.begin(), flowers.end());
    return m;
}
WorldMesh backdrop() {
    WorldMesh m;
    constexpr int n=96;
    auto skyAt=[](float angle,float y,Vec3 tint) {
        float warmth=std::pow(std::max(0.f,std::cos(angle-2.85f)),6.f);
        return solid({390*std::sin(angle),y,390*std::cos(angle)},
            mix(tint,{.99f,.85f,.63f},warmth*(1-smooth(5,170,y))*.72f));
    };
    constexpr std::array<float,5> heights{-100,4,50,150,415};
    constexpr std::array<Vec3,5> colors{{{.78f,.77f,.65f},{.86f,.83f,.71f},{.73f,.80f,.76f},
        {.49f,.65f,.68f},{.29f,.48f,.57f}}};
    for(int i=0;i<n;++i) {
        float a=tau*i/n,b=tau*(i+1)/n;
        for(int j=0;j<4;++j)
            quad(m,skyAt(a,heights[j],colors[j]),skyAt(b,heights[j],colors[j]),
                   skyAt(b,heights[j+1],colors[j+1]),skyAt(a,heights[j+1],colors[j+1]));
        tri(m,skyAt(a,415,colors[4]),skyAt(b,415,colors[4]),solid({0,416,0},colors[4]));
    }
    Rand clouds{80217};
    for(int cloud=0;cloud<38;++cloud) {
        float start=clouds.range(0,tau),span=clouds.range(.09f,.47f);
        float altitude=clouds.range(29,95),depth=clouds.range(.9f,3.8f);
        float opacity=clouds.range(.13f,.46f);
        std::array<WorldVertex,3> previous{};
        for(int i=0;i<=12;++i) {
            float t=i/12.f,a=start+t*span;
            float y=altitude+3*std::sin(t*3.1f+start);
            float taper=std::sin(t*iron::pi);
            std::array<WorldVertex,3> slice;
            for(int j=0;j<3;++j) {
                float sy=y+(j-1)*depth*taper*clouds.range(.55f,1.15f);
                Vec3 background=sy<50?mix(colors[1],colors[2],(sy-4)/46):mix(colors[2],colors[3],(sy-50)/100);
                slice[j]=skyAt(a,sy,background);
                slice[j].position=slice[j].position*.88f;
                if(j==1) slice[j].color=mix(slice[j].color,{.98f,.90f,.76f},taper*opacity);
            }
            if(i) for(int j=0;j<2;++j) quad(m,previous[j],slice[j],slice[j+1],previous[j+1]);
            previous=slice;
        }
    }
    return m;
}
WorldMesh mountainRanges() {
    WorldMesh m;
    // Three nested ranges retain separate silhouette values in morning haze.
    Rand r{7996};
    for(int layer=0;layer<3;++layer) {
        float radius=257-34*layer;
        std::array<WorldVertex,193> contour;
        Vec3 low=mix({.66f,.69f,.67f},{.34f,.45f,.40f},layer*.46f);
        Vec3 high=mix({.71f,.73f,.71f},{.45f,.56f,.48f},layer*.44f);
        for(int i=0;i<192;++i) {
            float a=tau*i/192;
            float peak=std::abs(std::sin(5*a+layer*.71f))*.42f+std::abs(std::sin(8*a-layer*.5f))*.32f
                +std::cos(3*a+.6f)*.18f+r.range(-.055f,.055f);
            float h=(12+peak*52)*(1-.235f*layer);
            contour[i]=solid({radius*std::sin(a),h,radius*std::cos(a)},high*r.range(.97f,1.04f));
        }
        contour.back()=contour.front();
        for(int i=0;i<192;++i) {
            auto a=contour[i],b=contour[i+1];
            Vec3 p=a.position,q=b.position;
            auto atBase=[&](Vec3 top){return solid({top.x,-18,top.z},low);};
            // Exposed sloping faces catch the light independently across the skyline.
            float relief=std::clamp((q.y-p.y)*.009f,-.076f,.07f);
            auto face=solid(mix(p,q,.28f)*.94f,low*(.99f+relief));
            face.position.y=.23f*std::min(p.y,q.y);
            tri(m,a,b,face);
            tri(m,a,face,atBase(p));
            tri(m,face,b,atBase(q));
            tri(m,atBase(p),face,atBase(q));
        }
    }
    return m;
}
WorldMesh starscape(){
    WorldMesh mesh;
    Rand random{5313};
    for(int i=0;i<870;++i){
        float a=random.range(0,tau),y=random.range(.08f,.997f);
        float xz=std::sqrt(1-y*y);
        Vec3 p=Vec3{std::sin(a)*xz,y,std::cos(a)*xz}*265;
        float size=random.range(.12f,.34f);
        Vec3 dx=Vec3{std::cos(a),0,-std::sin(a)}*size;
        Vec3 dy=Vec3{-y*std::sin(a),xz,-y*std::cos(a)}*size;
        Vec3 light=Vec3{.85f,.91f,1}*random.range(.52f,1);
        tri(mesh,solid(p-dx-dy,light),solid(p+dx-dy,light),solid(p+dy,light));
    }
    return mesh;
}
WorldMesh celestialDisc() {
    WorldMesh m;
    for(int i=0;i<32;++i) {
        auto point=[](int k) {
            float a=tau*k/32;
            return solid({5.6f*std::cos(a),5.6f*std::sin(a),0},{1,1,1});
        };
        tri(m,solid({},{1,1,1}),point(i),point(i+1));
    }
    return m;
}
struct TrunkSection {
    Vec3 base, slope;
    float height, radius;
};
const std::vector<TrunkSection>& trunks() {
    static const auto result=[] {
        std::vector<TrunkSection> sections;
        for(const auto& t:trees()) {
            Rand r=treeRandom(t.kind,t.variant);
            Vec3 local=treeAxis(t.kind,r);
            float c=std::cos(t.angle),s=std::sin(t.angle);
            float length=local.y*t.size*(t.kind==2?.90f:.78f);
            Vec3 slope{(local.x*c-local.z*s)/local.y,1,(local.z*c+local.x*s)/local.y};
            float baseR = (t.kind == 2 ? .24f : .32f) * t.size;
            Vec3 foot{t.x, minTreeBaseY(t.x, t.z, baseR) - .65f, t.z};
            for(int i=0;i<3;++i) {
                float frac=i/3.f;
                float baseRadius=t.kind==2?.21f:.28f;
                float radius=(baseRadius*(1-frac)+.035f*frac)*t.size;
                sections.push_back({foot+slope*(frac*length),slope,length/3,radius});
            }
        }
        return sections;
    }();
    return result;
}
void advanceWaterPhases(float& flowPhase, float& pondPhase, float dt, float windSpeed) {
    float clampedDt = std::clamp(dt, 0.f, .25f);
    if (clampedDt <= 0.f) return;
    const float w = std::clamp(windSpeed, 0.f, 12.f);
    const float flowSpeed = 1.65f + .06f * w;
    const float pondDrift = .28f + .08f * w;
    flowPhase += flowSpeed * clampedDt;
    pondPhase += pondDrift * clampedDt;
}
} // namespace

float meadowFactor(float x, float z) {
    return smooth(1.35f, .45f, meadowDistance(x, z));
}

const std::vector<Landmark>& landmarks() {
    static const auto list = [] {
        auto mk = [](LandmarkKind kind, float x, float z, float radius, float yaw, const char* name) {
            return Landmark{kind, {x, groundHeight(x, z), z}, radius, yaw, name};
        };
        float sp1Z = -240.f, sp1X = river(sp1Z) - width(sp1Z) - 2.6f;
        float sp2Z =  365.f, sp2X = river(sp2Z) + width(sp2Z) + 2.6f;
        return std::vector<Landmark>{
            // 5 Named Meadows
            mk(LandmarkKind::Meadow,   -5.f,   -8.f, 24.f, 0.f, "Alder Meadow"),
            mk(LandmarkKind::Meadow,   96.f, -116.f, 26.f, 0.f, "North Glade"),
            mk(LandmarkKind::Meadow,  147.f,   98.f, 28.f, 0.f, "East Flats"),
            mk(LandmarkKind::Meadow, -101.f,   82.f, 28.f, 0.f, "Reed Basin"),
            mk(LandmarkKind::Meadow, -499.f,  287.f, 30.f, 0.f, "West Hollow"),
            // 3 Distinctive Rock Formations
            mk(LandmarkKind::RockFormation, -220.f, -170.f, 14.f,  0.4f, "Grey Crag"),
            mk(LandmarkKind::RockFormation,  255.f, -165.f, 13.f, -0.7f, "Split Rock"),
            mk(LandmarkKind::RockFormation, -265.f,  225.f, 14.f,  1.1f, "Moss Tor"),
            // 3 Ancient Great Trees
            mk(LandmarkKind::GreatTree, -185.f,  195.f, 12.f, 0.2f, "Old Oak"),
            mk(LandmarkKind::GreatTree,  290.f,  210.f, 12.f, 1.5f, "Twin Pine"),
            mk(LandmarkKind::GreatTree, -310.f, -245.f, 12.f, 2.4f, "Hollow Beech"),
            // 3 Rustic Wooden Hunting Blinds (yaw aims -Z front window = (+sin, -cos) toward overlooking meadow/creek)
            mk(LandmarkKind::HuntingBlind, blindSites[0].x, blindSites[0].z, 6.f, blindSites[0].yaw, blindSites[0].name),
            mk(LandmarkKind::HuntingBlind, blindSites[1].x, blindSites[1].z, 6.f, blindSites[1].yaw, blindSites[1].name),
            mk(LandmarkKind::HuntingBlind, blindSites[2].x, blindSites[2].z, 6.f, blindSites[2].yaw, blindSites[2].name),
            // 2 Natural Springs & Waterfalls (yaw aims +Z cascade = (-sin, +cos) down dry bank into creek)
            mk(LandmarkKind::SpringWaterfall, sp1X, sp1Z, 8.f, -1.57f, "Alder Spring"),
            mk(LandmarkKind::SpringWaterfall, sp2X, sp2Z, 8.f,  1.57f, "Beck Falls"),
        };
    }();
    return list;
}

float groundHeight(float x,float z) {
    int ix=std::clamp(int(std::floor((x+extent)/step)),0,gridWidth-2);
    int iz=std::clamp(int(std::floor((z+extent)/step)),0,gridWidth-2);
    const auto& h=heights();
    auto at=[&](int dx,int dz){return h[(iz+dz)*gridWidth+ix+dx];};
    float x0=ix*step-extent,z0=iz*step-extent;
    float u=saturate((x-x0)/step),v=saturate((z-z0)/step);
    float a=at(0,0),b=at(1,1);
    if(u>v) return (1-u)*a+(u-v)*at(1,0)+v*b;
    return (1-v)*a+(v-u)*at(0,1)+u*b;
}
Vec3 groundNormal(float x,float z) {
    constexpr float eps=.5f;
    float dhdx=(groundHeight(x+eps,z)-groundHeight(x-eps,z))/(2.f*eps);
    float dhdz=(groundHeight(x,z+eps)-groundHeight(x,z-eps))/(2.f*eps);
    Vec3 n{-dhdx,1.f,-dhdz};
    float l=iron::length(n);
    return l>1e-6f?n*(1.f/l):Vec3{0,1,0};
}
float waterDepth(float x,float z) {
    float ground=groundHeight(x,z);
    float depth=0.f;
    for(const auto& p:pools) {
        if(std::abs(x-p.x)<=p.rx*1.10f && std::abs(z-p.z)<=p.rz*1.10f &&
           poolRadius(p,x,z)<=1.10f) {
            depth=std::max(depth,p.surface-ground);
        }
    }
    if(std::abs(x-river(z))<=width(z)+1.4f) {
        depth=std::max(depth,level(z)-ground);
    }
    return depth;
}
bool inWater(float x,float z) {
    return waterDepth(x,z)>0.f;
}
Vec3 waterBank(float z) {
    z=std::clamp(z,-playLimit,playLimit);
    float x=river(z)-width(z)-.86f;
    return {x,groundHeight(x,z),z};
}
Vec3 eastWaterBank(float z) {
    z=std::clamp(z,-playLimit,playLimit);
    float x=river(z)+width(z)+.86f;
    return {x,groundHeight(x,z),z};
}
Vec3 nearestCreekBank(float x,float z) {
    float baseZ=std::clamp(z,-playLimit,playLimit);
    Vec3 best=x<river(baseZ)?waterBank(baseZ):eastWaterBank(baseZ);
    float bestDist=std::hypot(best.x-x,best.z-z);
    // Sample nearby channel bends so curving creek segments report true closest shore.
    for(float dz:{-24.f,-12.f,-6.f,6.f,12.f,24.f}) {
        float sz=std::clamp(baseZ+dz,-playLimit,playLimit);
        Vec3 cand=x<river(sz)?waterBank(sz):eastWaterBank(sz);
        float d=std::hypot(cand.x-x,cand.z-z);
        if(d<bestDist) { best=cand; bestDist=d; }
    }
    return best;
}
float creekBankDistance(float x,float z) {
    Vec3 c=nearestCreekBank(x,z);
    return std::hypot(c.x-x,c.z-z);
}
Vec3 nearestWaterBank(float x,float z) {
    float sampleZ=std::clamp(z,-playLimit,playLimit);
    // Fords are dry. Shift a drinking destination along the shore to open
    // water while keeping either side of the creek independently accessible.
    for(float ford:crossings) if(std::abs(sampleZ-ford)<7.f)
        sampleZ=ford+(sampleZ<ford?-8.f:8.f);
    Vec3 best=x<river(sampleZ)?waterBank(sampleZ):eastWaterBank(sampleZ);
    float distance=std::hypot(best.x-x,best.z-z);
    for(const auto& p:pools) {
        float angle=std::atan2((z-p.z)/p.rz,(x-p.x)/p.rx);
        float radius=.956f*shoreScale(p,angle);
        float px=p.x+radius*p.rx*std::cos(angle),pz=p.z+radius*p.rz*std::sin(angle);
        float toPool=std::hypot(px-x,pz-z);
        if(toPool<distance) { best={px,groundHeight(px,pz),pz};distance=toPool; }
    }
    return best;
}
bool rockBlocked(float x, float z, float pad) {
    const float search = pad + 3.2f;
    const auto& cells = rockCells();
    for (int iz = cell(z - search); iz <= cell(z + search); ++iz) {
        for (int ix = cell(x - search); ix <= cell(x + search); ++ix) {
            for (const auto& rc : cells[iz * chunkCount + ix]) {
                float r = rc.radius + pad;
                float dx = rc.x - x, dz = rc.z - z;
                if (dx * dx + dz * dz < r * r) return true;
            }
        }
    }
    return false;
}
float bushDensity(float x, float z) {
    constexpr float search = 2.4f;
    const auto& cells = bushCells();
    float best = 0.f;
    for (int iz = cell(z - search); iz <= cell(z + search); ++iz) {
        for (int ix = cell(x - search); ix <= cell(x + search); ++ix) {
            for (const auto& bc : cells[iz * chunkCount + ix]) {
                float reach = bc.radius + .25f;
                float d = std::hypot(bc.x - x, bc.z - z);
                if (d < reach) {
                    float val = std::clamp(.30f + .70f * (1.f - d / reach), .30f, 1.f);
                    best = std::max(best, val);
                }
            }
        }
    }
    return best;
}

float rainCeiling(float x, float z) {
    float ceiling = 1e9f;
    // 1. Hunting blind sloped timber roofs & ancient GreatTree canopies.
    for (const auto& lm : landmarks()) {
        if (lm.kind == LandmarkKind::HuntingBlind) {
            float dx = x - lm.pos.x, dz = z - lm.pos.z;
            if (dx * dx + dz * dz > 2.25f * 2.25f) continue;
            float c = std::cos(lm.yaw), s = std::sin(lm.yaw);
            float lx = dx * c + dz * s;
            float lz = -dx * s + dz * c;
            if (std::abs(lx) <= 1.48f && std::abs(lz) <= 1.48f) {
                float uZ = saturate((lz + 1.48f) / 2.96f);
                float roofY = lm.pos.y + 2.02f + std::lerp(.26f, -.04f, uZ);
                ceiling = std::min(ceiling, roofY);
            }
        } else if (lm.kind == LandmarkKind::GreatTree) {
            float dx = x - lm.pos.x, dz = z - lm.pos.z;
            if (dx * dx + dz * dz <= 8.2f * 8.2f) {
                ceiling = std::min(ceiling, lm.pos.y + 7.5f);
            }
        }
    }
    // 2. Procedural tree canopies in the local 30m cell (and border neighbors within 7m).
    constexpr float search = 7.2f;
    const auto& cells = canopyCells();
    for (int iz = cell(z - search); iz <= cell(z + search); ++iz) {
        for (int ix = cell(x - search); ix <= cell(x + search); ++ix) {
            for (const auto& tc : cells[iz * chunkCount + ix]) {
                float dx = x - tc.x, dz = z - tc.z;
                if (dx * dx + dz * dz <= tc.r2) {
                    ceiling = std::min(ceiling, tc.canopyY);
                }
            }
        }
    }
    return ceiling;
}

bool walkable(float x,float z) {
    if(std::abs(x)>playLimit || std::abs(z)>playLimit || inWater(x,z)) return false;
    if(groundNormal(x,z).y < .809017f) return false; // max ~36 deg slope for wildlife
    if(rockBlocked(x,z,.25f)) return false;
    for(int iz=cell(z-1);iz<=cell(z+1);++iz) for(int ix=cell(x-1);ix<=cell(x+1);++ix) {
        for(auto index:treeCells()[iz*chunkCount+ix]) {
            const Tree& tree=trees()[index];
            float dx=tree.x-x,dz=tree.z-z,radius=.31f+.3f*tree.size;
            if(dx*dx+dz*dz<radius*radius) return false;
        }
    }
    return true;
}
bool animalWalkable(float x,float z,int species) {
    // Stag(0), Doe(1), Boar(2), Fox(4), and Bear(5) can ford shallow creeks; Rabbit(3) stays dry-only.
    const bool canWade = species >= 0 && species <= 5 && species != 3;
    if(!canWade) return walkable(x,z);
    if(std::abs(x)>playLimit || std::abs(z)>playLimit) return false;
    if(waterDepth(x,z)>.95f) return false;
    if(groundNormal(x,z).y < .809017f) return false; // max ~36 deg slope for wildlife
    if(rockBlocked(x,z,.25f)) return false;
    for(int iz=cell(z-1);iz<=cell(z+1);++iz) for(int ix=cell(x-1);ix<=cell(x+1);++ix) {
        for(auto index:treeCells()[iz*chunkCount+ix]) {
            const Tree& tree=trees()[index];
            float dx=tree.x-x,dz=tree.z-z,radius=.31f+.3f*tree.size;
            if(dx*dx+dz*dz<radius*radius) return false;
        }
    }
    return true;
}
bool playerWalkable(float x,float z) {
    if(std::abs(x)>playLimit || std::abs(z)>playLimit) return false;
    if(waterDepth(x,z)>.95f) return false;
    if(groundNormal(x,z).y < .8290376f) return false; // max ~34 deg climbable slope for player
    if(rockBlocked(x,z,.35f)) return false;
    for(int iz=cell(z-1);iz<=cell(z+1);++iz) for(int ix=cell(x-1);ix<=cell(x+1);++ix) {
        for(auto index:treeCells()[iz*chunkCount+ix]) {
            const Tree& tree=trees()[index];
            float dx=tree.x-x,dz=tree.z-z,radius=.31f+.3f*tree.size;
            if(dx*dx+dz*dz<radius*radius) return false;
        }
    }
    return true;
}

Vec3 resolveMove(Vec3 from, Vec3 to, bool isPlayer, float dt, float* slideCarry, bool canWade) {
    auto canStand = [&](float x, float z) {
        return isPlayer ? playerWalkable(x, z)
                        : (canWade ? animalWalkable(x, z, 0) : walkable(x, z));
    };
    auto standPenalty = [&](float x, float z) {
        float pen = 0.f;
        pen += (std::max(0.f, std::abs(x) - playLimit) + std::max(0.f, std::abs(z) - playLimit)) * 10.f;
        float wd = waterDepth(x, z);
        pen += (isPlayer || canWade) ? std::max(0.f, wd - .95f) * 6.f : wd * 6.f;
        float minCos = isPlayer ? .8290376f : .809017f;
        float ny = groundNormal(x, z).y;
        if (ny < minCos) pen += (minCos - ny) * 14.f;
        float rPad = isPlayer ? .35f : .25f;
        float rSearch = rPad + 3.2f;
        const auto& rCells = rockCells();
        for (int iz = cell(z - rSearch); iz <= cell(z + rSearch); ++iz) {
            for (int ix = cell(x - rSearch); ix <= cell(x + rSearch); ++ix) {
                for (const auto& rc : rCells[iz * chunkCount + ix]) {
                    float d = std::hypot(rc.x - x, rc.z - z);
                    if (d < rc.radius + rPad) pen += (rc.radius + rPad - d) * 4.f;
                }
            }
        }
        for (int iz = cell(z - 1); iz <= cell(z + 1); ++iz) {
            for (int ix = cell(x - 1); ix <= cell(x + 1); ++ix) {
                for (auto idx : treeCells()[iz * chunkCount + ix]) {
                    const Tree& tree = trees()[idx];
                    float rad = .31f + .3f * tree.size;
                    float d = std::hypot(tree.x - x, tree.z - z);
                    if (d < rad) pen += (rad - d) * 4.f;
                }
            }
        }
        return pen;
    };
    auto stepSafe = [&](float ax, float az, float bx, float bz) {
        if (!canStand(bx, bz)) return false;
        float dist = std::hypot(bx - ax, bz - az);
        if (dist <= 2.5f) {
            float dh = groundHeight(bx, bz) - groundHeight(ax, az);
            if (std::abs(dh) > .65f) return false; // prevent stepping off steep drops/cliffs
        }
        return true;
    };

    float cx = from.x, cz = from.z;
    float dx = to.x - from.x, dz = to.z - from.z;
    float moveLen = std::hypot(dx, dz);
    const bool hasInput = moveLen > 1e-4f;

    if (!canStand(cx, cz)) {
        // Entity is already stranded on a steep slope, rock rim, or water margin:
        // smoothly step out toward walkable ground (dt-bounded for the player to prevent
        // 25 cm backward snap-back teleports) or any step that strictly reduces standPenalty.
        float curPen = standPenalty(cx, cz);
        float bestPen = curPen;
        float bestX = cx, bestZ = cz;
        bool foundValid = false;
        const float stepMag = isPlayer
            ? std::clamp(std::max(moveLen, 2.2f * std::min(std::max(dt, .011f), .05f)), .025f, .12f)
            : std::clamp(moveLen, .18f, .75f);
        auto consider = [&](float nx, float nz) {
            bool valid = canStand(nx, nz);
            float pen = valid ? 0.f : standPenalty(nx, nz);
            if (valid && (!foundValid || std::hypot(nx - to.x, nz - to.z) < std::hypot(bestX - to.x, bestZ - to.z))) {
                foundValid = true; bestPen = 0.f; bestX = nx; bestZ = nz;
            } else if (!foundValid && pen < bestPen - 1e-4f) {
                bestPen = pen; bestX = nx; bestZ = nz;
            }
        };
        if (moveLen > 1e-6f) {
            float s = std::min(moveLen, stepMag);
            consider(cx + (dx / moveLen) * s, cz + (dz / moveLen) * s);
        }
        Vec3 n = groundNormal(cx, cz);
        float downLen = std::hypot(n.x, n.z);
        if (downLen > 1e-5f) {
            consider(cx + (n.x / downLen) * stepMag, cz + (n.z / downLen) * stepMag);
        }
        for (int k = 0; k < 12; ++k) {
            float ang = tau * float(k) / 12.f;
            consider(cx + std::cos(ang) * stepMag, cz + std::sin(ang) * stepMag);
        }
        // Multi-radius direction probe so narrow walkable strips are found without overshooting.
        if (!foundValid) {
            for (float rad : {.25f, .60f, 1.4f, 2.6f}) {
                float bestDirDist = 1e9f;
                bool foundAtRad = false;
                float dirX = 0.f, dirZ = 0.f;
                for (int k = 0; k < 16; ++k) {
                    float ang = tau * float(k) / 16.f;
                    float tx = cx + std::cos(ang) * rad, tz = cz + std::sin(ang) * rad;
                    if (canStand(tx, tz)) {
                        float dTo = std::hypot(tx - to.x, tz - to.z);
                        if (!foundAtRad || dTo < bestDirDist) {
                            foundAtRad = true;
                            bestDirDist = dTo;
                            dirX = std::cos(ang);
                            dirZ = std::sin(ang);
                        }
                    }
                }
                if (foundAtRad) {
                    float s = std::min(stepMag, rad);
                    bestX = cx + dirX * s;
                    bestZ = cz + dirZ * s;
                    foundValid = true;
                    break;
                }
            }
        }
        cx = bestX; cz = bestZ;
        if (slideCarry) *slideCarry = std::max(0.f, *slideCarry - std::max(dt, 0.f) * 3.f);
    } else {
        // Unified player movement + movement-gated downhill slope slide on steep embankments.
        // Combining uphill damping and downhill drift into ONE net displacement eliminates
        // uphill-vs-downhill ping-pong stutter while keeping stationary players firmly planted.
        float netDx = dx, netDz = dz;
        Vec3 n = groundNormal(cx, cz);
        float downLen = std::hypot(n.x, n.z);
        bool slideActive = false;
        if (isPlayer && dt > 0.f) {
            constexpr float slideStartCos = .8870108f; // cos(27.5 deg) engage
            constexpr float slideStopCos  = .9063078f; // cos(25.0 deg) hysteresis release
            constexpr float playerMaxCos  = .8290376f; // cos(34.0 deg) climb cap
            float carry = slideCarry ? *slideCarry : (hasInput ? 1.f : 0.f);
            const bool onSlope = (carry > 1e-4f) ? (n.y < slideStopCos) : (n.y < slideStartCos);
            if (onSlope && hasInput) {
                carry = std::min(1.f, carry + dt * 4.5f);
            } else {
                carry = std::max(0.f, carry - dt * (onSlope ? 2.8f : 4.5f));
            }
            if (slideCarry) *slideCarry = carry;
            if (onSlope && downLen > 1e-5f) {
                float ux = n.x / downLen, uz = n.z / downLen;
                // Smoothly damp ONLY the uphill stick component as slope approaches 34 deg,
                // preserving 100% of tangential/cross-slope and downhill control.
                float dotDown = netDx * ux + netDz * uz;
                if (dotDown < 0.f) {
                    float steepFrac = saturate((slideStartCos - n.y) / (slideStartCos - playerMaxCos));
                    float removeUp = (-dotDown) * (0.85f * steepFrac);
                    netDx += ux * removeUp;
                    netDz += uz * removeUp;
                }
                if (carry > 1e-4f) {
                    float severity = saturate((slideStopCos - n.y) / (slideStopCos - playerMaxCos));
                    float slideDist = (1.6f * severity * carry) * std::min(dt, .1f);
                    netDx += ux * slideDist;
                    netDz += uz * slideDist;
                    slideActive = true;
                }
            }
        }
        float netLen = std::hypot(netDx, netDz);
        if (netLen > 1e-6f) {
            if (stepSafe(cx, cz, cx + netDx, cz + netDz)) {
                cx += netDx; cz += netDz;
            } else {
                bool moved = false;
                // Prefer slope-tangent glide when on an embankment so hitting a steep ridge
                // smoothly follows the contour instead of dead-stopping.
                if (isPlayer && downLen > 1e-5f) {
                    float tx = -n.z / downLen, tz = n.x / downLen;
                    float dotT = netDx * tx + netDz * tz;
                    if (std::abs(dotT) > 1e-5f) {
                        float gx = cx + tx * dotT, gz = cz + tz * dotT;
                        if (stepSafe(cx, cz, gx, gz)) {
                            cx = gx; cz = gz;
                            moved = true;
                        }
                    }
                }
                if (!moved) {
                    // Try axis sliding (preferring the axis with larger desired component).
                    bool xFirst = std::abs(netDx) >= std::abs(netDz);
                    float candX[2] = {xFirst ? (cx + netDx) : cx, xFirst ? cx : (cx + netDx)};
                    float candZ[2] = {xFirst ? cz : (cz + netDz), xFirst ? (cz + netDz) : cz};
                    for (int k = 0; k < 2; ++k) {
                        if (std::hypot(candX[k] - cx, candZ[k] - cz) > 1e-6f &&
                            stepSafe(cx, cz, candX[k], candZ[k])) {
                            cx = candX[k]; cz = candZ[k];
                            moved = true;
                            break;
                        }
                    }
                }
                if (!moved) {
                    // Full contour sweep (including perpendicular +-90 deg & downhill-biased +-115 deg)
                    // plus half-step fallback so rock-slope pockets & steep ridges glide cleanly.
                    float baseAng = std::atan2(netDz, netDx);
                    for (float scale : {.85f, .50f}) {
                        for (float turn : {.45f, -.45f, .90f, -.90f, 1.35f, -1.35f, 1.57f, -1.57f, 2.00f, -2.00f}) {
                            float nx = cx + std::cos(baseAng + turn) * netLen * scale;
                            float nz = cz + std::sin(baseAng + turn) * netLen * scale;
                            if (stepSafe(cx, cz, nx, nz)) {
                                cx = nx; cz = nz;
                                moved = true;
                                break;
                            }
                        }
                        if (moved) break;
                    }
                }
                if (!moved && slideActive && !hasInput && slideCarry) {
                    *slideCarry = 0.f; // stop coasting cleanly if boxed in on all angles
                }
            }
        }
    }
    return {cx, groundHeight(cx, cz), cz};
}

Vec3 randomStartPosition(std::uint32_t seed) {
    Rand rng{seed ? seed : 0x64019u};
    constexpr float limit = playLimit - 120.f;
    // Candidate scenic regions + random trials across dry, gentle-slope, rock/tree-free ground.
    auto goodStart = [](float x, float z) {
        if (std::abs(x) > limit || std::abs(z) > limit) return false;
        if (waterDepth(x, z) > 0.f || !walkable(x, z) || !playerWalkable(x, z)) return false;
        if (groundNormal(x, z).y <= .94f) return false;
        for (float a : {0.f, 1.570796f, 3.141593f, 4.712389f}) {
            float nx = x + 3.f * std::cos(a), nz = z + 3.f * std::sin(a);
            if (waterDepth(nx, nz) > 0.f || !walkable(nx, nz)) return false;
        }
        return true;
    };
    for (int i = 0; i < 320; ++i) {
        float x = rng.range(-limit, limit);
        float z = rng.range(-limit, limit);
        if (goodStart(x, z)) return {x, groundHeight(x, z), z};
    }
    return {0.f, groundHeight(0.f, 12.f), 12.f};
}
namespace {
float contact(const TrunkSection& trunk, Vec3 from,Vec3 d,float first) {
    float low=0,high=std::min(first,1.f);
    float y=from.y-trunk.base.y;
    if(std::abs(d.y)>1.e-7f) {
        float t0=-y/d.y,t1=(trunk.height-y)/d.y;
        low=std::max(low,std::min(t0,t1));
        high=std::min(high,std::max(t0,t1));
        if(low>high) return first;
    } else if(y<0 || y>trunk.height) return first;
    // Subtract the trunk's lean before intersecting its circular section.
    double x=from.x-trunk.base.x-y*trunk.slope.x;
    double z=from.z-trunk.base.z-y*trunk.slope.z;
    double dx=d.x-d.y*trunk.slope.x,dz=d.z-d.y*trunk.slope.z;
    double a=dx*dx+dz*dz,b=x*dx+z*dz,c=x*x+z*z-trunk.radius*trunk.radius;
    if(a>1.e-12f) {
        double discriminant=b*b-a*c;
        if(discriminant<0) return first;
        double radius=std::sqrt(discriminant);
        low=std::max(low,static_cast<float>((-b-radius)/a));
        high=std::min(high,static_cast<float>((-b+radius)/a));
    } else if(c>0) return first;
    return low<=high?low:first;
}
} // namespace
float trunkContact(Vec3 from,Vec3 to) {
    Vec3 d=to-from;
    float first=2.f;
    // Cover the swept segment with short grid-aligned rectangles. Their
    // padding includes stems that lean over from a neighboring bucket.
    int steps=std::max(1,int(std::ceil(std::max(std::abs(d.x),std::abs(d.z))/(chunkSize*.5f))));
    std::bitset<chunkCount*chunkCount> seen;
    const auto& sections=trunks();
    for(int n=0;n<steps && float(n)/steps<=first;++n) {
        Vec3 a=from+d*(float(n)/steps),b=from+d*(float(n+1)/steps);
        for(int z=cell(std::min(a.z,b.z)-2);z<=cell(std::max(a.z,b.z)+2);++z)
            for(int x=cell(std::min(a.x,b.x)-2);x<=cell(std::max(a.x,b.x)+2);++x) {
                int index=z*chunkCount+x;
                if(seen[index]) continue;
                seen.set(index);
                for(auto tree:treeCells()[index]) for(int part=0;part<3;++part)
                    first=contact(sections[tree*3+part],from,d,first);
            }
    }
    return first;
}
namespace {
using Gpu=iron::MeshRenderer::GpuMesh;
float nearestSquared(const Gpu& mesh,Vec3 eye) {
    float x=std::clamp(eye.x,mesh.low.x,mesh.high.x)-eye.x;
    float z=std::clamp(eye.z,mesh.low.z,mesh.high.z)-eye.z;
    return x*x+z*z;
}
bool outsideFrustum(const Gpu& mesh,const avp::Matrix& vp) {
    for(int row=0;row<3;++row) for(int sign:{-1,1}) {
        // Test the most favorable box corner against this homogeneous plane.
        float a=vp[3]+sign*vp[row],b=vp[7]+sign*vp[row+4],c=vp[11]+sign*vp[row+8];
        float w=vp[15]+sign*vp[row+12];
        float maxClip=a*(a>0?mesh.high.x:mesh.low.x)+b*(b>0?mesh.high.y:mesh.low.y)
            +c*(c>0?mesh.high.z:mesh.low.z)+w;
        if(maxClip<-.001f) return true;
    }
    return false;
}
bool ridgeOccludes(const Gpu& mesh,Vec3 eye) {
    float dx=std::clamp(eye.x,mesh.low.x,mesh.high.x)-eye.x;
    float dz=std::clamp(eye.z,mesh.low.z,mesh.high.z)-eye.z;
    bool useX=std::abs(dx)>std::abs(dz);
    float front=useX?dx:dz,origin=useX?eye.x:eye.z,side=useX?eye.z:eye.x;
    if(std::abs(front)<21) return false;
    float boxNear=(useX?mesh.low.x:mesh.low.z)-origin;
    float boxFar=(useX?mesh.high.x:mesh.high.z)-origin;
    float sideMin=(useX?mesh.low.z:mesh.low.x)-side,sideMax=(useX?mesh.high.z:mesh.high.x)-side;
    float direction=front>0?1.f:-1.f;
    // At a grid line the triangulated ground is exactly piecewise linear.
    // To hide the entire box, even the lowest terrain along the projected
    // horizontal interval must clear the highest ray to any top corner.
    const auto& grid=heights();
    for(float distance=12;distance<std::abs(front)-1.5f;distance+=12) {
        int line=int(std::round((origin+direction*distance+extent)/step));
        if(line<0 || line>=gridWidth) continue;
        float offset=step*line-extent-origin;
        float t0=offset/boxNear,t1=offset/boxFar;
        float minSide=side+std::min({t0*sideMin,t0*sideMax,t1*sideMin,t1*sideMax});
        float maxSide=side+std::max({t0*sideMin,t0*sideMax,t1*sideMin,t1*sideMax});
        int lo=int(std::floor((minSide+extent)/step)),hi=int(std::ceil((maxSide+extent)/step));
        if(lo<0 || hi>=gridWidth) continue;
        float top=eye.y+std::max(t0*(mesh.high.y-eye.y),t1*(mesh.high.y-eye.y))+.08f;
        bool hidden=true;
        for(int i=lo;i<=hi;++i) {
            float h=useX?grid[i*gridWidth+line]:grid[line*gridWidth+i];
            if(h<=top){hidden=false;break;}
        }
        if(hidden) return true;
    }
    return false;
}
bool visible(const Gpu& mesh,const avp::Matrix& projection,Vec3 eye,float range) {
    return mesh.count && nearestSquared(mesh,eye)<=range*range &&
        !outsideFrustum(mesh,projection) && !ridgeOccludes(mesh,eye);
}
}
void checkHabitat() {
    auto require=[](bool ok,const char* why){if(!ok) throw std::runtime_error(why);};
    require(walkable(0,12),"reserve spawn is blocked");
    require(!walkable(playLimit+.01f,0) && !walkable(0,-playLimit-.01f),"reserve boundary");
    require(std::abs(groundHeight(-210,165)-shape(-210,165))<.001f,"terrain grid alignment");
    for(int z=-int(playLimit);z<=int(playLimit);++z) {
        for(auto bank:{waterBank(float(z)),eastWaterBank(float(z))})
            require(bank.z==z && walkable(bank.x,bank.z),"blocked drinking site");
    }
    for(float ford:crossings) {
        float middle=river(ford);
        for(float x=middle-width(ford)-2;x<=middle+width(ford)+2;x+=.25f)
            require(walkable(x,ford+.22f*(x-middle)),"disconnected ford");
    }
    for(const auto& pool:pools) {
        require(inWater(pool.x,pool.z),"dry pond bed");
        for(int i=0;i<32;++i) {
            float a=tau*i/32;
            auto shore=nearestWaterBank(pool.x+2*pool.rx*std::cos(a),pool.z+2*pool.rz*std::sin(a));
            require(walkable(shore.x,shore.z) && std::abs(poolRadius(pool,shore.x,shore.z)-.956f)<.001f,
                    "inaccessible pond drinking site");
        }
    }
    const auto& forest=trees();
    for(size_t i=0;i<forest.size();++i) {
        const auto& t=forest[i];
        require(!inWater(t.x,t.z) && std::abs(t.x-river(t.z))>=width(t.z)+3.f,"tree in creek or bank");
        for(int z=cell(t.z-18);z<=cell(t.z+18);++z) for(int x=cell(t.x-18);x<=cell(t.x+18);++x)
            for(size_t j:treeCells()[z*chunkCount+x]) {
                const auto& b=forest[j];
                if(j>i) require(std::hypot(b.x-t.x,b.z-t.z)>=crownRadius(t)+crownRadius(b),"overlapping tree crowns");
            }
    }
    // A broad-phase regression could leave a leaning stem transparent across
    // a cell boundary. Compare partitioned hits with the full section list.
    Rand random{7816};
    for(int i=0;i<75;++i) {
        const auto& t=forest[int(random.unit()*forest.size())];
        Vec3 end{t.x,groundHeight(t.x,t.z)+random.range(.3f,4),t.z};
        Vec3 start=end+Vec3{random.range(-85,85),random.range(-1,5),random.range(-85,85)};
        float expected=2;
        for(const auto& trunk:trunks()) expected=contact(trunk,start,end-start,expected);
        require(std::abs(trunkContact(start,end)-expected)<.0001f,"partitioned trunk intersection");
    }
    Gpu unit;
    unit.count=3; unit.low={-.8f,-.8f,-.8f}; unit.high={.8f,.8f,.8f};
    require(!outsideFrustum(unit,avp::identity),"frustum clipped an interior box");
    unit.low.x=2;unit.high.x=3;
    require(outsideFrustum(unit,avp::identity),"frustum retained an exterior box");
    // Confirm an actual terrain ridge hides a low box. Every tested corner
    // ray must cross the heightfield, while a high box stays visible.
    Vec3 eye{-160,groundHeight(-160,12)+1.62f,12};
    bool found=false;
    for(int z=-180;z<=180 && !found;z+=30) for(int x=-210;x<=0 && !found;x+=30) {
        Gpu b;
        float top=-100;
        for(float sz=z;sz<=z+30;sz+=step) for(float sx=x;sx<=x+30;sx+=step)
            top=std::max(top,groundHeight(sx,sz));
        b.low={float(x),top-1,float(z)};b.high={x+30.f,top,z+30.f};
        if(!ridgeOccludes(b,eye)) continue;
        for(float tx:{b.low.x,b.high.x}) for(float tz:{b.low.z,b.high.z}) {
            Vec3 delta=Vec3{tx,top,tz}-eye; bool blocked=false;
            for(int j=1;j<1024 && !blocked;++j) {
                Vec3 p=eye+delta*(j/1024.f);
                blocked=groundHeight(p.x,p.z)>p.y;
            }
            require(blocked,"terrain occlusion rejected a visible corner");
        }
        b.high.y=2000;
        require(!ridgeOccludes(b,eye),"terrain occlusion clipped an exposed peak");
        found=true;
    }
    require(found,"no reserve ridge occluded the test view");
    // Verify rocks, shrubs and grass tufts on steep sloped terrain sit embedded in the ground with zero floating bases.
    int checkedSlopedProps=0;
    for(int cz=12;cz<chunkCount-12 && checkedSlopedProps<12;cz+=3) {
        for(int cx=12;cx<chunkCount-12 && checkedSlopedProps<12;cx+=3) {
            float midX=(cx+.5f)*chunkSize-extent, midZ=(cz+.5f)*chunkSize-extent;
            if(groundNormal(midX,midZ).y>.95f) continue;
            auto cover=buildGrassAndProps(cx,cz);
            // Grass blades are non-textured triangles (v0, v1 at base, v2 at tip).
            // Rocks & shrubs are textured groundCrowns: each crown appends 12*12 = 144 vertices
            // (12 quads=72 verts + 12 top tris=36 verts + 12 bottom tris=36 verts where rim[i], rim[j] are v0, v1).
            size_t i=0;
            while(i+2<cover.size()) {
                if(cover[i].textured==0) {
                    require(cover[i].position.y<=groundHeight(cover[i].position.x,cover[i].position.z)+.01f &&
                            cover[i+1].position.y<=groundHeight(cover[i+1].position.x,cover[i+1].position.z)+.01f,
                            "grass tuft base floated above sloped terrain");
                    i+=3;
                } else {
                    // Validate all 12 rim pairs in the 144-vertex groundCrown block
                    require(i+144<=cover.size(),"unexpected groundCrown vertex layout");
                    for(size_t k=0;k<12;++k) {
                        const auto& rA=cover[i+k*12+0].position;
                        const auto& rB=cover[i+k*12+1].position;
                        require(rA.y<=groundHeight(rA.x,rA.z)+.01f && rB.y<=groundHeight(rB.x,rB.z)+.01f,
                                "rock or shrub rim floated above sloped terrain");
                    }
                    ++checkedSlopedProps;
                    i+=144;
                }
            }
        }
    }
    require(checkedSlopedProps>=6,"insufficient sloped rocks/shrubs verified in habitat check");

    // Verify lush meadow grass density (>2x deep forest), embedded flowerbed bases on slopes, and strict exclusions.
    {
        auto countUntexturedTris=[](const WorldMesh& m) {
            size_t n=0;
            for(size_t i=0;i+2<m.size();i+=3) if(m[i].textured==0) ++n;
            return n;
        };
        int mCx=cell(-5.f), mCz=cell(-8.f);      // Alder Meadow clearing
        int m2Cx=cell(147.f), m2Cz=cell(98.f);   // East Flats meadow clearing
        int fCx=cell(-220.f), fCz=cell(-170.f);  // Deep forest
        auto meadowGrass=buildGrassAndProps(mCx,mCz);
        auto meadow2Grass=buildGrassAndProps(m2Cx,m2Cz);
        auto forestGrass=buildGrassAndProps(fCx,fCz);
        auto meadowFlowers=buildMeadowFlowers(mCx,mCz);
        auto meadow2Flowers=buildMeadowFlowers(m2Cx,m2Cz);
        auto forestFlowers=buildMeadowFlowers(fCx,fCz);

        size_t mTris=countUntexturedTris(meadowGrass)+meadowFlowers.size()/3;
        size_t m2Tris=countUntexturedTris(meadow2Grass)+meadow2Flowers.size()/3;
        size_t fTris=countUntexturedTris(forestGrass);
        require(mTris>=fTris*2 && m2Tris>=fTris*2,
                "meadow chunks failed to deliver >= 2x denser grass/flowerbed coverage than deep forest");
        require(!meadowFlowers.empty() && !meadow2Flowers.empty(),
                "meadow clearings generated zero wildflower beds");
        require(forestFlowers.empty(),
                "deep woodland chunk wrongly generated meadow wildflower beds");

        // Verify expanded lush grass in riparian creek/pond banks & trailside verges vs deep pine interior,
        // with zero grass blades in water, dirt footpath tread, or hunting blinds.
        int ripCx=cell(river(140.f)+width(140.f)+3.f), ripCz=cell(140.f);
        int pondCx=cell(pools[0].x+pools[0].rx+4.f), pondCz=cell(pools[0].z);
        int trCx=cell(trail(190.f)), trCz=cell(190.f);
        auto ripGrass=buildGrassAndProps(ripCx,ripCz);
        auto pondGrass=buildGrassAndProps(pondCx,pondCz);
        auto trailGrass=buildGrassAndProps(trCx,trCz);
        size_t ripTris=countUntexturedTris(ripGrass);
        size_t pondTris=countUntexturedTris(pondGrass);
        size_t trailTris=countUntexturedTris(trailGrass);
        require(ripTris>fTris*3/2 && pondTris>fTris*5/4 && trailTris>fTris*5/4,
                "riparian creek/pond banks or trailside verges failed to generate thicker grass than deep pine forest");
        for(const auto* mesh : {&ripGrass, &pondGrass, &trailGrass}) {
            for(size_t i=0;i+2<mesh->size();i+=3) {
                if((*mesh)[i].textured!=0) continue;
                Vec3 mid=((*mesh)[i].position+(*mesh)[i+1].position)*.5f;
                require(waterDepth(mid.x,mid.z)==0.f,"riparian/trail grass blade placed inside water");
                require(std::abs(mid.x-trail(mid.z))>=1.05f,"trailside grass blade intruded onto dirt footpath tread");
                for(const auto& lm:landmarks()) {
                    if(lm.kind==LandmarkKind::HuntingBlind)
                        require(std::hypot(mid.x-lm.pos.x,mid.z-lm.pos.z)>=2.2f,"grass blade placed inside hunting blind");
                }
            }
        }

        // Validate every flower plant (30 verts: 5 ground-anchored rosette/stem tris + 5 bloom tris)
        // and strict exclusions (zero flowers in water, hunting blinds, waterfalls, or boulders).
        for(const auto* fl : {&meadowFlowers, &meadow2Flowers}) {
            require(fl->size()%30==0,"unexpected meadow flower vertex stride");
            for(size_t i=0;i<fl->size();i+=30) {
                for(size_t t=0;t<5;++t) {
                    const auto& v0=(*fl)[i+t*3+0].position;
                    const auto& v1=(*fl)[i+t*3+1].position;
                    require(v0.y<=groundHeight(v0.x,v0.z)+.01f && v1.y<=groundHeight(v1.x,v1.z)+.01f,
                            "wildflower rosette/stem base floated above sloped meadow terrain");
                }
                const auto& ctr=(*fl)[i+15].position; // blossom center
                float above=ctr.y-groundHeight(ctr.x,ctr.z);
                require(above>=.08f && above<=.48f,"wildflower bloom height out of natural range");
                require(waterDepth(ctr.x,ctr.z)==0.f,"wildflower placed inside water");
                require(!rockBlocked(ctr.x,ctr.z,.20f),"wildflower placed inside boulder");
                for(const auto& lm:landmarks()) {
                    if(lm.kind==LandmarkKind::HuntingBlind)
                        require(std::hypot(ctr.x-lm.pos.x,ctr.z-lm.pos.z)>=2.4f,"wildflower placed inside hunting blind");
                    if(lm.kind==LandmarkKind::SpringWaterfall)
                        require(std::hypot(ctr.x-lm.pos.x,ctr.z-lm.pos.z)>=5.3f,"wildflower placed inside waterfall");
                }
            }
        }
    }
    // Verify procedural tree bases on sloped hillsides sit deeply seated below lowest trunk perimeter ground.
    int checkedSlopedTrees=0;
    for(const auto& t:forest) {
        if(groundNormal(t.x,t.z).y>.90f) continue;
        float baseR=(t.kind==2?.24f:.32f)*t.size;
        float minPerim=minTreeBaseY(t.x,t.z,baseR);
        float originY=minPerim-.65f;
        require(originY<=minPerim-.60f,"sloped tree base floated above downhill ground");
        for(int k=0;k<8;++k) {
            float a=tau*float(k)/8.f;
            require(originY<groundHeight(t.x+baseR*std::cos(a),t.z+baseR*std::sin(a))-.55f,
                    "sloped tree trunk rim exposed above ground");
        }
        if(++checkedSlopedTrees>=24) break;
    }
    require(checkedSlopedTrees>=10,"insufficient sloped trees verified in habitat check");
    // Verify bushDensity detects placed shrubs cleanly.
    bool verifiedBush=false;
    for(int cz=16;cz<chunkCount-16 && !verifiedBush;++cz) for(int cx=16;cx<chunkCount-16 && !verifiedBush;++cx) {
        for(const auto& bc:bushCells()[cz*chunkCount+cx]) {
            require(bushDensity(bc.x,bc.z)>=.90f,"bushDensity failed at bush center");
            verifiedBush=true;
            break;
        }
    }
    require(verifiedBush,"no bush verified in habitat check");
    // Verify rock collision, slope blocking, hill slide, and varied randomStartPosition.
    bool verifiedRock=false;
    for(int cz=16;cz<chunkCount-16 && !verifiedRock;++cz) for(int cx=16;cx<chunkCount-16 && !verifiedRock;++cx) {
        for(const auto& rc:rockCells()[cz*chunkCount+cx]) {
            require(rockBlocked(rc.x,rc.z,.35f),"rock collider failed to block its center");
            require(!walkable(rc.x,rc.z) && !playerWalkable(rc.x,rc.z),"rock center remained walkable");
            Vec3 outside{rc.x+rc.radius+1.2f,groundHeight(rc.x+rc.radius+1.2f,rc.z),rc.z};
            if(playerWalkable(outside.x,outside.z)) {
                Vec3 moved=resolveMove(outside,{rc.x,groundHeight(rc.x,rc.z),rc.z},true,.02f);
                require(!rockBlocked(moved.x,moved.z,.30f),"resolveMove penetrated boulder collider");
                verifiedRock=true;
                break;
            }
        }
    }
    require(verifiedRock,"no boulder collider verified in habitat check");
    bool verifiedSlide=false;
    for(float z=-500;z<=500 && !verifiedSlide;z+=11.f) for(float x=-500;x<=500 && !verifiedSlide;x+=11.f) {
        Vec3 n=groundNormal(x,z);
        if(n.y<.885f && n.y>.835f && playerWalkable(x,z)) {
            Vec3 start{x,groundHeight(x,z),z};
            float carry=0.f;
            Vec3 still=resolveMove(start,start,true,.08f,&carry);
            require(std::hypot(still.x-start.x,still.z-start.z)<1e-5f && carry==0.f,
                    "stationary player slid without movement input");
            float downLen=std::hypot(n.x,n.z);
            Vec3 stepTo{start.x+(n.x/downLen)*.08f,start.y,start.z+(n.z/downLen)*.08f};
            Vec3 moved=resolveMove(start,stepTo,true,.08f,&carry);
            if(moved.y<start.y-.001f && carry>0.f) {
                for(int k=0;k<8;++k) moved=resolveMove(moved,moved,true,.08f,&carry);
                require(carry<=1e-4f,"hill slide carry failed to decay after stopping");
                verifiedSlide=true;
            }
        }
    }
    require(verifiedSlide,"movement-gated steep slope hill slide check failed");
    // Regression: walking continuously into a steep 30..38 deg ridge must glide smoothly
    // without >10 cm backward stutter-teleports or stuck-in-place lockups, and stranded
    // rock/slope edge recovery must remain dt-bounded (no 25 cm snap-back).
    {
        bool verifiedRidgeWalk=false;
        for(float z=-480;z<=480 && !verifiedRidgeWalk;z+=13.f) for(float x=-480;x<=480 && !verifiedRidgeWalk;x+=13.f) {
            Vec3 n=groundNormal(x,z);
            if(n.y<.875f && n.y>.832f && playerWalkable(x,z)) {
                float downLen=std::hypot(n.x,n.z);
                if(downLen<1e-4f) continue;
                // Walk diagonally uphill (30 deg off straight uphill) across 60 physics ticks at 90 Hz
                float ux=-n.x/downLen, uz=-n.z/downLen; // uphill
                float tx=-uz, tz=ux;                     // cross-slope tangent
                float dirX=ux*.866f+tx*.5f, dirZ=uz*.866f+tz*.5f;
                Vec3 pos{x,groundHeight(x,z),z};
                float carry=0.f;
                float maxSingleStep=0.f;
                float totalProgress=0.f;
                int stuckTicks=0;
                constexpr float dtStep=1.f/90.f;
                for(int t=0;t<60;++t) {
                    Vec3 next=resolveMove(pos,{pos.x+dirX*2.4f*dtStep,pos.y,pos.z+dirZ*2.4f*dtStep},true,dtStep,&carry);
                    float d=std::hypot(next.x-pos.x,next.z-pos.z);
                    maxSingleStep=std::max(maxSingleStep,d);
                    totalProgress+=d;
                    if(d<1e-4f) ++stuckTicks;
                    pos=next;
                }
                require(maxSingleStep<.10f,"slope slide caused >10cm stutter/teleport step");
                require(totalProgress>.15f && stuckTicks<20,"player got stuck in place on steep ridge");
                // Releasing input stops hill slide cleanly
                for(int k=0;k<45;++k) pos=resolveMove(pos,pos,true,dtStep,&carry);
                require(carry<=1e-4f,"ridge walk hill slide failed to stop after releasing input");
                verifiedRidgeWalk=true;
            }
        }
        require(verifiedRidgeWalk,"no steep ridge found for stutter/stuck regression check");

        // Verify stranded-on-steep-pixel escape is smooth (<= 0.12 m/tick, zero 25 cm snap-back)
        bool verifiedStranded=false;
        for(float z=-480;z<=480 && !verifiedStranded;z+=17.f) for(float x=-480;x<=480 && !verifiedStranded;x+=17.f) {
            Vec3 n=groundNormal(x,z);
            if(n.y<.825f && n.y>.75f && !playerWalkable(x,z)) {
                Vec3 start{x,groundHeight(x,z),z};
                float carry=.5f;
                Vec3 out=resolveMove(start,start,true,1.f/90.f,&carry);
                float d=std::hypot(out.x-start.x,out.z-start.z);
                require(d<=.125f,"stranded player escape teleported >12.5cm in one 90Hz tick");
                verifiedStranded=true;
            }
        }
        require(verifiedStranded,"no steep unwalkable rim found for stranded escape check");
    }
    Vec3 s1=randomStartPosition(101), s2=randomStartPosition(90210);
    require(std::hypot(s1.x-s2.x,s1.z-s2.z)>5.f,"randomStartPosition failed to vary by seed");
    for(Vec3 s:{s1,s2}) {
        require(std::abs(s.x)<=playLimit-120.f && std::abs(s.z)<=playLimit-120.f,"start position too close to wall");
        require(waterDepth(s.x,s.z)==0.f && walkable(s.x,s.z) && groundNormal(s.x,s.z).y>.94f,"invalid randomStartPosition");
    }
    // Verify all 5 LandmarkKinds exist on valid terrain with non-empty 3D geometry for physical landmarks.
    std::array<int,5> kindCounts{};
    for(const auto& lm:landmarks()) {
        require(std::abs(lm.pos.x)<playLimit && std::abs(lm.pos.z)<playLimit,"landmark out of bounds");
        require(std::abs(lm.pos.y-groundHeight(lm.pos.x,lm.pos.z))<.05f,"landmark Y misaligned with terrain");
        require(lm.name && lm.name[0]!='\0',"landmark missing name");
        kindCounts[int(lm.kind)]++;
        if(lm.kind!=LandmarkKind::Meadow) {
            auto lmMesh=buildLandmarkMesh(lm);
            require(!lmMesh.empty(),"landmark 3D geometry was empty");
            for(int tz=cell(lm.pos.z-18.f);tz<=cell(lm.pos.z+18.f);++tz)
                for(int tx=cell(lm.pos.x-18.f);tx<=cell(lm.pos.x+18.f);++tx)
                    for(size_t idx:treeCells()[tz*chunkCount+tx]) {
                        const auto& t=forest[idx];
                        float cr=crownRadius(t);
                        float clear=(lm.kind==LandmarkKind::GreatTree)     ? (8.5f+cr)
                                  : (lm.kind==LandmarkKind::RockFormation) ? (7.5f+.6f*cr)
                                  : (lm.kind==LandmarkKind::HuntingBlind)  ? (6.0f+.7f*cr)
                                                                           : (6.5f+.6f*cr);
                        require(std::hypot(t.x-lm.pos.x,t.z-lm.pos.z)>=clear-.01f,
                                "procedural tree clipped into a physical landmark");
                    }
        }
        if(lm.kind==LandmarkKind::HuntingBlind) {
            float c=std::cos(lm.yaw), s=std::sin(lm.yaw);
            float minY=groundHeight(lm.pos.x,lm.pos.z), maxY=minY;
            for(float sx:{-1.25f,1.25f}) for(float sz:{-1.25f,1.25f}) {
                float wx=lm.pos.x+sx*c-sz*s, wz=lm.pos.z+sx*s+sz*c;
                float gh=groundHeight(wx,wz);
                minY=std::min(minY,gh); maxY=std::max(maxY,gh);
            }
            require(maxY-minY<.10f,"hunting blind terrain pad was not flat");
            float ceilCenter=rainCeiling(lm.pos.x,lm.pos.z);
            require(std::abs(ceilCenter-(lm.pos.y+2.13f))<.25f,"rainCeiling missed hunting blind roof");
        }
        if(lm.kind==LandmarkKind::GreatTree) {
            require(rainCeiling(lm.pos.x+2.f,lm.pos.z)<lm.pos.y+12.f,"rainCeiling missed GreatTree canopy");
        }
        if(lm.kind==LandmarkKind::SpringWaterfall) {
            float c=std::cos(lm.yaw), s=std::sin(lm.yaw);
            float headX=lm.pos.x+2.6f*s, headZ=lm.pos.z-2.6f*c;
            float spoutX=lm.pos.x-3.8f*s, spoutZ=lm.pos.z+3.8f*c;
            require(!inWater(headX,headZ),"waterfall headwall placed in water");
            require(rockBlocked(headX,headZ,.2f),"waterfall headwall collider misaligned");
            require(std::abs(spoutX-river(spoutZ))<std::abs(headX-river(headZ)),
                    "waterfall cascade points away from creek");
            require(waterDepth(spoutX,spoutZ)>0.f,"waterfall cascade stopped short of creek water");
        }
    }
    for(int k=0;k<5;++k) require(kindCounts[k]>=2,"missing required LandmarkKind variety");
    // Verify the 3 hunting blinds are well spaced across outer/mid reserve quadrants (>= 320m apart).
    for(size_t i=0;i<blindSites.size();++i) {
        for(size_t j=i+1;j<blindSites.size();++j) {
            float d=std::hypot(blindSites[i].x-blindSites[j].x,blindSites[i].z-blindSites[j].z);
            require(d>=320.f,"hunting blinds are clustered too close together");
        }
    }
    require(meadowFactor(-5.f,-8.f)>.8f && meadowFactor(-220.f,-170.f)<.2f,"meadowFactor clearing check failed");
    require(rainCeiling(-5.f,-8.f)>1e8f,"rainCeiling falsely blocked open meadow sky");
    require(!forest.empty() && rainCeiling(forest[0].x,forest[0].z)<1e5f,"rainCeiling missed procedural tree canopy");

    // Verify zero tree trunks pierce treetops across all 12 procedural treeModel variants (spruce, pine, birch).
    for(int kind=0;kind<3;++kind) {
        for(int variant=0;variant<4;++variant) {
            Rand rr=treeRandom(kind,variant);
            Vec3 lean=treeAxis(kind,rr);
            auto mesh=treeModel(kind,variant);
            float maxBarkY=-1e9f, maxLeafY=-1e9f;
            for(const auto& v:mesh) {
                int tile=int(std::lround(v.oneSided));
                if(tile==Bark || tile==Birch) maxBarkY=std::max(maxBarkY,v.position.y);
                else if(tile==Needle || tile==Leaf) maxLeafY=std::max(maxLeafY,v.position.y);
            }
            require(maxBarkY < maxLeafY - 1.5f,
                    "procedural tree trunk extended into or above treetop apex");
            if(kind<2) {
                // Conifer upper trunk must remain well inside the top cone horizontal radius.
                Vec3 topBase=lean*.74f;
                for(const auto& v:mesh) {
                    int tile=int(std::lround(v.oneSided));
                    if(tile==Bark && v.position.y > lean.y*.70f) {
                        float radial=std::hypot(v.position.x-topBase.x,v.position.z-topBase.z);
                        require(radial < .22f,"leaning conifer trunk pierced side of top cone");
                    }
                }
            }
        }
    }

    // Verify species-aware creek wading: Stag/Doe/Boar/Fox/Bear can ford shallow non-ford creeks,
    // Rabbits stay dry, and all 6 species remain blocked in deep pond centers.
    for(float z : {-12.f, 105.f, -155.f}) {
        float cx=river(z);
        require(waterDepth(cx,z)>.20f && waterDepth(cx,z)<.95f,"expected shallow creek center");
        require(!walkable(cx,z) && !animalWalkable(cx,z,3),"rabbit/dry walkable wrongly allowed mid-creek");
        require(animalWalkable(cx,z,0) && animalWalkable(cx,z,1) && animalWalkable(cx,z,2) &&
                animalWalkable(cx,z,4) && animalWalkable(cx,z,5),
                "stag/doe/boar/fox/bear animalWalkable wrongly blocked shallow creek");
    }
    for(const auto& pool:pools) {
        for(int sp=0;sp<6;++sp) {
            require(!animalWalkable(pool.x,pool.z,sp),"animalWalkable wrongly allowed deep pond center");
        }
    }

    // Verify strictly monotonic downstream creek & pond water phases over 600s under oscillating wind gusts.
    {
        float flowP=0.f, pondP=0.f;
        constexpr float stepDt=.05f;
        for(int i=0;i<12000;++i) {
            float t=float(i)*stepDt;
            float wind=3.5f+2.8f*std::sin(t*.67f)+1.5f*std::sin(t*1.52f);
            float prevFlow=flowP, prevPond=pondP;
            advanceWaterPhases(flowP,pondP,stepDt,wind);
            require(flowP>prevFlow+.05f && pondP>prevPond+.01f,
                    "water animation phase failed strict monotonicity under wind gusts");
        }
    }
}
Habitat::Habitat(iron::MeshRenderer& driver) : renderer(driver) {
    atlas=makeAtlas();
    sky=renderer.upload(backdrop());
    ridges=renderer.upload(mountainRanges());
    disc=renderer.upload(celestialDisc());
    stars=renderer.upload(starscape());
    for(const auto& lm:landmarks()) {
        if(lm.kind==LandmarkKind::Meadow) continue;
        auto mesh=buildLandmarkMesh(lm);
        if(!mesh.empty()) landmarkMeshes.push_back(renderer.upload(mesh));
    }
    chunks.resize(chunkCount*chunkCount);
    const auto& elevation=heights();
    groundColors(); // Bake compact sample data once, outside the display loop.
    constexpr int side=int(chunkSize/step);
    for(int cz=0;cz<chunkCount;++cz) for(int cx=0;cx<chunkCount;++cx) {
        float low=1000,high=-1000;
        for(int z=cz*side;z<=(cz+1)*side;++z) for(int x=cx*side;x<=(cx+1)*side;++x) {
            float h=elevation[z*gridWidth+x];
            low=std::min(low,h);high=std::max(high,h);
        }
        auto& box=chunks[cz*chunkCount+cx].bounds;
        float px=cx*chunkSize-extent,pz=cz*chunkSize-extent;
        box.count=1;
        box.low={px-10.f,low-1.f,pz-10.f};
        box.high={px+chunkSize+10.f,high+25.f,pz+chunkSize+10.f};
    }
}
Habitat::~Habitat() {
    for(auto& c:chunks) {
        renderer.release(c.ground); renderer.release(c.trees);
        renderer.release(c.distantTrees); renderer.release(c.understory);
    }
    for(auto& lm:landmarkMeshes) renderer.release(lm);
    renderer.release(waterAnim);
    renderer.release(ridges);
    renderer.release(sky);
    renderer.release(disc);
    renderer.release(stars);
    glDeleteTextures(1,&atlas);
}
namespace {
WorldMesh buildAnimatedWaterOverlay(Vec3 eye, float animTime, float flowPhase, float pondPhase, float rain) {
    WorldMesh m;
    m.reserve(2800);
    auto fract = [](float v) { return v - std::floor(v); };

    auto emitRing = [&](float cx, float cy, float cz, float rIn, float rOut, Vec3 col) {
        constexpr int segs = 10;
        for (int i = 0; i < segs; ++i) {
            float a0 = tau * float(i) / float(segs);
            float a1 = tau * float(i + 1) / float(segs);
            Vec3 p0{cx + rIn * std::cos(a0), cy, cz + rIn * std::sin(a0)};
            Vec3 p1{cx + rOut * std::cos(a0), cy, cz + rOut * std::sin(a0)};
            Vec3 p2{cx + rOut * std::cos(a1), cy, cz + rOut * std::sin(a1)};
            Vec3 p3{cx + rIn * std::cos(a1), cy, cz + rIn * std::sin(a1)};
            quad(m, solid(p0, col), solid(p1, col), solid(p2, col), solid(p3, col));
        }
    };

    // 1. Strictly unidirectional downstream creek current (+Z) using monotonic integrated flowPhase.
    if (std::abs(eye.x - river(eye.z)) < 90.f) {
        const float zMin = std::max(-playLimit + 6.f, eye.z - 64.f);
        const float zMax = std::min( playLimit - 6.f, eye.z + 64.f);
        constexpr float cellLen = 5.0f;
        int cellStart = int(std::floor(zMin / cellLen));
        int cellEnd = int(std::ceil(zMax / cellLen));
        for (int iz = cellStart; iz <= cellEnd; ++iz) {
            for (int lane = 0; lane < 3; ++lane) {
                float seed = fract(float(iz * 37 + lane * 91) * .1731f);
                float u = fract(seed + flowPhase / cellLen);
                float env = std::sin(iron::pi * u); // 0 at u=0, 1 at u=0.5, 0 at u=1 -> seamless fade
                if (env < .06f) continue;
                float across = (float(lane) - 1.f) * .48f + (seed - .5f) * .26f;
                float z0 = float(iz) * cellLen + u * cellLen;
                if (z0 < zMin || z0 > zMax) continue;
                float len = (1.35f + .65f * seed) * (.45f + .55f * env);
                float z1 = z0 + len;
                float x0 = river(z0) + across * width(z0) * .86f;
                float x1 = river(z1) + across * width(z1) * .86f;
                float xm = .5f * (x0 + x1), zm = .5f * (z0 + z1);
                if (waterDepth(x0, z0) <= .05f || waterDepth(xm, zm) <= .05f || waterDepth(x1, z1) <= .05f) continue;
                float hw = (.045f + .035f * (1.f - std::abs(across))) * env;
                float y0 = level(z0) + .022f, y1 = level(z1) + .022f;
                Vec3 col = mix({.56f, .73f, .75f}, {.92f, .96f, .98f}, env * .78f);
                quad(m, solid({x0 - hw, y0, z0}, col * .85f),
                        solid({x0 + hw, y0, z0}, col * .85f),
                        solid({x1 + hw * .40f, y1, z1}, col),
                        solid({x1 - hw * .40f, y1, z1}, col));
            }
        }
    }

    // 2. Strictly downward scrolling waterfall cascades & expanding plunge-pool rings blending into creek.
    for (const auto& lm : landmarks()) {
        if (lm.kind != LandmarkKind::SpringWaterfall) continue;
        if (std::hypot(lm.pos.x - eye.x, lm.pos.z - eye.z) > 115.f) continue;
        float c = std::cos(lm.yaw), s = std::sin(lm.yaw);
        auto worldXZ = [&](float lx, float lz) -> std::pair<float, float> {
            return {lm.pos.x + lx * c - lz * s, lm.pos.z + lx * s + lz * c};
        };
        for (int band = 0; band < 6; ++band) {
            float u = fract(float(band) / 6.f + animTime * .62f);
            float env = std::sin(iron::pi * u);
            if (env < .05f) continue;
            float t0 = u;
            float t1 = std::min(1.f, u + .13f);
            float lz0 = std::lerp(-2.1f, 5.2f, t0);
            float lz1 = std::lerp(-2.1f, 5.2f, t1);
            float hw0 = std::lerp(.52f, 1.95f, t0) * (.55f + .45f * env);
            float hw1 = std::lerp(.52f, 1.95f, t1) * (.55f + .45f * env);
            auto [lx0, lzz0] = worldXZ(-hw0, lz0);
            auto [rx0, rzz0] = worldXZ( hw0, lz0);
            auto [lx1, lzz1] = worldXZ(-hw1, lz1);
            auto [rx1, rzz1] = worldXZ( hw1, lz1);
            auto surfY = [](float x, float z, float t) {
                float bankFade = 1.f - smooth(.42f, .78f, t);
                float ledge = bankFade * bankFade * .24f;
                float y = std::max(level(z) + .026f, groundHeight(x, z) + .055f * bankFade + ledge);
                return std::lerp(y, level(z) + .024f, smooth(.62f, .96f, t));
            };
            Vec3 foam = mix({.62f, .78f, .80f}, {.92f, .97f, .99f}, env);
            quad(m, solid({lx0, surfY(lx0, lzz0, t0), lzz0}, foam * .88f),
                    solid({rx0, surfY(rx0, rzz0, t0), rzz0}, foam * .88f),
                    solid({rx1, surfY(rx1, rzz1, t1), rzz1}, foam),
                    solid({lx1, surfY(lx1, lzz1, t1), lzz1}, foam));
        }
        auto [px, pz] = worldXZ(0.f, 4.1f);
        float py = level(pz) + .026f;
        for (int k = 0; k < 2; ++k) {
            float u = fract(animTime * .82f + float(k) * .5f);
            float env = std::sin(iron::pi * u);
            float rOut = .35f + u * 1.45f;
            float rIn = std::max(.08f, rOut - .14f * env);
            Vec3 ringCol = mix({.56f, .74f, .76f}, {.92f, .97f, .99f}, env);
            emitRing(px, py, pz, rIn, rOut, ringCol);
        }
    }

    // 3. Unidirectional wind-drifting pond shimmer streaks (continuous fract drift, zero bounce-back).
    for (const auto& p : pools) {
        if (std::hypot(p.x - eye.x, p.z - eye.z) > 110.f) continue;
        for (int i = 0; i < 28; ++i) {
            float seed = fract(float(i * 43 + 7) * .2193f);
            float u = fract(seed + pondPhase / 6.f);
            float env = std::sin(iron::pi * u);
            if (env < .06f) continue;
            float ang = float(i) * 2.399963f;
            float rad = .14f + .66f * fract(float(i) * .37f + .11f);
            float wx = p.x + std::cos(ang) * p.rx * rad + (u - .5f) * 3.2f;
            float wz = p.z + std::sin(ang) * p.rz * rad + (u - .5f) * 2.4f;
            if (poolRadius(p, wx, wz) > .86f) continue;
            float w = (.28f + .18f * seed) * env;
            float l = .052f * env;
            float y = p.surface + .020f;
            Vec3 glint = mix({.58f, .70f, .68f}, {.88f, .93f, .91f}, env);
            quad(m, solid({wx - w, y, wz}, glint * .85f),
                    solid({wx, y, wz + l}, glint),
                    solid({wx + w, y, wz}, glint * .85f),
                    solid({wx, y, wz - l}, glint * .90f));
        }
    }

    // 4. Expanding concentric raindrop ripple rings on creek & pond water when raining.
    if (rain > .05f) {
        int ringCount = std::clamp(int(18 + 38.f * std::sqrt(saturate(rain))), 12, 56);
        constexpr float period = .72f;
        for (int i = 0; i < ringCount; ++i) {
            float phase = animTime / period + float(i) * .371f;
            int cycle = int(std::floor(phase));
            float u = phase - float(cycle);
            Rand rr{uint32_t(918273u ^ uint32_t(i * 2654435761u) ^ uint32_t(cycle * 2246822519u))};
            float ox = rr.range(-22.f, 22.f), oz = rr.range(-22.f, 22.f);
            float rx = eye.x + ox, rz = eye.z + oz;
            float wd = waterDepth(rx, rz);
            if (wd <= .05f) continue;
            float wy = groundHeight(rx, rz) + wd + .024f;
            float rOut = .04f + u * .24f;
            float rIn = std::max(.01f, rOut - .026f * (1.f - .4f * u));
            Vec3 col = mix({.92f, .96f, .98f}, {.56f, .68f, .70f}, u);
            emitRing(rx, wy, rz, rIn, rOut, col);
        }
    }
    return m;
}
} // namespace

void Habitat::draw(const iron::MeshFrame& supplied,float hour,Vec3 eye,float cloud,float rangeScale,
                   float animTime,float rain,float windSpeed) const {
    const float rScale=std::clamp(rangeScale,1.f,2.8f);
    const float groundKeep=310.f*rScale;
    const float farTreeKeep=242.f*rScale;
    const float loopRange=261.f*rScale;
    const float groundRange=250.f*rScale;
    const float treeRange=183.f*rScale;
    // All foliage and ground cover are solid low-poly geometry, including
    // individual double-sided grass blades. Restore caller's culling setting.
    GLboolean cull=glIsEnabled(GL_CULL_FACE);
    glDisable(GL_CULL_FACE);
    auto f=supplied;
    GLboolean depth=glIsEnabled(GL_DEPTH_TEST);
    glDisable(GL_DEPTH_TEST);
    // Veil the sky dome smoothly into cool overcast slate-grey during cloudy/rainy weather,
    // while keeping clear fair daylight completely crisp blue with full sun disc.
    float overcast = std::max({
        smooth(.40f, .85f, cloud),
        smooth(.02f, .20f, rain),
        smooth(.002f, .009f, supplied.fogDensity)
    });
    float stormDark = saturate(rain * .85f + smooth(.65f, .98f, cloud) * .35f);
    float dayScale = std::clamp(std::max({supplied.tint.x, supplied.tint.y, supplied.tint.z}), .18f, 1.f);
    Vec3 overcastSky = Vec3{.46f, .50f, .54f} * dayScale * (1.f - .24f * stormDark);
    f.fog = mix(supplied.fog, overcastSky, overcast * .85f);
    f.fogDensity = .0095f * overcast;
    f.pose = avp::translation(eye.x, eye.y, eye.z);
    f.tint = mix(supplied.tint, overcastSky, overcast * .82f);
    renderer.draw(sky, f);
    float darkness = saturate((.54f - supplied.tint.x) * 3.2f) * (1.f - std::max(cloud, overcast));
    if(darkness>.1f){
        auto nightSky=f;
        nightSky.pose=avp::multiply(f.pose,avp::rotation(hour*tau/24));
        nightSky.tint=Vec3{1,1,1}*darkness;
        renderer.draw(stars,nightSky);
    }
    float phase=(hour-5.f)*iron::pi/14;
    bool night=std::sin(phase)<0;
    // The daylight arc runs from 05:00 to 19:00. The moon rises on the
    // shorter return arc. Both descend behind the modeled ridgelines.
    if(night) phase=(std::fmod(hour+5.f,24.f))*iron::pi/10.f;
    float elevation=.78f*std::sin(phase);
    float azimuth=.23f+1.15f*(1-std::cos(phase));
    Vec3 position{285*std::cos(elevation)*std::sin(azimuth),285*std::sin(elevation),
                  -285*std::cos(elevation)*std::cos(azimuth)};
    f.pose=avp::multiply(avp::translation(eye.x+position.x,eye.y+position.y,eye.z+position.z),
                         avp::rotation(-azimuth,elevation));
    f.tint=night?Vec3{.71f,.79f,.84f}:mix({1.f,.89f,.64f},{1.f,.99f,.89f},saturate(elevation));
    f.tint=f.tint*(1-cloud*.34f);
    if(cloud<.50f && rain<.025f) renderer.draw(disc,f);
    f.pose=avp::translation(eye.x,eye.y,eye.z);
    f.tint=supplied.tint;
    f.fog=mix(supplied.fog,overcastSky,overcast*.75f);
    f.fogDensity=.0045f*overcast;
    renderer.draw(ridges,f);
    if(depth) glEnable(GL_DEPTH_TEST);
    f=supplied;
    f.psxAtlas=atlas;
    int cameraCell=chunkAt(eye.x,eye.z);
    if(cameraCell!=previousCell) {
        // Keep a margin beyond every draw radius to avoid reallocating buffers
        // when walking back and forth along a boundary or alternating XR eyes.
        for(auto& c:chunks) {
            float distance=nearestSquared(c.bounds,eye);
            if(distance>groundKeep*groundKeep && c.ground.count) renderer.release(c.ground);
            if(distance>farTreeKeep*farTreeKeep && c.farTrees) { renderer.release(c.distantTrees); c.farTrees=false; }
            if(distance>132*132 && c.detailed) { renderer.release(c.trees); c.detailed=false; }
            if(distance>120*120 && c.cover) { renderer.release(c.understory); c.cover=false; }
        }
        previousCell=cameraCell;
    }
    for(int z=cell(eye.z-loopRange);z<=cell(eye.z+loopRange);++z) for(int x=cell(eye.x-loopRange);x<=cell(eye.x+loopRange);++x) {
        size_t id=z*chunkCount+x;
        auto& c=chunks[id];
        if(!visible(c.bounds,f.viewProjection,eye,groundRange)) continue;
        if(!c.ground.count) {
            auto ground=terrainChunk(x,z);
            addWater(ground,x,z);
            c.ground=renderer.upload(ground);
        }
        if(visible(c.ground,f.viewProjection,eye,groundRange)) renderer.draw(c.ground,f);
        float distance=nearestSquared(c.bounds,eye);
        if(distance<69*69) {
            if(!c.cover) { c.understory=renderer.upload(groundCover(x,z)); c.cover=true; }
            if(visible(c.understory,f.viewProjection,eye,69)) renderer.draw(c.understory,f);
        }
        if(distance>treeRange*treeRange || treeCells()[id].empty()) continue;
        const Gpu* drawTrees;
        if(distance<=78*78) {
            if(!c.detailed) { c.trees=renderer.upload(forestChunk(id,false)); c.detailed=true; }
            drawTrees=&c.trees;
        } else {
            if(!c.farTrees) { c.distantTrees=renderer.upload(forestChunk(id,true)); c.farTrees=true; }
            drawTrees=&c.distantTrees;
        }
        if(visible(*drawTrees,f.viewProjection,eye,treeRange)) renderer.draw(*drawTrees,f);
    }
    for(const auto& lm:landmarkMeshes) {
        if(visible(lm,f.viewProjection,eye,groundRange)) renderer.draw(lm,f);
    }
    // Dynamic animated water overlay (rebuilt once per frame, reused cleanly across XR eyes).
    if(std::abs(animTime-waterAnimStamp)>1e-4f ||
       std::hypot(eye.x-waterAnimEye.x,eye.z-waterAnimEye.z)>1.5f ||
       waterAnimStamp<0.f) {
        if(waterAnimStamp>=0.f) {
            advanceWaterPhases(waterFlowPhase,pondDriftPhase,animTime-waterAnimStamp,windSpeed);
        }
        auto animMesh=buildAnimatedWaterOverlay(eye,animTime,waterFlowPhase,pondDriftPhase,rain);
        if(!animMesh.empty()) {
            if(!waterAnim.vao || animMesh.size()>waterAnimCap) {
                renderer.release(waterAnim);
                waterAnim=renderer.upload(animMesh);
                waterAnimCap=animMesh.size();
            } else {
                glBindBuffer(GL_ARRAY_BUFFER,waterAnim.vbo);
                glBufferSubData(GL_ARRAY_BUFFER,0,GLsizeiptr(animMesh.size()*sizeof(animMesh[0])),animMesh.data());
                waterAnim.count=GLsizei(animMesh.size());
            }
        } else {
            waterAnim.count=0;
        }
        waterAnimStamp=animTime;
        waterAnimEye=eye;
    }
    if(waterAnim.count>0) {
        auto wf=supplied;
        wf.psxAtlas=0;
        glDepthMask(GL_FALSE);
        glEnable(GL_BLEND);
        glBlendColor(0,0,0,.52f);
        glBlendFunc(GL_CONSTANT_ALPHA,GL_ONE_MINUS_CONSTANT_ALPHA);
        renderer.draw(waterAnim,wf);
        glDisable(GL_BLEND);
        glDepthMask(GL_TRUE);
    }
    if(cull) glEnable(GL_CULL_FACE);
}
} // namespace vhunt
