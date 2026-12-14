#pragma once
#include "headset.hpp"
#include "mesh_renderer.hpp"
#include "wardrobe.hpp"
#include <algorithm>
#include <array>

namespace reserve {
struct HandPoseOverride {
    bool active=false;
    iron::Vec3 worldPos{};
    iron::Quaternion worldRot{};
    bool overrideRot=false;
    float triggerCurl=-1.f;
    float squeezeCurl=-1.f;
    bool thumbCurled=true;
    bool pinch=false;
};
// Per-weapon hand seating measured from each remodeled MD3 stock (gun-local,
// +X right, +Y up, -Z forward). Both hands stay below the iron sightline.
struct WeaponGripProfile {
    iron::Vec3 rightGrip{};    // firing-hand grip origin on the pistol-grip wrist
    float rightPitchRad=0.f;   // wrist pitch following the grip rake (about gun +X)
    float rightTrigger=.25f;   // index curl resting on the trigger
    float leftBellyY=0.f;      // support-hand grip origin height under the forend belly
    float leftRollRad=1.361f;  // palm-up cupping roll about the barrel (+78 deg)
    float sightY=0.f;          // iron sightline height for clearance checks
};
const WeaponGripProfile& weaponGripProfile(int gear);
class Hands {
    struct Vertex {
        iron::Vec3 position,normal;
        float u,v;
        unsigned char joint[4];
        float weight[4];
    };
    struct CapVertex {
        iron::Vec3 position,normal;
        float u,v;
    };
    struct JacketVertex {
        iron::Vec3 position,normal;
        float u,v;
    };
    iron::MeshRenderer& renderer;
    iron::MeshRenderer::GpuMesh mesh;
    iron::MeshRenderer::GpuMesh shoulderCapMesh;
    iron::MeshRenderer::GpuMesh jacketMesh;
    GLuint texture=0;
    GLuint jacketTexture=0;
    std::vector<Vertex> source;
    std::vector<uint16_t> indices;
    std::vector<iron::WorldVertex> posed,triangles;
    std::vector<bool> valid;
    std::array<std::vector<CapVertex>,2> shoulderCapSource{};
    std::vector<iron::WorldVertex> shoulderCapTriangles;
    std::vector<JacketVertex> jacketSource;
    std::vector<iron::WorldVertex> jacketTriangles;
    std::array<vesper::hands::ArmPose,2> resolvedArms{};
    iron::Vec3 sleeveColor=kSleeveColors[0].rgb;
    void rebuildJacketMesh();
public:
    explicit Hands(iron::MeshRenderer&);
    ~Hands();
    void setSleeveColor(iron::Vec3 rgb){
        iron::Vec3 clamped{
            std::clamp(rgb.x,0.f,1.f),
            std::clamp(rgb.y,0.f,1.f),
            std::clamp(rgb.z,0.f,1.f)
        };
        if(std::abs(clamped.x-sleeveColor.x)>1e-5f||
           std::abs(clamped.y-sleeveColor.y)>1e-5f||
           std::abs(clamped.z-sleeveColor.z)>1e-5f){
            sleeveColor=clamped;
            rebuildJacketMesh();
        }
    }
    iron::Vec3 getSleeveColor()const{return sleeveColor;}
    void update(const XrPlayer&);
    void update(const XrPlayer&,const std::array<HandPoseOverride,2>&);
    void draw(iron::MeshFrame frame,const XrPlayer&,bool drawJacketBody=false) const;
    size_t vertices()const{return triangles.size();}
    size_t shoulderCapVertices()const{return shoulderCapTriangles.size();}
    size_t jacketVertices()const{return jacketTriangles.size();}
    // Exposed for automated wrist-volume preservation check in --check-runtime.
    const std::vector<iron::WorldVertex>& posedVertices()const{return posed;}
    // Arm skeleton actually rendered last update (tracked pose with grip overrides applied).
    const std::array<vesper::hands::ArmPose,2>& resolved()const{return resolvedArms;}
};
}
