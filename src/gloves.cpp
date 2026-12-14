#include "gloves.hpp"
#include "md3.hpp"
#include "paths.hpp"
#include "tga.hpp"
#include "texture_mips.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>

namespace reserve {
namespace hand=vesper::hands;
using iron::Vec3;
namespace {
iron::Quaternion matrixToQuat(const avp::Matrix& m){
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
}

const WeaponGripProfile& weaponGripProfile(int gear){
    // Measured (#65): wrist centroid, grip rake, forend belly bottom, sightline.
    // Right grip Y = min(wrist.y, sightY - 0.085) so knuckles/thumb (which reach
    // up to ~0.075m above the grip origin) stay >= 1cm under the rear sight.
    // Left grip sits 2cm under the belly so the cupped palm wraps its underside.
    auto make=[](iron::Vec3 wrist,float rakeDeg,float belly,float sightY,float trigger){
        WeaponGripProfile p;
        p.rightGrip={wrist.x,std::min(wrist.y,sightY-.085f),wrist.z};
        // More raked grips tilt the wrist back; keep the effect gentle.
        p.rightPitchRad=-std::clamp(rakeDeg,0.f,45.f)*.35f*(iron::pi/180.f);
        p.rightTrigger=trigger;
        p.leftBellyY=belly-.020f;
        p.leftRollRad=1.361f;
        p.sightY=sightY;
        return p;
    };
    static const std::array<WeaponGripProfile,3> profiles{{
        make({+.0000f,+.0005f,+.0426f},40.5f,.0308f,.0950f,.24f), // hunting.md3 (lever)
        make({-.0042f,+.0178f,+.0537f},22.4f,.0249f,.0855f,.26f), // enfield.md3 (bolt)
        make({+.0000f,+.0175f,+.0604f},15.1f,.0317f,.0954f,.25f), // lightning.md3 (pump)
    }};
    return profiles[static_cast<std::size_t>(std::clamp(gear,0,2))];
}

Hands::Hands(iron::MeshRenderer& driver):renderer(driver){
    static_assert(sizeof(Vertex)==52);
    std::ifstream in(assetPath("hands/arms.bin"),std::ios::binary);
    char magic[4];
    uint32_t count=0,indexCount=0;
    in.read(magic,4);
    in.read(reinterpret_cast<char*>(&count),4);
    in.read(reinterpret_cast<char*>(&indexCount),4);
    if(!in||std::string(magic,4)!="ABH1"||!count||count>65535||!indexCount||indexCount>300000||indexCount%3)
        throw std::runtime_error("Invalid hand mesh header");
    source.resize(count);
    indices.resize(indexCount);
    posed.resize(count);
    valid.resize(count);
    in.read(reinterpret_cast<char*>(source.data()),sizeof(Vertex)*count);
    in.read(reinterpret_cast<char*>(indices.data()),2*indexCount);
    if(!in||*std::max_element(indices.begin(),indices.end())>=count)
        throw std::runtime_error("Invalid hand mesh indices");
    const auto& rig=skeleton();
    for(auto& v:source){
        float total=0;
        for(int j=0;j<4;++j){
            if(v.joint[j]>=2*hand::Count||!(v.weight[j]>=0))throw std::runtime_error("Invalid hand binding");
            total+=v.weight[j];
        }
        if(std::abs(total-1)>.01f)throw std::runtime_error("Invalid hand skin weights");
        // arms.bin ships a flat proximal shoulder end-cap mapped to skin UV (v~0.96).
        // Remap proximal UpperArm cap vertices to sleeve fabric UV so no pale skin stump shows.
        int primarySide=v.joint[0]/hand::Count, primaryBone=v.joint[0]%hand::Count;
        if(primaryBone==hand::UpperArm&&v.v>.502f){
            Vec3 sh=rig.rest[primarySide][hand::UpperArm];
            Vec3 ax=iron::unit(rig.rest[primarySide][hand::Forearm]-sh);
            if(iron::dot(v.position-sh,ax)<.015f){
                v.v=.04f;
            }
        }
    }
    // Extract each arm's exact proximal shoulder rim contour from arms.bin and stitch
    // a smooth 4-ring Gouraud rounded jacket shoulder dome cap onto it (0.0 mm seam gap).
    for(int side=0;side<2;++side){
        Vec3 sh=rig.rest[side][hand::UpperArm];
        Vec3 ax=iron::unit(rig.rest[side][hand::Forearm]-sh); // down arm toward elbow
        Vec3 capDir=ax*-1.f;                                  // proximal outward dome axis
        Vec3 ref=std::abs(capDir.y)<.85f?Vec3{0,1,0}:Vec3{0,0,1};
        Vec3 t0=iron::unit(iron::cross(ref,capDir));
        Vec3 t1=iron::cross(capDir,t0);
        struct RimPt{float angle; Vec3 pos; float u;};
        std::vector<RimPt> rim;
        for(const auto& v:source){
            int s=v.joint[0]/hand::Count, b=v.joint[0]%hand::Count;
            if(s!=side||b!=hand::UpperArm) continue;
            Vec3 rel=v.position-sh;
            if(std::abs(iron::dot(rel,ax))>.006f) continue;
            float r=iron::length(rel-ax*iron::dot(rel,ax));
            if(r<.035f) continue;
            bool dup=false;
            for(const auto& e:rim) if(iron::length(e.pos-v.position)<.004f){dup=true;break;}
            if(!dup){
                float a=std::atan2(iron::dot(rel,t1),iron::dot(rel,t0));
                rim.push_back({a,v.position,v.u});
            }
        }
        std::sort(rim.begin(),rim.end(),[](const RimPt& a,const RimPt& b){return a.angle<b.angle;});
        if(rim.size()>=6){
            constexpr int kRings=4;
            constexpr float kDomeH=.068f;
            constexpr std::array<float,kRings+1> kPhi{{0.f,.42f,.82f,1.20f,iron::pi*.5f}};
            const size_t n=rim.size();
            auto ringVertex=[&](int ri,size_t si)->CapVertex{
                const auto& rp=rim[si%n];
                Vec3 radial=rp.pos-sh;
                radial=radial-ax*iron::dot(radial,ax);
                float rLen=iron::length(radial);
                Vec3 rDir=rLen>1e-5f?radial*(1.f/rLen):t0;
                float phi=kPhi[static_cast<size_t>(ri)];
                float cp=std::cos(phi), sp=std::sin(phi);
                Vec3 pos=sh+radial*cp+capDir*(kDomeH*sp);
                Vec3 nrm=iron::unit(rDir*cp+capDir*sp);
                float uvV=.018f+.11f*(float(ri)/float(kRings));
                return {pos,nrm,rp.u,uvV};
            };
            auto& dst=shoulderCapSource[static_cast<size_t>(side)];
            dst.reserve(n*(kRings-1)*6+n*3);
            for(int ri=0;ri<kRings-1;++ri){
                for(size_t si=0;si<n;++si){
                    CapVertex a=ringVertex(ri,si), b=ringVertex(ri,si+1);
                    CapVertex c=ringVertex(ri+1,si+1), d=ringVertex(ri+1,si);
                    dst.insert(dst.end(),{a,b,c,a,c,d});
                }
            }
            CapVertex apex{sh+capDir*kDomeH,capDir,.25f,.14f};
            for(size_t si=0;si<n;++si){
                CapVertex a=ringVertex(kRings-1,si), b=ringVertex(kRings-1,si+1);
                dst.insert(dst.end(),{a,b,apex});
            }
        }
    }
    auto image=iron::decodeTga(assetPath("hands/skin.tga"));
    // Neutralize the sleeve + knitted cuff UV rows (v < 0.502) into bright woven greyscale
    // fabric while preserving all folds/shading and leaving hand skin (v >= 0.502) untouched,
    // so all 16 sleeve colors render vividly via per-vertex tinting in Hands::update().
    for(unsigned y=0;y<image.height;++y){
        float v=(float(y)+.5f)/float(std::max(1u,image.height));
        for(unsigned x=0;x<image.width;++x){
            size_t idx=(size_t(y)*size_t(image.width)+size_t(x))*4;
            if(v<.502f){
                float luma=(.299f*image.pixels[idx]+.587f*image.pixels[idx+1]+.114f*image.pixels[idx+2])/255.f;
                uint8_t grey=static_cast<uint8_t>(std::clamp(luma/.355f,0.f,1.f)*255.f+.5f);
                image.pixels[idx]=grey;
                image.pixels[idx+1]=grey;
                image.pixels[idx+2]=grey;
            }
            image.pixels[idx+3]=0;
        }
    }
    glGenTextures(1,&texture);
    glBindTexture(GL_TEXTURE_2D,texture);
    iron::uploadRgbaTexture(image.width,image.height,image.pixels.data(),GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    // Allocate once for both arms. The same posed buffer serves both eyes.
    triangles.resize(indices.size());
    mesh=renderer.upload(triangles);
    triangles.clear();
    shoulderCapTriangles.resize(shoulderCapSource[0].size()+shoulderCapSource[1].size());
    if(!shoulderCapTriangles.empty()) shoulderCapMesh=renderer.upload(shoulderCapTriangles);
    shoulderCapTriangles.clear();

    // Load Full Player Hunting Jacket torso MD3 + hybrid tintable/trim TGA (eye-relative: Y - 1.66 m
    // so shoulders align 1:1 with assets/hands/rig.json UpperArm {±0.20, -0.21, 0.00} relative to eye).
    const std::filesystem::path jacketModelPath=assetPath("hands/jacket_torso.md3");
    const std::filesystem::path jacketTexPath=assetPath("hands/jacket_torso.tga");
    if(std::filesystem::exists(jacketModelPath)&&std::filesystem::exists(jacketTexPath)){
        vesper::md3::Model jModel(jacketModelPath);
        if(!jModel.surfaces().empty()&&jModel.frameCount()>0){
            const auto& surf=jModel.surfaces()[0];
            const auto pose=jModel.sample(0,0.f);
            constexpr float kStandingEyeY=1.66f;
            jacketSource.reserve(surf.triangles.size()*3);
            for(const auto& tri:surf.triangles){
                for(auto k:tri){
                    if(k>=pose.positions.size()||k>=pose.normals.size()||k>=surf.uv.size()) continue;
                    const auto& p=pose.positions[k];
                    const auto& n=pose.normals[k];
                    jacketSource.push_back({
                        {p[0],p[1]-kStandingEyeY,p[2]},
                        {n[0],n[1],n[2]},
                        surf.uv[k][0],
                        surf.uv[k][1]
                    });
                }
            }
            auto jImg=iron::decodeTga(jacketTexPath);
            for(size_t i=3;i<jImg.pixels.size();i+=4) jImg.pixels[i]=0;
            glGenTextures(1,&jacketTexture);
            glBindTexture(GL_TEXTURE_2D,jacketTexture);
            iron::uploadRgbaTexture(jImg.width,jImg.height,jImg.pixels.data(),GL_LINEAR_MIPMAP_LINEAR);
            glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_NEAREST);
            rebuildJacketMesh();
            if(!jacketTriangles.empty()){
                jacketMesh=renderer.upload(jacketTriangles);
            }
        }
    }
}

void Hands::rebuildJacketMesh(){
    if(jacketSource.empty()) return;
    jacketTriangles.clear();
    jacketTriangles.reserve(jacketSource.size());
    for(const auto& jv:jacketSource){
        float light=.74f+.38f*std::max(0.f,iron::dot(iron::unit(jv.normal),{-.45f,.85f,.25f}));
        // Cloth region (v < 0.72) + pocket/placket cloth swatch (v >= 0.72, u < 0.25) tint with
        // the player's 16-color jacket swatch; corduroy collar, dark lining & antique brass stay rich!
        const bool isCloth=(jv.v<.72f)||(jv.u<.25f);
        const Vec3 tint=isCloth?sleeveColor:Vec3{1.f,1.f,1.f};
        jacketTriangles.push_back({jv.position,tint*light,jv.u,jv.v,2,0});
    }
    if(jacketMesh.vbo){
        jacketMesh.count=GLsizei(jacketTriangles.size());
        glBindBuffer(GL_ARRAY_BUFFER,jacketMesh.vbo);
        if(jacketMesh.count){
            glBufferSubData(GL_ARRAY_BUFFER,0,jacketTriangles.size()*sizeof(iron::WorldVertex),jacketTriangles.data());
        }
    }
}

Hands::~Hands(){
    renderer.release(mesh);
    renderer.release(shoulderCapMesh);
    renderer.release(jacketMesh);
    glDeleteTextures(1,&texture);
    if(jacketTexture) glDeleteTextures(1,&jacketTexture);
}
void Hands::update(const XrPlayer& player){
    update(player,{});
}
void Hands::update(const XrPlayer& player,const std::array<HandPoseOverride,2>& overrides){
    triangles.clear();
    mesh.count=0;
    if(!player.arms){resolvedArms={};return;}
    const auto& rig=skeleton();
    std::array<hand::ArmPose,2> resolved=*player.arms;
    if(overrides[0].active||overrides[1].active){
        auto invSpace=avp::inverseRigid(player.space);
        auto headLocal=avp::multiply(invSpace,player.head);
        Vec3 headPos{headLocal[12],headLocal[13],headLocal[14]};
        float rx=headLocal[0], rz=headLocal[2];
        float headYaw=std::hypot(rx,rz)>.25f ? std::atan2(-rz,rx) : std::atan2(headLocal[8],headLocal[10]);
        auto spaceQuat=matrixToQuat(invSpace);
        for(int side=0;side<2;++side){
            const auto& ov=overrides[side];
            if(!ov.active||resolved[side].source==hand::Source::Lost) continue;
            auto p=avp::point(invSpace,{ov.worldPos.x,ov.worldPos.y,ov.worldPos.z});
            hand::Input input{};
            auto rot=ov.overrideRot
                ? iron::normalized(iron::compose(spaceQuat,ov.worldRot))
                : resolved[side].weaponGrip.q;
            input.grip=hand::Pose{{p[0],p[1],p[2]},rot};
            input.aim=input.grip;
            if(ov.pinch){
                input.trigger=.68f;
                input.squeeze=.18f;
                input.thumbTouched=true;
                input.triggerTouched=true;
            }else{
                input.trigger=ov.triggerCurl>=0?ov.triggerCurl:.45f;
                input.squeeze=ov.squeezeCurl>=0?ov.squeezeCurl:.88f;
                input.thumbTouched=ov.thumbCurled;
            }
            resolved[side]=hand::solve(rig,hand::Side(side),input,headPos,headYaw);
        }
    }
    resolvedArms=resolved;
    auto quatDot=[](iron::Quaternion a,iron::Quaternion b){
        return a.x*b.x+a.y*b.y+a.z*b.z+a.w*b.w;
    };
    auto quatConj=[](iron::Quaternion q)->iron::Quaternion{return {-q.x,-q.y,-q.z,q.w};};
    auto quatMulScalar=[](iron::Quaternion q,float s)->iron::Quaternion{return {q.x*s,q.y*s,q.z*s,q.w*s};};
    auto quatAdd=[](iron::Quaternion a,iron::Quaternion b)->iron::Quaternion{
        return {a.x+b.x,a.y+b.y,a.z+b.z,a.w+b.w};
    };
    std::array<Vec3,2> foreBindOrigin{}, foreBindAxis{}, foreWorldAxis{};
    std::array<float,2> foreBindLen{{.25f,.25f}};
    for(int s=0;s<2;++s){
        foreBindOrigin[s]=rig.rest[s][hand::Forearm];
        Vec3 diff=rig.rest[s][hand::Wrist]-rig.rest[s][hand::Forearm];
        foreBindLen[s]=std::max(.05f,iron::length(diff));
        foreBindAxis[s]=diff*(1.f/foreBindLen[s]);
        if(resolved[s].source!=hand::Source::Lost){
            Vec3 wDiff=resolved[s].bones[hand::Wrist].pose.p-resolved[s].bones[hand::Forearm].pose.p;
            foreWorldAxis[s]=iron::unit(wDiff,iron::rotate(resolved[s].bones[hand::Forearm].pose.q,foreBindAxis[s]));
        }
    }
    for(size_t i=0;i<source.size();++i){
        auto& v=source[i];
        valid[i]=true;
        // Dual-Quaternion Skinning (DQS) + progressive forearm pronation/supination twist
        // (0% at elbow -> 100% at wrist) eliminates candy-wrapper pinching at wrist & elbow.
        iron::Quaternion qrSum{0,0,0,0}, qdSum{0,0,0,0}, qrRef{0,0,0,1};
        bool hasRef=false;
        for(int j=0;j<4;++j){
            float w=v.weight[j];
            if(w<=0.f)continue;
            int side=v.joint[j]/hand::Count, bone=v.joint[j]%hand::Count;
            const auto& arm=resolved[side];
            if(arm.source==hand::Source::Lost){valid[i]=false;break;}
            const auto& joint=arm.bones[bone];
            iron::Quaternion qBone=joint.pose.q;
            Vec3 restP=rig.rest[side][bone];
            Vec3 rel=v.position-restP;
            Vec3 relScaled=rel+joint.restAxis*((joint.axialScale-1.f)*iron::dot(rel,joint.restAxis));
            if(bone==hand::Forearm && std::abs(arm.forearmTwistRad)>1e-4f){
                float t=std::clamp(iron::dot(v.position-foreBindOrigin[side],foreBindAxis[side])/foreBindLen[side],0.f,1.f);
                // Smoothstep ramp: 0% twist at elbow crease (t<=0.06), 100% by wrist cuff (t>=0.86).
                float u=std::clamp((t-.06f)/.80f,0.f,1.f);
                float frac=u*u*(3.f-2.f*u);
                qBone=iron::normalized(iron::compose(hand::axisAngle(foreWorldAxis[side],frac*arm.forearmTwistRad),qBone));
            }
            Vec3 pBone=joint.pose.p+iron::rotate(qBone,relScaled);
            Vec3 tEff=pBone-iron::rotate(qBone,v.position);
            iron::Quaternion qr=qBone;
            if(!hasRef){qrRef=qr;hasRef=true;}
            float sign=quatDot(qrRef,qr)<0.f?-1.f:1.f;
            iron::Quaternion qd=quatMulScalar(iron::compose({tEff.x,tEff.y,tEff.z,0.f},qr),.5f);
            qrSum=quatAdd(qrSum,quatMulScalar(qr,w*sign));
            qdSum=quatAdd(qdSum,quatMulScalar(qd,w*sign));
        }
        if(!valid[i])continue;
        float qrLen=std::sqrt(std::max(1e-12f,quatDot(qrSum,qrSum)));
        float invLen=1.f/qrLen;
        iron::Quaternion qr=quatMulScalar(qrSum,invLen);
        iron::Quaternion qd=quatMulScalar(qdSum,invLen);
        qd=quatAdd(qd,quatMulScalar(qr,-quatDot(qr,qd)));
        iron::Quaternion tq=iron::compose(quatMulScalar(qd,2.f),quatConj(qr));
        Vec3 point=iron::rotate(qr,v.position)+Vec3{tq.x,tq.y,tq.z};
        Vec3 normal=iron::rotate(qr,v.normal);
        float light=.74f+.38f*std::max(0.f,iron::dot(iron::unit(normal),{-.45f,.85f,.25f}));
        // Tint sleeve & knitted cuff vertices (v < 0.502) by the player's chosen 16-colour
        // palette while keeping human wrist/hand skin (v >= 0.502) completely neutral.
        Vec3 tint=(v.v<.502f)?sleeveColor:Vec3{1.f,1.f,1.f};
        posed[i]={point,tint*light,v.u,v.v,2};
    }
    for(size_t i=0;i<indices.size();i+=3){
        auto a=indices[i],b=indices[i+1],c=indices[i+2];
        if(valid[a]&&valid[b]&&valid[c])triangles.insert(triangles.end(),{posed[a],posed[b],posed[c]});
    }
    mesh.count=GLsizei(triangles.size());
    glBindBuffer(GL_ARRAY_BUFFER,mesh.vbo);
    if(mesh.count)glBufferSubData(GL_ARRAY_BUFFER,0,triangles.size()*sizeof(iron::WorldVertex),triangles.data());

    // Update rounded jacket shoulder dome caps anchored rigidly to each active UpperArm.
    shoulderCapTriangles.clear();
    shoulderCapMesh.count=0;
    for(int side=0;side<2;++side){
        const auto& arm=resolved[side];
        if(arm.source==hand::Source::Lost)continue;
        const auto& joint=arm.bones[hand::UpperArm];
        Vec3 sh=rig.rest[side][hand::UpperArm];
        for(const auto& cv:shoulderCapSource[static_cast<size_t>(side)]){
            Vec3 p=joint.pose.p+iron::rotate(joint.pose.q,cv.position-sh);
            Vec3 n=iron::rotate(joint.pose.q,cv.normal);
            float light=.74f+.38f*std::max(0.f,iron::dot(iron::unit(n),{-.45f,.85f,.25f}));
            shoulderCapTriangles.push_back({p,sleeveColor*light,cv.u,cv.v,2});
        }
    }
    if(shoulderCapMesh.vbo&&!shoulderCapTriangles.empty()){
        shoulderCapMesh.count=GLsizei(shoulderCapTriangles.size());
        glBindBuffer(GL_ARRAY_BUFFER,shoulderCapMesh.vbo);
        glBufferSubData(GL_ARRAY_BUFFER,0,shoulderCapTriangles.size()*sizeof(iron::WorldVertex),shoulderCapTriangles.data());
    }
}
void Hands::draw(iron::MeshFrame frame,const XrPlayer& player,bool drawJacketBody)const{
    if(drawJacketBody&&jacketMesh.count>0&&jacketTexture){
        Vec3 anchor=player.eye;
        if(iron::length(anchor)<1e-5f){
            anchor={player.head[12],player.head[13],player.head[14]};
        }
        float rx=player.head[0], rz=player.head[2];
        float torsoYaw=std::hypot(rx,rz)>.25f
            ? std::atan2(-rz,rx)
            : std::atan2(player.head[8],player.head[10]);
        auto jf=frame;
        jf.pose=avp::multiply(avp::translation(anchor.x,anchor.y,anchor.z),avp::rotation(torsoYaw));
        jf.psxAtlas=jacketTexture;
        renderer.draw(jacketMesh,jf);
    }
    frame.pose=player.space;
    frame.psxAtlas=texture;
    renderer.draw(mesh,frame);
    // In Lodge Mirror (`drawJacketBody == true`), the tailored jacket torso envelops both
    // proximal shoulders seamlessly so egg-dome caps are skipped; in FP (`drawJacketBody == false`),
    // keep shoulderCapMesh active to close off the floating first-person sleeve ends cleanly.
    if(!drawJacketBody&&shoulderCapMesh.count>0) renderer.draw(shoulderCapMesh,frame);
}
}
