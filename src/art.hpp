#pragma once
#include "simulation.hpp"
#include "md3.hpp"
#include "mesh_renderer.hpp"
#include <array>
#include <filesystem>
#include <optional>

namespace reserve {
class ActorArt {
    iron::MeshRenderer& renderer;
    vesper::md3::Model model;
    std::vector<GLuint> textures;
    std::vector<iron::MeshRenderer::GpuMesh> meshes;
    float lastFrame = -1, lastLight = -100;
    bool stained = false;
    bool dynamicPose = false;
    bool isStag = false;
    bool hasAnchors = false;
    std::array<std::array<size_t, 3>, 3> regionAnchors{};
    std::array<RigidFrame, 3> restFrames{};
public:
    ActorArt(iron::MeshRenderer&, const std::filesystem::path&);
    ~ActorArt();
    ActorArt(const ActorArt&) = delete;
    void draw(iron::MeshFrame frame, float animation, float lightYaw, const Animal* animal = nullptr);
    std::optional<float> contact(const Animal&, Vec3 from, Vec3 to) const;
    std::optional<MeshHit> traceHit(const Animal&, Vec3 from, Vec3 to) const;
    AnatomyPose anatomyPose(float sample) const;
    std::array<float, 3> endPoint() const { return tip; }
private:
    std::array<float, 3> tip{};
    void initAnatomyAnchors(const std::filesystem::path& path);
    AnatomyPose poseFromSample(const vesper::md3::Pose& pose) const;
    vesper::md3::Pose sampleAnimalPose(size_t surfaceIndex, float anim, const Animal* animal) const;
};

class GroundShadows {
    GLuint texture = 0;
public:
    GroundShadows();
    ~GroundShadows();
    void draw(iron::MeshRenderer&, iron::MeshFrame, const Sim&, Vec3 eye) const;
};

void drawSign(iron::MeshRenderer&, const iron::MeshFrame&, const Sim&, Vec3 eye);
avp::Matrix animalWorldPose(const Animal&);
float animation(const Animal&, float offset = 0);
} // namespace reserve
