#pragma once
#include "weather.hpp"
#include "mesh_renderer.hpp"

namespace reserve {
void lighting(iron::MeshFrame&,const Weather&);
class Rain {
    iron::MeshRenderer& renderer;
    iron::MeshRenderer::GpuMesh drops;
    iron::Vec3 drift{};
    float rainLevel = 0.f;
    float splashClock = 0.f;
public:
    explicit Rain(iron::MeshRenderer& r):renderer(r){}
    ~Rain(){renderer.release(drops);}
    void update(const Weather&,iron::Vec3 eye,float seconds);
    void draw(const iron::MeshFrame&) const;
};
}
