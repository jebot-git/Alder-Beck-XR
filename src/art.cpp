#include "art.hpp"
#include "tga.hpp"
#include "texture_mips.hpp"
#include "habitat/habitat.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace reserve {
namespace {
float clipFrame(State state, float time) {
    State mapped = (state == LayDown) ? Rest : (state == GetUp) ? Idle : state;
    int idx = std::clamp(int(mapped), 0, 8);
    constexpr float rate[] = {3, 7, 12, 4, 4, 2, 4, 9, 8};
    float t = std::max(0.f, time) * rate[idx];
    return 8 * idx + std::min(7.f, idx == Fall ? t : std::fmod(t, 8.f));
}
float smoothStep01(float x) {
    float u = std::clamp(x, 0.f, 1.f);
    return u * u * (3.f - 2.f * u);
}
float product(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 crossProduct(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
Vec3 toVec(const std::array<float, 3>& p) { return {p[0], p[1], p[2]}; }
} // namespace

void ActorArt::initAnatomyAnchors(const std::filesystem::path& path) {
    if (model.frameCount() <= 1 || model.surfaces().empty()) return;
    const auto stem = path.stem().string();
    isStag = (stem == "stag");
    const bool isDeer = isStag || (stem == "doe");
    const bool isRabbit = (stem == "rabbit");
    const bool isFox = (stem == "fox");

    const auto& surf = model.surfaces()[0];
    const auto pose = model.sample(0, 0.f);
    const size_t n = pose.positions.size();
    if (n < 3) return;

    auto isAntlerVertex = [&](size_t k) {
        return isStag && k < surf.uv.size() && surf.uv[k][0] < 0.5f && surf.uv[k][1] >= 0.5f;
    };
    auto isHeadTile = [&](size_t k) {
        return isDeer && k < surf.uv.size() && surf.uv[k][0] >= 0.5f && surf.uv[k][1] < 0.5f;
    };

    float minZ = 1e9f, maxZ = -1e9f, maxY = -1e9f;
    std::vector<size_t> bodyVerts;
    bodyVerts.reserve(n);
    for (size_t k = 0; k < n; ++k) {
        if (isAntlerVertex(k)) continue;
        Vec3 p = toVec(pose.positions[k]);
        if (isRabbit && p.y > 0.25f) continue; // exclude tall ears from body bounds
        if (isFox && p.z > 0.26f) continue;    // exclude long +Z brush tail from body bounds
        bodyVerts.push_back(k);
        minZ = std::min(minZ, p.z);
        maxZ = std::max(maxZ, p.z);
        maxY = std::max(maxY, p.y);
    }
    if (bodyVerts.size() < 3) return;
    const float spanZ = std::max(0.05f, maxZ - minZ);

    auto pickTriple = [&](auto&& predicate) -> std::array<size_t, 3> {
        std::vector<size_t> cand;
        for (size_t k : bodyVerts) {
            if (predicate(k, toVec(pose.positions[k]))) cand.push_back(k);
        }
        if (cand.size() < 3) cand = bodyVerts;

        Vec3 centroid{};
        for (size_t k : cand) centroid = centroid + toVec(pose.positions[k]);
        centroid = centroid * (1.f / float(cand.size()));

        // v0: closest to centroid
        size_t v0 = cand[0];
        float bestD = 1e9f;
        for (size_t k : cand) {
            float d = iron::length(toVec(pose.positions[k]) - centroid);
            if (d < bestD) { bestD = d; v0 = k; }
        }
        Vec3 p0 = toVec(pose.positions[v0]);

        // v1: forward-most vertex with reasonable separation from v0
        size_t v1 = cand[0];
        float bestScore = -1e9f;
        for (size_t k : cand) {
            if (k == v0) continue;
            Vec3 p = toVec(pose.positions[k]);
            float sep = iron::length(p - p0);
            if (sep < 0.015f) continue;
            float score = -(p.z - p0.z) - 0.15f * std::abs(p.x - p0.x);
            if (score > bestScore) { bestScore = score; v1 = k; }
        }
        Vec3 p1 = toVec(pose.positions[v1]);
        Vec3 e1 = p1 - p0;

        // v2: maximize cross-product area with preference for +X side
        size_t v2 = cand[0];
        float bestArea = -1e9f;
        for (size_t k : cand) {
            if (k == v0 || k == v1) continue;
            Vec3 p = toVec(pose.positions[k]);
            float area = iron::length(crossProduct(e1, p - p0));
            float sideBias = (p.x > p0.x) ? 1.25f : 0.75f;
            if (area * sideBias > bestArea) { bestArea = area * sideBias; v2 = k; }
        }
        return {v0, v1, v2};
    };

    // Region 0: Head
    regionAnchors[0] = pickTriple([&](size_t k, Vec3 p) {
        if (isDeer) return isHeadTile(k);
        float minHeadY = isRabbit ? 0.12f : (isFox ? 0.22f : 0.28f);
        return p.z <= minZ + 0.36f * spanZ && p.y >= minHeadY;
    });
    // Region 1: Thorax
    regionAnchors[1] = pickTriple([&](size_t k, Vec3 p) {
        if (isDeer && isHeadTile(k)) return false;
        float minTorsoY = isRabbit ? 0.06f : (isFox ? maxY * 0.34f : maxY * 0.36f);
        return p.z >= minZ + 0.24f * spanZ && p.z <= minZ + 0.58f * spanZ && p.y >= minTorsoY;
    });
    // Region 2: Abdomen
    regionAnchors[2] = pickTriple([&](size_t k, Vec3 p) {
        if (isDeer && isHeadTile(k)) return false;
        float minTorsoY = isRabbit ? 0.05f : (isFox ? maxY * 0.34f : maxY * 0.36f);
        return p.z >= minZ + 0.55f * spanZ && p.y >= minTorsoY;
    });

    for (int r = 0; r < 3; ++r) {
        const auto& a = regionAnchors[r];
        restFrames[r] = makeFrame(toVec(pose.positions[a[0]]),
                                  toVec(pose.positions[a[1]]),
                                  toVec(pose.positions[a[2]]));
    }
    hasAnchors = true;
}

AnatomyPose ActorArt::poseFromSample(const vesper::md3::Pose& pose) const {
    AnatomyPose out;
    if (!hasAnchors) return out;
    out.valid = true;
    out.rest = restFrames;
    for (int r = 0; r < 3; ++r) {
        const auto& a = regionAnchors[r];
        out.posed[r] = makeFrame(toVec(pose.positions[a[0]]),
                                 toVec(pose.positions[a[1]]),
                                 toVec(pose.positions[a[2]]));
    }
    return out;
}

AnatomyPose ActorArt::anatomyPose(float sample) const {
    if (!hasAnchors || model.surfaces().empty()) return {};
    return poseFromSample(model.sample(0, sample));
}

ActorArt::ActorArt(iron::MeshRenderer& r, const std::filesystem::path& path)
    : renderer(r), model(path) {
    if (model.frameCount() == 1) {
        float count = 0;
        for (size_t i = 0; i < model.surfaces().size(); i++) {
            auto pose = model.sample(i, 0);
            for (auto p : pose.positions) {
                if (p[2] > model.frames()[0].minimum[2] + .012f) continue;
                for (int j = 0; j < 3; j++) tip[j] += p[j];
                ++count;
            }
        }
        if (count > 0) for (float& coordinate : tip) coordinate /= count;
    } else {
        initAnatomyAnchors(path);
    }
    for (auto& surface : model.surfaces()) {
        auto file = path;
        if (!surface.shaders.empty())
            file = path.parent_path() / std::filesystem::path(surface.shaders[0]).filename();
        file.replace_extension(".tga");
        auto image = iron::decodeTga(file);
        // The XR64 model shader reserves alpha for emissive material.
        for (size_t i = 3; i < image.pixels.size(); i += 4) image.pixels[i] = 0;
        GLuint t;
        glGenTextures(1, &t);
        glBindTexture(GL_TEXTURE_2D, t);
        iron::uploadRgbaTexture(image.width, image.height, image.pixels.data(), GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        textures.push_back(t);
        meshes.emplace_back();
    }
}

ActorArt::~ActorArt() {
    for (auto& mesh : meshes) renderer.release(mesh);
    glDeleteTextures(GLsizei(textures.size()), textures.data());
}

vesper::md3::Pose ActorArt::sampleAnimalPose(size_t surfaceIndex, float anim, const Animal* animal) const {
    if (!animal || model.frameCount() <= 1) return model.sample(surfaceIndex, anim);

    auto blendPoses = [&](const vesper::md3::Pose& a, const vesper::md3::Pose& b,
                          float uFront, float uRear) {
        vesper::md3::Pose out = b;
        const size_t n = std::min(a.positions.size(), b.positions.size());
        const auto& bounds = model.frames()[0];
        const float zMin = bounds.minimum[2], zSpan = std::max(.05f, bounds.maximum[2] - zMin);
        for (size_t k = 0; k < n; ++k) {
            // Front-to-rear weight (0 at nose -Z, 1 at rump +Z) for natural kneel/push-up timing.
            float along = std::clamp((a.positions[k][2] - zMin) / zSpan, 0.f, 1.f);
            float w = std::lerp(uFront, uRear, along);
            for (int j = 0; j < 3; ++j) {
                out.positions[k][j] = std::lerp(a.positions[k][j], b.positions[k][j], w);
                out.normals[k][j] = std::lerp(a.normals[k][j], b.normals[k][j], w);
            }
            float nl = std::sqrt(out.normals[k][0] * out.normals[k][0] +
                                 out.normals[k][1] * out.normals[k][1] +
                                 out.normals[k][2] * out.normals[k][2]);
            if (nl > 1e-5f) for (int j = 0; j < 3; ++j) out.normals[k][j] /= nl;
        }
        return out;
    };

    auto applySleepBreath = [&](vesper::md3::Pose& p, float sleepDepth) {
        if (sleepDepth <= 1e-3f) return;
        const auto& bounds = model.frames()[40 < model.frameCount() ? 40 : 0];
        const float zMin = bounds.minimum[2], zSpan = std::max(.05f, bounds.maximum[2] - zMin);
        const float yMax = std::max(.08f, bounds.maximum[1]);
        const float breath = std::sin(animal->sleepPhase) * sleepDepth;
        static constexpr float kTuck[6] = {.135f, .135f, .055f, .018f, .035f, .075f};
        const float tuck = sleepDepth * kTuck[std::clamp(animal->species, 0, 5)];
        for (auto& pos : p.positions) {
            float along = std::clamp((pos[2] - zMin) / zSpan, 0.f, 1.f);
            // Rhythmic ribcage expansion/rise across thorax (along in ~0.25..0.68)
            float rib = smoothStep01(1.f - std::abs(along - .46f) / .28f) * smoothStep01(pos[1] / (yMax * .45f));
            pos[0] *= 1.f + .035f * breath * rib;
            pos[1] += (.024f * yMax) * breath * rib;
            // Gentle drowsy head lowering & slight side tuck while deeply bedded asleep
            float head = smoothStep01((.30f - along) / .24f) * smoothStep01(pos[1] / (yMax * .35f));
            pos[1] = std::max(.01f, pos[1] - tuck * head);
            pos[0] += (tuck * .35f) * head;
        }
    };

    if (animal->state == LayDown) {
        float u = smoothStep01(animal->time / std::max(.05f, animal->blendDuration));
        float uFront = smoothStep01(std::min(1.f, u * 1.25f));
        float uRear = smoothStep01(std::max(0.f, (u - .18f) / .82f));
        State fromSt = (animal->prevState == LayDown || animal->prevState == GetUp) ? Idle : animal->prevState;
        auto fromPose = model.sample(surfaceIndex, clipFrame(fromSt, animal->prevTime));
        auto restPose = model.sample(surfaceIndex, clipFrame(Rest, 0.f));
        return blendPoses(fromPose, restPose, uFront, uRear);
    }
    if (animal->state == GetUp) {
        float u = smoothStep01(animal->time / std::max(.05f, animal->blendDuration));
        float uRear = smoothStep01(std::min(1.f, u * 1.22f));
        float uFront = smoothStep01(std::max(0.f, (u - .15f) / .85f));
        auto restPose = model.sample(surfaceIndex, clipFrame(Rest, animal->prevTime));
        applySleepBreath(restPose, 1.f - u);
        State targetSt = (animal->wakeTarget == Run) ? Run : Idle;
        auto standPose = model.sample(surfaceIndex, clipFrame(targetSt, 0.f));
        return blendPoses(restPose, standPose, uFront, uRear);
    }
    auto curPose = model.sample(surfaceIndex, anim);
    if (animal->state == Rest) {
        applySleepBreath(curPose, smoothStep01(animal->time / 2.2f));
        return curPose;
    }
    if (animal->blendDuration > .01f && animal->blendTime < animal->blendDuration) {
        float u = smoothStep01(animal->blendTime / animal->blendDuration);
        State fromSt = (animal->prevState == LayDown) ? Rest : (animal->prevState == GetUp) ? Idle : animal->prevState;
        auto prevPose = model.sample(surfaceIndex, clipFrame(fromSt, animal->prevTime));
        return blendPoses(prevPose, curPose, u, u);
    }
    return curPose;
}

namespace {
struct AnimalBasis {
    Vec3 pos{};
    Vec3 right{1, 0, 0};
    Vec3 up{0, 1, 0};
    Vec3 back{0, 0, 1};
};

AnimalBasis computeAnimalBasis(const Animal& animal) {
    auto cross3 = [](Vec3 a, Vec3 b) -> Vec3 {
        return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
    };
    auto norm3 = [](Vec3 v, Vec3 fallback) -> Vec3 {
        float l = iron::length(v);
        return l > 1e-6f ? v * (1.f / l) : fallback;
    };

    float c = std::cos(animal.yaw), s = std::sin(animal.yaw);
    Vec3 fwdH{-s, 0.f, -c};
    Vec3 gn = vhunt::groundNormal(animal.p.x, animal.p.z);

    // Blend terrain slope alignment: ~55% when upright (prevents uphill hoof burial),
    // smoothly ramping to 100% when laying down, resting, or fallen on hillsides.
    float align = .55f;
    if (animal.state == Rest || animal.state == Fall) {
        align = 1.f;
    } else if (animal.state == LayDown) {
        float u = std::clamp(animal.time / std::max(.05f, animal.blendDuration), 0.f, 1.f);
        align = std::lerp(.55f, 1.f, u);
    } else if (animal.state == GetUp) {
        float u = std::clamp(animal.time / std::max(.05f, animal.blendDuration), 0.f, 1.f);
        align = std::lerp(1.f, .55f, u);
    }

    Vec3 up = norm3(Vec3{0.f, 1.f, 0.f} * (1.f - align) + gn * align, {0.f, 1.f, 0.f});
    Vec3 right = norm3(cross3(fwdH, up), {c, 0.f, -s});
    Vec3 back = norm3(cross3(right, up), {s, 0.f, c});

    // Contour lift over convex hillside curvature so nose, rump, flanks, and fallen antlers never bury.
    int sp = std::clamp(animal.species, 0, 5);
    static constexpr float halfLen[6] = {.78f, .62f, .52f, .22f, .48f, .92f};
    static constexpr float halfWid[6] = {.38f, .30f, .26f, .12f, .14f, .38f};
    const float hl = halfLen[sp];
    const float hw = (animal.state == Fall || animal.state == Rest) ? halfWid[sp] : (halfWid[sp] * .65f);
    float liftY = 0.f;
    const std::array<std::pair<float, float>, 4> probes{{{0.f, -hl}, {0.f, hl}, {-hw, 0.f}, {hw, 0.f}}};
    for (auto [ox, oz] : probes) {
        float wx = animal.p.x + right.x * ox + back.x * oz;
        float wz = animal.p.z + right.z * ox + back.z * oz;
        float planeY = animal.p.y + right.y * ox + back.y * oz;
        float gh = vhunt::groundHeight(wx, wz);
        liftY = std::max(liftY, gh - planeY);
    }
    if (animal.state == Fall || animal.state == Rest) {
        static constexpr float kRestLift[6] = {.024f, .024f, .024f, .012f, .016f, .030f};
        liftY += kRestLift[sp];
    }
    liftY = std::clamp(liftY, 0.f, .38f);

    return {{animal.p.x, animal.p.y + liftY, animal.p.z}, right, up, back};
}
} // namespace

avp::Matrix animalWorldPose(const Animal& animal) {
    AnimalBasis b = computeAnimalBasis(animal);
    return avp::Matrix{
        b.right.x, b.right.y, b.right.z, 0.f,
        b.up.x,    b.up.y,    b.up.z,    0.f,
        b.back.x,  b.back.y,  b.back.z,  0.f,
        b.pos.x,   b.pos.y,   b.pos.z,   1.f
    };
}

void ActorArt::draw(iron::MeshFrame frame, float anim, float lightYaw, const Animal* wound) {
    if (wound) frame.pose = animalWorldPose(*wound);
    const bool hasWound = wound && (wound->woundCount > 0 || wound->trauma > 0);
    const bool isDynamic = wound && (wound->state == LayDown || wound->state == GetUp || wound->state == Rest ||
                                     (wound->blendDuration > .01f && wound->blendTime < wound->blendDuration));
    for (size_t i = 0; i < meshes.size(); ++i) {
        if (stained || dynamicPose || hasWound || isDynamic || anim != lastFrame || std::abs(lastLight - lightYaw) > .005f) {
            auto pose = sampleAnimalPose(i, anim, wound);

            // Sample unique impact poses for the multi-wound ring buffer (deduplicated so
            // simultaneous multi-pellet hits only sample the MD3 frame once).
            struct SampledWound {
                Vec3 localPos{};
                float radius = 0.08f;
                int poseIndex = 0;
            };
            std::array<vesper::md3::Pose, Animal::maxWounds> impactPoses{};
            std::array<float, Animal::maxWounds> impactFrames{};
            int poseCount = 0;
            std::array<SampledWound, Animal::maxWounds> activeWounds{};
            int activeCount = 0;

            if (hasWound) {
                auto addWound = [&](Vec3 pos, State st, float tm, float rad) {
                    if (activeCount >= Animal::maxWounds) return;
                    float f = clipFrame(st, tm);
                    int pIdx = -1;
                    for (int p = 0; p < poseCount; ++p) {
                        if (std::abs(impactFrames[p] - f) < 1e-3f) { pIdx = p; break; }
                    }
                    if (pIdx < 0) {
                        pIdx = poseCount++;
                        impactFrames[pIdx] = f;
                        impactPoses[pIdx] = model.sample(i, f);
                    }
                    activeWounds[activeCount++] = {pos, std::max(0.015f, rad), pIdx};
                };
                if (wound->woundCount > 0) {
                    int nW = std::min(wound->woundCount, Animal::maxWounds);
                    for (int w = 0; w < nW; ++w) {
                        const auto& wd = wound->wounds[w];
                        addWound(wd.localPos, wd.state, wd.time, wd.radius);
                    }
                } else {
                    addWound(wound->wound, wound->woundState, wound->woundTime,
                             woundStainRadius(wound->species, 1.0f));
                }
            }

            const auto& s = model.surfaces()[i];
            iron::WorldMesh verts;
            verts.reserve(s.triangles.size() * 3);
            float c = std::cos(lightYaw), t = std::sin(lightYaw);
            for (auto& tri : s.triangles) {
                for (auto k : tri) {
                    auto p = pose.positions[k], n = pose.normals[k];
                    float sun = std::max(0.f, -.62f * (n[0] * c + n[2] * t) + .72f * n[1] + .3f * (n[2] * c - n[0] * t));
                    Vec3 light{.64f + .50f * sun, .65f + .43f * sun, .66f + .31f * sun};
                    if (activeCount > 0) {
                        float stain = 0.f;
                        for (int w = 0; w < activeCount; ++w) {
                            const auto& aw = activeWounds[w];
                            auto bind = impactPoses[aw.poseIndex].positions[k];
                            Vec3 offset{bind[0] - aw.localPos.x, bind[1] - aw.localPos.y, bind[2] - aw.localPos.z};
                            float sVal = std::clamp(1.0f - iron::length(offset) / aw.radius, 0.f, 1.f);
                            if (sVal > stain) stain = sVal;
                        }
                        if (stain > 0.f) {
                            light.y *= 1.f - .92f * stain;
                            light.z *= 1.f - .85f * stain;
                        }
                    }
                    verts.push_back({{p[0], p[1], p[2]}, light, s.uv[k][0], s.uv[k][1], 2, 0});
                }
            }
            if (!meshes[i].vao) meshes[i] = renderer.upload(verts);
            else {
                glBindBuffer(GL_ARRAY_BUFFER, meshes[i].vbo);
                glBufferSubData(GL_ARRAY_BUFFER, 0, GLsizeiptr(verts.size() * sizeof(verts[0])), verts.data());
            }
        }
        frame.psxAtlas = textures[i];
        renderer.draw(meshes[i], frame);
    }
    lastFrame = anim;
    lastLight = lightYaw;
    stained = hasWound;
    dynamicPose = isDynamic;
}

std::optional<MeshHit> ActorArt::traceHit(const Animal& animal, Vec3 from, Vec3 to) const {
    AnimalBasis basis = computeAnimalBasis(animal);
    auto local = [&](Vec3 p) {
        Vec3 v = p - basis.pos;
        return Vec3{
            v.x * basis.right.x + v.y * basis.right.y + v.z * basis.right.z,
            v.x * basis.up.x    + v.y * basis.up.y    + v.z * basis.up.z,
            v.x * basis.back.x  + v.y * basis.back.y  + v.z * basis.back.z
        };
    };
    Vec3 origin = local(from), d = local(to) - origin;
    float sample = animation(animal);
    const auto& f0 = model.frames()[size_t(sample)];
    const auto& f1 = model.frames()[std::min(size_t(sample) + 1, model.frameCount() - 1)];
    const bool transitionPose = (animal.state == LayDown || animal.state == GetUp);
    const bool blendingPose = (animal.blendDuration > 1e-4f && animal.blendTime < animal.blendDuration);
    const bool breathingPose = (animal.state == Rest);
    const auto& fStand = model.frames()[0];
    const auto& fRest = model.frames()[model.frameCount() > 40 ? size_t(40) : size_t(0)];
    const float pad = (transitionPose || blendingPose || breathingPose) ? .06f : .002f;

    // Reject segments outside the union of interpolated/blended/sleep-breathing bounds.
    std::array<float, 3> a{origin.x, origin.y, origin.z}, v{d.x, d.y, d.z};
    float entry = 0, exit = 1;
    for (int j = 0; j < 3; ++j) {
        float low = std::min(f0.minimum[j], f1.minimum[j]) - pad;
        float high = std::max(f0.maximum[j], f1.maximum[j]) + pad;
        if (transitionPose || blendingPose) {
            low = std::min({low, fStand.minimum[j] - pad, fRest.minimum[j] - pad});
            high = std::max({high, fStand.maximum[j] + pad, fRest.maximum[j] + pad});
        }
        if (std::abs(v[j]) < 1e-8f) {
            if (a[j] < low || a[j] > high) return {};
            continue;
        }
        float ta = (low - a[j]) / v[j], tb = (high - a[j]) / v[j];
        entry = std::max(entry, std::min(ta, tb));
        exit = std::min(exit, std::max(ta, tb));
        if (entry > exit) return {};
    }

    const float segLen = iron::length(d);
    const float maxForwardT = segLen > 1e-4f ? (1.f + 2.2f / segLen) : 1.f;

    float bodyEnter = 2.f;
    float bodyFar = -1.f;
    float antlerEnter = 2.f;
    bool hitAntler = false;
    vesper::md3::Pose primaryPose;

    for (size_t i = 0; i < model.surfaces().size(); ++i) {
        auto pose = sampleAnimalPose(i, sample, &animal);
        const auto& surf = model.surfaces()[i];
        auto point = [&](size_t k) {
            auto p = pose.positions[k];
            return Vec3{p[0], p[1], p[2]};
        };
        for (auto tri : surf.triangles) {
            Vec3 p0 = point(tri[0]), e1 = point(tri[1]) - p0, e2 = point(tri[2]) - p0;
            Vec3 pvec = crossProduct(d, e2);
            float det = product(e1, pvec);
            if (std::abs(det) < 1e-9f) continue;
            Vec3 tvec = origin - p0;
            float u = product(tvec, pvec) / det;
            if (u < 0.f || u > 1.f) continue;
            Vec3 qvec = crossProduct(tvec, e1);
            float vv = product(d, qvec) / det;
            if (vv < 0.f || u + vv > 1.f) continue;
            float t = product(e2, qvec) / det;
            if (t < 0.f || t > maxForwardT) continue;

            bool antlerTri = isStag && tri[0] < surf.uv.size() &&
                             surf.uv[tri[0]][0] < 0.5f && surf.uv[tri[0]][1] >= 0.5f;
            if (antlerTri) {
                if (t <= 1.f) {
                    hitAntler = true;
                    antlerEnter = std::min(antlerEnter, t);
                }
            } else {
                if (t <= 1.f) bodyEnter = std::min(bodyEnter, t);
                bodyFar = std::max(bodyFar, t);
            }
        }
        if (i == 0) primaryPose = std::move(pose);
    }

    if (bodyEnter <= 1.f) {
        MeshHit hit;
        hit.tEnter = bodyEnter;
        hit.tExit = std::max(bodyEnter, bodyFar);
        hit.localEntry = origin + d * hit.tEnter;
        hit.localExit = origin + d * hit.tExit;
        hit.localDir = segLen > 1e-5f ? (d * (1.f / segLen)) : Vec3{0, 0, -1};
        hit.bodyChordM = segLen > 1e-5f ? std::max(0.03f, (hit.tExit - hit.tEnter) * segLen) : 0.25f;
        hit.antlerOnly = false;
        hit.grazedAntler = hitAntler && antlerEnter <= bodyEnter;
        hit.pose = poseFromSample(primaryPose);
        return hit;
    }
    if (hitAntler) {
        MeshHit hit;
        hit.tEnter = antlerEnter;
        hit.tExit = antlerEnter;
        hit.localEntry = origin + d * antlerEnter;
        hit.localExit = hit.localEntry;
        hit.localDir = segLen > 1e-5f ? (d * (1.f / segLen)) : Vec3{0, 0, -1};
        hit.bodyChordM = 0.f;
        hit.antlerOnly = true;
        hit.grazedAntler = true;
        return hit;
    }
    return std::nullopt;
}

std::optional<float> ActorArt::contact(const Animal& animal, Vec3 from, Vec3 to) const {
    auto hit = traceHit(animal, from, to);
    if (!hit) return std::nullopt;
    return hit->tEnter;
}

float animation(const Animal& a, float offset) {
    return clipFrame(a.state, a.time + offset);
}

GroundShadows::GroundShadows() {
    std::array<unsigned char, 32 * 32 * 4> pixels{};
    for (int y = 0; y < 32; y++) {
        for (int x = 0; x < 32; x++) {
            float radius = std::hypot((x - 15.5f) / 15.5f, (y - 15.5f) / 15.5f);
            size_t k = (y * 32 + x) * 4;
            pixels[k] = 33;
            pixels[k + 1] = 29;
            pixels[k + 2] = 20;
            pixels[k + 3] = static_cast<unsigned char>(135.f * std::clamp((1 - radius) * 2.2f, 0.f, 1.f));
        }
    }
    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);
    iron::uploadRgbaTexture(32, 32, pixels.data(), GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
}

GroundShadows::~GroundShadows() { glDeleteTextures(1, &texture); }

void GroundShadows::draw(iron::MeshRenderer& r, iron::MeshFrame frame, const Sim& sim, Vec3 eye) const {
    iron::WorldMesh shapes;
    for (const auto& a : sim.animals) {
        if (a.recovered || planar(eye, a.p) > 64) continue;
        static constexpr float kShadowW[6] = {.54f, .54f, .48f, .22f, .22f, .58f};
        static constexpr float kShadowL[6] = {1.04f, 1.04f, .86f, .36f, .56f, 1.15f};
        int sp = std::clamp(a.species, 0, 5);
        float halfWidth = kShadowW[sp];
        float halfLength = kShadowL[sp];
        auto point = [&](float u, float v) {
            float dx = (2 * u - 1) * halfWidth, dz = (2 * v - 1) * halfLength;
            float x = a.p.x + dx * std::cos(a.yaw) + dz * std::sin(a.yaw) + halfWidth * .16f;
            float z = a.p.z - dx * std::sin(a.yaw) + dz * std::cos(a.yaw);
            return iron::WorldVertex{{x, vhunt::groundHeight(x, z) + .014f, z}, {1, 1, 1}, u, v, 1};
        };
        for (int i = 0; i < 2; i++) {
            for (int j = 0; j < 2; j++) {
                float u = i * .5f, v = j * .5f;
                auto p = point(u, v), q = point(u + .5f, v), t = point(u + .5f, v + .5f), b = point(u, v + .5f);
                shapes.insert(shapes.end(), {p, b, q, q, b, t});
            }
        }
    }
    frame.atlas = texture;
    glDepthMask(GL_FALSE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    auto mesh = r.upload(shapes);
    r.draw(mesh, frame);
    r.release(mesh);
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
}

void drawSign(iron::MeshRenderer& renderer, const iron::MeshFrame& frame, const Sim& sim, Vec3 eye) {
    iron::WorldMesh m;
    for (auto& sign : sim.marks) {
        SignKind kind = sign.blood ? SignKind::Blood : sign.kind;
        const bool protectedTrail = sim.isProtectedTrackAnimal(sign.animalId);
        float maxVis = (kind == SignKind::Footprint) ? (protectedTrail ? 60.f : 44.f)
                     : (kind == SignKind::Droppings) ? (protectedTrail ? 62.f : 48.f)
                                                     : 68.f;
        if (planar(eye, sign.p) > maxVis) continue;
        float c = std::cos(sign.yaw), s = std::sin(sign.yaw);
        float life = markLifetime(kind, protectedTrail);
        float erosion = (sign.age + sign.weathering) / std::max(1.f, life);
        float remaining = std::clamp(1.f - erosion, 0.f, 1.f);
        // Plateau legibility curve: full size & contrast while remaining >= 0.35,
        // tapering gently near expiry (min 68% radius, max 38% ground-color blend).
        float tFade = (remaining >= .35f) ? 1.f : std::clamp(remaining / .35f, 0.f, 1.f);
        float colorBlend = .38f * (1.f - tFade);
        float sizeScale = .68f + .32f * tFade;
        auto worldVert = [&](float x, float z, float yBias, Vec3 color) {
            float px = sign.p.x + c * x + s * z, pz = sign.p.z - s * x + c * z;
            return iron::WorldVertex{{px, vhunt::groundHeight(px, pz) + yBias, pz}, color};
        };
        auto disc = [&](float dx, float dz, float w, float h, Vec3 color, float yBias = .036f) {
            color = color * (1.f - colorBlend) + Vec3{.44f, .42f, .25f} * colorBlend;
            if (protectedTrail && kind != SignKind::Blood) {
                color = color * .76f + Vec3{.68f, .55f, .26f} * .24f;
            }
            w *= sizeScale;
            h *= sizeScale;
            for (int i = 0; i < 7; ++i) {
                float a = i * 2 * iron::pi / 7, b = (i + 1) * 2 * iron::pi / 7;
                m.push_back(worldVert(dx, dz, yBias, color));
                m.push_back(worldVert(dx + w * std::cos(b), dz + h * std::sin(b), yBias, color));
                m.push_back(worldVert(dx + w * std::cos(a), dz + h * std::sin(a), yBias, color));
            }
        };
        auto strip = [&](float x0, float z0, float x1, float z1, float halfW, Vec3 color, float yBias = .042f) {
            color = color * (1.f - colorBlend) + Vec3{.36f, .33f, .22f} * colorBlend;
            if (protectedTrail && kind != SignKind::Blood) {
                color = color * .82f + Vec3{.72f, .58f, .30f} * .18f;
            }
            halfW *= sizeScale;
            float dx = x1 - x0, dz = z1 - z0;
            float len = std::max(1e-4f, std::hypot(dx, dz));
            float nx = -dz / len * halfW, nz = dx / len * halfW;
            auto v0 = worldVert(x0 - nx, z0 - nz, yBias, color);
            auto v1 = worldVert(x0 + nx, z0 + nz, yBias, color);
            auto v2 = worldVert(x1 + nx, z1 + nz, yBias, color);
            auto v3 = worldVert(x1 - nx, z1 - nz, yBias, color);
            m.insert(m.end(), {v0, v2, v1, v0, v3, v2});
        };
        auto mound = [&](float dx, float dz, float rx, float rz, float height, Vec3 baseColor, float lobeYaw = 0.f) {
            Vec3 col = baseColor * (1.f - colorBlend) + Vec3{.44f, .42f, .25f} * colorBlend;
            if (protectedTrail && kind != SignKind::Blood) {
                col = col * .76f + Vec3{.68f, .55f, .26f} * .24f;
            }
            rx *= sizeScale;
            rz *= sizeScale;
            height *= sizeScale;
            constexpr int kSegs = 6;
            constexpr float kBaseY = .004f;
            const float midY = kBaseY + height * .64f;
            const float topY = kBaseY + height;
            const float cl = std::cos(lobeYaw), sl = std::sin(lobeYaw);
            auto norm3 = [](Vec3 v) {
                float len = std::sqrt(std::max(1e-12f, product(v, v)));
                return v * (1.f / len);
            };
            const Vec3 sunDir = norm3({-.45f, .85f, .25f});
            auto shade = [&](Vec3 nLocal, float ambient, float sunGain) {
                Vec3 nRot{cl * nLocal.x + sl * nLocal.z, nLocal.y, -sl * nLocal.x + cl * nLocal.z};
                Vec3 nWorld{c * nRot.x + s * nRot.z, nRot.y, -s * nRot.x + c * nRot.z};
                float ndl = std::max(0.f, product(norm3(nWorld), sunDir));
                return col * (ambient + sunGain * ndl);
            };
            auto pt = [&](float lx, float lz, float yBias, Vec3 vCol) {
                float ox = dx + cl * lx + sl * lz;
                float oz = dz - sl * lx + cl * lz;
                return worldVert(ox, oz, yBias, vCol);
            };
            iron::WorldVertex baseRing[kSegs];
            iron::WorldVertex midRing[kSegs];
            for (int i = 0; i < kSegs; ++i) {
                float a = i * 2.f * iron::pi / float(kSegs);
                float ca = std::cos(a), sa = std::sin(a);
                // Grounded AO at base skirt (~0.62) and sunlit mid flank
                Vec3 baseCol = shade(norm3({ca, .28f, sa}), .55f, .14f);
                Vec3 midCol  = shade(norm3({ca * .78f, .62f, sa * .78f}), .78f, .28f);
                baseRing[i] = pt(rx * ca, rz * sa, kBaseY, baseCol);
                midRing[i]  = pt(rx * .72f * ca, rz * .72f * sa, midY, midCol);
            }
            // Sunlit crown apex (~1.12)
            iron::WorldVertex apex = pt(0.f, 0.f, topY, shade({0.f, 1.f, 0.f}, 1.03f, .10f));
            for (int i = 0; i < kSegs; ++i) {
                int j = (i + 1) % kSegs;
                m.insert(m.end(), {baseRing[i], midRing[i], baseRing[j],
                                   baseRing[j], midRing[i], midRing[j],
                                   apex, midRing[j], midRing[i]});
            }
        };
        Vec3 soil{.18f, .14f, .085f};
        switch (kind) {
            case SignKind::Blood: {
                constexpr float kBloodBoost = 1.18f;
                switch (sign.bloodKind) {
                    case BloodKind::HeavyArterial:
                        disc(.07f, 0.f, .092f * kBloodBoost, .128f * kBloodBoost, {.58f, .05f, .038f});
                        disc(-.05f, .11f, .048f * kBloodBoost, .042f * kBloodBoost, {.50f, .045f, .035f});
                        disc(.12f, -.08f, .034f * kBloodBoost, .038f * kBloodBoost, {.54f, .05f, .036f});
                        break;
                    case BloodKind::FrothyLung:
                        disc(.06f, 0.f, .072f * kBloodBoost, .095f * kBloodBoost, {.60f, .15f, .14f});
                        disc(-.03f, .08f, .038f * kBloodBoost, .032f * kBloodBoost, {.74f, .33f, .31f});
                        break;
                    case BloodKind::DarkVisceral:
                        disc(.05f, 0.f, .062f * kBloodBoost, .082f * kBloodBoost, {.26f, .045f, .032f});
                        disc(-.04f, .09f, .030f * kBloodBoost, .024f * kBloodBoost, {.21f, .038f, .028f});
                        break;
                    case BloodKind::LightFlesh:
                    default:
                        disc(.05f, 0.f, .046f * kBloodBoost, .062f * kBloodBoost, {.42f, .058f, .040f});
                        disc(-.03f, .08f, .024f * kBloodBoost, .020f * kBloodBoost, {.35f, .042f, .032f});
                        break;
                }
                break;
            }
            case SignKind::Droppings: {
                Vec3 fresh{.145f, .105f, .064f};
                if (sign.species == 5) {
                    // Brown Bear: 4 overlapping sculpted 3D lobes (4.8–6.8 cm tall)
                    mound(-.048f, -.020f, .072f, .058f, .068f, fresh * .88f, .25f);
                    mound(.044f,  .028f,  .066f, .054f, .060f, fresh * .96f, -.35f);
                    mound(.008f,  -.068f, .056f, .048f, .054f, fresh * .84f, .15f);
                    mound(-.018f, .054f,  .050f, .044f, .048f, fresh * .92f, -.20f);
                } else if (sign.species == 4) {
                    // Red Fox: 3 elongated twisted/tapered canine scat segments (2.4–3.2 cm tall)
                    mound(-.014f, -.026f, .018f, .042f, .032f, fresh * .95f, .22f);
                    mound(.010f,  .022f,  .016f, .036f, .028f, fresh * 1.05f, -.28f);
                    mound(.020f,  .058f,  .011f, .022f, .024f, fresh * .90f, -.42f);
                } else if (sign.species == 2) {
                    // Boar: 4 chunky dark sculpted lobes (3.6–4.8 cm tall)
                    mound(-.034f, -.018f, .048f, .040f, .048f, fresh, .20f);
                    mound(.030f,  .022f,  .044f, .038f, .044f, fresh * 1.08f, -.30f);
                    mound(.006f,  -.054f, .038f, .032f, .040f, fresh * .92f, .40f);
                    mound(-.024f, .042f,  .034f, .030f, .036f, fresh * .95f, -.15f);
                } else if (sign.species == 3) {
                    // Rabbit: 7 small spherical pellets (1.8–2.2 cm tall)
                    constexpr float offs[7][3] = {
                        {-.028f, -.018f, .021f}, {.024f, -.026f, .019f}, {0.f, .006f, .022f},
                        {-.022f,  .028f, .018f}, {.030f,  .018f, .020f}, {.008f, -.042f, .019f},
                        {-.004f,  .040f, .018f}
                    };
                    for (int i = 0; i < 7; ++i) {
                        float r = .014f + (i % 2) * .002f;
                        mound(offs[i][0], offs[i][1], r, r * 1.08f, offs[i][2],
                              fresh * (.92f + .04f * float(i % 3)), float(i) * .7f);
                    }
                } else {
                    // Stag / Doe: 7 rounded oval pellets (2.2–3.0 cm tall)
                    const float spMul = (sign.species == 0) ? 1.08f : .95f;
                    constexpr float offs[7][4] = {
                        {-.034f, -.022f, .028f,  .35f}, {.028f, -.032f, .025f, -.45f},
                        { .002f,  .008f, .028f,  .15f}, {-.028f,  .036f, .024f, -.25f},
                        { .038f,  .022f, .026f,  .55f}, { .010f, -.054f, .023f, -.60f},
                        {-.006f,  .052f, .023f,  .40f}
                    };
                    for (int i = 0; i < 7; ++i) {
                        float rx = .018f * spMul;
                        float rz = .024f * spMul;
                        float h  = std::clamp(offs[i][2] * spMul, .022f, .030f);
                        mound(offs[i][0] * spMul, offs[i][1] * spMul, rx, rz, h,
                              fresh * (.92f + .04f * float(i % 3)), offs[i][3]);
                    }
                }
                break;
            }
            case SignKind::BrokenTwig: {
                Vec3 paleWood{.62f, .51f, .33f};
                Vec3 bark{.26f, .19f, .11f};
                // Snapped pale interior branch + angled splinter
                strip(-.14f, -.04f, .04f, .02f, .015f, bark, .042f);
                strip(.03f, .015f, .16f, -.07f, .013f, paleWood, .044f);
                strip(-.04f, .08f, .07f, .12f, .010f, paleWood * .90f, .042f);
                break;
            }
            case SignKind::Bed: {
                float sc = std::clamp(sign.scale, .35f, 1.4f);
                // Flattened oval grass/straw bedding mat
                disc(0.f, 0.f, .34f * sc, .48f * sc, {.35f, .33f, .19f}, .028f);
                disc(.02f, .02f, .22f * sc, .32f * sc, {.25f, .24f, .15f}, .031f);
                break;
            }
            case SignKind::Footprint:
            default: {
                float sc = std::clamp(sign.scale, .8f, 1.3f);
                if (sign.species == 5) {
                    // Brown Bear: broad 5-toe plantigrade pad + fanned toes + distinct claw imprints (-Z forward)
                    disc(0.f, .030f * sc, .072f * sc, .056f * sc, soil);
                    constexpr float toeX[5] = {-.066f, -.034f, 0.f, .034f, .064f};
                    constexpr float toeZ[5] = {-.024f, -.044f, -.052f, -.045f, -.028f};
                    for (int t = 0; t < 5; ++t) {
                        disc(toeX[t] * sc, toeZ[t] * sc, .018f * sc, .022f * sc, soil);
                        disc(toeX[t] * sc, (toeZ[t] - .030f) * sc, .007f * sc, .012f * sc, soil * .85f);
                    }
                } else if (sign.species == 4) {
                    // Red Fox: narrow oval 4-toe canine pawprint (+18% scale for grass legibility)
                    float fsc = sc * 1.18f;
                    disc(0.f, .020f * fsc, .020f * fsc, .016f * fsc, soil);
                    disc(-.010f * fsc, -.024f * fsc, .009f * fsc, .014f * fsc, soil);
                    disc(.010f * fsc, -.024f * fsc, .009f * fsc, .014f * fsc, soil);
                    disc(-.023f * fsc, -.004f * fsc, .008f * fsc, .012f * fsc, soil);
                    disc(.023f * fsc, -.004f * fsc, .008f * fsc, .012f * fsc, soil);
                } else if (sign.species == 3) {
                    // Rabbit Y-shaped bounding track (+18% scale for grass legibility)
                    constexpr float rsc = 1.18f;
                    for (float side : {-1.f, 1.f})
                        disc(side * .055f * rsc, -.065f * rsc, .024f * rsc, .054f * rsc, soil);
                    disc(-.018f * rsc, .045f * rsc, .018f * rsc, .025f * rsc, soil);
                    disc(.018f * rsc, .105f * rsc, .018f * rsc, .025f * rsc, soil);
                } else if (sign.species == 2) {
                    // Boar: wider splayed cloven hooves + distinct outer dewclaws behind (+Z)
                    for (float side : {-1.f, 1.f}) {
                        disc(side * .036f * sc, -.01f, .028f * sc, .052f * sc, soil);
                        disc(side * .062f * sc, .062f * sc, .016f * sc, .018f * sc, soil);
                    }
                } else {
                    // Stag / Doe: pointed cloven deer hooves facing -Z (+18% boost on smaller Doe prints)
                    float sz = (sign.species == 0 ? 1.12f : 1.09f) * sc;
                    for (float side : {-1.f, 1.f}) {
                        disc(side * .028f * sz, .008f, .023f * sz, .064f * sz, soil);
                        disc(side * .016f * sz, -.052f * sz, .013f * sz, .026f * sz, soil);
                        if (sign.species == 0 || sign.scale > 1.05f)
                            disc(side * .030f * sz, .085f * sz, .012f * sz, .015f * sz, soil);
                    }
                }
                break;
            }
        }
    }
    if (!m.empty()) {
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(-2.f, -4.f);
        auto mesh = renderer.upload(m);
        renderer.draw(mesh, frame);
        renderer.release(mesh);
        glPolygonOffset(0.f, 0.f);
        glDisable(GL_POLYGON_OFFSET_FILL);
    }
}
} // namespace reserve
