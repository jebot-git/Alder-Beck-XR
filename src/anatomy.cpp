#include "anatomy.hpp"
#include "math.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace reserve {
namespace {

constexpr int RegionHead = 0;
constexpr int RegionThorax = 1;
constexpr int RegionAbdomen = 2;

float dot3(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross3(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
Vec3 safeUnit(Vec3 v, Vec3 fallback) {
    float l = iron::length(v);
    return l > 1e-6f ? v * (1.f / l) : fallback;
}

// Map a point from posed animal-local space back to region rest space.
Vec3 toRestPoint(const RigidFrame& rest, const RigidFrame& posed, Vec3 p) {
    Vec3 d = p - posed.origin;
    float lx = dot3(d, posed.x);
    float ly = dot3(d, posed.y);
    float lz = dot3(d, posed.z);
    return rest.origin + rest.x * lx + rest.y * ly + rest.z * lz;
}

Vec3 toRestDir(const RigidFrame& rest, const RigidFrame& posed, Vec3 dir) {
    float lx = dot3(dir, posed.x);
    float ly = dot3(dir, posed.y);
    float lz = dot3(dir, posed.z);
    return safeUnit(rest.x * lx + rest.y * ly + rest.z * lz, dir);
}

enum class ShapeKind : std::uint8_t { Ellipsoid, Capsule };

struct Volume {
    Organ organ;
    int region;
    ShapeKind kind;
    Vec3 a; // center (ellipsoid) or p0 (capsule)
    Vec3 b; // radii (ellipsoid) or p1 (capsule)
    float radius; // capsule radius
};

bool intersectEllipsoid(Vec3 o, Vec3 d, Vec3 center, Vec3 r, float maxS, float& s0, float& s1) {
    Vec3 q{(o.x - center.x) / r.x, (o.y - center.y) / r.y, (o.z - center.z) / r.z};
    Vec3 v{d.x / r.x, d.y / r.y, d.z / r.z};
    float A = dot3(v, v);
    if (A < 1e-10f) return false;
    float B = dot3(q, v);
    float C = dot3(q, q) - 1.f;
    float disc = B * B - A * C;
    if (disc < 0.f) return false;
    float root = std::sqrt(disc);
    float t0 = (-B - root) / A;
    float t1 = (-B + root) / A;
    if (t1 < 0.f || t0 > maxS) return false;
    s0 = std::max(0.f, t0);
    s1 = std::min(maxS, t1);
    return s1 > s0;
}

bool intersectSphere(Vec3 o, Vec3 d, Vec3 c, float r, float& t0, float& t1) {
    Vec3 q = o - c;
    float B = dot3(q, d);
    float C = dot3(q, q) - r * r;
    float disc = B * B - C;
    if (disc < 0.f) return false;
    float root = std::sqrt(disc);
    t0 = -B - root;
    t1 = -B + root;
    return true;
}

bool intersectCapsule(Vec3 o, Vec3 d, Vec3 p0, Vec3 p1, float r, float maxS, float& s0, float& s1) {
    Vec3 ba = p1 - p0;
    float baba = dot3(ba, ba);
    if (baba < 1e-8f) {
        float t0, t1;
        if (!intersectSphere(o, d, p0, r, t0, t1)) return false;
        if (t1 < 0.f || t0 > maxS) return false;
        s0 = std::max(0.f, t0);
        s1 = std::min(maxS, t1);
        return s1 > s0;
    }
    float best0 = std::numeric_limits<float>::infinity();
    float best1 = -std::numeric_limits<float>::infinity();
    auto include = [&](float t0, float t1) {
        best0 = std::min(best0, t0);
        best1 = std::max(best1, t1);
    };

    // Infinite cylinder clipped to segment slab [0, baba]
    Vec3 oa = o - p0;
    float bard = dot3(ba, d);
    float baoa = dot3(ba, oa);
    float A = baba - bard * bard;
    float B = baba * dot3(oa, d) - baoa * bard;
    float C = baba * dot3(oa, oa) - baoa * baoa - r * r * baba;
    if (A > 1e-9f) {
        float disc = B * B - A * C;
        if (disc >= 0.f) {
            float root = std::sqrt(disc);
            float t0 = (-B - root) / A;
            float t1 = (-B + root) / A;
            float y0 = baoa + t0 * bard;
            float y1 = baoa + t1 * bard;
            // Clip cylinder interval to [0, baba]
            if (std::abs(bard) > 1e-8f) {
                float ta = -baoa / bard;
                float tb = (baba - baoa) / bard;
                if (ta > tb) std::swap(ta, tb);
                float c0 = std::max(t0, ta);
                float c1 = std::min(t1, tb);
                if (c1 > c0) include(c0, c1);
            } else if (y0 >= 0.f && y0 <= baba && y1 >= 0.f && y1 <= baba) {
                include(t0, t1);
            }
        }
    }
    // End-cap spheres
    float ct0, ct1;
    if (intersectSphere(o, d, p0, r, ct0, ct1)) include(ct0, ct1);
    if (intersectSphere(o, d, p1, r, ct0, ct1)) include(ct0, ct1);

    if (best1 < 0.f || best0 > maxS || best1 <= best0) return false;
    s0 = std::max(0.f, best0);
    s1 = std::min(maxS, best1);
    return s1 > s0;
}

// Species anatomical layouts calibrated directly against assets/animals/*.md3
// rest frame (idle0) bounds in XR64 coords (+X right, +Y up, -Z forward).
const std::vector<Volume>& speciesVolumes(int species) {
    static const std::vector<Volume> stag = {
        // Head (X[-0.13,+0.13], Y[1.10,1.32], Z[-0.79,-0.33])
        {Organ::Brain, RegionHead, ShapeKind::Ellipsoid, {0.f, 1.23f, -0.47f}, {0.055f, 0.055f, 0.075f}, 0.f},
        {Organ::SkullBone, RegionHead, ShapeKind::Ellipsoid, {0.f, 1.22f, -0.49f}, {0.078f, 0.078f, 0.115f}, 0.f},
        {Organ::Spine, RegionHead, ShapeKind::Capsule, {0.f, 1.18f, -0.40f}, {0.f, 0.98f, -0.18f}, 0.046f},
        // Thorax (Z[-0.35,+0.25], Y[0.54,1.04], X[-0.21,+0.21])
        {Organ::Spine, RegionThorax, ShapeKind::Capsule, {0.f, 0.96f, -0.18f}, {0.f, 0.97f, 0.40f}, 0.048f},
        {Organ::Heart, RegionThorax, ShapeKind::Ellipsoid, {0.f, 0.68f, -0.10f}, {0.088f, 0.098f, 0.108f}, 0.f},
        {Organ::LeftLung, RegionThorax, ShapeKind::Ellipsoid, {-0.085f, 0.80f, -0.02f}, {0.088f, 0.132f, 0.215f}, 0.f},
        {Organ::RightLung, RegionThorax, ShapeKind::Ellipsoid, {0.085f, 0.80f, -0.02f}, {0.088f, 0.132f, 0.215f}, 0.f},
        {Organ::ShoulderBone, RegionThorax, ShapeKind::Ellipsoid, {-0.155f, 0.76f, -0.18f}, {0.032f, 0.135f, 0.072f}, 0.f},
        {Organ::ShoulderBone, RegionThorax, ShapeKind::Ellipsoid, {0.155f, 0.76f, -0.18f}, {0.032f, 0.135f, 0.072f}, 0.f},
        {Organ::LimbBone, RegionThorax, ShapeKind::Capsule, {-0.11f, 0.06f, -0.12f}, {-0.12f, 0.58f, -0.12f}, 0.046f},
        {Organ::LimbBone, RegionThorax, ShapeKind::Capsule, {0.11f, 0.06f, -0.12f}, {0.12f, 0.58f, -0.12f}, 0.046f},
        // Abdomen (Z[+0.15,+0.75], Y[0.52,1.02])
        {Organ::Liver, RegionAbdomen, ShapeKind::Ellipsoid, {0.042f, 0.78f, 0.21f}, {0.112f, 0.112f, 0.112f}, 0.f},
        {Organ::Gut, RegionAbdomen, ShapeKind::Ellipsoid, {0.f, 0.72f, 0.40f}, {0.148f, 0.150f, 0.185f}, 0.f},
        {Organ::PelvisBone, RegionAbdomen, ShapeKind::Ellipsoid, {0.f, 0.82f, 0.60f}, {0.142f, 0.118f, 0.110f}, 0.f},
        {Organ::LimbBone, RegionAbdomen, ShapeKind::Capsule, {-0.12f, 0.06f, 0.60f}, {-0.13f, 0.66f, 0.60f}, 0.048f},
        {Organ::LimbBone, RegionAbdomen, ShapeKind::Capsule, {0.12f, 0.06f, 0.60f}, {0.13f, 0.66f, 0.60f}, 0.048f},
    };
    static const std::vector<Volume> doe = {
        // Head (X[-0.12,+0.12], Y[1.04,1.34], Z[-0.73,-0.40])
        {Organ::Brain, RegionHead, ShapeKind::Ellipsoid, {0.f, 1.18f, -0.46f}, {0.048f, 0.048f, 0.066f}, 0.f},
        {Organ::SkullBone, RegionHead, ShapeKind::Ellipsoid, {0.f, 1.17f, -0.48f}, {0.068f, 0.068f, 0.098f}, 0.f},
        {Organ::Spine, RegionHead, ShapeKind::Capsule, {0.f, 1.13f, -0.40f}, {0.f, 0.90f, -0.14f}, 0.042f},
        // Thorax
        {Organ::Spine, RegionThorax, ShapeKind::Capsule, {0.f, 0.90f, -0.14f}, {0.f, 0.92f, 0.40f}, 0.044f},
        {Organ::Heart, RegionThorax, ShapeKind::Ellipsoid, {0.f, 0.67f, -0.08f}, {0.074f, 0.084f, 0.094f}, 0.f},
        {Organ::LeftLung, RegionThorax, ShapeKind::Ellipsoid, {-0.072f, 0.77f, 0.01f}, {0.076f, 0.118f, 0.188f}, 0.f},
        {Organ::RightLung, RegionThorax, ShapeKind::Ellipsoid, {0.072f, 0.77f, 0.01f}, {0.076f, 0.118f, 0.188f}, 0.f},
        {Organ::ShoulderBone, RegionThorax, ShapeKind::Ellipsoid, {-0.132f, 0.73f, -0.14f}, {0.028f, 0.118f, 0.065f}, 0.f},
        {Organ::ShoulderBone, RegionThorax, ShapeKind::Ellipsoid, {0.132f, 0.73f, -0.14f}, {0.028f, 0.118f, 0.065f}, 0.f},
        {Organ::LimbBone, RegionThorax, ShapeKind::Capsule, {-0.095f, 0.05f, -0.06f}, {-0.10f, 0.58f, -0.07f}, 0.042f},
        {Organ::LimbBone, RegionThorax, ShapeKind::Capsule, {0.095f, 0.05f, -0.06f}, {0.10f, 0.58f, -0.07f}, 0.042f},
        // Abdomen
        {Organ::Liver, RegionAbdomen, ShapeKind::Ellipsoid, {0.036f, 0.76f, 0.22f}, {0.096f, 0.096f, 0.096f}, 0.f},
        {Organ::Gut, RegionAbdomen, ShapeKind::Ellipsoid, {0.f, 0.70f, 0.40f}, {0.126f, 0.136f, 0.168f}, 0.f},
        {Organ::PelvisBone, RegionAbdomen, ShapeKind::Ellipsoid, {0.f, 0.80f, 0.58f}, {0.120f, 0.102f, 0.096f}, 0.f},
        {Organ::LimbBone, RegionAbdomen, ShapeKind::Capsule, {-0.105f, 0.05f, 0.54f}, {-0.11f, 0.64f, 0.54f}, 0.042f},
        {Organ::LimbBone, RegionAbdomen, ShapeKind::Capsule, {0.105f, 0.05f, 0.54f}, {0.11f, 0.64f, 0.54f}, 0.042f},
    };
    static const std::vector<Volume> boar = {
        // Head (X[-0.21,+0.21], Y[0.28,0.72], Z[-0.67,-0.33])
        {Organ::Brain, RegionHead, ShapeKind::Ellipsoid, {0.f, 0.56f, -0.44f}, {0.050f, 0.050f, 0.068f}, 0.f},
        {Organ::SkullBone, RegionHead, ShapeKind::Ellipsoid, {0.f, 0.52f, -0.47f}, {0.088f, 0.088f, 0.132f}, 0.f},
        {Organ::Spine, RegionHead, ShapeKind::Capsule, {0.f, 0.58f, -0.36f}, {0.f, 0.69f, -0.08f}, 0.048f},
        // Thorax (thick shoulder shield + compact chest)
        {Organ::Spine, RegionThorax, ShapeKind::Capsule, {0.f, 0.69f, -0.08f}, {0.f, 0.70f, 0.38f}, 0.050f},
        {Organ::Heart, RegionThorax, ShapeKind::Ellipsoid, {0.f, 0.42f, -0.14f}, {0.078f, 0.086f, 0.096f}, 0.f},
        {Organ::LeftLung, RegionThorax, ShapeKind::Ellipsoid, {-0.086f, 0.53f, -0.04f}, {0.086f, 0.116f, 0.178f}, 0.f},
        {Organ::RightLung, RegionThorax, ShapeKind::Ellipsoid, {0.086f, 0.53f, -0.04f}, {0.086f, 0.116f, 0.178f}, 0.f},
        {Organ::ShoulderBone, RegionThorax, ShapeKind::Ellipsoid, {-0.172f, 0.48f, -0.15f}, {0.042f, 0.145f, 0.095f}, 0.f},
        {Organ::ShoulderBone, RegionThorax, ShapeKind::Ellipsoid, {0.172f, 0.48f, -0.15f}, {0.042f, 0.145f, 0.095f}, 0.f},
        {Organ::LimbBone, RegionThorax, ShapeKind::Capsule, {-0.14f, 0.04f, -0.04f}, {-0.15f, 0.34f, -0.05f}, 0.046f},
        {Organ::LimbBone, RegionThorax, ShapeKind::Capsule, {0.14f, 0.04f, -0.04f}, {0.15f, 0.34f, -0.05f}, 0.046f},
        // Abdomen
        {Organ::Liver, RegionAbdomen, ShapeKind::Ellipsoid, {0.046f, 0.50f, 0.16f}, {0.102f, 0.102f, 0.102f}, 0.f},
        {Organ::Gut, RegionAbdomen, ShapeKind::Ellipsoid, {0.f, 0.47f, 0.34f}, {0.152f, 0.142f, 0.172f}, 0.f},
        {Organ::PelvisBone, RegionAbdomen, ShapeKind::Ellipsoid, {0.f, 0.54f, 0.52f}, {0.142f, 0.112f, 0.102f}, 0.f},
        {Organ::LimbBone, RegionAbdomen, ShapeKind::Capsule, {-0.14f, 0.04f, 0.46f}, {-0.15f, 0.38f, 0.46f}, 0.046f},
        {Organ::LimbBone, RegionAbdomen, ShapeKind::Capsule, {0.14f, 0.04f, 0.46f}, {0.15f, 0.38f, 0.46f}, 0.046f},
    };
    static const std::vector<Volume> rabbit = {
        // Head (X[-0.06,+0.06], Y[0.12,0.25], Z[-0.14,-0.04])
        {Organ::Brain, RegionHead, ShapeKind::Ellipsoid, {0.f, 0.205f, -0.085f}, {0.022f, 0.020f, 0.028f}, 0.f},
        {Organ::SkullBone, RegionHead, ShapeKind::Ellipsoid, {0.f, 0.202f, -0.088f}, {0.028f, 0.026f, 0.036f}, 0.f},
        {Organ::Spine, RegionHead, ShapeKind::Capsule, {0.f, 0.185f, -0.055f}, {0.f, 0.145f, 0.085f}, 0.016f},
        // Thorax
        {Organ::Heart, RegionThorax, ShapeKind::Ellipsoid, {0.f, 0.115f, -0.030f}, {0.022f, 0.024f, 0.026f}, 0.f},
        {Organ::LeftLung, RegionThorax, ShapeKind::Ellipsoid, {-0.024f, 0.135f, -0.010f}, {0.024f, 0.032f, 0.042f}, 0.f},
        {Organ::RightLung, RegionThorax, ShapeKind::Ellipsoid, {0.024f, 0.135f, -0.010f}, {0.024f, 0.032f, 0.042f}, 0.f},
        {Organ::ShoulderBone, RegionThorax, ShapeKind::Ellipsoid, {-0.040f, 0.105f, -0.025f}, {0.015f, 0.036f, 0.024f}, 0.f},
        {Organ::ShoulderBone, RegionThorax, ShapeKind::Ellipsoid, {0.040f, 0.105f, -0.025f}, {0.015f, 0.036f, 0.024f}, 0.f},
        // Abdomen
        {Organ::Liver, RegionAbdomen, ShapeKind::Ellipsoid, {0.012f, 0.115f, 0.032f}, {0.026f, 0.026f, 0.028f}, 0.f},
        {Organ::Gut, RegionAbdomen, ShapeKind::Ellipsoid, {0.f, 0.095f, 0.075f}, {0.044f, 0.042f, 0.050f}, 0.f},
        {Organ::PelvisBone, RegionAbdomen, ShapeKind::Ellipsoid, {0.f, 0.095f, 0.115f}, {0.040f, 0.035f, 0.032f}, 0.f},
        {Organ::LimbBone, RegionAbdomen, ShapeKind::Capsule, {-0.044f, 0.020f, 0.095f}, {-0.046f, 0.090f, 0.095f}, 0.016f},
        {Organ::LimbBone, RegionAbdomen, ShapeKind::Capsule, {0.044f, 0.020f, 0.095f}, {0.046f, 0.090f, 0.095f}, 0.016f},
    };
    static const std::vector<Volume> fox = {
        // Calibrated to assets/animals/fox.md3 idle0 bounds:
        // X[-0.13,+0.11], Y[0.00,0.57], Z[-0.53,+0.53] (body Z[-0.53,+0.18], brush tail Z[+0.18,+0.53])
        // Head (Z[-0.53,-0.30], Y[0.32,0.46])
        {Organ::Brain, RegionHead, ShapeKind::Ellipsoid, {0.f, 0.405f, -0.375f}, {0.032f, 0.030f, 0.044f}, 0.f},
        {Organ::SkullBone, RegionHead, ShapeKind::Ellipsoid, {0.f, 0.400f, -0.385f}, {0.044f, 0.040f, 0.062f}, 0.f},
        {Organ::Spine, RegionHead, ShapeKind::Capsule, {0.f, 0.375f, -0.330f}, {0.f, 0.335f, -0.180f}, 0.024f},
        // Thorax (Z[-0.28,-0.02], Y[0.18,0.38])
        {Organ::Spine, RegionThorax, ShapeKind::Capsule, {0.f, 0.335f, -0.180f}, {0.f, 0.335f, 0.120f}, 0.024f},
        {Organ::Heart, RegionThorax, ShapeKind::Ellipsoid, {0.f, 0.250f, -0.175f}, {0.036f, 0.040f, 0.046f}, 0.f},
        {Organ::LeftLung, RegionThorax, ShapeKind::Ellipsoid, {-0.038f, 0.285f, -0.115f}, {0.038f, 0.052f, 0.088f}, 0.f},
        {Organ::RightLung, RegionThorax, ShapeKind::Ellipsoid, {0.038f, 0.285f, -0.115f}, {0.038f, 0.052f, 0.088f}, 0.f},
        {Organ::ShoulderBone, RegionThorax, ShapeKind::Ellipsoid, {-0.064f, 0.270f, -0.220f}, {0.016f, 0.058f, 0.034f}, 0.f},
        {Organ::ShoulderBone, RegionThorax, ShapeKind::Ellipsoid, {0.064f, 0.270f, -0.220f}, {0.016f, 0.058f, 0.034f}, 0.f},
        {Organ::LimbBone, RegionThorax, ShapeKind::Capsule, {-0.056f, 0.025f, -0.245f}, {-0.056f, 0.220f, -0.235f}, 0.020f},
        {Organ::LimbBone, RegionThorax, ShapeKind::Capsule, {0.056f, 0.025f, -0.245f}, {0.056f, 0.220f, -0.235f}, 0.020f},
        // Abdomen (Z[-0.04,+0.18], Y[0.17,0.38])
        {Organ::Liver, RegionAbdomen, ShapeKind::Ellipsoid, {0.020f, 0.275f, -0.015f}, {0.044f, 0.044f, 0.046f}, 0.f},
        {Organ::Gut, RegionAbdomen, ShapeKind::Ellipsoid, {0.f, 0.255f, 0.055f}, {0.064f, 0.062f, 0.082f}, 0.f},
        {Organ::PelvisBone, RegionAbdomen, ShapeKind::Ellipsoid, {0.f, 0.285f, 0.135f}, {0.062f, 0.050f, 0.046f}, 0.f},
        {Organ::LimbBone, RegionAbdomen, ShapeKind::Capsule, {-0.058f, 0.025f, 0.115f}, {-0.060f, 0.235f, 0.115f}, 0.022f},
        {Organ::LimbBone, RegionAbdomen, ShapeKind::Capsule, {0.058f, 0.025f, 0.115f}, {0.060f, 0.235f, 0.115f}, 0.022f},
    };
    static const std::vector<Volume> bear = {
        // Calibrated to assets/animals/bear.md3 idle0 bounds:
        // X[-0.39,+0.39], Y[0.00,1.215], Z[-0.98,+0.98] (~300 kg apex predator with heavy skull & shoulder shields)
        // Head (Z[-0.98,-0.54], Y[0.75,1.21])
        {Organ::Brain, RegionHead, ShapeKind::Ellipsoid, {0.f, 0.99f, -0.69f}, {0.072f, 0.068f, 0.095f}, 0.f},
        {Organ::SkullBone, RegionHead, ShapeKind::Ellipsoid, {0.f, 0.96f, -0.73f}, {0.125f, 0.120f, 0.185f}, 0.f},
        {Organ::Spine, RegionHead, ShapeKind::Capsule, {0.f, 0.94f, -0.58f}, {0.f, 0.98f, -0.26f}, 0.068f},
        // Thorax (deep chest, thick shoulder muscle & heavy bone shield)
        {Organ::Spine, RegionThorax, ShapeKind::Capsule, {0.f, 0.98f, -0.26f}, {0.f, 0.96f, 0.56f}, 0.070f},
        {Organ::Heart, RegionThorax, ShapeKind::Ellipsoid, {0.f, 0.66f, -0.26f}, {0.115f, 0.125f, 0.140f}, 0.f},
        {Organ::LeftLung, RegionThorax, ShapeKind::Ellipsoid, {-0.125f, 0.80f, -0.12f}, {0.125f, 0.175f, 0.295f}, 0.f},
        {Organ::RightLung, RegionThorax, ShapeKind::Ellipsoid, {0.125f, 0.80f, -0.12f}, {0.125f, 0.175f, 0.295f}, 0.f},
        {Organ::ShoulderBone, RegionThorax, ShapeKind::Ellipsoid, {-0.265f, 0.74f, -0.32f}, {0.046f, 0.215f, 0.140f}, 0.f},
        {Organ::ShoulderBone, RegionThorax, ShapeKind::Ellipsoid, {0.265f, 0.74f, -0.32f}, {0.046f, 0.215f, 0.140f}, 0.f},
        {Organ::LimbBone, RegionThorax, ShapeKind::Capsule, {-0.225f, 0.08f, -0.30f}, {-0.245f, 0.54f, -0.30f}, 0.074f},
        {Organ::LimbBone, RegionThorax, ShapeKind::Capsule, {0.225f, 0.08f, -0.30f}, {0.245f, 0.54f, -0.30f}, 0.074f},
        // Abdomen
        {Organ::Liver, RegionAbdomen, ShapeKind::Ellipsoid, {0.070f, 0.76f, 0.24f}, {0.145f, 0.145f, 0.150f}, 0.f},
        {Organ::Gut, RegionAbdomen, ShapeKind::Ellipsoid, {0.f, 0.70f, 0.48f}, {0.225f, 0.210f, 0.265f}, 0.f},
        {Organ::PelvisBone, RegionAbdomen, ShapeKind::Ellipsoid, {0.f, 0.78f, 0.74f}, {0.215f, 0.170f, 0.155f}, 0.f},
        {Organ::LimbBone, RegionAbdomen, ShapeKind::Capsule, {-0.235f, 0.08f, 0.64f}, {-0.255f, 0.58f, 0.64f}, 0.078f},
        {Organ::LimbBone, RegionAbdomen, ShapeKind::Capsule, {0.235f, 0.08f, 0.64f}, {0.255f, 0.58f, 0.64f}, 0.078f},
    };
    switch (species) {
        case 0: return stag;
        case 1: return doe;
        case 2: return boar;
        case 4: return fox;
        case 5: return bear;
        default: return rabbit;
    }
}

float tissueMultiplier(int species, Organ organ) {
    bool rabbit = (species == 3);
    bool fox = (species == 4);
    bool boar = (species == 2);
    bool bear = (species == 5);
    switch (organ) {
        case Organ::SkullBone:    return rabbit ? 1.4f : (fox ? 1.8f : (bear ? 5.4f : (boar ? 4.6f : 3.4f)));
        case Organ::ShoulderBone: return rabbit ? 1.3f : (fox ? 1.6f : (bear ? 5.0f : (boar ? 4.2f : 3.0f)));
        case Organ::PelvisBone:   return rabbit ? 1.3f : (fox ? 1.6f : (bear ? 4.4f : (boar ? 3.5f : 2.8f)));
        case Organ::LimbBone:     return rabbit ? 1.2f : (fox ? 1.5f : (bear ? 3.8f : (boar ? 3.0f : 2.5f)));
        case Organ::Spine:        return rabbit ? 1.3f : (fox ? 1.7f : (bear ? 3.5f : 2.6f));
        default:                  return 1.0f;
    }
}

int organSeverity(Organ o) {
    switch (o) {
        case Organ::Brain:        return 11;
        case Organ::Spine:        return 10;
        case Organ::Heart:        return 9;
        case Organ::LeftLung:
        case Organ::RightLung:    return 8;
        case Organ::Liver:        return 7;
        case Organ::Gut:          return 6;
        case Organ::SkullBone:    return 5;
        case Organ::ShoulderBone: return 4;
        case Organ::PelvisBone:   return 3;
        case Organ::LimbBone:     return 2;
        case Organ::Flesh:        return 1;
        default:                  return 0;
    }
}

RigidFrame translateFrame(const RigidFrame& f, Vec3 delta) {
    RigidFrame out = f;
    out.origin = f.origin + delta;
    return out;
}

RigidFrame rollFrameZ(const RigidFrame& f, float angleRad, Vec3 pivot) {
    float c = std::cos(angleRad), s = std::sin(angleRad);
    auto rot = [&](Vec3 v) -> Vec3 { return {v.x * c - v.y * s, v.x * s + v.y * c, v.z}; };
    RigidFrame out;
    out.origin = pivot + rot(f.origin - pivot);
    out.x = rot(f.x);
    out.y = rot(f.y);
    out.z = rot(f.z);
    return out;
}

} // namespace

RigidFrame makeFrame(Vec3 origin, Vec3 forwardPt, Vec3 sidePt) {
    RigidFrame f;
    f.origin = origin;
    f.z = safeUnit(origin - forwardPt, {0, 0, 1}); // +Z points rearwards (away from forwardPt)
    Vec3 rawX = sidePt - origin;
    Vec3 projX = rawX - f.z * dot3(rawX, f.z);
    f.x = safeUnit(projX, {1, 0, 0});
    f.y = safeUnit(cross3(f.z, f.x), {0, 1, 0});
    f.x = safeUnit(cross3(f.y, f.z), {1, 0, 0});
    return f;
}

AnatomyPose fallbackAnatomyPose(int species, int state, float time) {
    AnatomyPose pose;
    pose.valid = true;
    // Rest origins per region roughly centered on each species' Head, Thorax, Abdomen.
    static constexpr std::array<std::array<Vec3, 3>, 6> centers{{
        {{{0, 1.22f, -0.50f}, {0, 0.78f, -0.05f}, {0, 0.76f, 0.42f}}}, // 0: stag
        {{{0, 1.17f, -0.48f}, {0, 0.76f, -0.02f}, {0, 0.74f, 0.40f}}}, // 1: doe
        {{{0, 0.54f, -0.45f}, {0, 0.50f, -0.08f}, {0, 0.50f, 0.34f}}}, // 2: boar
        {{{0, 0.20f, -0.09f}, {0, 0.13f, -0.01f}, {0, 0.10f, 0.08f}}}, // 3: rabbit
        {{{0, 0.40f, -0.38f}, {0, 0.28f, -0.13f}, {0, 0.27f, 0.07f}}}, // 4: fox
        {{{0, 0.96f, -0.72f}, {0, 0.78f, -0.18f}, {0, 0.74f, 0.48f}}}, // 5: bear
    }};
    const int sp = std::clamp(species, 0, 5);
    const auto& c = centers[sp];
    for (int r = 0; r < 3; ++r) {
        pose.rest[r].origin = c[r];
        pose.posed[r] = pose.rest[r];
    }
    // State mapping: 0=Idle,1=Walk,2=Run,3=Feed,4=Drink,5=Rest,6=Alert,7=Hurt,8=Fall
    if (state == 3 || state == 4) { // Feed / Drink: lower head toward ground
        static constexpr float drops[6] = {-0.82f, -0.78f, -0.20f, -0.05f, -0.24f, -0.48f};
        static constexpr float fwds[6]  = {-0.10f, -0.10f, -0.03f, -0.03f, -0.04f, -0.06f};
        pose.posed[RegionHead] = translateFrame(pose.rest[RegionHead], {0, drops[sp], fwds[sp]});
    } else if (state == 5) { // Rest: drop body into bed
        static constexpr float drops[6] = {-0.34f, -0.32f, -0.26f, -0.04f, -0.14f, -0.28f};
        for (int r = 0; r < 3; ++r)
            pose.posed[r] = translateFrame(pose.rest[r], {0, drops[sp], 0});
    } else if (state == 8) { // Fall: roll onto side
        float u = std::clamp(time * 8.f / 7.f, 0.f, 1.f);
        float angle = 1.48f * u * u * (3.f - 2.f * u);
        static constexpr float pivots[6] = {0.32f, 0.32f, 0.32f, 0.08f, 0.15f, 0.44f};
        for (int r = 0; r < 3; ++r)
            pose.posed[r] = rollFrameZ(pose.rest[r], angle, {0, pivots[sp], 0});
    }
    return pose;
}

float effectivePenetrationCm(float nominalPenCm, float currentSpeed, float muzzleSpeed) {
    if (muzzleSpeed <= 1.f || currentSpeed <= 1.f) return 0.f;
    float ratio = std::clamp(currentSpeed / muzzleSpeed, 0.f, 1.5f);
    // Penetration scales super-linearly with impact velocity (~v^1.5).
    return nominalPenCm * std::pow(ratio, 1.5f);
}

TerminalResult evaluateImpact(int species, const MeshHit& hit, const TerminalParams& params) {
    TerminalResult out;
    if (hit.antlerOnly) {
        out.hitBody = false;
        out.antlerOnly = true;
        out.primaryOrgan = Organ::Antler;
        return out;
    }

    out.hitBody = true;
    out.localExit = hit.localExit;
    out.primaryOrgan = Organ::Flesh;

    const float massKg = params.massGrams * 0.001f;
    out.impactEnergyJ = 0.5f * massKg * params.impactSpeed * params.impactSpeed;

    const AnatomyPose& pose = hit.pose.valid ? hit.pose : fallbackAnatomyPose(species, 0, 0.f);
    const auto& volumes = speciesVolumes(species);
    const float maxChordM = (species == 3) ? 0.45f : (species == 4) ? 0.90f : (species == 5) ? 2.3f : 2.1f;
    const float chordM = std::clamp(hit.bodyChordM, 0.03f, maxChordM);

    // Precompute ray in each region's rest space.
    std::array<Vec3, 3> rOrig{}, rDir{};
    for (int r = 0; r < 3; ++r) {
        rOrig[r] = toRestPoint(pose.rest[r], pose.posed[r], hit.localEntry);
        rDir[r] = toRestDir(pose.rest[r], pose.posed[r], hit.localDir);
    }

    struct RawHit {
        Organ organ;
        float s0Cm;
        float s1Cm;
    };
    std::array<RawHit, 20> raw{};
    int rawCount = 0;

    for (const auto& vol : volumes) {
        float s0 = 0.f, s1 = 0.f;
        bool ok = false;
        if (vol.kind == ShapeKind::Ellipsoid) {
            ok = intersectEllipsoid(rOrig[vol.region], rDir[vol.region], vol.a, vol.b, chordM, s0, s1);
        } else {
            ok = intersectCapsule(rOrig[vol.region], rDir[vol.region], vol.a, vol.b, vol.radius, chordM, s0, s1);
        }
        if (ok && rawCount < int(raw.size())) {
            raw[rawCount++] = {vol.organ, s0 * 100.f, s1 * 100.f};
        }
    }

    std::sort(raw.begin(), raw.begin() + rawCount,
              [](const RawHit& a, const RawHit& b) { return a.s0Cm < b.s0Cm; });

    // Walk along the shot channel in cm, spending penetration budget on flesh and bone.
    const float chordCm = chordM * 100.f;
    float budget = std::max(0.5f, params.penetrationBudgetCm);
    float cursorCm = 0.f;
    float usedCm = 0.f;

    auto spend = [&](float distCm, float mult) -> float {
        if (distCm <= 0.f || budget <= 0.f) return 0.f;
        float cost = distCm * mult;
        if (cost <= budget) {
            budget -= cost;
            usedCm += cost;
            return distCm;
        }
        float actualDist = budget / mult;
        usedCm += budget;
        budget = 0.f;
        return actualDist;
    };

    for (int i = 0; i < rawCount && budget > 0.05f; ++i) {
        const auto& rh = raw[i];
        if (rh.s0Cm > cursorCm) {
            float advanced = spend(rh.s0Cm - cursorCm, 1.0f);
            cursorCm += advanced;
            if (budget <= 0.05f) break;
        }
        float startIn = std::max(cursorCm, rh.s0Cm);
        float len = rh.s1Cm - startIn;
        if (rh.organ == Organ::SkullBone) {
            // The cranium is a hollow bone shell surrounding the brain, not a solid bone block.
            float wallCm = (species == 3) ? 0.5f : (species == 4) ? 0.8f : (species == 2) ? 3.0f : (species == 5) ? 3.8f : 1.8f;
            len = std::min(rh.s1Cm - rh.s0Cm, wallCm);
            startIn = rh.s0Cm;
        } else if (len <= 0.f) {
            // Overlapping volume already partially traversed at same depth; charge light entry
            len = std::min(rh.s1Cm - rh.s0Cm, 2.0f);
        }
        float mult = tissueMultiplier(species, rh.organ);
        float penetrated = spend(len, mult);
        if (penetrated <= 0.15f) continue;

        if (rh.organ == Organ::SkullBone) {
            cursorCm = std::max(cursorCm, rh.s0Cm + penetrated);
        } else if (rh.s1Cm > cursorCm) {
            cursorCm = std::min(rh.s1Cm, startIn + penetrated);
        }

        if (out.hitCount < int(out.hits.size())) {
            out.hits[out.hitCount++] = {rh.organ, rh.s0Cm, rh.s0Cm + penetrated, penetrated};
        }
        if (organSeverity(rh.organ) > organSeverity(out.primaryOrgan)) {
            out.primaryOrgan = rh.organ;
        }

        switch (rh.organ) {
            case Organ::Brain: {
                float minBrainCm = (species == 3) ? 0.5f : (species == 4) ? 0.8f : (species == 5) ? 1.8f : 1.2f;
                if (penetrated >= minBrainCm) out.instantKill = true;
                break;
            }
            case Organ::Spine: {
                float minSpineCm = (species == 3) ? 0.5f : (species == 4) ? 0.9f : (species == 5) ? 2.0f : 1.4f;
                if (penetrated >= minSpineCm) out.instantKill = true;
                break;
            }
            case Organ::Heart:
                out.heartHit = true;
                break;
            case Organ::LeftLung:
                out.leftLungHit = true;
                break;
            case Organ::RightLung:
                out.rightLungHit = true;
                break;
            case Organ::Liver:
                out.liverHit = true;
                break;
            case Organ::Gut:
                out.gutHit = true;
                break;
            case Organ::SkullBone:
                out.boneHit = true;
                break;
            case Organ::ShoulderBone:
            case Organ::PelvisBone:
            case Organ::LimbBone:
                out.boneHit = true;
                if (out.impactEnergyJ >= ((species == 3) ? 8.f : (species == 4) ? 45.f : (species == 5) ? 550.f : 180.f)) {
                    out.limbBroken = true;
                }
                break;
            default:
                break;
        }
    }

    // Consume remaining flesh to exit if budget remains.
    if (budget > 0.05f && chordCm > cursorCm) {
        spend(chordCm - cursorCm, 1.0f);
    }
    out.exited = (budget > 0.25f);
    out.penetrationUsedCm = usedCm;

    // Species body mass scaling (normalized around deer = 1.0): Stag, Doe, Boar, Rabbit, Fox, Bear.
    static constexpr float massScaleTable[6] = {1.25f, 0.90f, 1.15f, 0.14f, 0.24f, 2.85f};
    const float massScale = massScaleTable[std::clamp(species, 0, 5)];
    const float eFactor = std::clamp(std::sqrt(std::max(1.f, out.impactEnergyJ) / (1150.f * massScale)), 0.16f, 1.75f);
    const float wScale = std::clamp(params.woundScale, 0.12f, 1.6f);
    const float vit = std::clamp(params.vitality, 0.f, 1.f);

    float trauma = 0.f;
    float bleed = 0.f;
    float breath = 0.f;
    BloodKind blood = BloodKind::LightFlesh;
    auto raiseBlood = [&](BloodKind k) {
        if (static_cast<int>(k) > static_cast<int>(blood)) blood = k;
    };

    if (out.instantKill) {
        trauma += 1.0f;
        bleed += 0.14f;
        breath += 0.90f;
        raiseBlood(BloodKind::HeavyArterial);
    }
    if (out.heartHit) {
        trauma += 0.68f * eFactor;
        bleed += 0.19f * eFactor * std::max(0.55f, wScale);
        breath += 0.36f * eFactor;
        raiseBlood(BloodKind::HeavyArterial);
    }
    int lungs = int(out.leftLungHit) + int(out.rightLungHit);
    if (lungs > 0) {
        trauma += 0.32f * lungs * eFactor;
        bleed += 0.052f * lungs * eFactor * std::max(0.50f, wScale);
        breath += 0.38f * lungs * eFactor;
        if (lungs == 2) {
            trauma += 0.22f * eFactor;
            bleed += 0.055f * eFactor;
            breath += 0.28f;
        }
        raiseBlood(BloodKind::FrothyLung);
    }
    if (out.liverHit) {
        trauma += 0.36f * eFactor;
        bleed += 0.036f * eFactor * std::max(0.50f, wScale);
        breath += 0.18f * eFactor;
        raiseBlood(BloodKind::DarkVisceral);
    }
    if (out.gutHit) {
        trauma += 0.24f * eFactor;
        bleed += 0.015f * eFactor * std::max(0.45f, wScale);
        breath += 0.10f * eFactor;
        raiseBlood(BloodKind::DarkVisceral);
    }
    if (out.limbBroken) {
        trauma += 0.16f * eFactor;
        bleed += 0.008f * eFactor;
        out.mobilityScale = 0.56f;
    }

    const bool hitVital = out.instantKill || out.heartHit || lungs > 0 || out.liverHit || out.gutHit;
    if (!hitVital) {
        // Flesh / peripheral bone hit: scales with vitality so high-vitality game can clot.
        trauma += (0.14f + 0.24f * (1.f - vit)) * eFactor * std::clamp(wScale, 0.35f, 1.35f);
        bleed += (0.005f + 0.018f * (1.f - vit)) * eFactor * std::clamp(wScale, 0.35f, 1.35f);
        breath += 0.08f * eFactor;
        if (out.exited) bleed *= 1.25f;
    } else if (out.exited) {
        // Clean pass-through through vitals improves blood trail & hemorrhage.
        bleed *= 1.18f;
    }

    // Small game (rabbit) hydrostatic shock on high-energy centerfire/slug/close-buck hits.
    if (species == 3 && out.impactEnergyJ >= 95.f) {
        out.instantKill = true;
        trauma = std::max(trauma, 1.0f);
        bleed = std::max(bleed, 0.14f);
        raiseBlood(BloodKind::HeavyArterial);
    }

    out.traumaAdd = std::clamp(trauma, 0.02f, 1.0f);
    out.bleedAdd = std::clamp(bleed, 0.002f, 0.28f);
    out.breathDrop = std::clamp(breath, 0.02f, 0.90f);
    out.bloodKind = blood;
    return out;
}

float woundStainRadius(int species, float woundScale) {
    // Species-appropriate visual blood stain radius (Stag, Doe, Boar, Rabbit, Fox, Bear).
    static constexpr float baseRadius[6] = {0.11f, 0.095f, 0.095f, 0.032f, 0.048f, 0.135f};
    float base = baseRadius[std::clamp(species, 0, 5)];
    return std::clamp(base * std::clamp(woundScale, 0.45f, 1.45f), 0.018f, 0.18f);
}

const char* organName(Organ organ) {
    switch (organ) {
        case Organ::None:         return "none";
        case Organ::Antler:       return "antler";
        case Organ::Flesh:        return "flesh";
        case Organ::LimbBone:     return "limb bone";
        case Organ::ShoulderBone: return "shoulder bone";
        case Organ::PelvisBone:   return "pelvis";
        case Organ::SkullBone:    return "skull";
        case Organ::Gut:          return "gut";
        case Organ::Liver:        return "liver";
        case Organ::LeftLung:     return "left lung";
        case Organ::RightLung:    return "right lung";
        case Organ::Heart:        return "heart";
        case Organ::Spine:        return "spine";
        case Organ::Brain:        return "brain";
    }
    return "unknown";
}

} // namespace reserve
