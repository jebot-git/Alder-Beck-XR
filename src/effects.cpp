#include "effects.hpp"
#include "firearms.hpp"
#include <algorithm>
#include <cmath>

namespace reserve {
using iron::Vec3;

namespace {
Vec3 normalizeSafe(Vec3 v, Vec3 fallback = {0, 1, 0}) {
    float len = iron::length(v);
    return len > 1e-6f ? v * (1.f / len) : fallback;
}

iron::WorldMesh spindle(Vec3 color, float star) {
    iron::WorldMesh m;
    auto edge = [&](int i) {
        float theta = i * iron::pi / 8.f;
        float radius = i % 2 ? 1.f : 1.f + star;
        return iron::WorldVertex{{std::sin(theta) * radius, std::cos(theta) * radius, 0},
                                 color * (.68f + .22f * std::cos(theta))};
    };
    for (int i = 0; i < 16; ++i) {
        auto a = edge(i), b = edge(i + 1);
        m.insert(m.end(), {a, b, {{0, 0, -1}, color * 1.3f}, b, a, {{0, 0, 1}, color * .91f}});
    }
    return m;
}

void pushTri(iron::WorldMesh& m, Vec3 a, Vec3 b, Vec3 c, Vec3 baseColor) {
    Vec3 n = normalizeSafe(cross(b - a, c - a), {0, 1, 0});
    Vec3 light = normalizeSafe({0.38f, 0.82f, 0.42f});
    float shade = 0.56f + 0.44f * std::clamp(dot(n, light) * 0.5f + 0.5f, 0.f, 1.f);
    Vec3 col = baseColor * shade;
    m.push_back({a, col});
    m.push_back({b, col});
    m.push_back({c, col});
}

void appendFrustumZ(iron::WorldMesh& m, float z0, float z1, float r0, float r1,
                    int segs, Vec3 color, bool cap0 = true, bool cap1 = true,
                    Vec3 cap0Col = {-1, 0, 0}, Vec3 cap1Col = {-1, 0, 0}) {
    Vec3 c0 = cap0Col.x >= 0 ? cap0Col : color;
    Vec3 c1 = cap1Col.x >= 0 ? cap1Col : color;
    for (int i = 0; i < segs; ++i) {
        float a0 = 2.f * iron::pi * float(i) / float(segs);
        float a1 = 2.f * iron::pi * float(i + 1) / float(segs);
        float ca0 = std::cos(a0), sa0 = std::sin(a0);
        float ca1 = std::cos(a1), sa1 = std::sin(a1);
        Vec3 p00{ca0 * r0, sa0 * r0, z0};
        Vec3 p01{ca1 * r0, sa1 * r0, z0};
        Vec3 p10{ca0 * r1, sa0 * r1, z1};
        Vec3 p11{ca1 * r1, sa1 * r1, z1};
        if (r0 > 1e-5f || r1 > 1e-5f) {
            pushTri(m, p00, p10, p11, color);
            pushTri(m, p00, p11, p01, color);
        }
        if (cap0 && r0 > 1e-5f) pushTri(m, {0, 0, z0}, p01, p00, c0);
        if (cap1 && r1 > 1e-5f) pushTri(m, {0, 0, z1}, p10, p11, c1);
    }
}

iron::WorldMesh buildCasingMesh(AmmoType ammo, bool spent) {
    iron::WorldMesh m;
    constexpr Vec3 brass{0.86f, 0.71f, 0.28f};
    constexpr Vec3 brassRim{0.92f, 0.78f, 0.34f};
    constexpr Vec3 darkBore{0.08f, 0.07f, 0.06f};
    constexpr Vec3 copper{0.76f, 0.39f, 0.21f};
    constexpr Vec3 lead{0.34f, 0.36f, 0.38f};

    if (ballisticSpec(ammo).isShotgunShell) {
        Vec3 hullColor{0.68f, 0.12f, 0.11f}; // 00 Buckshot: crimson red
        if (ammo == AmmoType::ShotgunBird4) hullColor = {0.14f, 0.42f, 0.18f}; // #4 Birdshot: forest green
        else if (ammo == AmmoType::ShotgunSlug) hullColor = {0.78f, 0.62f, 0.12f}; // Rifled Slug: gold-yellow
        float hullLen = spent ? 0.068f : 0.058f;
        float half = hullLen * 0.5f;
        // Brass rim + high-brass base
        appendFrustumZ(m, half - 0.0025f, half, 0.0112f, 0.0112f, 10, brassRim, true, true, brassRim, brassRim);
        appendFrustumZ(m, half - 0.016f, half - 0.0025f, 0.0102f, 0.0102f, 10, brass, false, false);
        // Plastic hull body (spent shows open dark mouth, live shows crimped/slug end)
        Vec3 frontCap = spent ? darkBore : (ammo == AmmoType::ShotgunSlug ? lead : hullColor * 0.75f);
        appendFrustumZ(m, -half, half - 0.016f, 0.0100f, 0.0101f, 10, hullColor, true, false, frontCap, hullColor);
        if (ammo == AmmoType::ShotgunSlug) {
            // Distinct black identification band around slug hull
            appendFrustumZ(m, -half + 0.010f, -half + 0.022f, 0.0103f, 0.0103f, 10, {0.12f, 0.12f, 0.13f}, false, false);
        }
    } else if (ammo == AmmoType::Rifle303) {
        // .303 British rimmed bottleneck cartridge (~56mm case, ~77mm overall live)
        float caseLen = 0.056f;
        float half = caseLen * 0.5f;
        appendFrustumZ(m, half - 0.002f, half, 0.0068f, 0.0068f, 10, brassRim, true, true);
        appendFrustumZ(m, -half + 0.014f, half - 0.002f, 0.0056f, 0.0059f, 10, brass, false, false);
        appendFrustumZ(m, -half + 0.008f, -half + 0.014f, 0.0043f, 0.0056f, 10, brass, false, false);
        appendFrustumZ(m, -half, -half + 0.008f, 0.0042f, 0.0043f, 10, brass, spent, false, darkBore, brass);
        if (!spent) {
            // Copper spitzer soft-point projectile
            appendFrustumZ(m, -half - 0.011f, -half, 0.0038f, 0.0041f, 10, copper, false, false);
            appendFrustumZ(m, -half - 0.022f, -half - 0.011f, 0.0005f, 0.0038f, 10, copper, true, false, lead, copper);
        }
    } else {
        // .30-30 Win rimmed case (~51mm case, ~65mm overall with flat-nose bullet)
        float caseLen = 0.051f;
        float half = caseLen * 0.5f;
        appendFrustumZ(m, half - 0.002f, half, 0.0065f, 0.0065f, 10, brassRim, true, true);
        appendFrustumZ(m, -half + 0.012f, half - 0.002f, 0.0053f, 0.0055f, 10, brass, false, false);
        appendFrustumZ(m, -half + 0.007f, -half + 0.012f, 0.0042f, 0.0053f, 10, brass, false, false);
        appendFrustumZ(m, -half, -half + 0.007f, 0.0041f, 0.0042f, 10, brass, spent, false, darkBore, brass);
        if (!spent) {
            // Tubular-safe flat-nose jacketed soft-point bullet
            appendFrustumZ(m, -half - 0.009f, -half, 0.0037f, 0.0040f, 10, copper, false, false);
            appendFrustumZ(m, -half - 0.014f, -half - 0.009f, 0.0021f, 0.0037f, 10, lead, true, false, lead, lead);
        }
    }
    return m;
}

avp::Matrix scaled(Vec3 center, float size) {
    return avp::multiply(avp::translation(center.x, center.y, center.z), avp::scaling(size, size, size));
}

avp::Matrix rotationZ(float roll) {
    float c = std::cos(roll), s = std::sin(roll);
    return {c, s, 0, 0, -s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
}

avp::Matrix eulerMatrix(Vec3 pos, Vec3 rot) {
    auto r = avp::multiply(avp::rotation(rot.y, rot.x), rotationZ(rot.z));
    return avp::multiply(avp::translation(pos.x, pos.y, pos.z), r);
}

avp::Matrix alignZ(Vec3 pos, Vec3 dir, float sx, float sy, float sz) {
    Vec3 f = normalizeSafe(dir, {0, 0, -1});
    Vec3 upRef = std::abs(f.y) < 0.92f ? Vec3{0, 1, 0} : Vec3{1, 0, 0};
    Vec3 right = normalizeSafe(cross(upRef, f * -1.f), {1, 0, 0});
    Vec3 up = cross(f * -1.f, right);
    avp::Matrix m{
        right.x * sx, right.y * sx, right.z * sx, 0,
        up.x * sy,    up.y * sy,    up.z * sy,    0,
        -f.x * sz,    -f.y * sz,    -f.z * sz,    0,
        pos.x,        pos.y,        pos.z,        1
    };
    return m;
}
} // namespace

Effects::Effects(iron::MeshRenderer& r) : renderer(r) {
    flash = r.upload(spindle({1.95f, 1.15f, 0.42f}, 2.2f));
    puff = r.upload(spindle({0.66f, 0.68f, 0.67f}, 0.14f));
    token = r.upload(spindle({1.0f, 0.68f, 0.24f}, 0.06f));
    dustPuff = r.upload(spindle({0.58f, 0.50f, 0.40f}, 0.18f));
    woodChip = r.upload(spindle({0.52f, 0.36f, 0.20f}, 0.45f));
    bloodPuff = r.upload(spindle({0.58f, 0.08f, 0.07f}, 0.16f));

    for (std::size_t i = 0; i < static_cast<std::size_t>(AmmoType::Count); ++i) {
        auto ammo = static_cast<AmmoType>(i);
        casingMeshes[i][0] = r.upload(buildCasingMesh(ammo, true));
        casingMeshes[i][1] = r.upload(buildCasingMesh(ammo, false));
    }
}

Effects::~Effects() {
    renderer.release(flash);
    renderer.release(puff);
    renderer.release(token);
    renderer.release(dustPuff);
    renderer.release(woodChip);
    renderer.release(bloodPuff);
    for (auto& pair : casingMeshes) {
        renderer.release(pair[0]);
        renderer.release(pair[1]);
    }
}

float Effects::nextRand() {
    rngState_ ^= rngState_ << 13;
    rngState_ ^= rngState_ >> 17;
    rngState_ ^= rngState_ << 5;
    return float(rngState_ & 0x00ffffffu) / float(0x01000000u);
}

void Effects::triggerMuzzleBlast(Vec3 muzzlePos, Vec3 dir, AmmoType ammo) {
    age = 0.f;
    origin = muzzlePos;
    muzzleDir = normalizeSafe(dir, {0, 0, -1});
    drift = {};

    const auto& spec = ballisticSpec(ammo);
    if (spec.isShotgunShell) {
        float heavy = (ammo == AmmoType::ShotgunSlug) ? 1.15f : (ammo == AmmoType::ShotgunBuck00 ? 1.05f : 0.90f);
        flashDuration = 0.062f;
        smokeDuration = 0.92f;
        flashScale = 1.55f * heavy;
        smokeScale = 1.48f * heavy;
        puffCount = 6;
    } else if (ammo == AmmoType::Rifle303) {
        flashDuration = 0.050f;
        smokeDuration = 0.68f;
        flashScale = 1.25f;
        smokeScale = 1.05f;
        puffCount = 4;
    } else {
        flashDuration = 0.048f;
        smokeDuration = 0.64f;
        flashScale = 1.05f;
        smokeScale = 1.00f;
        puffCount = 4;
    }
}

void Effects::spawnCasing(Vec3 worldPos, Vec3 worldVel, AmmoType ammo, bool spent) {
    auto& c = casings[nextCasing_];
    nextCasing_ = (nextCasing_ + 1) % MaxCasings;
    c = {};
    c.active = true;
    c.spent = spent;
    c.ammo = ammo;
    c.pos = worldPos;
    c.vel = worldVel + Vec3{(nextRand() - 0.5f) * 0.25f, nextRand() * 0.22f, (nextRand() - 0.5f) * 0.25f};
    c.rot = {nextRand() * 6.28f, nextRand() * 6.28f, nextRand() * 6.28f};
    float spinSign = nextRand() > 0.5f ? 1.f : -1.f;
    c.angVel = {
        spinSign * (11.f + nextRand() * 10.f),
        (nextRand() - 0.5f) * 14.f,
        (nextRand() - 0.5f) * 12.f
    };
    c.age = 0.f;
    c.floorFallback = worldPos.y - 1.45f;
}

void Effects::spawnImpact(Vec3 worldPos, Vec3 normal, ImpactKind kind, float scale) {
    Vec3 n = normalizeSafe(normal, {0, 1, 0});
    int count = (kind == ImpactKind::Wood) ? 5 : 4;
    for (int i = 0; i < count; ++i) {
        auto& p = particles[nextParticle_];
        nextParticle_ = (nextParticle_ + 1) % MaxParticles;
        p.active = true;
        p.kind = kind;
        p.pos = worldPos;
        Vec3 jitter{nextRand() - 0.5f, nextRand() - 0.25f, nextRand() - 0.5f};
        float speed = (kind == ImpactKind::Wood ? 2.4f : 1.3f) * (0.6f + 0.8f * nextRand());
        p.vel = (n + jitter * 0.9f) * speed;
        p.age = 0.f;
        p.life = (kind == ImpactKind::Blood ? 0.36f : 0.48f) * (0.8f + 0.4f * nextRand());
        p.size = (kind == ImpactKind::Wood ? 0.016f : 0.032f) * std::clamp(scale, 0.4f, 2.f);
    }
}

void Effects::handleFirearmEvent(const FirearmEvent& ev) {
    if (ev.type == FirearmEventType::ShotFired) {
        triggerMuzzleBlast(ev.worldPos, ev.worldDir, ev.ammoType);
    } else if (ev.type == FirearmEventType::CasingEjected) {
        spawnCasing(ev.worldPos, ev.worldVel, ev.ammoType, ev.flag);
    }
}

void Effects::stepCasings(float dt) {
    constexpr float casingLifetime = 8.0f;
    for (auto& c : casings) {
        if (!c.active) continue;
        c.age += dt;
        if (c.age >= casingLifetime) {
            c.active = false;
            continue;
        }
        if (c.settled) continue;

        bool isHull = ballisticSpec(c.ammo).isShotgunShell;
        float radius = isHull ? 0.0105f : 0.0058f;
        float airDrag = isHull ? 0.92f : 0.28f;
        c.vel.y -= 9.81f * dt;
        c.vel = c.vel * std::max(0.f, 1.f - airDrag * dt);
        c.pos = c.pos + c.vel * dt;
        c.rot = c.rot + c.angVel * dt;

        float groundY = terrainHeight_ ? terrainHeight_(c.pos.x, c.pos.z) : c.floorFallback;
        float minY = groundY + radius;
        if (c.pos.y <= minY) {
            float impactSpeed = -c.vel.y;
            c.pos.y = minY;
            if (impactSpeed > 0.55f && c.bounces < 2 && bounceCallback_) {
                bounceCallback_(c.pos, isHull, impactSpeed);
            }
            ++c.bounces;
            float restitution = isHull ? 0.26f : 0.36f;
            c.vel.y = impactSpeed * restitution;
            c.vel.x *= 0.58f;
            c.vel.z *= 0.58f;
            c.angVel = c.angVel * 0.45f;
            if (c.vel.y < 0.24f && std::hypot(c.vel.x, c.vel.z) < 0.35f) {
                c.settled = true;
                c.vel = {};
                c.angVel = {};
                // Settle flat on terrain
                c.rot.x = 0.f;
                c.rot.z = 0.f;
            }
        }
    }
}

void Effects::stepParticles(Vec3 wind, float dt) {
    for (auto& p : particles) {
        if (!p.active) continue;
        p.age += dt;
        if (p.age >= p.life) {
            p.active = false;
            continue;
        }
        float grav = (p.kind == ImpactKind::Wood) ? 8.5f : (p.kind == ImpactKind::Blood ? 4.2f : 0.8f);
        p.vel.y -= grav * dt;
        p.vel = p.vel + wind * (0.25f * dt);
        p.vel = p.vel * std::max(0.f, 1.f - 2.4f * dt);
        p.pos = p.pos + p.vel * dt;
    }
}

void Effects::update(Vec3 wind, float dt, bool fired, Vec3 tip) {
    float step = std::clamp(dt, 0.f, 0.1f);
    if (fired) {
        // Legacy fire hook fallback when triggerMuzzleBlast was not invoked directly
        if (age > 0.005f) {
            triggerMuzzleBlast(tip, {0, 0, -1}, AmmoType::Rifle3030);
        }
    } else if (age < 2.f) {
        age += step;
        drift = drift + (wind * .24f + Vec3{0, .39f, 0} + muzzleDir * (0.45f * std::exp(-age * 5.f))) * step;
    }
    stepCasings(step);
    stepParticles(wind, step);
}

void Effects::draw(iron::MeshFrame frame, const XrPlayer& player, bool carryingLegacyToken) const {
    // Legacy amber supply token (disabled once WeaponArt renders realistic held ammo)
    if (carryingLegacyToken && player.leftValid && player.arms) {
        namespace hand = vesper::hands;
        const auto& left = player.arms->at(0);
        auto p = left.bones[hand::IndexTip].pose.p;
        auto q = left.bones[hand::ThumbTip].pose.p;
        auto tokFrame = frame;
        tokFrame.pose = avp::multiply(player.space, scaled((p + q) * .5f, .017f));
        renderer.draw(token, tokFrame);
    }

    // Opaque ballistic ejected casings & shotgun hulls
    for (const auto& c : casings) {
        if (!c.active) continue;
        auto idx = static_cast<std::size_t>(c.ammo);
        if (idx >= casingMeshes.size()) continue;
        float shrink = c.age > 7.4f ? std::clamp((8.0f - c.age) / 0.6f, 0.05f, 1.f) : 1.f;
        auto cf = frame;
        cf.pose = avp::multiply(eulerMatrix(c.pos, c.rot), avp::scaling(shrink, shrink, shrink));
        renderer.draw(casingMeshes[idx][c.spent ? 0 : 1], cf);
    }

    // Translucent muzzle flash, smoke puffs, and impact particles
    bool anyBlast = age < smokeDuration;
    bool anyParticles = false;
    for (const auto& p : particles) {
        if (p.active) {
            anyParticles = true;
            break;
        }
    }
    if (!anyBlast && !anyParticles) return;

    glEnable(GL_BLEND);
    glDepthMask(GL_FALSE);

    if (age < flashDuration) {
        float t = 1.f - age / flashDuration;
        auto light = frame;
        light.tint = {1, 1, 1};
        float r = 0.040f * flashScale * t;
        light.pose = alignZ(origin + muzzleDir * (0.032f * flashScale * t), muzzleDir, r, r, r * 1.65f);
        glBlendFunc(GL_ONE, GL_ONE);
        renderer.draw(flash, light);
    }

    if (anyBlast) {
        float alpha = std::clamp(0.28f * (1.f - age / smokeDuration), 0.f, 0.35f);
        glBlendColor(0, 0, 0, alpha);
        glBlendFunc(GL_CONSTANT_ALPHA, GL_ONE_MINUS_CONSTANT_ALPHA);
        for (int i = 0; i < puffCount; ++i) {
            float fi = float(i);
            Vec3 spread{
                0.028f * smokeScale * std::sin(fi * 3.7f),
                0.017f * smokeScale * fi,
                0.022f * smokeScale * std::cos(fi * 2.9f)
            };
            Vec3 center = origin + drift * (0.58f + 0.12f * fi) + muzzleDir * (0.025f * fi * smokeScale) + spread;
            auto pf = frame;
            pf.pose = scaled(center, (0.025f + 0.155f * age) * smokeScale);
            renderer.draw(puff, pf);
        }
    }

    if (anyParticles) {
        for (const auto& p : particles) {
            if (!p.active) continue;
            float u = p.age / p.life;
            float alpha = std::clamp(0.55f * (1.f - u), 0.f, 0.7f);
            glBlendColor(0, 0, 0, alpha);
            glBlendFunc(GL_CONSTANT_ALPHA, GL_ONE_MINUS_CONSTANT_ALPHA);
            auto pf = frame;
            float growth = (p.kind == ImpactKind::Wood) ? (1.f - 0.3f * u) : (1.f + 1.8f * u);
            pf.pose = scaled(p.pos, p.size * growth);
            const auto& mesh = (p.kind == ImpactKind::Wood) ? woodChip
                             : (p.kind == ImpactKind::Blood ? bloodPuff : dustPuff);
            renderer.draw(mesh, pf);
        }
    }

    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
}

} // namespace reserve
