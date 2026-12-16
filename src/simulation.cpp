#include "simulation.hpp"
#include "habitat/habitat.hpp"
#include <algorithm>
#include <cmath>
#include <optional>
#include <limits>
#include <array>
#include <queue>

namespace reserve {
namespace {
float roll(std::mt19937& rng, float lo, float hi) {
    return std::uniform_real_distribution<float>(lo, hi)(rng);
}
struct Traits { float walk, run, stride; Vec3 shape; };
const Traits traits[] = {
    {1.1f,  5.0f, 1.10f, {.34f, .65f, .82f}}, // 0: Red Stag
    {1.15f, 5.4f, 0.94f, {.30f, .58f, .72f}}, // 1: Red Hind (Doe)
    {0.85f, 4.0f, 0.70f, {.36f, .42f, .67f}}, // 2: Wild Boar
    {0.68f, 3.8f, 0.34f, {.15f, .19f, .29f}}, // 3: Rabbit
    {1.25f, 6.2f, 0.52f, {.14f, .24f, .44f}}, // 4: Red Fox
    {1.05f, 7.6f, 1.15f, {.42f, .60f, .96f}}  // 5: Brown Bear
};
Vec3 surface(float x, float z) { return {x, vhunt::groundHeight(x, z), z}; }
float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross3(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
Vec3 toAnimalLocal(Vec3 p, const Animal& a) {
    Vec3 v = p - a.p;
    float c = std::cos(a.yaw), s = std::sin(a.yaw);
    return {c * v.x - s * v.z, v.y, s * v.x + c * v.z};
}
void state(Animal& a, State s, float blendSec = .22f) {
    if (a.state != s) {
        a.prevState = a.state;
        a.prevTime = a.time;
        a.state = s;
        a.time = 0.f;
        a.blendTime = 0.f;
        a.blendDuration = blendSec;
    }
}
void startLayDown(Animal& a) {
    if (a.state != LayDown && a.state != Rest) state(a, LayDown, 1.70f);
}
void startGetUp(Animal& a, State target, bool startled) {
    a.wakeTarget = target;
    if (a.state != GetUp) state(a, GetUp, startled ? .48f : 1.15f);
}

// Headless fallback collision: tests both body ellipsoid and (for stag) upper antler box.
bool intersectBox(Vec3 o, Vec3 d, Vec3 bMin, Vec3 bMax, float& t0, float& t1) {
    float lo = 0.f, hi = 1.f;
    const float ov[3] = {o.x, o.y, o.z};
    const float dv[3] = {d.x, d.y, d.z};
    const float mn[3] = {bMin.x, bMin.y, bMin.z};
    const float mx[3] = {bMax.x, bMax.y, bMax.z};
    for (int j = 0; j < 3; ++j) {
        if (std::abs(dv[j]) < 1e-8f) {
            if (ov[j] < mn[j] || ov[j] > mx[j]) return false;
            continue;
        }
        float ta = (mn[j] - ov[j]) / dv[j];
        float tb = (mx[j] - ov[j]) / dv[j];
        lo = std::max(lo, std::min(ta, tb));
        hi = std::min(hi, std::max(ta, tb));
        if (lo > hi) return false;
    }
    t0 = lo;
    t1 = hi;
    return true;
}

std::optional<MeshHit> fallbackContact(Vec3 from, Vec3 to, const Animal& a) {
    Vec3 oL = toAnimalLocal(from, a);
    Vec3 tL = toAnimalLocal(to, a);
    Vec3 dL = tL - oL;
    float segLen = iron::length(dL);

    // Stag antler crown box in standing/alert pose (matches stag.md3 Tile 2 Horns)
    bool hitAntler = false;
    float antlerT = 2.f;
    if (a.species == 0 && a.state != Feed && a.state != Drink && a.state != Fall) {
        float yOff = (a.state == Rest) ? -0.34f : 0.f;
        float a0 = 0.f, a1 = 0.f;
        if (intersectBox(oL, dL, {-0.43f, 1.34f + yOff, -0.64f}, {0.43f, 1.80f + yOff, 0.19f}, a0, a1)) {
            hitAntler = true;
            antlerT = a0;
        }
    }

    auto r = traits[a.species].shape;
    auto norm = [&](Vec3 p) { return Vec3{p.x / r.x, (p.y - 1.10f * r.y) / r.y, p.z / r.z}; };
    Vec3 o = norm(oL), d = norm(tL) - o;
    float u = dot(d, d), v = dot(o, d), w = dot(o, o) - 1.f;

    float bodyEnter = 2.f, bodyExit = 1.f;
    bool hitBody = false;
    if (w <= 0.f) {
        hitBody = true;
        bodyEnter = 0.f;
        if (u > 1e-10f) {
            float disc = std::max(0.f, v * v - u * w);
            bodyExit = (-v + std::sqrt(disc)) / u;
        } else {
            bodyExit = 0.f;
        }
    } else if (u >= 1e-10f) {
        float disc = v * v - u * w;
        if (disc >= 0.f) {
            float root = std::sqrt(disc);
            float t0 = (-v - root) / u;
            float t1 = (-v + root) / u;
            if (t0 >= 0.f && t0 <= 1.f) {
                hitBody = true;
                bodyEnter = t0;
                bodyExit = std::max(t0, t1);
            }
        }
    }

    if (hitBody) {
        MeshHit hit;
        hit.tEnter = bodyEnter;
        hit.tExit = bodyExit;
        hit.localEntry = oL + dL * bodyEnter;
        hit.localDir = segLen > 1e-5f ? (dL * (1.f / segLen)) : Vec3{0, 0, -1};
        // The broad-phase ellipsoid is ~1.6x wider than the real MD3 torso; scale chord to match MD3 width.
        float rawChord = segLen > 1e-5f ? std::max(0.04f, (bodyExit - bodyEnter) * segLen) : (2.f * r.x);
        hit.bodyChordM = rawChord * 0.62f;
        hit.localExit = hit.localEntry + hit.localDir * hit.bodyChordM;
        hit.antlerOnly = false;
        hit.grazedAntler = hitAntler && antlerT <= bodyEnter;
        hit.pose = fallbackAnatomyPose(a.species, int(a.state), a.time);
        return hit;
    }
    if (hitAntler) {
        MeshHit hit;
        hit.tEnter = antlerT;
        hit.tExit = antlerT;
        hit.localEntry = oL + dL * antlerT;
        hit.localExit = hit.localEntry;
        hit.localDir = segLen > 1e-5f ? (dL * (1.f / segLen)) : Vec3{0, 0, -1};
        hit.bodyChordM = 0.f;
        hit.antlerOnly = true;
        hit.grazedAntler = true;
        return hit;
    }
    return std::nullopt;
}

bool speciesCanWade(int species) { return species >= 0 && species <= 5 && species != 3; }

bool clearGround(Vec3 from, Vec3 to, bool canWade = false) {
    const float distance = planar(from, to);
    const int steps = std::max(1, int(std::ceil(distance / .25f)));
    const float margin = .035f / std::max(distance, .001f);
    const Vec3 side{(to.z - from.z) * margin, 0, (from.x - to.x) * margin};
    auto ok = [canWade](float x, float z) {
        return canWade ? vhunt::animalWalkable(x, z, 0) : vhunt::walkable(x, z);
    };
    for (int i = 1; i <= steps; ++i) {
        Vec3 p = from + (to - from) * (float(i) / steps);
        if (!ok(p.x, p.z) || !ok(p.x + side.x, p.z + side.z)
            || !ok(p.x - side.x, p.z - side.z)) return false;
    }
    return true;
}

// The same terrain triangles used by the renderer determine line of sight.
bool clearSight(Vec3 from, Vec3 to) {
    const int steps = std::max(1, int(std::ceil(planar(from, to) / .22f)));
    for (int i = 0; i <= steps; ++i) {
        const Vec3 p = from + (to - from) * (float(i) / steps);
        if (p.y <= vhunt::groundHeight(p.x, p.z)) return false;
    }
    return true;
}

constexpr int gridExtent = int(vhunt::playLimit);
constexpr int gridStep = 3;
constexpr int gridWidth = gridExtent * 2 / gridStep + 1;
constexpr int gridSize = gridWidth * gridWidth;
constexpr int offsets[8][2] = {{0, 1}, {1, 0}, {0, -1}, {-1, 0}, {1, 1}, {1, -1}, {-1, -1}, {-1, 1}};
Vec3 nodePosition(int node) {
    return {float((node % gridWidth) * gridStep - gridExtent), 0, float((node / gridWidth) * gridStep - gridExtent)};
}
Vec3 nearbyGround(Vec3 center);

int anchor(Vec3 p, bool canWade = false) {
    int col = std::lround((p.x + gridExtent) / gridStep), row = std::lround((p.z + gridExtent) / gridStep);
    const bool allowWetAnchor = canWade && vhunt::inWater(p.x, p.z);
    int best = -1;
    float nearest = 8;
    for (int j = std::max(0, row - 2); j <= std::min(gridWidth - 1, row + 2); ++j)
        for (int i = std::max(0, col - 2); i <= std::min(gridWidth - 1, col + 2); ++i) {
            int id = j * gridWidth + i;
            auto next = nodePosition(id);
            float d = planar(next, p);
            if (d < nearest && clearGround(p, next, allowWetAnchor)) { best = id; nearest = d; }
        }
    if (best < 0 && canWade && !allowWetAnchor) {
        for (int j = std::max(0, row - 2); j <= std::min(gridWidth - 1, row + 2); ++j)
            for (int i = std::max(0, col - 2); i <= std::min(gridWidth - 1, col + 2); ++i) {
                int id = j * gridWidth + i;
                auto next = nodePosition(id);
                float d = planar(next, p);
                if (d < nearest && clearGround(p, next, true)) { best = id; nearest = d; }
            }
    }
    if (best < 0) {
        // Fallback when p is slightly stranded on a steep slope / rock rim / bank edge:
        // anchor to the closest walkable grid node so A* can still plan an escape route!
        float fallbackDist = 12.f;
        for (int j = std::max(0, row - 3); j <= std::min(gridWidth - 1, row + 3); ++j)
            for (int i = std::max(0, col - 3); i <= std::min(gridWidth - 1, col + 3); ++i) {
                int id = j * gridWidth + i;
                auto next = nodePosition(id);
                float d = planar(next, p);
                bool ok = canWade ? vhunt::animalWalkable(next.x, next.z, 0) : vhunt::walkable(next.x, next.z);
                if (d < fallbackDist && ok) { best = id; fallbackDist = d; }
            }
    }
    return best;
}
bool navigate(Animal& a, Vec3 goal) {
    a.route.clear();
    const bool canWade = speciesCanWade(a.species);
    const bool fleeing = (a.state == Run || a.fear > 0.f || a.emigrating);
    if (!vhunt::animalWalkable(goal.x, goal.z, a.species)) return false;
    if (clearGround(a.p, goal, false)) { a.goal = goal; a.route.push_back(goal); return true; }
    if (canWade && (vhunt::inWater(a.p.x, a.p.z) || (fleeing && planar(a.p, goal) <= 18.f)) && clearGround(a.p, goal, true)) {
        a.goal = goal;
        a.route.push_back(goal);
        return true;
    }
    const int start = anchor(a.p, canWade), finish = anchor(goal, canWade);
    if (start < 0 || finish < 0) return false;
    // 3-state edge cache: 0 = unknown, 1 = dry clear, 2 = wadeable shallow water (<=0.95m), -1 = blocked.
    static std::array<std::array<signed char, 8>, gridSize> edge{};
    static constexpr int opposite[] = {2, 3, 0, 1, 6, 7, 4, 5};
    static thread_local std::array<int, gridSize> parent;
    static thread_local std::array<float, gridSize> cost;
    static thread_local std::array<unsigned, gridSize> visited{};
    static thread_local unsigned generation = 0;
    if (++generation == 0) { visited.fill(0); ++generation; }
    visited[start] = generation;
    auto remaining = [finish](int n) {
        int dx = std::abs(n % gridWidth - finish % gridWidth), dz = std::abs(n / gridWidth - finish / gridWidth);
        return gridStep * (std::max(dx, dz) + .41421356f * std::min(dx, dz));
    };
    std::priority_queue<std::pair<float, int>> open;
    open.emplace(0, start);
    cost[start] = 0;
    parent[start] = -1;
    while (!open.empty()) {
        auto [priority, cur] = open.top();
        open.pop();
        if (cur == finish) {
            a.goal = goal;
            // Reconstruct A* grid nodes in forward order (start -> ... -> finish -> goal).
            std::vector<Vec3> forward;
            for (int n = cur; n != -1;) {
                forward.push_back(nodePosition(n));
                int prev = parent[n];
                if (prev == -1) break;
                int edgeDir = prev - n;
                while (parent[prev] != -1 && parent[prev] - prev == edgeDir) prev = parent[prev];
                n = prev;
            }
            std::reverse(forward.begin(), forward.end());
            forward.push_back(goal);
            // Skip start grid anchor whenever we already have clear ground to a further waypoint,
            // and greedy string-pull waypoints so animals run along smooth organic lines instead of
            // 90-degree 3m grid staircases (eliminates square-loop backtracking).
            auto canPull = [&](Vec3 fromPos, size_t lo, size_t hi) {
                if (clearGround(fromPos, forward[hi], false)) return true;
                if (!canWade) return false;
                bool touchesWater = vhunt::inWater(fromPos.x, fromPos.z);
                for (size_t k = lo; k <= hi && !touchesWater; ++k) {
                    if (vhunt::inWater(forward[k].x, forward[k].z)) touchesWater = true;
                }
                return touchesWater && clearGround(fromPos, forward[hi], true);
            };
            std::vector<Vec3> pulled;
            Vec3 curPos = a.p;
            size_t idx = 0;
            if (forward.size() >= 2 && canPull(curPos, 0, 1)) idx = 1;
            while (idx < forward.size()) {
                size_t best = idx;
                // Cap forward lookahead to 8 waypoints so string-pulling stays O(path) and fast.
                size_t lim = std::min(forward.size(), idx + 8);
                for (size_t j = lim; j-- > idx + 1;) {
                    if (canPull(curPos, idx, j)) { best = j; break; }
                }
                if (planar(curPos, forward[best]) > .15f) {
                    pulled.push_back(forward[best]);
                    curPos = forward[best];
                }
                idx = best + 1;
            }
            if (pulled.empty()) pulled.push_back(goal);
            for (auto it = pulled.rbegin(); it != pulled.rend(); ++it) a.route.push_back(*it);
            return true;
        }
        Vec3 p = nodePosition(cur);
        if (-priority > cost[cur] + remaining(cur) + .01f) continue;
        for (int k = 0; k < 8; ++k) {
            int col = cur % gridWidth + offsets[k][0], row = cur / gridWidth + offsets[k][1];
            if (col < 0 || col >= gridWidth || row < 0 || row >= gridWidth) continue;
            int id = row * gridWidth + col;
            auto next = nodePosition(id);
            auto& available = edge[cur][k];
            if (!available) {
                if (clearGround(p, next, false)) available = 1;
                else if (clearGround(p, next, true)) available = 2;
                else available = -1;
                edge[id][opposite[k]] = available;
            }
            if (available < 0) continue;
            if (available == 2 && !canWade) continue;
            // Calm deer/boar strongly prefer nearby dry fords; fleeing/migrating game wades straight across.
            float edgeMult = (available == 2) ? (fleeing ? 2.2f : 16.0f) : 1.0f;
            float nextCost = cost[cur] + gridStep * (k < 4 ? 1.f : 1.41421356f) * edgeMult;
            if (visited[id] == generation && nextCost >= cost[id]) continue;
            visited[id] = generation;
            cost[id] = nextCost;
            parent[id] = cur;
            open.emplace(-(nextCost + remaining(id)), id);
        }
    }
    return false;
}
float bodySpace(int species) {
    constexpr float radii[6] = {.95f, .84f, .78f, .30f, .42f, 1.12f};
    return radii[std::clamp(species, 0, 5)];
}

class AnimalSpace {
    static constexpr int cellSize = 16;
    static constexpr int width = gridExtent * 2 / cellSize + 1;
    const std::vector<Animal>& animals;
    std::array<int, width * width> first;
    std::vector<int> next;
    static int cell(float x) { return std::clamp(int((x + gridExtent) / cellSize), 0, width - 1); }
    static int key(Vec3 p) { return cell(p.z) * width + cell(p.x); }
public:
    explicit AnimalSpace(const std::vector<Animal>& population) : animals(population), next(population.size()) {
        first.fill(-1);
        for (size_t i = 0; i < animals.size(); ++i) if (!animals[i].recovered) {
            int bin = key(animals[i].p);
            next[i] = first[bin];
            first[bin] = int(i);
        }
    }
    void moved(const Animal& a, Vec3 old) {
        int from = key(old), to = key(a.p);
        if (from == to) return;
        int idx = int(&a - animals.data());
        int* entry = &first[from];
        while (*entry != idx && *entry != -1) entry = &next[*entry];
        if (*entry != -1) *entry = next[idx];
        next[idx] = first[to];
        first[to] = idx;
    }
    bool open(const Animal& a, Vec3 from, Vec3 to) const {
        Vec3 d = to - from;
        float len2 = d.x * d.x + d.z * d.z;
        int x0 = cell(std::min(from.x, to.x) - 2), x1 = cell(std::max(from.x, to.x) + 2);
        int z0 = cell(std::min(from.z, to.z) - 2), z1 = cell(std::max(from.z, to.z) + 2);
        for (int z = z0; z <= z1; ++z)
            for (int x = x0; x <= x1; ++x)
                for (int i = first[z * width + x]; i != -1; i = next[i]) {
                    const auto& b = animals[i];
                    if (&a == &b) continue;
                    Vec3 toward = b.p - from;
                    float t = len2 > 0 ? std::clamp((toward.x * d.x + toward.z * d.z) / len2, 0.f, 1.f) : 0.f;
                    float dx = toward.x - t * d.x, dz = toward.z - t * d.z;
                    float gap = bodySpace(a.species) + bodySpace(b.species);
                    if (dx * dx + dz * dz < gap * gap) return false;
                }
        return true;
    }
};

float saturate(float x) { return std::clamp(x, 0.f, 1.f); }

float groundTrackChance(Vec3 p, int species, const Weather& w,
                        bool protectedTrail = false, bool running = false, bool wounded = false) {
    float waterDist = planar(p, vhunt::nearestWaterBank(p.x, p.z));
    float mud = 1.f - saturate((waterDist - 2.f) / 12.f);
    float meadow = vhunt::meadowFactor(p.x, p.z);
    float slopeSteep = saturate((.95f - vhunt::groundNormal(p.x, p.z).y) / .14f);
    float wetBoost = std::max(w.rain * .85f, w.wetness * .65f);
    float trackBoost = (wounded || (protectedTrail && running)) ? .22f : protectedTrail ? .16f : 0.f;
    float baseSoftness = std::clamp(.30f + .26f * meadow + .68f * mud + .52f * wetBoost
                                    + (running ? .18f : 0.f) - .12f * slopeSteep, .18f, 1.f);
    float softness = std::clamp(baseSoftness + trackBoost, .18f, 1.f);
    static constexpr float spWeight[6] = {1.00f, .82f, .96f, .60f, .70f, 1.15f};
    float chance = softness * spWeight[std::clamp(species, 0, 5)];
    // True mud & rain-soaked ground preserve near-continuous prints.
    if (baseSoftness > .72f) return std::min(1.f, chance);
    // Dry uplands always form organic intermittent print clusters (never a solid rail),
    // with wider clusters & higher in-cluster probability for stalked/wounded prey.
    float patch = .5f + .5f * std::sin(p.x * .27f + p.z * .19f + 1.1f * std::sin(p.z * .11f - p.x * .08f));
    if (protectedTrail || wounded) {
        const float gate = (wounded || running) ? .36f : .44f;
        if (patch <= gate) return 0.f;
        const float cap = (wounded || running) ? .72f : .62f;
        return std::clamp(chance * 1.15f, .46f, cap);
    }
    return (patch > (1.f - chance * 1.45f)) ? std::min(1.f, chance * 1.45f) : 0.f;
}

void move(Animal& a, float speed, float dt, std::vector<Mark>& marks, AnimalSpace& space,
          const Weather& weather, Vec3 eye, std::vector<BrushStepEvent>& brushEvents,
          std::vector<WaterSplashEvent>& animalSplashes, std::mt19937& rng,
          bool protectedTrail = false) {
    const bool canWade = speciesCanWade(a.species);
    const float startWd = canWade ? vhunt::waterDepth(a.p.x, a.p.z) : 0.f;
    const float wadeScale = (startWd > 0.f) ? std::clamp(1.f - .85f * startWd, .38f, .72f) : 1.f;
    float budget = speed * wadeScale * dt;
    // Immediate unstuck rescue if animal is stranded on non-walkable ground (steep slope, rock rim, bank edge).
    if (!vhunt::animalWalkable(a.p.x, a.p.z, a.species)) {
        Vec3 safe = nearbyGround(a.p);
        float dSafe = planar(safe, a.p);
        if (dSafe > 1e-4f) {
            float step = std::min(std::max(budget, .25f * dt * std::max(1.f, speed)), dSafe);
            Vec3 delta = (safe - a.p) * (1.f / dSafe);
            Vec3 target = surface(a.p.x + delta.x * step, a.p.z + delta.z * step);
            Vec3 escaped = vhunt::resolveMove(a.p, target, false, dt, nullptr, canWade);
            if (planar(escaped, a.p) < step * .25f) escaped = target;
            Vec3 old = a.p;
            if (space.open(a, old, escaped)) {
                a.yaw = std::atan2(-delta.x, -delta.z);
                a.p = escaped;
                space.moved(a, old);
                a.progressOrigin = a.p;
                a.stuckTimer = 0.f;
                return;
            }
        }
    }
    while (budget > 0 && !a.route.empty()) {
        Vec3 next = a.route.back();
        float length = planar(next, a.p);
        if (length < .0001f) { a.route.pop_back(); continue; }
        float step = std::min(budget, length);
        Vec3 start = a.p, delta = (next - start) * (1 / length);
        a.yaw = std::atan2(-delta.x, -delta.z);
        Vec3 landing = surface(start.x + delta.x * step, start.z + delta.z * step);
        if (!vhunt::animalWalkable(landing.x, landing.z, a.species)) {
            Vec3 slid = vhunt::resolveMove(start, landing, false, dt, nullptr, canWade);
            if (planar(slid, start) < step * .25f) {
                a.route.clear();
                if (a.state != Run) {
                    state(a, Idle);
                    a.pause = .5f;
                } else {
                    a.rethink = 0.f;
                }
                break;
            }
            landing = slid;
        }
        if (!space.open(a, start, landing)) {
            bool detour = false;
            if (planar(start, a.goal) > 3.f && a.route.size() < 512)
                for (float side : {1.f, -1.f}) {
                    float width = 2.3f * bodySpace(a.species) + .5f;
                    Vec3 p = surface(start.x + side * delta.z * width + .18f * delta.x,
                                     start.z - side * delta.x * width + .18f * delta.z);
                    if (clearGround(start, p, canWade) && space.open(a, start, p)) {
                        a.route.push_back(p);
                        detour = true;
                        break;
                    }
                }
            if (!detour) { a.route.clear(); state(a, Idle); a.pause = 1.5f; }
            break;
        }
        a.p = landing;
        space.moved(a, start);
        const float curWd = canWade ? vhunt::waterDepth(a.p.x, a.p.z) : 0.f;
        const bool inWaterNow = curWd > .04f;
        a.waterSplashTimer = std::max(0.f, a.waterSplashTimer - dt);
        if (inWaterNow && a.waterSplashTimer <= 0.f) {
            bool running = (a.state == Run);
            if (planar(a.p, eye) < 65.f) {
                float amp = std::clamp(.32f + .55f * curWd + (running ? .25f : 0.f), .25f, 1.f);
                animalSplashes.push_back({a.p, amp});
            }
            a.waterSplashTimer = running ? roll(rng, .32f, .52f) : roll(rng, .55f, .85f);
        }
        // Audible bush-crashing when living animals move through shrubs within ~65m of the hunter.
        a.bushSoundTimer = std::max(0.f, a.bushSoundTimer - dt);
        float bDens = inWaterNow ? 0.f : vhunt::bushDensity(a.p.x, a.p.z);
        if (bDens > .1f && a.bushSoundTimer <= 0.f) {
            bool running = (a.state == Run);
            const bool heavyBody = (a.species <= 2 || a.species == 5);
            if (planar(a.p, eye) < 65.f) {
                bool snap = heavyBody && (roll(rng, 0.f, 1.f) < (running ? .32f : .12f));
                float spAmp = (a.species == 3) ? .55f : (a.species == 4) ? .68f : (a.species == 5) ? 1.25f : 1.f;
                float amp = std::clamp(bDens * (running ? .95f : .55f) * spAmp, .20f, 1.f);
                brushEvents.push_back({a.p, amp, snap, true, true});
            }
            if ((heavyBody || (a.species == 4 && running)) && a.twigCooldown <= 0.f) {
                marks.push_back({a.p, a.yaw, 0.f, a.species, false, 0.f, BloodKind::LightFlesh, SignKind::BrokenTwig, false, 1.f, a.id});
                a.twigCooldown = roll(rng, running ? 3.5f : 7.f, running ? 7.f : 15.f);
            }
            a.bushSoundTimer = running ? .45f : .85f;
        }
        float spacing = (a.species == 3) ? 1.02f : traits[std::clamp(a.species, 0, 5)].stride;
        const bool isRunning = (a.state == Run);
        for (float along = spacing - a.stride; along <= step; along += spacing) {
            Vec3 foot = start + delta * along;
            float sideMag = (a.species == 3) ? 0.f : (a.species == 4) ? .035f : (a.species == 5) ? .14f : .07f;
            float offset = a.leftStep ? sideMag : -sideMag;
            foot = surface(foot.x + std::cos(a.yaw) * offset, foot.z - std::sin(a.yaw) * offset);
            if (!vhunt::inWater(foot.x, foot.z)) {
                float chance = groundTrackChance(foot, a.species, weather, protectedTrail, isRunning, a.woundedByPlayer);
                if (chance > 0.f && (chance >= .99f || roll(rng, 0.f, 1.f) < chance)) {
                    float trackScale = isRunning ? 1.15f : 1.0f;
                    marks.push_back({foot, a.yaw, 0, a.species, false, 0.f, BloodKind::LightFlesh, SignKind::Footprint, false, trackScale, a.id});
                }
            }
            a.leftStep = !a.leftStep;
        }
        a.stride = std::fmod(a.stride + step, spacing);
        if (step >= length) a.route.pop_back();
        budget -= step;
    }
    // Stuck watchdog: if Walk/Run makes minimal net progress over threshold, nudge toward clear ground & replan.
    const float stuckMinMove = (a.mobility < .7f) ? .15f : .25f;
    const float stuckLimit = (a.mobility < .7f) ? 2.4f : 1.4f;
    if (planar(a.p, a.progressOrigin) > stuckMinMove) {
        a.progressOrigin = a.p;
        a.stuckTimer = 0.f;
    } else if (a.state == Walk || a.state == Run) {
        a.stuckTimer += dt;
        if (a.stuckTimer >= stuckLimit) {
            Vec3 nudgeDir{};
            if (a.state == Run && planar(a.p, a.threat) > .5f) {
                float ang = std::atan2(a.p.z - a.threat.z, a.p.x - a.threat.x);
                nudgeDir = {std::cos(ang), 0.f, std::sin(ang)};
            } else {
                Vec3 n = vhunt::groundNormal(a.p.x, a.p.z);
                float dl = std::hypot(n.x, n.z);
                nudgeDir = (dl > .08f) ? Vec3{n.x / dl, 0.f, n.z / dl} : iron::direction(a.yaw + 1.2f, 0.f);
            }
            Vec3 escapeGoal = nearbyGround(a.p + nudgeDir * 3.0f);
            Vec3 old = a.p;
            float dEsc = planar(escapeGoal, a.p);
            if (dEsc > 1e-4f) {
                float step = std::min(std::max(.35f, speed * dt), dEsc);
                Vec3 delta = (escapeGoal - a.p) * (1.f / dEsc);
                Vec3 cand = vhunt::resolveMove(a.p, surface(a.p.x + delta.x * step, a.p.z + delta.z * step), false, dt, nullptr, canWade);
                if (planar(cand, a.p) > .05f && space.open(a, old, cand)) {
                    a.p = cand;
                    space.moved(a, old);
                }
            }
            a.route.clear();
            if (space.open(a, a.p, escapeGoal)) a.route.push_back(escapeGoal);
            a.rethink = 0.f;
            a.progressOrigin = a.p;
            a.stuckTimer = 0.f;
        }
    }
}

bool restPeriod(int species, float hour) {
    if (species == 2) return hour >= 8 && hour < 18;
    if (species == 3) return (hour >= 9 && hour < 16) || (hour >= 1 && hour < 4);
    if (species == 4) return hour >= 10.5f && hour < 16.5f;
    if (species == 5) return (hour >= 11.5f && hour < 15.f) || (hour >= 1.f && hour < 4.5f);
    return (hour >= 10 && hour < 16) || (hour >= 0 && hour < 4);
}
void planActivity(Animal& a, State intent, std::mt19937& rng, const AnimalSpace& space, const std::vector<Animal>& animals) {
    bool found = false;
    if (intent == Drink) {
        for (float offset : {0.f, 3.f, -3.f, 8.f, -8.f, 16.f, -16.f}) {
            Vec3 bank = vhunt::nearestWaterBank(a.forage.x + a.waterOffset, a.forage.z + a.waterOffset + offset);
            if (space.open(a, bank, bank) && navigate(a, bank)) { found = true; break; }
        }
    } else if (intent == Rest) {
        found = space.open(a, a.home, a.home) && navigate(a, a.home);
    } else {
        Vec3 center = a.forage;
        if (intent == Feed && a.mateNeed > .68f && a.species <= 2) {
            // High mateNeed gently pulls adults toward compatible herd/opposite-sex animals.
            int wantSpecies = (a.species == 0) ? 1 : (a.species == 1) ? 0 : 2;
            float bestD = 260.f;
            for (const auto& mate : animals) {
                if (&mate == &a || mate.state == Fall || mate.recovered || mate.species != wantSpecies) continue;
                float d = planar(a.p, mate.p);
                if (d > 14.f && d < bestD) { bestD = d; center = mate.p; }
            }
        } else if (a.group && intent == Feed) {
            for (const auto& mate : animals) {
                if (&mate != &a && mate.group == a.group && mate.state == Feed && planar(mate.p, center) < 18.f) {
                    center = (mate.p + center) * .5f;
                    break;
                }
            }
        }
        float radius = (a.species == 3) ? 5.f : (a.species == 4) ? 9.f : (a.species == 2) ? 10.f : 11.f;
        for (int i = 0; i < 8 && !found; ++i) {
            float x = center.x + roll(rng, -radius, radius), z = center.z + roll(rng, -radius, radius);
            Vec3 p = surface(x, z);
            found = space.open(a, p, p) && navigate(a, p);
        }
    }
    if (found) {
        a.intent = intent;
        state(a, Walk);
    } else {
        state(a, Idle);
        a.pause = 2;
        a.intent = Idle;
    }
}
void flee(Animal& a, Vec3 threatPos, float dt, std::vector<Mark>& marks, AnimalSpace& space,
          const Weather& weather, Vec3 eye, std::vector<BrushStepEvent>& brushEvents,
          std::vector<WaterSplashEvent>& animalSplashes, std::mt19937& rng,
          bool protectedTrail = false) {
    if (!a.emigrating && a.species == 3 && planar(a.p, a.home) < .55f && planar(threatPos, a.home) > 3.f) {
        a.fear = 0.f;
        a.suspicion = std::min(a.suspicion, .25f);
        a.route.clear();
        startLayDown(a);
        return;
    }
    const bool starting = a.state != Run;
    state(a, Run);
    a.rethink -= dt;
    // Do NOT discard a valid, progressing flight route every 2.2s (prevents slow wounded animals
    // from circling on grid anchors); only re-plan when empty, blocked, or threat intercepts ahead.
    bool routeNeedsReplan = starting || a.route.empty();
    if (!routeNeedsReplan && a.rethink <= 0.f) {
        a.rethink = 2.2f;
        Vec3 wp = a.route.back();
        bool threatBlocked = !a.emigrating && planar(threatPos, wp) + 1.5f < planar(threatPos, a.p) && planar(threatPos, a.p) < 45.f;
        bool pathBlocked = !vhunt::animalWalkable(wp.x, wp.z, a.species);
        if (threatBlocked || pathBlocked) routeNeedsReplan = true;
    }
    if (routeNeedsReplan) {
        a.rethink = 2.2f;
        bool found = false;
        if (a.emigrating && planar(a.p, a.home) > 2.f) {
            float angToExit = std::atan2(a.home.z - a.p.z, a.home.x - a.p.x);
            float hop = std::min(40.f, planar(a.p, a.home));
            auto stepGoal = nearbyGround({
                std::clamp(a.p.x + hop * std::cos(angToExit), 2.f - vhunt::playLimit, vhunt::playLimit - 2.f),
                0.f,
                std::clamp(a.p.z + hop * std::sin(angToExit), 2.f - vhunt::playLimit, vhunt::playLimit - 2.f)
            });
            found = planar(stepGoal, a.p) > 1.5f && navigate(a, stepGoal);
        }
        if (!found && a.displaced && planar(a.p, a.home) > 6.f && planar(threatPos, a.home) > planar(threatPos, a.p)) {
            // Head toward the newly relocated safe distant sector.
            float angToHome = std::atan2(a.home.z - a.p.z, a.home.x - a.p.x);
            float hop = std::min(36.f, planar(a.p, a.home));
            auto stepGoal = nearbyGround({
                std::clamp(a.p.x + hop * std::cos(angToHome), 4.f - vhunt::playLimit, vhunt::playLimit - 4.f),
                0.f,
                std::clamp(a.p.z + hop * std::sin(angToHome), 4.f - vhunt::playLimit, vhunt::playLimit - 4.f)
            });
            found = planar(stepGoal, a.p) > 2.f && navigate(a, stepGoal);
        }
        if (!found && (a.species == 3 || a.species == 2) && planar(a.p, a.home) > .8f && planar(threatPos, a.home) > planar(threatPos, a.p))
            found = navigate(a, a.home);
        const float angle = std::atan2(a.p.z - threatPos.z, a.p.x - threatPos.x);
        for (float turn : {0.f, .45f, -.45f, .95f, -.95f, 1.45f, -1.45f, 2.1f, -2.1f}) {
            if (found) break;
            auto target = nearbyGround({
                std::clamp(a.p.x + 24.f * std::cos(angle + turn), 4.f - vhunt::playLimit, vhunt::playLimit - 4.f),
                0.f,
                std::clamp(a.p.z + 24.f * std::sin(angle + turn), 4.f - vhunt::playLimit, vhunt::playLimit - 4.f)
            });
            found = planar(target, a.p) > 3.f && planar(target, threatPos) > planar(a.p, threatPos) - 2.f && navigate(a, target);
        }
        if (!found) {
            // Never freeze in Run with an empty route: steer away from threat / downhill toward walkable ground.
            Vec3 away{std::cos(angle), 0.f, std::sin(angle)};
            Vec3 fallback = nearbyGround({
                std::clamp(a.p.x + away.x * 10.f, 4.f - vhunt::playLimit, vhunt::playLimit - 4.f),
                0.f,
                std::clamp(a.p.z + away.z * 10.f, 4.f - vhunt::playLimit, vhunt::playLimit - 4.f)
            });
            if (planar(fallback, a.p) > .5f) {
                a.goal = fallback;
                a.route.push_back(fallback);
            }
        }
    }
    Vec3 before = a.p;
    move(a, traits[a.species].run * a.mobility * (1.f - .35f * a.fatigue) * (.55f + .45f * a.breath),
         dt, marks, space, weather, eye, brushEvents, animalSplashes, rng, protectedTrail);
    a.fledDist += planar(a.p, before);
}

struct Senses { float sight, hearing, scent, reaction; };
// Realistic hunting detection ranges (standing clear daylight / brisk walk / direct downwind plume).
constexpr Senses senses[] = {
    {110.f, 62.f, 150.f, 1.8f}, // 0: Stag
    {100.f, 58.f, 145.f, 2.1f}, // 1: Doe
    { 68.f, 52.f, 155.f, 1.6f}, // 2: Boar
    { 46.f, 44.f, 110.f, 2.8f}, // 3: Rabbit
    { 92.f, 74.f, 140.f, 2.5f}, // 4: Red Fox
    { 72.f, 66.f, 185.f, 1.5f}  // 5: Brown Bear
};

void sampleUndergrowth(Vec3 foot, const std::vector<Mark>& marks, float& brushDensity, float& twigRisk) {
    brushDensity = .30f;
    twigRisk = .04f;
    Vec3 bank = vhunt::nearestWaterBank(foot.x, foot.z);
    float bankDist = planar(foot, bank);
    if (bankDist < 7.f) {
        float reed = 1.f - bankDist / 7.f;
        brushDensity = std::max(brushDensity, .45f + .40f * reed);
        twigRisk += .12f * reed;
    }
    Vec3 probeOrigin{foot.x, foot.y + .75f, foot.z};
    int treeHits = 0;
    for (int i = 0; i < 8; ++i) {
        float a = i * (iron::pi * .25f);
        Vec3 probeEnd{foot.x + 6.5f * std::cos(a), foot.y + .75f, foot.z + 6.5f * std::sin(a)};
        if (vhunt::trunkContact(probeOrigin, probeEnd) <= 1.f) ++treeHits;
    }
    if (treeHits > 0) {
        float canopy = std::min(1.f, float(treeHits) / 3.f);
        brushDensity = std::max(brushDensity, .55f + .45f * canopy);
        twigRisk += .32f * canopy;
    }
    for (const auto& m : marks) {
        if (m.kind == SignKind::BrokenTwig && planar(foot, m.p) < 3.5f) {
            brushDensity = std::max(brushDensity, .85f);
            twigRisk = std::min(1.f, twigRisk + .45f);
            break;
        }
    }
}

float evidence(const Animal& a, Vec3 observer, float moveSpeed, Stance stance, const Weather& w,
               float noise, float noiseRadius, float brushNoise, float brushNoiseRange, float playerCover) {
    const auto& skill = senses[std::clamp(a.species, 0, 5)];
    Vec3 offset = observer - a.p;
    float dist = std::max(.01f, planar(observer, a.p));
    if (noise > 0 && dist < noiseRadius * (1.f - .18f * w.rain)) return 3.f;
    if (dist > 200.f) return 0;
    Vec3 unit{offset.x / dist, 0, offset.z / dist};
    const float stanceHear = (stance == Stance::Prone) ? .18f
                           : (stance == Stance::Crouching) ? .40f
                                                           : 1.f;
    const float stanceSight = (stance == Stance::Prone) ? .22f
                            : (stance == Stance::Crouching) ? .52f
                                                            : 1.f;
    const bool moving = moveSpeed > .05f;
    const float speedHear = moving ? std::clamp(moveSpeed / 2.4f, .18f, 1.f) : 0.f;
    float hearing = skill.hearing * stanceHear * (1 - .48f * w.rain - .15f * w.gust);
    float heard = moving ? (2.3f * speedHear * saturate(1 - dist / std::max(.5f, hearing))) : 0.f;
    if (brushNoise > 0.f && brushNoiseRange > 0.f) {
        float brushReach = brushNoiseRange * (1.f - .42f * w.rain - .15f * w.gust);
        if (dist < brushReach) {
            float brushHeard = 1.85f * brushNoise * saturate(1.f - dist / std::max(1.f, brushReach));
            heard = std::max(heard, brushHeard);
        }
    }
    float wind = planar({}, w.wind);
    float downwind = -dot(unit, w.wind) / std::max(.01f, wind);
    // Steady wind stretches downwind scent plume; gusts narrow and slightly sway the cone.
    float gustSway = .04f * w.gust * std::sin(a.time * 1.6f + float(a.id));
    float plumeThresh = .82f + .04f * w.gust + gustSway;
    float plume = saturate((downwind - plumeThresh) / .14f);
    float scentRange = skill.scent * (.65f + .50f * saturate(wind / 3.2f)) * (1 - .28f * w.rain);
    float upwindScent = (dist < 6.f) ? (.45f * (1.f - dist / 6.f)) : 0.f;
    float scent = std::max(upwindScent, 2.15f * plume * saturate(wind / .55f) * saturate(1 - dist / scentRange));
    Vec3 gaze = iron::direction(a.yaw, 0);
    float aspect = saturate((dot(gaze, unit) + 1.f) * .5f);
    float motionSight = 1.f + .15f * std::clamp(moveSpeed / 2.4f, 0.f, 1.f);
    float coverScale = 1.f - (stance == Stance::Prone ? .42f : stance == Stance::Crouching ? .26f : .10f) * playerCover;
    float sight = skill.sight * (.45f + .55f * w.daylight) * (1 - .57f * w.fog) * (1 - .23f * w.rain);
    sight *= std::lerp(.18f, 1.f, aspect) * stanceSight * motionSight * coverScale;
    float seen = 0;
    if (dist < sight) {
        Vec3 eyes = a.p + Vec3{0, traits[a.species].shape.y * 1.6f, 0};
        if (clearSight(eyes, observer) && vhunt::trunkContact(eyes, observer) > 1.f)
            seen = 2.15f * saturate(1 - dist / sight);
    }
    return std::max({seen, heard, scent}) + .12f * std::min(seen, std::max(heard, scent));
}

std::vector<std::uint32_t> collectProtectedIds(std::uint32_t trackedAnimalId,
                                               const std::array<RecentTracked, 2>& recentTrackedIds,
                                               const std::vector<Animal>& animals) {
    std::vector<std::uint32_t> ids;
    auto pushUnique = [&ids](std::uint32_t id) {
        if (id != 0 && std::find(ids.begin(), ids.end(), id) == ids.end()) ids.push_back(id);
    };
    pushUnique(trackedAnimalId);
    for (const auto& r : recentTrackedIds) {
        if (r.animalId != 0 && r.remainingSec > 0.f) pushUnique(r.animalId);
    }
    for (const auto& a : animals) {
        if (a.woundedByPlayer) pushUnique(a.id);
    }
    return ids;
}

// Per-species fair mark cap (max 650/species, 3600 total) so high-density rabbits never
// evict Stag/Doe/Boar/Fox/Bear trails; actively tracked, recently tracked (180s grace),
// AND player-wounded animal trails receive 4x erosion lifetime and strict immunity from cap eviction.
void pruneMarks(std::vector<Mark>& marks, std::uint32_t trackedAnimalId,
                const std::array<RecentTracked, 2>& recentTrackedIds, const std::vector<Animal>& animals) {
    const auto protectedIds = collectProtectedIds(trackedAnimalId, recentTrackedIds, animals);
    auto isProtected = [&protectedIds](const Mark& m) {
        if (m.animalId == 0 || protectedIds.empty()) return false;
        return std::find(protectedIds.begin(), protectedIds.end(), m.animalId) != protectedIds.end();
    };
    std::erase_if(marks, [&](const Mark& m) {
        const SignKind resolved = m.blood ? SignKind::Blood : m.kind;
        return m.age + m.weathering > ::reserve::markLifetime(resolved, isProtected(m));
    });
    constexpr int kMaxPerSpecies = 650;
    std::array<int, 6> counts{};
    for (const auto& m : marks) {
        if (!isProtected(m)) counts[std::clamp(m.species, 0, 5)]++;
    }
    for (int sp = 0; sp < 6; ++sp) {
        int excess = counts[sp] - kMaxPerSpecies;
        if (excess <= 0) continue;
        // Evict oldest non-protected, non-blood footprints of this species first.
        std::erase_if(marks, [&](const Mark& m) {
            if (excess <= 0) return false;
            if (!isProtected(m) && std::clamp(m.species, 0, 5) == sp && !m.blood && m.kind == SignKind::Footprint) {
                --excess;
                return true;
            }
            return false;
        });
        if (excess > 0) {
            std::erase_if(marks, [&](const Mark& m) {
                if (excess <= 0) return false;
                if (!isProtected(m) && std::clamp(m.species, 0, 5) == sp && !m.blood) {
                    --excess;
                    return true;
                }
                return false;
            });
        }
    }
    if (marks.size() > 3600) {
        int over = int(marks.size()) - 3600;
        std::erase_if(marks, [&](const Mark& m) {
            if (over <= 0) return false;
            if (!isProtected(m)) {
                --over;
                return true;
            }
            return false;
        });
    }
}

void seedTracksForAnimal(const Animal& a, std::vector<Mark>& marks, std::mt19937& rng) {
    Vec3 from = a.home;
    Vec3 to = a.p;
    float dist = planar(from, to);
    if (vhunt::walkable(from.x, from.z)) {
        float bedScale = (a.species == 3) ? .45f : (a.species == 4) ? .58f : (a.species == 2) ? .90f : (a.species == 5) ? 1.35f : 1.10f;
        marks.push_back({from, a.yaw, roll(rng, 20.f, 85.f), a.species, false, 0.f,
                         BloodKind::LightFlesh, SignKind::Bed, false, bedScale, a.id});
    }
    if (dist > 1.5f) {
        Vec3 dir = (to - from) * (1.f / dist);
        float trailYaw = std::atan2(-dir.x, -dir.z);
        int steps = std::clamp(int(dist / 2.6f), 3, 9);
        for (int s = 1; s <= steps; ++s) {
            float frac = float(s) / float(steps + 1);
            Vec3 pt = surface(from.x + dir.x * dist * frac, from.z + dir.z * dist * frac);
            if (!vhunt::walkable(pt.x, pt.z)) continue;
            float age = std::lerp(75.f, 6.f, frac);
            marks.push_back({pt, trailYaw, age, a.species, false, 0.f,
                             BloodKind::LightFlesh, SignKind::Footprint, false, 1.f, a.id});
            if (s == steps / 2) {
                marks.push_back({pt, trailYaw, age + 4.f, a.species, false, 0.f,
                                 BloodKind::LightFlesh, SignKind::Droppings, false, 1.f, a.id});
            } else if ((a.species <= 2 || a.species == 5) && s == steps) {
                marks.push_back({pt, trailYaw, age + 2.f, a.species, false, 0.f,
                                 BloodKind::LightFlesh, SignKind::BrokenTwig, false, 1.f, a.id});
            }
        }
    }
}

void pushWound(Animal& a, Vec3 localPos, float radius) {
    a.wounds[a.woundCursor] = {localPos, a.state, a.time, radius};
    a.woundCursor = (a.woundCursor + 1) % Animal::maxWounds;
    a.woundCount = std::min(a.woundCount + 1, Animal::maxWounds);
}

void registerLegacyInjury(Animal& a) {
    a.trauma = saturate(a.trauma + .28f + .50f * (1 - a.vitality));
    a.bleed = std::min(.15f, a.bleed + .012f + .082f * a.trauma * a.trauma);
    a.breath = std::max(.1f, a.breath - .22f - .20f * a.trauma);
    a.clot = 0;
    a.drip = 0;
    a.fear = 12;
}

void condition(Animal& a, float dt, std::vector<Mark>& marks, std::mt19937& rng) {
    bool running = a.state == Run, resting = a.state == Rest;
    a.fatigue = saturate(a.fatigue + dt * (running ? .037f : resting ? -.056f : -.014f));
    float breathGoal = saturate(1.f - .53f * a.trauma - .25f * a.fatigue);
    a.breath += (breathGoal - a.breath) * std::min(1.f, dt * (running ? .13f : .24f));
    if (a.trauma == 0 && a.bleed == 0 && a.circulation == 1 && a.residualBloodTimer <= 0.f) return;
    if (a.bleed > 0) {
        const float prevBleed = a.bleed;
        // Severe arterial/lung hemorrhage resists clotting; flesh wounds clot normally.
        float vitalClotScale = (a.bloodKind == BloodKind::HeavyArterial) ? 0.12f
                             : (a.bloodKind == BloodKind::FrothyLung)    ? 0.28f
                             : (a.bloodKind == BloodKind::DarkVisceral)  ? 0.50f
                                                                         : 1.0f;
        a.clot = saturate(a.clot + dt * (.035f + .12f * a.vitality) * (running ? .52f : 1.f) * vitalClotScale);
        a.circulation = saturate(a.circulation - dt * a.bleed);
        a.bleed = std::max(0.f, a.bleed - dt * a.clot * (.00035f + .004f * a.vitality) * vitalClotScale);
        a.drip -= dt;
        if (a.drip <= 0 && a.bleed > .001f) {
            if (!vhunt::inWater(a.p.x, a.p.z)) {
                marks.push_back({a.p, a.yaw, 0, a.species, true, 0.f, a.bloodKind, SignKind::Blood, false, 1.f, a.id});
            }
            // Natural bleed-proportional drip spacing with +/-18% organic jitter
            // (arterial/lung ~4-7m, liver/gut ~7-12m, flesh ~10-15m at Run).
            a.drip = std::clamp(.055f / std::max(.001f, a.bleed), .85f, 3.4f) * roll(rng, .82f, 1.18f);
        }
        // Start a 22s faint residual spotting tail (2-3 drops spaced 4.5-6.5s) once hemorrhage clots off.
        if (a.woundedByPlayer && prevBleed > .001f && a.bleed <= .001f) {
            a.residualBloodTimer = 22.f;
            a.drip = std::min(a.drip, roll(rng, 4.5f, 6.5f));
        }
    } else {
        if (a.woundedByPlayer && a.residualBloodTimer > 0.f) {
            a.residualBloodTimer = std::max(0.f, a.residualBloodTimer - dt);
            a.drip -= dt;
            if (a.drip <= 0.f && !vhunt::inWater(a.p.x, a.p.z)) {
                marks.push_back({a.p, a.yaw, 0, a.species, true, 0.f, a.bloodKind, SignKind::Blood, false, .62f, a.id});
                a.drip = roll(rng, 4.5f, 6.5f);
            }
        }
        a.circulation = saturate(a.circulation + dt * (resting ? .007f : .002f));
        a.trauma = std::max(0.f, a.trauma - dt * (resting ? .012f : .003f));
    }
    a.health = saturate(a.circulation - .20f * a.trauma);
}

Vec3 nearbyGround(Vec3 center) {
    if (vhunt::walkable(center.x, center.z)) return surface(center.x, center.z);
    for (float radius = 1; radius <= 12; radius += 1.f)
        for (int i = 0; i < 8; ++i) {
            float a = i * iron::pi / 4;
            Vec3 p = surface(center.x + radius * std::cos(a), center.z + radius * std::sin(a));
            if (vhunt::walkable(p.x, p.z)) return p;
        }
    for (float radius = 15; radius <= 80; radius += 5.f)
        for (int i = 0; i < 12; ++i) {
            float a = i * iron::pi / 6;
            Vec3 p = surface(center.x + radius * std::cos(a), center.z + radius * std::sin(a));
            if (vhunt::walkable(p.x, p.z)) return p;
        }
    return vhunt::nearestWaterBank(center.x, center.z);
}

// Permanently relocate a startled or wounded animal to a safe distant sector away from threat.
void relocateFromThreat(Animal& a, Vec3 threat, std::mt19937& rng, bool wounded) {
    float awayAng = std::atan2(a.p.z - threat.z, a.p.x - threat.x);
    float distGoal = (a.species == 3) ? roll(rng, 45.f, 85.f) : roll(rng, 165.f, 310.f);
    constexpr float bound = vhunt::playLimit - 35.f;

    Vec3 bestBed = a.home;
    float bestScore = -1e9f;
    for (float turn : {0.f, .42f, -.42f, .88f, -.88f, 1.32f, -1.32f}) {
        float ang = awayAng + turn;
        Vec3 cand = nearbyGround({
            std::clamp(a.p.x + distGoal * std::cos(ang), -bound, bound),
            0.f,
            std::clamp(a.p.z + distGoal * std::sin(ang), -bound, bound)
        });
        float fromThreat = planar(cand, threat);
        float coverBonus = 0.f;
        if (wounded) {
            // Wounded game strongly prefers dense wooded cover to bed down.
            Vec3 probe{cand.x, cand.y + .75f, cand.z};
            for (int k = 0; k < 4; ++k) {
                float pa = k * (iron::pi * .5f);
                if (vhunt::trunkContact(probe, {cand.x + 7.f * std::cos(pa), cand.y + .75f, cand.z + 7.f * std::sin(pa)}) <= 1.f)
                    coverBonus += 35.f;
            }
        }
        float score = fromThreat + coverBonus - std::abs(turn) * 40.f;
        if (score > bestScore) {
            bestScore = score;
            bestBed = cand;
        }
    }

    float flankAng = roll(rng, -iron::pi, iron::pi);
    float forageOff = (a.species == 3) ? 8.f : 18.f;
    Vec3 newForage = nearbyGround({
        std::clamp(bestBed.x + forageOff * std::cos(flankAng), -bound, bound),
        0.f,
        std::clamp(bestBed.z + forageOff * std::sin(flankAng), -bound, bound)
    });

    a.home = a.nativeHome = bestBed;
    a.forage = a.nativeForage = newForage;
    a.migrationGoal = newForage;
    a.displaced = true;
    a.waryTimer = std::max(a.waryTimer, roll(rng, 180.f, 360.f));
    a.fleeDistGoal = distGoal;
    a.fledDist = 0.f;
    a.fear = std::max(a.fear, (a.species == 3) ? 12.f : 26.f);
    if (wounded) a.shelterNeed = 1.f;
}

Vec3 pickMigrationPoint(const Animal& a, std::mt19937& rng) {
    static constexpr std::array<Vec3, 15> clearings{{
        {-5, 0, -8}, {-101, 0, 82}, {96, 0, -116}, {147, 0, 98}, {-162, 0, -95},
        {-358, 0, -390}, {349, 0, -354}, {-499, 0, 287}, {366, 0, 405},
        {-601, 0, -611}, {595, 0, -554}, {-611, 0, 587}, {616, 0, 602},
        {95, 0, -626}, {-139, 0, 611}
    }};
    constexpr float bound = vhunt::playLimit - 45.f;
    // Rabbits stay near their warren; larger game slowly drift across nearby meadows/ridges.
    if (a.species == 3) {
        float ang = roll(rng, -iron::pi, iron::pi);
        float d = roll(rng, 10.f, 24.f);
        return nearbyGround({std::clamp(a.nativeHome.x + d * std::cos(ang), -bound, bound), 0.f,
                             std::clamp(a.nativeHome.z + d * std::sin(ang), -bound, bound)});
    }
    if (roll(rng, 0.f, 1.f) < .55f) {
        Vec3 best = a.forage;
        float bestScore = -1e9f;
        for (const auto& c : clearings) {
            float d = planar(a.p, c);
            if (d < 60.f || d > 280.f) continue;
            if (a.waryTimer > 0.f && planar(c, a.threat) < 140.f) continue;
            float score = roll(rng, 0.f, 80.f) - std::abs(d - 140.f) * .35f;
            if (score > bestScore) { bestScore = score; best = c; }
        }
        if (bestScore > -1e8f) return nearbyGround(best);
    }
    float ang = roll(rng, -iron::pi, iron::pi);
    float dist = roll(rng, 85.f, 185.f);
    Vec3 cand = nearbyGround({std::clamp(a.p.x + dist * std::cos(ang), -bound, bound), 0.f,
                              std::clamp(a.p.z + dist * std::sin(ang), -bound, bound)});
    if (a.waryTimer > 0.f && planar(cand, a.threat) < 120.f) return a.forage;
    return cand;
}
Vec3 pickBoundaryExit(const Animal& a, Vec3 threat) {
    constexpr float edgeCoord = vhunt::playLimit - 5.f;
    constexpr float perpLim = vhunt::playLimit - 40.f;
    std::array<Vec3, 4> cands{{
        {-edgeCoord, 0.f, std::clamp(a.p.z, -perpLim, perpLim)},
        { edgeCoord, 0.f, std::clamp(a.p.z, -perpLim, perpLim)},
        {std::clamp(a.p.x, -perpLim, perpLim), 0.f, -edgeCoord},
        {std::clamp(a.p.x, -perpLim, perpLim), 0.f,  edgeCoord}
    }};
    int bestEdge = 0;
    float bestScore = -1e9f;
    for (int e = 0; e < 4; ++e) {
        float dist = planar(a.p, cands[e]);
        float awayGain = planar(cands[e], threat) - planar(a.p, threat);
        float score = -dist + .55f * awayGain;
        if (score > bestScore) { bestScore = score; bestEdge = e; }
    }
    Vec3 base = cands[bestEdge];
    // Find a dry walkable point strictly within the departure band (|x| or |z| >= playLimit - 10)
    for (float off = 0.f; off <= 80.f; off += 6.f) {
        for (float sign : {1.f, -1.f}) {
            Vec3 p = base;
            if (bestEdge < 2) p.z = std::clamp(base.z + sign * off, -perpLim, perpLim);
            else              p.x = std::clamp(base.x + sign * off, -perpLim, perpLim);
            if (vhunt::walkable(p.x, p.z)) return surface(p.x, p.z);
            if (off == 0.f) break;
        }
    }
    return nearbyGround(base);
}

void triggerEmigration(Animal& a, std::vector<Animal>& animals) {
    if (a.species == 5 || a.woundedByPlayer || a.trauma > .05f || a.emigrating) return;
    Vec3 exitPt = pickBoundaryExit(a, a.threat);
    auto markEmigrating = [&](Animal& target) {
        target.panic = std::max(target.panic, 1.f);
        target.emigrating = true;
        target.displaced = true;
        target.fear = std::max(target.fear, 35.f);
        target.home = target.nativeHome = exitPt;
        target.forage = target.nativeForage = target.migrationGoal = exitPt;
        target.route.clear();
        target.rethink = 0.f;
    };
    markEmigrating(a);
    if (a.group != 0) {
        for (auto& mate : animals) {
            if (&mate == &a || mate.state == Fall || mate.recovered) continue;
            if (mate.group == a.group && !mate.woundedByPlayer && mate.trauma <= .05f &&
                !mate.emigrating && planar(mate.p, a.p) < 45.f) {
                mate.threat = a.threat;
                markEmigrating(mate);
            }
        }
    }
}

void spawnImmigrantPack(const PendingPack& pack, Vec3 eye, std::vector<Animal>& animals,
                        std::uint32_t& nextAnimalId, std::mt19937& rng) {
    if (pack.species == 5) return; // Solitary trophy Brown Bear never immigrates/re-spawns.
    std::array<int, 3> candEdges{};
    int nCand = 0;
    for (int e = 0; e < 4; ++e) if (e != pack.departedEdge) candEdges[nCand++] = e;
    int entryEdge = candEdges[std::uniform_int_distribution<int>(0, nCand - 1)(rng)];

    constexpr float spawnCoord = vhunt::playLimit - 14.f;
    constexpr float perpLim = vhunt::playLimit - 100.f;
    Vec3 entryCenter{};
    bool foundEntry = false;
    for (int attempt = 0; attempt < 24 && !foundEntry; ++attempt) {
        int e = (attempt < 16) ? entryEdge : candEdges[attempt % nCand];
        float perp = roll(rng, -perpLim, perpLim);
        Vec3 raw = (e == 0) ? Vec3{-spawnCoord, 0.f, perp}
                 : (e == 1) ? Vec3{ spawnCoord, 0.f, perp}
                 : (e == 2) ? Vec3{perp, 0.f, -spawnCoord}
                            : Vec3{perp, 0.f,  spawnCoord};
        Vec3 cand = nearbyGround(raw);
        if (planar(cand, eye) < 220.f) continue;
        bool room = std::all_of(animals.begin(), animals.end(), [&](const Animal& b) {
            return b.recovered || planar(cand, b.p) > 8.f;
        });
        if (room) { entryCenter = cand; entryEdge = e; foundEntry = true; }
    }
    if (!foundEntry) {
        float fx = (eye.x >= 0.f) ? -spawnCoord : spawnCoord;
        float fz = (eye.z >= 0.f) ? -320.f : 320.f;
        entryCenter = nearbyGround({fx, 0.f, fz});
    }

    // Inward destination 200-340m inside the reserve away from the entry border.
    Vec3 inwardDir = (entryEdge == 0) ? Vec3{1.f, 0.f, 0.f}
                   : (entryEdge == 1) ? Vec3{-1.f, 0.f, 0.f}
                   : (entryEdge == 2) ? Vec3{0.f, 0.f, 1.f}
                                      : Vec3{0.f, 0.f, -1.f};
    Vec3 lateralDir{-inwardDir.z, 0.f, inwardDir.x};
    float inDist = roll(rng, 200.f, 340.f);
    float latOff = roll(rng, -110.f, 110.f);
    constexpr float inLim = vhunt::playLimit - 80.f;
    Vec3 goalPatch = nearbyGround({
        std::clamp(entryCenter.x + inwardDir.x * inDist + lateralDir.x * latOff, -inLim, inLim),
        0.f,
        std::clamp(entryCenter.z + inwardDir.z * inDist + lateralDir.z * latOff, -inLim, inLim)
    });
    if (planar(goalPatch, eye) < 150.f) {
        goalPatch = nearbyGround({
            std::clamp(entryCenter.x + inwardDir.x * 180.f, -inLim, inLim),
            0.f,
            std::clamp(entryCenter.z + inwardDir.z * 180.f, -inLim, inLim)
        });
    }

    int maxGroup = 0;
    for (const auto& existing : animals) maxGroup = std::max(maxGroup, std::max(existing.group, existing.natalGroup));
    int packGroup = (pack.count > 1) ? (maxGroup + 1) : 0;
    int sp = std::clamp(pack.species, 0, 4);
    int nSpawn = std::clamp(pack.count, 1, 6);
    float coverDist = (sp == 3) ? 8.f : (sp == 4) ? 14.f : (sp == 2) ? 22.f : 18.f;

    for (int i = 0; i < nSpawn; ++i) {
        Animal a{};
        a.id = nextAnimalId++;
        a.species = sp;
        float ang = float(i) * 2.399963f;
        Vec3 pos = entryCenter;
        for (int j = 0; j < 20; ++j) {
            float rad = (i == 0 && j == 0) ? 0.f : (2.2f + 1.1f * float(j));
            Vec3 cand = nearbyGround(entryCenter + iron::direction(ang + float(j) * 1.4f, 0.f) * rad);
            bool room = std::all_of(animals.begin(), animals.end(), [&](const Animal& b) {
                return b.recovered || planar(cand, b.p) > bodySpace(sp) + bodySpace(b.species) + .8f;
            });
            if (room) { pos = cand; break; }
        }
        Vec3 offset = iron::direction(ang, 0.f) * (sp == 3 ? 3.5f : 7.f);
        a.p = a.goal = a.progressOrigin = pos;
        a.forage = a.nativeForage = a.migrationGoal = nearbyGround(goalPatch + offset);
        a.home = a.nativeHome = nearbyGround(goalPatch + inwardDir * coverDist + offset);
        a.group = a.natalGroup = packGroup;
        a.solitaryBoar = (sp == 2 && nSpawn == 1);
        a.waterOffset = roll(rng, -9.f, 9.f);
        a.yaw = std::atan2(-inwardDir.x, -inwardDir.z);
        a.thirst = roll(rng, .08f, .45f);
        a.nerve = roll(rng, .85f, 1.13f);
        a.vitality = roll(rng, .15f, .93f);
        a.hunger = roll(rng, .35f, .68f);
        a.scatTimer = roll(rng, 18.f, 68.f);
        a.twigCooldown = roll(rng, 4.f, 18.f);
        a.callTimer = roll(rng, 12.f, 48.f);
        a.shelterNeed = roll(rng, .05f, .30f);
        a.mateNeed = roll(rng, .10f, .50f);
        a.migrationTimer = roll(rng, 150.f, 260.f);
        a.intent = Feed;
        if (navigate(a, a.forage)) {
            a.state = Walk;
        } else {
            a.state = Idle;
            a.pause = roll(rng, 1.f, 3.f);
        }
        animals.push_back(std::move(a));
    }
}
} // namespace

float markLifetime(SignKind kind, bool protectedMark) {
    float base = 360.f;
    switch (kind) {
        case SignKind::Blood:      base = 720.f; break;
        case SignKind::Bed:        base = 780.f; break;
        case SignKind::Droppings:  base = 540.f; break;
        case SignKind::BrokenTwig: base = 480.f; break;
        case SignKind::Footprint:
        default:                   base = 360.f; break;
    }
    if (protectedMark) base *= 4.0f;
    return base;
}

bool Sim::isProtectedTrackAnimal(std::uint32_t animalId) const {
    if (animalId == 0) return false;
    if (trackedAnimalId == animalId) return true;
    for (const auto& r : recentTrackedIds) {
        if (r.animalId == animalId && r.remainingSec > 0.f) return true;
    }
    for (const auto& a : animals) {
        if (a.id == animalId && a.woundedByPlayer) return true;
    }
    return false;
}

const char* signKindName(SignKind kind) {
    switch (kind) {
        case SignKind::Footprint:  return "Tracks";
        case SignKind::Droppings:  return "Droppings";
        case SignKind::BrokenTwig: return "Broken Twig";
        case SignKind::Bed:        return "Bedding";
        case SignKind::Blood:      return "Blood Trail";
    }
    return "Sign";
}

const char* speciesName(int species) {
    switch (species) {
        case 0: return "Red Stag";
        case 1: return "Red Hind";
        case 2: return "Wild Boar";
        case 3: return "Rabbit";
        case 4: return "Red Fox";
        case 5: return "Brown Bear";
        default: return "Wildlife";
    }
}

float planar(Vec3 a, Vec3 b) { return std::hypot(a.x - b.x, a.z - b.z); }

void advanceShot(Shot& shot, const Weather& weather, float dt) {
    auto relative = shot.v - weather.wind;
    float baseDrag = shot.drag > 0.f ? shot.drag : profiles.at(shot.profile).resistance;
    float drag = baseDrag * (1.f + .18f * weather.rain);
    float damp = std::min(0.95f, iron::length(relative) * drag * dt);
    shot.v = shot.v - relative * damp;
    shot.v.y -= 9.81f * dt;
    shot.p = shot.p + shot.v * dt;
}

void Sim::fire(Vec3 eye, Vec3 dir, int gear) {
    if (cooldown > 0) return;
    auto& kit = kits.at(gear);
    if (!kit.rounds) return;
    const auto& profile = profiles.at(gear);
    --kit.rounds;
    cooldown = profile.delay;
    fireBallistic(eye, dir, defaultAmmoForGear(gear), gear);
}

void Sim::fireBallistic(Vec3 muzzlePos, Vec3 muzzleDir, AmmoType ammo, int gear) {
    const auto& spec = ballisticSpec(ammo);
    int prof = (gear >= 0 && gear < int(profiles.size())) ? gear : int(spec.weapon);

    float dirLen = iron::length(muzzleDir);
    Vec3 fwd = dirLen > 1e-6f ? (muzzleDir * (1.f / dirLen)) : Vec3{0, 0, -1};
    Vec3 upRef = std::abs(fwd.y) < 0.9f ? Vec3{0, 1, 0} : Vec3{1, 0, 0};
    Vec3 right = cross3(fwd, upRef);
    float rLen = iron::length(right);
    right = rLen > 1e-6f ? (right * (1.f / rLen)) : Vec3{1, 0, 0};
    Vec3 up = cross3(right, fwd);

    noise = std::max(noise, 0.35f);
    noiseRadius = std::max(noiseRadius, spec.noiseRadius);
    callQuietTimer = std::max(callQuietTimer, roll(rng, 16.f, 28.f));

    // Close/repeated gunfire spikes panic in nearby healthy wildlife (can trigger pack emigration).
    const float acousticReach = spec.noiseRadius * (1.f - .18f * weather.rain);
    for (auto& a : animals) {
        if (a.state == Fall || a.recovered || a.woundedByPlayer || a.trauma > .05f) continue;
        float d = planar(a.p, muzzlePos);
        if (d < acousticReach) {
            a.threat = muzzlePos;
            a.panic = std::min(2.f, a.panic + (d < 55.f ? .72f : .48f));
            if (a.panic >= 1.f) triggerEmigration(a, animals);
        }
    }

    stats.shotsFired += 1;
    if (prof >= 0 && prof < 3) stats.shotsByWeapon[prof] += 1;
    const std::uint32_t dischargeId = nextDischargeId++;

    const int count = std::max(1, spec.pellets);
    for (int i = 0; i < count; ++i) {
        Vec3 rayDir = fwd;
        if (spec.spreadRad > 0.f) {
            float angle = 0.f;
            float radius = 0.f;
            if (count == 1) {
                // Rifle/slug MOA dispersion (tight circular Gaussian approximation)
                float u1 = std::max(1e-5f, roll(rng, 0.f, 1.f));
                float u2 = roll(rng, 0.f, 2.f * iron::pi);
                radius = std::min(spec.spreadRad * 2.2f, spec.spreadRad * std::sqrt(-2.f * std::log(u1)) * 0.5f);
                angle = u2;
            } else {
                // Choked shotgun pattern: center core pellet + stratified radial rings
                if (i == 0) {
                    radius = spec.spreadRad * roll(rng, 0.f, 0.25f);
                    angle = roll(rng, 0.f, 2.f * iron::pi);
                } else {
                    float sector = (float(i - 1) + roll(rng, 0.1f, 0.9f)) / float(count - 1);
                    angle = sector * 2.f * iron::pi;
                    float u = roll(rng, 0.f, 1.f);
                    radius = spec.spreadRad * (0.20f + 0.80f * std::sqrt(u));
                }
            }
            Vec3 offset = (right * std::cos(angle) + up * std::sin(angle)) * std::tan(radius);
            Vec3 combined = fwd + offset;
            rayDir = combined * (1.f / iron::length(combined));
        }

        float speedJitter = (count > 1) ? roll(rng, 0.975f, 1.025f) : 1.f;
        Shot s;
        s.p = muzzlePos;
        s.origin = muzzlePos;
        s.v = rayDir * (spec.muzzleSpeed * speedJitter);
        s.age = 0.f;
        s.profile = prof;
        s.ammo = ammo;
        s.muzzleSpeed = spec.muzzleSpeed;
        s.drag = spec.drag;
        s.massGrams = spec.massGrams;
        s.penetrationCm = spec.penetrationCm;
        s.woundRadius = spec.woundRadius;
        s.dischargeId = dischargeId;
        shots.push_back(s);
    }
}

int Sim::useLure(Vec3 origin, int lureType, bool cupped) {
    const int mode = std::clamp(lureType, 0, 1);
    const bool rutSeason = (yearDay >= 252 && yearDay < 307);
    const float windSpd = planar({}, weather.wind);
    const float weatherScale = std::max(.30f, (1.f - .35f * weather.rain) * (1.f - .18f * weather.gust));
    const float cupScale = cupped ? 1.15f : 1.f;
    int reacted = 0;

    for (auto& a : animals) {
        if (a.state == Fall || a.state == Hurt || a.state == Run || a.recovered ||
            a.woundedByPlayer || a.trauma > .05f || a.fear > 0.f || a.emigrating ||
            a.suspicion > .55f * a.nerve) {
            continue;
        }
        float baseReach = 0.f;
        if (mode == 0 && (a.species == 0 || a.species == 1)) {
            baseReach = 150.f;
            if (rutSeason || a.mateNeed > .45f) baseReach *= 1.15f;
        } else if (mode == 1 && a.species == 2) {
            baseReach = 120.f;
        } else {
            continue;
        }

        const float dist = planar(origin, a.p);
        float reach = baseReach * cupScale * weatherScale;
        if (windSpd > .25f && dist > .5f) {
            Vec3 toA{(a.p.x - origin.x) / dist, 0.f, (a.p.z - origin.z) / dist};
            float align = (toA.x * weather.wind.x + toA.z * weather.wind.z) / windSpd;
            float windFactor = 1.f + (align >= 0.f ? .25f * align : .20f * align) * saturate(windSpd / 2.5f);
            reach *= windFactor;
        }
        Vec3 earPos = a.p + Vec3{0.f, traits[a.species].shape.y * 1.4f, 0.f};
        if (!clearSight(origin + Vec3{0.f, .20f, 0.f}, earPos)) {
            reach *= .55f;
        }
        if (dist > reach) continue;

        ++reacted;
        if (a.lureDecayTimer <= 0.f) a.lureHeardCount = 0;
        a.lureHeardCount += 1;
        a.lureDecayTimer = 25.f;

        // Over-calling spam (>= 3 calls within ~20-25s) or calling when game is already < 20m away
        // spikes suspicion & wariness instead of attracting.
        if (a.lureHeardCount >= 3 || dist < 20.f) {
            a.lureActive = false;
            a.lureTimer = 0.f;
            a.waryTimer = std::max(a.waryTimer, 22.f);
            a.suspicion = std::min(1.5f * a.nerve, a.suspicion + (dist < 20.f ? .45f : .35f) * a.nerve);
            a.threat = origin;
            if (a.state != Rest && a.state != LayDown && a.state != GetUp) {
                state(a, Alert);
                a.route.clear();
                a.vigilance = roll(rng, 2.5f, 4.5f);
                a.yaw = std::atan2(a.p.x - origin.x, a.p.z - origin.z);
            }
            continue;
        }

        // Choose a natural investigation point 14..22m short of origin (never walks onto the player).
        float stopDist = roll(rng, 14.f, 22.f);
        float dirAng = std::atan2(a.p.z - origin.z, a.p.x - origin.x) + roll(rng, -.18f, .18f);
        constexpr float margin = 6.f;
        Vec3 rawTarget{
            std::clamp(origin.x + stopDist * std::cos(dirAng), margin - vhunt::playLimit, vhunt::playLimit - margin),
            0.f,
            std::clamp(origin.z + stopDist * std::sin(dirAng), margin - vhunt::playLimit, vhunt::playLimit - margin)
        };
        Vec3 targetPt = nearbyGround(rawTarget);
        if (planar(targetPt, origin) < 12.f) {
            Vec3 backOff{
                std::clamp(origin.x + 18.f * std::cos(dirAng), margin - vhunt::playLimit, vhunt::playLimit - margin),
                0.f,
                std::clamp(origin.z + 18.f * std::sin(dirAng), margin - vhunt::playLimit, vhunt::playLimit - margin)
            };
            targetPt = nearbyGround(backOff);
        }

        a.lureActive = true;
        a.lureTarget = targetPt;
        a.lureTimer = std::clamp(dist / std::max(.6f, traits[a.species].walk * .82f) + 18.f, 28.f, 75.f);
        if (a.state == Rest || a.state == LayDown) {
            startGetUp(a, Alert, false);
        } else {
            state(a, Alert);
            a.route.clear();
            a.vigilance = roll(rng, 1.2f, 2.2f);
            a.yaw = std::atan2(a.p.x - origin.x, a.p.z - origin.z);
        }
        // ~35% chance to answer with a soft contact call when the reserve is quiet.
        if (callQuietTimer <= 0.f && roll(rng, 0.f, 1.f) < .35f) {
            static constexpr float callHeight[6] = {1.35f, 1.10f, .50f, .10f, .42f, 1.15f};
            static constexpr float callGain[6]   = { .80f,  .56f, .64f, .42f, .58f,  .95f};
            int sp = std::clamp(a.species, 0, 5);
            animalSounds.push_back({a.p + Vec3{0.f, callHeight[sp], 0.f}, sp, false, callGain[sp]});
        }
    }
    return reacted;
}

Sim::Sim(std::uint32_t seed, BearSpawnMode bearMode) : Sim(seed, 272, bearMode) {}

Sim::Sim(std::uint32_t seed, int day, BearSpawnMode bearMode) : rng(seed) {
    struct Range { float x, z; int species, minSize, maxSize; float occupancy; };
    constexpr Range ranges[] = {
        {-4, -19, 1, 1, 1, 1},
        {-101, 82, 3, 2, 6, 1},   {96, -116, 0, 1, 2, .75f},
        {147, 98, 1, 2, 4, 1},    {-162, -95, 2, 1, 1, .75f},
        {-358, -390, 2, 2, 4, 1}, {349, -354, 2, 2, 5, 1},
        {-499, 287, 0, 1, 2, 1},  {366, 405, 1, 2, 4, 1},
        {-601, -611, 2, 1, 1, 1}, {595, -554, 2, 1, 1, 1},
        {-611, 587, 1, 2, 4, 1},  {616, 602, 0, 1, 2, 1},
        {95, -626, 3, 3, 7, .90f}, {-139, 611, 3, 2, 6, .78f},
        {-456, -184, 3, 2, 5, .65f}, {261, 539, 3, 2, 6, .70f},
        // 3 solitary Red Foxes (species 4) patrolling woodland edges & rabbit corridors
        {-138, 118, 4, 1, 1, 1.f}, {132, -548, 4, 1, 1, 1.f}, {-412, -142, 4, 1, 1, 1.f}
    };
    animals.reserve(72);
    int group = 0;
    for (const auto& range : ranges) {
        ++group;
        if (roll(rng, 0, 1) > range.occupancy) continue;
        int n = std::uniform_int_distribution<int>(range.minSize, range.maxSize)(rng);
        bool warren = range.species == 3, entry = group == 1;
        float scatter = entry ? 1.5f : warren ? 5.f : 13.f;
        Vec3 patch = nearbyGround({range.x + roll(rng, -scatter, scatter), 0, range.z + roll(rng, -scatter, scatter)});
        float bearing = roll(rng, -iron::pi, iron::pi);
        float coverLen = warren ? 7.f : (range.species == 4 ? 14.f : range.species == 2 ? 23.f : 19.f);
        Vec3 nearbyCover = iron::direction(bearing, 0) * coverLen;
        for (int i = 0; i < n; ++i) {
            Animal a{};
            a.id = nextAnimalId++;
            a.species = range.species;
            float angle = bearing + i * 2.399963f;
            float spread = entry ? 0 : warren ? roll(rng, 2.f, 5.f) : roll(rng, 4.f, 10.f);
            Vec3 offset = iron::direction(angle, 0) * (std::sqrt(float(i) + .5f) * spread);
            a.nativeForage = nearbyGround(patch + offset * .55f);
            a.nativeHome = nearbyGround(patch + nearbyCover + offset);
            a.p = nearbyGround(patch + offset);
            for (int j = 0; j < 20; ++j) {
                bool room = std::all_of(animals.begin(), animals.end(), [&](const Animal& b) {
                    return planar(a.p, b.p) > bodySpace(a.species) + bodySpace(b.species) + .8f;
                });
                if (room) break;
                a.p = nearbyGround(patch + offset + iron::direction(angle + j * 1.7f, 0) * (2.f + j));
            }
            a.goal = a.p;
            a.home = a.nativeHome;
            a.forage = a.nativeForage;
            a.natalGroup = a.group = n > 1 ? group : 0;
            a.solitaryBoar = a.species == 2 && n == 1;
            a.isolatesInSpring = a.species == 1 && n > 1 && i % 2 == 1;
            a.waterOffset = roll(rng, -9.f, 9.f);
            a.yaw = angle;
            a.state = a.intent = entry ? Feed : Idle;
            a.pause = roll(rng, 5, 17);
            a.thirst = roll(rng, .08f, .52f);
            a.nerve = roll(rng, .85f, 1.13f);
            a.vitality = roll(rng, .15f, .93f);
            a.hunger = roll(rng, .36f, .81f);
            a.time = roll(rng, 0, 1.5f);
            a.scatTimer = roll(rng, 18.f, 68.f);
            a.twigCooldown = roll(rng, 4.f, 18.f);
            a.callTimer = roll(rng, 8.f, 45.f);
            a.alarmCallCooldown = 0.f;
            a.shelterNeed = roll(rng, .05f, .35f);
            a.mateNeed = roll(rng, .10f, .55f);
            a.migrationGoal = a.forage;
            a.migrationTimer = roll(rng, 150.f, 260.f);
            a.progressOrigin = a.p;
            animals.push_back(a);
        }
    }

    // Strict Single-Bear Trophy Apex Predator spawn policy (hard cap: NEVER > 1 Bear):
    // - None: 0 bears
    // - RandomFreeRoam: ~40% deterministic RNG chance of 1 solitary bear (NOT guaranteed)
    // - GuaranteedQuest: always spawns 1 solitary trophy bear far from entry/blinds
    bool spawnBear = (bearMode == BearSpawnMode::GuaranteedQuest) ||
                     (bearMode == BearSpawnMode::RandomFreeRoam && roll(rng, 0.f, 1.f) < .40f);
    if (spawnBear) {
        static constexpr std::array<Vec3, 5> bearTerritories{{
            {-385.f, 0.f, -490.f}, {435.f, 0.f, -425.f}, {-515.f, 0.f, 425.f},
            {465.f, 0.f, 470.f}, {-555.f, 0.f, -110.f}
        }};
        const Vec3 base = bearTerritories[std::uniform_int_distribution<size_t>(0, bearTerritories.size() - 1)(rng)];
        Vec3 patch = nearbyGround({base.x + roll(rng, -24.f, 24.f), 0.f, base.z + roll(rng, -24.f, 24.f)});
        float bearing = roll(rng, -iron::pi, iron::pi);
        Animal bear{};
        bear.id = nextAnimalId++;
        bear.species = 5;
        bear.nativeForage = patch;
        bear.nativeHome = nearbyGround(patch + iron::direction(bearing, 0.f) * 24.f);
        bear.p = patch;
        for (int j = 0; j < 24; ++j) {
            bool room = std::all_of(animals.begin(), animals.end(), [&](const Animal& b) {
                return planar(bear.p, b.p) > bodySpace(5) + bodySpace(b.species) + 2.5f;
            });
            if (room) break;
            bear.p = nearbyGround(patch + iron::direction(bearing + j * 1.7f, 0.f) * (3.f + j * 1.5f));
        }
        bear.goal = bear.progressOrigin = bear.p;
        bear.home = bear.nativeHome;
        bear.forage = bear.nativeForage;
        bear.migrationGoal = bear.forage;
        bear.group = bear.natalGroup = 0;
        bear.waterOffset = roll(rng, -9.f, 9.f);
        bear.yaw = bearing;
        bear.state = bear.intent = Idle;
        bear.pause = roll(rng, 4.f, 12.f);
        bear.thirst = roll(rng, .10f, .45f);
        bear.nerve = roll(rng, 1.05f, 1.30f);
        bear.vitality = roll(rng, .65f, .95f);
        bear.hunger = roll(rng, .35f, .75f);
        bear.time = roll(rng, 0.f, 1.5f);
        bear.scatTimer = roll(rng, 28.f, 82.f);
        bear.twigCooldown = roll(rng, 5.f, 16.f);
        bear.callTimer = roll(rng, 45.f, 110.f);
        bear.shelterNeed = roll(rng, .05f, .25f);
        bear.mateNeed = 0.f;
        bear.migrationTimer = roll(rng, 150.f, 250.f);
        animals.push_back(bear);
    }
    setDay(day);
    for (auto& a : animals) if (planar(a.forage, a.nativeForage) > 1.f) {
        for (int i = 0; i < 16; ++i) {
            Vec3 offset = iron::direction(a.yaw + i * 2.399963f, 0) * (2.f + .75f * i);
            Vec3 candidate = nearbyGround(a.forage + offset);
            bool room = std::all_of(animals.begin(), animals.end(), [&](const Animal& b) {
                return &a == &b || planar(candidate, b.p) > bodySpace(a.species) + bodySpace(b.species) + .8f;
            });
            if (room) { a.p = a.goal = candidate; break; }
        }
    }
    // Pre-seed ~120s of realistic aging wildlife trails across the entire reserve
    // without moving initial animal positions or advancing simulation clock.
    for (const auto& a : animals) {
        seedTracksForAnimal(a, marks, rng);
    }
    pruneMarks(marks, trackedAnimalId, recentTrackedIds, animals);
}

void Sim::clearStartVicinity(Vec3 startPos, float minDist) {
    constexpr float bound = vhunt::playLimit - 45.f;
    std::vector<std::pair<int, Vec3>> groupCenters;
    auto findGroupCenter = [&](int g) -> Vec3* {
        for (auto& kv : groupCenters) if (kv.first == g) return &kv.second;
        return nullptr;
    };

    bool movedAny = false;
    for (size_t idx = 0; idx < animals.size(); ++idx) {
        auto& a = animals[idx];
        if (a.state == Fall || a.recovered) continue;
        bool tooClose = planar(a.p, startPos) < minDist ||
                        planar(a.home, startPos) < minDist ||
                        planar(a.forage, startPos) < minDist;
        if (!tooClose) continue;

        movedAny = true;
        Vec3 patch{};
        if (a.group > 0) {
            if (Vec3* existing = findGroupCenter(a.group)) {
                patch = *existing;
            }
        }
        if (patch.x == 0.f && patch.z == 0.f && planar(patch, startPos) < minDist + 30.f) {
            float away = std::atan2(a.p.z - startPos.z, a.p.x - startPos.x);
            if (planar(a.p, startPos) < 1.f) away = roll(rng, -iron::pi, iron::pi);
            float dist = minDist + roll(rng, 45.f, 110.f);
            bool found = false;
            for (float turn : {0.f, .6f, -.6f, 1.2f, -1.2f, 2.0f, -2.0f, 3.14f}) {
                Vec3 cand = nearbyGround({
                    std::clamp(startPos.x + dist * std::cos(away + turn), -bound, bound),
                    0.f,
                    std::clamp(startPos.z + dist * std::sin(away + turn), -bound, bound)
                });
                if (planar(cand, startPos) >= minDist + 20.f) {
                    patch = cand;
                    found = true;
                    break;
                }
            }
            if (!found) {
                // Opposite-quadrant fallback guaranteed far from startPos.
                float fx = startPos.x >= 0.f ? -260.f : 260.f;
                float fz = startPos.z >= 0.f ? -260.f : 260.f;
                patch = nearbyGround({fx, 0.f, fz});
            }
            if (a.group > 0) groupCenters.push_back({a.group, patch});
        }

        float bearing = roll(rng, -iron::pi, iron::pi);
        float coverDist = (a.species == 3) ? 8.f : (a.species == 4) ? 14.f : (a.species == 5) ? 26.f : (a.species == 2) ? 22.f : 18.f;
        Vec3 pos = patch;
        for (int j = 0; j < 24; ++j) {
            Vec3 cand = nearbyGround(patch + iron::direction(bearing + j * 1.7f, 0.f) * (2.f + j * 1.1f));
            bool farEnough = planar(cand, startPos) >= minDist + 5.f;
            bool room = std::all_of(animals.begin(), animals.end(), [&](const Animal& b) {
                return &a == &b || planar(cand, b.p) > bodySpace(a.species) + bodySpace(b.species) + .8f;
            });
            if (farEnough && room) { pos = cand; break; }
        }
        Vec3 bed = nearbyGround({
            std::clamp(pos.x + coverDist * std::cos(bearing), -bound, bound),
            0.f,
            std::clamp(pos.z + coverDist * std::sin(bearing), -bound, bound)
        });
        if (planar(bed, startPos) < minDist + 2.f) bed = pos;

        a.p = a.goal = pos;
        a.progressOrigin = pos;
        a.stuckTimer = 0.f;
        a.forage = a.nativeForage = a.migrationGoal = pos;
        a.home = a.nativeHome = bed;
        a.route.clear();
        state(a, Idle);
        a.intent = Idle;
        a.pause = roll(rng, 2.f, 8.f);
        seedTracksForAnimal(a, marks, rng);
    }
    if (movedAny) {
        std::erase_if(marks, [&](const Mark& m) { return planar(m.p, startPos) < minDist * .65f; });
        pruneMarks(marks, trackedAnimalId, recentTrackedIds, animals);
    }
}

void Sim::setDay(int day) {
    int date = (day % 365 + 365) % 365;
    enum Phase { Typical, Calving, DeerRut, BoarBreeding };
    auto phase = [](int d) {
        if (d >= 252 && d < 307) return DeerRut;
        if (d >= 130 && d < 174) return Calving;
        if (d >= 320 || d < 43) return BoarBreeding;
        return Typical;
    };
    Phase season = phase(date);
    bool changed = yearDay < 0 || phase(yearDay) != season;
    yearDay = date;
    if (!changed) return;
    std::vector<int> occupiedGroups;
    for (auto& a : animals) {
        if (a.state == Fall || a.recovered) continue;
        Vec3 patch = a.nativeForage, bed = a.nativeHome;
        int family = a.natalGroup;
        if (season == Calving && a.isolatesInSpring) {
            family = 0;
            Vec3 away = iron::direction(float(&a - animals.data()) * 2.399963f, 0);
            bed = nearbyGround(bed + away * 26.f);
            patch = nearbyGround(bed + away * 7.f);
        }
        if ((season == DeerRut && a.species == 0) || (season == BoarBreeding && a.solitaryBoar)) {
            const Animal* host = nullptr;
            float closest = 420.f;
            for (const auto& b : animals) {
                if (b.state == Fall || b.recovered || !b.natalGroup || b.species != (a.species == 0 ? 1 : 2)) continue;
                if (std::find(occupiedGroups.begin(), occupiedGroups.end(), b.natalGroup) != occupiedGroups.end()) continue;
                float distance = planar(a.nativeForage, b.nativeForage);
                if (distance < closest) { host = &b; closest = distance; }
            }
            if (host) {
                family = host->natalGroup;
                occupiedGroups.push_back(family);
                Vec3 flank = iron::direction(float(&a - animals.data()) * 2.399963f, 0);
                patch = nearbyGround(host->nativeForage + flank * 12.f);
                bed = nearbyGround(host->nativeHome + flank * 15.f);
            }
        }
        if (a.group == family && planar(a.forage, patch) < .001f && planar(a.home, bed) < .001f) continue;
        a.group = family;
        a.home = bed;
        a.forage = patch;
        if (a.state != Hurt && a.state != Run) {
            a.route.clear();
            state(a, Idle);
            a.intent = Idle;
            a.pause = 1;
        }
    }
}

const char* PlayerStats::ethicalGrade() const {
    const int harvests = totalHarvests();
    if (harvests == 0 && unrecoveredWounded == 0) return "UNRATED";
    const float avg = float(huntScore) / float(std::max(1, harvests + unrecoveredWounded));
    if (avg >= 180.f && unrecoveredWounded == 0) return "MASTER";
    if (avg >= 120.f) return "ETHICAL";
    if (avg >= 50.f) return "FAIR";
    return "RECKLESS";
}

namespace {
float quantize5Min(float hour) {
    float h = std::fmod(hour, 24.f);
    if (h < 0.f) h += 24.f;
    return std::round(h * 12.f) / 12.f;
}

float pickHour5Min(std::mt19937& gen, float lo, float hi) {
    int iLo = int(std::ceil(lo * 12.f));
    int iHi = int(std::floor(hi * 12.f));
    if (iHi < iLo) iHi = iLo;
    return float(std::uniform_int_distribution<int>(iLo, iHi)(gen)) / 12.f;
}

void assignIdealConditions(QuestOffer& q, std::mt19937& gen) {
    int sp = (q.objectiveCount > 0 && q.targetSpecies[0] >= 0) ? q.targetSpecies[0] : 0;
    bool morning = std::uniform_int_distribution<int>(0, 1)(gen) == 0;
    switch (sp) {
        case 2: // Wild Boar: early dawn or twilight (rests 08:00..18:00)
            q.startHour = morning ? pickHour5Min(gen, 5.50f, 7.50f) : pickHour5Min(gen, 18.00f, 19.50f);
            q.weatherPreset = morning ? WeatherPreset::MorningMist : WeatherPreset::ClearFair;
            break;
        case 3: // Rabbit: morning or late afternoon (rests 09:00..16:00)
            q.startHour = morning ? pickHour5Min(gen, 6.25f, 8.50f) : pickHour5Min(gen, 16.50f, 18.25f);
            q.weatherPreset = (std::uniform_int_distribution<int>(0, 1)(gen) == 0)
                                  ? WeatherPreset::ClearFair : WeatherPreset::LightBreeze;
            break;
        case 4: // Red Fox: crepuscular dawn or dusk (rests 10:30..16:30)
            q.startHour = morning ? pickHour5Min(gen, 5.50f, 7.50f) : pickHour5Min(gen, 17.50f, 19.25f);
            q.weatherPreset = morning ? WeatherPreset::MorningMist : WeatherPreset::ClearFair;
            break;
        default: // Stag (0) & Doe (1): dawn or dusk (rests 10:00..16:00)
            q.startHour = morning ? pickHour5Min(gen, 5.75f, 8.25f) : pickHour5Min(gen, 16.75f, 18.75f);
            {
                static constexpr WeatherPreset fairPool[3] = {
                    WeatherPreset::ClearFair, WeatherPreset::LightBreeze, WeatherPreset::MorningMist
                };
                int idx = morning ? std::uniform_int_distribution<int>(0, 2)(gen)
                                  : std::uniform_int_distribution<int>(0, 1)(gen);
                q.weatherPreset = fairPool[idx];
            }
            break;
    }
    q.adverseConditions = false;
}

void assignAdverseHighReward(QuestOffer& q, std::mt19937& gen) {
    q.rewardBonus += 140;
    q.adverseConditions = true;
    int pattern = std::uniform_int_distribution<int>(0, 2)(gen);
    if (pattern == 0) {
        // Midday squall / heavy rainstorm during resting hours
        q.weatherPreset = WeatherPreset::HeavyRain;
        q.startHour = pickHour5Min(gen, 12.25f, 14.75f);
    } else if (pattern == 1) {
        // Dense blinding fog at dawn or dusk
        q.weatherPreset = WeatherPreset::DenseFog;
        bool dawn = std::uniform_int_distribution<int>(0, 1)(gen) == 0;
        q.startHour = dawn ? pickHour5Min(gen, 5.75f, 7.50f) : pickHour5Min(gen, 17.50f, 19.00f);
    } else {
        // Off-peak midday / late-dusk rain showers
        q.weatherPreset = WeatherPreset::RainShowers;
        bool midday = std::uniform_int_distribution<int>(0, 1)(gen) == 0;
        q.startHour = midday ? pickHour5Min(gen, 11.75f, 14.50f) : pickHour5Min(gen, 18.50f, 19.50f);
    }
}

QuestOffer makeBearOffer(std::mt19937& gen, bool highRewardRotation) {
    QuestOffer bear{"APEX TROPHY", {5, -1}, {1, 0}, 1, highRewardRotation ? 500 : 450, false};
    bool morning = std::uniform_int_distribution<int>(0, 1)(gen) == 0;
    bear.startHour = morning ? pickHour5Min(gen, 6.00f, 8.50f) : pickHour5Min(gen, 16.75f, 18.75f);
    if (highRewardRotation) {
        static constexpr WeatherPreset adversePool[3] = {
            WeatherPreset::DenseFog, WeatherPreset::RainShowers, WeatherPreset::HeavyRain
        };
        bear.weatherPreset = adversePool[std::uniform_int_distribution<int>(0, 2)(gen)];
        bear.adverseConditions = true;
    } else {
        static constexpr WeatherPreset bearPool[3] = {
            WeatherPreset::MorningMist, WeatherPreset::LightBreeze, WeatherPreset::RainShowers
        };
        bear.weatherPreset = bearPool[std::uniform_int_distribution<int>(0, 2)(gen)];
        bear.adverseConditions = isAdverseWeather(bear.weatherPreset);
    }
    return bear;
}
} // namespace

void Sim::applyConditions(float startHour, WeatherPreset preset) {
    hour = quantize5Min(startHour);
    autoTime = false;
    autoWeather = false;
    weather.applyPreset(preset, hour);
}

QuestOffer generateFreeRoamOffer(std::uint32_t seed) {
    std::mt19937 gen(seed ^ 0x4f726f6du);
    QuestOffer fr{};
    fr.title = "FREE ROAM";
    fr.freeRoam = true;
    fr.objectiveCount = 0;
    fr.rewardBonus = 0;
    fr.startHour = pickHour5Min(gen, 5.50f, 19.50f);
    int presetIdx = std::uniform_int_distribution<int>(0, kWeatherPresetCount - 1)(gen);
    fr.weatherPreset = static_cast<WeatherPreset>(presetIdx);
    fr.adverseConditions = isAdverseWeather(fr.weatherPreset);
    return fr;
}

std::vector<QuestOffer> generateQuestOffers(std::uint32_t seed, bool masterUnlocked, bool bearQuestCompleted) {
    std::vector<QuestOffer> pool = {
        {"SMALL GAME",     {3, -1}, {2, 0}, 1, 150, false},
        {"MEADOW STALK",   {1, -1}, {1, 0}, 1, 160, false},
        {"BRUSH DRIVE",    {2, -1}, {1, 0}, 1, 190, false},
        {"RED FOX STALK",  {4, -1}, {1, 0}, 1, 200, false},
        {"TROPHY STAG",    {0, -1}, {1, 0}, 1, 240, false},
        {"FOX & HARE",     {4,  3}, {1, 2}, 2, 250, false},
        {"TIMBER HARVEST", {1,  3}, {1, 1}, 2, 220, false},
        {"BOAR & HARE",    {2,  3}, {1, 2}, 2, 260, false},
        {"MIXED BAG",      {0,  1}, {1, 1}, 2, 300, false},
        {"HIGHLAND CULL",  {1, -1}, {2, 0}, 1, 230, false}
    };
    std::mt19937 gen(seed);
    std::shuffle(pool.begin(), pool.end(), gen);

    std::vector<QuestOffer> out;
    out.reserve(3);
    if (!masterUnlocked) {
        // Non-Master: 2 regular species-ideal contracts + 1 guaranteed higher-reward adverse non-Bear contract.
        assignIdealConditions(pool[0], gen);
        assignIdealConditions(pool[1], gen);
        assignAdverseHighReward(pool[2], gen);
        out.push_back(std::move(pool[0]));
        out.push_back(std::move(pool[1]));
        out.push_back(std::move(pool[2]));
    } else if (!bearQuestCompleted) {
        // Master (before first Bear contract completion):
        // Slot 0 ideal regular, Slot 1 guaranteed higher-reward adverse non-Bear, Slot 2 pinned Bear Trophy.
        assignIdealConditions(pool[0], gen);
        assignAdverseHighReward(pool[1], gen);
        out.push_back(std::move(pool[0]));
        out.push_back(std::move(pool[1]));
        out.push_back(makeBearOffer(gen, false));
    } else {
        // Master (after Bear quest completed):
        // Slots 0-1 regular species-ideal; Slot 2 higher-reward adverse rotation (~35% Bear, ~65% non-Bear).
        assignIdealConditions(pool[0], gen);
        assignIdealConditions(pool[1], gen);
        out.push_back(std::move(pool[0]));
        out.push_back(std::move(pool[1]));
        if (std::uniform_real_distribution<float>(0.f, 1.f)(gen) < 0.35f) {
            out.push_back(makeBearOffer(gen, true));
        } else {
            assignAdverseHighReward(pool[2], gen);
            out.push_back(std::move(pool[2]));
        }
    }
    return out;
}

void Sim::startQuest(const QuestOffer& offer) {
    activeQuest = {};
    activeQuest.active = true;
    activeQuest.freeRoam = offer.freeRoam;
    activeQuest.title = offer.title.empty()
                            ? (offer.freeRoam ? "FREE ROAM" : "HARVEST CONTRACT")
                            : offer.title;
    activeQuest.objectiveCount = offer.freeRoam ? 0 : std::clamp(offer.objectiveCount, 0, 2);
    activeQuest.rewardBonus = offer.freeRoam ? 0 : std::max(0, offer.rewardBonus);
    activeQuest.completed = false;
    for (int i = 0; i < 2; ++i) {
        if (i < activeQuest.objectiveCount) {
            activeQuest.targetSpecies[i] = std::clamp(offer.targetSpecies[i], 0, 5);
            activeQuest.targetCount[i] = std::max(1, offer.targetCount[i]);
            activeQuest.harvestedCount[i] = 0;
        } else {
            activeQuest.targetSpecies[i] = -1;
            activeQuest.targetCount[i] = 0;
            activeQuest.harvestedCount[i] = 0;
        }
    }
}

bool Sim::interact(Vec3 eye) {
    return interact(eye, Vec3{0.f, 0.f, 0.f});
}

bool Sim::interact(Vec3 eye, Vec3 lookDir) {
    for (auto& a : animals) if (a.state == Fall && !a.recovered && planar(eye, a.p) < 3.f) {
        a.recovered = true;
        ++recoveries;
        if (a.species >= 0 && a.species < 6) stats.harvestsBySpecies[a.species] += 1;
        stats.longestKillM = std::max(stats.longestKillM, a.hitSummary.lastDistanceM);
        if (a.penalizedUnrecovered) {
            // Refund the unrecovered-wounded penalty when the hunter tracks down and harvests the animal.
            stats.huntScore += 75;
            stats.unrecoveredWounded = std::max(0, stats.unrecoveredWounded - 1);
            a.penalizedUnrecovered = false;
        }
        if (a.woundedByPlayer || a.playerShots > 0) {
            static constexpr int basePts[6] = {120, 80, 100, 60, 95, 220};
            int sp = std::clamp(a.species, 0, 5);
            int score = basePts[sp];
            int shotsTaken = std::max(1, a.playerShots);
            stats.totalKillShots += shotsTaken;
            if (shotsTaken == 1) {
                score += 50;
                stats.cleanKills += 1;
            } else {
                score -= 25 * (shotsTaken - 1);
                stats.multiShotKills += 1;
            }
            float timeToDrop = (a.deathTime >= a.firstHitTime && a.firstHitTime >= 0.f)
                                   ? (a.deathTime - a.firstHitTime)
                                   : 0.f;
            bool quickVital = (a.vitalStruck || a.hitSummary.instantKill) &&
                              (a.hitSummary.instantKill || timeToDrop <= 30.f);
            score += quickVital ? 40 : -30;
            score += a.ethicalCaliber ? 25 : -35;
            if (shotsTaken == 1 && quickVital && a.ethicalCaliber) {
                stats.ethicalKills += 1;
            }
            stats.huntScore += score;
        }
        if (activeQuest.active && !activeQuest.freeRoam && !activeQuest.completed && activeQuest.objectiveCount > 0) {
            int nObj = std::min(activeQuest.objectiveCount, 2);
            for (int i = 0; i < nObj; ++i) {
                if (activeQuest.targetSpecies[i] == a.species &&
                    activeQuest.harvestedCount[i] < activeQuest.targetCount[i]) {
                    activeQuest.harvestedCount[i] += 1;
                    break;
                }
            }
            bool allDone = true;
            for (int i = 0; i < nObj; ++i) {
                if (activeQuest.harvestedCount[i] < activeQuest.targetCount[i]) {
                    allDone = false;
                    break;
                }
            }
            if (allDone) {
                activeQuest.completed = true;
                stats.huntScore += activeQuest.rewardBonus;
            }
        }
        return true;
    }
    Mark* best = nullptr;
    const float lookLen = iron::length(lookDir);
    if (lookLen > 1e-4f) {
        Vec3 lookUnit = lookDir * (1.f / lookLen);
        // Primary pass: gaze-ray FOV cone within 4.0m (strongly favors small angle to lookDir).
        float bestScore = -1e9f;
        for (auto& m : marks) {
            float dXZ = planar(eye, m.p);
            if (dXZ > 4.0f) continue;
            Vec3 toM = m.p - eye;
            float d3 = iron::length(toM);
            if (d3 < 0.05f) continue;
            float cosAng = dot(toM * (1.f / d3), lookUnit);
            if (cosAng < 0.45f) continue;
            float score = cosAng * 4.0f - dXZ * 0.25f + (m.inspected ? 0.f : 0.15f);
            if (score > bestScore) {
                bestScore = score;
                best = &m;
            }
        }
        // Secondary fallback: only if NO track is in the forward FOV, pick nearest print right underfoot (< 1.0m).
        if (!best) {
            float bestDist = 1.0f;
            for (auto& m : marks) {
                float d = planar(eye, m.p);
                if (d >= 1.0f) continue;
                bool better = !best || (!m.inspected && best->inspected) ||
                              (m.inspected == best->inspected && d < bestDist);
                if (better) {
                    best = &m;
                    bestDist = d;
                }
            }
        }
    } else {
        float bestDist = 3.f;
        for (auto& m : marks) {
            float d = planar(eye, m.p);
            if (d >= 3.f) continue;
            // Prefer uninspected marks over already inspected ones, then nearest.
            bool better = !best || (!m.inspected && best->inspected) ||
                          (m.inspected == best->inspected && d < bestDist);
            if (better) {
                best = &m;
                bestDist = d;
            }
        }
    }
    if (best) {
        if (!best->inspected) {
            best->inspected = true;
            stats.tracksInspected += 1;
        }
        if (best->animalId != 0) {
            if (trackedAnimalId != 0 && trackedAnimalId != best->animalId) {
                // Keep a 2-slot 180s grace history so inspecting a stray track never strips
                // protection from the stalked animal's trail.
                if (recentTrackedIds[0].animalId == trackedAnimalId) {
                    recentTrackedIds[0].remainingSec = 180.f;
                } else if (recentTrackedIds[1].animalId == trackedAnimalId) {
                    recentTrackedIds[1] = recentTrackedIds[0];
                    recentTrackedIds[0] = {trackedAnimalId, 180.f};
                } else {
                    recentTrackedIds[1] = recentTrackedIds[0];
                    recentTrackedIds[0] = {trackedAnimalId, 180.f};
                }
            }
            for (auto& r : recentTrackedIds) {
                if (r.animalId == best->animalId) {
                    r = {0, 0.f};
                }
            }
            trackedAnimalId = best->animalId;
        }
        SignKind resolvedKind = best->blood ? SignKind::Blood : best->kind;
        std::uint32_t nextSeq = lastSignInfo.inspectSeq + 1;
        lastSignInfo = {true, best->species, resolvedKind, best->bloodKind,
                        best->age + best->weathering, best->yaw, best->p, nextSeq};
        return true;
    }
    return false;
}

float Sim::measureRange(Vec3 origin, Vec3 dir, float maxDist, int* hitSpecies) const {
    if (hitSpecies) *hitSpecies = -1;
    float dLen = iron::length(dir);
    if (dLen < 1e-6f || maxDist <= 0.f) return -1.f;
    Vec3 unit = dir * (1.f / dLen);
    Vec3 end = origin + unit * maxDist;

    float bestDist = maxDist + 1.f;
    int bestSp = -1;

    // 1. Test living and fallen unrecovered wildlife via analytical animal bounding ellipsoid/antler box.
    for (const auto& a : animals) {
        if (a.recovered) continue;
        float approx = iron::length(a.p - origin);
        if (approx > bestDist + 3.f) continue;
        if (auto mh = fallbackContact(origin, end, a)) {
            if (mh->tEnter >= 0.f && mh->tEnter <= 1.f) {
                float dist = mh->tEnter * maxDist;
                if (dist < bestDist) {
                    bestDist = dist;
                    bestSp = a.species;
                }
            }
        }
    }

    // 2. Test tree trunks along the sightline.
    float trunkT = vhunt::trunkContact(origin, end);
    if (trunkT >= 0.f && trunkT <= 1.f) {
        float dist = trunkT * maxDist;
        if (dist < bestDist) {
            bestDist = dist;
            bestSp = -1;
        }
    }

    // 3. Raymarch terrain heightfield up to min(maxDist, bestDist) with binary refinement.
    float limit = std::min(maxDist, bestDist);
    float prevD = 0.f;
    float d = 0.5f;
    while (d <= limit) {
        Vec3 p = origin + unit * d;
        if (std::abs(p.x) > vhunt::playLimit + 40.f || std::abs(p.z) > vhunt::playLimit + 40.f) break;
        if (p.y <= vhunt::groundHeight(p.x, p.z)) {
            float lo = prevD, hi = d;
            for (int it = 0; it < 6; ++it) {
                float mid = .5f * (lo + hi);
                Vec3 pm = origin + unit * mid;
                if (pm.y <= vhunt::groundHeight(pm.x, pm.z)) hi = mid;
                else lo = mid;
            }
            if (hi < bestDist) {
                bestDist = hi;
                bestSp = -1;
            }
            break;
        }
        prevD = d;
        d += (d < 120.f) ? 1.0f : (d < 340.f) ? 2.5f : 5.0f;
    }

    if (bestDist <= maxDist) {
        if (hitSpecies) *hitSpecies = bestSp;
        return bestDist;
    }
    return -1.f;
}

void Sim::tick(float dt, Vec3 eye, bool moving, bool crouch) {
    tick(dt, eye, moving ? (crouch ? 1.05f : 2.4f) : 0.f,
         crouch ? Stance::Crouching : Stance::Standing);
}

void Sim::tick(float dt, Vec3 eye, float moveSpeed, Stance stance) {
    simTime += dt;
    impacts.clear();
    brushEvents.clear();
    animalSounds.clear();
    animalSplashes.clear();
    callQuietTimer = std::max(0.f, callQuietTimer - dt);
    playerTwigCooldown = std::max(0.f, playerTwigCooldown - dt);
    brushNoise = std::max(0.f, brushNoise - dt * 1.8f);
    if (brushNoise <= 0.f) brushNoiseRange = 0.f;

    float playerCover = 0.f;
    if (std::abs(eye.x) < vhunt::playLimit && std::abs(eye.z) < vhunt::playLimit) {
        Vec3 foot{eye.x, vhunt::groundHeight(eye.x, eye.z), eye.z};
        float twigRisk = 0.f;
        sampleUndergrowth(foot, marks, playerCover, twigRisk);
        const float playerBush = vhunt::bushDensity(foot.x, foot.z);
        if (playerBush > .1f) playerCover = std::max(playerCover, .75f + .25f * playerBush);
        if (moveSpeed > .10f) {
            const float strideLen = (stance == Stance::Prone) ? .42f
                                  : (stance == Stance::Crouching) ? .52f
                                                                  : .68f;
            playerStepDist += moveSpeed * dt;
            if (playerStepDist >= strideLen) {
                playerStepDist = std::fmod(playerStepDist, strideLen);
                const float stanceScale = (stance == Stance::Prone) ? .22f
                                        : (stance == Stance::Crouching) ? .45f
                                                                        : 1.f;
                const float speedScale = std::clamp(moveSpeed / 2.4f, .25f, 1.15f);
                const bool inBush = playerBush > .1f;
                const float intensity = std::clamp(std::max(playerCover, playerBush) * stanceScale * speedScale, .06f, 1.f);
                // Organic, non-periodic twig snaps: zero in open meadow, low per-step chance in woods/bushes,
                // gated by an irregular 8-22s cooldown (halved only when stepping directly across a BrokenTwig).
                const bool onBrokenTwig = twigRisk >= .45f;
                const bool inWoods = playerCover >= .52f || inBush;
                bool twigSnap = false;
                if ((inWoods || onBrokenTwig) &&
                    (playerTwigCooldown <= 0.f || (onBrokenTwig && playerTwigCooldown <= 4.f))) {
                    const float baseProb = (stance == Stance::Prone) ? .003f
                                         : (stance == Stance::Crouching) ? .018f
                                                                         : .072f;
                    const float snapProb = std::clamp(baseProb * speedScale * (onBrokenTwig ? 2.4f : inBush ? 1.4f : 1.f), 0.f, .30f);
                    if (roll(rng, 0.f, 1.f) < snapProb) {
                        twigSnap = true;
                        playerTwigCooldown = roll(rng, 8.0f, 22.0f);
                    }
                }
                brushEvents.push_back({foot, intensity, twigSnap, inBush, false});
                // Realistic brush/twig acoustic reach: spikes up to ~85-95m on brisk woodland twig snap.
                const float range = (22.f + 40.f * intensity) * (twigSnap ? 1.50f : inBush ? 1.18f : 1.f);
                const float impulse = twigSnap ? std::max(1.45f, intensity * 1.65f) : intensity;
                brushNoise = std::max(brushNoise, impulse);
                brushNoiseRange = std::max(brushNoiseRange, range);
            }
        }
    }
    if (autoTime) {
        float nextHour = hour + dt / 90.f;
        if (nextHour >= 24.f) setDay(yearDay + int(nextHour / 24.f));
        hour = std::fmod(nextHour, 24.f);
    }
    cooldown = std::max(0.f, cooldown - dt);
    if (autoWeather) weather.advance(dt, hour);
    else weather.advanceStatic(dt, hour);
    for (auto& r : recentTrackedIds) {
        if (r.animalId != 0) {
            r.remainingSec = std::max(0.f, r.remainingSec - dt);
            if (r.remainingSec <= 0.f) r.animalId = 0;
        }
    }
    signTick += dt;
    const float windSpeedNow = planar({}, weather.wind);
    // Rain weathers normal tracks/blood (1 + 1.9*rain); protected stalked/wounded trails resist rain washout (0.35x wear).
    // Dry fog/mist preserves damp ground impressions slightly (~0.82x erosion).
    const float dryFogHold = (weather.rain < .05f && weather.fog > .15f) ? (-.18f * weather.fog) : 0.f;
    const float wearRate = 1.9f * weather.rain + .45f * saturate(windSpeedNow / 10.f) + .25f * weather.gust + dryFogHold;
    signWear += dt * wearRate;
    if (signTick >= .5f) {
        const auto protectedIds = collectProtectedIds(trackedAnimalId, recentTrackedIds, animals);
        auto isProtectedMark = [&protectedIds](const Mark& m) {
            if (m.animalId == 0 || protectedIds.empty()) return false;
            return std::find(protectedIds.begin(), protectedIds.end(), m.animalId) != protectedIds.end();
        };
        for (auto& m : marks) {
            m.age += signTick;
            const float wearDelta = isProtectedMark(m) ? (signWear * .35f) : signWear;
            m.weathering = std::max(-0.22f * m.age, m.weathering + wearDelta);
        }
        pruneMarks(marks, trackedAnimalId, recentTrackedIds, animals);
        signTick = signWear = 0;
    }

    for (auto& shot : shots) {
        shot.age += dt;
        Vec3 old = shot.p;
        advanceShot(shot, weather, dt);
        float first = 2.f;
        Animal* hit = nullptr;
        MeshHit bestHit{};

        for (auto& a : animals) if (a.state != Fall) {
            std::optional<MeshHit> candidate;
            if (anatomyContact) {
                candidate = anatomyContact(a, old, shot.p);
            } else if (modelContact) {
                auto t = modelContact(a, old, shot.p);
                if (t && *t >= 0.f && *t <= 1.f) {
                    Vec3 oL = toAnimalLocal(old, a);
                    Vec3 tL = toAnimalLocal(shot.p, a);
                    Vec3 dL = tL - oL;
                    float segLen = iron::length(dL);
                    MeshHit mh;
                    mh.tEnter = *t;
                    mh.tExit = *t;
                    mh.localEntry = oL + dL * (*t);
                    mh.localDir = segLen > 1e-5f ? (dL * (1.f / segLen)) : Vec3{0, 0, -1};
                    mh.bodyChordM = 2.f * traits[a.species].shape.x;
                    mh.localExit = mh.localEntry + mh.localDir * mh.bodyChordM;
                    mh.pose = fallbackAnatomyPose(a.species, int(a.state), a.time);
                    candidate = mh;
                }
            } else {
                candidate = fallbackContact(old, shot.p, a);
            }
            if (candidate && candidate->tEnter >= 0.f && candidate->tEnter <= 1.f && candidate->tEnter < first) {
                first = candidate->tEnter;
                hit = &a;
                bestHit = *candidate;
            }
        }

        Vec3 point = old + (shot.p - old) * std::min(first, 1.f);
        float vLen = iron::length(shot.v);
        Vec3 worldDir = vLen > 1e-5f ? (shot.v * (1.f / vLen)) : Vec3{0, 0, -1};

        if (!clearSight(old, point) || vhunt::trunkContact(old, point) <= 1.f) {
            impacts.push_back({point, worldDir, -1, Organ::None, false, false, BloodKind::LightFlesh});
            shot.age = 5.f;
            continue;
        }
        if (hit) {
            if (bestHit.antlerOnly) {
                // Grazing stag antlers produces zero biological damage, only startles.
                hit->fear = std::max(hit->fear, 6.f);
                hit->threat = eye;
                impacts.push_back({point, worldDir, hit->species, Organ::Antler, true, false, BloodKind::LightFlesh});
                shot.age = 5.f;
                continue;
            }

            hit->woundedByPlayer = true;
            hit->emigrating = false;
            if (shot.dischargeId == 0 || shot.dischargeId != hit->lastHitDischargeId) {
                hit->playerShots += 1;
                hit->lastHitDischargeId = shot.dischargeId;
            }
            if (hit->firstHitTime < 0.f) hit->firstHitTime = simTime;
            if (!isEthicalAmmoForSpecies(shot.ammo, hit->species)) hit->ethicalCaliber = false;
            hit->wound = bestHit.localEntry;
            hit->woundState = hit->state;
            hit->woundTime = hit->time;
            float wScale = shot.woundRadius / 0.055f;
            pushWound(*hit, bestHit.localEntry, woundStainRadius(hit->species, wScale));

            if (shot.muzzleSpeed > 0.f) {
                TerminalParams tp;
                tp.impactSpeed = vLen;
                tp.massGrams = shot.massGrams;
                tp.penetrationBudgetCm = effectivePenetrationCm(shot.penetrationCm, vLen, shot.muzzleSpeed);
                tp.woundScale = wScale;
                tp.vitality = hit->vitality;

                TerminalResult res = evaluateImpact(hit->species, bestHit, tp);

                hit->trauma = saturate(hit->trauma + res.traumaAdd);
                hit->bleed = std::min(0.32f, hit->bleed + res.bleedAdd);
                hit->breath = std::max(0.05f, hit->breath - res.breathDrop);
                hit->mobility = std::min(hit->mobility, res.mobilityScale);
                if (static_cast<int>(res.bloodKind) > static_cast<int>(hit->bloodKind)) {
                    hit->bloodKind = res.bloodKind;
                }
                hit->clot = 0.f;
                hit->drip = 0.f;
                hit->residualBloodTimer = 0.f;

                if (res.exited) {
                    pushWound(*hit, bestHit.localExit, woundStainRadius(hit->species, wScale * 1.15f));
                }

                // Update compact harvest/inspection hit summary.
                auto& hs = hit->hitSummary;
                hs.hits += 1;
                hs.lastAmmo = shot.ammo;
                hs.lastDistanceM = iron::length(point - shot.origin);
                hs.lastPenetrationCm = res.penetrationUsedCm;
                hs.heartHit = hs.heartHit || res.heartHit;
                hs.doubleLung = hs.doubleLung || (res.leftLungHit && res.rightLungHit);
                hs.exited = hs.exited || res.exited;
                if (hs.primaryOrgan == Organ::None || static_cast<int>(res.primaryOrgan) > static_cast<int>(hs.primaryOrgan)) {
                    hs.primaryOrgan = res.primaryOrgan;
                }

                // Update player accuracy & organ hit statistics (per-discharge deduplicated).
                if (shot.dischargeId != 0) {
                    bool seen = std::find(hitDischarges.begin(), hitDischarges.end(), shot.dischargeId) != hitDischarges.end();
                    if (!seen) {
                        hitDischarges[hitDischargeCursor] = shot.dischargeId;
                        hitDischargeCursor = (hitDischargeCursor + 1) % int(hitDischarges.size());
                        stats.shotsHit += 1;
                    }
                }
                if (res.hitCount == 0) {
                    stats.organHits.flesh += 1;
                } else {
                    for (int h = 0; h < res.hitCount; ++h) {
                        switch (res.hits[h].organ) {
                            case Organ::Brain:        stats.organHits.brain += 1; break;
                            case Organ::Spine:        stats.organHits.spine += 1; break;
                            case Organ::Heart:        stats.organHits.heart += 1; break;
                            case Organ::LeftLung:
                            case Organ::RightLung:    stats.organHits.lungs += 1; break;
                            case Organ::Liver:        stats.organHits.liver += 1; break;
                            case Organ::Gut:          stats.organHits.gut += 1; break;
                            case Organ::SkullBone:
                            case Organ::ShoulderBone:
                            case Organ::PelvisBone:
                            case Organ::LimbBone:     stats.organHits.bone += 1; break;
                            default:                  stats.organHits.flesh += 1; break;
                        }
                    }
                }
                if (res.instantKill || res.heartHit || res.leftLungHit || res.rightLungHit || res.liverHit) {
                    stats.vitalHits += 1;
                    hit->vitalStruck = true;
                }
                if (res.instantKill) {
                    stats.instantKills += 1;
                }

                impacts.push_back({point, worldDir, hit->species, res.primaryOrgan, false, res.exited, res.bloodKind});

                if (res.instantKill) {
                    hit->circulation = 0.f;
                    hit->health = 0.f;
                    hit->deathTime = simTime;
                    hit->assaultState = AssaultState::None;
                    hit->assaultTimer = 0.f;
                    hs.instantKill = true;
                    hs.fatalOrgan = res.primaryOrgan;
                    marks.push_back({hit->p, hit->yaw, 0.f, hit->species, true, 0.f, hit->bloodKind, SignKind::Blood, false, 1.f, hit->id});
                    state(*hit, Fall);
                } else {
                    // Always drop an immediate impact blood mark on every non-antler body hit
                    // (including DarkVisceral liver/gut and LightFlesh hits) so the hunter can read hit sign.
                    const float impactScale = (res.bloodKind == BloodKind::LightFlesh) ? .85f : 1.f;
                    marks.push_back({hit->p, hit->yaw, 0.f, hit->species, true, 0.f, res.bloodKind, SignKind::Blood, false, impactScale, hit->id});
                    hit->threat = eye;
                    if (hit->species == 5 && !playerMauled && planar(hit->p, eye) < 75.f) {
                        // Provoked/wounded Brown Bear roars and commits to an aggressive charge!
                        hit->assaultState = AssaultState::Charging;
                        hit->assaultTimer = 18.f;
                        hit->assaultRoarCooldown = 2.6f;
                        hit->waryTimer = std::max(hit->waryTimer, 300.f);
                        hit->fear = 0.f;
                        hit->route.clear();
                        animalSounds.push_back({hit->p + Vec3{0.f, 1.15f, 0.f}, 5, true, 1.0f});
                    } else {
                        relocateFromThreat(*hit, eye, rng, true);
                    }
                    state(*hit, Hurt);
                }
            } else {
                // Synthetic zero-velocity test fixture preserves legacy vitality-driven curve.
                registerLegacyInjury(*hit);
                hit->residualBloodTimer = 0.f;
                marks.push_back({hit->p, hit->yaw, 0.f, hit->species, true, 0.f, hit->bloodKind, SignKind::Blood, false, .85f, hit->id});
                hit->threat = eye;
                if (hit->species == 5 && !playerMauled && planar(hit->p, eye) < 75.f) {
                    hit->assaultState = AssaultState::Charging;
                    hit->assaultTimer = 18.f;
                    hit->assaultRoarCooldown = 2.6f;
                    hit->fear = 0.f;
                    hit->route.clear();
                    animalSounds.push_back({hit->p + Vec3{0.f, 1.15f, 0.f}, 5, true, 1.0f});
                } else {
                    relocateFromThreat(*hit, eye, rng, true);
                }
                state(*hit, Hurt);
                impacts.push_back({point, worldDir, hit->species, Organ::Flesh, false, false, BloodKind::LightFlesh});
            }
            shot.age = 5.f;
        }
    }
    std::erase_if(shots, [](const Shot& s) { return s.age >= 4; });

    AnimalSpace space(animals);
    bool anyBearCharging = false;
    const float playerFootY = vhunt::groundHeight(eye.x, eye.z);
    for (auto& a : animals) {
        a.time += dt;
        a.blendTime = std::min(a.blendDuration, a.blendTime + dt);
        if (a.state == Rest) a.sleepPhase += dt * (a.species == 3 ? 2.4f : a.species == 4 ? 1.85f : 1.35f);
        if (a.state == Fall) {
            a.assaultState = AssaultState::None;
            a.assaultTimer = 0.f;
            continue;
        }
        condition(a, dt, marks, rng);
        if (a.health <= .06f) {
            if (a.hitSummary.fatalOrgan == Organ::None) a.hitSummary.fatalOrgan = a.hitSummary.primaryOrgan;
            if (a.deathTime < 0.f) a.deathTime = simTime;
            a.assaultState = AssaultState::None;
            a.assaultTimer = 0.f;
            state(a, Fall);
            continue;
        }
        // Unrecovered wounded animal ethics penalty (-75 once if animal clots & lives > 45s or survives > 180s).
        if (a.woundedByPlayer && !a.recovered && !a.penalizedUnrecovered && a.firstHitTime >= 0.f) {
            float sinceHit = simTime - a.firstHitTime;
            if ((a.bleed <= 0.f && sinceHit >= 45.f) || sinceHit >= 180.f) {
                a.penalizedUnrecovered = true;
                stats.huntScore -= 75;
                stats.unrecoveredWounded += 1;
            }
        }
        const auto& tr = traits[std::clamp(a.species, 0, 5)];
        // Normal wildlife activity sign: droppings, bedding depressions, and broken twigs.
        const bool inWaterTile = vhunt::inWater(a.p.x, a.p.z);
        a.scatTimer -= dt;
        if (!inWaterTile && a.scatTimer <= 0.f && (a.state == Feed || a.state == Walk || a.state == Idle)) {
            marks.push_back({a.p, a.yaw, 0.f, a.species, false, 0.f, BloodKind::LightFlesh, SignKind::Droppings, false, 1.f, a.id});
            a.scatTimer = roll(rng, 28.f, 68.f);
        }
        a.twigCooldown = std::max(0.f, a.twigCooldown - dt);
        if (!inWaterTile && (a.species <= 2 || a.species == 5 || (a.species == 4 && a.state == Run)) && a.twigCooldown <= 0.f) {
            bool bolting = (a.state == Run && a.time < .35f);
            bool inCover = (a.state == Walk || a.state == Run) &&
                           (vhunt::bushDensity(a.p.x, a.p.z) > .1f ||
                            vhunt::trunkContact(a.p + Vec3{-1.6f, .5f, 0}, a.p + Vec3{1.6f, .5f, 0}) <= 1.f);
            if (bolting || inCover) {
                marks.push_back({a.p, a.yaw, 0.f, a.species, false, 0.f, BloodKind::LightFlesh, SignKind::BrokenTwig, false, 1.f, a.id});
                a.twigCooldown = roll(rng, bolting ? 3.5f : 7.f, bolting ? 7.f : 16.f);
            }
        }
        if (a.state == Rest) {
            if (!a.beddedSign) {
                float bedScale = (a.species == 3) ? .45f : (a.species == 4) ? .58f : (a.species == 2) ? .90f : (a.species == 5) ? 1.35f : 1.10f;
                marks.push_back({a.p, a.yaw, 0.f, a.species, false, 0.f, BloodKind::LightFlesh, SignKind::Bed, false, bedScale, a.id});
                a.beddedSign = true;
            }
        } else {
            a.beddedSign = false;
        }
        float stimulus = evidence(a, eye, moveSpeed, stance, weather, noise, noiseRadius, brushNoise, brushNoiseRange, playerCover);
        if (stimulus > .20f) a.threat = eye;
        a.waryTimer = std::max(0.f, a.waryTimer - dt);
        a.alarm = std::max(0.f, a.alarm - dt);
        a.alertCooldown = std::max(0.f, a.alertCooldown - dt);
        if (a.state != Alert) a.alertHold = 0.f;
        if (a.lureDecayTimer > 0.f) {
            a.lureDecayTimer = std::max(0.f, a.lureDecayTimer - dt);
            if (a.lureDecayTimer <= 0.f) a.lureHeardCount = 0;
        }
        if (a.lureActive) {
            a.lureTimer -= dt;
            if (a.lureTimer <= 0.f || a.fear > 0.f || a.suspicion > .60f * a.nerve ||
                a.woundedByPlayer || a.trauma > .05f || a.emigrating) {
                a.lureActive = false;
            }
        }
        float target = std::max(stimulus, a.alarm > 0 ? 1.6f : 0.f);
        float waryBoost = a.waryTimer > 0.f ? 1.35f : 1.f;
        // High wind makes deer & boar noticeably more jumpy (+35% alertness); fog calms suspicion faster.
        float windNerves = (a.species <= 2) ? saturate((windSpeedNow - 2.5f) / 6.0f + weather.gust * .65f) : 0.f;
        float riseRate = (senses[std::clamp(a.species, 0, 5)].reaction * waryBoost * (1.f + .35f * windNerves)) / a.nerve;
        float decayRate = .75f * (1.f + .60f * weather.fog);
        float rate = target > a.suspicion ? riseRate : decayRate;
        a.suspicion += std::clamp(target - a.suspicion, -dt * rate, dt * rate);
        float prevFear = a.fear;
        if (a.woundedByPlayer || a.trauma > .05f) a.emigrating = false;
        if (a.fear <= 0.f && !a.emigrating) a.panic = std::max(0.f, a.panic - dt * .018f);

        // Rabbits detect stalking Red Foxes within 16m and immediately bolt into their warren!
        // Keep suspicion below relocate threshold so the rabbit bolts to its EXISTING warren (a.home).
        if (a.species == 3 && a.fear <= 0.f && !a.woundedByPlayer) {
            const bool hidingAtHome = (planar(a.p, a.home) < .8f && (a.state == LayDown || a.state == Rest));
            if (!hidingAtHome) {
                for (const auto& pred : animals) {
                    if (pred.species != 4 || pred.state == Fall || pred.recovered) continue;
                    if (planar(a.p, pred.p) <= 16.f) {
                        a.threat = pred.p;
                        a.fear = std::max(a.fear, 9.f);
                        a.route.clear();
                        a.rethink = 0.f;
                        if (a.alarmCallCooldown <= 0.f) {
                            animalSounds.push_back({a.p + Vec3{0.f, .10f, 0.f}, 3, true, .65f});
                            a.alarmCallCooldown = roll(rng, 14.f, 24.f);
                        }
                        break;
                    }
                }
            }
        }

        // Brown Bear (species 5) territorial warning & aggressive assault state machine:
        // - Wounded/provoked within 65m -> commits straight to Charging!
        // - Close-range startle/cornered (<= 24m) -> Warning (~1.8s) facing player; if player
        //   advances < 16m or stays <= 22m after warning -> Charging! Backing past 28m stands down.
        // - Charging sprint (~7.8 m/s) sets playerMauled = true on melee contact (<= 2.1m).
        if (a.species == 5) {
            const float distToPlayer = planar(a.p, eye);
            if (playerMauled) {
                if (a.assaultState == AssaultState::Charging) {
                    a.route.clear();
                    state(a, Alert);
                    a.yaw = std::atan2(a.p.x - eye.x, a.p.z - eye.z);
                }
                continue;
            }
            if ((a.woundedByPlayer || a.trauma > .05f) && a.assaultState != AssaultState::Charging &&
                distToPlayer < 65.f) {
                a.assaultState = AssaultState::Charging;
                a.assaultTimer = 18.f;
                a.assaultRoarCooldown = 2.6f;
                a.threat = eye;
                a.fear = 0.f;
                a.route.clear();
                animalSounds.push_back({a.p + Vec3{0.f, 1.15f, 0.f}, 5, true, 1.0f});
            } else if (a.assaultState == AssaultState::None && distToPlayer <= 24.f &&
                       (a.suspicion > .35f * a.nerve || stimulus > .30f || distToPlayer <= 16.f)) {
                a.threat = eye;
                a.fear = 0.f;
                a.route.clear();
                if (distToPlayer <= 14.f) {
                    a.assaultState = AssaultState::Charging;
                    a.assaultTimer = 16.f;
                    a.assaultRoarCooldown = 2.4f;
                    animalSounds.push_back({a.p + Vec3{0.f, 1.15f, 0.f}, 5, true, 1.0f});
                } else {
                    a.assaultState = AssaultState::Warning;
                    a.assaultTimer = 1.8f;
                    animalSounds.push_back({a.p + Vec3{0.f, 1.15f, 0.f}, 5, false, .95f});
                    if (a.state == Rest || a.state == LayDown) startGetUp(a, Alert, true);
                    else {
                        state(a, Alert);
                        a.yaw = std::atan2(a.p.x - eye.x, a.p.z - eye.z);
                    }
                }
            }

            if (a.assaultState == AssaultState::Warning) {
                a.assaultTimer -= dt;
                a.threat = eye;
                if (a.state == Rest || a.state == LayDown) {
                    startGetUp(a, Alert, true);
                } else if (a.state == GetUp) {
                    if (a.time >= a.blendDuration) {
                        a.beddedSign = false;
                        state(a, Alert, .12f);
                    }
                } else {
                    state(a, Alert);
                    a.yaw = std::atan2(a.p.x - eye.x, a.p.z - eye.z);
                }
                if (distToPlayer > 28.f && !a.woundedByPlayer && a.trauma <= .05f) {
                    // Player backed away calmly — bear stands down and moves off.
                    a.assaultState = AssaultState::None;
                    a.assaultTimer = 0.f;
                    a.fear = 8.f;
                } else if (distToPlayer < 16.f || (a.assaultTimer <= 0.f && distToPlayer <= 22.f)) {
                    a.assaultState = AssaultState::Charging;
                    a.assaultTimer = 16.f;
                    a.assaultRoarCooldown = 2.4f;
                    a.route.clear();
                    animalSounds.push_back({a.p + Vec3{0.f, 1.15f, 0.f}, 5, true, 1.0f});
                } else if (a.assaultTimer <= 0.f) {
                    a.assaultState = AssaultState::None;
                    a.fear = 6.f;
                }
                continue;
            }

            if (a.assaultState == AssaultState::Charging) {
                anyBearCharging = true;
                a.threat = eye;
                a.assaultTimer -= dt;
                a.assaultRoarCooldown -= dt;
                if (a.state == Hurt && a.time < .22f) continue;
                if (a.state == Rest || a.state == LayDown) {
                    startGetUp(a, Run, true);
                    continue;
                }
                if (a.state == GetUp) {
                    a.wakeTarget = Run;
                    a.blendDuration = std::min(a.blendDuration, .38f);
                    if (a.time < a.blendDuration) continue;
                    a.beddedSign = false;
                }
                auto checkMaul = [&]() -> bool {
                    if (planar(a.p, eye) <= 2.1f && std::abs(a.p.y - playerFootY) < 2.2f) {
                        playerMauled = true;
                        animalSounds.push_back({a.p + Vec3{0.f, 1.15f, 0.f}, 5, true, 1.0f});
                        a.route.clear();
                        state(a, Alert);
                        a.yaw = std::atan2(a.p.x - eye.x, a.p.z - eye.z);
                        return true;
                    }
                    return false;
                };
                if (checkMaul()) continue;
                if (a.assaultTimer <= 0.f && distToPlayer > 42.f) {
                    a.assaultState = AssaultState::None;
                    a.fear = 10.f;
                    continue;
                }
                state(a, Run);
                if (a.assaultRoarCooldown <= 0.f) {
                    animalSounds.push_back({a.p + Vec3{0.f, 1.15f, 0.f}, 5, true, 1.0f});
                    a.assaultRoarCooldown = roll(rng, 2.4f, 3.6f);
                }
                a.rethink -= dt;
                if (a.route.empty() || a.rethink <= 0.f) {
                    a.rethink = .28f;
                    Vec3 targetFoot = surface(eye.x, eye.z);
                    if (!vhunt::animalWalkable(targetFoot.x, targetFoot.z, 5))
                        targetFoot = nearbyGround(targetFoot);
                    if (clearGround(a.p, targetFoot, true)) {
                        a.route.clear();
                        a.goal = targetFoot;
                        a.route.push_back(targetFoot);
                    } else if (!navigate(a, targetFoot)) {
                        a.route.clear();
                        a.goal = targetFoot;
                        a.route.push_back(targetFoot);
                    }
                }
                float chargeSpeed = 7.8f * a.mobility * (1.f - .20f * a.fatigue) * (.65f + .35f * a.breath);
                move(a, chargeSpeed, dt, marks, space, weather, eye, brushEvents, animalSplashes, rng, isProtectedTrackAnimal(a.id));
                checkMaul();
                continue;
            }
        }

        const bool rabbitHidingAtWarren = (a.species == 3 && !a.emigrating &&
                                           planar(a.p, a.home) < .8f &&
                                           planar(a.threat, a.home) > 3.f &&
                                           planar(eye, a.home) > 3.f);
        if (!(rabbitHidingAtWarren && (a.state == LayDown || a.state == Rest)) &&
            (a.suspicion > 1.36f * a.nerve || (noise > 0 && stimulus > 2.8f))) {
            if (a.fear <= 0 && stimulus >= 1.35f && a.group) {
                for (auto& mate : animals) if (&mate != &a && mate.group == a.group && planar(a.p, mate.p) < 22.f) {
                    mate.alarm = 2.2f;
                    mate.threat = a.threat;
                }
            }
            if (prevFear <= 0.f) {
                if (!a.woundedByPlayer && a.trauma <= .05f) {
                    a.panic = std::min(2.f, a.panic + .55f);
                    if (a.panic >= 1.f && a.species != 5) {
                        triggerEmigration(a, animals);
                    } else {
                        relocateFromThreat(a, a.threat, rng, false);
                    }
                } else {
                    relocateFromThreat(a, a.threat, rng, true);
                }
            } else {
                a.fear = std::max(a.fear, 10.f);
            }
        }
        if (a.emigrating) a.fear = std::max(a.fear, 12.f);
        // Spatial wildlife vocalizations: fire alarm calls ONLY on true calm-to-flee transitions
        // (never during continuous pursuit re-clamping) and suppress repeated snorts on wounded game.
        a.alarmCallCooldown = std::max(0.f, a.alarmCallCooldown - dt);
        if (prevFear <= 0.f && a.fear >= 4.5f && a.alarmCallCooldown <= 0.f &&
            !a.woundedByPlayer && a.trauma <= .25f) {
            static constexpr float alarmHeight[6] = {1.35f, 1.10f, .55f, .10f, .42f, 1.15f};
            static constexpr float alarmGain[6]   = { .95f,  .90f, .85f, .65f, .78f,  .95f};
            int sp = std::clamp(a.species, 0, 5);
            animalSounds.push_back({a.p + Vec3{0.f, alarmHeight[sp], 0.f}, sp, true, alarmGain[sp]});
            a.alarmCallCooldown = roll(rng, 20.f, 35.f);
        }
        bool crepuscular = (hour >= 5.f && hour <= 8.5f) || (hour >= 17.5f && hour <= 21.f);
        if (a.state != Run && a.state != Hurt && a.state != Rest && callQuietTimer <= 0.f && noise <= 0.f) {
            float rainQuiet = 1.f - .55f * weather.rain;
            float callRate = (crepuscular ? 1.45f : 1.0f) * rainQuiet *
                             (a.mateNeed > .60f && (a.species == 0 || a.species == 2) ? 1.55f : 1.f);
            a.callTimer -= dt * callRate;
            if (a.callTimer <= 0.f) {
                int sp = std::clamp(a.species, 0, 5);
                if (sp == 0 && (a.state == Idle || a.state == Alert || a.state == Walk)) {
                    animalSounds.push_back({a.p + Vec3{0.f, 1.35f, 0.f}, 0, false, .90f});
                    a.callTimer = roll(rng, 35.f, 75.f);
                } else if (sp == 1 && (a.state == Idle || a.state == Feed || a.state == Walk)) {
                    animalSounds.push_back({a.p + Vec3{0.f, 1.10f, 0.f}, 1, false, .58f});
                    a.callTimer = roll(rng, 40.f, 85.f);
                } else if (sp == 2 && (a.state == Feed || a.state == Walk || a.state == Idle)) {
                    animalSounds.push_back({a.p + Vec3{0.f, .50f, 0.f}, 2, false, .68f});
                    a.callTimer = roll(rng, 22.f, 52.f);
                } else if (sp == 3 && a.state == Alert) {
                    animalSounds.push_back({a.p + Vec3{0.f, .10f, 0.f}, 3, false, .45f});
                    a.callTimer = roll(rng, 30.f, 65.f);
                } else if (sp == 4 && (a.state == Idle || a.state == Alert || a.state == Walk)) {
                    animalSounds.push_back({a.p + Vec3{0.f, .42f, 0.f}, 4, false, .62f});
                    a.callTimer = roll(rng, 32.f, 70.f);
                } else if (sp == 5 && (a.state == Idle || a.state == Alert)) {
                    animalSounds.push_back({a.p + Vec3{0.f, 1.15f, 0.f}, 5, false, .75f});
                    a.callTimer = roll(rng, 55.f, 120.f);
                } else {
                    a.callTimer = roll(rng, 10.f, 22.f);
                }
            }
        }
        a.fear = std::max(0.f, a.fear - dt);
        // 4 Basic Needs: Hunger, Thirst, Shelter, Mate (rain strongly drives shelter-seeking in woods).
        float thirstRate = (a.species == 3 ? .0016f : a.species == 4 ? .0024f : .0030f) * (a.state == Run ? 1.7f : 1.f);
        float hungerRate = crepuscular ? (a.species == 4 ? .0048f : .0038f) : .0026f;
        a.thirst = std::min(1.f, a.thirst + dt * thirstRate);
        a.hunger = std::min(1.f, a.hunger + dt * hungerRate);
        float shelterDelta = (weather.rain * .039f + weather.gust * .005f + (restPeriod(a.species, hour) ? .005f : -.0015f)
                             + (a.trauma > .15f ? .025f : 0.f) + (a.fatigue > .60f ? .008f : 0.f));
        if (a.state == Rest) shelterDelta = -.012f;
        a.shelterNeed = saturate(a.shelterNeed + dt * shelterDelta);
        bool nearMate = false;
        if (a.species <= 2) {
            for (const auto& other : animals) {
                if (&other != &a && other.state != Fall && !other.recovered &&
                    ((a.species == 2 && other.species == 2) || (a.species != 2 && other.species == (1 - a.species))) &&
                    planar(a.p, other.p) < 22.f) {
                    nearMate = true;
                    break;
                }
            }
            a.mateNeed = saturate(a.mateNeed + dt * (nearMate ? -.015f : (crepuscular ? .0020f : .0012f)));
        }
        // Slow natural migration across meadows, creeks and wooded ridges.
        a.migrationTimer -= dt;
        if (a.migrationTimer <= 0.f && a.state != Run && a.state != Hurt && a.fear <= 0.f) {
            a.migrationTimer = roll(rng, 140.f, 260.f);
            a.migrationGoal = pickMigrationPoint(a, rng);
            // Gently drift forage patch toward migrationGoal (preserving local bedding/habitat pacing).
            Vec3 drifted = nearbyGround(a.forage * .55f + a.migrationGoal * .45f);
            if (a.waryTimer <= 0.f || planar(drifted, a.threat) > 120.f) {
                a.forage = drifted;
            }
        }
        if (a.state == Hurt && a.time < .55f) continue;
        // Smooth laying-down & getting-up lifecycle transitions (never snap upright in 1 frame).
        if (a.state == LayDown) {
            if (a.fear > 0.f && !rabbitHidingAtWarren) {
                startGetUp(a, Run, true);
                continue;
            }
            if (a.time >= a.blendDuration) {
                state(a, Rest, 0.f);
                if (!a.beddedSign) {
                    float bedScale = (a.species == 3) ? .45f : (a.species == 4) ? .58f : (a.species == 2) ? .90f : (a.species == 5) ? 1.35f : 1.10f;
                    marks.push_back({a.p, a.yaw, 0.f, a.species, false, 0.f, BloodKind::LightFlesh, SignKind::Bed, false, bedScale, a.id});
                    a.beddedSign = true;
                }
            }
            continue;
        }
        if (a.state == GetUp) {
            if (a.fear > 0.f && a.blendDuration > .55f) {
                a.wakeTarget = Run;
                a.blendDuration = std::max(a.time + .08f, .48f);
            }
            if (a.time >= a.blendDuration) {
                State nextSt = a.fear > 0.f ? Run : a.wakeTarget;
                a.beddedSign = false;
                if (nextSt == Run) {
                    a.vigilance = 0;
                    flee(a, a.threat, dt, marks, space, weather, eye, brushEvents, animalSplashes, rng, isProtectedTrackAnimal(a.id));
                } else if (nextSt == Feed || nextSt == Drink) {
                    planActivity(a, nextSt, rng, space, animals);
                } else {
                    state(a, nextSt, .15f);
                    if (nextSt == Idle) a.pause = roll(rng, 2.5f, 5.5f);
                    if (nextSt == Alert) {
                        a.route.clear();
                        if (a.lureActive) {
                            a.vigilance = roll(rng, 1.2f, 2.2f);
                            a.yaw = std::atan2(a.p.x - a.lureTarget.x, a.p.z - a.lureTarget.z);
                        } else {
                            a.yaw = std::atan2(a.p.x - a.threat.x, a.p.z - a.threat.z);
                        }
                    }
                }
            }
            continue;
        }
        if (a.fear > 0) {
            a.preyAnimalId = 0;
            if (a.state == Rest) {
                if (rabbitHidingAtWarren) { a.fear = 0.f; continue; }
                startGetUp(a, Run, true);
                continue;
            }
            a.vigilance = 0;
            flee(a, a.threat, dt, marks, space, weather, eye, brushEvents, animalSplashes, rng, isProtectedTrackAnimal(a.id));
            continue;
        }
        if (a.suspicion > .40f * a.nerve && a.alertCooldown <= 0.f) {
            a.preyAnimalId = 0;
            if (a.state == Rest) {
                if (rabbitHidingAtWarren) continue;
                startGetUp(a, Alert, true);
                continue;
            }
            if (a.state != Alert || a.alertHold <= 0.f) {
                const float minHold = (a.species == 3 || a.species == 4) ? 3.0f : 4.0f;
                const float maxHold = (a.species == 3 || a.species == 4) ? 4.5f : 7.0f;
                a.alertHold = roll(rng, minHold, maxHold);
                a.vigilance = 0.f;
                state(a, Alert);
                a.route.clear();
            }
            a.alertHold -= dt;
            a.yaw = std::atan2(a.p.x - a.threat.x, a.p.z - a.threat.z);
            if (a.alertHold > 0.f) {
                continue;
            }
            // Bounded scan window expired: resolve naturally instead of staying frozen in Alert.
            if (stimulus > .35f || a.suspicion > .40f * a.nerve) {
                const float awayAng = std::atan2(a.p.z - a.threat.z, a.p.x - a.threat.x);
                const float slipDist = (a.species == 3) ? roll(rng, 18.f, 32.f) : roll(rng, 28.f, 55.f);
                constexpr float slipBound = vhunt::playLimit - 24.f;
                Vec3 bestSlip{};
                float bestScore = -1e9f;
                for (float turn : {0.f, .45f, -.45f, .95f, -.95f, 1.45f, -1.45f}) {
                    float ang = awayAng + turn;
                    Vec3 cand = nearbyGround({
                        std::clamp(a.p.x + slipDist * std::cos(ang), -slipBound, slipBound),
                        0.f,
                        std::clamp(a.p.z + slipDist * std::sin(ang), -slipBound, slipBound)
                    });
                    if (planar(cand, a.p) < 8.f) continue;
                    float awayGain = planar(cand, a.threat) - planar(a.p, a.threat);
                    float coverBonus = 0.f;
                    Vec3 probe{cand.x, cand.y + .75f, cand.z};
                    for (int k = 0; k < 4; ++k) {
                        float pa = k * (iron::pi * .5f);
                        if (vhunt::trunkContact(probe, {cand.x + 7.f * std::cos(pa), cand.y + .75f, cand.z + 7.f * std::sin(pa)}) <= 1.f)
                            coverBonus += 14.f;
                    }
                    float score = awayGain + coverBonus - std::abs(turn) * 18.f;
                    if (score > bestScore) {
                        bestScore = score;
                        bestSlip = cand;
                    }
                }
                bool slipped = false;
                if (bestScore > -1e8f && navigate(a, bestSlip)) {
                    a.intent = Idle;
                    state(a, Walk);
                    a.waryTimer = std::max(a.waryTimer, 30.f);
                    a.suspicion = std::min(a.suspicion, .32f * a.nerve);
                    a.alertCooldown = roll(rng, 10.f, 16.f);
                    a.alertHold = 0.f;
                    slipped = true;
                }
                if (!slipped) {
                    if (stimulus > .70f) {
                        a.fear = std::max(a.fear, 6.f);
                        a.waryTimer = std::max(a.waryTimer, 30.f);
                        a.alertCooldown = roll(rng, 10.f, 16.f);
                        a.alertHold = 0.f;
                        flee(a, a.threat, dt, marks, space, weather, eye, brushEvents, animalSplashes, rng, isProtectedTrackAnimal(a.id));
                    } else {
                        state(a, Idle);
                        a.pause = roll(rng, 1.5f, 2.5f);
                        a.suspicion = std::min(a.suspicion, .32f * a.nerve);
                        a.alertCooldown = roll(rng, 6.f, 10.f);
                        a.alertHold = 0.f;
                    }
                }
                continue;
            }
        }
        if (a.state == Alert && a.vigilance > 0) {
            a.vigilance -= dt;
            if (a.vigilance <= 0) {
                if (a.lureActive) {
                    if (navigate(a, a.lureTarget)) {
                        a.intent = Idle;
                        state(a, Walk);
                    } else {
                        a.lureActive = false;
                    }
                } else if (a.intent == Feed) {
                    state(a, Feed);
                }
            }
            continue;
        }
        if (a.state == Run || a.state == Alert) {
            const bool wasSuspicionAlert = (a.state == Alert && a.alertHold > 0.f);
            a.alertHold = 0.f;
            a.route.clear();
            if (wasSuspicionAlert) {
                a.alertCooldown = std::max(a.alertCooldown, roll(rng, 6.f, 10.f));
                if (a.intent == Feed && a.hunger > .16f) {
                    state(a, Feed);
                    a.pause = std::max(a.pause, 16.f);
                } else {
                    state(a, Idle);
                    a.pause = roll(rng, 1.5f, 2.5f);
                }
            } else {
                state(a, Idle);
                a.pause = a.waryTimer > 0.f ? 2.5f : 1.5f;
            }
        }

        // Red Fox (species 4) small-predator stalking behavior near active rabbits:
        if (a.species == 4 && a.state != Rest && a.thirst < .72f && (a.hunger > .22f || crepuscular)) {
            const Animal* prey = nullptr;
            float bestPreyD = 48.f;
            for (const auto& cand : animals) {
                if (cand.species != 3 || cand.state == Fall || cand.recovered) continue;
                bool hiddenInWarren = (planar(cand.p, cand.home) < 1.2f && (cand.state == Rest || cand.state == LayDown));
                if (hiddenInWarren) continue;
                float d = planar(a.p, cand.p);
                if (d < bestPreyD) { bestPreyD = d; prey = &cand; }
            }
            if (prey) {
                a.preyAnimalId = prey->id;
                if (bestPreyD <= 5.5f) {
                    a.route.clear();
                    a.preyAnimalId = 0;
                    state(a, Alert);
                    a.vigilance = roll(rng, 1.0f, 2.2f);
                    a.yaw = std::atan2(a.p.x - prey->p.x, a.p.z - prey->p.z);
                    continue;
                }
                a.rethink -= dt;
                if (a.state != Walk || a.route.empty() || a.rethink <= 0.f) {
                    a.rethink = 1.4f;
                    Vec3 stalkPt = nearbyGround(prey->p + (a.p - prey->p) * (3.5f / std::max(3.5f, bestPreyD)));
                    if (navigate(a, stalkPt)) {
                        a.intent = Idle;
                        state(a, Walk);
                    }
                }
                if (a.state == Walk && !a.route.empty()) {
                    move(a, tr.walk * .92f, dt, marks, space, weather, eye, brushEvents, animalSplashes, rng, isProtectedTrackAnimal(a.id));
                    continue;
                }
            } else if (a.preyAnimalId != 0) {
                a.preyAnimalId = 0;
                a.route.clear();
                state(a, Idle);
                a.pause = roll(rng, 2.f, 4.f);
                continue;
            }
        }

        bool sleepy = restPeriod(a.species, hour) || a.fatigue > .68f || a.trauma > .22f || a.shelterNeed > .72f;
        bool needRest = (a.trauma > .22f || a.fatigue > .68f || a.shelterNeed > .72f);
        bool canSleep = sleepy && a.thirst < .72f && (a.hunger < .75f || (needRest && a.hunger < .92f));
        bool windRestless = (windNerves > .55f && a.time > 25.f && a.hunger > .45f && a.trauma <= .15f && weather.rain < .20f);
        bool stayResting = !windRestless &&
                           ((sleepy && a.thirst < .78f && (a.hunger < .86f || a.time < 12.f)) ||
                            ((a.trauma > .15f || a.fatigue > .10f) && a.thirst < .78f && a.hunger < .92f));
        if (a.state == Drink && a.thirst > .14f && a.pause > 0) {
            a.thirst = std::max(0.f, a.thirst - dt * .070f);
            a.pause -= dt;
            continue;
        }
        if (a.state == Rest) {
            if (stayResting || (rabbitHidingAtWarren && (a.suspicion > .15f || a.time < 12.f || planar(eye, a.home) < 20.f))) continue;
            // Calm wake-up: rise smoothly and route toward urgent need if waking hungry/thirsty.
            State wakeGoal = a.thirst >= .72f ? Drink : a.hunger >= .75f ? Feed : Idle;
            startGetUp(a, wakeGoal, false);
            continue;
        }
        if (a.state == Feed && a.hunger > .16f && a.thirst < .78f && a.pause > 0) {
            float weatherFeed = (1.f + .45f * weather.fog) * (1.f - .25f * windNerves);
            float feedTime = (a.species == 3 ? 3.8f : a.species == 4 ? 4.8f : a.species == 2 ? 10.f : a.species == 5 ? 9.f : 6.f) *
                             (a.waryTimer > 0.f ? .60f : 1.f) * weatherFeed;
            if (a.time > feedTime) {
                state(a, Alert);
                a.vigilance = roll(rng, .8f, 2.f);
                a.yaw += roll(rng, -.75f, .75f);
                continue;
            }
            a.hunger = std::max(0.f, a.hunger - dt * .034f);
            if (a.species == 3) a.thirst = std::max(0.f, a.thirst - dt * (.006f + .008f * weather.wetness));
            a.pause -= dt;
            continue;
        }
        if (a.state == Idle && a.pause > 0 && a.thirst < .78f) { a.pause -= dt; continue; }
        State desire = a.thirst > .72f ? Drink
                     : canSleep ? Rest
                     : (a.hunger > .32f || a.mateNeed > .72f) ? Feed
                     : Idle;
        if (a.state != Walk || (!a.lureActive && a.alertCooldown <= 0.f && desire == Drink && a.intent != Drink)) planActivity(a, desire, rng, space, animals);
        if (a.state != Walk) continue;
        move(a, a.lureActive ? (tr.walk * .82f) : tr.walk, dt, marks, space, weather, eye, brushEvents, animalSplashes, rng, isProtectedTrackAnimal(a.id));
        if (a.state == Walk && a.route.empty()) {
            if (a.lureActive) {
                a.lureActive = false;
                state(a, Alert);
                a.vigilance = roll(rng, 3.0f, 5.0f);
            } else if (a.intent == Rest) {
                startLayDown(a);
            } else {
                state(a, a.intent);
                a.pause = a.intent == Drink ? 20.f : a.intent == Feed ? 22.f : roll(rng, 5, 12);
            }
        }
    }
    bearAssaultActive = anyBearCharging && !playerMauled;
    // Off-map emigration departures (only healthy severely startled animals reaching reserve border).
    bool departedAny = false;
    constexpr float departBand = vhunt::playLimit - 12.f;
    std::erase_if(animals, [&](const Animal& a) {
        if (!a.emigrating || a.woundedByPlayer || a.trauma > .05f || a.state == Fall || a.recovered) return false;
        if (std::abs(a.p.x) < departBand && std::abs(a.p.z) < departBand) return false;
        int edge = (a.p.x <= -departBand) ? 0
                 : (a.p.x >=  departBand) ? 1
                 : (a.p.z <= -departBand) ? 2 : 3;
        bool merged = false;
        for (auto& p : pendingPacks) {
            if (p.species == a.species && p.departedEdge == edge && p.timer > 20.f && p.count < 6) {
                p.count += 1;
                merged = true;
                break;
            }
        }
        if (!merged) {
            pendingPacks.push_back({a.species, 1, roll(rng, 25.f, 55.f), edge});
        }
        departedAny = true;
        return true;
    });
    if (departedAny) ++migrationEpoch;

    // Fresh replacement pack immigration from a different reserve boundary edge.
    if (!pendingPacks.empty()) {
        std::vector<PendingPack> remaining;
        bool arrivedAny = false;
        for (auto& p : pendingPacks) {
            p.timer -= dt;
            if (p.timer <= 0.f) {
                spawnImmigrantPack(p, eye, animals, nextAnimalId, rng);
                arrivedAny = true;
            } else {
                remaining.push_back(p);
            }
        }
        pendingPacks = std::move(remaining);
        if (arrivedAny) ++migrationEpoch;
    }

    noise = std::max(0.f, noise - dt);
    if (noise <= 0.f) noiseRadius = 53.f;
}

std::vector<GameZone> Sim::gameZones() const {
    auto questTargets = [&](int sp) -> bool {
        if (!activeQuest.active || activeQuest.freeRoam) return false;
        int nObj = std::min(activeQuest.objectiveCount, 2);
        for (int i = 0; i < nObj; ++i) {
            if (activeQuest.targetSpecies[i] == sp && activeQuest.targetCount[i] > 0) return true;
        }
        return false;
    };

    struct Cluster {
        float sumX = 0.f, sumZ = 0.f;
        float maxDist = 0.f;
        int count = 0;
        std::array<int, 5> speciesCount{}; // 0..4 (Bear=5 strictly excluded from normal clustering)
    };
    std::vector<Cluster> clusters;
    constexpr float mergeRadius = 310.f;
    for (const auto& a : animals) {
        if (a.recovered || a.state == Fall || a.species == 5) continue;
        Vec3 pt = a.forage;
        int best = -1;
        float bestD = mergeRadius;
        for (int i = 0; i < int(clusters.size()); ++i) {
            float cx = clusters[i].sumX / float(clusters[i].count);
            float cz = clusters[i].sumZ / float(clusters[i].count);
            float d = std::hypot(pt.x - cx, pt.z - cz);
            if (d < bestD) { bestD = d; best = i; }
        }
        if (best < 0) {
            Cluster c;
            c.sumX = pt.x;
            c.sumZ = pt.z;
            c.count = 1;
            c.speciesCount[std::clamp(a.species, 0, 4)] = 1;
            clusters.push_back(c);
        } else {
            auto& c = clusters[best];
            c.sumX += pt.x;
            c.sumZ += pt.z;
            c.count += 1;
            c.speciesCount[std::clamp(a.species, 0, 4)] += 1;
            float cx = c.sumX / float(c.count);
            float cz = c.sumZ / float(c.count);
            c.maxDist = std::max(c.maxDist, std::hypot(pt.x - cx, pt.z - cz));
        }
    }
    // Sort largest clusters first and keep 4..6 broad habitat circles.
    std::sort(clusters.begin(), clusters.end(),
              [](const Cluster& a, const Cluster& b) { return a.count > b.count; });
    if (clusters.size() > 6) clusters.resize(6);

    auto roughZoneOffset = [](float cx, float cz, std::uint32_t salt, float minJit, float maxJit) -> std::pair<float, float> {
        std::uint32_t h = static_cast<std::uint32_t>(std::lround(cx * 13.f) ^ (std::lround(cz * 37.f) << 7) ^ (salt * 2654435761u));
        h ^= (h >> 16);
        h *= 0x7feb352du;
        h ^= (h >> 15);
        float angle = float(h & 0xFFFFu) * (2.f * iron::pi / 65536.f);
        float jitter = minJit + float((h >> 16) & 0xFFu) * ((maxJit - minJit) / 255.f);
        float zx = std::clamp(cx + std::cos(angle) * jitter, 110.f - vhunt::playLimit, vhunt::playLimit - 110.f);
        float zz = std::clamp(cz + std::sin(angle) * jitter, 110.f - vhunt::playLimit, vhunt::playLimit - 110.f);
        return {zx, zz};
    };

    std::vector<GameZone> zones;
    zones.reserve(clusters.size() + 2);
    for (size_t i = 0; i < clusters.size(); ++i) {
        const auto& c = clusters[i];
        float cx = c.sumX / float(c.count);
        float cz = c.sumZ / float(c.count);
        // Dominant species (weighted slightly toward larger trophy game & foxes for map variety)
        int dom = 0;
        float bestWeight = -1.f;
        static constexpr float spWeight[5] = {1.35f, 1.0f, 1.25f, 0.85f, 1.10f};
        for (int s = 0; s < 5; ++s) {
            float w = float(c.speciesCount[s]) * spWeight[s];
            if (w > bestWeight) { bestWeight = w; dom = s; }
        }
        auto [zx, zz] = roughZoneOffset(cx, cz, static_cast<std::uint32_t>(dom), 25.f, 45.f);
        float rad = std::clamp(118.f + c.maxDist * 0.22f, 115.f, 160.f);
        zones.push_back({zx, zz, rad, dom, ZoneMarkKind::Circle});
    }

    // Active Fox quest guarantee: solitary Red Foxes get outvoted inside multi-animal clusters,
    // so when a Fox contract is active, guarantee at least one sharpie FOX circle on the map.
    if (questTargets(4)) {
        bool hasFoxZone = std::any_of(zones.begin(), zones.end(), [](const GameZone& z) {
            return z.species == 4 && z.markKind == ZoneMarkKind::Circle;
        });
        if (!hasFoxZone) {
            for (const auto& a : animals) {
                if (a.species != 4 || a.recovered || a.state == Fall) continue;
                auto [zx, zz] = roughZoneOffset(a.forage.x, a.forage.z, 4u ^ a.id, 25.f, 45.f);
                GameZone foxZone{zx, zz, 125.f, 4, ZoneMarkKind::Circle};
                if (zones.size() >= 6) {
                    // Replace the smallest-count non-quest zone if already at 6 circles.
                    bool replaced = false;
                    for (int k = int(zones.size()) - 1; k >= 0; --k) {
                        if (!questTargets(zones[static_cast<size_t>(k)].species)) {
                            zones[static_cast<size_t>(k)] = foxZone;
                            replaced = true;
                            break;
                        }
                    }
                    if (!replaced) zones.back() = foxZone;
                } else {
                    zones.push_back(foxZone);
                }
                break;
            }
        }
    }

    // Active Bear quest ONLY: emit a vague wide-area sharpie 'X' anchored to the bear's
    // initial territory (nativeHome, NEVER live position a.p) with a 35..65m deterministic offset.
    // Free Roam & non-Bear quests strictly emit ZERO Bear markers.
    if (questTargets(5)) {
        for (const auto& a : animals) {
            if (a.species != 5 || a.recovered || a.state == Fall) continue;
            auto [zx, zz] = roughZoneOffset(a.nativeHome.x, a.nativeHome.z, 5u ^ (a.id * 17u), 35.f, 65.f);
            zones.push_back({zx, zz, 130.f, 5, ZoneMarkKind::VagueCross});
            break;
        }
    }

    return zones;
}
} // namespace reserve
