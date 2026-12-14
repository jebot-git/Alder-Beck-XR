#include "weather.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace reserve {
namespace {
float smooth(float t) {
    t = std::clamp(t, 0.f, 1.f);
    return t * t * (3 - 2 * t);
}
struct Front { float cloud, rain, haze, speed, bearing; };
// Unevenly spaced watches move through clearing, drizzle, squalls and mist.
constexpr std::array<Front, 8> fronts{{
    {.12f, 0, 0.f, 1.3f, .6f},  {.64f, .08f, .18f, 2.7f, 1.4f},
    {.96f, .85f, .36f, 5.1f, 2.1f}, {.82f, .42f, .63f, 2.6f, 2.5f},
    {.26f, 0, .38f, 1.4f, 3.8f}, {.15f, 0, 0.f, 2.1f, 4.2f},
    {.78f, .24f, .27f, 3.3f, 5.0f}, {.45f, 0, .62f, .9f, 5.8f}
}};
} // namespace

void Weather::advance(float dt, float hour) {
    elapsed += dt;
    float phase = elapsed / 81.f + .12f * std::sin(elapsed / 55.f);
    int index = int(std::floor(phase)) % int(fronts.size());
    if (index < 0) index += int(fronts.size());
    auto a = fronts[index], b = fronts[(index + 1) % fronts.size()];
    float t = smooth(phase - std::floor(phase));
    float arc = std::sin((hour - 5) * iron::pi / 14);
    daylight = smooth((arc + .13f) / .51f);
    gust = .5f + .31f * std::sin(elapsed * .67f) + .19f * std::sin(elapsed * 1.52f);
    cloud = std::lerp(a.cloud, b.cloud, t);
    rain = std::lerp(a.rain, b.rain, t) * (.78f + .28f * gust);
    float speed = std::lerp(a.speed, b.speed, t) * (.74f + .54f * gust);
    float angle = a.bearing + t * iron::wrap(b.bearing - a.bearing) + .14f * std::sin(elapsed * .14f);
    wind = {speed * std::sin(angle), 0, -speed * std::cos(angle)};
    float drying = .004f + .009f * daylight + .002f * speed;
    wetness = std::clamp(wetness + dt * (rain * .085f - drying * wetness), 0.f, 1.f);
    float morning = smooth(1 - std::abs(hour - 5.8f) / 2.5f);
    float baseHaze = std::lerp(a.haze, b.haze, t);
    float rawFog = baseHaze + morning * (.12f + .34f * wetness);
    fog = rawFog < 1e-4f ? 0.f : std::clamp(rawFog, 0.f, 1.f);
}

void Weather::advanceStatic(float dt, float hour) {
    gustClock += dt;
    float phase = elapsed / 81.f + .12f * std::sin(elapsed / 55.f);
    int index = int(std::floor(phase)) % int(fronts.size());
    if (index < 0) index += int(fronts.size());
    auto a = fronts[index], b = fronts[(index + 1) % fronts.size()];
    float t = smooth(phase - std::floor(phase));
    float arc = std::sin((hour - 5) * iron::pi / 14);
    daylight = smooth((arc + .13f) / .51f);
    float breeze = elapsed + gustClock;
    gust = .5f + .31f * std::sin(breeze * .67f) + .19f * std::sin(breeze * 1.52f);
    cloud = std::lerp(a.cloud, b.cloud, t);
    rain = std::lerp(a.rain, b.rain, t) * (.78f + .28f * gust);
    float speed = std::lerp(a.speed, b.speed, t) * (.74f + .54f * gust);
    float angle = a.bearing + t * iron::wrap(b.bearing - a.bearing) + .14f * std::sin(breeze * .14f);
    wind = {speed * std::sin(angle), 0, -speed * std::cos(angle)};
    float morning = smooth(1 - std::abs(hour - 5.8f) / 2.5f);
    float baseHaze = std::lerp(a.haze, b.haze, t);
    float rawFog = baseHaze + morning * (.12f + .34f * wetness);
    fog = rawFog < 1e-4f ? 0.f : std::clamp(rawFog, 0.f, 1.f);
}

const char* Weather::sky() const {
    if (rain > .48f) return "Heavy rain";
    if (rain > .055f) return "Rain";
    if (fog > .40f) return "Mist";
    return cloud > .47f ? "Cloudy" : "Fair";
}

std::string Weather::windText() const {
    constexpr const char* compass[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
    int sector = std::lround(4 * std::atan2(wind.x, -wind.z) / iron::pi);
    return std::string("Wind to ") + compass[(sector + 8) % 8] + "  " +
           std::to_string(int(std::round(iron::length(wind) * 3.6f))) + " km/h";
}
} // namespace reserve
