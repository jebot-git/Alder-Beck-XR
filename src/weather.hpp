#pragma once
#include "vector.hpp"
#include <string>

namespace reserve {
struct Weather {
    iron::Vec3 wind{};
    float rain = 0, fog = 0, gust = 0, daylight = 0, cloud = 0, wetness = 0;
    float elapsed = 0;
    float gustClock = 0;
    Weather() { advance(0, 6.25f); }
    void advance(float dt, float hour);
    // Advance subtle breeze gusts without cycling weather fronts or rain/fog presets.
    void advanceStatic(float dt, float hour);
    const char* sky() const;
    std::string windText() const;
};
} // namespace reserve
