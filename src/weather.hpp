#pragma once
#include "vector.hpp"
#include <cstdint>
#include <string>

namespace reserve {

enum class WeatherPreset : std::uint8_t {
    ClearFair = 0,
    LightBreeze = 1,
    MorningMist = 2,
    RainShowers = 3,
    DenseFog = 4,
    HeavyRain = 5
};

inline constexpr int kWeatherPresetCount = 6;

const char* weatherPresetLabel(WeatherPreset p);
bool isAdverseWeather(WeatherPreset p);
std::string formatClockHHMM(float hour);

struct Weather {
    iron::Vec3 wind{};
    float rain = 0, fog = 0, gust = 0, daylight = 0, cloud = 0, wetness = 0;
    float elapsed = 0;
    float gustClock = 0;
    Weather() { advance(0, 6.25f); }
    void advance(float dt, float hour);
    // Advance subtle breeze gusts without cycling weather fronts or rain/fog presets.
    void advanceStatic(float dt, float hour);
    // Apply a calibrated session preset immediately at the requested clock hour.
    void applyPreset(WeatherPreset preset, float hour);
    const char* sky() const;
    std::string windText() const;
};
} // namespace reserve
