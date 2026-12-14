#pragma once
#include "simulation.hpp"
#include "firearms.hpp"
#include <string>

namespace reserve {

struct SaveSnapshot {
    iron::Vec3 playerPos{};
    iron::Vec3 startPos{};
    float playerYaw = 0.f;
    int equipped = 0;
    bool braced = false;
    int blindIndex = 0;
    int lureType = 0; // 0 = Deer, 1 = Boar
};

std::string defaultSavePath();
bool saveExists(const std::string& path);

bool saveGame(const std::string& path,
              const SaveSnapshot& snap,
              const Sim& sim,
              const FirearmSystem& firearms,
              std::string* err = nullptr);

bool loadGame(const std::string& path,
              SaveSnapshot& snap,
              Sim& sim,
              FirearmSystem& firearms,
              std::string* err = nullptr);

bool testSaveGame();

} // namespace reserve
