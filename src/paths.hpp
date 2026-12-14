#pragma once
#include <cstdlib>
#include <filesystem>
#include <string>
#include <string_view>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace reserve {
namespace detail {

inline std::string& runtimeAssetsDir() {
    static std::string dir;
    return dir;
}

inline std::string& runtimeDataDir() {
    static std::string dir;
    return dir;
}

inline std::filesystem::path executableDir(const char* argv0) {
    namespace fs = std::filesystem;
    std::error_code ec;
#if defined(_WIN32)
    wchar_t buf[MAX_PATH]{};
    DWORD len = GetModuleFileNameW(nullptr, buf, MAX_PATH);
    if (len > 0 && len < MAX_PATH) {
        return fs::path(buf).parent_path();
    }
#elif defined(__linux__) && !defined(__ANDROID__)
    fs::path exe = fs::read_symlink("/proc/self/exe", ec);
    if (!ec && !exe.empty()) {
        return exe.parent_path();
    }
#endif
    if (argv0 && *argv0) {
        fs::path p(argv0);
        if (p.has_parent_path()) {
            fs::path canon = fs::weakly_canonical(p, ec);
            if (!ec && canon.has_parent_path()) return canon.parent_path();
            return p.parent_path();
        }
    }
    return {};
}

} // namespace detail

inline void setRuntimePaths(std::string assetsDir, std::string dataDir = {}) {
    if (!assetsDir.empty()) detail::runtimeAssetsDir() = std::move(assetsDir);
    if (!dataDir.empty()) detail::runtimeDataDir() = std::move(dataDir);
}

inline void initRuntimePaths(const char* argv0,
                             std::string_view rootOverride = {},
                             std::string_view dataOverride = {}) {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (!dataOverride.empty()) {
        detail::runtimeDataDir() = std::string(dataOverride);
    }
    if (!rootOverride.empty()) {
        fs::path root(rootOverride);
        fs::path sub = root / "assets";
        if (fs::is_directory(sub, ec)) {
            detail::runtimeAssetsDir() = sub.string();
        } else {
            detail::runtimeAssetsDir() = root.string();
        }
        if (detail::runtimeDataDir().empty()) {
            detail::runtimeDataDir() = (root / "data").string();
        }
        return;
    }
    if (detail::runtimeAssetsDir().empty()) {
        fs::path exeDir = detail::executableDir(argv0);
        if (!exeDir.empty()) {
            fs::path nearExe = exeDir / "assets";
            if (fs::is_directory(nearExe, ec)) {
                detail::runtimeAssetsDir() = nearExe.string();
                return;
            }
        }
        fs::path cwdAssets = fs::current_path(ec) / "assets";
        if (!ec && fs::is_directory(cwdAssets, ec)) {
            detail::runtimeAssetsDir() = cwdAssets.string();
            return;
        }
#ifdef VH_ASSETS
        fs::path baked(VH_ASSETS);
        if (fs::is_directory(baked, ec)) {
            detail::runtimeAssetsDir() = baked.string();
        }
#endif
    }
}

inline std::string assetPath(std::string_view rel = {}) {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::path base;
    if (!detail::runtimeAssetsDir().empty()) {
        base = fs::path(detail::runtimeAssetsDir());
    } else {
        fs::path cwdAssets = fs::current_path(ec) / "assets";
        if (!ec && fs::is_directory(cwdAssets, ec)) {
            base = cwdAssets;
        } else {
#ifdef VH_ASSETS
            base = fs::path(VH_ASSETS);
#else
            base = fs::path("assets");
#endif
        }
    }
    if (rel.empty()) return base.string();
    return (base / fs::path(rel)).string();
}

inline std::string userDataDir() {
    namespace fs = std::filesystem;
    if (!detail::runtimeDataDir().empty()) {
        return detail::runtimeDataDir();
    }
#if defined(_WIN32)
    if (const char* appdata = std::getenv("APPDATA"); appdata && *appdata) {
        return (fs::path(appdata) / "alder-beck").string();
    }
    if (const char* local = std::getenv("LOCALAPPDATA"); local && *local) {
        return (fs::path(local) / "alder-beck").string();
    }
    if (const char* prof = std::getenv("USERPROFILE"); prof && *prof) {
        return (fs::path(prof) / "AppData" / "Roaming" / "alder-beck").string();
    }
#elif defined(__ANDROID__)
    return "/data/local/tmp/alder-beck";
#else
    if (const char* xdg = std::getenv("XDG_DATA_HOME"); xdg && *xdg) {
        return (fs::path(xdg) / "alder-beck").string();
    }
    if (const char* home = std::getenv("HOME"); home && *home) {
        return (fs::path(home) / ".local" / "share" / "alder-beck").string();
    }
#endif
    std::error_code ec;
    fs::path tmp = fs::temp_directory_path(ec);
    if (!ec && !tmp.empty()) return (tmp / "alder-beck").string();
    return "alder-beck-data";
}

inline bool atomicReplaceFile(const std::filesystem::path& tmp,
                              const std::filesystem::path& target,
                              std::string* err = nullptr) {
    namespace fs = std::filesystem;
#ifdef _WIN32
    if (MoveFileExW(tmp.wstring().c_str(), target.wstring().c_str(),
                    MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
        return true;
    }
    DWORD code = GetLastError();
    std::error_code ec;
    fs::remove(tmp, ec);
    if (err) *err = "Atomic save rename failed (Win32 error " + std::to_string(code) + ")";
    return false;
#else
    std::error_code ec;
    fs::rename(tmp, target, ec);
    if (!ec) return true;
    fs::remove(tmp, ec);
    if (err) *err = "Atomic save rename failed: " + ec.message();
    return false;
#endif
}

} // namespace reserve
