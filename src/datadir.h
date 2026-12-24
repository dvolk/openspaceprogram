#pragma once

// datadir.h -- per-user data dir (saves/, screenshots/, ships/, settings.json).
// Default is the per-OS user data dir (SDL_GetPrefPath); --data-dir overrides.

#include <SDL3/SDL.h>

#include <nlohmann/json.hpp>

#include <filesystem>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>

namespace datadir {

static const char *kAppName = "openspaceprogram";

// Create dir (and parents). Non-throwing: a failure surfaces at the first
// write, not as an uncaught exception at startup.
inline void make_dir(const std::string &dir) {
    if(dir.empty()) { return; }
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
}

/* The one way the game writes a JSON file, and it is write-then-rename (#304):
   an ofstream truncates its target the moment it opens, so a crash mid-write
   leaves a half-written file. Write <path>.tmp and rename: within one
   filesystem rename is atomic, so readers see the whole old or whole new file.
   Throws with the reason; every failure path unlinks the temp. */
inline void writeJson(const std::string &path, const nlohmann::json &j) {
    /* Serialize BEFORE opening anything: dump() throws on invalid UTF-8 and a
       throw with the temp already open would leave it behind. */
    const std::string text = j.dump(2) + "\n";
    const std::string tmp = path + ".tmp";
    {
        std::ofstream f(tmp.c_str());
        if(!f.is_open()) { throw std::runtime_error("cannot write " + path); }
        f << text;
        /* close() is where a full disk actually surfaces; the destructor closes
           only after the rename, so an unchecked failure installs a truncated
           temp -- the exact outcome this function exists to prevent. */
        f.close();
        if(!f.good()) {
            std::error_code ec;
            std::filesystem::remove(tmp, ec);   // best effort: the throw is the answer
            throw std::runtime_error("error writing " + path);
        }
    }
    std::error_code ec;
    std::filesystem::rename(tmp, path, ec);
    if(ec) {
        std::error_code rm;
        std::filesystem::remove(tmp, rm);
        throw std::runtime_error("cannot install " + path + ": " + ec.message());
    }
}

// The data directory (trailing '/'). Empty until init(); accessors then fall
// back to cwd-relative names.
inline std::string &dir() {
    static std::string d;
    return d;
}

inline void set(const std::string &d) {
    std::string n = d;
    while(n.size() > 1 && (n.back() == '/' || n.back() == '\\')) {
        n.pop_back();
    }
    if(n.empty()) { return; }   // nothing to set (an empty dir would be "/")
    dir() = n + "/";
    make_dir(dir());
}

inline const std::string &init(const std::string &override) {
    std::string base = override;
    if(base.empty()) {
        char *p = SDL_GetPrefPath(nullptr, kAppName);
        if(p != nullptr) {
            base = p;
            SDL_free(p);
        } else {
            base = ".";   // no HOME / XDG_DATA_HOME (bare container): cwd
        }
    }
    set(base);
    printf("Data directory: %s\n", dir().c_str());
    return dir();
}

// User content never lands in the install tree.
inline const std::string saves() { return dir() + "saves"; }
inline const std::string screenshots() { return dir() + "screenshots"; }
inline const std::string ships() { return dir() + "ships"; }
/* Flight recorder traces (#662) -- only for runs that never claimed a game
   NAME (a --startship boot, scripted runs); a named run's trace lands beside
   that game's saves instead (World::openRecorder). */
inline const std::string flights() { return dir() + "flights"; }
/* --aero-sweep polars (--sweep-out NAME). Its own home rather than flights/:
   a polar measures a hull, a trace records a run, and one directory of both
   would make every glob ambiguous about what it found. */
inline const std::string sweeps() { return dir() + "sweeps"; }
inline const std::string settings_file() { return dir() + "settings.json"; }

}   // namespace datadir
