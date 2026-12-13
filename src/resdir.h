#pragma once

// resdir.h -- read-only assets (the res/ tree). Game code names assets
// "res/..."; path() resolves onto root() at the point of I/O only. The search
// is std::filesystem only, so TUs that link without SDL/GL can use it too.
// --res-overlay puts a second tree AHEAD of root() for res/ paths only: the
// e2e bed flies a frozen copy of the content while res/ itself keeps evolving.

#include <cassert>
#include <filesystem>
#include <string>

namespace resdir {

// The hint, empty until set. root()'s first call freezes it.
inline std::string &hint() {
    static std::string h;
    return h;
}

// Set once root() has searched: after that a hint can never take effect, and a
// silent no-op is how an install-tree launch starts loading the wrong tree.
inline bool &frozen() {
    static bool f = false;
    return f;
}

// Call once at startup with SDL_GetBasePath()'s answer (SDL owns the pointer --
// do not free it). Must precede the first path(); it asserts rather than degrades.
inline void setHint(const char *base) {
    assert(!frozen());
    if(base == nullptr) { return; }
    if(!hint().empty()) { return; }
    hint() = base;
}

// The overlay root (--res-overlay, the e2e frozen world): a directory holding
// its own res/ tree. Empty = off. Must be set before the first path().
inline std::string &overlay() {
    static std::string o;
    return o;
}

inline void setOverlay(const std::string &dir) {
    assert(!frozen());
    namespace fs = std::filesystem;
    std::string s = fs::absolute(dir).string();
    if(!s.empty() && s.back() != '/') { s += '/'; }
    overlay() = s;
}

// The install root that contains res/ (trailing '/'). Resolved once.
inline const std::string &root() {
    static const std::string r = []() -> std::string {
        frozen() = true;
        namespace fs = std::filesystem;
        fs::path p = hint().empty() ? fs::path(".") : fs::path(hint());
        // Each level tries <dir>/res (dev tree) then <dir>/share/openspaceprogram/res (FHS).
        for(int i = 0; i < 8; i++) {
            if(fs::is_directory(p / "res")) {
                std::string s = p.string();
                if(s.empty() || s.back() != '/') { s += '/'; }
                return s;
            }
            const fs::path share = p / "share" / "openspaceprogram";
            if(fs::is_directory(share / "res")) {
                std::string s = share.string();
                if(s.empty() || s.back() != '/') { s += '/'; }
                return s;
            }
            const fs::path parent = p.parent_path();
            if(parent.empty() || parent == p) { break; }
            p = parent;
        }
        return std::string("./");   // bare cwd (a test harness, a lost binary)
    }();
    return r;
}

// Absolute paths pass through; "res/..." is rewritten onto root(); other
// relative paths stay cwd-relative.
inline std::string path(const std::string &p) {
    if(p.empty()) { return p; }
    // Unix or Windows-drive absolute: use as-is.
    if(p[0] == '/' || (p.size() >= 2 && p[1] == ':')) { return p; }
    // A leading "./" (old saves / fixtures) is tolerated and stripped.
    std::string rel = (p.compare(0, 2, "./") == 0) ? p.substr(2) : p;
    if(rel == "res" || rel.compare(0, 4, "res/") == 0) {
        // One rule for files AND directories: the overlay wins where it has
        // the path, so picker listings and save defPaths freeze with the content.
        if(!overlay().empty()) {
            const std::string o = overlay() + rel;
            if(std::filesystem::exists(o)) { return o; }
        }
        return root() + rel;
    }
    return p;
}

}   // namespace resdir
