// test_resdir.cpp -- the res/ overlay (--res-overlay, #1542): the e2e frozen
// world resolves AHEAD of the real res/ tree, one rule for files and directory
// listings alike, with fall-through for everything the overlay does not carry.
// The overlay is process-global and root() freezes on first use, so this test
// sets it once, before any path() call, and checks both sides of the rule.
//
// Build & run (from repo root): see Makefile ($(TESTDIR)/test_resdir).

#include "resdir.h"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

#include "tchecks.h"

int main() {
    namespace fs = std::filesystem;
    const std::string dir = "tmp/test_resdir_overlay";
    fs::create_directories(dir + "/res/ships");
    std::ofstream(dir + "/res/ships/frozen.json") << "{}";

    resdir::setOverlay(dir);
    const std::string root = fs::absolute(dir).string() + "/";

    // The overlay wins for a file it carries...
    CHECK(resdir::path("res/ships/frozen.json") == root + "res/ships/frozen.json",
          "overlay file resolves ahead of the real tree");
    // ...and for a directory: the VAB picker and system menu list the frozen tree.
    CHECK(resdir::path("res/ships") == root + "res/ships",
          "overlay directory wins, so listings freeze with the content");
    // A leading "./" is stripped before the lookup (old saves spell it that way).
    CHECK(resdir::path("./res/ships/frozen.json") == root + "res/ships/frozen.json",
          "./res/ spelling reaches the overlay too");

    // Fall-through: content the overlay does not carry resolves to the real tree.
    const std::string sys = resdir::path("res/systems/ksp_system.json");
    CHECK(fs::exists(sys), "fall-through path exists");
    CHECK(sys.find("test_resdir_overlay") == std::string::npos,
          "fall-through does not land in the overlay");

    // Non-res and absolute paths never see the overlay.
    CHECK(resdir::path("e2e/run.py") == "e2e/run.py", "non-res path passes through");
    CHECK(resdir::path("/etc/hostname") == "/etc/hostname", "absolute path passes through");

    fs::remove_all(dir);

    if(g_failures == 0) {
        std::printf("test_resdir: %d checks, all passed\n", g_checks);
        return 0;
    }
    std::printf("test_resdir: %d checks, %d FAILURES\n", g_checks, g_failures);
    return 1;
}
