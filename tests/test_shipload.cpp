// test_shipload: the GL-free ship/part JSON data model (src/shipdef.cpp).
// Runs from the repo root (needs res/):
//   make test   (or: ./test_shipload)
//
// Covers: catalog + ship-def parsing (the parent-relative tree schema:
// ids, parent/attach/angle/offset/stage, construction-order validation),
// the aggregates the Vehicle would compute, the default-controller rule,
// the attachPose geometry (child pose across mode/angle/offset), the fuel
// group partition (partitionFuelGroups) and the authoring-time fuel-link
// loop check (BuildShip::fuelLinkLoop), the fact that #453's per-part aero
// frames are a no-op on the shipped mounts, and the error paths.

#include "shipdef.h"
#include "drag.h"   // #453: the per-part aero law, pinned against shipped poses
#include "staging.h"  // partDryMass: the other mass sum that reads kResources (#334)

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>   // #1170: the ring-radius pin reads a mesh's vertex lines
#include <dirent.h>
#include <stdexcept>
#include <string>
#include <vector>
#include <sys/stat.h>
#include <unistd.h>

#include <glm/gtc/quaternion.hpp>   // angleAxis / mat3_cast (the symmetry test)
#include "tchecks.h"

static bool expect_throw(const std::function<void()> &fn) {
    try { fn(); }
    catch(const std::runtime_error &) { return true; }
    return false;
}

/* expect_throw only proves SOMETHING was refused. A def can be rejected by a
   neighbouring rule for a completely unrelated reason and the case still
   passes -- one parser case here did exactly that -- so a case written to pin
   one check has to match that check's message. */
static bool expect_throw_saying(const std::function<void()> &fn, const std::string &needle) {
    try { fn(); }
    catch(const std::runtime_error &e) {
        if(std::string(e.what()).find(needle) == std::string::npos) {
            printf("   refused, but not for the expected reason: %s\n", e.what());
            return false;
        }
        return true;
    }
    return false;
}

static bool near(double a, double b) { return std::fabs(a - b) < 1e-6; }
static bool vnear(const glm::dvec3 &a, const glm::dvec3 &b) {
    return glm::length(a - b) < 1e-6;
}
static bool mnear(const glm::dmat3 &a, const glm::dmat3 &b) {
    const glm::dmat3 d = a - b;
    double s = 0;
    for(int i = 0; i < 3; i++) for(int j = 0; j < 3; j++) s += d[i][j] * d[i][j];
    return std::sqrt(s) < 1e-6;
}

// a fixed non-trivial parent orientation (+Z pointing at world (1,1,1))
static glm::dmat3 testOrient() {
    const glm::dvec3 z = glm::normalize(glm::dvec3(1.0, 1.0, 1.0));
    const glm::dvec3 x = glm::normalize(glm::cross(glm::dvec3(0.0, 1.0, 0.0), z));
    const glm::dvec3 y = glm::cross(z, x);
    return glm::dmat3(x, y, z);
}

int main() {
    // --- parts catalog ----------------------------------------------------
    PartsCatalog cat = load_parts_catalog("res/data/parts.json");
    // floor, not an exact count: the catalog grows as parts are added
    CHECK(cat.parts.size() >= 35);
    CHECK(cat.find("nope") == nullptr);

    /* The behavior tags the palette prints (#1551), pinned per def rather than per rule:
       what the player sees is the def's reading, so a field moving in parts.json shows up
       here as a name changing. "structure" is the honest zero -- no law to refuse. */
    {
        auto bh = [&cat](const char *name) {
            const PartDef *d = cat.find(name);
            return d != nullptr ? d->behaviors : std::string("<no such def>");
        };
        CHECK(bh("engine") == "thrust, gimbals");
        CHECK(bh("jet") == "thrust, air-breathing");
        CHECK(bh("nuclear_engine") == "thrust");        // nothing to vector
        CHECK(bh("rcs_box") == "RCS");
        CHECK(bh("reaction_wheel") == "attitude");
        CHECK(bh("capsule") == "crew 1, attitude, battery, holds science, ladder");
        CHECK(bh("wing") == "lift");
        CHECK(bh("rudder") == "steers yaw");
        CHECK(bh("elevator") == "steers pitch");
        CHECK(bh("aileron") == "steers roll");
        CHECK(bh("chute") == "chute");
        CHECK(bh("gear") == "gear");
        CHECK(bh("gear_nose") == "gear, steers");       // the pair #1550 turns on
        CHECK(bh("leg") == "leg");
        CHECK(bh("rtg") == "genset");
        CHECK(bh("solar_panel") == "solar");
        CHECK(bh("battery") == "battery");
        CHECK(bh("tank_r1h1") == "fuel");
        CHECK(bh("decoupler_r1") == "decouples");   // the fuel wall is implied, not said twice
        CHECK(bh("docking_port_r1") == "docks");
        CHECK(bh("cargo") == "storage");
        CHECK(bh("barometer") == "science");
        CHECK(bh("nose_cap") == "structure");
        /* A PROPELLER (#1605) pushes without being a thruster, so it gets its own tag rather
           than borrowing "thrust" -- and the tag is the only way the palette tells a player
           where the shaft-watt engine is. */
        CHECK(bh("prop_r1") == "propeller");
        if(const PartDef *pp = cat.find("prop_r1"); pp != nullptr) {
            CHECK(pp->propeller && !pp->isThruster());
            CHECK(pp->prop_thrust > 0.0 && pp->prop_shaft_power > 0.0 && pp->prop_area > 0.0);
        } else {
            CHECK(false, "the shipped catalogue has no propeller part (#1605)");
        }
        // The palette prints a row for every def it lists, so none may be blank.
        for(const PartDef &d : cat.parts) { CHECK(!d.behaviors.empty()); }
    }

    // Surface finish (#1772): the named table in parts.json resolves to shader values.
    {
        const PartDef *tank = cat.find("tank_r1h3");
        const PartDef *cap = cat.find("capsule");
        const PartDef *wing = cat.find("wing");
        const PartDef *chute = cat.find("chute");
        const PartDef *engine = cat.find("engine");
        // Exact #1776 presets: paint 0.82/0 (hulls, buildings), gloss 0.42/0 (capsules),
        // metal 0.62/0.35 (engines), matte 0.95/0 (chutes).
        auto near1 = [](float a, float b) { return std::fabs(a - b) < 1e-6f; };
        CHECK(tank != nullptr && tank->metal == 0.0f && near1(tank->roughness, 0.82f));
        CHECK(engine != nullptr && near1(engine->metal, 0.35f)
              && near1(engine->roughness, 0.62f));
        CHECK(cap != nullptr && cap->metal == 0.0f && near1(cap->roughness, 0.42f));
        CHECK(wing != nullptr && wing->metal == 0.0f && near1(wing->roughness, 0.82f));
        CHECK(chute != nullptr && chute->metal == 0.0f && near1(chute->roughness, 0.95f));
    }

    // Every shipped ship def loads against the live catalog (#1542): the e2e bed
    // flies a frozen snapshot, so this is the C++ loader's witness on live content.
    // Parts/sites/systems/roster/experiments load in their own tests.
    {
        int ships = 0;
        for(const auto &e : std::filesystem::directory_iterator("res/ships")) {
            if(e.path().extension() != ".json") { continue; }
            const std::string p = e.path().generic_string();
            bool ok = true;
            try { load_ship_def(p.c_str(), cat); }
            catch(const std::exception &ex) {
                printf("FAIL shipped ship won't load: %s: %s\n", p.c_str(), ex.what());
                ok = false;
            }
            CHECK(ok);
            ++ships;
        }
        CHECK(ships >= 40);   // floor: the shipped fleet grows
    }

    /* Part geometry fingerprints (#456) -- what a save records per part so a
       parts-file or mesh change that would reshape it is refused rather than
       flown. The VALUES are not pinned here (they follow the mesh files, and
       they move whenever an .obj is retouched, which is the point). What must
       hold: every part with a body has one and a virtual marker has none; two
       loads of one file agree; the three things a saved pose was solved between
       -- radius, height, the mesh, the attach nodes -- each move it; and a part
       with no mesh file on disk still gets a stable value rather than throwing
       or collapsing to 0 ("absent" in the save format). */
    {
        for(const PartDef &d : cat.parts) {
            if(d.fuel_link) { CHECK(d.geom_fingerprint == 0); }   // no body
            else { CHECK(d.geom_fingerprint != 0); }
        }
        const PartsCatalog again = load_parts_catalog("res/data/parts.json");
        CHECK(again.parts.size() == cat.parts.size());
        for(size_t i = 0; i < cat.parts.size(); i++) {
            CHECK(cat.parts[i].geom_fingerprint == again.parts[i].geom_fingerprint);
        }

        /* One part, one real mesh, one field changed at a time. `tag` only keeps
           the temp files apart: the same body under two tags must hash the same,
           which is what makes a save's recorded value mean anything. */
        auto geomOf = [](const std::string &body, const char *tag) -> uint64_t {
            const std::string f = std::string("/tmp/test_geom_") + tag + ".json";
            std::ofstream o(f);
            o << "{\"parts\":[" << body << "]}";
            o.close();
            const PartsCatalog c = load_parts_catalog(f.c_str());
            const uint64_t v = c.parts[0].geom_fingerprint;
            std::remove(f.c_str());
            return v;
        };
        const std::string base =
            R"({"name":"a","type":"engine","mesh":"meshes/capsule.obj",)"
            R"("texture":"textures/capsule.png","mass":10.0,)"
            R"("radius":1.0,"height":2.0})";
        const uint64_t g0 = geomOf(base, "base");
        CHECK(g0 != 0);
        CHECK(geomOf(base, "base_again") == g0);
        // A rebalance must not refuse anyone's save: #389 made mass, capacity
        // and thrust catalog-only, and none of them shapes a pose.
        CHECK(geomOf(R"({"name":"a","type":"engine","mesh":"meshes/capsule.obj",)"
                     R"("texture":"textures/capsule.png","mass":999.0,)"
                     R"("radius":1.0,"height":2.0})", "heavier") == g0);
        // The size: where a surface or stacked child was bolted.
        CHECK(geomOf(R"({"name":"a","type":"engine","mesh":"meshes/capsule.obj",)"
                     R"("texture":"textures/capsule.png","mass":10.0,)"
                     R"("radius":2.0,"height":2.0})", "fatter") != g0);
        CHECK(geomOf(R"({"name":"a","type":"engine","mesh":"meshes/capsule.obj",)"
                     R"("texture":"textures/capsule.png","mass":10.0,)"
                     R"("radius":1.0,"height":3.0})", "taller") != g0);
        // The mesh itself: a swapped file, and an in-place edit of one (the
        // capsule .obj and the engine .obj are both real, so the mesh path is
        // not the only thing that can move).
        CHECK(geomOf(R"({"name":"a","type":"engine","mesh":"meshes/engine.obj",)"
                     R"("texture":"textures/capsule.png","mass":10.0,)"
                     R"("radius":1.0,"height":2.0})", "mesh_swap") != g0);
        // Authored nodes rather than the synthesized set: a moved bolt point.
        CHECK(geomOf(R"({"name":"a","type":"engine","mesh":"meshes/capsule.obj",)"
                     R"("texture":"textures/capsule.png","mass":10.0,)"
                     R"("radius":1.0,"height":2.0,)"
                     R"("nodes":[{"id":"top","pos":[0,0,0.9],"dir":[0,0,1]}]})",
                     "nodes") != g0);
        /* A part whose mesh file is not on disk (every test catalog so far) gets
           a stable value rather than 0 -- a part whose mesh APPEARS later moves
           it, which is the whole point. */
        const uint64_t missing = geomOf(R"({"name":"a","type":"engine",)"
                                        R"("mesh":"meshes/not_here.obj",)"
                                        R"("texture":"textures/capsule.png","mass":10.0,)"
                                        R"("radius":1.0,"height":2.0})", "missing1");
        CHECK(missing != 0);
        CHECK(geomOf(R"({"name":"a","type":"engine",)"
                     R"("mesh":"meshes/not_here.obj",)"
                     R"("texture":"textures/capsule.png","mass":10.0,)"
                     R"("radius":1.0,"height":2.0})", "missing2") == missing);
        CHECK(missing != g0);
        /* The mesh-byte half above only means anything if the meshes are
           readable: run this test somewhere without res/ and every check above
           passes while no file is ever opened. Say so out loud instead. */
        CHECK(std::filesystem::exists("res/meshes/capsule.obj"));

        /* Every e2e fixture that records a part's geometry fingerprint is pinned here, not
           just the two #456 fixtures. A Stage-1 art commit (reports/art-regen2026_11_25)
           rewrote the `vn` lines of twelve meshes and silently made case 867 refuse its own
           save: the fingerprints live in fixture JSON, so nothing in `make test-gen` saw it
           and only an e2e run did. Weigh them here, where a stale value fails as
           "re-stamp this hex" instead of surfacing as a refusal that names a part the case
           never mentions. */
        struct GeomDrift { const char *path; const char *badId; };
        const GeomDrift deliberateDrift[] = {
            // The deliberate drift each case is about is the LAST hex digit.
            { "e2e/fixtures/save_geom_stale/ships/v0.json", "engine_1" },
            { "e2e/fixtures/save_geom_stale_root/ships/v0.json", "capsule_1" },
        };
        auto isDeliberate = [&](const std::string &path, const std::string &id) {
            for(const GeomDrift &g : deliberateDrift) {
                if(path == g.path && id == g.badId) { return true; }
            }
            return false;
        };
        // Advisory by default since 2026-11-25 (owner's call): a mesh edit makes these
        // stamps stale, and meshes are edited by hand here. The hexes print either way, and
        // utils/art/restamp.py rewrites them; OSP_STRICT_GEOM=1 makes a stale stamp red.
        const bool strictGeom = getenv("OSP_STRICT_GEOM") != nullptr;
        int staleStamps = 0;
        int stamped = 0;
        for(const auto &dir : std::filesystem::directory_iterator("e2e/fixtures")) {
            if(!dir.is_directory()) { continue; }
            const std::filesystem::path ships = dir.path() / "ships";
            if(!std::filesystem::is_directory(ships)) { continue; }
            for(const auto &entry : std::filesystem::directory_iterator(ships)) {
                if(entry.path().extension() != ".json") { continue; }
                const std::string path = entry.path().generic_string();
                std::ifstream f(path);
                CHECK(f.is_open());   // a fixture that moved fails here, not in e2e
                if(!f.is_open()) { continue; }
                nlohmann::json doc = nlohmann::json::parse(f, nullptr, false);
                CHECK(!doc.is_discarded());
                if(doc.is_discarded() || !doc.contains("parts")) { continue; }
                for(auto &&e : doc["parts"]) {
                    const std::string id = e.value("id", std::string(""));
                    const std::string slug = e.value("part", std::string(""));
                    const PartDef *pd = cat.find(slug);
                    if(pd == nullptr) { continue; }   // the unknown-slug fixtures are the point
                    const std::string want = geomFingerprintHex(pd->geom_fingerprint);
                    const std::string have = e.value("geom", std::string(""));
                    if(have.empty()) { continue; }   // authored fixture: not stamped, not checked
                    ++stamped;
                    if(isDeliberate(path, id)) { CHECK(have != want); continue; }
                    if(have != want) {
                        // Print the fix rather than making anyone re-derive it: the mesh is
                        // the usual cause, and the two hexes are what to search and replace.
                        printf("stale geom: %s id=%s part=%s mesh=%s recorded %s, catalog now "
                               "%s\n", path.c_str(), id.c_str(), slug.c_str(),
                               pd->mesh.c_str(), have.c_str(), want.c_str());
                        ++staleStamps;
                        if(strictGeom) { CHECK(have == want); }
                    }
                }
            }
        }
        if(staleStamps && !strictGeom) {
            printf("caveat: %d of %d geom stamps under e2e/fixtures are stale -- advisory, not "
                   "red. One command fixes them: python3 utils/art/restamp.py. Worth "
                   "fixing before the save cases next: a stale stamp is exactly what makes "
                   "the loader refuse a saved ship.\n", staleStamps, stamped);
        }
        // The sweep only means something if it actually found stamped parts.
        CHECK(stamped >= 20);
    }

    /* Per-part extents (#457): the mesh's own bounding box, read off the mesh
       file with it. The authored radius/height describe a CYLINDER, and for a
       plate the cylinder is wrong across one axis -- the wing's radius 2.0 is
       half its 4 m span while the plate is 0.1 m thick -- so anything asking
       where a part's surface is needs the box. Pin the box for the plate that
       motivated it, the fallback when there is no mesh to read, and the
       agreement between the box and the authored numbers: gen_parts.py DERIVES
       those from the mesh, so a gap between them is content drift nobody would
       otherwise see (#458's "parts can change 4x unseen"). */
    {
        const PartDef *wing = cat.find("wing");
        CHECK(wing != nullptr);
        if(wing != nullptr) {
            CHECK(wing->has_mesh_extents);
            CHECK(vnear(wing->mesh_min, glm::dvec3(-2.0, -0.05, -1.0)));
            CHECK(vnear(wing->mesh_max, glm::dvec3( 2.0,  0.05,  1.0)));
            double hx = 0.0, hy = 0.0;
            wing->meshHalfSpan(hx, hy);
            CHECK(near(hx, 2.0) && near(hy, 0.05));   // half-span, then thickness
            CHECK(near(wing->meshSpanHalf(), 2.0));   // the span induced drag wants
            CHECK(near(wing->meshHalfLength(), 1.0));
            /* The planform the mesh draws is the lift area the catalog authors:
               4 m x 2 m = 8 m^2. Retouch one without the other and this is the
               number that fails, rather than the ship quietly flying wrong. */
            CHECK(near((wing->mesh_max.x - wing->mesh_min.x)
                     * (wing->mesh_max.z - wing->mesh_min.z), wing->lift_area));
        }
        /* #458's C++ half: every plate part's declared aero area against the
           footprint its mesh actually draws. Pin the ratios the catalog uses
           rather than a loose band, so drift in either direction has to be
           argued with: lift_area equals the planform (wing: 4 m x 2 m = 8 m^2,
           ratio 1.0) while control_area is HALF it (the fins draw 4 m^2 and
           declare 2, ratio 0.5). #478 asks which convention is the intended one;
           whichever wins, this is where the losing half gets converted. It is
           also the number #458 asked for: the wing going 2 m^2 -> 8 m^2 in
           a27bcd1 fails here instead of quietly changing how a saved ship flies. */
        for(const PartDef &d : cat.parts) {
            if(d.lift_area > 0.0) {
                const double planform = 2.0 * d.meshSpanHalf()
                                      * (d.mesh_max.z - d.mesh_min.z);
                CHECK(near(d.lift_area, planform));
            }
            if(d.control_area > 0.0) {
                const double planform = 2.0 * d.meshSpanHalf()
                                      * (d.mesh_max.z - d.mesh_min.z);
                CHECK(near(d.control_area, 0.5 * planform));
            }
        }
        /* THE WAVE LAW SPENDS THE MESH BOX (#543 A5b): drag.h::waveCd prices a
           section's THICKNESS and reads it off the same box #559's edge area reads
           (PartDef::meshThicknessToChord). Every shipped surface is a plate between
           4.4% and 8.6% of its own chord -- which is what makes the wave bill the same
           ORDER as the 0.01 profile cd these parts author rather than a rounding
           footnote, and what keeps it inside the cap linear theory is trusted to.
           flight/631's wave pin uses THESE two numbers as the window a hull's summed
           bill must land in, so widening a mesh quietly widens what that case will
           accept: keep the band as tight as the corpus and re-measure the case if a
           fattened part pushes a surface out of it. */
        for(const PartDef &d : cat.parts) {
            if(d.lift_area <= 0.0 && d.control_area <= 0.0) { continue; }
            const double tc = d.meshThicknessToChord();
            /* Measured extremes: 0.044444 (wing_r3h1.8) and 0.085714
               (elevator_r0.8h0.7, aileron_r0.8h0.7). flight/631's wave window is
               written with THESE two bounds, so name the part when one moves -- a
               red here means a mesh got fatter, not that the law changed. */
            if(!(tc > 0.044 && tc < 0.086)) {
                printf("  t/c outside the shipped band: %s = %.6f\n",
                       d.name.c_str(), tc);
            }
            CHECK(tc > 0.044 && tc < 0.086);
        }
        {
            const PartDef *wing = nullptr, *fin = nullptr;
            for(const PartDef &d : cat.parts) {
                if(d.name == "wing") { wing = &d; }
                if(d.name == "elevator_r0.8h0.7") { fin = &d; }
            }
            CHECK(wing != nullptr && fin != nullptr);
            CHECK(near(wing->meshThickness(), 0.1));            // 0.1 m of aluminium
            CHECK(near(2.0 * wing->meshHalfLength(), 2.0));     // 2 m of chord
            CHECK(near(wing->meshEdgeArea(), 0.2));             // what #559 bills spanwise
            CHECK(near(wing->meshThicknessToChord(), 0.05));    // what A5b bills chordwise
            CHECK(near(fin->meshThicknessToChord(), 0.0857142857));   // 0.06 on 0.7 m
        }
        for(const PartDef &d : cat.parts) {
            if(d.fuel_link) { CHECK(!d.has_mesh_extents); continue; }
            CHECK(d.has_mesh_extents);   // every real part ships a readable mesh
            double hx, hy;
            d.meshHalfSpan(hx, hy);
            // 1%: parts.json stores the generated 0.5625 as 0.562.
            CHECK(std::fabs(std::max(hx, hy) - d.radius) <= 0.01 * d.radius);
            // Gear is authored off-centre -- the strut rises +Z to the mount face
            // while the wheel hangs below -- so its mesh half-length is not half
            // its height. The leg likewise: its origin is the FOOTPAD, with the
            // plate 2.6 m up. This centering pin is for stack-axis bodies.
            if(!d.isGearWheel() && !d.isLeg()) {
                CHECK(std::fabs(d.meshHalfLength() - d.height / 2.0) <= 0.01 * d.height);
            }
            /* meshHalfSpan() symmetrises the box about the part origin because
               the origin IS the stack axis. A mesh modelled off-centre would get
               the larger half-span on both sides and place a child on the far
               side of air, so keep every shipped mesh centred. Measured: 0.
               The leg is the deliberate exception in X: its strut leans -X by
               design (the splay), so its box cannot centre there. It IS
               centred in Y, and that pin stays. Its declared radius is the
               symmetrised half-span (gen_parts.py), which is what the pin
               above checks; attaching ONTO a leg would read that symmetrised
               ellipse -- a degenerate case v1 does not use. */
            if(!d.isLeg()) {
                CHECK(std::fabs(d.mesh_min.x + d.mesh_max.x) <= 1e-6);
            }
            CHECK(std::fabs(d.mesh_min.y + d.mesh_max.y) <= 1e-6);
            /* The CHILD side of a surface attach still bolts at the part's
               surface node, which synthesizeNodes() mints from the authored
               radius, not from this box (#480). Today they agree to a tenth of a
               mm; the day a part is authored spanning Y the node sits half a span
               outside the mesh, so fail on that rather than ship a child floating
               off its own tip. */
            const Node *srf = d.findSurfaceNode();
            // Gear authors its own surface node at the strut top (+Z), not the
            // synthesized -X side, so the -X pin is for the synthesized nodes
            // only -- and so is the port's now (#1081, its flange below).
            if(srf != nullptr && !d.isGearWheel() && !d.isLeg() && !d.docking_port) {
                CHECK(std::fabs(std::fabs(srf->pos.x) - std::fabs(d.mesh_min.x)) <= 1e-3);
            }
            /* #1081: the port's SURFACE node is its bottom flange -- dir -Z,
               along the bore -- so a surface-mounted port points its bore out
               of the hull it bolts to instead of running tangent. Pin the
               generator's numbers and its stack nodes together: regenerating
               the ports at another height must move this pin and the catalog
               nodes as one, and flagging `bottom` instead of adding a third
               node would cost axial stacking (the VAB skips surface nodes). */
            if(d.docking_port) {
                CHECK(srf != nullptr);
                if(srf != nullptr) {
                    CHECK(std::fabs(srf->pos.x) <= 1e-9);
                    CHECK(std::fabs(srf->pos.y) <= 1e-9);
                    CHECK(std::fabs(srf->pos.z + d.height / 2.0) <= 1e-9);
                    CHECK(std::fabs(srf->dir.x) <= 1e-9);
                    CHECK(std::fabs(srf->dir.y) <= 1e-9);
                    CHECK(std::fabs(srf->dir.z + 1.0) <= 1e-9);
                    const Node *top = d.findNode("top");
                    const Node *bot = d.findNode("bottom");
                    CHECK(top != nullptr && bot != nullptr);
                    if(top && bot) {
                        CHECK(!top->surface && !bot->surface);
                        CHECK(std::fabs(top->pos.z - d.height / 2.0) <= 1e-9);
                        CHECK(std::fabs(bot->pos.z + d.height / 2.0) <= 1e-9);
                    }
                }
            }
            /* The leg's node is authored on the plate's hull-side face, dir -X
               (into the tank). Pin the gen_leg.py defaults (drop 2.6, splay
               20 deg, plate-thick 0.08): x = -(2.6*tan(20) + 0.04). A leg
               regenerated at other argv must update this pin and the catalog
               node together -- the node is what bolts the leg to the hull. */
            if(d.isLeg()) {
                CHECK(srf != nullptr);
                if(srf != nullptr) {
                    CHECK(std::fabs(srf->pos.x - (-0.986)) <= 1e-3);
                    CHECK(std::fabs(srf->pos.y) <= 1e-3);
                    CHECK(std::fabs(srf->pos.z - 2.6) <= 1e-3);
                    CHECK(std::fabs(srf->dir.x - (-1.0)) <= 1e-9);
                    CHECK(std::fabs(srf->dir.y) <= 1e-9);
                    CHECK(std::fabs(srf->dir.z) <= 1e-9);
                    /* Cross-check the node against the MESH, not just the
                       catalog constants: a leg regenerated at other argv moves
                       the box while a stale catalog node (and the pins above)
                       would still agree with each other. The node sits on the
                       plate's hull-side face: within 2 cm of the box's -X face
                       (the strut's top corner overshoots it by ~7 mm), and one
                       plate half (0.15 m, gen_leg --plate 0.3) below the top. */
                    CHECK(srf->pos.x >= d.mesh_min.x - 1e-9);
                    CHECK(srf->pos.x <= d.mesh_min.x + 0.02);
                    CHECK(std::fabs(srf->pos.z - (d.mesh_max.z - 0.15)) <= 1e-3);
                }
            }
        }
        /* No mesh on disk: readMeshGeom says so rather than throwing, and the
           helpers fall back to the authored cylinder instead of reporting a
           zero-size part (which the attach rule would then refuse). */
        const MeshGeom gone = readMeshGeom("meshes/not_here.obj");
        CHECK(!gone.readable);
        CHECK(!gone.hasExtents);
        const MeshGeom cap = readMeshGeom("meshes/capsule.obj");
        CHECK(cap.readable);
        CHECK(cap.hasExtents);
        CHECK(vnear(cap.lo, glm::dvec3(-1.0, -1.0, -1.0)));
        CHECK(vnear(cap.hi, glm::dvec3( 1.0,  1.0,  1.0)));
        /* The flat-nosed 2 m capsule (#1170). The cone above is 2 m across at its
           base and 0.5 m at its top, so the 2 m docking port that caps a crew
           cabin overhangs it by 0.75 m: the bore still stacks, but the flange
           hangs in the air beside the shoulder. A cylinder whose top ring is as
           wide as its base lands that port flush. PartDef's bounding box cannot
           tell the two shapes apart -- both measure 2x2x2 -- so the flat top is
           pinned by reading the ring radii back out of the mesh bytes. */
        {
            const MeshGeom cyl = readMeshGeom("meshes/capsule_cyl_r1h2.obj");
            CHECK(cyl.readable);
            CHECK(cyl.hasExtents);
            CHECK(vnear(cyl.lo, glm::dvec3(-1.0, -1.0, -1.0)));
            CHECK(vnear(cyl.hi, glm::dvec3( 1.0,  1.0,  1.0)));
            // Widest vertex ring at one z. The cap centres sit at r = 0 on the
            // same planes, so they never win this against a real ring. Indent is
            // skipped rather than assumed -- a generated .obj writes `v ` at column
            // 0, a Blender one may not -- and the z band is 1e-5 because the
            // generator writes 6 dp and the end plane is exactly +-1.0.
            auto ringMax = [](const std::string &bytes, double z) {
                double best = -1.0;
                std::istringstream in(bytes);
                std::string ln;
                while(std::getline(in, ln)) {
                    const size_t at = ln.find_first_not_of(" \t");
                    if(at == std::string::npos
                       || ln[at] != 'v' || ln.size() <= at + 2 || ln[at + 1] != ' ') {
                        continue;
                    }
                    double x = 0.0, y = 0.0, vz = 0.0;
                    if(3 == sscanf(ln.c_str() + at + 2, "%lf %lf %lf", &x, &y, &vz)
                       && std::fabs(vz - z) <= 1e-5) {
                        const double r = std::sqrt(x * x + y * y);
                        if(r > best) best = r;
                    }
                }
                return best;
            };
            const PartDef *cylDef = cat.find("capsule_cyl_r1h2");
            CHECK(cylDef != nullptr);
            const PartDef *cone = cat.find("capsule");
            CHECK(cone != nullptr);
            if(cylDef != nullptr && cone != nullptr) {
                const double top = ringMax(cyl.bytes, cylDef->height / 2.0);
                const double bot = ringMax(cyl.bytes, -cylDef->height / 2.0);
                CHECK(top > 0.0);
                CHECK(near(top, cylDef->radius));   // straight wall, both ends
                CHECK(near(bot, cylDef->radius));
                CHECK(near(top, bot));
                CHECK(near(ringMax(cap.bytes, cone->height / 2.0), 0.25));
                /* The flush fact against the part that cares: the shipped 2 m
                   port's radius IS the nose's radius, so its flange lands on the
                   face instead of 0.75 m out over the cone's shoulder. */
                const PartDef *port = cat.find("docking_port_r1");
                CHECK(port != nullptr);
                if(port != nullptr) CHECK(near(top, port->radius));

                // Behaviour is type-derived, so only the part's own scale is
                // authored: 2 crew (a 6.24 m^3 cabin, against the cone's 2.73),
                // and life support and the battery both price per crew -- exactly
                // twice the 1-crew cone's figures below.
                CHECK(cylDef->type == "capsule");
                CHECK(cylDef->crew_capacity == 2);
                CHECK(cylDef->experiment_storage == ExpStorage::Container);
                CHECK(near(cylDef->powerConstW(), 2.0 * cone->powerConstW()));
                CHECK(near(cylDef->batteryWh(), 2.0 * cone->batteryWh()));
                CHECK(cylDef->isLadder());
                CHECK(near(cylDef->ladder_out.x, 1.0));   // straight off the wall
                /* A cylinder is mirror-symmetric about its midplane, so nose-in
                   and base-in must pay the same Cd. The cone's 0.35 forward is
                   its pointed shoulder; copying it would make one end of a
                   straight wall a spoiler and the other a parachute. */
                CHECK(near(cylDef->drag_forward, 1.0));
                CHECK(near(cylDef->drag_backward, cylDef->drag_forward));
                /* 0.9, not just "less than the blunt end": a straight wall presents
                   its own silhouette sideways and buys nothing for it, which is the
                   figure gen_parts.py authors for this part by name. Pinning the
                   number means a family default that crept back over it is visible. */
                CHECK(near(cylDef->drag_side, 0.9));
                /* 1142.45 = 6.2429 m^3 (the mesh's own enclosed volume: 32 straight
                   sides) at the capsule family's 183 kg/m^3. If the mesh ever stops
                   proving watertight, gen_parts.py falls back to the bounding
                   cylinder and the figure becomes 1149.82 -- so this is pinned to
                   the mesh number exactly, not to a band. And the tube really is
                   the roomier hull: 6.24 m^3 against the cone's 2.73, which is why
                   it carries 2 crew where the cone carries 1. */
                CHECK(cylDef->mass > cone->mass);
                CHECK(near(cylDef->mass, 1142.45));
                /* Same radius, same height, same family: without a shape word the
                   VAB list shows two identical "Capsule (2m)" rows and the pilot
                   buys the wrong one. */
                CHECK(cylDef->display_name != cone->display_name);
            }
        }
        /* Every pod weighed. Until now the 1 m pod's mass was pinned NOWHERE in this
           suite: test_stability.cpp pins only verdicts (valid / slope > 0 / margin > 0),
           and the one absolute part mass here is the 2 m tube above. capsule_r0.5h1.5
           carries #1204's interim outfit allowance -- 93.72 of shell + 121.87 of outfit
           = 215.59 -- and that number is what the skiff's whole aero case family
           (flight/454, flight/490, flight/1158-b) is pinned against; those are e2e, which
           CI never runs (#1205), so the catalogue itself needs a floor.
           Exact, not banded, for the same reason the tube above is: the ways this breaks
           are known and discrete -- a mesh that stops proving watertight falls back to the
           bounding cylinder, a family density that moves, or #1204's per-seat law landing.
           When #1204 does land, all five rows below move together and this pin is the
           place that says so; the per-seat cost (mass / crew_capacity) is listed beside
           each because the interim's non-monotonicity IS the finding -- the smallest pod
           is now the cheapest seat in the family. */
        {
            struct PodPin { const char *name; double mass; int seats; };
            static const PodPin pods[] = {
                {"capsule_r0.5h1.5",   215.59, 1},   // 93.72 shell + 121.87 outfit
                {"capsule",            499.82, 1},
                {"capsule_cyl_r1h2",  1142.45, 2},
                {"capsule_r1.5h3",    1686.90, 3},
                {"capsule_r2.25h4.5", 5693.28, 6},
            };
            for(const PodPin &p : pods) {
                const PartDef *d = cat.find(p.name);
                CHECK(d != nullptr);
                if(d == nullptr) { continue; }
                CHECK(near(d->mass, p.mass));
                CHECK(d->crew_capacity == p.seats);
            }
        }
        {
            const std::string f = "/tmp/test_extents_fallback.json";
            std::ofstream o(f);
            o << R"({"parts":[{"name":"a","type":"engine","mesh":"meshes/not_here.obj",)"
              << R"("texture":"textures/capsule.png","mass":10.0,"radius":1.5,"height":4.0}]})";
            o.close();
            const PartsCatalog c = load_parts_catalog(f.c_str());
            CHECK(c.parts.size() == 1);
            if(!c.parts.empty()) {
                CHECK(!c.parts[0].has_mesh_extents);
                double hx = 0.0, hy = 0.0;
                c.parts[0].meshHalfSpan(hx, hy);
                CHECK(near(hx, 1.5) && near(hy, 1.5));
                CHECK(near(c.parts[0].meshSpanHalf(), 1.5));
                CHECK(near(c.parts[0].meshHalfLength(), 2.0));
                /* One absolute fingerprint VALUE, because every other pin here
                   checks AGREEMENT between two loads of the same catalog. The
                   fixtures in e2e/cases/save carry hex for parts with real
                   meshes; this is the only pin for what a part with NO mesh
                   hashes to. Change the mixer or what it covers and this has to
                   be re-stamped on purpose, which is the point. The printf is
                   there so re-stamping is reading a number, not recomputing one. */
                const std::string noMeshFp = geomFingerprintHex(c.parts[0].geom_fingerprint);
                if(noMeshFp != "6a4f100219f988ef") {
                    printf("stale geom pin: a part with no mesh now hashes to %s\n",
                           noMeshFp.c_str());
                }
                CHECK(noMeshFp == "6a4f100219f988ef");
                /* readMeshGeom promises that an EMPTY file hashes like a MISSING one --
                   both mean "no geometry to read here", and the mesh path mixed above
                   keeps the two parts apart. The mesh half is two numbers now, which is
                   exactly how that promise gets lost, so it is pinned: a readable file
                   with no vertex line has to fold to the same stable value. */
                MeshGeom empty;
                empty.readable = true;
                empty.bytes = "# generated by someone, but no geometry in it\n";
                scanMeshGeom(empty);
                CHECK(empty.cornerCount == 0);
                CHECK(!empty.hasExtents);
                CHECK(partGeomFingerprint(c.parts[0], empty) == c.parts[0].geom_fingerprint);
            }
            std::remove(f.c_str());
        }
        /* #1182: the mesh half of a fingerprint is its CORNERS, not the file's bytes,
           and the corners are hashed as a set. So the edit classes that used to
           refuse every save while the geometry stood still leave the digest alone,
           and a corner that moved does not. Fed through scanMeshGeom directly: it is
           the half that decides, and a moved corner has to be invisible to the mixer
           before it can be invisible to a save. */
        auto digestOf = [](const std::string &text) {
            MeshGeom g;
            g.readable = true;
            g.bytes = text;
            scanMeshGeom(g);
            return g;
        };
        {
            const char *square =
                "# generated by gen_wing.py\n"
                "v 0.1 0.2 0.3\nvn 0.0 0.0 1.0\n"
                "v 1.0 0.2 0.3\nvn 0.0 0.0 1.0\n"
                "v 1.0 1.0 0.3\nvn 0.0 0.0 1.0\n"
                "f 1//1 2//2 3//3\n";
            const MeshGeom tri = digestOf(square);
            CHECK(tri.cornerCount == 3);
            CHECK(tri.hasExtents);
            CHECK(tri.vertDigest != 0);
            // A comment-only edit, and a normals-only edit: Stage 1 of
            // reports/art-regen2026_11_25 rewrote the vn lines of twelve shipped
            // meshes and no coordinate, and every save refused after it.
            CHECK(digestOf("v 0.1 0.2 0.3\nv 1.0 0.2 0.3\nv 1.0 1.0 0.3\n"
                           "f 1 2 3\n").vertDigest == tri.vertDigest);
            // The same corners listed in another order: physics convex-hulls a vertex
            // SET, so this is the same hull, and a re-export reorders lines.
            CHECK(digestOf("v 1.0 1.0 0.3\nv 1.0 0.2 0.3\nv 0.1 0.2 0.3\n"
                           "f 1 2 3\n").vertDigest == tri.vertDigest);
            // Digits the file did not need: assimp stores float, so a corner that
            // rounds to the same float has not moved. 0.100000001 and 0.1 are the same
            // float (the gap is a seventh of the float ulp there) though not the same
            // double; 0.100001 is a different float, and reads as moved.
            CHECK(digestOf("v 0.100000001 0.2 0.3\nv 1.0 0.2 0.3\nv 1.0 1.0 0.3\n"
                           "f 1 2 3\n").vertDigest == tri.vertDigest);
            CHECK(digestOf("v 0.100001 0.2 0.3\nv 1.0 0.2 0.3\nv 1.0 1.0 0.3\n"
                           "f 1 2 3\n").vertDigest != tri.vertDigest);
            // A sign on a zero: the shipped meshes carry 492 true negative-zero vertex
            // tokens across 60 files (6789 tokens merely START with `-0` -- `-0.05` is an
            // ordinary coordinate), so a formatter that drops that sign, or a rescale
            // that produces one, has not moved a corner. Their float bits do differ, and
            // the hash only sees bits.
            CHECK(digestOf("v -0.0 0.2 0.3\nv 1.0 0.2 0.3\nv 1.0 1.0 0.3\n"
                           "f 1 2 3\n").vertDigest
                  == digestOf("v 0.0 0.2 0.3\nv 1.0 0.2 0.3\nv 1.0 1.0 0.3\n"
                              "f 1 2 3\n").vertDigest);
            // One corner moved: the shape a saved pose was solved between.
            CHECK(digestOf("v 0.1 0.2 0.3\nv 1.0 0.2 0.3\nv 1.0 1.0 0.4\n"
                           "f 1 2 3\n").vertDigest != tri.vertDigest);
            // A corner lost, even though nothing else moved: cornerCount rides with the
            // digest, so a set that shrank cannot hide behind a matching sum.
            const MeshGeom two = digestOf("v 0.1 0.2 0.3\nv 1.0 0.2 0.3\nf 1 2\n");
            CHECK(two.cornerCount == 2);
            CHECK(two.vertDigest != tri.vertDigest);
            // The same corner listed twice IS one corner: assimp runs
            // JoinIdenticalVertices and Bullet convex-hulls what comes out, and six
            // shipped meshes already carry repeats (barometer.obj and
            // decoupler_radial.obj: 28 duplicate lines of 36 each). So a re-export that
            // deduplicates -- which is what Blender does with a lathe -- has not
            // reshaped anything and must not refuse anyone's save.
            const MeshGeom dup = digestOf("v 0.1 0.2 0.3\nv 0.1 0.2 0.3\nv 1.0 0.2 0.3\n"
                                          "v 1.0 1.0 0.3\nf 1 2 3 4\n");
            CHECK(dup.cornerCount == 3);
            CHECK(dup.vertDigest == tri.vertDigest);
            // Text that is not a corner is not geometry either: a line whose numbers do
            // not parse contributes no corner, so it moves nothing. The other shape of
            // the same edit -- a corner that LOSES a number -- stops being a corner at
            // all, and that does move.
            CHECK(digestOf("v junk here\nv 0.1 0.2 0.3\nv 1.0 0.2 0.3\nv 1.0 1.0 0.3\n"
                           "f 1 2 3\n").vertDigest == tri.vertDigest);
            CHECK(digestOf("v 0.1 0.2\nv 1.0 0.2 0.3\nv 1.0 1.0 0.3\n"
                           "f 1 2 3\n").cornerCount == 2);
            // assimp tolerates an indent, so the scan has to as well: a hand-edited file
            // whose vertex lines start with spaces is the same part. A scan that missed
            // them would report a part with no vertices at all, silently shrinking the
            // extents box every half-span helper reads.
            const MeshGeom ind = digestOf("  v 0.1 0.2 0.3\n\tv 1.0 0.2 0.3\n"
                                          "v 1.0 1.0 0.3\nf 1 2 3\n");
            CHECK(ind.cornerCount == 3);
            CHECK(ind.vertDigest == tri.vertDigest);
            CHECK(ind.hasExtents);
            // The shipped case, on a real file: strip its shading and re-shade it
            // differently and the corners still say the same thing. This is the wing
            // a27bcd1 reshaped and Stage 1 re-shaded.
            const MeshGeom wing = readMeshGeom("meshes/wing_r4h1.5.obj");
            CHECK(wing.readable);
            CHECK(wing.cornerCount > 0);
            std::string reshaded;
            {
                std::istringstream in(wing.bytes);
                std::string ln;
                while(std::getline(in, ln)) {
                    if(ln.rfind("vn ", 0) == 0) { reshaded += "vn 0 0 1\n"; }
                    else { reshaded += ln; reshaded += '\n'; }
                }
            }
            const MeshGeom wing2 = digestOf(reshaded);
            CHECK(wing2.cornerCount == wing.cornerCount);
            CHECK(wing2.vertDigest == wing.vertDigest);
            /* And one level up, where a save actually compares: partGeomFingerprint has
               to read the corners and not the file. This is the pin that reddens a revert
               to hashing bytes -- every digest check above passes either way, and the
               fixture sweep would only shrug and ask for a restamp. */
            const PartDef *wd = cat.find("wing_r4h1.5");
            CHECK(wd != nullptr);
            if(wd != nullptr) {
                CHECK(partGeomFingerprint(*wd, wing) == partGeomFingerprint(*wd, wing2));
                MeshGeom otherText = wing;
                otherText.bytes = "# a completely different file, same corners\n";
                CHECK(partGeomFingerprint(*wd, wing)
                      == partGeomFingerprint(*wd, otherText));
                // A corner that moved still moves the value a save compares.
                const MeshGeom moved = digestOf(wing.bytes + "v 99 99 99\n");
                CHECK(partGeomFingerprint(*wd, moved) != partGeomFingerprint(*wd, wing));
            }
        }
        /* The helpers on a part built by hand, spanning Y instead of X. No
           shipped part is authored that way, so this is the only thing that can
           tell an X/Y swap in meshHalfSpan() from a fix -- and a plate authored
           along Y is exactly what the extents exist to handle. */
        {
            PartDef plate;
            plate.radius = 2.0;
            plate.height = 2.0;
            plate.has_mesh_extents = true;
            plate.mesh_min = glm::dvec3(-0.05, -2.0, -1.0);
            plate.mesh_max = glm::dvec3( 0.05,  2.0,  1.0);
            double hx = 0.0, hy = 0.0;
            plate.meshHalfSpan(hx, hy);
            CHECK(near(hx, 0.05) && near(hy, 2.0));   // thickness, then half-span
            CHECK(near(plate.meshSpanHalf(), 2.0));   // the span, whichever axis
            CHECK(near(plate.meshHalfLength(), 1.0));
            PartDef round;
            round.radius = 1.5;
            round.height = 4.0;   // no mesh read, so the authored size stands in
            round.meshHalfSpan(hx, hy);
            CHECK(near(hx, 1.5) && near(hy, 1.5));
            CHECK(near(round.meshSpanHalf(), 1.5));
            CHECK(near(round.meshHalfLength(), 2.0));
        }
        /* The contact rule itself, where the catalog cannot test it: every parent
           a shipped def attaches to is round, so a rule that ignored Y entirely
           would still pass the whole suite. */
        {
            // Same plate turned 90 deg, same answer turned 90 deg.
            const EllipseContact xspan = ellipseContact(2.0, 0.05, glm::radians(90.0), 0.3);
            const EllipseContact yspan = ellipseContact(0.05, 2.0, glm::radians(0.0), 0.3);
            CHECK(vnear(xspan.point, glm::dvec3(0.0, 0.05, 0.3)));
            CHECK(vnear(yspan.point, glm::dvec3(0.05, 0.0, 0.3)));
            CHECK(std::fabs(xspan.normal.y - yspan.normal.x) < 1e-12);
            // The tip of the span, and the flat of the face.
            const EllipseContact tip = ellipseContact(2.0, 0.05, 0.0, 0.0);
            CHECK(vnear(tip.point, glm::dvec3(2.0, 0.0, 0.0)));
            CHECK(vnear(tip.normal, glm::dvec3(1.0, 0.0, 0.0)));
            /* At 45 deg the contact stays on the plate and the normal leaves the
               FACE it is on, not the corner: the old cylinder rule put this
               contact 1.41 m out along the diagonal instead. */
            const EllipseContact diag = ellipseContact(2.0, 0.05, glm::radians(45.0), 0.0);
            CHECK(diag.point.x > 0.049 && diag.point.x < 0.051);
            CHECK(diag.point.y > 0.049 && diag.point.y < 0.051);
            CHECK(diag.normal.y > 0.99 && std::fabs(diag.normal.x) < 0.02);
            // A plate modelled with NO thickness still gets a finite contact, on
            // its face. Dividing by the half-span instead gives NaN, a pose that
            // solves, and a ship that cannot be flown.
            const EllipseContact flat = ellipseContact(2.0, 0.0, glm::radians(45.0), 0.25);
            CHECK(vnear(flat.point, glm::dvec3(0.0, 0.0, 0.25)));
            CHECK(vnear(flat.normal, glm::dvec3(0.0, 1.0, 0.0)));
            // A round parent is the circle the rule always used, at every angle.
            for(int deg = 0; deg < 360; deg += 30) {
                const EllipseContact c = ellipseContact(0.6, 0.6, glm::radians((double)deg), 0.0);
                CHECK(near(glm::length(c.point), 0.6));
                CHECK(near(glm::length(c.normal), 1.0));
                CHECK(near(c.normal.x, c.point.x / 0.6));
                CHECK(near(c.normal.y, c.point.y / 0.6));
            }
        }
    }

    // controlAxisParams: the pure axis -> (rig axis, target sign) selection (I1).
    // The rig axis MUST equal the reaction wheel's axis: since #426 the degeneracy
    // gate projects on aboutAxis, so a swapped axis also mis-budgets live surfaces.
    {
        const ControlAxisParams pitch = controlAxisParams(ControlAxis::Pitch);
        CHECK(pitch.aboutAxis == 0);        // moment about RIGHT (wheel: -right)
        CHECK(pitch.targetSign == -1.0);    // wheel W/S -> -right
        const ControlAxisParams yaw = controlAxisParams(ControlAxis::Yaw);
        CHECK(yaw.aboutAxis == 1);          // moment about UP (wheel: -up)
        CHECK(yaw.targetSign == -1.0);      // wheel A/D -> -up
        const ControlAxisParams roll = controlAxisParams(ControlAxis::Roll);
        CHECK(roll.aboutAxis == 2);         // moment about NOSE (wheel: +nose)
        CHECK(roll.targetSign == +1.0);     // wheel Q/E -> +nose (the +1!)
        // the three axes are distinct
        CHECK(pitch.aboutAxis != yaw.aboutAxis
              && yaw.aboutAxis != roll.aboutAxis
              && roll.aboutAxis != pitch.aboutAxis);
    }

    const PartDef *cap = cat.find("capsule");
    const PartDef *rw  = cat.find("reaction_wheel");
    const PartDef *eng = cat.find("engine");
    const PartDef *ft  = cat.find("fuel_tank");
    CHECK(cap != nullptr && rw != nullptr && eng != nullptr && ft != nullptr);

    // the chute part: behavior is the chute_area field (deployed Cd·A).
    // Non-chute parts must read 0 (Part::isChute is def-driven).
    {
        const PartDef *ch = cat.find("chute");
        CHECK(ch != nullptr);
        CHECK(ch != nullptr && near(ch->chute_area, 25.0));
        CHECK(cap != nullptr && cap->chute_area == 0.0);
    }

    /* The strut sleeve in the SHIPPED catalog (#1302). Vehicle::Draw slides a strut
       part's mesh down its own axis by the spare stroke, and gear.obj's mesh top IS
       its mount face, so a geared hull needs the sleeve to keep the drawn strut
       touching the hull it is bolted to. gen_parts.py owns this field, so a
       generator that drops it fails here instead of shipping planes on stubs with
       25-30 cm of air above them. The sleeve hangs from the part's surface node, so
       that node has to be there too. */
    {
        const char *geared[] = {"gear", "gear_nose"};
        for(const char *n : geared) {
            const PartDef *d = cat.find(n);
            CHECK(d != nullptr);
            CHECK(d != nullptr && !d->sleeve.empty() && !d->sleeve_texture.empty());
            CHECK(d != nullptr && d->findSurfaceNode() != nullptr);
        }
        // A leg's art has no post authored to its mount face, so it declares none.
        const PartDef *leg = cat.find("leg");
        CHECK(leg != nullptr && leg->sleeve.empty() && leg->sleeve_texture.empty());
    }

    /* The sleeve CONTRACT, weighed on the art instead of asserted only in the draw
       (#1302). Vehicle::Draw scales the sleeve along +Z by the spare stroke, so a post
       authored anything other than z 0..1 draws the wrong length at every compression
       and nothing else notices; and the gap it fills only closes if the gear's own
       mesh top still sits at the node the sleeve hangs from. Art is hand-edited in this
       repo -- the byte pin only catches a generator drifting -- so these are the checks
       that redden a trimmed strut post or a re-scaled sleeve. load_parts_catalog also
       refuses a def whose sleeve cannot reach, so the shipped catalogue loading at all
       is part of the proof; these say WHICH way it would have refused. */
    {
        const PartDef *gd = cat.find("gear");
        const Node *gn = gd == nullptr ? nullptr : gd->findSurfaceNode();
        const MeshGeom sl = readMeshGeom("meshes/gear_sleeve.obj");
        CHECK(sl.readable && sl.hasExtents);
        CHECK(sl.readable && sl.hasExtents && near(sl.lo.z, 0.0) && near(sl.hi.z, 1.0));
        CHECK(sl.readable && sl.hasExtents
              && near(sl.lo.x, -0.05) && near(sl.hi.x, 0.05));
        CHECK(gn != nullptr && gd != nullptr && gd->has_mesh_extents
              && near(gn->pos.z, gd->mesh_max.z));
        // The sleeve must stay the inner rod: narrower than the drawn strut post.
        CHECK(gd != nullptr && sl.readable && sl.hasExtents
              && sl.hi.x - sl.lo.x < gd->mesh_max.x - gd->mesh_min.x);
    }

    /* TVC in the SHIPPED catalog (#442): the gimbals were hand-added to
       parts.json long after the generator learned them, so a generator that
       forgets a field silently deletes a ship's steering authority. Pin the
       six hydrogen engines (+/-5 deg at 90 deg/s) and the two thrusters that
       must NOT gimbal. */
    {
        const char *gimballed[] = {"engine", "engine_r1.5h3", "engine_r2.25h4.5",
                                   "orbital_engine", "orbital_engine_r1.5h1.5",
                                   "orbital_engine_r2.25h2.25"};
        for(const char *n : gimballed) {
            const PartDef *d = cat.find(n);
            CHECK(d != nullptr);
            CHECK(d != nullptr && near(d->gimbal_max, 0.0873)
                  && near(d->gimbal_rate, 1.5708));
        }
        const PartDef *nu = cat.find("nuclear_engine");
        const PartDef *jt = cat.find("jet");
        CHECK(nu != nullptr && nu->gimbal_max == 0.0 && nu->gimbal_rate == 0.0);
        CHECK(jt != nullptr && jt->gimbal_max == 0.0 && jt->gimbal_rate == 0.0);
    }

    /* Drum layouts in the SHIPPED catalog (#593). Since #576 a wheel is a LINE
       rather than an isotropic rating, so how many drums a housing holds is the
       difference between a hull that can point itself and one that can only roll
       about its stack. Every shipped wheel is a triad, and a catalog that lost the
       field would ship a roster of roll-only capsules -- so the roster is pinned,
       not just the parser. */
    {
        for(const PartDef &d : cat.parts) {
            if(d.torque > 0.0) { CHECK(d.wheel_axes == 3); }
            else { CHECK(d.wheel_axes == 1); }
        }
        const char *ok = "/tmp/test_shipload_wheelaxes.json";
        std::ofstream o(ok);
        o << "{ \"parts\": [ "
             "{ \"name\": \"w1\", \"type\": \"reaction_wheel\", \"mesh\": \"a.obj\", "
             "\"texture\": \"a.png\", \"mass\": 1.0, \"torque\": 100 }, "
             "{ \"name\": \"w3\", \"type\": \"reaction_wheel\", \"mesh\": \"a.obj\", "
             "\"texture\": \"a.png\", \"mass\": 1.0, \"torque\": 100, \"wheel_axes\": 3 } ] }";
        o.close();
        PartsCatalog wc = load_parts_catalog(ok);
        CHECK(wc.find("w1") != nullptr && wc.find("w1")->wheel_axes == 1);  // the default
        CHECK(wc.find("w3") != nullptr && wc.find("w3")->wheel_axes == 3);
        std::remove(ok);
        /* 2 drums says "two of three axes" without saying WHICH, and 4 wants
           per-drum axes (a real pyramid); neither is a layout this model can
           place, so it is a load error rather than a silent reinterpretation. And
           drums on a part with no rating mean the author thinks it is a wheel. */
        const char *two = "/tmp/test_shipload_w2.json";
        std::ofstream t(two);
        t << "{ \"parts\": [ { \"name\": \"w2\", \"type\": \"reaction_wheel\", "
             "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
             "\"torque\": 100, \"wheel_axes\": 2 } ] }";
        t.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(two); }, "\"wheel_axes\" must be 1 or 3"));
        std::remove(two);
        /* A drum count is a COUNT, not a quantity to round. It used to be read as a
           double and C-cast, so 1.5 loaded as ONE drum -- a roll-only part the author
           never wrote, reached silently. optInt's own #496 rule. */
        const char *half = "/tmp/test_shipload_whalf.json";
        std::ofstream h(half);
        h << "{ \"parts\": [ { \"name\": \"whalf\", \"type\": \"reaction_wheel\", "
             "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
             "\"torque\": 100, \"wheel_axes\": 1.5 } ] }";
        h.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(half); },
                                  "\"wheel_axes\" must be a whole number"));
        std::remove(half);
        const char *nod = "/tmp/test_shipload_wnodrums.json";
        std::ofstream n(nod);
        n << "{ \"parts\": [ { \"name\": \"drumless\", \"type\": \"engine\", "
             "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
             "\"wheel_axes\": 3 } ] }";
        n.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(nod); }, "needs \"torque\""));
        std::remove(nod);
        /* lift_area with no slope: the mirror of the control-surface rule above, and
           the same invisible typo. drag.h::liftCurve returns 0 for a slope <= 0, so
           such a wing makes no lift at any angle of attack -- but it is not inert: it
           joins a lifting system (LiftingSystem::area grows, AR_sys falls, and its
           NEIGHBOURS' induced bill falls with it: tests/test_aerosweep.cpp's merge
           pin), and it leaves the hull's silhouette union to be billed as a surface
           (#455/#478). It vanishes from the lift readouts while changing the drag of
           everything around it. */
        const char *nocl = "/tmp/test_shipload_nocl.json";
        std::ofstream nc(nocl);
        nc << "{ \"parts\": [ { \"name\": \"wingless\", \"type\": \"structural\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"lift_area\": 8.0 } ] }";
        nc.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(nocl); },
                                  "a lifting surface needs \"cl\" > 0"));
        std::remove(nocl);
        /* A lifting surface with a slope but NO stall angle is the quieter half of the
           same typo. drag.h::liftCurve's `A <= 0` branch is not "no stall modelled", it
           is "never stall": the slope runs linear for EVERY angle, so a wing with no
           stall_angle keeps making CL at 90 deg of tumble. Everything else about it
           behaves -- induced drag, the Mach correction, the neutral-point weight -- so
           the drag log reads normal while the stall has silently left the game. Control
           surfaces already require the key (#494); a wing is the same contract. */
        const char *nostall = "/tmp/test_shipload_nostall.json";
        std::ofstream ns(nostall);
        ns << "{ \"parts\": [ { \"name\": \"wingendless\", \"type\": \"structural\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"lift_area\": 8.0, \"cl\": 6.0 } ] }";
        ns.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(nostall); },
                                  "a lifting surface needs \"stall_angle\""));
        std::remove(nostall);
    }

    /* Landing gear (src/wheel.h): wheel_radius > 0 makes a gear wheel, and the
       suspension must come with it -- a wheel with no spring is a rigid stub.
       The shipped gear is pinned too, so a catalog that lost the field would
       ship a plane that cannot roll. */
    {
        const PartDef *gear = cat.find("gear");
        CHECK(gear != nullptr);
        if(gear != nullptr) {
            CHECK(gear->isGearWheel());
            CHECK(gear->wheel_radius > 0.0);
            CHECK(gear->wheel_spring > 0.0 && gear->wheel_travel > 0.0);
            const Node *gsrf = gear->findSurfaceNode();
            CHECK(gsrf != nullptr);   // mounts strut-top, not the -X side
            if(gsrf != nullptr) {
                CHECK(gsrf->pos.z > 0.0);                 // up the strut
                CHECK(std::fabs(gsrf->dir.z - 1.0) < 1e-9);
            }
        }
        // A reaction wheel is NOT landing gear (the two predicates must not mix).
        const PartDef *rw = cat.find("reaction_wheel");
        CHECK(rw != nullptr && !rw->isGearWheel());

        const char *ok = "/tmp/test_shipload_gear.json";
        std::ofstream o(ok);
        o << "{ \"parts\": [ { \"name\": \"g\", \"type\": \"gear\", \"mesh\": \"a.obj\", "
             "\"texture\": \"a.png\", \"mass\": 30.0, \"wheel_radius\": 0.35, "
             "\"wheel_travel\": 0.4, \"wheel_spring\": 25000, \"wheel_damp\": 3000, "
             "\"wheel_steer\": 15 } ] }";
        o.close();
        PartsCatalog gc = load_parts_catalog(ok);
        const PartDef *g = gc.find("g");
        CHECK(g != nullptr && g->isGearWheel());
        if(g != nullptr) {
            CHECK(g->wheel_radius == 0.35);
            CHECK(g->wheel_steer == 15.0);
        }
        std::remove(ok);
        // A wheel with no spring is refused, not loaded as a rigid stub.
        const char *nospring = "/tmp/test_shipload_gear_nospring.json";
        std::ofstream ns2(nospring);
        ns2 << "{ \"parts\": [ { \"name\": \"g\", \"type\": \"gear\", \"mesh\": \"a.obj\", "
               "\"texture\": \"a.png\", \"mass\": 30.0, \"wheel_radius\": 0.35, "
               "\"wheel_travel\": 0.4 } ] }";
        ns2.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(nospring); },
                                  "\"wheel_radius\" > 0 requires"));
        std::remove(nospring);
        // A negative radius is a typo, not a wheel.
        const char *neg = "/tmp/test_shipload_gear_neg.json";
        std::ofstream ng(neg);
        ng << "{ \"parts\": [ { \"name\": \"g\", \"type\": \"gear\", \"mesh\": \"a.obj\", "
              "\"texture\": \"a.png\", \"mass\": 30.0, \"wheel_radius\": -0.35 } ] }";
        ng.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(neg); },
                                  "wheel fields must be >= 0"));
        std::remove(neg);
        // Steer is gated like its siblings: negative is a typo, > 90 deg absurd.
        const char *steer = "/tmp/test_shipload_gear_steer.json";
        std::ofstream st(steer);
        st << "{ \"parts\": [ { \"name\": \"g\", \"type\": \"gear\", \"mesh\": \"a.obj\", "
              "\"texture\": \"a.png\", \"mass\": 30.0, \"wheel_radius\": 0.35, "
              "\"wheel_travel\": 0.4, \"wheel_spring\": 25000, \"wheel_steer\": -5 } ] }";
        st.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(steer); },
                                  "wheel fields must be >= 0"));
        std::remove(steer);
    }

    /* Ladder (the EVA_LADDER law, src/eva.h): the "ladder" field's presence
       makes a part climbable. Every crew part carries a hatch ladder and the
       ladder part its own, all authored off the mesh by gen_parts.py -- so pin
       what shipped, and refuse the malformed specs at the parse door.
       Sizes (#1078): 2 m, 1 m and 0.5 m -- one art family, the length is the
       size, mass scales with it. The surface node ANCHORS at the top edge of
       the mount face (pos z = +h/2, dir stays -X): matePose places the child's
       node point at the contact, so the ladder hangs down FROM the cursor. */
    {
        struct { const char *name; double hz, mass; } lads[]
            = { { "ladder", 1.0, 5.0 },
                { "ladder_1m", 0.5, 2.5 },
                { "ladder_0.5m", 0.25, 1.25 } };
        for(const auto &want : lads) {
            const PartDef *lad = cat.find(want.name);
            CHECK(lad != nullptr);
            if(lad == nullptr) { continue; }
            CHECK(lad->isLadder());
            CHECK(near(lad->mass, want.mass));
            // the climb line rides the outer (+X) face, opposite the mount
            CHECK(vnear(lad->ladder_a, glm::dvec3(0.05, 0.0, -want.hz)));
            CHECK(vnear(lad->ladder_b, glm::dvec3(0.05, 0.0, want.hz)));
            CHECK(vnear(lad->ladder_out, glm::dvec3(1.0, 0.0, 0.0)));
            const Node *lsrf = lad->findSurfaceNode();
            CHECK(lsrf != nullptr);
            if(lsrf != nullptr) {
                CHECK(vnear(lsrf->pos, glm::dvec3(-0.05, 0.0, want.hz)));
                CHECK(vnear(lsrf->dir, glm::dvec3(-1.0, 0.0, 0.0)));
            }
            // stackable end-to-end: the stack nodes stay at the segment ends
            const Node *lt = lad->findNode("top");
            const Node *lb = lad->findNode("bottom");
            CHECK(lt != nullptr && lb != nullptr);
            if(lt != nullptr) {
                CHECK(vnear(lt->pos, glm::dvec3(0.0, 0.0, want.hz)));
            }
            if(lb != nullptr) {
                CHECK(vnear(lb->pos, glm::dvec3(0.0, 0.0, -want.hz)));
            }
        }
        /* Every crew part: a hatch ladder. Capsules run it from the bottom rim
           2/3 up the slope at azimuth 0, out perpendicular to the slope (the
           kerbal hangs OFF the surface, not into it). Tolerances absorb the
           catalog's 2 dp ends / 4 dp normal rounding. */
        int crewLadders = 0;
        for(const PartDef &d : cat.parts) {
            if(d.crew_capacity <= 0) { continue; }
            crewLadders++;
            CHECK(d.isLadder());
            if(!d.isLadder()) { continue; }
            CHECK(near(glm::length(d.ladder_out), 1.0));
            CHECK(glm::length(d.ladder_b - d.ladder_a) > 0.1);
            CHECK(d.ladder_out.x > 0.0);   // hangs away from the hull, azimuth 0
            if(d.type == "capsule") {
                CHECK(near(d.ladder_a.x, d.radius));
                CHECK(near(d.ladder_a.y, 0.0));
                CHECK(near(d.ladder_a.z, -d.height / 2.0));
                CHECK(d.ladder_b.z > d.ladder_a.z);
                /* Up the hull. Cones come inward as they climb; a straight wall
                   (#1170's cylinder capsule) keeps the same radius, so `<=` is
                   the rule and `<` was an accident of the one shipped shape. */
                CHECK(d.ladder_b.x <= d.ladder_a.x);
                CHECK(std::fabs(glm::dot(d.ladder_out,
                                         d.ladder_b - d.ladder_a)) < 0.01);
            }
        }
        CHECK(crewLadders == 5);   // five capsules (the four crewed fuselages left with #1211)

        // A well-formed spec loads; out normalizes like a node dir.
        const char *lok = "/tmp/test_shipload_ladder.json";
        std::ofstream lo(lok);
        lo << "{ \"parts\": [ { \"name\": \"l\", \"type\": \"ladder\", \"mesh\": \"a.obj\", "
              "\"texture\": \"a.png\", \"mass\": 5.0, "
              "\"ladder\": {\"a\": [0.05, 0, -1], \"b\": [0.05, 0, 1], \"out\": [2, 0, 0]} } ] }";
        lo.close();
        PartsCatalog lc = load_parts_catalog(lok);
        const PartDef *lp = lc.find("l");
        CHECK(lp != nullptr && lp->isLadder());
        if(lp != nullptr) {
            CHECK(vnear(lp->ladder_out, glm::dvec3(1.0, 0.0, 0.0)));
        }
        std::remove(lok);
        // A segment with coincident ends is not climbable.
        const char *lflat = "/tmp/test_shipload_ladder_flat.json";
        std::ofstream lf(lflat);
        lf << "{ \"parts\": [ { \"name\": \"l\", \"type\": \"ladder\", \"mesh\": \"a.obj\", "
              "\"texture\": \"a.png\", \"mass\": 5.0, "
              "\"ladder\": {\"a\": [0, 0, 0], \"b\": [0, 0, 0], \"out\": [1, 0, 0]} } ] }";
        lf.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(lflat); },
                                  "\"a\" and \"b\" must be distinct ends"));
        std::remove(lflat);
        // A zero hang direction leaves the kerbal nowhere to hang.
        const char *lzero = "/tmp/test_shipload_ladder_zero.json";
        std::ofstream lz(lzero);
        lz << "{ \"parts\": [ { \"name\": \"l\", \"type\": \"ladder\", \"mesh\": \"a.obj\", "
              "\"texture\": \"a.png\", \"mass\": 5.0, "
              "\"ladder\": {\"a\": [0, 0, -1], \"b\": [0, 0, 1], \"out\": [0, 0, 0]} } ] }";
        lz.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(lzero); },
                                  "\"out\" must be non-zero"));
        std::remove(lzero);
        // A missing end is a shape problem, named as one.
        const char *lmiss = "/tmp/test_shipload_ladder_miss.json";
        std::ofstream lm(lmiss);
        lm << "{ \"parts\": [ { \"name\": \"l\", \"type\": \"ladder\", \"mesh\": \"a.obj\", "
              "\"texture\": \"a.png\", \"mass\": 5.0, "
              "\"ladder\": {\"a\": [0, 0, -1], \"out\": [1, 0, 0]} } ] }";
        lm.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(lmiss); },
                                  "\"b\" must be a 3-element array"));
        std::remove(lmiss);
        // The field is an object, not a flag.
        const char *lbool = "/tmp/test_shipload_ladder_bool.json";
        std::ofstream lb(lbool);
        lb << "{ \"parts\": [ { \"name\": \"l\", \"type\": \"ladder\", \"mesh\": \"a.obj\", "
              "\"texture\": \"a.png\", \"mass\": 5.0, \"ladder\": true } ] }";
        lb.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(lbool); },
                                  "\"ladder\" must be an object"));
        std::remove(lbool);
    }

    /* A drum pays for its own electricity (#596). "torque" > 0 makes a part a wheel
       (Part::isWheel asks the rating, not the type), and Vehicle::wheelDrawWatts()
       bills power_draw over exactly those parts -- so a rating with no power_draw is
       attitude that costs nothing to command. All four capsules were in that state
       while every reaction_wheel block paid its share, which made the power system read
       as a cosmetic choice of part rather than a measure of authority: a pod's own pool
       fell at life-support rate however hard its stick worked. The band is deliberately
       wide: what must not rot again is that the catalog PAYS, not the balance figure it
       currently happens to pick. */
    {
        double lo = 0.0, hi = 0.0;
        int rated = 0;
        for(const PartDef &d : cat.parts) {
            if(d.torque <= 0.0) { continue; }
            rated++;
            const double r = d.power_draw / d.torque;
            printf("wheel %-28s %6.0f N m x %d drums, %6.0f W at one drum's full demand (%.2f W per N m)\n",
                   d.name.c_str(), d.torque, d.wheel_axes, d.power_draw, r);
            CHECK(d.power_draw > 0.0);
            if(rated == 1 || r < lo) { lo = r; }
            if(rated == 1 || r > hi) { hi = r; }
        }
        CHECK(rated >= 7);            // four pods and three wheel blocks, at minimum
        CHECK(lo >= 0.25 && hi <= 1.0);
    }

    /* What an assembly costs the pool, asked AT THE BENCH (#644). The VAB's new EC rows and
       the flight balance are drawn by different code and read by different players, so this
       pins them to the same arithmetic: buildPower() sums PartDef's own terms -- the very
       accessors powerTick() and wheelDemandWatts() sum -- over power_test, the electrical
       fixture that flight/377 and ui/601 already fly and print (2475.0 W of rated drum
       draw, 600.0 W of life support, 296.54 W of RTG, a 12 kWh capsule pool). If the catalog
       moves, all four move together; if only the build screen moves, this goes red.
       The first checks are the accessor's own rules, which no shipped part happens to
       violate: the wheel GATE is the torque, so a watt figure authored on a part with no
       drum is not a steering bill (the other half of #596's rule), and one housing pays its
       package figure ONCE whatever the drum count (#593). */
    {
        PartDef solo;                       // a power_draw on a part that is not a wheel
        solo.power_draw = 500.0;
        CHECK(solo.powerActiveW() == 0.0);
        CHECK(solo.batteryWh() == 0.0);
        PartDef trio;
        trio.torque = 1000.0; trio.power_draw = 1000.0;
        CHECK(near(trio.powerActiveW(), 1000.0));   // one package, not three drums

        /* The gate where a regression would actually live: in the SUM. Every shipped part
           authors power_draw only on a drum, so power_test alone would still pass if
           buildPower() summed the raw field and ignored the gate. A hand-made assembly
           prices each column on its own: a stray draw on a part that is not a drum, a
           battery that carries watts without making or spending them, a generator, and a
           BuildPart whose catalog entry never resolved -- which buildPower() must skip the
           way buildStability() above does, not trip over. */
        PartDef stray; stray.power_draw = 900.0;                  // torque 0: not a drum
        PartDef cell;  cell.capacity[(int)ResourceType::EC] = 500.0;
        PartDef maker; maker.power_gen = 100.0;
        BuildShip bs;
        for(const PartDef *d : {&stray, &cell, &maker}) {
            BuildPart bp;
            bp.def = d;
            bs.parts.push_back(bp);
        }
        bs.parts.push_back(BuildPart());
        const BuildPower stray_pw = buildPower(bs);
        CHECK(stray_pw.wheelRatingW == 0.0);   // 900 W authored on no drum bills nothing
        CHECK(near(stray_pw.genW, 100.0));
        CHECK(near(stray_pw.storeWh, 500.0));
        CHECK(stray_pw.constW == 0.0);

        /* The same watts on the mass side of the ledger (#334). hasMass is one
           column of kResources, and partLoadMass is the sum the loaders price and
           the VAB's "at launch" figure now shares -- so a battery's watt-hours
           must weigh nothing in it, and partDryMass (staging's copy of the same
           rule, with a burn mask over it) must agree. */
        PartDef batt; batt.mass = 100.0;
        batt.capacity[(int)ResourceType::EC] = 5000.0;
        CHECK(near(partLoadMass(batt), 100.0));
        bool no_burn[(int)ResourceType::Num] = {};
        CHECK(near(partDryMass(batt, no_burn), 100.0));
        batt.capacity[(int)ResourceType::Hydrazine] = 40.0;
        CHECK(near(partLoadMass(batt), 140.0));      // the kg sitting next to it does weigh
        bool hydrazine_burns[(int)ResourceType::Num] = {};
        hydrazine_burns[(int)ResourceType::Hydrazine] = true;
        CHECK(near(partDryMass(batt, hydrazine_burns), 100.0));   // burnable: fuel, not load

        ShipDef pt = load_ship_def("res/ships/power_test.json", cat);
        const BuildPower pw = buildPower(BuildShip::fromShipDef(pt));
        printf("power_test EC: gen %.2f W  const %.1f W  wheels %.1f W (rated)  store %.0f Wh\n",
               pw.genW, pw.constW, pw.wheelRatingW, pw.storeWh);
        CHECK(near(pw.genW, 296.54));
        CHECK(near(pw.constW, 600.0));
        CHECK(near(pw.wheelRatingW, 2475.0));   // ui/601's Active row, at full demand
        CHECK(near(pw.storeWh, 12000.0));
        /* The VAB's at-rest row prints this pair, at whole watts (303 W, 40 h), and
           flight/377's coast slope is the same 303.46 W in Wh/s. Banded rather than exact
           because the row rounds; the band is what the row prints. */
        CHECK(near(pw.constW - pw.genW, 303.46));
        const double hours = pw.storeWh / (pw.constW - pw.genW);
        CHECK(hours > 39.0 && hours < 40.0);    // "40 h aboard": the point of asking
        /* powerTick's gate at the worst the drums can ask: 297 W covers neither the life
           support nor the rated drums, so this hull steers on its store -- which is what
           the VAB's second verdict row now says out loud (#642). */
        CHECK(pw.genW < pw.constW + pw.wheelRatingW);
    }

    // the EVA kerbal: a crew-mass part with no ship behaviors (no wheel or
    // thruster) but a small hydrazine tank for its RCS suit -- the mass is
    // the DRY suit (the propellant rides capacity / effectiveMass, like the
    // tanks above, so a spent suit weighs the same).
    const PartDef *kb = cat.find("kerbal");
    CHECK(kb != nullptr);
    CHECK(kb->type == "kerbal");
    CHECK(kb->mass > 50.0 && kb->mass < 150.0);
    CHECK(kb->torque == 0.0 && kb->totalPropellantRate() == 0.0);
    CHECK(kb->capacity[(int)ResourceType::Hydrazine] > 0.0f); // the suit's RCS propellant
    CHECK(kb->capacity[(int)ResourceType::Hydrazine] < 100.0f); // a suit load, not a tank
    CHECK(kb->mass > kb->capacity[(int)ResourceType::Hydrazine]); // dry suit outweighs its propellant load
    CHECK(kb->inventory_capacity > 0); // the suit pocket (phase 4.2)

    // a cargo crate: a container (inventory_capacity > 0), no other behavior
    const PartDef *cg = cat.find("cargo");
    CHECK(cg != nullptr);
    CHECK(cg->inventory_capacity > 0);
    CHECK(cg->crew_capacity == 0);
    CHECK(cg->torque == 0.0 && cg->totalPropellantRate() == 0.0);

    // a science instrument part: names the experiment family it runs (the
    // suit's "observation" is a kerbal behavior, not a part field). Empty
    // family = not a science part (capsule, reaction wheel, ...).
    const PartDef *pod = cat.find("materials_pod");
    CHECK(pod != nullptr);
    CHECK(pod->experiment_family == "materials study");
    CHECK(cap->experiment_family.empty());
    CHECK(rw->experiment_family.empty());

    // and its storage role (PartDef.experiment_storage, Part::canHold): the
    // pod is an instrument, the capsule a container, the kerbal's suit a
    // courier; a plain part (reaction wheel) holds nothing.
    CHECK(pod->experiment_storage == ExpStorage::Instrument);
    CHECK(cap->experiment_storage == ExpStorage::Container);
    CHECK(kb->experiment_storage == ExpStorage::Courier);
    CHECK(rw->experiment_storage == ExpStorage::None);

    // decouplers are fuel barriers: propellant does not flow across one, so
    // it splits fuel groups (an engine can't draw from the other side).
    const PartDef *dc = cat.find("decoupler_r1");
    CHECK(dc != nullptr && dc->decoupler && dc->fuel_barrier);

    // docking ports: a connection point (end face that locks to another
    // port). They are fuel barriers (a boundary between two ships' fuel
    // systems) and carry NO other behavior -- no thrust, no wheel, no tank,
    // not a decoupler. One per standard radius, reusing the decoupler geometry.
    const PartDef *dp1   = cat.find("docking_port_r1");
    const PartDef *dp15  = cat.find("docking_port_r1.5");
    const PartDef *dp225 = cat.find("docking_port_r2.25");
    CHECK(dp1 != nullptr && dp15 != nullptr && dp225 != nullptr);
    for(const PartDef *dp : { dp1, dp15, dp225 }) {
        CHECK(dp->docking_port);
        CHECK(dp->fuel_barrier);        // forced by the parser, like a decoupler
        CHECK(!dp->decoupler);
        CHECK(dp->mass > 0.0);
        CHECK(dp->torque == 0.0);
        CHECK(dp->totalPropellantRate() == 0.0 && dp->exhaust_velocity == 0.0);
        for(size_t r = 0; r < dp->capacity.size(); r++) {
            CHECK(dp->capacity[r] == 0.0f);
        }
    }
    // sizes track the decoupler sizes (same geometry)
    CHECK(dp1->radius == dc->radius && dp1->height == dc->height);
    CHECK(dp15->radius == 1.5 && dp15->height == 0.375);
    CHECK(dp225->radius == 2.25 && dp225->height == 0.5625);

    // fuel link: a virtual (no-mesh) one-way fuel connection. It is a marker
    // entry -- no geometry, no mass (the catalog parser skips the validation
    // for it). The endpoints come from the ship def (from/to), not the catalog.
    const PartDef *fl = cat.find("fuel_link");
    CHECK(fl != nullptr);
    CHECK(fl->fuel_link);
    CHECK(fl->mesh.empty() && fl->texture.empty());
    CHECK(fl->mass == 0.0);
    CHECK(fl->torque == 0.0 && fl->totalPropellantRate() == 0.0);
    for(size_t r = 0; r < fl->capacity.size(); r++) {
        CHECK(fl->capacity[r] == 0.0f);
    }

    // display_name: a human-readable label (the `name` is a machine id).
    // Display-only, so pin that it is present and distinct from the id, not
    // the exact wording (that is owned by gen_parts.py).
    CHECK(!cap->display_name.empty());
    CHECK(cap->display_name != cap->name);
    CHECK(!eng->display_name.empty());
    CHECK(!fl->display_name.empty());
    CHECK(fl->display_name != fl->name);

    // pre-size parts default to the legacy 2 m cube (radius 1, height 2)
    CHECK(cap->radius == 1.0 && cap->height == 2.0);
    CHECK(eng->radius == 1.0 && eng->height == 2.0);

    // type is a free-form label; behavior comes from the fields. The exact
    // numbers are owned by gen_parts.py, so pin the invariants, not the values.
    CHECK(cap->type == "capsule");
    CHECK(cap->mass > 0.0);
    CHECK(cap->mesh == "meshes/capsule.obj");
    CHECK(cap->texture == "textures/capsule.png");
    CHECK(cap->torque > 0.0);   // the capsule carries an attitude wheel
    CHECK(cap->totalPropellantRate() == 0.0 && cap->exhaust_velocity == 0.0);
    // the capsule is a crew module: a CONSTANT life-support draw (on all the
    // time) plus a small built-in battery (EC capacity) as the reserve. It also
    // carries drums (the torque rating above), so it has an ACTIVE draw like any
    // other wheel housing (#596) -- this row used to pin the opposite, which is
    // how a pod-only hull ended up with attitude that cost nothing. Not a source.
    CHECK(cap->power_draw_constant > 0.0);            // life support, always on
    CHECK(cap->capacity[(int)ResourceType::EC] > 0.0f); // built-in battery
    CHECK(cap->power_draw > 0.0);                     // its own drums, while commanding
    CHECK(cap->power_gen == 0.0);                     // not a source

    CHECK(rw->type == "reaction_wheel");
    CHECK(rw->mass > 0.0);
    CHECK(rw->torque > 0.0);
    // the wheel is a thin disc: height = 25% of the radius
    CHECK(rw->radius == 1.0 && rw->height == 0.25);
    CHECK(rw->mesh == "meshes/reaction_wheel_r1h0.25.obj");
    // the wheel draws EC while active (the power budget) but generates none
    CHECK(rw->power_draw > 0.0);
    CHECK(rw->power_gen == 0.0);

    // battery: EC STORAGE (capacity[EC] > 0), no power draw or gen. The mass
    // includes the cells (like a tank includes propellant).
    const PartDef *bat = cat.find("battery");
    CHECK(bat != nullptr);
    CHECK(bat->type == "battery");
    CHECK(bat->mass > 0.0);
    CHECK(bat->capacity[(int)ResourceType::EC] > 0.0f);
    CHECK(bat->power_draw == 0.0 && bat->power_gen == 0.0);
    CHECK(bat->torque == 0.0);
    // the other resource slots stay empty (it's an EC store, not a fuel tank)
    CHECK(bat->capacity[(int)ResourceType::Hydrogen] == 0.0f);
    CHECK(bat->capacity[(int)ResourceType::LOX] == 0.0f);

    // rtg: a constant EC source (power_gen > 0), no draw, no EC storage.
    const PartDef *rtg = cat.find("rtg");
    CHECK(rtg != nullptr);
    CHECK(rtg->type == "rtg");
    CHECK(rtg->mass > 0.0);
    CHECK(rtg->power_gen > 0.0);
    CHECK(rtg->power_draw == 0.0);
    CHECK(rtg->capacity[(int)ResourceType::EC] == 0.0f);
    CHECK(rtg->torque == 0.0);

    // engine is the pump: thrust params, but no propellant of its own
    CHECK(eng->type == "engine");
    CHECK(eng->mass > 0.0);
    CHECK(eng->totalPropellantRate() > 0.0);
    CHECK(eng->exhaust_velocity > 0.0);
    CHECK(eng->torque == 0.0);
    CHECK(eng->capacity[(int)ResourceType::Hydrogen] == 0.0f); // fuel moved to the tank
    CHECK(eng->capacity[(int)ResourceType::LOX] == 0.0f);
    // a chemical engine draws BOTH propellants (H2 + LOX), each at its own rate
    CHECK(eng->propellant_rate[(int)ResourceType::Hydrogen] > 0.0);
    CHECK(eng->propellant_rate[(int)ResourceType::LOX] > 0.0);
    // the thrust model: T = (total propellant flow) * ve
    CHECK(near(eng->fullThrust(), eng->totalPropellantRate() * eng->exhaust_velocity));

    // fuel tank is the reservoir: holds the propellant, no thrust params
    CHECK(ft->type == "fuel_tank");
    CHECK(ft->mass > 0.0);
    CHECK(ft->mesh == "meshes/fuel_tank.obj");
    CHECK(ft->texture == "textures/fuel_tank.png");
    CHECK(ft->torque == 0.0);
    CHECK(ft->totalPropellantRate() == 0.0 && ft->exhaust_velocity == 0.0);
    CHECK(ft->capacity[(int)ResourceType::Hydrogen] > 0.0f);
    CHECK(ft->capacity[(int)ResourceType::LOX] > 0.0f);
    // the mass is the DRY structure only; the propellant rides
    // resources.current / effectiveMass, not mass. Structure is lighter
    // than the fuel it holds (density ratio ~1:10), so mass < capacity.
    CHECK(ft->mass < ft->capacity[(int)ResourceType::Hydrogen]
                      + ft->capacity[(int)ResourceType::LOX]);

    // jet (air-breathing): an AIR-BREATHING thruster that burns a SEPARATE
    // fuel type from rocket H2 -- so it and a rocket on the same ship never
    // share a propellant pool, and its fuel gives no delta-v (no onboard
    // oxidizer). Phase 1 added the engine; Phase 2 separated its fuel.
    const PartDef *jet   = cat.find("jet");
    const PartDef *jtank = cat.find("jet_tank_r1h3");
    CHECK(jet != nullptr && jtank != nullptr);
    CHECK(jet->jet && jet->totalPropellantRate() > 0.0 && jet->exhaust_velocity > 0.0);
    CHECK(jet->jet_fan_thrust > 0.0 && jet->jet_intake_area > 0.0);
    // a jet draws JET FUEL only (the air carries its oxidizer -- no LOX). Since #630
    // that oxidizer is conditional on the body's mix, which is why the gate exists.
    CHECK(jet->propellant_rate[(int)ResourceType::JetFuel] > 0.0);
    CHECK(jet->propellant_rate[(int)ResourceType::Hydrogen] == 0.0);
    CHECK(jet->propellant_rate[(int)ResourceType::LOX] == 0.0);
    // the jet engine is the pump, not a reservoir: no propellant of its own
    for(size_t r = 0; r < jet->capacity.size(); r++) {
        CHECK(jet->capacity[r] == 0.0f);
    }
    // the jet-fuel tank is a reservoir of the NEW JetFuel resource -- and
    // ONLY that (the Phase 2 separation: not rocket H2/LOX, so it is
    // excluded from delta-v and never feeds a rocket engine).
    CHECK(jtank->type == "jet_tank");
    CHECK(jtank->totalPropellantRate() == 0.0 && jtank->exhaust_velocity == 0.0);
    CHECK(jtank->capacity[(int)ResourceType::JetFuel] > 0.0f);
    CHECK(jtank->capacity[(int)ResourceType::Hydrogen] == 0.0f);
    CHECK(jtank->capacity[(int)ResourceType::LOX] == 0.0f);
    CHECK(jtank->mass < jtank->capacity[(int)ResourceType::JetFuel]);

    // hull margin: no catalog part sets one -> -1 (physics falls back to
    // its default); the field itself still parses
    CHECK(cap->hull_margin == -1.0);
    CHECK(eng->hull_margin == -1.0);
    CHECK(rw->hull_margin == -1.0);
    {
        const char *hm = "/tmp/test_shipload_hullmargin.json";
        std::ofstream f(hm);
        f << "{ \"parts\": [ { \"name\": \"x\", \"type\": \"engine\", "
             "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
             "\"hull_margin\": 0.0 } ] }";
        f.close();
        PartsCatalog hmcat = load_parts_catalog(hm);
        CHECK(hmcat.find("x")->hull_margin == 0.0);
        std::remove(hm);
    }

    /* RCS nozzle enumeration (PartDef::rcsNozzleCount/Dir): the sim builds
       its allocator columns in this order and render draws a plume per slot
       off Part::rcsFired -- a drift lands plumes on un-fired nozzles.
       #1120: a rating with no dirs used to become six bells along the part's
       own axes, so every rated part was a full six-axis ring at the CoM.
       The rating and the bells are one claim now, and BOTH halves alone are
       refused -- like "wheel_axes" on a part with no "torque". */
    {
        const char *nz = "/tmp/test_shipload_rcsnoz.json";
        std::ofstream f(nz);
        f << "{ \"parts\": [ "
             "{ \"name\": \"box\", \"type\": \"engine\", \"mesh\": \"a.obj\", "
             "\"texture\": \"a.png\", \"mass\": 1.0, \"rcs_thrust\": 60, "
             "\"rcs_nozzle_dirs\": [[1,0,0],[0,2,0],[0,0,1],[0,0,-1]] } ] }";
        f.close();
        PartsCatalog ncat = load_parts_catalog(nz);
        const PartDef *box = ncat.find("box");
        CHECK(box->rcsNozzleCount() == 4);  // the authored count, not a magic six
        CHECK(vnear(box->rcsNozzleDir(1), glm::dvec3(0,1,0)));  // normalized, parse order
        std::remove(nz);
        // The fallback this refuses is what made an RCS rating mean "thrust in
        // six directions from the CoM" whatever the author actually placed.
        const char *nb = "/tmp/test_shipload_rcsnobell.json";
        std::ofstream g(nb);
        g << "{ \"parts\": [ { \"name\": \"magic\", \"type\": \"engine\", \"mesh\": \"a.obj\", "
              "\"texture\": \"a.png\", \"mass\": 1.0, \"rcs_thrust\": 60 } ] }";
        g.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(nb); }, "needs \"rcs_nozzle_dirs\""));
        std::remove(nb);
        // The other half: bells the flight model can never fire (isRcs() reads
        // the rating), so an author who writes only dirs has no RCS part.
        const char *nt = "/tmp/test_shipload_rcsnorating.json";
        std::ofstream h(nt);
        h << "{ \"parts\": [ { \"name\": \"deadbell\", \"type\": \"engine\", \"mesh\": \"a.obj\", "
              "\"texture\": \"a.png\", \"mass\": 1.0, "
              "\"rcs_nozzle_dirs\": [[1,0,0],[-1,0,0]] } ] }";
        h.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(nt); }, "needs \"rcs_thrust\""));
        std::remove(nt);
        // An EMPTY authored list gets a sentence about the list, not one asking
        // for a key the author already wrote.
        const char *ne = "/tmp/test_shipload_rcsempty.json";
        std::ofstream fne(ne);
        fne << "{ \"parts\": [ { \"name\": \"emptylist\", \"type\": \"engine\", \"mesh\": \"a.obj\", "
              "\"texture\": \"a.png\", \"mass\": 1.0, \"rcs_thrust\": 60, "
              "\"rcs_nozzle_dirs\": [] } ] }";
        fne.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(ne); }, "\"rcs_nozzle_dirs\" is empty"));
        std::remove(ne);
        // The cap IS Part::rcsFired's size: a seventh dir must be refused at load.
        const char *ng = "/tmp/test_shipload_rcsnoz7.json";
        std::ofstream g7(ng);
        g7 << "{ \"parts\": [ { \"name\": \"greedy\", \"type\": \"engine\", \"mesh\": \"a.obj\", "
              "\"texture\": \"a.png\", \"mass\": 1.0, \"rcs_thrust\": 60, "
              "\"rcs_nozzle_dirs\": [[1,0,0],[-1,0,0],[0,1,0],[0,-1,0],[0,0,1],[0,0,-1],[1,1,1]] } ] }";
        g7.close();
        CHECK(expect_throw_saying([&]{ load_parts_catalog(ng); }, "more than 6 dirs"));
        std::remove(ng);
    }

    // sized parts: radius/height are explicit, thrust scales with the size.
    const PartDef *e225 = cat.find("engine_r2.25h4.5");
    const PartDef *e15  = cat.find("engine_r1.5h3");
    const PartDef *t152 = cat.find("tank_r1.5h2");
    const PartDef *t11  = cat.find("tank_r1h1");
    const PartDef *t2255 = cat.find("tank_r2.25h5");
    const PartDef *c153 = cat.find("capsule_r1.5h3");
    CHECK(e225 != nullptr && e15 != nullptr && t152 != nullptr
          && t11 != nullptr && t2255 != nullptr && c153 != nullptr);
    CHECK(t2255->radius == 2.25 && t2255->height == 5.0);
    CHECK(e225->radius == 2.25 && e225->height == 4.5);
    CHECK(e15->radius == 1.5 && e15->height == 3.0);
    // bigger = better: thrust, capacity and torque all scale with the size
    CHECK(e225->fullThrust() > e15->fullThrust() && e15->fullThrust() > eng->fullThrust());
    CHECK(t152->radius == 1.5 && t152->height == 2.0);
    CHECK(t11->radius == 1.0 && t11->height == 1.0);
    CHECK(t152->capacity[(int)ResourceType::Hydrogen]
          > t11->capacity[(int)ResourceType::Hydrogen]);
    CHECK(c153->radius == 1.5 && c153->height == 3.0 && c153->torque > cap->torque);
    // the larger capsule shelters more crew: more constant draw + a bigger battery
    CHECK(c153->power_draw_constant > cap->power_draw_constant);
    CHECK(c153->capacity[(int)ResourceType::EC] > cap->capacity[(int)ResourceType::EC]);

    // nose caps: a simple pointy cone on a tank's top face, one per tank
    // radius; height = radius / 2; passive (no behavior fields at all)
    const PartDef *nc1   = cat.find("nose_cap");
    const PartDef *nc15  = cat.find("nose_cap_r1.5h0.75");
    const PartDef *nc225 = cat.find("nose_cap_r2.25h1.125");
    CHECK(nc1 != nullptr && nc15 != nullptr && nc225 != nullptr);
    CHECK(nc1->radius == 1.0 && nc1->height == 0.5);
    CHECK(nc15->radius == 1.5 && nc15->height == 0.75);
    CHECK(nc225->radius == 2.25 && nc225->height == 1.125);
    for(const PartDef *nc : { nc1, nc15, nc225 }) {
        CHECK(near(nc->height, nc->radius / 2.0));
        CHECK(nc->mass > 0.0);
        CHECK(nc->type == "nose_cap");
        CHECK(nc->torque == 0.0);
        CHECK(nc->totalPropellantRate() == 0.0 && nc->exhaust_velocity == 0.0);
        for(size_t r = 0; r < nc->capacity.size(); r++) {
            CHECK(nc->capacity[r] == 0.0f);
        }
    }
    CHECK(nc225->mesh == "meshes/nose_cap_r2.25h1.125.obj");
    CHECK(nc225->texture == "textures/nose_cap.png");

    // --- ship def: the parent-relative tree schema ------------------------
    // racer: a bare linear stack (no attach given -> default chain, all
    // "down"). Geometry is now derived, so there are no offsets to check.
    ShipDef def = load_ship_def("res/ships/racer.json", cat);
    CHECK(def.name == "racer");
    CHECK(def.parts.size() == 4);
    CHECK(def.parts[0].part == "capsule");
    CHECK(def.parts[0].def == cap);
    CHECK(def.parts[1].def == rw);
    CHECK(def.parts[2].def == ft);   // the fuel tank
    CHECK(def.parts[3].def == eng);
    // auto ids, per catalog name
    CHECK(def.parts[0].id == "capsule_1");
    CHECK(def.parts[2].id == "fuel_tank_1");
    // the default parent chain: each part on the previous one, all "down"
    CHECK(def.parts[0].parent == -1);            // root
    CHECK(def.parts[1].parent == 0);
    CHECK(def.parts[2].parent == 1);
    CHECK(def.parts[3].parent == 2);
    for(size_t i = 0; i < def.parts.size(); i++) {
        CHECK(def.parts[i].attach == AttachMode::Down);
        CHECK(near(def.parts[i].angle, 0.0));
        CHECK(near(def.parts[i].offset, 0.0));
        CHECK(def.parts[i].stage == 1);
    }
    // no "controller" in the file -> the default seat rule: the first capsule
    // (which on this hull is row 0, and carries a small wheel of its own)
    CHECK(def.controllerIndex() == 0);

    // the aggregates the Vehicle derives from the same data (field-driven,
    // mirroring Vehicle::init)
    double mass = 0, thrust = 0, torque = 0, fuel = 0;
    for(size_t i = 0; i < def.parts.size(); i++) {
        const PartDef *d = def.parts[i].def;
        mass += d->mass;
        if(d->totalPropellantRate() > 0.0 && d->exhaust_velocity > 0.0) { thrust += d->fullThrust(); }
        if(d->torque > 0.0) { torque += d->torque; }
        // propellant only (H2/LOX) -- the capsule's built-in EC battery is
        // charge, not propellant
        fuel += d->capacity[(int)ResourceType::Hydrogen]
              + d->capacity[(int)ResourceType::LOX];
    }
    CHECK(mass > 0.0);
    CHECK(near(thrust, eng->fullThrust())); // only the engine thrusts
    CHECK(near(torque, cap->torque + rw->torque)); // capsule wheel + reaction wheel
    CHECK(near(fuel, ft->capacity[(int)ResourceType::Hydrogen]
                + ft->capacity[(int)ResourceType::LOX])); // only the tank holds fuel

    // the transporter: same as racer but with two fuel tanks (double the fuel)
    ShipDef ex = load_ship_def("res/ships/transporter.json", cat);
    CHECK(ex.name == "transporter");
    CHECK(ex.parts.size() == 5);
    {
        int tanks = 0;
        double ex_mass = 0, ex_fuel = 0, ex_torque = 0;
        for(size_t i = 0; i < ex.parts.size(); i++) {
            const PartDef *d = ex.parts[i].def;
            ex_mass += d->mass;
            if(d->torque > 0.0) { ex_torque += d->torque; }
            // propellant only (H2/LOX): the capsule's built-in EC battery is
            // charge, not propellant, and is not a propellant tank.
            double cap_prop = d->capacity[(int)ResourceType::Hydrogen]
                            + d->capacity[(int)ResourceType::LOX];
            ex_fuel += cap_prop;
            if(cap_prop > 0.0) { tanks++; }
        }
        CHECK(tanks == 2);
        // capsule + wheel + engine + two tanks
        CHECK(near(ex_mass, cap->mass + rw->mass + eng->mass + 2.0 * ft->mass));
        CHECK(near(ex_fuel, 2.0 * (ft->capacity[(int)ResourceType::Hydrogen]
                                   + ft->capacity[(int)ResourceType::LOX])));
        CHECK(near(ex_torque, cap->torque + rw->torque)); // same capsule + wheel as basic
        // the two tanks get distinct auto ids
        CHECK(ex.parts[2].id == "fuel_tank_1");
        CHECK(ex.parts[3].id == "fuel_tank_2");
    }

    // mixed-size ships (self-contained defs; faces touch, geometry derived
    // from the sizes)
    const char *mix = "/tmp/test_shipload_mix.json";
    {
        std::ofstream f(mix);
        f << "{ \"name\": \"big\", "
             "\"parts\": [ { \"part\": \"capsule\" }, "
             " { \"part\": \"tank_r1.5h2\" }, { \"part\": \"engine_r2.25h4.5\" } ] }";
        f.close();
    }
    ShipDef big = load_ship_def(mix, cat);
    CHECK(big.parts.size() == 3);
    CHECK(big.parts[0].def == cap && big.parts[1].def == t152 && big.parts[2].def == e225);
    CHECK(big.controllerIndex() == 0);  // no "controller" -> first capsule (the seat rule)
    std::remove(mix);

    // no controller + side tanks: the default must be the capsule at the top of the
    // stack, NOT the last part. The old default (last part) made the
    // camera basis ride on a side tank whose local frame is rotated about
    // the nose by its attach angle, so the stick controls read swapped
    // (4 tanks, 270 deg) or mixed (3 tanks, 240 deg) on screen.
    {
        std::ofstream f(mix);
        f << "{ \"name\": \"side\", "
             "\"parts\": [ { \"part\": \"capsule\" }, "
             " { \"part\": \"fuel_tank\" }, { \"part\": \"engine\" }, "
             " { \"part\": \"tank_r1h3\", \"attach\": \"surface\", "
             "   \"parent\": \"engine_1\", \"angle\": 240 }, "
             " { \"part\": \"tank_r1h3\", \"attach\": \"surface\", "
             "   \"parent\": \"engine_1\", \"angle\": 120 }, "
             " { \"part\": \"tank_r1h3\", \"attach\": \"surface\", "
             "   \"parent\": \"engine_1\", \"angle\": 0 } ] }";
        f.close();
    }
    ShipDef side = load_ship_def(mix, cat);
    CHECK(side.parts.size() == 6);
    CHECK(side.controllerIndex() == 0);   // the capsule at row 0, not the last tank
    std::remove(mix);

    {
        std::ofstream f(mix);
        f << "{ \"name\": \"tall\", "
             "\"parts\": [ { \"part\": \"capsule_r1.5h3\" }, "
             " { \"part\": \"tank_r1.5h2\" }, { \"part\": \"engine_r2.25h4.5\" } ] }";
        f.close();
    }
    ShipDef tall = load_ship_def(mix, cat);
    CHECK(tall.parts.size() == 3);
    CHECK(tall.parts[0].def == c153 && tall.parts[2].def == e225);
    std::remove(mix);

    // the booster: two surface pods on opposite sides of a tall core. The pods
    // are small (tank_r1h1) and the core is tall (tank_r2.25h5) so no two
    // non-welded parts touch -- a valid ship the hull-margin can't destabilize.
    {
        std::ofstream f(mix);
        f << "{ \"name\": \"booster\", \"controller\": \"capsule_1\", "
             "\"parts\": [ { \"part\": \"capsule\", \"id\": \"capsule_1\" }, "
             " { \"part\": \"tank_r2.25h5\", \"id\": \"core\" }, "
             " { \"part\": \"engine\", \"id\": \"eng\" }, "
             " { \"part\": \"tank_r1h1\", \"id\": \"p1\", \"attach\": \"surface\", "
             "   \"parent\": \"core\", \"angle\": 0 }, "
             " { \"part\": \"tank_r1h1\", \"id\": \"p2\", \"attach\": \"surface\", "
             "   \"parent\": \"core\", \"angle\": 180 } ] }";
        f.close();
    }
    ShipDef bo = load_ship_def(mix, cat);
    CHECK(bo.parts.size() == 5);
    CHECK(bo.controllerIndex() == 0);   // "controller": "capsule_1"
    {
        const ShipPart &side = bo.parts[3];   // tank_r1h1, side of the tall tank
        CHECK(side.def == t11);
        CHECK(side.attach == AttachMode::Surface);
        CHECK(side.parent == 1);             // the tank_r2.25h5 core
        CHECK(near(side.angle, 0.0));
        // the cylinder shorthand resolved to a contact on the core's +X side
        CHECK(side.isSurfaceEdge());
        CHECK(vnear(side.contactNormal, glm::dvec3(1, 0, 0)));
        CHECK(vnear(side.contactPoint, glm::dvec3(t2255->radius, 0, 0)));
        CHECK(side.childNode == "srf");      // the synthesized surface node
        const ShipPart &opp = bo.parts[4];   // tank_r1h1, other side at 180 deg
        CHECK(opp.def == t11);
        CHECK(opp.attach == AttachMode::Surface);
        CHECK(opp.parent == 1);              // the tank_r2.25h5 core
        CHECK(near(opp.angle, 180.0));
        CHECK(vnear(opp.contactNormal, glm::dvec3(-1, 0, 0)));
    }
    std::remove(mix);

    /* The same shorthand on a PLATE parent (#457). The contact used the parent's
       authored RADIUS, which for the wing is half its 4 m span, so a part bolted
       to a wing "at angle 90" hung 2 m of air above a plate 0.1 m thick -- on a
       surface it claims to touch. The contact now follows the mesh's own
       cross-section: the face at 90, the tip at 0, and still on the plate
       between them. The round-parent case above is the one that must NOT move,
       which is why both are pinned. */
    {
        const char *plate = "/tmp/test_plate_parent.json";
        std::ofstream f(plate);
        f << "{ \"name\": \"plate\", \"parts\": [ "
             " { \"part\": \"wing\", \"id\": \"wing_1\" }, "
             " { \"part\": \"barometer\", \"id\": \"face\", \"parent\": \"wing_1\", "
             "   \"attach\": \"surface\", \"angle\": 90 }, "
             " { \"part\": \"barometer\", \"id\": \"tip\", \"parent\": \"wing_1\", "
             "   \"attach\": \"surface\", \"angle\": 0 }, "
             " { \"part\": \"barometer\", \"id\": \"diag\", \"parent\": \"wing_1\", "
             "   \"attach\": \"surface\", \"angle\": 45 } ] }";
        f.close();
        ShipDef pl = load_ship_def(plate, cat);
        CHECK(pl.parts.size() == 4);
        const PartDef *wing = cat.find("wing");
        CHECK(wing != nullptr);
        if(wing != nullptr) {
            // The plate's face: 0.05 m off the centreline, not the authored 2.0.
            CHECK(vnear(pl.parts[1].contactPoint, glm::dvec3(0.0, 0.05, 0.0)));
            CHECK(vnear(pl.parts[1].contactNormal, glm::dvec3(0.0, 1.0, 0.0)));
            // The tip: here the authored radius IS the half-span.
            CHECK(vnear(pl.parts[2].contactPoint, glm::dvec3(wing->radius, 0.0, 0.0)));
            CHECK(vnear(pl.parts[2].contactNormal, glm::dvec3(1.0, 0.0, 0.0)));
            /* Off-axis: the old rule reached out along the diagonal to
               (1.414, 1.414) -- 2 m of air above nothing. The ellipse stays on
               the plate (0.05 m off the centreline), and its normal points off
               the FACE rather than along the diagonal, so the 10 deg snap grid
               and radial symmetry clones never straddle a corner. */
            CHECK(vnear(pl.parts[3].contactPoint,
                        glm::dvec3(0.0499844, 0.0499844, 0.0)));
            CHECK(pl.parts[3].contactNormal.y > 0.99);
            CHECK(std::fabs(pl.parts[3].contactNormal.x) < 0.02);
        }
        std::remove(plate);
    }
    /* A surface "z" used to be checked against nothing, so a typo'd "z" planted
       the part next to the ship rather than on it. Now it has to be on the
       parent's mesh. */
    {
        const char *zf = "/tmp/test_plate_z.json";
        std::ofstream f(zf);
        f << "{ \"name\": \"plate\", \"parts\": [ "
             " { \"part\": \"wing\", \"id\": \"wing_1\" }, "
             " { \"part\": \"barometer\", \"id\": \"high\", \"parent\": \"wing_1\", "
             "   \"attach\": \"surface\", \"angle\": 0, \"z\": 5 } ] }";
        f.close();
        CHECK(expect_throw_saying([&]{ load_ship_def(zf, cat); }, "is off the end of parent"));
        std::remove(zf);
    }
    /* The implicit parent is the previous row: harmless down a stack, wrong across
       a SURFACE mount. #1120 moved an RCS row in res/ships/small_docker.json and
       the fuel tank and the orbital engine ended up parented to a 0.3 m box
       bolted to the side of the mono tank -- same mass, hull falls over on the
       pad. The omitted key is refused there; naming a surface-mounted parent is
       an author meaning it, and stays legal. */
    {
        const char *sc = "/tmp/test_ship_srfchain.json";
        std::ofstream f(sc);
        f << "{ \"name\": \"srfchain\", \"parts\": [ "
             " { \"part\": \"tank_r1h1\", \"id\": \"tank_1\" }, "
             " { \"part\": \"rcs_box\", \"id\": \"box_1\", \"parent\": \"tank_1\", "
             "   \"attach\": \"surface\", \"angle\": 0 }, "
             " { \"part\": \"engine\", \"id\": \"eng_1\" } ] }";
        f.close();
        CHECK(expect_throw_saying([&]{ load_ship_def(sc, cat); },
                                  "which is surface-mounted"));
        std::remove(sc);
        const char *sn = "/tmp/test_ship_srfchain_named.json";
        std::ofstream g(sn);
        g << "{ \"name\": \"srfchain\", \"parts\": [ "
             " { \"part\": \"tank_r1h1\", \"id\": \"tank_1\" }, "
             " { \"part\": \"rcs_box\", \"id\": \"box_1\", \"parent\": \"tank_1\", "
             "   \"attach\": \"surface\", \"angle\": 0 }, "
             " { \"part\": \"engine\", \"id\": \"eng_1\", \"parent\": \"tank_1\" } ] }";
        g.close();
        ShipDef sdef = load_ship_def(sn, cat);
        CHECK(sdef.parts.size() == 3);
        CHECK(sdef.parts[2].parent == 0);   // the tank, not the box
        std::remove(sn);
    }

    // tanker (shipped def): core tank + engine below, four side pods
    // (tank_r1.5h3) around the core at 0/90/180/270
    const PartDef *t153 = cat.find("tank_r1.5h3");
    CHECK(t153 != nullptr);
    ShipDef tk = load_ship_def("res/ships/tanker.json", cat);
    CHECK(tk.name == "tanker");
    CHECK(tk.parts.size() == 7);
    CHECK(tk.controllerIndex() == 0);   // "controller": "capsule_1"
    CHECK(tk.parts[0].def == cap && tk.parts[1].def == t153 && tk.parts[2].def == eng);
    {
        const double podAngles[4] = { 0.0, 90.0, 180.0, 270.0 };
        for(int i = 0; i < 4; i++) {
            const ShipPart &pod = tk.parts[3 + (size_t)i];
            CHECK(pod.def == t153);
            CHECK(pod.attach == AttachMode::Surface);
            CHECK(pod.parent == 1);
            CHECK(near(pod.angle, podAngles[i]));
        }
    }

    // laythe_explorer (shipped def): the same shape as the tanker, but the
    // pods are small (tank_r1h1)
    ShipDef lx = load_ship_def("res/ships/laythe_explorer.json", cat);
    CHECK(lx.name == "laythe_explorer");
    CHECK(lx.parts.size() == 7);
    CHECK(lx.controllerIndex() == 0);
    CHECK(lx.parts[1].def == t11 && lx.parts[2].def == eng);
    {
        const double podAngles[4] = { 0.0, 90.0, 180.0, 270.0 };
        for(int i = 0; i < 4; i++) {
            const ShipPart &pod = lx.parts[3 + (size_t)i];
            CHECK(pod.def == t11);
            CHECK(pod.attach == AttachMode::Surface);
            CHECK(pod.parent == 1);
            CHECK(near(pod.angle, podAngles[i]));
        }
    }

    // nose cap: "up" on the tank's top face -- the cap's base face sits on
    // the tank's top face, the apex points up along the shared axis
    {
        std::ofstream f(mix);
        f << "{ \"name\": \"capped\", "
             "\"parts\": [ { \"part\": \"tank_r1.5h3\", \"id\": \"tank\" }, "
             " { \"part\": \"nose_cap_r1.5h0.75\", \"id\": \"cap\", "
             "   \"attach\": \"up\", \"parent\": \"tank\" } ] }";
        f.close();
    }
    ShipDef cd = load_ship_def(mix, cat);
    CHECK(cd.parts.size() == 2);
    CHECK(cd.parts[1].def == nc15);
    CHECK(cd.parts[1].attach == AttachMode::Up);
    CHECK(cd.parts[1].parent == 0);
    {
        AttachPose p = attachPose(glm::dvec3(0.0), glm::dmat3(1.0), *t153, *nc15,
                                  AttachMode::Up, 0.0, 0.0);
        CHECK(near(p.childPos.z, (3.0 + 0.75) / 2.0));
        CHECK(near((p.childRot * glm::dvec3(0.0, 0.0, 1.0)).z, 1.0));
        // the cap's base face (local -h/2) rests on the tank's top face (+1.5)
        CHECK(near(p.childPos.z + (p.childRot * glm::dvec3(0.0, 0.0, -0.375)).z, 1.5));
        // the apex lands at tank top + cap height
        CHECK(near(p.childPos.z + (p.childRot * glm::dvec3(0.0, 0.0, 0.375)).z, 2.25));
    }
    std::remove(mix);

    // --- attachPose geometry ---------------------------------------------
    // All cases: parent at the origin, identity orientation, unless noted.
    // The numeric childPos/childRot expectations ARE the contract: they pin
    // the exact solved pose per mode/angle/offset (face contact is implied by
    // childPos plus the part dimensions).
    const glm::dvec3 O(0.0, 0.0, 0.0);
    const glm::dmat3 I(1.0);

    // DOWN: child below the parent (shared axis), faces touching
    {
        AttachPose p = attachPose(O, I, *cap, *eng, AttachMode::Down, 0.0, 0.0);
        CHECK(vnear(p.childPos, glm::dvec3(0, 0, -2.0)));   // (2+2)/2 below
        CHECK(mnear(p.childRot, I));
    }
    // DOWN with a 0.5 m spacer gap
    {
        AttachPose p = attachPose(O, I, *cap, *eng, AttachMode::Down, 0.0, 0.5);
        CHECK(vnear(p.childPos, glm::dvec3(0, 0, -2.5)));
    }
    // UP: child above the parent (shared axis) -- stacking outward
    {
        AttachPose p = attachPose(O, I, *cap, *eng, AttachMode::Up, 0.0, 0.0);
        CHECK(vnear(p.childPos, glm::dvec3(0, 0, 2.0)));
        CHECK(mnear(p.childRot, I));
    }
    // SURFACE at clock 0: parallel axes, side by side along +X. This is the
    // old procedural Side, now expressed as surface attach -- the child's
    // synthesized surface node (-rC,0,0) lands on the parent's +X contact.
    {
        const Node *cn = t152->findSurfaceNode();
        CHECK(cn != nullptr);
        AttachPose p = attachSurface(O, I, glm::dvec3(cap->radius, 0, 0),
                                     glm::dvec3(1, 0, 0), *cn, 0.0, 0.0);
        CHECK(vnear(p.childPos, glm::dvec3(2.5, 0.0, 0.0)));   // r_p + r_c = 1+1.5
        CHECK(mnear(p.childRot, I));                            // axis stays parallel
    }
    // SURFACE at clock 180: the other side, axis still parallel (rolled 180)
    {
        const Node *cn = t152->findSurfaceNode();
        AttachPose p = attachSurface(O, I, glm::dvec3(-cap->radius, 0, 0),
                                     glm::dvec3(-1, 0, 0), *cn, 0.0, 0.0);
        CHECK(vnear(p.childPos, glm::dvec3(-2.5, 0.0, 0.0)));
        CHECK(near((p.childRot * glm::dvec3(0, 0, 1.0)).z, 1.0));
    }
    // a non-trivial parent frame: surface attach still lands the child's
    // surface node on the contact and opposes the parent's outward normal
    {
        const glm::dmat3 rot = testOrient();
        const glm::dvec3 pp(3.0, -1.0, 7.0);
        const Node *cn = t152->findSurfaceNode();
        const glm::dvec3 pt(cap->radius, 0.0, 0.0), nrm(1.0, 0.0, 0.0); // parent-local
        AttachPose p = attachSurface(pp, rot, pt, nrm, *cn, 0.0, 0.0);
        CHECK(vnear(p.childPos + p.childRot * cn->pos, pp + rot * pt));   // coincide
        CHECK(vnear(p.childRot * cn->dir, -(rot * nrm)));                 // opposed
    }
    // SURFACE ROLL on a sloped surface: referenced to the STACK axes, not the
    // shortest arc -- the arc twists up to 180 deg around a cone flank (the
    // holonomy of a closed lap on the sphere), which read as ghost flip.
    {
        const PartDef *bar = cat.find("barometer");
        CHECK(bar != nullptr);
        const Node *cn = bar->findSurfaceNode();
        CHECK(cn != nullptr);
        const double D2R = std::acos(-1.0) / 180.0;
        const glm::dvec3 Z(0.0, 0.0, 1.0);
        glm::dvec3 prevUp(0.0);
        for(int deg = -180; deg <= 180; deg += 30) {
            const double ph = (double)deg * D2R;
            const glm::dvec3 n = glm::normalize(
                glm::dvec3(std::cos(ph), std::sin(ph), 0.375));
            AttachPose p = attachSurface(O, I, n, n, *cn, 0.0, 0.0);
            // the node contract still holds at every azimuth
            CHECK(vnear(p.childPos + p.childRot * cn->pos, n));      // coincide
            CHECK(vnear(p.childRot * cn->dir, -n));                  // opposed
            // upright against the parent's axis, not twisted by the arc
            const glm::dvec3 up = p.childRot * Z;
            CHECK(vnear(up, glm::normalize(Z - glm::dot(Z, n) * n)));
            // and continuous across the far side: consecutive poses are
            // close. The old shortest arc jumped 1.55 between the 150 and
            // 180 rows of this loop; the new worst 30 deg step is 0.192, so
            // 0.25 clears it without hiding a real discontinuity.
            if(deg > -180) { CHECK(glm::length(up - prevUp) < 0.25); }
            prevUp = up;
        }
    }
    // the authored roll on a surface edge still means "about the mating
    // axis", applied after the axis-referenced frame, and moves nothing
    {
        const Node *cn = cat.find("barometer")->findSurfaceNode();
        CHECK(cn != nullptr);
        const glm::dvec3 n = glm::normalize(glm::dvec3(1.0, 0.0, 0.375));
        AttachPose p0 = attachSurface(O, I, n, n, *cn, 0.0, 0.0);
        AttachPose p90 = attachSurface(O, I, n, n, *cn, 90.0, 0.0);
        const glm::dmat3 Rz = glm::mat3_cast(
            glm::angleAxis(std::acos(-1.0) / 2.0, -n));
        CHECK(mnear(p90.childRot, Rz * p0.childRot));
        CHECK(vnear(p90.childPos, p0.childPos));
    }
    // a CAP contact (normal along the parent's axis): "upright about the
    // axis" is undefined, so the roll falls back to the shortest arc -- but
    // the node contract still holds
    {
        const Node *cn = cat.find("barometer")->findSurfaceNode();
        CHECK(cn != nullptr);
        const glm::dvec3 n(0.0, 0.0, 1.0);
        AttachPose p = attachSurface(O, I, n, n, *cn, 0.0, 0.0);
        CHECK(vnear(p.childPos + p.childRot * cn->pos, n));
        CHECK(vnear(p.childRot * cn->dir, -n));
    }

    // --- node schema: synthesis, attachNodes, node-ref parsing -------------
    // a catalog part with no explicit nodes gets synthesized axial top/bottom
    {
        const Node *top = cap->findNode("top");
        const Node *bot = cap->findNode("bottom");
        CHECK(top != nullptr && bot != nullptr);
        CHECK(vnear(top->pos, glm::dvec3(0, 0,  cap->height / 2.0)));
        CHECK(vnear(top->dir, glm::dvec3(0, 0, 1)));
        CHECK(vnear(bot->pos, glm::dvec3(0, 0, -cap->height / 2.0)));
        CHECK(vnear(bot->dir, glm::dvec3(0, 0, -1)));
    }
    // attachNodes on the synthesized axial nodes reproduces attachPose(Down)
    {
        const Node *pb = cap->findNode("bottom");
        const Node *ct = eng->findNode("top");
        CHECK(pb != nullptr && ct != nullptr);
        AttachPose vn = attachNodes(O, I, *pb, *ct, 0.0, 0.0);
        AttachPose vm = attachPose(O, I, *cap, *eng, AttachMode::Down, 0.0, 0.0);
        CHECK(vnear(vn.childPos, vm.childPos));
        CHECK(mnear(vn.childRot, vm.childRot));
    }
    // roll spins the child about the mating axis without moving the node point
    {
        Node pn; pn.id = "bottom"; pn.pos = glm::dvec3(0, 0, -1); pn.dir = glm::dvec3(0, 0, -1);
        Node cn; cn.id = "top";    cn.pos = glm::dvec3(0, 0,  1); cn.dir = glm::dvec3(0, 0,  1);
        AttachPose r0  = attachNodes(O, I, pn, cn, 0.0, 0.0);
        AttachPose r90 = attachNodes(O, I, pn, cn, 90.0, 0.0);
        CHECK(mnear(r0.childRot, I));
        CHECK(vnear(r90.childRot * glm::dvec3(1, 0, 0), glm::dvec3(0, 1, 0)));
        CHECK(vnear(r0.childPos, r90.childPos));
    }
    // non-axial mating: a +X port taking a -Z stack node turns the child's
    // axis onto +X (the hub case synthesis can't express)
    {
        Node pn; pn.id = "port";   pn.pos = glm::dvec3(1, 0, 0);  pn.dir = glm::dvec3(1, 0, 0);
        Node cn; cn.id = "bottom"; cn.pos = glm::dvec3(0, 0, -1); cn.dir = glm::dvec3(0, 0, -1);
        AttachPose p = attachNodes(O, I, pn, cn, 0.0, 0.0);
        CHECK(vnear(p.childRot * glm::dvec3(0, 0, 1), glm::dvec3(1, 0, 0)));
        CHECK(vnear(p.childPos + p.childRot * cn.pos, pn.pos));  // nodes coincide
    }
    // a ship-def stack edge with explicit node refs resolves and mates them
    {
        std::ofstream f(mix);
        f << "{ \"name\": \"noderef\", \"parts\": ["
             "{ \"part\": \"tank_r1.5h3\", \"id\": \"t\" },"
             "{ \"part\": \"nose_cap_r1.5h0.75\", \"id\": \"c\", \"parent\": \"t\","
             "  \"parentNode\": \"top\", \"childNode\": \"bottom\" } ] }";
        f.close();
        ShipDef nr = load_ship_def(mix, cat);
        CHECK(nr.parts.size() == 2);
        CHECK(nr.parts[1].isStackEdge());
        CHECK(nr.parts[1].parentNode == "top");
        CHECK(nr.parts[1].childNode == "bottom");
        // explicit parent-top/child-bottom == an Up mating
        AttachPose p = attachNodes(glm::dvec3(0.0), glm::dmat3(1.0),
                                   *t153->findNode("top"), *nc15->findNode("bottom"),
                                   0.0, 0.0);
        AttachPose u = attachPose(glm::dvec3(0.0), glm::dmat3(1.0), *t153, *nc15,
                                  AttachMode::Up, 0.0, 0.0);
        CHECK(vnear(p.childPos, u.childPos));
        CHECK(mnear(p.childRot, u.childRot));
        std::remove(mix);
    }
    // a bad node id is a load error, not a build-time null deref
    {
        std::ofstream f(mix);
        f << "{ \"name\": \"badnode\", \"parts\": ["
             "{ \"part\": \"tank_r1.5h3\", \"id\": \"t\" },"
             "{ \"part\": \"nose_cap_r1.5h0.75\", \"id\": \"c\", \"parent\": \"t\","
             "  \"parentNode\": \"nonexistent\", \"childNode\": \"bottom\" } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_ship_def(mix, cat); }));
        std::remove(mix);
    }
    // a surface edge with an explicit point + normal (parent-local, what the
    // editor's raycast writes) parses straight through
    {
        std::ofstream f(mix);
        f << "{ \"name\": \"srf\", \"parts\": ["
             "{ \"part\": \"tank_r1.5h3\", \"id\": \"t\" },"
             "{ \"part\": \"tank_r1h1\", \"id\": \"p\", \"parent\": \"t\","
             "  \"attach\": \"surface\", \"point\": [1.5, 0, 0.5],"
             "  \"normal\": [1, 0, 0], \"roll\": 90 } ] }";
        f.close();
        ShipDef sr = load_ship_def(mix, cat);
        const ShipPart &sp = sr.parts[1];
        CHECK(sp.isSurfaceEdge());
        CHECK(vnear(sp.contactPoint, glm::dvec3(1.5, 0, 0.5)));
        CHECK(vnear(sp.contactNormal, glm::dvec3(1, 0, 0)));
        CHECK(near(sp.roll, 90.0));
        CHECK(sp.childNode == "srf");
        std::remove(mix);
    }
    // roll spins the child about the contact normal without moving the contact
    {
        const Node *cn = t152->findSurfaceNode();
        AttachPose a = attachSurface(O, I, glm::dvec3(1, 0, 0), glm::dvec3(1, 0, 0), *cn, 0.0, 0.0);
        AttachPose b = attachSurface(O, I, glm::dvec3(1, 0, 0), glm::dvec3(1, 0, 0), *cn, 90.0, 0.0);
        CHECK(vnear(a.childPos, b.childPos));                 // same contact point
        CHECK(!mnear(a.childRot, b.childRot));                // but spun
        // roll is about the normal (+X): the child's axis stays perpendicular to it
        CHECK(near(glm::dot(b.childRot * glm::dvec3(0, 0, 1), glm::dvec3(1, 0, 0)), 0.0));
    }

    // #1081: a docking port's SURFACE node is its bottom FLANGE (bore axis), so
    // a flank-mounted port points its BORE out of the hull. The STACK nodes stay
    // unflagged: flagging `bottom` itself would cost the port its axial stacking.
    {
        const PartDef *tank = cat.find("tank_r1h3");
        const PartDef *port = cat.find("docking_port_r1");
        CHECK(tank != nullptr && port != nullptr);
        // flank mount, solved at the free-function level: contact +X on the
        // tank skin, normal +X
        const Node *cn = port->findSurfaceNode();
        const glm::dvec3 pt(tank->radius, 0.0, 0.0), nrm(1.0, 0.0, 0.0);
        AttachPose p = attachSurface(O, I, pt, nrm, *cn, 0.0, 0.0);
        CHECK(vnear(p.childRot * glm::dvec3(0.0, 0.0, 1.0), nrm));    // bore OUT
        CHECK(vnear(p.childPos + p.childRot * cn->pos, pt));          // flange on skin
        CHECK(vnear(p.childPos, pt + nrm * (port->height / 2.0)));    // stands proud
        // the stack edge is untouched: a port under the tank keeps its bore axial
        AttachPose s = attachPose(O, I, *tank, *port, AttachMode::Down, 0.0, 0.0);
        CHECK(vnear(s.childRot * glm::dvec3(0.0, 0.0, 1.0), glm::dvec3(0.0, 0.0, 1.0)));
        CHECK(near(s.childPos.z, -(tank->height / 2.0 + port->height / 2.0)));
    }
    // the authoring route: a surface edge with point+normal and no childNode,
    // which the parser defaults through findSurfaceNode to the flange. (The
    // VAB writes "childNode": "srf" explicitly; the default is what makes
    // both routes name the same node.)
    {
        const char *rp = "/tmp/test_shipload_radialport.json";
        std::ofstream f(rp);
        f << "{ \"name\": \"radialport\", \"parts\": ["
             "{ \"part\": \"tank_r1h3\", \"id\": \"t\" },"
             "{ \"part\": \"docking_port_r1\", \"id\": \"p\", \"parent\": \"t\","
             "  \"attach\": \"surface\", \"point\": [1.0, 0, 0],"
             "  \"normal\": [1, 0, 0] } ] }";
        f.close();
        ShipDef sr = load_ship_def(rp, cat);
        CHECK(sr.parts[1].isSurfaceEdge());
        CHECK(sr.parts[1].childNode == "srf");
        BuildShip bs = BuildShip::fromShipDef(sr);
        CHECK(vnear(bs.parts[1].localRot * glm::dvec3(0.0, 0.0, 1.0),
                    glm::dvec3(1.0, 0.0, 0.0)));              // bore out of the flank
        // contact x (the JSON's point) + half the port, standing proud
        CHECK(vnear(bs.parts[1].localPos,
                    glm::dvec3(1.0 + cat.find("docking_port_r1")->height / 2.0,
                               0.0, 0.0)));
        std::remove(rp);
    }

    // #1078: a ladder's surface node anchors at the TOP edge of its mount
    // face, so a flank click near a tank's bottom rim hangs the ladder plumb
    // with its whole length below the click -- clear of an engine stacked
    // under the parent. The pose rule is untouched (the DIR decides it; the
    // port block above proves it): what moved is where the part sits against
    // the contact.
    {
        const PartDef *tank = cat.find("tank_r1h3");
        const PartDef *lad = cat.find("ladder");
        CHECK(tank != nullptr && lad != nullptr);
        if(tank != nullptr && lad != nullptr) {
            const Node *cn = lad->findSurfaceNode();
            CHECK(cn != nullptr);
            const glm::dvec3 pt(tank->radius, 0.0, -tank->height / 2.0 + 0.1);
            const glm::dvec3 nrm(1.0, 0.0, 0.0);
            AttachPose p = attachSurface(O, I, pt, nrm, *cn, 0.0, 0.0);
            CHECK(vnear(p.childRot * glm::dvec3(0.0, 0.0, 1.0),
                        glm::dvec3(0.0, 0.0, 1.0)));              // hangs plumb
            CHECK(vnear(p.childPos + p.childRot * cn->pos, pt));  // top end at click
            // the climb line spans the full ladder BELOW the click: top rung at
            // the click's height, bottom end a whole ladder lower -- past the
            // tank floor, riding the front face (mount skin + thickness).
            const glm::dvec3 a = p.childPos + p.childRot * lad->ladder_a;
            const glm::dvec3 b = p.childPos + p.childRot * lad->ladder_b;
            CHECK(vnear(b, glm::dvec3(tank->radius + 0.1, 0.0, pt.z)));
            CHECK(vnear(a, glm::dvec3(tank->radius + 0.1, 0.0,
                                      pt.z - lad->height)));
        }
    }

    // --- VAB build tree: fromShipDef + recomputePoses ----------------------
    // The physics-free build tree reproduces the flight solver's poses exactly
    // (both go through solveEdge), keeps construction order, and puts the root
    // at identity.
    {
        ShipDef tk2 = load_ship_def("res/ships/tanker.json", cat);
        BuildShip bs = BuildShip::fromShipDef(tk2);
        CHECK(bs.parts.size() == tk2.parts.size());   // tanker has no fuel links
        CHECK(bs.parts[0].parent == -1);
        CHECK(vnear(bs.parts[0].localPos, glm::dvec3(0)));
        CHECK(mnear(bs.parts[0].localRot, glm::dmat3(1.0)));
        // a stack child (capsule -> tank, down) matches attachNodes
        {
            const BuildPart &c = bs.parts[1];
            CHECK(c.attach == AttachMode::Down);
            AttachPose want = attachNodes(bs.parts[0].localPos, bs.parts[0].localRot,
                                          *bs.parts[0].def->findNode("bottom"),
                                          *c.def->findNode("top"), c.angle, c.offset);
            CHECK(vnear(c.localPos, want.childPos));
            CHECK(mnear(c.localRot, want.childRot));
        }
        // a surface child (side pod) matches attachSurface
        {
            const BuildPart &p = bs.parts[3];
            CHECK(p.attach == AttachMode::Surface);
            const Node *cn = p.def->findSurfaceNode();
            CHECK(cn != nullptr);
            AttachPose want = attachSurface(bs.parts[(size_t)p.parent].localPos,
                                            bs.parts[(size_t)p.parent].localRot,
                                            p.contactPoint, p.contactNormal,
                                            *cn, p.roll, p.offset);
            CHECK(vnear(p.localPos, want.childPos));
            CHECK(mnear(p.localRot, want.childRot));
        }
    }
    // --- #1047 shift: the builder's displacement, inside the solve ---------
    // "shift" is metres read in the PARENT's frame and folded into the child's
    // SOLVED pose rather than stored beside it. Two properties follow, and the
    // part window depends on both: the rotation keeps its opinion (a shift says
    // nothing about which way a part faces), and a part added to a shifted part
    // hangs off where the shifted part went.
    {
        // root -> kid (stack, turned 90 deg) -> grand; any of the three may carry
        // one (the root's has nothing to move along, which is pinned below)
        auto tree = [&](const char *path, const char *kidShift,
                        const char *grandShift, const char *rootShift = nullptr) {
            std::ofstream f(path);
            f << R"JSON({"name":"shift","parts":[{"part":"capsule","id":"root")JSON";
            if(rootShift) f << ",\"shift\":" << rootShift;
            f << R"JSON(},
                {"part":"tank_r1.5h3","id":"kid","parent":"root","attach":"down",
                 "parentNode":"top","childNode":"bottom","angle":90)JSON";
            if(kidShift) f << ",\"shift\":" << kidShift;
            f << R"JSON(},
                {"part":"tank_r1.5h3","id":"grand","parent":"kid","attach":"down",
                 "parentNode":"top","childNode":"bottom")JSON";
            if(grandShift) f << ",\"shift\":" << grandShift;
            f << "}]}";
            f.close();
            return BuildShip::fromShipDef(load_ship_def(path, cat));
        };
        const glm::dvec3 d(1.5, 0.0, -2.0);
        BuildShip plain = tree("/tmp/test_shipload_shift_a.json", nullptr, nullptr);
        BuildShip kid = tree("/tmp/test_shipload_shift_b.json", "[1.5,0.0,-2.0]", nullptr);
        CHECK(vnear(kid.parts[1].localPos - plain.parts[1].localPos, d));
        // the load-bearing one: the grandchild hangs off the MOVED kid, so it
        // travels by the same vector instead of staying at the original attach
        CHECK(vnear(kid.parts[2].localPos - plain.parts[2].localPos, d));
        CHECK(mnear(kid.parts[1].localRot, plain.parts[1].localRot));
        CHECK(mnear(kid.parts[2].localRot, plain.parts[2].localRot));
        // The frame is the parent's, not the world's: the kid is turned 90 deg,
        // so the same authored numbers land sideways on the grandchild.
        BuildShip grand = tree("/tmp/test_shipload_shift_c.json", nullptr, "[1.5,0.0,-2.0]");
        const glm::dvec3 turned = plain.parts[1].localRot * d;
        CHECK(vnear(grand.parts[2].localPos - plain.parts[2].localPos, turned));
        CHECK(!vnear(turned, d));   // the pin above means something
        // The root has no edge to solve along -- recomputePoses pins it at the
        // origin and the part window hides its placement block for that reason --
        // so a "shift" authored there must be inert, for the whole tree and not
        // just for the root itself. The old version of this check read the root's
        // own pose, which stays put whatever the file says, and proved nothing.
        BuildShip rooted = tree("/tmp/test_shipload_shift_d.json", nullptr, nullptr,
                                "[1.5,0.0,-2.0]");
        CHECK(rooted.parts.size() == plain.parts.size());
        for(size_t i = 0; i < plain.parts.size(); i++) {
            CHECK(vnear(rooted.parts[i].localPos, plain.parts[i].localPos));
            CHECK(mnear(rooted.parts[i].localRot, plain.parts[i].localRot));
        }
        std::remove("/tmp/test_shipload_shift_a.json");
        std::remove("/tmp/test_shipload_shift_b.json");
        std::remove("/tmp/test_shipload_shift_c.json");
        std::remove("/tmp/test_shipload_shift_d.json");
        // A non-finite displacement never reaches the solver. The JSON parser is
        // what refuses an overflowing literal (it errors before parse_vec3 sees
        // the value), so this pins the OUTCOME -- a def cannot smuggle an
        // infinite pose into the physics world -- rather than the loader's
        // isfinite backstop, which sits behind it the same way "angle"'s does.
        {
            const char *bad = "/tmp/test_shipload_shift_bad.json";
            std::ofstream f(bad);
            f << R"JSON({"name":"bad","parts":[{"part":"capsule","id":"root"},
                {"part":"tank_r1.5h3","id":"kid","parent":"root","attach":"down",
                 "parentNode":"top","childNode":"bottom","shift":[1e400,0.0,0.0]}]})JSON";
            f.close();
            CHECK(expect_throw_saying([&] { load_ship_def(bad, cat); }, "number overflow"));
            std::remove(bad);
        }
        // save_ship_def keeps the displacement, and writes nothing when there is
        // none: the shipped defs stay byte for byte.
        {
            const char *rt = "/tmp/test_shipload_shift_rt.json";
            CHECK(save_ship_def(kid, rt));
            BuildShip back = BuildShip::fromShipDef(load_ship_def(rt, cat));
            CHECK(back.parts.size() == kid.parts.size());
            for(size_t i = 0; i < kid.parts.size(); i++) {
                CHECK(back.parts[i].id == kid.parts[i].id);
                CHECK(vnear(back.parts[i].localPos, kid.parts[i].localPos));
                CHECK(mnear(back.parts[i].localRot, kid.parts[i].localRot));
            }
            std::ifstream in(rt);
            std::stringstream ss;
            ss << in.rdbuf();
            CHECK(ss.str().find("\"shift\":") != std::string::npos);
            std::remove(rt);
            const char *rt0 = "/tmp/test_shipload_shift_rt0.json";
            CHECK(save_ship_def(plain, rt0));
            std::ifstream in0(rt0);
            std::stringstream ss0;
            ss0 << in0.rdbuf();
            CHECK(ss0.str().find("\"shift\":") == std::string::npos);
            std::remove(rt0);
        }
        // The editor shape: the part window writes shift (or the gap) and
        // re-solves. Everything built on the moved part travels with it and
        // everything else stays exactly put -- checked for both halves against
        // the real tanker tree, where the moved part has children AND siblings.
        auto moves_with = [&](const char *ship, double gap, const glm::dvec3 *off) {
            BuildShip ed = BuildShip::fromShipDef(load_ship_def(ship, cat));
            std::vector<glm::dvec3> before;
            std::vector<glm::dmat3> beforeRot;
            for(const BuildPart &p : ed.parts) {
                before.push_back(p.localPos);
                beforeRot.push_back(p.localRot);
            }
            if(off) ed.parts[1].shift = *off;
            if(gap != 0.0) ed.parts[1].offset = gap;
            ed.recomputePoses();
            const glm::dvec3 delta = ed.parts[1].localPos - before[1];
            CHECK(glm::length(delta) > 0.1);
            size_t moved = 0;
            for(size_t i = 0; i < ed.parts.size(); i++) {
                bool under = (i == 1);
                for(int p = ed.parts[i].parent; p >= 0 && !under;
                    p = ed.parts[(size_t)p].parent)
                    under = (p == 1);
                CHECK(vnear(ed.parts[i].localPos - before[i],
                            under ? delta : glm::dvec3(0.0)));
                CHECK(mnear(ed.parts[i].localRot, beforeRot[i]));   // nothing turned
                if(under) moved++;
            }
            return moved;
        };
        const glm::dvec3 floated(0.7, -1.25, 0.4);
        CHECK(moves_with("res/ships/tanker.json", 0.0, &floated) >= 2);
        CHECK(moves_with("res/ships/tanker.json", 2.0, nullptr) >= 2);
    }
    /* The part window's reset goes back to what the DESIGN said, and the baseline
       it compares against lives on the BuildPart (authoredOffset/authoredShift),
       not on the card -- re-picking the part is how the card is reached. Pinning
       that here is what makes the e2e's reset case mean something: without an
       authored gap in play, "back to the baseline" and "back to zero" are the same
       assertion, and no scripted click can tell them apart. */
    {
        const char *ab = "/tmp/test_shipload_authored.json";
        {
            std::ofstream f(ab);
            f << R"JSON({"name":"authored","parts":[{"part":"capsule","id":"root"},
                {"part":"tank_r1.5h3","id":"kid","parent":"root","attach":"down",
                 "parentNode":"top","childNode":"bottom","offset":0.25,
                 "shift":[1.5,0.0,-2.0]}]})JSON";
            f.close();
        }
        BuildShip ed = BuildShip::fromShipDef(load_ship_def(ab, cat));
        CHECK(ed.parts.size() == 2);
        CHECK(std::abs(ed.parts[1].offset - 0.25) < 1e-9);
        CHECK(vnear(ed.parts[1].shift, glm::dvec3(1.5, 0.0, -2.0)));
        CHECK(std::abs(ed.parts[1].authoredOffset - 0.25) < 1e-9);
        CHECK(vnear(ed.parts[1].authoredShift, glm::dvec3(1.5, 0.0, -2.0)));
        /* The buttons nudge; the baseline they can be reset back to does not move.
           The card does exactly this: write the field, recompute, print. */
        ed.parts[1].offset = 0.75;
        ed.parts[1].shift = glm::dvec3(0.0, 0.50, 0.0);
        ed.recomputePoses();
        CHECK(std::abs(ed.parts[1].authoredOffset - 0.25) < 1e-9);
        CHECK(vnear(ed.parts[1].authoredShift, glm::dvec3(1.5, 0.0, -2.0)));
        // A save writes the CURRENT placement, not the baseline, so reloading a
        // design re-bases it -- the scope the field comment promises.
        CHECK(save_ship_def(ed, ab));
        BuildShip again = BuildShip::fromShipDef(load_ship_def(ab, cat));
        CHECK(std::abs(again.parts[1].offset - 0.75) < 1e-9);
        CHECK(vnear(again.parts[1].authoredShift, glm::dvec3(0.0, 0.50, 0.0)));
        /* ShipPart::shift promises both halves for a ROOT: inert, and still written
           back. The inert half is pinned above (the whole tree equals the unshifted
           one); this is the save half -- the number survives, and nothing moves. */
        again.parts[0].shift = glm::dvec3(3.0, 0.0, 0.0);
        CHECK(save_ship_def(again, ab));
        ShipDef back = load_ship_def(ab, cat);
        CHECK(vnear(back.parts[0].shift, glm::dvec3(3.0, 0.0, 0.0)));
        BuildShip rt = BuildShip::fromShipDef(back);
        CHECK(vnear(rt.parts[0].localPos, again.parts[0].localPos));
        CHECK(vnear(rt.parts[1].localPos, again.parts[1].localPos));
        std::remove(ab);
    }
    // an occupied stack port refuses new attachments (the editor rule);
    // surface edges never occupy a stack port
    {
        ShipDef tk2 = load_ship_def("res/ships/tanker.json", cat);
        BuildShip bs = BuildShip::fromShipDef(tk2);
        // the real tanker: the capsule->tank stack edge consumes BOTH mated
        // nodes (the parent's port and the child's)
        const BuildPart &c1 = bs.parts[1];
        CHECK(c1.attach == AttachMode::Down);
        CHECK(bs.nodeOccupied(c1.parent, c1.parentNode));
        CHECK(bs.nodeOccupied(1, c1.childNode));
        // hand-built mini tree: deterministic occupancy as children are added
        BuildShip mini;
        BuildPart root; root.def = bs.parts[0].def; root.id = "root";
        mini.parts.push_back(root);
        CHECK(root.def->findNode("top") != nullptr);
        CHECK(!mini.nodeOccupied(0, "top"));
        BuildPart kid; kid.def = bs.parts[1].def; kid.id = "kid";
        kid.parent = 0; kid.attach = AttachMode::Down;
        kid.parentNode = "top"; kid.childNode = "bottom";
        mini.parts.push_back(kid);
        CHECK(mini.nodeOccupied(0, "top"));
        CHECK(mini.nodeOccupied(1, "bottom"));   // child side consumed too
        CHECK(!mini.nodeOccupied(0, "bottom"));
        CHECK(!mini.nodeOccupied(1, "top"));     // kid's far port stays free
        BuildPart pod; pod.def = bs.parts[3].def; pod.id = "pod";
        pod.parent = 0; pod.attach = AttachMode::Surface;
        pod.childNode = pod.def->findSurfaceNode()->id;
        mini.parts.push_back(pod);
        CHECK(mini.nodeOccupied(0, "top"));       // unchanged by the surface child
        CHECK(!mini.nodeOccupied(0, "bottom"));
        CHECK(!mini.nodeOccupied(2, "top"));      // surface-attached pod's
        CHECK(!mini.nodeOccupied(2, "bottom"));   // stack ports stay free
        /* A stack child ON the surface pod. The pod itself arrived by a surface edge
           and consumes nothing, yet its own top port is taken by this child -- and
           that bit can only come from fillNodeTaken's parent half. Without this
           shape nothing here exercises that half, and a "surface parts cannot be
           stack parents" shortcut would pass every other case in this file: a sweep
           of the shipped ships puts 21 of 346 taken bits on surface-attached parts,
           because radial symmetry clones always land as surface edges and then carry
           stack children of their own. */
        BuildPart under; under.def = bs.parts[1].def; under.id = "under";
        under.parent = 2; under.attach = AttachMode::Down;
        under.parentNode = "top"; under.childNode = "bottom";
        mini.parts.push_back(under);
        CHECK(mini.nodeOccupied(2, "top"));       // taken by "under"
        CHECK(!mini.nodeOccupied(2, "bottom"));   // its own edge consumed nothing
        /* #542: the fast path replaces nodeOccupied at both VAB call sites, so the
           two must answer identically for every port a caller can ask about --
           including the surface parts, whose own stack ports stay free and which
           never consume their parent's port. The vector is the CALLER's, reused
           between builds the way VabState::buildNodeTaken is reused between frames:
           a fill that only resizes would hand back the previous ship's bits. */
        auto maskAgrees = [](const BuildShip &sh, std::vector<uint64_t> &m) {
            sh.fillNodeTaken(m);
            CHECK(m.size() == sh.parts.size());
            for(size_t i = 0; i < sh.parts.size(); i++) {
                if(sh.parts[i].def == nullptr) { continue; }
                CHECK(sh.parts[i].def->nodes.size() <= 64);
                for(size_t k = 0; k < sh.parts[i].def->nodes.size(); k++) {
                    const bool bit = (bool)((m[i] >> k) & 1ull);
                    CHECK(bit == sh.nodeOccupied((int)i, sh.parts[i].def->nodes[k].id));
                }
            }
        };
        std::vector<uint64_t> scratch;
        maskAgrees(bs, scratch);      // the real tanker: stack edge + surface child
        maskAgrees(mini, scratch);    // hand-built, so occupancy is known by construction
        maskAgrees(bs, scratch);      // same vector, other direction: order must not matter
        /* And shrinking the build must free the port the removed edge consumed. A
           stale bit hides a free port forever, and since both VAB readers share this
           vector they would agree on the wrong answer: no dot, and the old code would
           have let the player stack there. */
        mini.parts.pop_back();        // "under" goes away
        maskAgrees(mini, scratch);
        size_t podTop = 0;
        for(size_t k = 0; k < mini.parts[2].def->nodes.size(); k++) {
            if(mini.parts[2].def->nodes[k].id == "top") { podTop = k; }
        }
        CHECK(!mini.nodeOccupied(2, "top"));
        CHECK((scratch[2] & (1ull << podTop)) == 0);
    }
    // --- VAB tree ops: removePart / rotatePart ------------------------------
    {
        ShipDef tk2 = load_ship_def("res/ships/tanker.json", cat);
        BuildShip bs = BuildShip::fromShipDef(tk2);
        // the tanker's tank (parts[1]) carries the engine + all four side
        // pods: deleting it takes the whole subtree, leaving the capsule
        CHECK(bs.parts.size() == 7);
        CHECK(bs.removePart(1));
        CHECK(bs.parts.size() == 1);
        CHECK(bs.parts[0].parent == -1);
        CHECK(!bs.removePart(0));       // the root refuses
        CHECK(!bs.removePart(5));       // out of range refuses
        CHECK(bs.parts.size() == 1);
    }
    {
        // remap: root + kid + grandkid + kid2; deleting kid takes grandkid,
        // kid2 survives with its parent remapped and its pose re-solved
        ShipDef tk2 = load_ship_def("res/ships/tanker.json", cat);
        BuildShip full = BuildShip::fromShipDef(tk2);
        BuildShip mini;
        for(int i = 0; i < 4; i++) {
            BuildPart bp;
            bp.def = full.parts[(size_t)(i == 2 ? 1 : (i == 3 ? 0 : i))].def;
            bp.id = "p" + std::to_string(i);
            bp.parent = (i == 0) ? -1 : (i == 2 ? 1 : 0);
            bp.attach = AttachMode::Down;
            bp.parentNode = (i == 0) ? "" : "bottom";
            bp.childNode = (i == 0) ? "" : "top";
            mini.parts.push_back(bp);
        }
        mini.recomputePoses();
        const glm::dvec3 kid2Pos = mini.parts[3].localPos;
        CHECK(mini.removePart(1));
        CHECK(mini.parts.size() == 2);
        CHECK(mini.parts[1].id == "p3");
        CHECK(mini.parts[1].parent == 0);
        CHECK(vnear(mini.parts[1].localPos, kid2Pos));   // pose unchanged
    }
    {
        // rotatePart: a stack child's angle and a surface child's roll change
        // and the poses re-solve; the root is a no-op
        ShipDef tk2 = load_ship_def("res/ships/tanker.json", cat);
        BuildShip bs = BuildShip::fromShipDef(tk2);
        const glm::dmat3 rootBefore = bs.parts[0].localRot;
        bs.rotatePart(0, 90.0);
        CHECK(mnear(bs.parts[0].localRot, rootBefore));
        const glm::dmat3 kidBefore = bs.parts[1].localRot;
        bs.rotatePart(1, 90.0);
        CHECK(near(bs.parts[1].angle, 90.0));
        CHECK(!mnear(bs.parts[1].localRot, kidBefore));
        const double rollBefore = bs.parts[3].roll;
        bs.rotatePart(3, -45.0);
        CHECK(near(bs.parts[3].roll, rollBefore - 45.0));
        CHECK(bs.parts[3].attach == AttachMode::Surface);
    }
    // --- detachSubtree / graftTree (the subassembly model ops) ---------------
    /* The stashed root's placement fields go with the edge it no longer has. They
       are inert today -- the solve pins a root at the origin and graftTree plants
       from the CALLER's root, never this one -- so this pin exists to keep them
       from surviving as a number that disagrees with the next reader (#1047). */
    {
        ShipDef tk2 = load_ship_def("res/ships/tanker.json", cat);
        BuildShip bs = BuildShip::fromShipDef(tk2);
        bs.parts[1].offset = 0.4;
        bs.parts[1].shift = glm::dvec3(0.25, -0.5, 1.0);
        bs.parts[2].shift = glm::dvec3(0.0, 0.75, 0.0);   // a descendant keeps its own
        BuildShip sub = bs.detachSubtree(1);
        CHECK(sub.parts.size() == 6);
        CHECK(sub.parts[0].parent == -1);
        CHECK(std::abs(sub.parts[0].offset) < 1e-12);
        CHECK(vnear(sub.parts[0].shift, glm::dvec3(0)));
        CHECK(std::abs(sub.parts[0].authoredOffset) < 1e-12);
        CHECK(vnear(sub.parts[0].authoredShift, glm::dvec3(0)));
        size_t eng = (size_t)-1;
        for(size_t i = 0; i < sub.parts.size(); i++)
            if(sub.parts[i].id == "engine_1") eng = i;
        CHECK(eng != (size_t)-1);
        CHECK(vnear(sub.parts[eng].shift, glm::dvec3(0.0, 0.75, 0.0)));
    }
    {
        // tanker: detaching the tank subtree and grafting it back with the
        // SAME edge reproduces the original ship exactly (ids, order, poses)
        ShipDef tk2 = load_ship_def("res/ships/tanker.json", cat);
        BuildShip bs = BuildShip::fromShipDef(tk2);
        CHECK(bs.detachSubtree(0).parts.empty());       // the root refuses
        std::vector<glm::dvec3> pos0;
        std::vector<glm::dmat3> rot0;
        std::vector<std::string> ids0;
        for(size_t i = 0; i < bs.parts.size(); i++) {
            pos0.push_back(bs.parts[i].localPos);
            rot0.push_back(bs.parts[i].localRot);
            ids0.push_back(bs.parts[i].id);
        }
        const BuildPart edge0 = bs.parts[1];   // the tank's original edge
        const glm::dvec3 tankPos = bs.parts[1].localPos;
        const glm::dmat3 tankRot = bs.parts[1].localRot;
        BuildShip sub = bs.detachSubtree(1);
        CHECK(bs.parts.size() == 1);
        CHECK(sub.parts.size() == 6);
        CHECK(sub.parts[0].id == "tank_r1.5h3_1");
        CHECK(sub.parts[0].parent == -1);
        CHECK(sub.parts[0].parentNode.empty());   // the edge was cleared
        CHECK(vnear(sub.parts[0].localPos, glm::dvec3(0)));
        CHECK(mnear(sub.parts[0].localRot, glm::dmat3(1.0)));
        // the relative shape survives: the engine's sub-frame pose is its
        // old S pose seen from the tank's frame
        {
            const glm::dmat3 invR = glm::transpose(tankRot);
            bool found = false;
            for(size_t i = 0; i < sub.parts.size(); i++) {
                if(sub.parts[i].id != "engine_1") { continue; }
                found = true;
                CHECK(vnear(sub.parts[i].localPos, invR * (pos0[2] - tankPos)));
                CHECK(mnear(sub.parts[i].localRot, invR * rot0[2]));
            }
            CHECK(found);
        }
        BuildPart rootT = edge0;
        rootT.id = sub.parts[0].id;
        CHECK(bs.graftTree(sub, rootT) == 1);
        CHECK(bs.parts.size() == 7);
        for(size_t i = 0; i < bs.parts.size(); i++) {
            CHECK(bs.parts[i].id == ids0[i]);
            CHECK(vnear(bs.parts[i].localPos, pos0[i]));
            CHECK(mnear(bs.parts[i].localRot, rot0[i]));
        }
        // copy-paste: grafting again uniquifies the ids (the assembly is
        // NOT consumed by placing)
        CHECK(bs.graftTree(sub, rootT) == 7);
        CHECK(bs.parts.size() == 13);
        CHECK(bs.parts[7].id == "tank_r1.5h3_1_2");
        CHECK(bs.parts[8].id == "engine_1_2");
        bool unique = true;
        for(size_t i = 0; i < bs.parts.size(); i++) {
            for(size_t j = i + 1; j < bs.parts.size(); j++) {
                if(bs.parts[i].id == bs.parts[j].id) { unique = false; }
            }
        }
        CHECK(unique);
    }
    {
        // a single surface part: detach + graft with its original contact
        // lands it back at the same pose (appended at the tail this time)
        ShipDef tk2 = load_ship_def("res/ships/tanker.json", cat);
        BuildShip bs = BuildShip::fromShipDef(tk2);
        const BuildPart edgeP = bs.parts[3];
        const glm::dvec3 podPos = bs.parts[3].localPos;
        const glm::dmat3 podRot = bs.parts[3].localRot;
        BuildShip sub = bs.detachSubtree(3);
        CHECK(sub.parts.size() == 1);
        CHECK(bs.parts.size() == 6);
        BuildPart rootT = edgeP;
        rootT.id = sub.parts[0].id;
        bs.graftTree(sub, rootT);
        CHECK(bs.parts.size() == 7);
        CHECK(bs.parts[6].id == edgeP.id);
        CHECK(vnear(bs.parts[6].localPos, podPos));
        CHECK(mnear(bs.parts[6].localRot, podRot));
    }
    {
        // heavy_two: interior links MOVE with the assembly, crossing links
        // DROP, the controller follows its part, and the graft restores the
        // exact ship (links included)
        ShipDef h2 = load_ship_def("res/ships/heavy_two.json", cat);
        BuildShip bs = BuildShip::fromShipDef(h2);
        CHECK(bs.fuelLinks.size() == 2);
        std::vector<glm::dvec3> pos0;
        std::vector<glm::dmat3> rot0;
        std::vector<std::string> ids0;
        for(size_t i = 0; i < bs.parts.size(); i++) {
            pos0.push_back(bs.parts[i].localPos);
            rot0.push_back(bs.parts[i].localRot);
            ids0.push_back(bs.parts[i].id);
        }
        int t2 = -1, rt = -1;
        for(size_t i = 0; i < bs.parts.size(); i++) {
            if(bs.parts[i].id == "central_tank2") { t2 = (int)i; }
            if(bs.parts[i].id == "rtank12") { rt = (int)i; }
        }
        CHECK(t2 > 0 && rt > 0);
        const BuildPart edgeT2 = bs.parts[(size_t)t2];
        BuildShip sub = bs.detachSubtree(t2);
        CHECK(sub.parts.size() == 11);
        CHECK(bs.parts.size() == 12);
        CHECK(bs.fuelLinks.empty());            // both asparagus links moved
        CHECK(sub.fuelLinks.size() == 2);
        CHECK(bs.controllerId == "capsule_1");  // the controller stayed
        CHECK(sub.controllerId.empty());
        // a crossing link drops from BOTH trees
        BuildShip b2 = BuildShip::fromShipDef(h2);
        BuildShip s2 = b2.detachSubtree(rt);
        CHECK(s2.parts.size() == 2);            // rtank12 + rengine1
        CHECK(s2.fuelLinks.empty());
        CHECK(b2.fuelLinks.size() == 1);
        CHECK(b2.fuelLinks[0].id == "asparagus2");
        // the controller follows its part into the assembly
        BuildShip b3 = BuildShip::fromShipDef(h2);
        b3.controllerId = "central_tank2";
        BuildShip s3 = b3.detachSubtree(t2);
        CHECK(b3.controllerId.empty());
        CHECK(s3.controllerId == "central_tank2");
        // graft back with the original edge: the exact original ship
        BuildPart rootT = edgeT2;
        rootT.id = sub.parts[0].id;
        CHECK(bs.graftTree(sub, rootT) == (size_t)t2);
        CHECK(bs.parts.size() == 23);
        CHECK(bs.fuelLinks.size() == 2);
        for(size_t i = 0; i < bs.parts.size(); i++) {
            CHECK(bs.parts[i].id == ids0[i]);
            CHECK(vnear(bs.parts[i].localPos, pos0[i]));
            CHECK(mnear(bs.parts[i].localRot, rot0[i]));
        }
        for(size_t i = 0; i < bs.fuelLinks.size(); i++) {
            bool haveFrom = false, haveTo = false;
            for(size_t k = 0; k < bs.parts.size(); k++) {
                if(bs.parts[k].id == bs.fuelLinks[i].from) { haveFrom = true; }
                if(bs.parts[k].id == bs.fuelLinks[i].to)   { haveTo = true; }
            }
            CHECK(haveFrom);
            CHECK(haveTo);
        }
    }
    // --- partitionFuelGroups: the ONE flood all three callers share (#292).
    //     Pinned at the flood: group numbering (the fuel log keys by it), walls
    //     join no group, a wall-junction SPLITS rather than merges its children.
    {
        // capsule | decoupler | tank | (two tanks under that tank)
        const std::vector<int> parent = { -1, 0, 1, 2, 2 };
        std::vector<bool> wall = { false, true, false, false, false };
        std::vector<int> group;
        CHECK(partitionFuelGroups(parent, wall, group) == 2);
        CHECK(group[0] == 0);                        // the capsule's group first
        CHECK(group[1] == -1);                       // the wall joins nothing
        CHECK(group[2] == 1 && group[3] == 1 && group[4] == 1);
        // the tank itself walled (a dropped stage in the staging snapshot): the
        // two tanks below it are NO LONGER one group
        wall[2] = true;
        CHECK(partitionFuelGroups(parent, wall, group) == 3);
        CHECK(group[2] == -1);
        CHECK(group[3] == 1 && group[4] == 2);
        // an empty tree writes nothing
        std::vector<int> none;
        CHECK(partitionFuelGroups(std::vector<int>(), std::vector<bool>(), none) == 0);
        CHECK(none.empty());
        // The adjacency is scratch the function keeps between calls (#963), so the
        // answer must not depend on the PREVIOUS call: a different tree has to
        // inherit nothing from the one before it. The flood stack drains itself, so
        // no input can pin its clear -- that one is defensive.
        {
            std::vector<int> g;
            const std::vector<int> hub = { -1, 0, 0 };            // 0 joins 1 and 2
            const std::vector<bool> open = { false, false, false };
            CHECK(partitionFuelGroups(hub, open, g) == 1);
            // Same part count, walled in the middle: part 2 hangs off the wall, so
            // nothing may join it to 0. Leftover adjacency from the hub would flood
            // 0 -> 2 and give one group.
            const std::vector<int> chain = { -1, 0, 1 };
            const std::vector<bool> midWall = { false, true, false };
            CHECK(partitionFuelGroups(chain, midWall, g) == 2);
            CHECK(g[0] == 0 && g[1] == -1 && g[2] == 1);
            // ... and a smaller tree must carry this tree's answers, not the rows
            // it no longer has.
            const std::vector<int> two = { -1, 0 };
            const std::vector<bool> twoOpen = { false, false };
            CHECK(partitionFuelGroups(two, twoOpen, g) == 1);
            CHECK(g.size() == 2);                       // sized to THIS tree
            CHECK(g[0] == 0 && g[1] == 0);              // not the chain's {0, -1}
        }
    }
    // --- fuelLinkLoop: the authoring-time twin of build_ship's cycle check
    //     (#291). The drain model needs a DAG; build_ship throws on a loop, but
    //     that is at launch, where the player cannot undo it. The VAB asks here
    //     -- over fuel GROUPS, so it must agree with what build_ship would
    //     throw on: same verdict, one click earlier.
    {
        ShipDef h2 = load_ship_def("res/ships/heavy_two.json", cat);
        BuildShip bs = BuildShip::fromShipDef(h2);
        const PartDef *fl = cat.find("fuel_link");
        CHECK(fl != nullptr);
        // the shipped asparagus links are a DAG: both boosters feed the core
        CHECK(bs.fuelLinkLoop().empty());
        // the reverse of an existing link closes a loop
        const BuildShip::FuelLink back{fl, "x1", "central_engine2", "rtank12"};
        CHECK(!bs.fuelLinkLoop(&back).empty());
        // ... and it is named by the links that close it, so the toast can point
        // at the pair. Which hop comes FIRST follows the group numbering, i.e.
        // the part order in the file, so pin membership here and the exact chain
        // on the hand-built ring below.
        const std::string named = bs.fuelLinkLoop(&back);
        CHECK(named.find("central_engine2->rtank12") != std::string::npos);
        CHECK(named.find("rtank12->central_engine2") != std::string::npos);
        // a fresh group-to-group link that nothing feeds back: still a DAG
        const BuildShip::FuelLink fwd{fl, "x2", "rtank21", "central_engine1"};
        CHECK(bs.fuelLinkLoop(&fwd).empty());
        // inside ONE group adds no edge: that group already shares its fuel, so
        // a loop through it is not a loop (build_ship skips these too)
        const BuildShip::FuelLink same{fl, "x3", "central_tank2", "central_tank3"};
        CHECK(bs.fuelLinkLoop(&same).empty());
        // an endpoint on a fuel barrier joins no group, so it drains nothing
        // across: no edge, no loop
        const BuildShip::FuelLink wall{fl, "x4", "decupler_r1", "rtank12"};
        CHECK(bs.fuelLinkLoop(&wall).empty());
        // an unknown id is build_ship's "references unknown part" error, which
        // it reports itself -- not something to call a loop here
        const BuildShip::FuelLink ghost{fl, "x5", "nope_9", "rtank12"};
        CHECK(bs.fuelLinkLoop(&ghost).empty());
        // A design that ALREADY loops is reported with no probe at all: that is
        // how vabLinkClick tells "you just closed this" from "it came in with
        // it", instead of blaming the player for a link they did not make.
        bs.fuelLinks.push_back(BuildShip::FuelLink{fl, "x6", "central_engine2", "rtank12"});
        CHECK(!bs.fuelLinkLoop().empty());
        // an empty build (the --vab-empty state): no groups, no loop
        BuildShip nothing;
        CHECK(nothing.fuelLinkLoop().empty());
        CHECK(nothing.fuelLinkLoop(&back).empty());
    }
    // A three-group ring (tank | decoupler | tank | decoupler | tank): two links
    // are a chain, the third closes a loop that no PAIR of links is guilty of.
    // Only the group graph sees it, which is why the check is not "is the
    // reverse link already there".
    {
        const PartDef *tank = cat.find("fuel_tank");
        const PartDef *dec = cat.find("decoupler_r1");
        const PartDef *fl = cat.find("fuel_link");
        CHECK(tank != nullptr && fl != nullptr);
        CHECK(dec != nullptr && dec->fuel_barrier);
        BuildPart a;  a.def = tank; a.id = "a"; a.parent = -1;
        BuildPart d1; d1.def = dec; d1.id = "d1"; d1.parent = 0;
        BuildPart b;  b.def = tank; b.id = "b"; b.parent = 1;
        BuildPart d2; d2.def = dec; d2.id = "d2"; d2.parent = 2;
        BuildPart c;  c.def = tank; c.id = "c"; c.parent = 3;
        BuildShip ring;
        ring.parts = {a, d1, b, d2, c};
        ring.fuelLinks.push_back(BuildShip::FuelLink{fl, "l1", "a", "b"});
        ring.fuelLinks.push_back(BuildShip::FuelLink{fl, "l2", "b", "c"});
        CHECK(ring.fuelLinkLoop().empty());   // a chain drains fine
        const BuildShip::FuelLink close{fl, "l3", "c", "a"};
        CHECK(ring.fuelLinkLoop(&close) == "a->b, b->c, c->a");
    }
    // --- grafting a subassembly as the ROOT of an empty build: the VAB's
    //     "build a ship from nothing" with an armed subassembly. The grafted
    //     root (parent -1) anchors at the S origin and the assembly's relative
    //     shape is preserved (e2e 56 pins the single-part root; this pins the
    //     subassembly root at the model level)
    {
        ShipDef tk3 = load_ship_def("res/ships/tanker.json", cat);
        BuildShip bs3 = BuildShip::fromShipDef(tk3);
        BuildShip sub3 = bs3.detachSubtree(1);   // the tank subtree
        CHECK(sub3.parts.size() == 6);
        CHECK(sub3.parts[0].parent == -1);
        // the root edge the VAB stores for a subassembly-as-root
        BuildPart root3;
        root3.def = sub3.parts[0].def;
        root3.id = sub3.parts[0].id;
        root3.parent = -1;                        // the ROOT of the new build
        root3.attach = AttachMode::Down;
        BuildShip empty;                          // the --vab-empty state
        const size_t ri = empty.graftTree(sub3, root3);
        CHECK(ri == 0);                           // the root lands at index 0
        CHECK(empty.parts.size() == 6);
        CHECK(empty.parts[0].parent == -1);
        CHECK(vnear(empty.parts[0].localPos, glm::dvec3(0)));    // S origin
        CHECK(mnear(empty.parts[0].localRot, glm::dmat3(1.0)));
        // the relative shape survives: a descendant's S-frame pose equals its
        // pose in the sub tree (both re-solved off the identity root)
        CHECK(vnear(empty.parts[2].localPos, sub3.parts[2].localPos));
        CHECK(mnear(empty.parts[2].localRot, sub3.parts[2].localRot));
    }
    // --- radialSymmetryClones: symmetric rings about the parent's axis ------
    {
        const PartDef *child = cat.find("tank_r1.5h3");   // the tanker's side pod
        CHECK(child != nullptr);
        const Node *cn = child->findSurfaceNode();
        CHECK(cn != nullptr);
        const double PI = std::acos(-1.0);
        // A) axis-aligned parent, radial contact + roll: each clone is the
        //    primary rotated by k*360/N about the parent's Z, and its stored
        //    edge data re-solves EXACTLY to the stored pose (what the tree's
        //    recomputePoses will do)
        {
            const glm::dvec3 P(0, 0, 3);
            const glm::dmat3 R(1.0);
            const glm::dvec3 pt(1.5, 0, 0.5);
            const glm::dvec3 nl(1, 0, 0);
            const AttachPose primary = attachSurface(P, R, pt, nl, *cn, 25.0, 0.0);
            for(int n = 2; n <= 8; n++) {
                std::vector<SymClone> cl =
                    radialSymmetryClones(P, R, *cn, pt, nl, 25.0, 0.0, n);
                CHECK(cl.size() == (size_t)(n - 1));
                for(int k = 1; k < n; k++) {
                    const SymClone &c = cl[(size_t)k - 1];
                    const double th = 2.0 * PI * (double)k / (double)n;
                    const glm::dmat3 Rz = glm::mat3_cast(
                        glm::angleAxis(th, glm::dvec3(0, 0, 1)));
                    CHECK(vnear(c.pose.childPos, Rz * primary.childPos));
                    CHECK(mnear(c.pose.childRot, Rz * primary.childRot));
                    AttachPose re = attachSurface(P, R, c.edge.point,
                                                  c.edge.normal, *cn,
                                                  c.edge.rollDeg, 0.0);
                    CHECK(vnear(re.childPos, c.pose.childPos));
                    CHECK(mnear(re.childRot, c.pose.childRot));
                }
            }
            CHECK(radialSymmetryClones(P, R, *cn, pt, nl, 25.0, 0.0, 1).empty());
        }
        // B) tilted parent pose + tilted (non-radial) normal: the congruence
        //    is not trivial here (the normal is neither radial nor axial), and
        //    the axis-referenced surface frame is what makes it exact -- the
        //    stored edge data must still re-solve to the stored pose
        {
            const glm::dvec3 P(0, 0, -2);
            const glm::dmat3 R = glm::mat3_cast(
                glm::angleAxis(0.7, glm::normalize(glm::dvec3(1, 2, 3))));
            const glm::dvec3 pt(1.2, 0.3, -0.4);
            const glm::dvec3 nl = glm::normalize(glm::dvec3(0.9, 0.15, 0.4));
            const AttachPose primary = attachSurface(P, R, pt, nl, *cn, 0.0, 0.0);
            const glm::dvec3 axisS = R * glm::dvec3(0, 0, 1);
            const int ns[2] = { 3, 6 };
            for(int ni = 0; ni < 2; ni++) {
                const int n = ns[ni];
                std::vector<SymClone> cl =
                    radialSymmetryClones(P, R, *cn, pt, nl, 0.0, 0.0, n);
                CHECK(cl.size() == (size_t)(n - 1));
                for(int k = 1; k < n; k++) {
                    const SymClone &c = cl[(size_t)k - 1];
                    const double th = 2.0 * PI * (double)k / (double)n;
                    const glm::dmat3 RzS = glm::mat3_cast(
                        glm::angleAxis(th, axisS));
                    const glm::dvec3 wantPos = P + RzS * (primary.childPos - P);
                    const glm::dmat3 wantRot = RzS * primary.childRot;
                    CHECK(vnear(c.pose.childPos, wantPos));
                    CHECK(mnear(c.pose.childRot, wantRot));
                    AttachPose re = attachSurface(P, R, c.edge.point,
                                                  c.edge.normal, *cn,
                                                  c.edge.rollDeg, 0.0);
                    CHECK(vnear(re.childPos, c.pose.childPos));
                    CHECK(mnear(re.childRot, c.pose.childRot));
                }
            }
        }
        // C) a SWEEP, not hand-picked contacts: congruence must hold for the
        //    AXIAL geometries (flat cap, nose tip) where the up-reference falls
        //    to the contact's own radial -- hand-picking misses exactly those.
        {
            const double PI = std::acos(-1.0);
            const glm::dvec3 P(0.5, -2.0, 1.0);
            const glm::dmat3 rots[3] = {
                glm::dmat3(1.0),
                testOrient(),
                glm::mat3_cast(glm::angleAxis(
                    0.7, glm::normalize(glm::dvec3(1.0, 2.0, 3.0)))),
            };
            struct Contact { glm::dvec3 pt; glm::dvec3 nl; };
            const Contact contacts[5] = {
                // radial flank (what the JSON cylinder shorthand writes)
                { glm::dvec3(1.5, 0.0, 0.4), glm::dvec3(1.0, 0.0, 0.0) },
                // tilted cone flank (the capsule)
                { glm::dvec3(0.8, 0.0, 0.6),
                  glm::normalize(glm::dvec3(1.0, 0.0, 0.375)) },
                // dead-on top cap, contact off the axis
                { glm::dvec3(1.1, 0.0, 1.0), glm::dvec3(0.0, 0.0, 1.0) },
                // dead-on bottom cap, contact off the axis
                { glm::dvec3(0.0, 0.6, -1.0), glm::dvec3(0.0, 0.0, -1.0) },
                // a near-axial normal, just off the degeneracy
                { glm::dvec3(0.02, 0.0, 1.0),
                  glm::normalize(glm::dvec3(0.02, 0.0, 1.0)) },
            };
            // a child whose surface node points ALONG its own stack axis: no
            // catalog part does this, but the frame must stay congruent if
            // one ever does (the child-side reference depends only on the
            // node dir, so every clone makes the same choice)
            Node axialSrf;
            axialSrf.id = "srf";
            axialSrf.pos = glm::dvec3(0.0, 0.0, 1.0);
            axialSrf.dir = glm::dvec3(0.0, 0.0, 1.0);
            axialSrf.surface = true;
            const Node *kids[2] = { cn, &axialSrf };
            for(int ri = 0; ri < 3; ri++) {
            for(int ki = 0; ki < 2; ki++) {
            for(int ci = 0; ci < 5; ci++) {
                const glm::dmat3 R = rots[ri];
                const Node *kid = kids[ki];
                const glm::dvec3 pt = contacts[ci].pt, nl = contacts[ci].nl;
                const glm::dvec3 axisS = R * glm::dvec3(0.0, 0.0, 1.0);
                const AttachPose primary = attachSurface(P, R, pt, nl, *kid, 15.0, 0.0);
                for(int n = 2; n <= 6; n++) {
                    std::vector<SymClone> cl =
                        radialSymmetryClones(P, R, *kid, pt, nl, 15.0, 0.0, n);
                    CHECK(cl.size() == (size_t)(n - 1));
                    for(int k = 1; k < n; k++) {
                        const SymClone &c = cl[(size_t)k - 1];
                        const double th = 2.0 * PI * (double)k / (double)n;
                        const glm::dmat3 RzS = glm::mat3_cast(
                            glm::angleAxis(th, axisS));
                        CHECK(vnear(c.pose.childPos, P + RzS * (primary.childPos - P)));
                        CHECK(mnear(c.pose.childRot, RzS * primary.childRot));
                        AttachPose re = attachSurface(P, R, c.edge.point,
                                                      c.edge.normal, *kid,
                                                      c.edge.rollDeg, 0.0);
                        CHECK(vnear(re.childPos, c.pose.childPos));
                        CHECK(mnear(re.childRot, c.pose.childRot));
                        CHECK(near(c.edge.rollDeg, 15.0));   // same roll, no patch
                    }
                }
            }}}
        }
        // D) the one genuinely degenerate ring: a contact ON the axis with an
        //    axial normal. Rotating it about the axis moves nothing, so all
        //    N placements coincide and congruence is meaningless -- what must
        //    hold is that they are identical, and that the node contract does.
        {
            const glm::dvec3 P(0.0, 0.0, 0.0);
            const glm::dmat3 R(1.0);
            const glm::dvec3 pt(0.0, 0.0, 1.0), nl(0.0, 0.0, 1.0);
            const AttachPose primary = attachSurface(P, R, pt, nl, *cn, 0.0, 0.0);
            CHECK(vnear(primary.childPos + primary.childRot * cn->pos, pt));
            CHECK(vnear(primary.childRot * cn->dir, -nl));
            std::vector<SymClone> cl = radialSymmetryClones(P, R, *cn, pt, nl, 0.0, 0.0, 4);
            CHECK(cl.size() == 3);
            for(size_t k = 0; k < cl.size(); k++) {
                CHECK(vnear(cl[k].pose.childPos, primary.childPos));
                CHECK(mnear(cl[k].pose.childRot, primary.childRot));
            }
        }
    }
    // --- placement snapping (snapSurfaceContact / gridStepDeg) ---------------
    {
        const double D2R = std::acos(-1.0) / 180.0;
        // a revolution-surface side contact with a FACET-quantized normal
        // (the normal azimuth leads the hit position by a few degrees, as on
        // the pick hull's flat facets): both land on the POINT's snapped
        // azimuth, the radius and the normal's tilt survive, the height snaps
        glm::dvec3 p(1.5 * std::cos(7.0 * D2R), 1.5 * std::sin(7.0 * D2R), 0.37);
        glm::dvec3 n = glm::normalize(glm::dvec3(std::cos(11.0 * D2R),
                                                 std::sin(11.0 * D2R), 0.35));
        const double nz = n.z;
        snapSurfaceContact(p, n, true, true);
        CHECK(near(glm::degrees(std::atan2(p.y, p.x)), 10.0));
        CHECK(near(std::hypot(p.x, p.y), 1.5));
        CHECK(near(p.z, 0.4));
        CHECK(near(glm::degrees(std::atan2(n.y, n.x)), 10.0));
        CHECK(near(n.z, nz));
        // a non-revolution contact (normal azimuth diverges from the
        // point's): each snaps its OWN azimuth
        p = glm::dvec3(1.2 * std::cos(7.0 * D2R), 1.2 * std::sin(7.0 * D2R), 0.0);
        n = glm::dvec3(std::cos(103.0 * D2R), std::sin(103.0 * D2R), 0.0);
        snapSurfaceContact(p, n, true, true);
        CHECK(near(glm::degrees(std::atan2(p.y, p.x)), 10.0));
        CHECK(near(glm::degrees(std::atan2(n.y, n.x)), 100.0));
        // a cap hit (on the axis): only the height snaps
        p = glm::dvec3(1e-6, 2e-6, 0.62);
        n = glm::dvec3(0, 0, 1);
        snapSurfaceContact(p, n, true, true);
        CHECK(near(p.z, 0.6));
        CHECK(near(glm::degrees(std::atan2(p.y, p.x)),
                   glm::degrees(std::atan2(2e-6, 1e-6))));
        CHECK(near(n.z, 1.0));
        // the toggles are independent
        p = glm::dvec3(1.5 * std::cos(7.0 * D2R), 1.5 * std::sin(7.0 * D2R), 0.37);
        n = glm::dvec3(std::cos(7.0 * D2R), std::sin(7.0 * D2R), 0.0);
        snapSurfaceContact(p, n, true, false);   // distance only
        CHECK(near(p.z, 0.4));
        CHECK(near(glm::degrees(std::atan2(p.y, p.x)), 7.0));
        snapSurfaceContact(p, n, false, true);   // angle only
        CHECK(near(p.z, 0.4));                   // height untouched this time
        CHECK(near(glm::degrees(std::atan2(p.y, p.x)), 10.0));
        // the grids
        CHECK(near(snapAngleDeg(23.0), 20.0));
        CHECK(near(snapAngleDeg(-23.0), -20.0));
        CHECK(near(gridStepDeg(17.0, +1.0), 20.0));
        CHECK(near(gridStepDeg(17.0, -1.0), 10.0));
        CHECK(near(gridStepDeg(20.0, +1.0), 30.0));   // on-grid steps onward
        CHECK(near(gridStepDeg(20.0, -1.0), 10.0));
        CHECK(near(gridStepDeg(-3.0, +1.0), 0.0));
        CHECK(near(gridStepDeg(-3.0, -1.0), -10.0));
    }
    /* Pad attitude (#461) through the editor: a def loaded into a build tree,
       launched and saved again must not drop the request on the way, or the
       airframe stands back on its tail with nothing left to say why. */
    {
        const char *src = "/tmp/test_shipload_att_rt_src.json";
        const char *rt = "/tmp/test_shipload_att_rt_out.json";
        std::ofstream f(src);
        f << "{ \"name\": \"T\", \"attitude\": { \"pitch\": 90, \"yaw\": 30 }, "
             "\"parts\": [ { \"part\": \"capsule\", \"id\": \"c1\" }, "
             "{ \"part\": \"wing\", \"parent\": \"c1\", \"attach\": \"surface\", "
             "\"angle\": 0 } ] }";
        f.close();
        BuildShip bs = BuildShip::fromShipDef(load_ship_def(src, cat));
        CHECK(bs.has_attitude);
        CHECK(near(bs.attitude_pitch, 90.0));
        CHECK(near(bs.attitude_yaw, 30.0));
        ShipDef thru = bs.toShipDef();
        CHECK(thru.has_attitude && near(thru.attitude_pitch, 90.0)
              && near(thru.attitude_yaw, 30.0));
        CHECK(save_ship_def(bs, rt));
        ShipDef rl = load_ship_def(rt, cat);
        CHECK(rl.has_attitude && near(rl.attitude_pitch, 90.0)
              && near(rl.attitude_yaw, 30.0));
        std::remove(src);
        std::remove(rt);
    }
    // And a build that asked for nothing writes nothing: the shipped defs keep
    // the stand-on-the-tail pose byte for byte.
    {
        const char *rt = "/tmp/test_shipload_att_rt_out.json";
        BuildShip bs = BuildShip::fromShipDef(load_ship_def("res/ships/skiff.json", cat));
        CHECK(!bs.has_attitude);
        CHECK(save_ship_def(bs, rt));
        CHECK(!load_ship_def(rt, cat).has_attitude);
        std::remove(rt);
    }
    // --- save_ship_def round trip -------------------------------------------
    {
        const char *rt = "/tmp/test_shipload_rt.json";
        // tanker: poses + ids + controller survive the round trip, including
        // the surface pods (their load-resolved contacts are written as
        // explicit point/normal)
        ShipDef tk2 = load_ship_def("res/ships/tanker.json", cat);
        BuildShip bs = BuildShip::fromShipDef(tk2);
        CHECK(bs.controllerId == "capsule_1");
        CHECK(save_ship_def(bs, rt));
        ShipDef rl = load_ship_def(rt, cat);
        CHECK(rl.name == bs.name);   // the ship's identity survives the round trip
        BuildShip bs2 = BuildShip::fromShipDef(rl);
        CHECK(bs2.parts.size() == bs.parts.size());
        CHECK(bs2.controllerId == bs.controllerId);
        for(size_t i = 0; i < bs.parts.size(); i++) {
            CHECK(bs2.parts[i].id == bs.parts[i].id);
            CHECK(bs2.parts[i].parent == bs.parts[i].parent);
            CHECK(bs2.parts[i].attach == bs.parts[i].attach);
            CHECK(vnear(bs2.parts[i].localPos, bs.parts[i].localPos));
            CHECK(mnear(bs2.parts[i].localRot, bs.parts[i].localRot));
        }
        // heavy_two: fuel links + stages survive; deleting a link endpoint
        // drops just that link
        ShipDef h2 = load_ship_def("res/ships/heavy_two.json", cat);
        BuildShip hb = BuildShip::fromShipDef(h2);
        CHECK(hb.fuelLinks.size() == 2);
        CHECK(save_ship_def(hb, rt));
        BuildShip hb2 = BuildShip::fromShipDef(load_ship_def(rt, cat));
        CHECK(hb2.parts.size() == hb.parts.size());
        CHECK(hb2.fuelLinks.size() == 2);
        CHECK(hb2.controllerId == "capsule_1");
        CHECK(hb2.parts[0].stage == 1);
        for(size_t i = 0; i < hb.parts.size(); i++) {
            CHECK(hb2.parts[i].id == hb.parts[i].id);
            CHECK(vnear(hb2.parts[i].localPos, hb.parts[i].localPos));
            CHECK(mnear(hb2.parts[i].localRot, hb.parts[i].localRot));
        }
        // toShipDef: the controller resolves to its index, links re-append
        ShipDef back = hb.toShipDef();
        CHECK(back.controller == 0);
        size_t nlink = 0;
        for(size_t i = 0; i < back.parts.size(); i++) {
            if(back.parts[i].isFuelLink()) { nlink++; }
        }
        CHECK(nlink == 2);
        // delete rtank12 (asparagus1's source): that link drops, the other stays
        int victim = -1;
        for(size_t i = 0; i < hb.parts.size(); i++) {
            if(hb.parts[i].id == "rtank12") { victim = (int)i; }
        }
        CHECK(victim > 0);
        CHECK(hb.removePart(victim));
        // the dead link is purged from the TREE immediately (not only at
        // convert/save time), and the survivor stays
        CHECK(hb.fuelLinks.size() == 1);
        CHECK(hb.fuelLinks[0].id == "asparagus2");
        ShipDef trimmed = hb.toShipDef();
        size_t kept = 0;
        for(size_t i = 0; i < trimmed.parts.size(); i++) {
            if(trimmed.parts[i].isFuelLink()) {
                kept++;
                CHECK(trimmed.parts[i].id == "asparagus2");
            }
        }
        CHECK(kept == 1);
        CHECK(save_ship_def(hb, rt));
        BuildShip hb3 = BuildShip::fromShipDef(load_ship_def(rt, cat));
        CHECK(hb3.fuelLinks.size() == 1);
        // empty tree refuses to save
        BuildShip empty;
        CHECK(!save_ship_def(empty, rt));
        std::remove(rt);
    }
    // fuel links are dropped and parent indices remapped (heavy_two has links);
    // construction order means every non-root parent is an earlier part
    {
        ShipDef h2 = load_ship_def("res/ships/heavy_two.json", cat);
        BuildShip bs = BuildShip::fromShipDef(h2);
        size_t nphys = 0;
        for(size_t i = 0; i < h2.parts.size(); i++) {
            if(!h2.parts[i].isFuelLink()) { nphys++; }
        }
        CHECK(bs.parts.size() == nphys);
        CHECK(bs.parts.size() < h2.parts.size());
        for(size_t i = 1; i < bs.parts.size(); i++) {
            CHECK(bs.parts[i].parent >= 0 && (size_t)bs.parts[i].parent < i);
        }
    }

    // --- error paths ---------------------------------------------------------
    CHECK(expect_throw([](){ load_parts_catalog("res/no_such_file.json"); }));
    CHECK(expect_throw([&](){ load_ship_def("res/no_such_file.json", cat); }));

    // unknown part name in a ship def
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"part\": \"warp_drive\" } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_ship_def(bad, cat); }));
        std::remove(bad);
    }

    // duplicate part id
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"x\" }, "
             "{ \"part\": \"engine\", \"id\": \"x\" } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_ship_def(bad, cat); }));
        std::remove(bad);
    }

    // parent must be defined before the child (also rules out cycles)
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"part\": \"capsule\" }, "
             "{ \"part\": \"engine\", \"parent\": \"nope\" } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_ship_def(bad, cat); }));
        std::remove(bad);
    }
    // referencing a part defined LATER is rejected (construction order)
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"part\": \"engine\", \"parent\": \"capsule_1\" }, "
             "{ \"part\": \"capsule\" } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_ship_def(bad, cat); }));
        std::remove(bad);
    }

    /* A fuel link is virtual, so nothing may hang off it. build_ship always
       refused this while BuildShip::fromShipDef re-rooted the part to -1, so
       the editor showed a second root for a design that would not launch (#294).
       Refused at the load boundary now, so both consumers see one answer.
       These match the MESSAGE: a stack-edge child here is also rejected by the
       node rule (a fuel_link def has no nodes), which would let the case pass
       with this check deleted. */
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\" }, "
             " { \"part\": \"fuel_link\", \"id\": \"fl\", \"from\": \"c\", \"to\": \"t\" }, "
             " { \"part\": \"fuel_tank\", \"id\": \"t\", \"parent\": \"fl\" } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_ship_def(bad, cat); },
                                  "parent 'fl' is a fuel link"));
        std::remove(bad);
    }
    // The DEFAULT parent is the previous entry, and real defs interleave link
    // rows among parts (res/ships/heavy_asp.json), so an omitted "parent" after
    // a link row lands on the link. That has to be refused too, not repaired --
    // and said in terms of the key the author forgot to write.
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\" }, "
             " { \"part\": \"fuel_link\", \"id\": \"fl\", \"from\": \"c\", \"to\": \"t\" }, "
             " { \"part\": \"fuel_tank\", \"id\": \"t\" } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_ship_def(bad, cat); },
                                  "no \"parent\", so it defaults to the previous entry 'fl'"));
        std::remove(bad);
    }
    // The mirror case: build_ship throws on a link endpoint that names no
    // physical part, while the staging snapshot and the loop check skip one
    // silently. Same divergence, same boundary.
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\" }, "
             " { \"part\": \"fuel_link\", \"id\": \"fl\", \"from\": \"c\", \"to\": \"ghost\" } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_ship_def(bad, cat); },
                                  "\"to\" 'ghost' is not a part of the ship"));
        std::remove(bad);
    }
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\" }, "
             " { \"part\": \"capsule\", \"id\": \"c2\", \"parent\": \"c\" }, "
             " { \"part\": \"fuel_link\", \"id\": \"fl1\", \"from\": \"c\", \"to\": \"c2\" }, "
             " { \"part\": \"fuel_link\", \"id\": \"fl2\", \"from\": \"fl1\", \"to\": \"c2\" } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_ship_def(bad, cat); },
                                  "\"from\" 'fl1' is itself a fuel link"));
        std::remove(bad);
    }
    // And the controller: build_ship refuses a fuel link as the flown part,
    // while fromShipDef recorded its id and toShipDef dropped it, so the ship
    // silently flew on the DEFAULT controller.
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"controller\": \"fl\", \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\" }, "
             " { \"part\": \"capsule\", \"id\": \"c2\", \"parent\": \"c\" }, "
             " { \"part\": \"fuel_link\", \"id\": \"fl\", \"from\": \"c\", \"to\": \"c2\" } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_ship_def(bad, cat); },
                                  "is a fuel link (a fuel link cannot fly the ship)"));
        std::remove(bad);
    }
    // Positive control: a link row BETWEEN two parts is normal, as long as the
    // part after it names its parent. The tree must still come out one-rooted.
    {
        const char *ok = "/tmp/test_shipload_linkmix.json";
        std::ofstream f(ok);
        f << "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\" }, "
             " { \"part\": \"fuel_link\", \"id\": \"fl\", \"from\": \"c\", \"to\": \"t\" }, "
             " { \"part\": \"fuel_tank\", \"id\": \"t\", \"parent\": \"c\" } ] }";
        f.close();
        bool threw = false;
        try {
            ShipDef d = load_ship_def(ok, cat);
            CHECK(d.parts.size() == 3);
            CHECK(d.parts[1].isFuelLink());
            CHECK(d.parts[2].parent == 0);   // 'c', not the link row at index 1
        } catch(const std::exception &) { threw = true; }
        CHECK(!threw);
        std::remove(ok);
    }

    // a bad attach value
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"part\": \"capsule\" }, "
             "{ \"part\": \"engine\", \"attach\": \"diagonal\" } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_ship_def(bad, cat); }));
        std::remove(bad);
    }

    // negative spacer
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"part\": \"capsule\" }, "
             "{ \"part\": \"engine\", \"offset\": -1.0 } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_ship_def(bad, cat); }));
        std::remove(bad);
    }

    // stage must be >= 1
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"part\": \"capsule\", \"stage\": 0 } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_ship_def(bad, cat); }));
        std::remove(bad);
    }

    /* TRIM (#492): authored on the part instance, and refused where it cannot act.
       The alternative -- loading it and letting the aero pass ignore it -- makes a
       typo on a wing look like the feature being broken. */
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\", \"trim\": 5 } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_ship_def(bad, cat); }, "control surface"));
        std::remove(bad);
    }
    // ...and past the surface's own travel, which the law would only ever clamp.
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\" }, "
             "{ \"part\": \"elevator_r0.8h0.7\", \"id\": \"e\", \"parent\": \"c\", "
             "\"attach\": \"surface\", \"angle\": 0, \"z\": 0.0, \"trim\": 90 } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_ship_def(bad, cat); }, "travel"));
        std::remove(bad);
    }
    // A non-number is refused, and named -- not read as 0, and not left to the
    // json library's message, which does not say which field or which part.
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\", \"trim\": \"up\" } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_ship_def(bad, cat); }, "\"trim\" must be a number"));
        std::remove(bad);
    }
    /* #496: a typo in a NUMBER used to answer with the json library's own complaint
       -- "type must be number, but is string" -- which names no file, no part and no
       field, so the author hunts through the whole file. Both loaders now say the
       part, the field, the file, and what the number is measured in. */
    {
        const char *bad = "/tmp/test_shipload_numfield.json";
        const struct { const char *body; const char *needle; } cases[] = {
            // the ship file: part id, field, unit
            { "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\", "
              "\"angle\": \"up\" } ] }",
              "part 'c' in /tmp/test_shipload_numfield.json: \"angle\" must be a number (deg)" },
            // The needles below quote the whole prefix on purpose. An earlier draft
            // matched only the tail, so a message that had lost the part id or the
            // file -- the very thing this fix is about -- still passed.
            { "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\" }, "
              "{ \"part\": \"elevator_r0.8h0.7\", \"id\": \"e\", \"parent\": \"c\", "
              "\"attach\": \"surface\", \"angle\": 0, \"roll\": \"90\" } ] }",
              "part 'e' in /tmp/test_shipload_numfield.json: \"roll\" must be a number (deg)" },
            { "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\", \"trim\": \"up\" } ] }",
              "part 'c' in /tmp/test_shipload_numfield.json: \"trim\" must be a number (deg)" },
            { "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\", \"stage\": \"2\" } ] }",
              // optInt names the type too, like wantNumber does. Pinned, or the
              // suffix can quietly disappear from the count rules again.
              "part 'c' in /tmp/test_shipload_numfield.json: \"stage\" must be a whole number, got string" },
            { "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\", \"stage\": 1.5 } ] }",
              "part 'c' in /tmp/test_shipload_numfield.json: \"stage\" must be a whole number" },
            /* A count that does not fit an int used to WRAP silently. nlohmann calls
               an UNSIGNED literal an integer, so the old type-only check waved it
               through and the narrowing cast handed back 0 -- measured: the old tree
               loaded "crew_capacity": 4294967296 as NO seats at all, and the wrapped
               number then passed every >= test below it. The int window is now part
               of what optInt accepts, and it is checked before the cast. */
            { "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\", "
              "\"stage\": 4294967297 } ] }",
              "part 'c' in /tmp/test_shipload_numfield.json: \"stage\" is outside the range" },
            // Both ends of the window: 0 and a negative are counts too, and this one
            // is far enough below to reach the window test rather than `>= 1`.
            { "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\", "
              "\"stage\": -3000000000 } ] }",
              "part 'c' in /tmp/test_shipload_numfield.json: \"stage\" is outside the range" },
            /* And a stage number is bounded above (kMaxStage). Not for cost -- #517
               made the staging walk visit the labels the ship carries -- but because a
               label outside the ship's own sequence becomes the top of its staging
               order: the counter starts at the highest stage any part carries
               (vehicle.cpp:1650-1658). */
            { "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\", "
              "\"stage\": 1000000 } ] }",
              "part 'c' in /tmp/test_shipload_numfield.json: \"stage\" must be <= 10000" },
            // A SHIP-level number keeps the wording that form has always had,
            // "<thing> in <file> must be"; it only gained the type it actually got.
            { "{ \"hull_margin\": \"skin\", \"parts\": [ { \"part\": \"capsule\" } ] }",
              "ship: \"hull_margin\" in /tmp/test_shipload_numfield.json must be a number (m), got string" },
        };
        for(size_t k = 0; k < sizeof(cases) / sizeof(cases[0]); k++) {
            std::ofstream f(bad);
            f << cases[k].body;
            f.close();
            CHECK(expect_throw_saying([&](){ load_ship_def(bad, cat); }, cases[k].needle));
            std::remove(bad);
        }
        /* The parts catalog gets the same treatment: it names the part by name, and
           now names the FILE too. The ship loader always did; a catalog is commonly
           split across files, and the #496 review caught the two loaders answering
           the same typo differently. */
        const struct { const char *body; const char *needle; } catcases[] = {
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": \"2t\" } ] }",
              // The type it actually got is in the message ("got string"), because
              // "must be a number" sent people hunting for a quote they had already
              // removed. Pinned here so the suffix cannot silently disappear.
              "parts: x in /tmp/test_shipload_numfield.json: \"mass\" must be a number (kg), got string" },
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"wing\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"lift_area\": \"4\" } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"lift_area\" must be a number (m^2)" },
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"wing\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"radius\": \"wide\" } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"radius\" must be a number (m)" },
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"engine\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"propellant\": { \"jetfuel\": \"lots\" } } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"propellant\" rate for "
              "'jetfuel' must be a number (kg/s)" },
            // A negative flow names WHICH propellant: a flow block holds several and
            // only one of them has the stray minus.
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"engine\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"propellant\": { \"hydrogen\": -2, \"lox\": 1 }, "
              "\"exhaust_velocity\": 3000 } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"propellant\" rate for "
              "'hydrogen' must be >= 0 (kg/s)" },
            /* A tank used to take any number at all, including a negative one: it
               cancelled a neighbour in the total > 0 test below it and then handed the
               flow solver a negative ceiling. */
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"capacity\": { \"hydrogen\": \"full\" } } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"capacity\" for "
              "'hydrogen' must be a number (kg)" },
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"capacity\": { \"hydrogen\": 100, \"water\": -100 } } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"capacity\" for "
              "'water' must be >= 0 (kg)" },
            /* A resource name that does not exist used to print a doubled colon
               ("x: : unknown resource 'gold'"), and the ordering rule -- name before
               number -- only shows up when BOTH are wrong: with a good number, the
               old value-first order reaches the same unknown-resource sentence.
               So the value is broken here too, and the needle must be the resource.
               The hint tail is pinned as well: #334 moved the accepted keys into
               kResources (shipdef.h), so this is the row that says what that column
               holds -- rename one and the loader's hint changes with it, which is
               exactly what should wake someone up. Order is enum order. */
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"capacity\": { \"gold\": \"full\" } } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: unknown resource 'gold' "
              "(expected: hydrogen, lox, ec, oxygen, water, food, hydrazine, jetfuel)" },
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"engine\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"propellant\": { \"loox\": -2 } } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: unknown resource 'loox'" },
            /* ...and the unit has to follow the resource in the >= rule too, not only in
               the "must be a number" one: EC is watt-hours wherever this array is read
               (getPower sums it as Wh, partLoadMass skips it as massless energy), so
               {"ec": -5} answers with Wh. The kg form of this rule is the pair above, so
               this row adds only what was missing (#530 review). */
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"capacity\": { \"ec\": -5 } } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"capacity\" for 'ec' "
              "must be >= 0 (Wh)" },
            /* #530 widened the store so a legal number can no longer BE an infinity, but
               two legal ones still ADD to one: JSON refuses a single literal over
               DBL_MAX, so the overflow happens in the total. Refuse it -- an inf ceiling
               clears the total > 0 rule, rides partLoadMass into Bullet (NaN inertia
               tensor), and divides the burn's pro-rata fuel share to nan. */
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"capacity\": { \"water\": 1e308, \"hydrogen\": 1e308 } } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"capacity\" totals more "
              "than the game can store" },
            /* EC is a resource, but not one a thruster can burn: it is watt-hours,
               not mass. That is a rule about the KEY, so it answers before any rule
               about the number under it -- otherwise {"ec": -3} complains about the
               minus and sends the author to the wrong line. */
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"engine\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"propellant\": { \"ec\": -3 } } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"propellant\" cannot be EC" },
            /* EC is watt-hours in the tank array, not kilograms -- Vehicle's capacity
               print says Wh and partLoadMass skips it as massless energy -- so the
               unit has to follow the resource, not the array. */
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"capacity\": { \"ec\": \"full\" } } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"capacity\" for "
              "'ec' must be a number (Wh)" },
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"crew_capacity\": 1.5 } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"crew_capacity\" must be a whole number" },
            // 2^32 seats used to load as no seats at all.
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"crew_capacity\": 4294967296 } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"crew_capacity\" is outside the range" },
            // ...and the same from below, which is a window failure rather than a
            // `>= 0` failure.
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"crew_capacity\": -3000000000 } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"crew_capacity\" is outside the range" },
            /* A kerbal-typed part is the SUIT, and what hangs off a suit is pockets.
               Seats belong to a capsule, so capacity on the suit is a shape nothing
               counts: the inventory walks contents only and under-counts (#1423). */
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"kerbal\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"crew_capacity\": 2 } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"crew_capacity\" is not "
              "allowed on a \"kerbal\" part" },
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"inventory_capacity\": 2.5 } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"inventory_capacity\" must be a whole number" },
            /* hull_margin keeps a hand-shaped read for a reason: its ABSENT form is
               the sentinel -1 ("use the physics default"), so the >= 0 rule applies
               only to a distance the author actually wrote. */
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"hull_margin\": \"skin\" } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"hull_margin\" must be a number (m)" },
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"hull_margin\": -0.5 } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"hull_margin\" must be >= 0 (m)" },
            /* The strut sleeve (#1302) is a mesh plus a texture, like the engine shroud:
               a half-set is a catalog typo, and the strut it belongs to would quietly
               draw its gap again -- the exact symptom the sleeve exists to kill. */
            { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"sleeve\": \"s.obj\" } ] }",
              "parts: x in /tmp/test_shipload_numfield.json: \"sleeve\" and "
              "\"sleeve_texture\" must be set together" },
            /* The rest of the sleeve contract (#1302). Vehicle::Draw hangs the post from
               the part's surface node and scales it along +Z, so a def that mis-states
               where that node is draws the sleeve somewhere else -- floating in the air or
               buried in the hull -- instead of failing. These cases use the REAL gear mesh
               so the load reaches the checks that run after the mesh is read (a bogus mesh
               throws before them); the node is the one the shipped catalog authors. */
            { "{ \"parts\": [ { \"name\": \"g\", \"type\": \"command\", "
              "\"mesh\": \"meshes/gear.obj\", \"texture\": \"textures/gear.png\", \"mass\": 1.0, "
              "\"nodes\": [{ \"id\": \"srf\", \"pos\": [0,0,0.65], \"dir\": [0,0,1], \"surface\": true }], "
              "\"sleeve\": \"meshes/gear_sleeve.obj\", \"sleeve_texture\": \"textures/gear.png\" } ] }",
              "parts: g in /tmp/test_shipload_numfield.json: \"sleeve\" needs a strut part" },
            { "{ \"parts\": [ { \"name\": \"g\", \"type\": \"command\", "
              "\"mesh\": \"meshes/gear.obj\", \"texture\": \"textures/gear.png\", \"mass\": 1.0, "
              "\"wheel_radius\": 0.35, \"wheel_travel\": 0.4, \"wheel_spring\": 25000, "
              "\"nodes\": [{ \"id\": \"ball\", \"kind\": \"ball\", \"pos\": [0,0,0], \"dir\": [0,0,1] }], "
              "\"sleeve\": \"meshes/gear_sleeve.obj\", \"sleeve_texture\": \"textures/gear.png\" } ] }",
              "parts: g in /tmp/test_shipload_numfield.json: \"sleeve\" needs a surface node" },
            { "{ \"parts\": [ { \"name\": \"g\", \"type\": \"command\", "
              "\"mesh\": \"meshes/gear.obj\", \"texture\": \"textures/gear.png\", \"mass\": 1.0, "
              "\"wheel_radius\": 0.35, \"wheel_travel\": 0.4, \"wheel_spring\": 25000, "
              "\"nodes\": [{ \"id\": \"srf\", \"pos\": [0.1,0,0.65], \"dir\": [0,0,1], \"surface\": true }], "
              "\"sleeve\": \"meshes/gear_sleeve.obj\", \"sleeve_texture\": \"textures/gear.png\" } ] }",
              "\"sleeve\" needs its surface node on the strut axis" },
            /* 0.5 instead of 0.65: the node is on the axis but not where the mesh ends, so
               the post would hang from inside the gear and leave the real gap open. */
            { "{ \"parts\": [ { \"name\": \"g\", \"type\": \"command\", "
              "\"mesh\": \"meshes/gear.obj\", \"texture\": \"textures/gear.png\", \"mass\": 1.0, "
              "\"wheel_radius\": 0.35, \"wheel_travel\": 0.4, \"wheel_spring\": 25000, "
              "\"nodes\": [{ \"id\": \"srf\", \"pos\": [0,0,0.5], \"dir\": [0,0,1], \"surface\": true }], "
              "\"sleeve\": \"meshes/gear_sleeve.obj\", \"sleeve_texture\": \"textures/gear.png\" } ] }",
              "\"sleeve\" needs its surface node flush with the mesh top" },
            /* A PROPELLER (#1605) is not a thruster, so its three numbers stand on their own, and
               optNumber never sees a mistyped key: "propeller_power" would load as a disc with no
               watts and no push. These arms turn that silence into a refusal that names the part. */
            { "{ \"parts\": [ { \"name\": \"p\", \"type\": \"propeller\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"propeller\": true } ] }",
              "\"propeller\" needs \"prop_thrust\"" },
            { "{ \"parts\": [ { \"name\": \"p\", \"type\": \"propeller\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"prop_thrust\": 6000, \"prop_shaft_power\": 150000 } ] }",
              "need \"propeller\": true" },
            { "{ \"parts\": [ { \"name\": \"p\", \"type\": \"propeller\", "
              "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              "\"propeller\": true, \"prop_thrust\": 6000, \"prop_shaft_power\": 150000, "
              "\"prop_area\": 3.14, \"propellant\": { \"jetfuel\": 0.1 }, "
              "\"exhaust_velocity\": 700 } ] }",
              "cannot also have \"propellant\"" },
        };
        for(size_t k = 0; k < sizeof(catcases) / sizeof(catcases[0]); k++) {
            std::ofstream f(bad);
            f << catcases[k].body;
            f.close();
            CHECK(expect_throw_saying([&](){ load_parts_catalog(bad); }, catcases[k].needle));
            std::remove(bad);
        }
        /* #515: the STRING and BOOL neighbours of those number fields were left
           hand-written, so "texture": 7 answered with nlohmann's
           "type must be string, but is number" -- no file, no part, no field -- and
           a non-object ENTRY ("parts": ["nope"]) died inside nlohmann with
           type_error.306, which is not a std::runtime_error at all, so every caller
           that catches our type saw an abort. expect_throw_saying only catches
           std::runtime_error, so a case below that still leaks nlohmann takes the
           test binary down instead of printing a FAIL: that is the point. */
        {
            const char *sf = "/tmp/test_shipload_strfield.json";
            const struct { const char *body; const char *needle; } scases[] = {
                { "{ \"parts\": [ \"nope\" ] }",
                  "parts: entry 0 of /tmp/test_shipload_strfield.json"
                  " must be an object, got string" },
                { "{ \"parts\": [ { \"name\": 5 } ] }",
                  "parts: entry 0 of /tmp/test_shipload_strfield.json:"
                  " \"name\" must be a string, got number" },
                { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
                  "\"mesh\": \"a.obj\", \"texture\": 7, \"mass\": 1.0 } ] }",
                  "parts: x in /tmp/test_shipload_strfield.json:"
                  " \"texture\" must be a string, got number" },
                { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
                  "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
                  "\"shroud\": \"s.obj\", \"shroud_texture\": false } ] }",
                  "parts: x in /tmp/test_shipload_strfield.json:"
                  " \"shroud_texture\" must be a string, got boolean" },
                { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"engine\", "
                  "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
                  "\"jet\": \"yes\" } ] }",
                  "parts: x in /tmp/test_shipload_strfield.json:"
                  " \"jet\" must be true or false, got string" },
                { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
                  "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
                  "\"decoupler\": 1 } ] }",
                  "parts: x in /tmp/test_shipload_strfield.json:"
                  " \"decoupler\" must be true or false, got number" },
                { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"wing\", "
                  "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
                  "\"lift_area\": 1, \"stall_angle\": 0.35, "
                  "\"control_axis\": [ \"roll\" ] } ] }",
                  "parts: x in /tmp/test_shipload_strfield.json:"
                  " \"control_axis\" must be a string, got array" },
                { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
                  "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
                  "\"experiment_storage\": 4 } ] }",
                  "parts: x in /tmp/test_shipload_strfield.json:"
                  " \"experiment_storage\" must be a string, got number" },
                // An authored empty string is still a refused VALUE, not "absent":
                // the message quotes what was written.
                { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
                  "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
                  "\"experiment_storage\": \"\" } ] }",
                  "\"experiment_storage\" must be instrument/courier/container/none, got \"\"" },
                { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
                  "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
                  "\"nodes\": [ \"port\" ] } ] }",
                  "parts: x in /tmp/test_shipload_strfield.json:"
                  " node 0 must be an object, got string" },
                { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
                  "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
                  "\"nodes\": [ { \"id\": 1, \"pos\": [0,0,0], \"dir\": [0,0,1] } ] } ] }",
                  "parts: x in /tmp/test_shipload_strfield.json: node 0:"
                  " \"id\" must be a string, got number" },
                { "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
                  "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
                  "\"nodes\": [ { \"id\": \"a\", \"pos\": [0,0,0], \"dir\": [0,0,1], "
                  "\"surface\": \"yes\" } ] } ] }",
                  "parts: x in /tmp/test_shipload_strfield.json: node 0:"
                  " \"surface\" must be true or false, got string" },
                { "{ \"parts\": [ { \"name\": \"x\", \"fuel_link\": \"yes\" } ] }",
                  "parts: x in /tmp/test_shipload_strfield.json:"
                  " \"fuel_link\" must be true or false, got string" },
            };
            for(size_t k = 0; k < sizeof(scases) / sizeof(scases[0]); k++) {
                std::ofstream f(sf);
                f << scases[k].body;
                f.close();
                CHECK(expect_throw_saying([&](){ load_parts_catalog(sf); }, scases[k].needle));
                std::remove(sf);
            }
            const struct { const char *body; const char *needle; } shcases[] = {
                { "{ \"parts\": [ 5 ] }",
                  "ship: part entry 0 of /tmp/test_shipload_strfield.json"
                  " must be an object, got number" },
                { "{ \"name\": 5, \"parts\": [ { \"part\": \"capsule\" } ] }",
                  "ship: \"name\" in /tmp/test_shipload_strfield.json"
                  " must be a string, got number" },
                { "{ \"parts\": [ { \"part\": 5 } ] }",
                  "ship: part entry 0 of /tmp/test_shipload_strfield.json:"
                  " \"part\" must be a string, got number" },
                { "{ \"parts\": [ { \"part\": \"capsule\", \"id\": 7 } ] }",
                  "ship: part entry 0 of /tmp/test_shipload_strfield.json:"
                  " \"id\" must be a string, got number" },
                { "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\" }, "
                  "{ \"part\": \"elevator_r0.8h0.7\", \"parent\": 5 } ] }",
                  // Named by its AUTO id here: the entry has no "id" of its own, and
                  // the loader derived one before reading "parent".
                  "ship: part 'elevator_r0.8h0.7_1' in /tmp/test_shipload_strfield.json:"
                  " \"parent\" must be a part id (string), got number" },
                { "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\", "
                  "\"attach\": 5 } ] }",
                  "ship: part 'c' in /tmp/test_shipload_strfield.json:"
                  " \"attach\" must be a string, got number" },
                { "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\", "
                  "\"parentNode\": 5 } ] }",
                  "ship: part 'c' in /tmp/test_shipload_strfield.json:"
                  " \"parentNode\" must be a string, got number" },
                { "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\" }, "
                  "{ \"part\": \"fuel_link\", \"id\": \"l\", \"from\": 5, "
                  "\"to\": \"c\" } ] }",
                  "ship: part 'l' in /tmp/test_shipload_strfield.json:"
                  " \"from\" must be a string, got number" },
            };
            for(size_t k = 0; k < sizeof(shcases) / sizeof(shcases[0]); k++) {
                std::ofstream f(sf);
                f << shcases[k].body;
                f.close();
                CHECK(expect_throw_saying([&](){ load_ship_def(sf, cat); }, shcases[k].needle));
                std::remove(sf);
            }
            /* And the good path is unchanged: a normal catalog entry and a normal
               ship still load after the reads go through the helpers. */
            {
                std::ofstream f(sf);
                f << "{ \"parts\": [ { \"name\": \"okstr\", \"type\": \"command\", "
                     "\"mesh\": \"meshes/capsule.obj\", \"texture\": \"a.png\", "
                     "\"mass\": 1.0, \"display_name\": \"Capsule\", "
                     "\"decoupler\": false, \"nodes\": [ { \"id\": \"top\", "
                     "\"pos\": [0,1,0], \"dir\": [0,1,0], \"surface\": true } ] } ] }";
                f.close();
                PartsCatalog oc = load_parts_catalog(sf);
                const PartDef *od = oc.find("okstr");
                CHECK(od != nullptr);
                if(od != nullptr) {
                    CHECK(od->display_name == "Capsule");
                    CHECK(!od->decoupler);
                    CHECK(od->findNode("top") != nullptr);
                    CHECK(od->findNode("top")->surface);
                }
                std::remove(sf);
            }
        }
        /* #530: the catalog parser is JSON, so it cannot hand us an infinity -- but a
           legal 1e308 stored into a float IS one, and it then clears the >= 0 and
           total > 0 gates and turns every pro-rata fuel share into nan. Pin the storage
           WIDTH, because the value itself is merely absurd. Two defs, because the two
           columns are read by different code: kilograms by the flow solver, watt-hours
           by the power maths. */
        {
            const char *huge = "/tmp/test_shipload_huge_capacity.json";
            std::ofstream f(huge);
            f << "{ \"parts\": [ { \"name\": \"hugestat\", \"type\": \"command\", "
                 "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
                 "\"capacity\": { \"water\": 1e308 } }, "
                 "{ \"name\": \"hugecell\", \"type\": \"command\", "
                 "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
                 "\"capacity\": { \"ec\": 1e308 } } ] }";
            f.close();
            PartsCatalog hc = load_parts_catalog(huge);
            const PartDef *hd = hc.find("hugestat");
            CHECK(hd != nullptr);
            if(hd != nullptr) {
                const double cap = hd->capacity[(int)ResourceType::Water];
                CHECK(std::isfinite(cap));   // (float)1e308 was +inf
                CHECK(cap > 0.0);
            }
            const PartDef *cell = hc.find("hugecell");
            CHECK(cell != nullptr);
            if(cell != nullptr) {
                CHECK(std::isfinite(cell->capacity[(int)ResourceType::EC]));
            }
            std::remove(huge);
        }

        /* #547: that gate can only ever see ONE part, but a ship is ONE Body and its
           parts ADD. Two of these legal 1e308 tanks make an infinite compound mass,
           and Bullet's calculatePrincipalAxisTransform answers that with a NaN inertia
           tensor and a NaN centre of mass (measured on the project's own Bullet in the
           ticket) -- a ship that flies unrotatable rather than telling anybody. So the
           total gets its own door in the ship-def loader, same "no invented ceiling"
           stance. One such tank must still load: refusing it would be the game
           declaring a maximum tank size, which it deliberately does not. */
        {
            const char *hcat = "/tmp/test_shipload_huge_ship_cat.json";
            std::ofstream f(hcat);
            f << "{ \"parts\": [ { \"name\": \"hugestat\", \"type\": \"command\", "
                 "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
                 "\"radius\": 1.0, \"capacity\": { \"water\": 1e308 } } ] }";
            f.close();
            PartsCatalog hsc = load_parts_catalog(hcat);
            const char *oneShip = "/tmp/test_shipload_one_huge.json";
            std::ofstream g(oneShip);
            g << "{ \"name\": \"one\", \"parts\": [ "
                 "{ \"part\": \"hugestat\", \"id\": \"t1\" } ] }";
            g.close();
            ShipDef oneOk = load_ship_def(oneShip, hsc);
            CHECK(oneOk.parts.size() == 1);
            std::remove(oneShip);
            const char *twoShip = "/tmp/test_shipload_two_huge.json";
            std::ofstream h(twoShip);
            h << "{ \"name\": \"two\", \"parts\": [ "
                 "{ \"part\": \"hugestat\", \"id\": \"t1\" }, "
                 "{ \"part\": \"hugestat\", \"id\": \"t2\", \"parent\": \"t1\", "
                 "\"attach\": \"surface\", \"angle\": 0 } ] }";
            h.close();
            CHECK(expect_throw_saying([&]{ load_ship_def(twoShip, hsc); },
                                      "together weigh more than the game can store"));
            std::remove(twoShip);
            std::remove(hcat);
        }

        /* #542: BuildShip::fillNodeTaken keeps taken ports as one bit per node of a
           uint64_t, so a def over 64 nodes has to be refused HERE, where the load
           error names the def. The assert in fillNodeTaken is a tripwire, not a
           rule an author can rely on to see their own typo. */
        {
            const char *many = "/tmp/test_shipload_too_many_nodes.json";
            std::string nodes = "[";
            for(int k = 0; k < 65; k++) {
                if(k) { nodes += ","; }
                const std::string nn = std::to_string(k);
                nodes += "{ \"id\": \"n" + nn + "\", \"pos\": [0,0,0], \"dir\": [0,0,1] }";
            }
            nodes += "]";
            std::ofstream f(many);
            f << "{ \"parts\": [ { \"name\": \"x\", \"type\": \"command\", "
              << "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
              << "\"nodes\": " << nodes << " } ] }";
            f.close();
            CHECK(expect_throw_saying([&](){ load_parts_catalog(many); },
                                      "\"nodes\" holds 65"));
            std::remove(many);
        }
        // A whole number written as a float is not a typo worth refusing (JSON has
        // one number type), and "stage": 1.0 means stage 1.
        {
            std::ofstream f(bad);
            f << "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\", \"stage\": 2.0 } ] }";
            f.close();
            ShipDef d = load_ship_def(bad, cat);
            CHECK(d.parts.size() == 1);
            CHECK(d.parts[0].stage == 2);
            std::remove(bad);
        }
    }
    // An explicit 0 is neutral, not a claim, so it stays legal on any part. And a
    // real trim has to survive the editor round trip, where nothing edits it:
    // dropping it there would silently delete an authored trim the first time a
    // ship went back through the VAB.
    {
        const char *ok = "/tmp/test_shipload_trim.json";
        std::ofstream f(ok);
        f << "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\", \"trim\": 0 }, "
             "{ \"part\": \"elevator_r0.8h0.7\", \"id\": \"e\", \"parent\": \"c\", "
             "\"attach\": \"surface\", \"angle\": 0, \"z\": 0.0, \"trim\": 12 } ] }";
        f.close();
        bool threw = false;
        try {
            const ShipDef d = load_ship_def(ok, cat);
            CHECK(near(d.parts[0].trim, 0.0));
            CHECK(near(d.parts[1].trim, 12.0));
            const BuildShip bs = BuildShip::fromShipDef(d);
            CHECK(near(bs.parts[1].trim, 12.0));
            const ShipDef back = bs.toShipDef();
            CHECK(near(back.parts[1].trim, 12.0));
        } catch(const std::exception &) { threw = true; }
        CHECK(!threw);
        std::remove(ok);
    }
    /* One clamp rule, shared by whoever receives a trim: the ship-def loader above
       THROWS because the author wrote the wrong number, while the save loader and
       the part window CLIP through PartDef::clampTrim, because a save is player data
       and a slider is one keypress from a silly value -- losing a ship or feeding the
       law a 90 deg elevator is the worse outcome. Pinned here so the two loaders
       cannot drift the way the "is this a control surface" test did. */
    {
        const PartDef *elev = cat.find("elevator_r0.8h0.7");
        const PartDef *pod = cat.find("capsule");
        CHECK(elev != nullptr && pod != nullptr);
        CHECK(elev->isControlSurface());
        CHECK(!pod->isControlSurface());
        const double lim = glm::degrees(elev->max_deflection);
        CHECK(near(elev->clampTrim(12.0), 12.0));        // inside the stop: untouched
        CHECK(near(elev->clampTrim(-90.0), -lim));       // past it: to the stop
        CHECK(near(elev->clampTrim(lim + 1e-9), lim));   // only just past
        CHECK(near(elev->clampTrim(0.0), 0.0));
        CHECK(near(pod->clampTrim(12.0), 0.0));          // cannot steer: dropped
    }

    /* #1554: which functions a part was left off for, and its health -- authored on the
       ship file, carried through the VAB (dropping them here is how trim would have been
       lost), health clamped rather than refused, and omitted by the writer at the default. */
    {
        const char *ok = "/tmp/test_shipload_funcs.json";
        std::ofstream f(ok);
        f << "{ \"parts\": [ { \"part\": \"capsule\", \"id\": \"c\" }, "
             "{ \"part\": \"engine\", \"id\": \"e1\", \"parent\": \"c\", "
             "\"funcs_off\": 3, \"health\": 40 }, "
             "{ \"part\": \"engine\", \"id\": \"e2\", \"parent\": \"c\", \"health\": -5 } ] }";
        f.close();
        const char *rt = "/tmp/test_shipload_funcs_rt.json";
        bool threw = false;
        try {
            const ShipDef d = load_ship_def(ok, cat);
            CHECK(d.parts.size() == 3);
            CHECK(d.parts[1].funcs_off == 3u && d.parts[1].health == 40);
            CHECK(d.parts[0].funcs_off == 0u && d.parts[0].health == kPartHealthFull);
            CHECK(d.parts[2].health == 0);   // clamped on the way in, not refused
            const BuildShip bs = BuildShip::fromShipDef(d);
            CHECK(bs.parts[1].funcs_off == 3u && bs.parts[1].health == 40);
            CHECK(bs.parts[0].funcs_off == 0u && bs.parts[0].health == kPartHealthFull);
            CHECK(save_ship_def(bs, rt));
            const ShipDef rl = load_ship_def(rt, cat);
            CHECK(rl.parts[1].funcs_off == 3u && rl.parts[1].health == 40);
            CHECK(rl.parts[2].funcs_off == 0u && rl.parts[2].health == 0);
            CHECK(rl.parts[0].funcs_off == 0u && rl.parts[0].health == kPartHealthFull);
            std::ifstream rf(rt);
            const std::string txt((std::istreambuf_iterator<char>(rf)),
                                  std::istreambuf_iterator<char>());
            rf.close();
            size_t switches = 0, hp = 0;
            for(size_t at = txt.find("funcs_off"); at != std::string::npos;
                at = txt.find("funcs_off", at + 1)) { switches++; }
            for(size_t at = txt.find("health"); at != std::string::npos;
                at = txt.find("health", at + 1)) { hp++; }
            CHECK(switches == 1);   // only e1, which has something to say
            CHECK(hp == 2);         // e1's 40 and e2's 0; the capsule writes neither
        } catch(const std::exception &) { threw = true; }
        CHECK(!threw);
        std::remove(ok);
        std::remove(rt);
    }

    // a negative chute_area must be rejected at catalog load
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"mesh\": \"m\", \"texture\": \"t\","
             " \"mass\": 1, \"chute_area\": -1 } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_parts_catalog(bad); }));
        std::remove(bad);
    }

    // #1097: body_lift bounds and family. Out of +-3 is a fat finger that turns a
    // hull into a wing (the kernel's peak is q x cl x A / 2), and on a part that
    // already has lift_area/control_area it bills the same plate through two laws.
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"mesh\": \"m\", \"texture\": \"t\","
             " \"mass\": 1, \"body_lift\": 40 } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_parts_catalog(bad); },
                                  "\"body_lift\" must be within +-3.0"));
        std::remove(bad);
    }
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"mesh\": \"m\", \"texture\": \"t\","
             " \"mass\": 1, \"body_lift\": 0.6, \"lift_area\": 8, \"cl\": 6,"
             " \"stall_angle\": 0.35 } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_parts_catalog(bad); },
                                  "\"body_lift\" is for body parts"));
        std::remove(bad);
    }
    // A signed anchor inside the bound, on a body part, loads -- AND lands in the
    // field (a bare "does not throw" would also pass if the key parsed into the
    // wrong one). This is the shape the opt-in tuning ticket will author.
    {
        const char *ok = "/tmp/test_shipload_okcat.json";
        std::ofstream f(ok);
        f << "{ \"parts\": [ { \"name\": \"x\", \"mesh\": \"m\", \"texture\": \"t\","
             " \"mass\": 1, \"body_lift\": -1.2 } ] }";
        f.close();
        PartsCatalog sc = load_parts_catalog(ok);
        CHECK(sc.find("x") != nullptr && sc.find("x")->body_lift == -1.2);
        CHECK(sc.find("x") != nullptr
              && sc.find("x")->lift_area == 0.0 && sc.find("x")->control_area == 0.0);
        std::remove(ok);
    }

    // engine gimbal (TVC): a negative limit is rejected...
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"mesh\": \"m\", \"texture\": \"t\","
             " \"mass\": 1, \"gimbal_max\": -0.1 } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_parts_catalog(bad); }));
        std::remove(bad);
    }
    // ...and a deflection limit with a dead actuator (no positive
    // gimbal_rate) is authored data nobody can use: refuse the load.
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"mesh\": \"m\", \"texture\": \"t\","
             " \"mass\": 1, \"gimbal_max\": 0.05 } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_parts_catalog(bad); }, "gimbal_rate"));
        std::remove(bad);
    }
    // ...and a limit past 90 deg is not a wider swing, it is a different machine:
    // the exhaust points forward of the mount and sin() of the limit -- the
    // lateral-force fraction the attitude laws budget with -- falls back DOWN, so
    // a 120 deg nozzle would be credited with LESS authority than a 60 deg one.
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"mesh\": \"m\", \"texture\": \"t\","
             " \"mass\": 1, \"gimbal_max\": 1.6, \"gimbal_rate\": 0.1 } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_parts_catalog(bad); }, "must be <= pi/2"));
        std::remove(bad);
    }
    // Just under the bound still loads: every shipped engine is 0.0873 rad (5 deg),
    // so the boundary is only ever hit by authored nonsense.
    {
        const char *ok = "/tmp/test_shipload_okcat.json";
        std::ofstream f(ok);
        f << "{ \"parts\": [ { \"name\": \"x\", \"mesh\": \"m\", \"texture\": \"t\","
             " \"mass\": 1, \"gimbal_max\": 1.57, \"gimbal_rate\": 0.1 } ] }";
        f.close();
        CHECK(!expect_throw([&](){ load_parts_catalog(ok); }));
        std::remove(ok);
    }

    /* A part with no machine id has been refused since this loader was written
       (#546 asked whether one could load: it cannot). It is worth a pin because
       everything that names a part uses this id -- PartDef::label() is display_name
       else name -- so an empty one would print a hole in every window and refusal. */
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"mesh\": \"m\", \"texture\": \"t\", \"mass\": 1 } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_parts_catalog(bad); }, "missing \"name\""));
        std::remove(bad);
    }
    // An explicit empty string is the same hole, so it gets the same sentence.
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"\", \"mesh\": \"m\", \"texture\": \"t\","
             " \"mass\": 1 } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_parts_catalog(bad); }, "missing \"name\""));
        std::remove(bad);
    }

    // a chute (chute_area > 0) without its canopy pair is a catalog bug
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"mesh\": \"m\", \"texture\": \"t\","
             " \"mass\": 1, \"chute_area\": 10 } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_parts_catalog(bad); }));
        std::remove(bad);
    }
    // and a half-set canopy pair likewise
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"mesh\": \"m\", \"texture\": \"t\","
             " \"mass\": 1, \"chute_area\": 10, \"chute_mesh\": \"c\" } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_parts_catalog(bad); }));
        std::remove(bad);
    }

    // controller must be a known part id
    {
        const char *bad = "/tmp/test_shipload_bad.json";
        std::ofstream f(bad);
        f << "{ \"controller\": \"ghost\", \"parts\": [ { \"part\": \"capsule\" } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_ship_def(bad, cat); }));
        std::remove(bad);
    }

    // a negative ship hull margin must be rejected
    {
        const char *bad = "/tmp/test_shipload_badship.json";
        std::ofstream f(bad);
        f << "{ \"hull_margin\": -1, \"parts\": [ { \"part\": \"capsule\" } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_ship_def(bad, cat); }));
        std::remove(bad);
    }

    // a valid ship: explicit ids, a surface angle, a spacer, a stage
    {
        const char *ok = "/tmp/test_shipload_ok.json";
        std::ofstream f(ok);
        f << "{ \"name\": \"T\", \"controller\": \"nose\", "
             "\"parts\": [ "
             " { \"part\": \"capsule\", \"id\": \"nose\" }, "
             " { \"part\": \"engine\", \"attach\": \"down\", \"stage\": 1 }, "
             " { \"part\": \"tank_r1.5h2\", \"attach\": \"surface\", "
             "   \"parent\": \"engine_1\", \"angle\": 30, \"offset\": 0.25 } ] }";
        f.close();
        bool threw = false;
        ShipDef okd;
        try {
            okd = load_ship_def(ok, cat);
        } catch(const std::runtime_error &) {
            threw = true;
        }
        CHECK(!threw);
        if(!threw) {
            CHECK(okd.parts.size() == 3);
            CHECK(okd.controllerIndex() == 0);
            CHECK(okd.parts[2].attach == AttachMode::Surface);
            CHECK(okd.parts[2].parent == 1);
            CHECK(near(okd.parts[2].angle, 30.0));
            CHECK(near(okd.parts[2].offset, 0.25));
            // the cylinder shorthand resolved the contact normal at clock 30
            CHECK(vnear(okd.parts[2].contactNormal,
                        glm::dvec3(cos(glm::radians(30.0)), sin(glm::radians(30.0)), 0.0)));
        }
        std::remove(ok);
    }

    // ship-level hull margin: applies to the ship's whole layout (the
    // welded-hull overlap problem is layout-dependent, so it lives here,
    // not on the parts); unset -> -1
    {
        const char *hm = "/tmp/test_shipload_shipmargin.json";
        std::ofstream f(hm);
        f << "{ \"name\": \"T\", \"hull_margin\": 0, "
             "\"parts\": [ { \"part\": \"capsule\" } ] }";
        f.close();
        ShipDef hmdef = load_ship_def(hm, cat);
        CHECK(hmdef.hull_margin == 0.0);
        std::remove(hm);
    }
    {
        const char *hm = "/tmp/test_shipload_shipmargin.json";
        std::ofstream f(hm);
        f << "{ \"name\": \"T\", \"parts\": [ { \"part\": \"capsule\" } ] }";
        f.close();
        ShipDef hmdef = load_ship_def(hm, cat);
        CHECK(hmdef.hull_margin == -1.0);
        std::remove(hm);
    }
    // precedence: ship def > catalog; either unset -> the other; both
    // unset -> -1 (the physics engine applies its own default)
    CHECK(resolveHullMargin(0.0, -1.0) == 0.0);
    CHECK(resolveHullMargin(-1.0, 0.0) == 0.0);
    CHECK(resolveHullMargin(0.25, 0.0) == 0.25);
    CHECK(resolveHullMargin(-1.0, -1.0) == -1.0);

    /* Pad attitude (#461): a def may ask for its nose `pitch` deg off the launch
       site's local vertical, plus a yaw about it. The parser only RECORDS the
       request -- turning it into a pose is place_vehicle_def's job, and
       flight/461 pads the pose in e2e -- but the refusals are parser rules, so
       they are pinned here. */
    {
        const char *pa = "/tmp/test_shipload_attitude.json";
        std::ofstream f(pa);
        f << "{ \"name\": \"T\", \"attitude\": { \"pitch\": 90, \"yaw\": 30 }, "
             "\"parts\": [ { \"part\": \"capsule\" } ] }";
        f.close();
        ShipDef ad = load_ship_def(pa, cat);
        CHECK(ad.has_attitude);
        CHECK(near(ad.attitude_pitch, 90.0));
        CHECK(near(ad.attitude_yaw, 30.0));
        std::remove(pa);
    }
    {
        const char *pa = "/tmp/test_shipload_attitude.json";
        std::ofstream f(pa);
        f << "{ \"name\": \"T\", \"attitude\": { \"yaw\": -45 }, "
             "\"parts\": [ { \"part\": \"capsule\" } ] }";
        f.close();
        ShipDef ad = load_ship_def(pa, cat);
        CHECK(ad.has_attitude);
        CHECK(near(ad.attitude_pitch, 0.0));   // pitch omitted = stand on the tail
        CHECK(near(ad.attitude_yaw, -45.0));
        std::remove(pa);
    }
    {
        const char *pa = "/tmp/test_shipload_attitude.json";
        std::ofstream f(pa);
        f << "{ \"name\": \"T\", \"parts\": [ { \"part\": \"capsule\" } ] }";
        f.close();
        ShipDef ad = load_ship_def(pa, cat);
        CHECK(!ad.has_attitude);
        CHECK(near(ad.attitude_pitch, 0.0));
        CHECK(near(ad.attitude_yaw, 0.0));
        std::remove(pa);
    }
    // An unknown key inside the object is refused rather than skipped: "pith": 90
    // would otherwise read as "no tilt asked for" and the ship would launch on
    // its tail with no clue left behind.
    {
        const char *pa = "/tmp/test_shipload_attitude.json";
        std::ofstream f(pa);
        f << "{ \"name\": \"T\", \"attitude\": { \"pith\": 90 }, "
             "\"parts\": [ { \"part\": \"capsule\" } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_ship_def(pa, cat); },
                                  "known: pitch, yaw"));
        std::remove(pa);
    }
    // A pitch past the horizon is a misunderstanding, not something to clamp --
    // it aims the hull through the pad deck.
    {
        const char *pa = "/tmp/test_shipload_attitude.json";
        std::ofstream f(pa);
        f << "{ \"name\": \"T\", \"attitude\": { \"pitch\": 200 }, "
             "\"parts\": [ { \"part\": \"capsule\" } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_ship_def(pa, cat); },
                                  "must be 0..180"));
        std::remove(pa);
    }
    {
        const char *pa = "/tmp/test_shipload_attitude.json";
        std::ofstream f(pa);
        f << "{ \"name\": \"T\", \"attitude\": [ 90 ], "
             "\"parts\": [ { \"part\": \"capsule\" } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_ship_def(pa, cat); },
                                  "must be an object"));
        std::remove(pa);
    }
    {
        const char *pa = "/tmp/test_shipload_attitude.json";
        std::ofstream f(pa);
        f << "{ \"name\": \"T\", \"attitude\": { \"pitch\": \"90\" }, "
             "\"parts\": [ { \"part\": \"capsule\" } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_ship_def(pa, cat); },
                                  "must be a number"));
        std::remove(pa);
    }

    // thruster fields must be given together (propellant without exhaust_velocity)
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"type\": \"engine\", "
             "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
             "\"propellant\": { \"hydrogen\": 1.0 } } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_parts_catalog(bad); }));
        std::remove(bad);
    }

    // EC is energy (Wh), not a mass propellant -- it cannot be drawn as one
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"type\": \"engine\", "
             "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
             "\"propellant\": { \"ec\": 1.0 }, \"exhaust_velocity\": 100.0 } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_parts_catalog(bad); }));
        std::remove(bad);
    }

    // a jet burns jet fuel only (the air carries its oxidizer, gated by the body's
    // mix since #630); a jet authored
    // with another propellant would thrust while burning nothing
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"type\": \"jet\", "
             "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
             "\"jet\": true, \"propellant\": { \"hydrogen\": 1.0 }, "
             "\"exhaust_velocity\": 100.0 } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_parts_catalog(bad); }));
        std::remove(bad);
    }

    // A tank that holds nothing is a typo, not a design. The wording is pinned too:
    // this rule has no unit to quote (the array adds kg AND Wh), so the sentence has
    // to say what it means.
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"type\": \"fuel_tank\", "
             "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
             "\"capacity\": { \"hydrogen\": 0, \"lox\": 0 } } ] }";
        f.close();
        CHECK(expect_throw_saying([&](){ load_parts_catalog(bad); },
                                  "\"capacity\" must hold more than 0 of some resource"));
        std::remove(bad);
    }

    // radius/height must be > 0
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        {
            std::ofstream f(bad);
            f << "{ \"parts\": [ { \"name\": \"x\", \"type\": \"engine\", "
                 "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
                 "\"radius\": 0 } ] }";
        }
        CHECK(expect_throw([&](){ load_parts_catalog(bad); }));
        {
            std::ofstream f(bad);
            f << "{ \"parts\": [ { \"name\": \"x\", \"type\": \"engine\", "
                 "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
                 "\"height\": -1 } ] }";
        }
        CHECK(expect_throw([&](){ load_parts_catalog(bad); }));
        /* ... and finite. A part that overflows to inf passes "> 0" and hands every
           size-derived law an inf to work with; Vehicle::dockCaptureRange would have
           opened its gate at any distance. */
        {
            std::ofstream f(bad);
            f << "{ \"parts\": [ { \"name\": \"x\", \"type\": \"engine\", "
                 "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
                 "\"height\": 1e400 } ] }";
        }
        CHECK(expect_throw([&](){ load_parts_catalog(bad); }));
        std::remove(bad);
    }

    // hull margin must be >= 0
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"type\": \"engine\", "
             "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
             "\"hull_margin\": -0.5 } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_parts_catalog(bad); }));
        std::remove(bad);
    }

    // power fields must be >= 0 (W)
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"type\": \"reaction_wheel\", "
             "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
             "\"power_draw\": -5 } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_parts_catalog(bad); }));
        std::remove(bad);
    }
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"type\": \"capsule\", "
             "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
             "\"power_draw_constant\": -5 } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_parts_catalog(bad); }));
        std::remove(bad);
    }
    {
        const char *bad = "/tmp/test_shipload_badcat.json";
        std::ofstream f(bad);
        f << "{ \"parts\": [ { \"name\": \"x\", \"type\": \"rtg\", "
             "\"mesh\": \"a.obj\", \"texture\": \"a.png\", \"mass\": 1.0, "
             "\"power_gen\": -5 } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_parts_catalog(bad); }));
        std::remove(bad);
    }

    // fuel link in a ship def: from/to are parsed, the part is flagged
    {
        const char *ok = "/tmp/test_shipload_fuellink.json";
        std::ofstream f(ok);
        f << "{ \"name\": \"linkship\", "
             "\"parts\": [ { \"part\": \"tank_r1h3\", \"id\": \"tA\" }, "
             " { \"part\": \"engine\", \"id\": \"eA\", \"parent\": \"tA\" }, "
             " { \"part\": \"tank_r1h3\", \"id\": \"tB\" }, "
             " { \"part\": \"fuel_link\", \"id\": \"l1\", "
             "   \"from\": \"tB\", \"to\": \"eA\" } ] }";
        f.close();
        ShipDef fldef = load_ship_def(ok, cat);
        CHECK(fldef.parts.size() == 4);
        CHECK(fldef.parts[3].isFuelLink());
        CHECK(fldef.parts[3].from == "tB");
        CHECK(fldef.parts[3].to == "eA");
        CHECK(!fldef.parts[0].isFuelLink());
        CHECK(fldef.parts[0].from.empty() && fldef.parts[0].to.empty());
        std::remove(ok);
    }

    // fuel link without from/to: rejected
    {
        const char *bad = "/tmp/test_shipload_fuellink.json";
        std::ofstream f(bad);
        f << "{ \"name\": \"linkship\", "
             "\"parts\": [ { \"part\": \"tank_r1h3\", \"id\": \"tA\" }, "
             " { \"part\": \"fuel_link\", \"id\": \"l1\" } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_ship_def(bad, cat); }));
        std::remove(bad);
    }

    // fuel link with from == to: rejected
    {
        const char *bad = "/tmp/test_shipload_fuellink.json";
        std::ofstream f(bad);
        f << "{ \"name\": \"linkship\", "
             "\"parts\": [ { \"part\": \"tank_r1h3\", \"id\": \"tA\" }, "
             " { \"part\": \"fuel_link\", \"id\": \"l1\", "
             "   \"from\": \"tA\", \"to\": \"tA\" } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_ship_def(bad, cat); }));
        std::remove(bad);
    }

    // fuel link referencing itself: rejected
    {
        const char *bad = "/tmp/test_shipload_fuellink.json";
        std::ofstream f(bad);
        f << "{ \"name\": \"linkship\", "
             "\"parts\": [ { \"part\": \"tank_r1h3\", \"id\": \"tA\" }, "
             " { \"part\": \"fuel_link\", \"id\": \"l1\", "
             "   \"from\": \"l1\", \"to\": \"tA\" } ] }";
        f.close();
        CHECK(expect_throw([&](){ load_ship_def(bad, cat); }));
        std::remove(bad);
    }
    /* Every ship def in res/ships/ must resolve against the real catalog. An
       unknown part name throws at load time -- and a ship that nothing loads
       (not an e2e case, not src/) can sit broken for a long
       time: heavy_one.json referenced "reaction_wheel2.25h0.5625", missing
       the _r, and no test or case ever reached it. This sweep reads the
       directory rather than carrying a list, so a ship added tomorrow is
       covered the moment it lands. */
    {
        DIR *ships = opendir("res/ships");
        CHECK(ships != nullptr);
        if(ships != nullptr) {
            int swept = 0;
            struct dirent *e;
            while((e = readdir(ships)) != nullptr) {
                const std::string nm(e->d_name);
                if(nm.size() < 6 || nm.compare(nm.size() - 5, 5, ".json") != 0) {
                    continue;
                }
                const std::string path = "res/ships/" + nm;
                bool ok = false;
                try {
                    ok = !load_ship_def(path.c_str(), cat).parts.empty();
                } catch(const std::exception &ex) {
                    printf("  %s: %s\n", path.c_str(), ex.what());
                }
                if(!ok) { printf("  FAILED to load: %s\n", path.c_str()); }
                CHECK(ok);
                swept++;
            }
            closedir(ships);
            printf("  swept %d ship defs in res/ships/\n", swept);
            CHECK(swept > 0);   // a silent empty sweep would pass vacuously
        }
    }
    /* #571's e2e fixture has to stay sideways. flight/571 measures the stick's frame
       on res/ships/sideways_wheel.json, and every check in it passes just as well if
       the hull's only wheel ever stops being rolled off the stack -- reading the ROOT's
       axes is correct either way, so the case would go silent. Pin the shape the case
       argues about, out of the solver flight itself uses (BuildShip goes through
       solveEdge): the wheel is not the root row, its own +Z is still the ship's stack
       axis (rolled, not tilted), and its "right" axis is the ship's UP axis -- which
       is why reading the stick in its frame turns W/S into yaw. A mount-convention
       change that tilts or unrolls that wheel reddens this before the case can rot. */
    {
        ShipDef sd = load_ship_def("res/ships/sideways_wheel.json", cat);
        BuildShip bs = BuildShip::fromShipDef(sd);
        CHECK(bs.parts.size() == 3);
        CHECK(bs.parts.empty() || bs.parts[0].parent == -1);
        int wheel = -1;
        for(size_t i = 0; i < bs.parts.size(); i++) {
            if(bs.parts[i].def && bs.parts[i].def->torque > 0.0) { wheel = (int)i; break; }
        }
        CHECK(wheel > 0);   // a wheel, and not the root part
        if(wheel > 0) {
            const glm::dmat3 R = bs.parts[(size_t)wheel].localRot;
            CHECK(vnear(R[2], glm::dvec3(0.0, 0.0, 1.0)));          // nose kept
            CHECK(std::fabs(R[0].y) > 0.99 && std::fabs(R[0].x) < 0.01);   // right -> up
        }
        /* And the SEAT on the same shipped hull (#573). The crew sit on the rolled wheel
           HERE ON PURPOSE: the seat and the ship's frame are now different questions, and
           a fixture where they coincide cannot tell a HUD that reads one from a HUD that
           reads the other. e2e flight/573 is what this line keeps decidable; the default
           rule is pinned separately below, where it does not depend on this file. */
        CHECK(sd.controller == 2);
        CHECK(sd.controllerIndex() == 2);
    }
    /* The default SEAT rule itself (#573), on a hull built for the purpose: a root that
       carries neither crew nor wheel, a side-mounted wheel that comes first in the list,
       and the capsule further down. The old rule named the first part with torque, i.e.
       the wheel; the rule is "where the crew is", so it must name the capsule. Built by
       hand rather than loaded because controllerIndex() reads only `controller` and each
       row's `def` -- no geometry to solve and nothing a catalogue change can refuse. */
    {
        ShipDef rule;
        ShipPart p0{}; p0.def = t11;    // tank_r1h1: the root, no crew, no wheel
        ShipPart p1{}; p1.def = rw;     // a wheel: an actuator, not a seat
        ShipPart p2{}; p2.def = cap;    // the capsule: where the crew is
        rule.parts = {p0, p1, p2};
        CHECK(rule.controller == -1);          // nothing authored -> the fallback runs
        CHECK(rule.controllerIndex() == 2);    // the capsule, not the first wheel
        /* No crew anywhere on the hull: the root is the honest guess, and it is the part
           the laws speak in -- which is also why a kerbal (one part) cannot disagree. */
        ShipDef bare;
        ShipPart q0{}; q0.def = t11;
        ShipPart q1{}; q1.def = rw;
        bare.parts = {q0, q1};
        CHECK(bare.controllerIndex() == 0);
    }

    // list_ship_defs: keep only the .json entries, return their sorted slugs
    // (extension stripped). A temp dir gives a deterministic set so the
    // filter + ordering are checked, not just whatever res/ships holds.
    {
        const std::string dir = "/tmp/test_list_ship_defs";
        CHECK(std::system(("rm -rf '" + dir + "'").c_str()) == 0);
        CHECK(mkdir(dir.c_str(), 0755) == 0 || access(dir.c_str(), F_OK) == 0);
        // two .json files (created in reverse-alphabetical order) + a
        // non-.json file + a subdirectory, which must all be excluded.
        { std::ofstream f((dir + "/zzz.json").c_str()); f << "{}"; }
        { std::ofstream f((dir + "/aaa.json").c_str()); f << "{}"; }
        { std::ofstream f((dir + "/notes.txt").c_str()); f << "x"; }
        CHECK(mkdir((dir + "/adir").c_str(), 0755) == 0 || true);
        const std::vector<std::string> got = list_ship_defs(dir);
        CHECK(got.size() == 2);
        CHECK(got.size() >= 1 && got[0] == "aaa");
        CHECK(got.size() >= 2 && got[1] == "zzz");
        // a missing directory yields an empty list (no throw)
        CHECK(list_ship_defs("/tmp/test_list_ship_defs_no_such_dir").empty());
        CHECK(std::system(("rm -rf '" + dir + "'").c_str()) == 0);
    }

    // list_ship_defs on the real res/ships: sorted, and every slug resolves
    // to a file that load_ship_def can parse (the Load picker offers only
    // loadable ships).
    {
        const std::vector<std::string> slugs = list_ship_defs("res/ships");
        CHECK(!slugs.empty());
        for(size_t i = 1; i < slugs.size(); i++) {
            CHECK(slugs[i - 1] < slugs[i]);   // strictly sorted (unique names)
        }
        for(size_t i = 0; i < slugs.size(); i++) {
            const std::string path = "res/ships/" + slugs[i] + ".json";
            bool ok = false;
            try { ok = !load_ship_def(path.c_str(), cat).parts.empty(); }
            catch(const std::exception &) { ok = false; }
            CHECK(ok);
        }
    }

    /* Same sweep over the e2e vehicle defs (e2e/vehicles, the tree Game Debug
       puts in the VAB picker). A case asserts on stdout, so a def that stops
       loading only fails if some EXPECT happens to name what the load used to
       print -- a parser tightening can break one silently. Every file here IS a
       ship def, so the only allowed failure is the one that exists to be
       refused (case 256). */
    {
        const std::vector<std::string> slugs = list_ship_defs("e2e/vehicles");
        CHECK(!slugs.empty());
        int refused = 0;
        for(size_t i = 0; i < slugs.size(); i++) {
            const std::string path = "e2e/vehicles/" + slugs[i] + ".json";
            try {
                CHECK(!load_ship_def(path.c_str(), cat).parts.empty());
            } catch(const std::exception &e) {
                const std::string w = e.what();
                const bool meantToFail
                    = w.find("is a fuel link (a fuel link cannot have parts attached)")
                      != std::string::npos;
                CHECK(meantToFail);   // every file here IS a ship def
                if(meantToFail) { refused++; }
            }
        }
        CHECK(refused == 1);   // link_parent.json, and nothing else
    }

    // list_vab_vehicle_defs: list_ship_defs minus the testships unless the
    // caller opts in (Game::dev_vehicles, set by Game Debug). A temp dir with
    // one flagged def, one non-boolean flag (fail-open: kept), one broken file
    // (fail-open: kept), and two unflagged defs pins the filter + the fail-open
    // stance without depending on res/ships' roster.
    {
        const std::string dir = "/tmp/test_list_vab_vehicle_defs";
        CHECK(std::system(("rm -rf '" + dir + "'").c_str()) == 0);
        CHECK(mkdir(dir.c_str(), 0755) == 0 || access(dir.c_str(), F_OK) == 0);
        { std::ofstream f((dir + "/aaa.json").c_str()); f << "{}"; }
        { std::ofstream f((dir + "/bbb.json").c_str()); f << "{ \"testship\": true }"; }
        { std::ofstream f((dir + "/ccc.json").c_str()); f << "{ \"testship\": \"yes\" }"; }
        { std::ofstream f((dir + "/ddd.json").c_str()); f << "not json"; }
        { std::ofstream f((dir + "/eee.json").c_str()); f << "{ \"testship\": false }"; }
        const std::vector<std::string> got = list_vab_vehicle_defs(dir, false);
        CHECK(got.size() == 4);   // bbb (flagged) is the only one filtered
        CHECK(got.size() >= 1 && got[0] == "aaa");
        CHECK(got.size() >= 2 && got[1] == "ccc");
        CHECK(got.size() >= 3 && got[2] == "ddd");
        CHECK(got.size() >= 4 && got[3] == "eee");
        CHECK(std::find(got.begin(), got.end(), std::string("bbb")) == got.end());
        const std::vector<std::string> all = list_vab_vehicle_defs(dir, true);
        CHECK(all == std::vector<std::string>({"aaa", "bbb", "ccc", "ddd", "eee"}));
        CHECK(std::system(("rm -rf '" + dir + "'").c_str()) == 0);
    }

    // list_vab_vehicle_defs on the real res/ships. `want` is derived from the
    // files here -- an independent scan/parse, not the function under test --
    // so adding or removing a stock ship needs no fixture change, while a
    // leaked testship flag or a wrongly-hidden stock ship still trips the
    // anchors below.
    {
        std::vector<std::string> want, want_all;
        for(std::filesystem::directory_iterator it("res/ships"), end; it != end; ++it) {
            const std::filesystem::path &p = it->path();
            if(p.extension() != ".json") { continue; }
            nlohmann::json doc;
            try { std::ifstream f(p); doc = nlohmann::json::parse(f); }
            catch(const std::exception &) {}   // fail-open, like the impl
            const bool flagged = doc.is_object() && doc.contains("testship")
                                 && doc["testship"].is_boolean() && doc["testship"].get<bool>();
            want_all.push_back(p.stem().string());
            if(!flagged) { want.push_back(p.stem().string()); }
        }
        std::sort(want.begin(), want.end());
        std::sort(want_all.begin(), want_all.end());
        const std::vector<std::string> vab = list_vab_vehicle_defs("res/ships", false);
        if(vab != want) {   // CHECK only prints the expression; name the culprits
            for(const std::string &s : want)
                if(std::find(vab.begin(), vab.end(), s) == vab.end()) { printf("   vab missing %s\n", s.c_str()); }
            for(const std::string &s : vab)
                if(std::find(want.begin(), want.end(), s) == want.end()) { printf("   vab has extra %s\n", s.c_str()); }
        }
        CHECK(vab == want);
        // Roster anchors: the stock ships reach the picker, scenario ships don't.
        for(const std::string stock : { "heavy_asp", "mars_explorer_mk1",
                                        "racer", "stager" }) {
            CHECK(std::find(vab.begin(), vab.end(), stock) != vab.end());
        }
        CHECK(std::find(vab.begin(), vab.end(), std::string("ranger")) == vab.end());
        const std::vector<std::string> all = list_vab_vehicle_defs("res/ships", true);
        CHECK(all == want_all);
        CHECK(std::find(all.begin(), all.end(), std::string("ranger")) != all.end());
    }

    if(g_failures) {
        printf("test_shipload: %d FAILURES\n", g_failures);
        return 1;
    }
    printf("test_shipload: all tests passed\n");
    return 0;
}
