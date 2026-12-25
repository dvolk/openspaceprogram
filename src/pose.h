// pose.h -- the pose slice (#1685 P2, the second slice after the fuel/consumables
// pilot): a ship's pose in its CURRENT SOI frame, the overflow verdict that guards
// it, and its canonical hash. The slice owns its data, its validity rule and its
// hash; the envelope keeps the JSON writing (save.h's savePoseToJson /
// savePoseFromJson, which ride the shared vec3/mat3 helpers) and save.cpp keeps
// the Bullet-coupled capture/restore (the hull transform in, setSoi/placeShip
// out). Pure over SavePose -- no Game, no Bullet -- so tests/test_posehash.cpp
// pins it alone, the way consumables.h / test_statehash.cpp do.
//
// The hash rule (docs/state-classification.md §3): FNV-1a from hash.h, a
// kPoseEpoch mixed first so a rule change invalidates loudly, each double's bit
// pattern, signed zero canonicalized, fixed order. Never key by uid -- a saved uid
// is never restored (save.md §8).
#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

#include <glm/glm.hpp>

#include "hash.h"   // fnv::start / mix / mixDouble / mixText

// A ship's pose in its CURRENT SOI frame. `body` is the SOI body's name,
// `rotating` whether that is the body's rotating surface frame. `building`,
// when set, is the id of the building whose SoI bubble frame the pose is in
// (#850) -- it wins over `rotating`, and the pose is building-local.
struct SavePose {
    std::string body;
    bool rotating = false;
    std::string building;
    glm::dvec3 pos = glm::dvec3(0.0);
    glm::dmat3 rot = glm::dmat3(1.0);
    glm::dvec3 vel = glm::dvec3(0.0);
    glm::dvec3 angvel = glm::dvec3(0.0);
};

/* Mass is not the only total the ONE Body is built from (#582): Bullet's
   principal-axis solve walks `centre += pos * mass` and then a tensor that
   SQUARES the offset, and a ship can pass refuseSavedShipMass and still
   overflow either -- same NaN garbage, hull loads unrotatable. These keep the
   walks in long double, whose range no finite-double pose times finite-double
   mass can leave, so the door asks "will the double arithmetic Bullet does
   fit?" rather than guessing a size of ship. */
struct SavedPoseSum {
    void add(const glm::dvec3 &pos, double mass) {
        const long double px = (long double)pos.x;
        const long double py = (long double)pos.y;
        const long double pz = (long double)pos.z;
        const long double m = (long double)mass;
        total += m;
        s[0] += m * px; s[1] += m * py; s[2] += m * pz;
        sq += m * (px * px + py * py + pz * pz);
        const long double ax = m * std::fabs(px);
        const long double ay = m * std::fabs(py);
        const long double az = m * std::fabs(pz);
        if(ax > m1) { m1 = ax; }
        if(ay > m1) { m1 = ay; }
        if(az > m1) { m1 = az; }
    }
    /* kg m, the biggest pos*mass Bullet multiplies and the biggest running centre
       numerator it adds -- bounded by the per-child products and their sum. */
    long double moment() const {
        long double r = m1;
        for(int k = 0; k < 3; k++) {
            const long double a = std::fabs(s[k]);
            if(a > r) { r = a; }
        }
        return r;
    }
    /* kg m^2 about the centre of mass: an upper bound on every tensor entry, so
       if this fits, the tensor loop cannot overflow. It can round to 0 or a hair
       under for a structure very far off the origin and small in itself -- the
       one case where Bullet survives too (its offsets are ABOUT the centre). */
    long double spread() const {
        if(total <= 0.0L) { return 0.0L; }
        const long double cx = s[0] / total;
        const long double cy = s[1] / total;
        const long double cz = s[2] / total;
        return sq - total * (cx * cx + cy * cy + cz * cz);
    }
    long double total = 0.0L;      // kg
    long double s[3] = {0.0L, 0.0L, 0.0L};   // kg m, centre numerator
    long double sq = 0.0L;         // kg m^2, about the ship origin
    long double m1 = 0.0L;         // kg m, biggest single pos*mass product
};

/* The pose half of #547's verdict, same reasoning: no invented ceiling, just that
   what the game's own double arithmetic cannot hold does not load. This only
   ever refuses a hand-edited or corrupt save. */
inline std::string refuseSavedPose(const SavedPoseSum &pose, const std::string &tipPart) {
    const long double limit = (long double)std::numeric_limits<double>::max();
    if(pose.moment() <= limit && pose.spread() <= limit) { return ""; }
    return "spans more distance than the game can store (part '" + tipPart
           + "' takes the running mass-times-distance sum past it)";
}

/* The hash rule's version. Bump it when the mix below changes, so a rule change
   is a declared invalidation, not silent drift in a held hash. */
inline constexpr uint64_t kPoseEpoch = 1;

// -0.0 == 0.0 but differs in bits; hash by value so the two agree.
inline double poseCanon(double d) { return d == 0.0 ? 0.0 : d; }

// The pose slice's canonical hash: identity then carried motion, fixed order, each
// double's bit pattern. The JSON round trip re-parses a double to the same bits,
// so a pose hashes the same before and after a save (test_posehash pins it).
inline uint64_t poseHash(const SavePose &p) {
    uint64_t h = fnv::start();
    fnv::mix(h, kPoseEpoch);
    fnv::mixText(h, p.body);
    fnv::mix(h, (uint64_t)(p.rotating ? 1 : 0));
    fnv::mixText(h, p.building);
    for(int k = 0; k < 3; k++) { fnv::mixDouble(h, poseCanon(p.pos[k])); }
    for(int c = 0; c < 3; c++) {
        for(int r = 0; r < 3; r++) { fnv::mixDouble(h, poseCanon(p.rot[c][r])); }
    }
    for(int k = 0; k < 3; k++) { fnv::mixDouble(h, poseCanon(p.vel[k])); }
    for(int k = 0; k < 3; k++) { fnv::mixDouble(h, poseCanon(p.angvel[k])); }
    return h;
}
