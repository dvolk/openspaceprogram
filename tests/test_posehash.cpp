// test_posehash -- the pose-slice canonical hash (src/pose.h, #1685 P2, the
// second slice after the fuel/consumables pilot). Pure layer only: no Game, no
// Bullet (the test_save.cpp banner's rule -- a hash that needs the sim is not a
// unit). Pins, per docs/state-classification.md §3:
//   - sentinel round-trip: the whole pose survives savePoseToJson -> dump -> parse
//     -> savePoseFromJson (the envelope's TEXT format) with its hash unchanged --
//     doubles re-parse to the same bits, so the hash is against the file, not just
//     an in-memory double.
//   - signed zero: -0.0 hashes equal to +0.0 (poseCanon works; a coordinate can
//     land on either).
//   - stability: the same pose hashes identically twice (no pointer/order).
//   - sensitivity: perturbing ANY one field -- identity or a motion element --
//     moves the hash, so a dropped or misordered element reddens here (a single
//     probe would not catch it).
//   - the moved verdict: SavedPoseSum / refuseSavedPose moved to pose.h with the
//     slice; an overflowing mass-times-distance sum is still refused (#547).
// The epoch (kPoseEpoch) is by construction, not by test: one TU cannot span a
// rule version, so no check reddens if it goes. The hash rule itself is
// docs/state-classification.md §3; these checks guard it.
//
// Braced initializers are hoisted into named vars: a comma inside CHECK's braces
// would split the macro's argument list (TC_PICK2 counts commas).
//
// Build & run (from repo root): make test_posehash   (or: make test)

#include <cstdio>

#include <glm/glm.hpp>
#include <nlohmann/json.hpp>

#include "pose.h"
#include "save.h"   // savePoseToJson / savePoseFromJson -- the envelope's text format
#include "tchecks.h"

int main() {
    // A sentinel pose: a distinct value in every field, so a dropped or
    // misordered element loses its sentinel and the two hashes disagree.
    SavePose p;
    p.body = "Kerbin";
    p.rotating = true;
    p.building = "north_pad";
    p.pos = glm::dvec3(1.0, 2.0, 3.0);
    p.vel = glm::dvec3(4.0, 5.0, 6.0);
    p.angvel = glm::dvec3(7.0, 8.0, 9.0);
    for(int c = 0; c < 3; c++) {
        for(int r = 0; r < 3; r++) { p.rot[c][r] = 10.0 + c * 3.0 + r; }
    }
    const uint64_t h1 = poseHash(p);

    printf("== sentinel round-trip ==\n");
    // The envelope writes the pose as JSON text (save.h); parse it back and the
    // hash must be unchanged. nlohmann re-parses a double to the same bits, so
    // the hash survives the text format, not just an in-memory double->double.
    nlohmann::json j = savePoseToJson(p);
    const SavePose back = savePoseFromJson(nlohmann::json::parse(j.dump()));
    CHECK(back.body == p.body, "the body string survives the round-trip");
    CHECK(back.rotating == p.rotating, "the rotating flag survives the round-trip");
    CHECK(back.building == p.building, "the building string survives the round-trip");
    CHECK(poseHash(back) == h1, "the sentinel hash survives the JSON round-trip");

    printf("== signed zero ==\n");
    SavePose neg = p, pos = p;
    neg.pos[1] = -0.0;            // a coordinate can land on -0.0
    pos.pos[1] = 0.0;
    CHECK(poseHash(neg) == poseHash(pos), "-0.0 hashes equal to +0.0");

    printf("== stability ==\n");
    CHECK(poseHash(p) == h1, "the same pose hashes identically twice");

    printf("== sensitivity: every field ==\n");
    // docs/state-classification.md §3 demands the hash depend on each field in
    // fixed order. Perturb any one and the hash must move: reversing field order
    // or hashing only part of the pose would otherwise stay green.
    {
        SavePose changed = p; changed.body += "x";
        CHECK(poseHash(changed) != h1, "the body moves the hash");
    }
    {
        SavePose changed = p; changed.rotating = !changed.rotating;
        CHECK(poseHash(changed) != h1, "the rotating flag moves the hash");
    }
    {
        SavePose changed = p; changed.building += "x";
        CHECK(poseHash(changed) != h1, "the building moves the hash");
    }
    for(int k = 0; k < 3; k++) {
        SavePose changed = p; changed.pos[k] += 1.0;
        CHECK(poseHash(changed) != h1, "each pos element moves the hash");
    }
    for(int c = 0; c < 3; c++) {
        for(int r = 0; r < 3; r++) {
            SavePose changed = p; changed.rot[c][r] += 1.0;
            CHECK(poseHash(changed) != h1, "each rot element moves the hash");
        }
    }
    for(int k = 0; k < 3; k++) {
        SavePose changed = p; changed.vel[k] += 1.0;
        CHECK(poseHash(changed) != h1, "each vel element moves the hash");
    }
    for(int k = 0; k < 3; k++) {
        SavePose changed = p; changed.angvel[k] += 1.0;
        CHECK(poseHash(changed) != h1, "each angvel element moves the hash");
    }

    printf("== the moved verdict still refuses ==\n");
    // SavedPoseSum / refuseSavedPose moved to pose.h with the slice; this guards
    // the move kept #547's pose-half verdict alive (test_save.cpp pins the ladder).
    SavedPoseSum far;
    far.add(glm::dvec3(1e300, 0.0, 0.0), 1e300);
    CHECK(!refuseSavedPose(far, "tank_2").empty(), "an overflowing pose sum is refused");
    SavedPoseSum ok;
    ok.add(glm::dvec3(1.0, 2.0, 3.0), 10.0);
    CHECK(refuseSavedPose(ok, "tank_2").empty(), "a finite pose sum is loadable");

    printf("test_posehash: %d checks, %d red\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
