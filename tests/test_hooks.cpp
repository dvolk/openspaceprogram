// test_hooks: the pure rules the headless action hooks used to smuggle.
// Runs from the repo root (needs no res/):
//   make test   (or: ./test_hooks)
//
// Three invariants that e2e could only reach through a hook that built a state
// the UI refuses to:
//
//   seatplan.h pruneSeatPlan   -- a seat plan entry whose part left the build
//        is dropped (issue #288). vabLaunch calls this before it reads the
//        plan, so a detach and a launch in the same frame cannot see a stale
//        entry (was case 244 / --vab-launch + --vab-detach).
//
//   seatplan.h seatPlanProblem -- one person cannot sit in two seats, and a
//        named person must be standing on the pad. The window greys the double
//        seat, so this is the backstop for a plan that goes stale (was case
//        237 / --vab-assign).
//
//   transferplanner.h eraseShipTargetRows / findTargetRow -- a removed vessel
//        leaves the target list at once, and the selection is an IDENTITY that
//        is resolved against that list rather than a slot in it: a body and a
//        vessel may share a name, and retiring one must not retarget the other
//        (was case 243 / --select-target; issue #392).
//
//   transferplanner.h solve_is_stale -- what makes a cached transfer plan
//        re-solve: the target identity, the SUBJECT hull (#809), the ToF knobs
//        and the 30-frame refresh tick.
//
//   question.h dropPendingQuestion / answerPendingQuestion -- a teardown drops
//        the card (was case 258 / --switch-system), and the card closes before
//        onAnswer runs so the callback may open the next one (was case 265 /
//        --recover, whose callback re-found its subject by name).

#include "seatplan.h"
#include "question.h"
#include "transferplanner.h"

#include <cstdio>
#include <memory>
#include <string>
#include <vector>
#include "tchecks.h"

// Distinct addresses, never dereferenced: the row helpers only compare them.
static Vehicle *fakeV(int n) { return reinterpret_cast<Vehicle *>(0x1000 + n); }
static TerrainBody *fakeB(int n) { return reinterpret_cast<TerrainBody *>(0x2000 + n); }
static StaticBuilding *fakeS(int n) { return reinterpret_cast<StaticBuilding *>(0x3000 + n); }
static const char *names[] = { "a", "b", "c" };

static void test_prune_drops_stale() {
    std::vector<SeatAssign> plan = {
        { "capsule_1", 0, 1 },   // stays
        { "gone", 0, 2 },        // dropped
        { "capsule_1", 1, 0 },   // stays (empty seat is a choice)
    };
    // capsule_1 has two seats; "gone" is not in the build at all.
    auto hasSeat = [](const std::string &id, int slot) {
        return id == "capsule_1" && slot >= 0 && slot < 2;
    };
    auto nameOf = [](uint64_t id) { return id == 2 ? std::string("Ace") : std::string(); };
    const int dropped = pruneSeatPlan(plan, hasSeat, nameOf);
    CHECK(dropped == 1);
    CHECK(plan.size() == 2);
    CHECK(plan[0].partId == "capsule_1" && plan[0].slot == 0 && plan[0].profileId == 1);
    CHECK(plan[1].partId == "capsule_1" && plan[1].slot == 1 && plan[1].profileId == 0);
}

static void test_prune_keeps_valid() {
    std::vector<SeatAssign> plan = { { "cap", 0, 7 } };
    auto hasSeat = [](const std::string &, int) { return true; };
    auto nameOf = [](uint64_t) { return std::string("Bram"); };
    CHECK(pruneSeatPlan(plan, hasSeat, nameOf) == 0);
    CHECK(plan.size() == 1);
}

static void test_problem_double_seat() {
    // One person, two seats: the dropdown greys this, so the launch refuses.
    std::vector<SeatAssign> plan = {
        { "cap", 0, 1 },
        { "cap", 1, 1 },
    };
    auto standing = [](uint64_t) { return true; };
    auto nameOf = [](uint64_t) { return std::string("Ace"); };
    CHECK(seatPlanProblem(plan, standing, nameOf) == "'Ace' cannot sit in two seats");
}

static void test_problem_not_at_pad() {
    std::vector<SeatAssign> plan = { { "cap", 0, 9 } };
    auto standing = [](uint64_t) { return false; };
    auto nameOf = [](uint64_t) { return std::string("Cyd"); };
    CHECK(seatPlanProblem(plan, standing, nameOf) == "'Cyd' is not at the launch pad");
}

static void test_problem_empty_seat_and_ok() {
    std::vector<SeatAssign> plan = {
        { "cap", 0, 0 },   // chosen empty: names nobody, always fine
        { "cap", 1, 3 },
    };
    auto standing = [](uint64_t id) { return id == 3; };
    auto nameOf = [](uint64_t) { return std::string(); };
    CHECK(seatPlanProblem(plan, standing, nameOf).empty());
}

static void test_erase_rows() {
    std::vector<TransferPlanner::XferTarget> rows = {
        { names[0], nullptr, fakeV(1) },
        { names[1], nullptr, fakeV(2) },
        { names[2], nullptr, fakeV(3) },
    };
    eraseShipTargetRows(rows, fakeV(2));
    CHECK(rows.size() == 2);
    CHECK(rows[0].ship == fakeV(1));
    CHECK(rows[1].ship == fakeV(3));
    /* A vessel that is not in the list leaves it alone. Erasing is all the
       caller has to do: the selection is an IDENTITY resolved against this
       list, so it does not slide onto whichever row moved up (#392). */
    eraseShipTargetRows(rows, fakeV(9));
    CHECK(rows.size() == 2);
    // Clearing the last one empties the list.
    eraseShipTargetRows(rows, fakeV(1));
    eraseShipTargetRows(rows, fakeV(3));
    CHECK(rows.empty());
}

static void test_target_identity() {
    /* A body and a vessel can share a name and the combo lists a row for each,
       so the KIND is part of the identity (#392). The name compare is textual,
       so these two rows are only ever told apart by that term. */
    std::vector<TransferPlanner::XferTarget> rows = {
        { names[0], fakeB(1), nullptr },   // the body "a"
        { names[0], nullptr, fakeV(1) },   // a vessel also called "a"
    };
    const TargetRef bodyRef{names[0], TargetKind::body};
    const TargetRef shipRef{names[0], TargetKind::ship};
    CHECK(findTargetRow(rows, bodyRef) == &rows[0]);
    CHECK(findTargetRow(rows, shipRef) == &rows[1]);
    CHECK(!targetMatches(rows[0], shipRef));
    CHECK(!targetMatches(rows[1], bodyRef));
    // No target and target-gone are the same answer, so callers have one check.
    CHECK(findTargetRow(rows, TargetRef{}) == nullptr);
    CHECK(findTargetRow(rows, TargetRef{"zz", TargetKind::body}) == nullptr);
    /* #873 adds a THIRD kind under the same label: an orbital station also
       called "a". Its pointer, not its name, is what makes it a station, and it
       resolves neither the body's nor the vessel's identity. */
    rows.push_back({ names[0], nullptr, nullptr, fakeS(1) });
    const TargetRef stationRef{names[0], TargetKind::station};
    CHECK(rows[2].kind() == TargetKind::station);
    CHECK(findTargetRow(rows, stationRef) == &rows[2]);
    CHECK(!targetMatches(rows[2], bodyRef));
    CHECK(!targetMatches(rows[2], shipRef));
    CHECK(!targetMatches(rows[0], stationRef));
    CHECK(!targetMatches(rows[1], stationRef));
    /* #1243 adds a FOURTH kind under the same label again: a building standing on
       the ground, also called "a". Same identity machinery -- name plus kind -- and
       the only kind that refuses to be planned to. plannable() is in this test
       because it is the row's own answer, not a caller's guess: the solver, the
       swept grid, --xfer-log and the map's plane slot each ask it rather than
       re-deriving that a runway has no conic about the body. */
    rows.push_back({ names[0], nullptr, nullptr, nullptr, fakeS(2) });
    const TargetRef groundRef{names[0], TargetKind::ground};
    CHECK(rows[3].kind() == TargetKind::ground);
    CHECK(!rows[3].plannable());
    CHECK(rows[0].plannable() && rows[1].plannable() && rows[2].plannable());
    CHECK(findTargetRow(rows, groundRef) == &rows[3]);
    CHECK(!targetMatches(rows[3], stationRef));
    CHECK(!targetMatches(rows[2], groundRef));
    CHECK(!targetMatches(rows[3], bodyRef));
    /* Retiring the vessel: its row goes, the body's stays. This is the LOOKUP
       half of what Game::dropVehicleRefs relies on -- a ship selection stops
       resolving while a same-named body selection stays put. The CLEARING half
       (the selection then goes empty rather than sliding onto the row that
       moved up) lives in the planner's out-of-line methods, which this binary
       does not link; e2e 241 pins it.
       Erasing is by POINTER, not by name, so the same-named station row (#873)
       survives a vessel's death untouched -- and vice versa. */
    eraseShipTargetRows(rows, fakeV(1));
    CHECK(rows.size() == 3);   // body, station and ground all survive a vessel's row
    CHECK(findTargetRow(rows, shipRef) == nullptr);
    CHECK(findTargetRow(rows, bodyRef) == &rows[0]);
    CHECK(findTargetRow(rows, stationRef) == &rows[1]);
    CHECK(findTargetRow(rows, groundRef) == &rows[2]);
}

static void test_drop_question() {
    auto q = std::make_unique<Question>();
    q->text = "Clear the pad?\nSecond line";
    q->labels = { "Clear the pad", "Cancel" };
    bool called = false;
    q->onAnswer = [&](int) { called = true; };
    dropPendingQuestion(q);
    CHECK(q == nullptr);
    CHECK(!called);   // dropped, not answered
}

static void test_answer_closes_first() {
    // The callback must see the card already gone, so it may ask() again.
    std::unique_ptr<Question> q = std::make_unique<Question>();
    q->text = "Clear the pad?";
    q->labels = { "Clear the pad", "Cancel" };
    std::string found;
    q->onAnswer = [&](int choice) {
        CHECK(q == nullptr);         // closed BEFORE onAnswer
        CHECK(choice == 0);
        found = "ran";
        // The real invariant of closing first: a callback may open the NEXT
        // card (the pad-clear flow does), and answerPendingQuestion must not
        // wipe it on the way out.
        q = std::make_unique<Question>();
        q->text = "Next?";
        q->labels = { "Yes" };
    };
    answerPendingQuestion(q, 0);
    CHECK(found == "ran");
    CHECK(q != nullptr && q->text == "Next?");   // the new card survived
}

static void test_answer_noop_without_card() {
    std::unique_ptr<Question> q;
    answerPendingQuestion(q, 0);   // must not crash
    CHECK(q == nullptr);
}

static void test_solve_is_stale() {
    /* #809. A transfer plan belongs to a PAIR: the subject hull and the target.
       The target identity has been in the dirty set since #276; the subject was
       never in it, so switching to another of your own vessels around the same
       body kept the old plan -- the map arc, the burn billboard and the TARGET
       window's dv -- for up to 30 frames, drawn from the NEW hull's position with
       the OLD hull's departure velocity. Nothing asserts, nothing crashes, and
       the 30-frame refresh makes it self-heal, which is exactly why it hid. */
    TransferPlanner::Solve s;
    s.target = TargetRef{"Mun", TargetKind::body};
    s.subject = fakeV(1);
    s.auto_tof = true;
    s.tof_log = 3.0;
    s.solved_frame = 100;
    const TargetRef sel{"Mun", TargetKind::body};
    // Nothing the player can see changed, and the refresh tick is not due.
    CHECK(!solve_is_stale(s, sel, fakeV(1), true, 3.0, 129));
    // The tick still re-solves a plan nothing touched: both orbits move under it.
    CHECK(solve_is_stale(s, sel, fakeV(1), true, 3.0, 130));
    // The subject term -- the bug itself. Same target, same knobs, new hull.
    CHECK(solve_is_stale(s, sel, fakeV(2), true, 3.0, 101));
    // And the subject never having been stamped (a solve with no hull on record)
    // must not read as fresh, or clearing it would freeze a stale plan.
    TransferPlanner::Solve bare = s;
    bare.subject = nullptr;
    CHECK(solve_is_stale(bare, sel, fakeV(1), true, 3.0, 101));
    // The target identity, including its kind: "Mun" the moon is not "Mun" the
    // vessel, and a gone/empty selection answers for nothing.
    CHECK(solve_is_stale(s, TargetRef{"Minmus", TargetKind::body}, fakeV(1), true, 3.0, 101));
    CHECK(solve_is_stale(s, TargetRef{"Mun", TargetKind::ship}, fakeV(1), true, 3.0, 101));
    CHECK(solve_is_stale(s, TargetRef{}, fakeV(1), true, 3.0, 101));
    // The ToF knobs: auto <-> pinned, and a pinned ToF the slider moved.
    CHECK(solve_is_stale(s, sel, fakeV(1), false, 3.0, 101));
    CHECK(solve_is_stale(s, sel, fakeV(1), true, 3.5, 101));
    // Below the tolerance is NOT a re-solve: the term exists so a ToF that some
    // caller re-derives in double cannot throw the plan away every frame. Note
    // what it is NOT: the window holds a float, so an untouched slider echoes the
    // stamped value bit for bit and a moved one shifts by ~1e-7 at least -- in
    // play this term never fires on its own. (And a NaN would read as "unchanged"
    // through it; neither ToF writer can produce one, both take log10 of a valid
    // solution's ToF.)
    CHECK(!solve_is_stale(s, sel, fakeV(1), true, 3.0 + 1e-13, 129));
    // What this binary CANNOT pin: that update() passes the LIVE hull rather than
    // the stamp. That wiring is what e2e transfer-plan-follows-the-active-ship
    // pins, because [xferlog] now prints both the subject and the plan's numbers.
}

int main() {
    test_prune_drops_stale();
    test_prune_keeps_valid();
    test_problem_double_seat();
    test_problem_not_at_pad();
    test_problem_empty_seat_and_ok();
    test_erase_rows();
    test_target_identity();
    test_solve_is_stale();
    test_drop_question();
    test_answer_closes_first();
    test_answer_noop_without_card();
    if(g_failures == 0) { printf("test_hooks: OK\n"); }
    return g_failures == 0 ? 0 : 1;
}
