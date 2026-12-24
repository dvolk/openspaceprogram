#include "aerosweep.h"

#include <cctype>
#include <stdexcept>
#include "parsenum.h"
#include <cmath>
#include <cstdio>
#include <fstream>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>
#include <glm/glm.hpp>

#include "cli.h"
#include "datadir.h"
#include "drag.h"
#include "frame.h"
#include "game.h"
#include "physics.h"   // SetAngVelocity: a posed polar measures a non-rotating hull
#include "terragen.h"
#include "vehicle.h"

/* A WIND TUNNEL, NOT A FLIGHT: the hull is posed once (--startship's spot or
   --sweep-alt) and the AIR moves, one applyAeroForce() per grid point. POSED, not
   trimmed -- no row implies stability (the flown polar is e2e/aoa_polar.py); each
   row carries --force-log's ledger closure, so a broken record says so. */
/* Angle convention: asked alpha rotates the FLOW below the nose (+ = nose above
   the flow, what Vehicle::lastDragAlpha means) and asked beta across toward the
   pilot's right; each row prints the law's OWN readback, so a sign error shows
   as ask and read disagreeing, not as a plausible-looking curve. */

/* Dashed-on-request formatting, the #726 doctrine: "-" for a value the pass
   itself refuses to measure, never the 0 a real reading also prints. */
static const char *num(char *buf, size_t n, double v, int prec) {
    std::snprintf(buf, n, "%.*f", prec, v);
    return buf;
}

static const char *signedNum(char *buf, size_t n, double v, int prec) {
    std::snprintf(buf, n, "%+.*f", prec, v);
    return buf;
}

static const char *deg(char *buf, size_t n, double rad) {
    std::snprintf(buf, n, "%+.1f", 180.0 * rad / std::numbers::pi);
    return buf;
}

static std::vector<double> parseList(const std::string &s) {
    std::vector<double> out;
    std::stringstream ss(s);
    std::string tok;
    while(std::getline(ss, tok, ',')) {
        while(!tok.empty() && std::isspace((unsigned char)tok.front())) {
            tok.erase(tok.begin());
        }
        while(!tok.empty() && std::isspace((unsigned char)tok.back())) { tok.pop_back(); }
        if(tok.empty()) { continue; }
        double v = 0.0;
        if(!parseNum(tok, &v)) { throw std::invalid_argument(tok); }   // the error row below
        out.push_back(v);
    }
    return out;
}

int runAeroSweep(Game &g, const GameArgs &args) {
    Vehicle *v = simWorld().ship;
    if(v == nullptr) {
        printf("error: --aero-sweep needs an active ship: pass "
               "--startship NAME,file,body,scenario\n");
        return 1;
    }
    if(v->m_parent == nullptr || v->frame == nullptr) {
        printf("error: --aero-sweep needs the ship sitting on a body in a frame\n");
        return 1;
    }

    std::vector<double> alphas, betas, machs, rates;
    try {
        alphas = parseList(args.sweep_alpha);
        betas = parseList(args.sweep_beta);
        machs = parseList(args.sweep_mach);
        rates = parseList(args.sweep_rate);
    } catch(const std::exception &) {
        printf("error: --sweep-mach/--sweep-alpha/--sweep-beta/--sweep-rate want comma "
               "lists of numbers (got mach=\"%s\" alpha=\"%s\" beta=\"%s\" rate=\"%s\")\n",
               args.sweep_mach.c_str(), args.sweep_alpha.c_str(),
               args.sweep_beta.c_str(), args.sweep_rate.c_str());
        return 1;
    }
    if(machs.empty() || alphas.empty() || betas.empty() || rates.empty()) {
        printf("error: --aero-sweep grids are empty; a grid needs at least one value\n");
        return 1;
    }
    for(double m : machs) {
        if(!std::isfinite(m) || !(m > 0.0)) {
            printf("error: --sweep-mach wants finite speeds above 0 (got %g) -- a hull "
                   "at rest in air bills nothing and the pass returns before touching "
                   "a part, while an infinity prints a row of nan that is neither a "
                   "reading nor a dash\n", m);
            return 1;
        }
    }
    for(double a : alphas) {
        if(!std::isfinite(a)) {
            printf("error: --sweep-alpha wants finite degrees (got %g)\n", a);
            return 1;
        }
    }
    for(double b : betas) {
        if(!std::isfinite(b)) {
            printf("error: --sweep-beta wants finite degrees (got %g)\n", b);
            return 1;
        }
    }
    for(double r : rates) {
        if(!std::isfinite(r)) {
            printf("error: --sweep-rate wants finite rad/s (got %g)\n", r);
            return 1;
        }
    }

    /* Pose once for the whole sweep, and pose it LEVEL: the spawn's heading kept, its
       pitch and roll taken out -- a nose-up pad hull would sweep alpha about a sky-
       pointing nose, tilting the axis CpL and SM are quoted along. The local vertical
       is the radial from the BODY CENTRE via the rotating frame, never |pos| (#850). */
    Frame *rotFrame = v->m_parent->rot_frame ? v->m_parent->rot_frame
                                             : v->m_parent->frame;
    const glm::dmat3 orient = v->frame->GetOrientRelTo(rotFrame);
    const glm::dvec3 offset = v->frame->GetPositionRelTo(rotFrame);
    glm::dvec3 pos(0.0), vel(0.0);
    v->comStateIn(v->frame, pos, vel);
    const glm::dmat3 toFrame = glm::transpose(orient);      // rot -> this frame
    glm::dvec3 posRot = orient * pos + offset;              // this frame -> rot
    if(glm::length2(posRot) <= 0.0) {
        printf("error: --aero-sweep: the hull sits at %s's centre, where there is no "
               "local vertical to pose against\n", v->m_parent->name.c_str());
        return 1;
    }
    const glm::dvec3 radial = glm::normalize(posRot);
    const glm::dvec3 up = toFrame * radial;
    glm::dvec3 nose = v->attitudeBasis()[2];
    nose -= up * glm::dot(nose, up);
    if(glm::length2(nose) < 1e-9) {
        // Nose already vertical (a rocket on a pad): any horizontal will do -- the
        // sweep is about hull-to-flow angle, not which compass direction it came from.
        nose = glm::cross(up, glm::dvec3(0.0, 1.0, 0.0));
        if(glm::length2(nose) < 1e-9) {
            nose = glm::cross(up, glm::dvec3(1.0, 0.0, 0.0));
        }
    }
    nose = glm::normalize(nose);
    const glm::dmat3 rot = faceAlong(nose, up);
    v->placeShipAtCom(pos, rot);
    v->setVelocity(glm::dvec3(0.0));

    /* A posed polar measures a NON-ROTATING hull: every part's flow carries the hull's
       angular velocity (localFlow's `w`), so a hull arriving spinning meets air at an
       angle its row does not report -- aoa=/beta_ are COM quantities and stay exact while
       the per-panel flow underneath them moves. Clear the arrival spin (asserted, and its
       value printed in the banner) so a --sweep-rate row reports the rate it ASKED for. */
    const double spawnSpinDeg = glm::degrees(glm::length(v->hullAngVel()));
    SetAngVelocity(v->hull, glm::dvec3(0.0));
    assert(glm::length2(v->hullAngVel()) == 0.0);

    /* The altitude ask is ABSOLUTE -- the hull moves along the body radial to
       seaLevelRadius() + ask, the same ruler the pass reads -- never a delta against
       lastDragAlt: on an airless body that is never written, so a delta teleports the
       hull and then quotes the number it teleported. */
    if(!std::isnan(args.sweep_alt)) {
        const double rAsk = v->m_parent->seaLevelRadius() + args.sweep_alt;
        if(rAsk <= 0.0) {
            printf("error: --sweep-alt %.1f m is inside %s (its datum sits %.1f m from "
                   "the centre)\n", args.sweep_alt, v->m_parent->name.c_str(),
                   v->m_parent->seaLevelRadius());
            return 1;
        }
        posRot = radial * rAsk;
        pos = toFrame * (posRot - offset);
        v->placeShipAtCom(pos, rot);
        // Below the authored peaks is still air the model bills (#245), but the pass
        // is terrain-blind, so the row cannot see the mountain around the hull.
        const double peaks = v->m_parent->surface.authoredPeak();
        if(args.sweep_alt < peaks) {
            printf("[asweep] note: posed at %.1f m asl, under %s's authored relief of "
                   "%.0f m -- the aero pass is terrain-blind, so this polar describes a "
                   "hull inside the mountains\n",
                   args.sweep_alt, v->m_parent->name.c_str(), peaks);
        }
    }

    /* The tick loop re-assigns drag_cd every substep and the sweep never enters it, so
       the flag would otherwise be accepted and silently ignored: the pass bills through
       the member. At 0 the pass returns before it resolves the air, so there is no
       polar to print and the error below would blame the body for the user's dial. */
    if(args.drag_cd <= 0.0) {
        printf("error: --aero-sweep with --drag-cd %.1f bills nothing: the aero pass "
               "returns before measuring the air, so there is no polar to print. Leave "
               "the multiplier above 0 and sweep a hull whose parts do the billing\n",
               args.drag_cd);
        return 1;
    }
    v->drag_cd = args.drag_cd;
    /* Same trap one knob over: the tick loop syncs --hull-lift-scale onto ships and the
       sweep never enters it. Unlike --drag-cd, 0 is worth sweeping -- that is the
       wings-only half of the A/B this tool is for. */
    v->hull_lift_scale = args.hull_lift_scale;

    /* Prime the pass so it resolves this point's air -- rho, temperature, and the
       sound speed Mach divides by -- before anything asks for a speed. */
    auto prime = [&]() { v->applyAeroForce(1.0 / 60.0, g.sun); };
    prime();
    if(!v->m_parent->surface.atmosphere.physical()) {
        printf("error: --aero-sweep: %s has no physical atmosphere, so there is no air "
               "to blow through this hull\n", v->m_parent->name.c_str());
        return 1;
    }
    const double rho0 = v->airDensityAtCom();
    if(!(rho0 > 0.0) || !(v->lastAirA > 0.0)) {
        printf("error: --aero-sweep: no air to bill at %.1f m asl on %s "
               "(rho=%.4g kg/m3) -- a lower --sweep-alt, or a body with air\n",
               v->lastDragAlt, v->m_parent->name.c_str(), rho0);
        return 1;
    }

    /* The air's own velocity at this point -- co-rotation plus the authored wind, from
       the same helper the pass uses. Subtracting it is what makes an asked mach an
       air-relative mach rather than a ground speed (#97). */
    glm::dvec3 p2(0.0), vnow(0.0);
    v->comStateIn(v->frame, p2, vnow);
    const glm::dvec3 airVel = vnow - v->airRelativeVel(p2);

    /* A name with no directory goes under the data dir, the project's rule for anything
       the run writes (#662): the alternative is a CSV in whoever's cwd happened to be
       the install tree. A path with a slash is taken as written -- typing one is an
       instruction. */
    std::string csvPath = args.sweep_out;
    if(!csvPath.empty() && csvPath.find_first_of("/\\") == std::string::npos) {
        datadir::make_dir(datadir::sweeps());
        csvPath = datadir::sweeps() + "/" + csvPath;
    }
    std::ofstream csv;
    if(!csvPath.empty()) {
        csv.open(csvPath);
        if(!csv) {
            printf("error: --aero-sweep: cannot write %s\n", csvPath.c_str());
            return 1;
        }
        /* Nine significant digits, not a stream's six: the file is for arithmetic (a
           reader divides ClA by A=, or checks q against 1/2 rho (mach x airA)^2), and
           at six that last identity fails on its own rounding. */
        csv.precision(9);
    }

    printf("[asweep] hull=\"%s\" body=%s alt_asl=%.1f m posed=level spin=%g->0 deg/s "
           "plates=trim bill=exact drag_cd=%.2f hull_lift_scale=%.2f "
           "mach=[%s] alpha=[%s] beta=[%s] rate=[%s] "
           "airA=%.2f m/s rho=%.5g kg/m3 "
           "air=[%+.2f %+.2f %+.2f] m/s\n",
           v->displayName().c_str(), v->m_parent->name.c_str(), v->lastDragAlt,
           spawnSpinDeg, args.drag_cd, args.hull_lift_scale,
           args.sweep_mach.c_str(), args.sweep_alpha.c_str(),
           args.sweep_beta.c_str(), args.sweep_rate.c_str(), v->lastAirA, rho0,
           airVel.x, airVel.y, airVel.z);
    if(csv) {
        csv << "# aero-sweep hull=" << v->displayName()
            << " body=" << v->m_parent->name << " alt_asl=" << v->lastDragAlt
            << " posed=level spin=" << spawnSpinDeg << "->0 deg/s"
            << " plates=trim bill=exact"
            << " drag_cd=" << v->drag_cd << " hull_lift_scale=" << v->hull_lift_scale
            << "\n"
            << "# POSED polar: the hull is not holding these angles and no stability is\n"
            << "# implied -- e2e/aoa_polar.py is the flown one, and tests/test_aerosweep.cpp\n"
            << "# is the unit bench's hand-built hull in a made-up airmass. L is the signed\n"
            << "# lift along liftDirection() (the hull's up side with the flow component\n"
            << "# removed, so the curve crosses zero at the zero-lift angle; inside +-90 of\n"
            << "# alpha, where that direction has a side at all). Lflow/Ld are the\n"
            << "# --drag-log's flow-plane split, where L is a magnitude.\n"
            << "# CdA=/ClA= are D/q and L/q in m2; divide by the hull's A= for a coefficient.\n"
            << "# bill=exact: every row projects its own angle. In flight the same bill is\n"
            << "# cached per flow direction at 5 deg nodes and blended between them, which is\n"
            << "# the right trade under thrust and a wrong one for a polar -- between nodes it\n"
            << "# reports its neighbours, not the angle the row is labelled with (#473, #1367).\n"
            << "# bill=exact does not make a whole row mirror-symmetric: Induced= still breaks\n"
            << "# beta -> -beta at some angles (xr2, alpha 0: 0.0808 at -3 against 0.1533 at +3)\n"
            << "# with every silhouette column identical underneath it. That is #1367.\n"
            << "# '-' means the pass refused to score the flow: aoa/beta/Cd/A/SideCdA/\n"
            << "# BodyCdA/CpL/SideCp/SideArm/BodyCp/BodyArm/CpLArm/FormArm dash there, while\n"
            << "# Profile/Induced/CLa/SM/FormCp -- bills the parts paid outside that gate --\n"
            << "# stay numbers.\n"
            << "# SideCp=/BodyCp= are metres along the NOSE from the COM (+ ahead); the Arm\n"
            << "# columns are each family's torque over its own force -- the length that\n"
            << "# torque was bought with (#1373). A chined hull's lift lever points mostly\n"
            << "# off the nose (liftbody_4m: 0.0225 m along it against 0.0437 m in the flow\n"
            << "# plane), so a small Cp is not an arm reading zero. The two do not bracket\n"
            << "# each other: they agree when the offset lies across that family's force and\n"
            << "# separate with attitude (the one-hull fixture in tests/test_aerosweep.cpp,\n"
            << "# alpha -60: BodyCp -1.00 against BodyArm 0.19). Arm x q x the family's CdA\n"
            << "# column is that family's share of tauP whenever its parts push the same way\n"
            << "# AND one q covers them -- a rate_ask row gives each part its own sweep flow\n"
            << "# (#483), which is the other way the product can miss. Arm DASHES where the\n"
            << "# family has no line of action to quote at all -- a bill that is only\n"
            << "# sum-order residue, or less than half of it surviving as a net force (xr2\n"
            << "# at alpha 0 / beta 0 / rate +1: 0.595 m2 billed against 0.262 m2 net, and\n"
            << "# the quotient would read 8.39 m beside SideCp -1.91). A printed 0.00 is\n"
            << "# then what it says: that family's torque is nil against its own force.\n"
            << "# CpLArm=/FormArm= are that lever for the two axial columns (#1387): CpLArm\n"
            << "# over the hull union force alone, FormArm over union force plus every part's\n"
            << "# planform drag. This family's force points ALONG the flow, so the station is\n"
            << "# mostly the offset that turns nothing: the xr2 polar reads CpL +4.72 against\n"
            << "# CpLArm 0.178 (FormCp 3.77 against FormArm 0.113), and CpL is that same\n"
            << "# 4.7189026 on every rate_ask row of a pose -- at alpha 0 the lever is 0.178\n"
            << "# at rate 0, 0.062 at 1, 0.301 at 2, 0.770 at 4, which is #486's hull damping\n"
            << "# and the station never shows it. The tanker's polar separates the other way at\n"
            << "# alpha 60: CpL +0.0370 against CpLArm 0.244, where the family buys 20 238 of\n"
            << "# that row's 28 048 N m of pitch off 83 kN of force. Across that grid (mach\n"
            << "# 0.25, beta 0, alpha 0..90 in steps of 15) at rate 0 and from alpha 15 up it\n"
            << "# buys 43..84% of tauP off a lever of 0.045..0.244 m -- a bigger share than the\n"
            << "# xr2 pays for a lever of the same order, because the tanker's hull is the whole\n"
            << "# ship. Its alpha 0 rows sit outside both ranges: head-on it prints CpL\n"
            << "# +0.2076 beside a 4.25e-11 lever and a tauP of 2.5e-06. A hull with no lifting\n"
            << "# or steering surface bills the two axial\n"
            << "# families as one, so its two Arm columns print the same number; a ship whose\n"
            << "# wings pay planform drag splits them. Same floors, same dash rule.\n"
            << "# tauP over |F| mixes drag, surface lift and hull normal force into one\n"
            << "# number, which is what these columns replace.\n"
            << "# rate_ask [rad/s] is the pitch rate the row was posed at. Every part's flow\n"
            << "# is built from the COM flow plus that part's own sweep, w x r (drag.h's\n"
            << "# localFlow, #483), so a rate row is the only way a POSED polar can see the\n"
            << "# aerodynamic rate damping that a flown hull shows merely as a decaying\n"
            << "# oscillation: take tauP between two rows differing only in rate_ask -- a\n"
            << "# slope opposite in sign to the rate opposes the spin, which is damping.\n"
            << "# rate_ask 0 leaves every other column exactly as this tool always wrote it.\n"
            << "mach,alpha_ask,beta_ask,mach_read,aoa_read,beta_read,q,rho,airA,alt_asl,"
            << "F,D,L,Lflow,Ld,CdA,ClA,tauR,tauP,tauY,Cd,A,Profile,Induced,SideCdA,BodyCdA,"
            << "Chute,CLa,SM,CpL,FormCp,aero_vecs,force_vecs,dF,dTau,rate_ask,"
            << "SideCp,SideArm,BodyCp,BodyArm,CpLArm,FormArm\n";
    }

    const double kRad = std::numbers::pi / 180.0;
    /* attitudeBasis()[0] is the PORT column and the law measures its angles against the
       pilot's RIGHT (drag.h), so flowDirection is handed -rot[0]: get that sign wrong and
       every magnitude stays plausible while beta mirrors (#1225). */
    const glm::dvec3 right = -rot[0];
    /* The rate axis and the tauP= axis are deliberately the SAME vector (tauP= projects
       onto attitudeBasis()[0] == rot[0]), so two rows differing only in rate_ask give a
       damping derivative with no frame conversion or sign convention of their own. */
    const glm::dvec3 pitchAxis = rot[0];
    /* Each grid point is its own substep and so opens with the boundary the tick loop
       uses: without it lastForceVecs accumulates across the sweep and the closure row
       compares THIS point's total against every point's sum. */
    v->recordForceVecs = true;
    int points = 0;
    for(double mach : machs) {
        for(double beta : betas) {
            for(double alpha : alphas) {
                for(double rate : rates) {
                    assert(v->lastAirA > 0.0);   // checked above; nothing here moves the hull
                    const double V = mach * v->lastAirA;
                    const double ar = alpha * kRad;
                    const double br = beta * kRad;
                    /* The law's OWN inverse, not a hand-built spherical composition: a
                       nose-then-beta-then-alpha vector only agrees at beta 0, while
                       flowDirection() is drag.h's inverse of exactly those two angles, so
                       the asked angle IS the billed angle at any beta. */
                    const glm::dvec3 vdir = flowDirection(ar, br, right, up, nose);
                    if(glm::length2(vdir) < 1e-12) {
                        printf("error: --sweep-alpha %.1f, --sweep-beta %.1f have no flow "
                               "direction (the +-90 corner where both angles are tangent "
                               "at once)\n", alpha, beta);
                        return 1;
                    }
                    v->setVelocity(airVel + V * vdir);
                    /* THE RATE THIS ROW IS POSED AT. The pose does not move -- aoa=/beta_
                       are COM quantities -- but the flow at every part does: a turning hull
                       carries each part through the air at w x r, which is where the game's
                       pitch damping lives (nothing authors a -k.w term; #483). */
                    SetAngVelocity(v->hull, rate * pitchAxis);
                    /* BILL AT THIS ANGLE, not at the angle the chart remembers. In flight the
                       silhouette bill is cached per flow direction at 5 deg nodes and blended
                       between them (drag.h, #473): right under thrust, wrong for a polar, where
                       a point between nodes reports two OTHER angles and the visit order decides
                       which rows come out blended. So invalidate the chart per point. */
                    v->aeroSil.invalidate();
                    v->beginForceRecordSubstep();
                    prime();

                    /* The ledger closure: the per-force list the record keeps against the
                       ship-level pair the pass published, as --force-log's header reports. */
                    glm::dvec3 sumF(0.0), sumT(0.0);
                    int aeroN = 0, vecsN = 0;
                    for(const Vehicle::ForceVec &fv : v->lastForceVecs) {
                        vecsN++;
                        if(!Vehicle::forceKindIsAero(fv.kind)) { continue; }
                        sumF += fv.vec;
                        sumT += glm::cross(fv.pos, fv.vec);
                        aeroN++;
                    }
                    const double q = v->lastDynPressure;
                    const double D = v->lastFlowDrag;
                    const double Lflow = v->lastFlowLift;
                    /* A POLAR NEEDS A SIGNED LIFT and lastFlowLift is a magnitude (right for
                       --drag-log, where a fin's side force sits in it too); printed as ClA it
                       turns the lift curve into a V at alpha 0. So project on liftDirection(),
                       the direction the pass itself bills each surface's lift against (drag.h)
                       -- the hull's up axis with its flow component removed, zero where that
                       degenerates rather than a guessed side. */
                    const glm::dvec3 liftDir = liftDirection(V * vdir, rot[0], rot[2]);
                    const double L = glm::dot(v->lastAeroForce, liftDir);
                    const glm::dmat3 b = v->attitudeBasis();
                    const glm::dvec3 tau = v->lastAeroTorque;
                    const double tauR = glm::dot(tau, b[2]);
                    const double tauP = glm::dot(tau, b[0]);
                    const double tauY = glm::dot(tau, b[1]);
                    const bool aoaOk = v->lastDragAlphaValid;
                    const bool betaOk = v->lastDragBetaValid;
                    const bool ldOk = D > 1e-9;

                    char bAoa[32], bBeta[32], bLd[32], bSM[32], bCpL[32], bCdA[32],
                         bClA[32], bCd[32], bArea[32], bSide[32], bBody[32],
                         bSideCp[32], bSideArm[32], bBodyCp[32], bBodyArm[32],
                         bCpLArm[32], bFormArm[32];
                    /* Which cells dash is the PASS's refusal set, not the hull's: bills computed
                       inside `if(lastDragAlphaValid)` read 0 because that block never ran, so
                       they dash; Profile/Induced/CLa/SM/Chute/FormCp are struck outside the gate
                       at a flow that exists and print. A 0.000 beside a real value is #726. */
                    printf("[asweep] mach=%.3f alpha=%+.1f deg beta=%+.1f deg "
                           "rate=%+.3f rad/s "
                           "aoa=%s deg beta_=%s deg q=%.2f Pa airA=%.2f m/s "
                           "|v_air|=%.2f m/s "
                           "|F|=%.2f N D=%.2f N L=%.2f N Lflow=%.2f N Ld=%s "
                           "CdA=%s m2 ClA=%s m2 "
                           "|tau|=%.2f Nm tauR=%+.2f tauP=%+.2f tauY=%+.2f "
                           "Cd=%s A=%s m2 Profile=%.3f Induced=%.2f SideCdA=%s "
                           "BodyCdA=%s Chute=%.2f CLa=%.2f SM=%s CpL=%s FormCp=%+.2f "
                           "aero_vecs=%d force_vecs=%d dF=%.3f N dTau=%.3f Nm "
                           "SideCp=%s SideArm=%s BodyCp=%s BodyArm=%s CpLArm=%s FormArm=%s\n",
                           mach, alpha, beta, rate,
                           aoaOk ? deg(bAoa, sizeof bAoa, v->lastDragAlpha) : "-",
                           betaOk ? deg(bBeta, sizeof bBeta, v->lastDragBeta) : "-",
                           q, v->lastAirA,
                           v->lastAirV,
                           glm::length(v->lastAeroForce), D, L, Lflow,
                           ldOk ? num(bLd, sizeof bLd, Lflow / D, 3) : "-",
                           q > 1e-9 ? num(bCdA, sizeof bCdA, D / q, 4) : "-",
                           q > 1e-9 ? num(bClA, sizeof bClA, L / q, 4) : "-",
                           glm::length(tau), tauR, tauP, tauY,
                           aoaOk ? num(bCd, sizeof bCd, v->lastDragCd, 3) : "-",
                           aoaOk ? num(bArea, sizeof bArea, v->lastDragArea, 2) : "-",
                           v->lastSurfCdA, v->lastInducedCdA,
                           aoaOk ? num(bSide, sizeof bSide, v->lastSideCdA, 3) : "-",
                           aoaOk ? num(bBody, sizeof bBody, v->lastBodyCdA, 3) : "-",
                           v->lastChuteCdA, v->lastLiftSlope,
                           v->lastStaticValid
                               ? signedNum(bSM, sizeof bSM, v->lastStaticMargin, 2) : "-",
                           aoaOk ? signedNum(bCpL, sizeof bCpL, v->lastCpLever, 2) : "-",
                           v->lastFormCpLever,
                           aeroN, vecsN,
                           glm::length(sumF - v->lastAeroForce),
                           glm::length(sumT - v->lastAeroTorque),
                           /* #1373: the arm columns beside the signed stations -- tauP/|F| mixes
                              drag, surface lift and the hull's own normal force into one number.
                              The Cp pair dashes with aoa (the pass computes them inside the same
                              alpha gate); the Arm pair dashes there AND wherever its family has
                              no line of action to quote. The CSV's head legend says what each
                              means and where their product with q stops being tauP's ledger. */
                           aoaOk ? signedNum(bSideCp, sizeof bSideCp,
                                             v->lastSideCpLever, 2) : "-",
                           aoaOk && v->lastSideArmValid
                               ? num(bSideArm, sizeof bSideArm,
                                     v->lastSideArm, 2) : "-",
                           aoaOk ? signedNum(bBodyCp, sizeof bBodyCp,
                                             v->lastBodyCpLever, 2) : "-",
                           aoaOk && v->lastBodyArmValid
                               ? num(bBodyArm, sizeof bBodyArm,
                                     v->lastBodyArm, 2) : "-",
                           /* #1387: the axial family's two. FormArm genuinely needs this branch:
                              the surfaces' planform force is billed OUTSIDE the pass's alpha
                              gate, so on a refused row it would carry a real lever. CpLArm needs
                              no help -- A_ship is zeroed the moment the pass refuses the angle,
                              so lastCpLArmValid is already false. Both dash on their own floors:
                              a lever whose force is absent is the number that gets quoted wrong. */
                           aoaOk && v->lastCpLArmValid
                               ? num(bCpLArm, sizeof bCpLArm,
                                     v->lastCpLArm, 2) : "-",
                           aoaOk && v->lastFormArmValid
                               ? num(bFormArm, sizeof bFormArm,
                                     v->lastFormArm, 2) : "-");

                    if(csv) {
                        /* One absence policy for the whole file: a value the pass refuses to
                           measure writes "-", never the 0 a real reading also writes (#726).
                           Unlike stdout, the file has no dash beside it to say which happened. */
                        auto cell = [&csv](bool ok, double val) {
                            if(!ok) { csv << "-"; return; }
                            csv << val;
                        };
                        /* Same columns in the same order as the [asweep] row above; the file adds
                           rho and alt_asl and leaves out |v_air| and |tau| (lastAirV and the
                           length of the tau triple already there) -- if a column lands in one
                           rendering it belongs in the other. rate_ask is the exception: appended
                           at the end for a reader of the older header, and exempt from the dash
                           policy because a row that asked for no rate says 0. */
                        csv << mach << "," << alpha << "," << beta << ",";
                        csv << v->lastAirV / v->lastAirA << ",";   // mach_read: the law's |v_rel| / airA
                        cell(aoaOk, glm::degrees(v->lastDragAlpha));  csv << ",";
                        cell(betaOk, glm::degrees(v->lastDragBeta));  csv << ",";
                        csv << q << "," << v->lastDragRho << ",";
                        /* The sound speed this row's Mach was divided by, per row rather than
                           only in the banner: on a LAYERED body it is not constant with
                           altitude, and the body's air can be asked not to exist at all. */
                        csv << v->lastAirA << "," << v->lastDragAlt << ",";
                        csv << glm::length(v->lastAeroForce) << "," << D << "," << L << "," << Lflow << ",";
                        cell(ldOk, Lflow / D);                          csv << ",";
                        cell(q > 1e-9, D / q);                          csv << ",";
                        cell(q > 1e-9, L / q);                          csv << ",";
                        csv << tauR << "," << tauP << "," << tauY << ",";
                        cell(aoaOk, v->lastDragCd); csv << ",";
                        cell(aoaOk, v->lastDragArea); csv << ",";
                        /* Profile and Induced are bills the per-part loop computes outside the
                           alpha gate, so they are numbers even where the angle is dashed. */
                        csv << v->lastSurfCdA << ",";
                        csv << v->lastInducedCdA << ",";
                        cell(aoaOk, v->lastSideCdA); csv << ",";
                        cell(aoaOk, v->lastBodyCdA); csv << ",";
                        csv << v->lastChuteCdA << ",";
                        csv << v->lastLiftSlope << ",";
                        cell(v->lastStaticValid, v->lastStaticMargin); csv << ",";
                        cell(aoaOk, v->lastCpLever);                    csv << ",";
                        csv << v->lastFormCpLever << ",";
                        csv << aeroN << "," << vecsN << ",";
                        csv << glm::length(sumF - v->lastAeroForce) << ",";
                        csv << glm::length(sumT - v->lastAeroTorque) << ",";
                        csv << rate << ",";
                        /* #1373's four, appended last for a reader of the old header; they dash
                           with aoa and the Arm pair dashes again on its own floor, as above. */
                        cell(aoaOk, v->lastSideCpLever); csv << ",";
                        cell(aoaOk && v->lastSideArmValid, v->lastSideArm); csv << ",";
                        cell(aoaOk, v->lastBodyCpLever); csv << ",";
                        cell(aoaOk && v->lastBodyArmValid, v->lastBodyArm); csv << ",";
                        /* #1387's two, same place at the end of the row and the same aoa test
                           (see the [asweep] row above for which of the two needs it). */
                        cell(aoaOk && v->lastCpLArmValid, v->lastCpLArm); csv << ",";
                        cell(aoaOk && v->lastFormArmValid, v->lastFormArm);
                        csv << "\n";
                    }
                    points++;
                }
            }
        }
    }
    v->recordForceVecs = false;
    v->setVelocity(glm::dvec3(0.0));
    if(args.sweep_out.empty()) {
        printf("[asweep] %d points, hull=\"%s\", posed at %.1f m asl on %s\n",
               points, v->displayName().c_str(), v->lastDragAlt,
               v->m_parent->name.c_str());
    } else {
        printf("[asweep] %d points, hull=\"%s\", posed at %.1f m asl on %s, csv=%s\n",
               points, v->displayName().c_str(), v->lastDragAlt,
               v->m_parent->name.c_str(), csvPath.c_str());
    }
    return 0;
}
