#include "aerosweep.h"

#include <cctype>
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
#include "game.h"
#include "vehicle.h"

/* A WIND TUNNEL, NOT A FLIGHT. The hull is posed once -- level, wings up, at the
   spot --startship chose (or --sweep-alt) -- and then the air moves: each grid
   point sets the air-relative velocity to mach x sound-speed at the asked angles
   and bills exactly one applyAeroForce(). That is the whole instrument, and what
   it is NOT has to be in the same breath as what it is:

   * POSED, not trimmed. The hull is not holding the angle on its own and nothing
     about stability is implied by a row. A flown polar -- elevator trim swept, the
     hull finding its own zero-moment angle, every row moment-balanced -- is
     e2e/aoa_polar.py, and the two answer different questions. The control plates
     here sit where a fresh ship leaves them: neutral plus whatever trim is authored.
   * AIR-relative. Mach is divided by the sound speed the pass itself resolves at
     that point, and the velocity is set AFTER subtracting the air's own motion
     (co-rotation plus authored wind), so 0.9 means Mach 0.9 through the air, not a
     ground speed. Kerbin flying-low is the case that would otherwise lie: |v| reads
     2412 m/s while the air only ever feels 2112-2251 (the scenario comment in
     vehicle.cpp's bed code).
   * SELF-AUDITING. Each row carries the same ledger closure --force-log's header
     reports -- the sum over the recorded aero vectors against lastAeroForce /
     lastAeroTorque -- so a polar printed off a hull whose record is broken says so
     instead of quietly shipping the wrong curve.

Angle convention, since it is the one thing a reader will try to read straight off:
the asked alpha rotates the FLOW below the nose (so + = nose above the flow, which
is what Vehicle::lastDragAlpha means) and the asked beta rotates it across, toward
the pilot's right. Every row prints the law's OWN readback (aoa= / beta_=, dashed
when AeroFrame says the flow is not scorable), so a sign error here cannot hide --
it would show as ask and read disagreeing, not as a plausible-looking curve. */

/* Dashed-on-request formatting, the #726 doctrine: "-" for a value the pass itself
   refuses to measure, never the 0 that a real reading also prints. */
static const char *num(char *buf, size_t n, double v, int prec) {
    std::snprintf(buf, n, "%.*f", prec, v);
    return buf;
}

static const char *signedNum(char *buf, size_t n, double v, int prec) {
    std::snprintf(buf, n, "%+.*f", prec, v);
    return buf;
}

// An angle the law measured, in degrees, with the sign it measured it.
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
        out.push_back(std::stod(tok));   // throws; the caller turns it into an error row
    }
    return out;
}

int runAeroSweep(Game &g, const GameArgs &args) {
    Vehicle *v = g.ship;
    if(v == nullptr) {
        printf("error: --aero-sweep needs an active ship: pass "
               "--startship NAME,file,body,scenario\n");
        return 1;
    }
    if(v->m_parent == nullptr || v->frame == nullptr) {
        printf("error: --aero-sweep needs the ship sitting on a body in a frame\n");
        return 1;
    }

    std::vector<double> alphas, betas, machs;
    try {
        alphas = parseList(args.sweep_alpha);
        betas = parseList(args.sweep_beta);
        machs = parseList(args.sweep_mach);
    } catch(const std::exception &) {
        printf("error: --sweep-mach/--sweep-alpha/--sweep-beta want comma lists of "
               "numbers (got mach=\"%s\" alpha=\"%s\" beta=\"%s\")\n",
               args.sweep_mach.c_str(), args.sweep_alpha.c_str(),
               args.sweep_beta.c_str());
        return 1;
    }
    if(machs.empty() || alphas.empty() || betas.empty()) {
        printf("error: --aero-sweep grids are empty; a grid needs at least one value\n");
        return 1;
    }
    for(double m : machs) {
        if(!(m > 0.0)) {
            printf("error: --sweep-mach wants speeds above 0 -- a hull at rest in air "
                   "bills nothing and the pass returns before touching a part\n");
            return 1;
        }
    }

    /* Pose once for the whole sweep, and pose it LEVEL: the spawn's heading kept,
       its pitch and roll taken out. A hull parked nose-up on a pad would otherwise
       sweep alpha about a nose pointing at the sky, and the airframe's lateral
       axis -- the one CpL and SM are quoted along -- would tilt with it.
       `up` is radial, which is the local vertical in a body-centred frame S. A
       building-bubble frame's origin is NOT the body centre, and that is the one
       case this pose gets wrong; nobody sweeps a hull parked inside a building, and
       the readback rows would show the disagreement rather than hide it. */
    glm::dvec3 pos(0.0), vel(0.0);
    v->comStateIn(v->frame, pos, vel);
    const glm::dvec3 up = glm::normalize(pos);
    glm::dvec3 nose = v->attitudeBasis()[2];
    nose -= up * glm::dot(nose, up);
    if(glm::length2(nose) < 1e-9) {
        // Nose already vertical (a rocket on a pad): any horizontal will do. The
        // sweep is about the angle between hull and flow, not about which compass
        // direction that flow came from.
        nose = glm::cross(up, glm::dvec3(0.0, 1.0, 0.0));
        if(glm::length2(nose) < 1e-9) {
            nose = glm::cross(up, glm::dvec3(1.0, 0.0, 0.0));
        }
    }
    nose = glm::normalize(nose);
    const glm::dmat3 rot = faceAlong(nose, up);
    v->placeShipAtCom(pos, rot);
    v->setVelocity(glm::dvec3(0.0));

    /* Prime the pass so it resolves this point's air -- rho, temperature, and the
       sound speed Mach divides by -- before anything asks for a speed. The altitude
       ask comes next and needs the datum the pass itself uses: shift by the
       difference against lastDragAlt (alt_asl) rather than against |pos| minus a
       radius guessed here, or the sweep would sit somewhere other than where the
       row says it does. */
    /* Each grid point is its own substep, so each one opens with the boundary the
       tick loop uses. Without it lastForceVecs accumulates across the sweep and the
       closure row compares THIS point's total against every point's sum -- which is
       exactly how the first run read (dF grew by the previous row's |F| each step). */
    v->recordForceVecs = true;
    auto prime = [&]() {
        v->beginForceRecordSubstep();
        v->applyAeroForce(1.0 / 60.0, g.sun);
    };
    prime();
    if(args.sweep_alt >= 0.0) {
        const double dAlt = args.sweep_alt - v->lastDragAlt;
        pos += up * dAlt;
        v->placeShipAtCom(pos, rot);
        prime();
    }
    const double rho0 = v->airDensityAtCom();
    if(!(rho0 > 0.0) || !(v->lastAirA > 0.0)) {
        printf("error: --aero-sweep: no air to bill at %.1f m asl on %s "
               "(rho=%.4g kg/m3) -- spawn lower or pass --sweep-alt\n",
               v->lastDragAlt, v->m_parent->name.c_str(), rho0);
        return 1;
    }

    /* The air's own velocity at this point -- co-rotation plus the authored wind,
       from the same helper the pass uses. Subtracting it is what makes an asked
       mach an air-relative mach on a spinning body (#97) or a windy one (#688). */
    glm::dvec3 p2(0.0), vnow(0.0);
    v->comStateIn(v->frame, p2, vnow);
    const glm::dvec3 airVel = vnow - v->airRelativeVel(p2);

    /* Where the polar lands. A name with no directory goes under the data dir, the
       project's rule for anything the run writes (#662's traces set the pattern): the
       alternative is a CSV in whoever's cwd happened to be the install tree. A path
       with a slash in it is taken as written, because typing one is an instruction. */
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
        /* Nine significant digits, not the six a stream gives by default. The file is
           for arithmetic -- a reader divides ClA by A=, or checks q against
           1/2 rho (mach x airA)^2 -- and at six digits that last identity fails by
           1e-5 on its own rounding, which reads as an instrument error. */
        csv.precision(9);
    }

    printf("[asweep] hull=\"%s\" body=%s alt_asl=%.1f m posed=level plates=trim "
           "mach=[%s] alpha=[%s] beta=[%s] airA=%.2f m/s rho=%.5g kg/m3 "
           "air=[%+.2f %+.2f %+.2f] m/s\n",
           v->displayName().c_str(), v->m_parent->name.c_str(), v->lastDragAlt,
           args.sweep_mach.c_str(), args.sweep_alpha.c_str(),
           args.sweep_beta.c_str(), v->lastAirA, rho0,
           airVel.x, airVel.y, airVel.z);
    if(csv) {
        csv << "# aero-sweep hull=" << v->displayName()
            << " body=" << v->m_parent->name << " alt_asl=" << v->lastDragAlt
            << " posed=level plates=trim\n"
            << "# POSED polar: the hull is not holding these angles and no stability is\n"
            << "# implied -- e2e/aoa_polar.py is the flown one. L is the signed lift on the\n"
            << "# flow normal (positive on the hull's up side, so the curve crosses zero);\n"
            << "# Lflow/Ld are the --drag-log's flow-plane split, where L is a magnitude.\n"
            << "# CdA=/ClA= are D/q and L/q in m2; divide by the hull's A= for a coefficient.\n"
            << "mach,alpha_ask,beta_ask,mach_read,aoa_read,beta_read,q,rho,airA,alt_asl,"
            << "F,D,L,Lflow,Ld,CdA,ClA,tauR,tauP,tauY,Cd,A,Profile,Induced,SideCdA,BodyCdA,"
            << "Chute,CLa,SM,CpL,FormCp,aero_vecs,force_vecs,dF,dTau\n";
    }

    const double kRad = std::numbers::pi / 180.0;
    const glm::dvec3 right = -rot[0];   // attitudeBasis()[0] is the PORT column
    int points = 0;
    for(double mach : machs) {
        for(double beta : betas) {
            for(double alpha : alphas) {
                const double V = mach * v->lastAirA;
                const double ar = alpha * kRad;
                const double br = beta * kRad;
                /* +alpha puts the FLOW below the nose, so the nose reads above the
                   flow -- the sign Vehicle::lastDragAlpha uses. +beta swings the flow
                   across toward the pilot's right. */
                const glm::dvec3 vdir =
                    std::cos(ar) * (std::cos(br) * nose + std::sin(br) * right)
                    - std::sin(ar) * up;
                v->setVelocity(airVel + V * vdir);
                prime();

                /* The ledger closure, the same arithmetic --force-log's header
                   reports: the per-force list the record keeps, against the
                   ship-level pair the pass published. */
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
                /* A POLAR NEEDS A SIGNED LIFT, and lastFlowLift is not one: it is the
                   magnitude of the perpendicular remainder (the --drag-log's L, and the
                   right thing there -- with sideslip a fin's side force sits in it too).
                   Printed as ClA that turns the lift curve into a V at alpha 0. So the
                   lift here is signed against the flow normal the sweep itself built:
                   wUp = cos(a) x up + sin(a) x (the asked flow bearing), which is
                   perpendicular to the velocity it just set for any beta, lies on the
                   hull's UP side, and is exactly `up` at alpha 0. That is what makes the
                   curve cross zero at the airframe's zero-lift angle instead of bouncing
                   off it. Lflow= keeps the log's split beside it, and Ld= stays the log's
                   ratio (#694) so the two instruments still agree where they overlap. */
                const glm::dvec3 horiz = std::cos(br) * nose + std::sin(br) * right;
                const glm::dvec3 wUp = std::cos(ar) * up + std::sin(ar) * horiz;
                const double L = glm::dot(v->lastAeroForce, wUp);
                const glm::dmat3 b = v->attitudeBasis();
                const glm::dvec3 tau = v->lastAeroTorque;
                const double tauR = glm::dot(tau, b[2]);
                const double tauP = glm::dot(tau, b[0]);
                const double tauY = glm::dot(tau, b[1]);
                const bool aoaOk = v->lastDragAlphaValid;
                const bool betaOk = v->lastDragBetaValid;
                const bool ldOk = D > 1e-9;

                char bAoa[16], bBeta[16], bLd[16], bProf[16], bInd[16], bCLa[16],
                     bSM[16], bCpL[16], bQ[16], bCdA[16], bClA[16], bAirA[16];
                printf("[asweep] mach=%.3f alpha=%+.1f deg beta=%+.1f deg "
                       "aoa=%s deg beta_=%s deg q=%s Pa airA=%s m/s "
                       "|v_air|=%.2f m/s "
                       "|F|=%.2f N D=%.2f N L=%.2f N Lflow=%.2f N Ld=%s "
                       "CdA=%s m2 ClA=%s m2 "
                       "|tau|=%.2f Nm tauR=%+.2f tauP=%+.2f tauY=%+.2f "
                       "Cd=%.3f A=%.2f m2 Profile=%s Induced=%s SideCdA=%.3f "
                       "BodyCdA=%.3f Chute=%.2f CLa=%s SM=%s CpL=%s FormCp=%+.2f "
                       "vecs=%d aero=%d dF=%.3f N dTau=%.3f Nm\n",
                       mach, alpha, beta,
                       aoaOk ? deg(bAoa, sizeof bAoa, v->lastDragAlpha) : "-",
                       betaOk ? deg(bBeta, sizeof bBeta, v->lastDragBeta) : "-",
                       num(bQ, sizeof bQ, q, 2),
                       v->lastAirA > 0.0 ? num(bAirA, sizeof bAirA, v->lastAirA, 2) : "-",
                       v->lastAirV,
                       glm::length(v->lastAeroForce), D, L, Lflow,
                       ldOk ? num(bLd, sizeof bLd, Lflow / D, 3) : "-",
                       q > 1e-9 ? num(bCdA, sizeof bCdA, D / q, 4) : "-",
                       q > 1e-9 ? num(bClA, sizeof bClA, L / q, 4) : "-",
                       glm::length(tau), tauR, tauP, tauY,
                       v->lastDragCd, v->lastDragArea,
                       aoaOk ? num(bProf, sizeof bProf, v->lastSurfCdA, 3) : "-",
                       aoaOk ? num(bInd, sizeof bInd, v->lastInducedCdA, 2) : "-",
                       v->lastSideCdA, v->lastBodyCdA, v->lastChuteCdA,
                       aoaOk ? num(bCLa, sizeof bCLa, v->lastLiftSlope, 2) : "-",
                       (aoaOk && v->lastStaticValid)
                           ? signedNum(bSM, sizeof bSM, v->lastStaticMargin, 2) : "-",
                       aoaOk ? signedNum(bCpL, sizeof bCpL, v->lastCpLever, 2) : "-",
                       v->lastFormCpLever,
                       vecsN, aeroN,
                       glm::length(sumF - v->lastAeroForce),
                       glm::length(sumT - v->lastAeroTorque));

                if(csv) {
                    /* One absence policy for the whole file: a value the pass itself
                       refuses to measure writes "-", never the 0 a real reading also
                       writes (#726). Flattening "no flow to score" to 0.0 is how a
                       polar file ends up with a curve nobody can tell apart from a
                       hull that genuinely bills nothing, and unlike stdout the file
                       has no dash beside it to say which happened. */
                    auto cell = [&csv](bool ok, double val) {
                        if(!ok) { csv << "-"; return; }
                        csv << val;
                    };
                    cell(true, mach);   csv << ",";
                    cell(true, alpha);  csv << ",";
                    cell(true, beta);   csv << ",";
                    cell(v->lastAirA > 0.0, v->lastAirV / v->lastAirA); csv << ",";
                    cell(aoaOk, glm::degrees(v->lastDragAlpha));  csv << ",";
                    cell(betaOk, glm::degrees(v->lastDragBeta));  csv << ",";
                    cell(true, q);        csv << ",";
                    cell(true, v->lastDragRho); csv << ",";
                    /* The sound speed this row's Mach was divided by. Per row rather
                       than only in the banner: on a LAYERED body it is not constant
                       with altitude (Earth reads 340 m/s at the datum and 295 m/s at
                       11 km), so a sweep that steps --sweep-alt across a tropopause
                       would otherwise quote one number for all of it. */
                    cell(v->lastAirA > 0.0, v->lastAirA); csv << ",";
                    cell(true, v->lastDragAlt); csv << ",";
                    cell(true, glm::length(v->lastAeroForce)); csv << ",";
                    cell(true, D); csv << ",";
                    cell(true, L); csv << ",";
                    cell(true, Lflow); csv << ",";
                    cell(ldOk, Lflow / D);                          csv << ",";
                    cell(q > 1e-9, D / q);                          csv << ",";
                    cell(q > 1e-9, L / q);                          csv << ",";
                    cell(true, tauR); csv << ",";
                    cell(true, tauP); csv << ",";
                    cell(true, tauY); csv << ",";
                    cell(true, v->lastDragCd); csv << ",";
                    cell(true, v->lastDragArea); csv << ",";
                    cell(aoaOk, v->lastSurfCdA);                    csv << ",";
                    cell(aoaOk, v->lastInducedCdA);                 csv << ",";
                    cell(true, v->lastSideCdA); csv << ",";
                    cell(true, v->lastBodyCdA); csv << ",";
                    cell(true, v->lastChuteCdA); csv << ",";
                    cell(aoaOk, v->lastLiftSlope);                  csv << ",";
                    cell(aoaOk && v->lastStaticValid, v->lastStaticMargin); csv << ",";
                    cell(aoaOk, v->lastCpLever);                    csv << ",";
                    cell(true, v->lastFormCpLever); csv << ",";
                    cell(true, aeroN); csv << ",";
                    cell(true, vecsN); csv << ",";
                    cell(true, glm::length(sumF - v->lastAeroForce)); csv << ",";
                    cell(true, glm::length(sumT - v->lastAeroTorque));
                    csv << "\n";
                }
                points++;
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
