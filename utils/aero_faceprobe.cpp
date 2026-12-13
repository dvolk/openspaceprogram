// The Newtonian face integral over a shipped hull mesh (#1099, #635, #1214).
//
// This is the measurement behind the `drag_*_sup` anchors in res/data/parts.json:
// utils/art/gen_parts.py carries this probe's figures in DRAG_CD_SUP /
// DRAG_CD_SUP_BY_NAME and divides them by the ship's global drag_cd (src/cli.h, 1.2)
// before authoring an anchor. The figures were pinned in tests while the tool that
// produced them sat in gitignored tmp/ -- that is #1214 -- so it lives here, with a
// Makefile recipe, so a reviewer can re-run the source of a pin.
//
// Newtonian: a struck face (n.v_hat < 0) carries Cp = 2 (n.v_hat)^2, pressure acts
// inward, so one face's axial force is -Cp*q*A*n and its axial component is
// -2*q*A*n_a^3. The reference area is the struck projected area, sum(-n_a*A) -- the
// same area partCd bills on, which is what makes the ratio a Cd.
//
// Build:  make aero-faceprobe   (lands at build/<arch>/tools/aero_faceprobe)
// Run:    build/linux-v2-znver3/tools/aero_faceprobe res/meshes/capsule_r0.5h1.5.obj
//         build/linux-v2-znver3/tools/aero_faceprobe --part capsule_r0.5h1.5
//             (from the repo root: resolves the part's mesh from res/data/parts.json,
//              labels the columns in the game's frame, and prints the authored anchors
//              beside the probe)
//
// Reading the columns is where the #635 authoring error came from. A part's axis is its
// +Z, and a flow that travels toward +Z has the BASE upwind: that column is the game's
// BACKWARD anchor, and the flow-toward--Z column is its FORWARD. gen_parts.py's comment
// above its sup table carries the same warning plus the /drag_cd conversion.
#include "btcommon.h"
#include <BulletCollision/CollisionShapes/btConvexHullShape.h>
#include <BulletCollision/CollisionShapes/btConvexPolyhedron.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

static const double kDragCd = 1.2;   // src/cli.h GameArgs::drag_cd, the global multiplier

// A face of the convex polyhedron, in m2: a triangle fan over the face's own vertices
// (btFace stores a planar polygon, which is not always a triangle).
static double faceArea(const btConvexPolyhedron &p, const btFace &f)
{
   double a = 0.0;
   for(int i = 1; i + 1 < (int)f.m_indices.size(); ++i)
   {
      const btVector3 &v0 = p.m_vertices[f.m_indices[0]];
      const btVector3 &v1 = p.m_vertices[f.m_indices[i]];
      const btVector3 &v2 = p.m_vertices[f.m_indices[i + 1]];
      a += (v1 - v0).cross(v2 - v0).length() * 0.5;
   }
   return a;
}

// Wavefront .obj (lines starting "v ") or a bare "x y z" vertex list, which is what the
// original probe ate. Everything else is skipped.
static bool readVerts(const std::string &path, std::vector<btVector3> &out)
{
   std::ifstream in(path);
   if(!in) { std::printf("cannot open %s\n", path.c_str()); return false; }
   const bool obj = path.size() > 4 && path.compare(path.size() - 4, 4, ".obj") == 0;
   std::string line;
   while(std::getline(in, line))
   {
      std::istringstream ss(line);
      if(obj) { std::string head; if(!(ss >> head) || head != "v") continue; }
      double x, y, z;
      if(ss >> x >> y >> z) out.push_back(btVector3(x, y, z));
   }
   if(out.empty()) { std::printf("%s: no vertices parsed\n", path.c_str()); return false; }
   return true;
}

struct HullReport { const btConvexPolyhedron *p; int inVerts; int hullVerts; bool ok; double us; };

// The caller owns the shape: getConvexPolyhedron() points into it.
// Note the cost: initializePolyhedralFeatures re-hulls every point added, so this is a
// per-part one-off figure, not a per-substep one.
static bool buildHull(btConvexHullShape &sh, const std::vector<btVector3> &vs, HullReport &r)
{
   for(const btVector3 &v : vs) sh.addPoint(v);
   auto t0 = std::chrono::steady_clock::now();
   const bool ok = sh.initializePolyhedralFeatures();
   auto t1 = std::chrono::steady_clock::now();
   r.p = sh.getConvexPolyhedron();
   r.inVerts = (int)vs.size();
   r.hullVerts = sh.getNumVertices();
   r.ok = ok;
   r.us = std::chrono::duration<double, std::micro>(t1 - t0).count();
   return r.p != nullptr;
}

// One flow direction over the polyhedron: struck projected area, Newtonian Cd, and the
// struck-area centroid -- printed rather than assumed, because the formula above only
// holds with the plane normals pointing outward, which the centroid position shows.
struct Dir { double proj, cd, cx, cy, cz; };

static Dir integrate(const btConvexPolyhedron &p, int axis, int sgn)
{
   Dir d{ 0.0, 0.0, 0.0, 0.0, 0.0 };
   double axial = 0.0;
   for(int i = 0; i < (int)p.m_faces.size(); ++i)
   {
      const btFace &f = p.m_faces[i];
      const double na = sgn * f.m_plane[axis];   // normal component along the flow
      const double A = faceArea(p, f);
      if(na >= 0.0) continue;
      d.proj += -na * A;
      axial += 2.0 * (-na) * (-na) * (-na) * A;
      const btVector3 c = p.m_vertices[f.m_indices[0]];
      d.cx += c.x() * A; d.cy += c.y() * A; d.cz += c.z() * A;
   }
   if(d.proj <= 0.0) return d;
   d.cd = axial / d.proj;
   d.cx /= d.proj; d.cy /= d.proj; d.cz /= d.proj;
   return d;
}

// What the kernel would have to bill for this mesh to lift the way Newton says it does
// (#1141's open half, and why the answer is NOT "take this number").
//
// The flow rotates about the part's own X axis: v_hat(a) = (0, sin a, -cos a), so a = 0 is
// the `fwd (flow -> -Z)` column above. The reference is the struck projected area AT THE
// SAME ANGLE -- which is what the pass bills as this part's `visible` silhouette
// (aeroSilPartVis, #945) -- so the ratio is a cl in the units body_lift is authored in, not
// a coefficient over some other area. The lift direction is drag.h's own `ahat`, rebuilt
// here as (0, cos a, sin a): the component of the part's nose perpendicular to the flow,
// SIGNED. A magnitude would fold away both the slope that goes negative and the alpha 0
// normal force a midplane-asymmetric section already has -- the shipped liftbody's is
// -0.030, and that is #1369's couple, not its lift.
//
// bodyLiftForce bills cl = body_lift x sinA x cosA, and that is body_lift x a as a -> 0, so
// the fit that matches it where a ship actually flies is the low-alpha SLOPE.
//
// READ IT AS A DIAGNOSTIC, NOT AS A SOURCE FOR body_lift. Measured 2026-12-03 over the 74
// hull defs that carry a mesh (`--survey`, or findings/survey_lift_slope.py in the roadmap
// report), the slope's SIGN tracks the front face:
//   - 57 defs with a flat front (Newtonian Cd head-on > 1.9) are NEGATIVE, -1.982 (engine,
//     adapter, nuclear, jet) through -1.915 (battery, mono_tank, decoupler, dock port),
//     -1.525 rcs_box, -1.508 cargo, -0.354 the pucks' flat faces. A cap of area A with its
//     normal along the axis contributes -2 A sin a cos a across the flow, so the tilt of the
//     face the union ALREADY bills as drag_forward dominates whatever the section does. Opt
//     a blunt family in at its fit and it pays for its front cap twice, once as drag and
//     once as down-lift.
//   - 9 pointed defs (Cd < 0.5) are POSITIVE: +1.712 gear/gear_nose, +1.576 nose_cone_r1h3,
//     +1.505 capsule_r0.5h1.5, +1.268 the capsule family, +1.184 nose_cone_r1h2, +0.680 leg.
//     That is the direction Newtonian theory is good for -- a deflected shoulder -- and it
//     inverts R1's family order: the parts whose own mesh reads as lifting sections are the
//     noses, not the boxes.
//   - In between, 8 defs: adapters -0.46, nose_caps and the chute -1.185, kerbal +0.186.
// And the shipped opt-in disagrees with the integral anyway: liftbody_4m measures -0.504
// while it authors +0.65, because 0.65 was SOLVED as a PAIR against its drag anchors
// (#1107) and the pair's ceiling is body_lift <= 1.05 x 2 sqrt(cdSide x cdForward). Over
// the pointed families that ceiling -- 0.772 nose_cone, 1.111 capsule -- is BELOW their
// measured slope, so the pair rule, not the mesh, would set the number.
// What this column is good for is saying which families have no derivation to take: at
// subsonic cruise the missing instrument is a fineness-ratio law, not a face integral.
static double newtonCl(const btConvexPolyhedron &p, double alpha)
{
   const btVector3 vhat(0.0, std::sin(alpha), -std::cos(alpha));
   // Across the flow, in the same (y, z) plane the rotation happens in. Signed, because a
   // section that is asymmetric about its midplane already has a normal force at alpha 0 --
   // that is #1369's couple -- and a magnitude would fold its sign away along with any
   // slope that goes negative.
   const btVector3 eperp(0.0, std::cos(alpha), std::sin(alpha));
   double proj = 0.0, fx = 0.0, fy = 0.0, fz = 0.0;
   for(int i = 0; i < (int)p.m_faces.size(); ++i)
   {
      const btFace &f = p.m_faces[i];
      // m_plane is the outward unit normal in its first three entries (btScalar[4],
      // with the plane offset last) -- the same array integrate() reads.
      const double nx = f.m_plane[0], ny = f.m_plane[1], nz = f.m_plane[2];
      const double nd = nx * vhat.x() + ny * vhat.y() + nz * vhat.z();
      if(nd >= 0.0) continue;                     // not struck (Newtonian: no suction)
      const double A = faceArea(p, f);
      proj += -nd * A;
      // F/q for a struck face is -2 (n.v)^2 A n.
      fx += -2.0 * nd * nd * A * nx;
      fy += -2.0 * nd * nd * A * ny;
      fz += -2.0 * nd * nd * A * nz;
   }
   if(proj <= 0.0) return 0.0;
   return (fx * eperp.x() + fy * eperp.y() + fz * eperp.z()) / proj;
}

static bool numField(const nlohmann::json &e, const char *k, double &v)
{
   if(!e.contains(k)) return false;
   v = e[k].get<double>();
   return true;
}

// The authored anchors beside the probe figure: each anchor and what the ship actually
// bills with it, so a physical Cd and a table entry cannot be mistaken for each other
// (the #635 lesson: authoring a probe's 1.331 straight into drag_side_sup bills 1.597).
static void printAuthored(const nlohmann::json &e)
{
   const char *bands[2] = { "sub", "sup" };
   const char *keys[2][3] = { { "drag_forward", "drag_side", "drag_backward" },
                              { "drag_forward_sup", "drag_side_sup", "drag_backward_sup" } };
   for(int band = 0; band < 2; ++band)
   {
      double v[3]; bool have[3]; bool any = false;
      for(int i = 0; i < 3; ++i) { v[i] = 0.0; have[i] = numField(e, keys[band][i], v[i]); any = any || have[i]; }
      if(!any) continue;
      // snprintf counts what WOULD have been written, so summing its return let
      // sizeof(line) - n underflow and hand the next call a pointer past the end
      // (CodeQL cpp/overflowing-snprintf, #1532). The line is short: build it.
      std::string line = std::string("  authored ") + bands[band];
      for(int i = 0; i < 3; ++i)
         line += std::string("  ") + (i == 0 ? "fwd" : (i == 1 ? "side" : "bwd")) + " " +
                 (have[i] ? std::to_string(v[i]) : "--");
      std::printf("%s   bills x%.2f:", line.c_str(), kDragCd);
      for(int i = 0; i < 3; ++i) std::printf(" %-6.3f", have[i] ? v[i] * kDragCd : 0.0);
      std::printf("\n");
   }
   double bl;
   if(numField(e, "body_lift", bl)) std::printf("  body_lift %g\n", bl);
}

// The lift columns, with the bias and the slope kept apart. A fit THROUGH THE ORIGIN is the
// wrong shape for a section that is asymmetric about its midplane: such a part already has a
// normal force at alpha 0 (the shipped liftbody's 3.53 mm area centroid, #1369), and folding
// that into the slope charges it as if it were lift. So: cl = intercept + slope x alpha, by
// least squares over 1-6 deg. The intercept is the bias; the slope is what body_lift prices.
static void printLift(const btConvexPolyhedron &p, const nlohmann::json &entry)
{
   const double kDeg2Rad = 3.141592653589793 / 180.0;
   const double degs[4] = { 1.0, 2.0, 3.0, 6.0 };
   double cl[4], sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
   for(int i = 0; i < 4; ++i) {
      const double a = degs[i] * kDeg2Rad;
      cl[i] = newtonCl(p, a);
      sx += a; sy += cl[i]; sxx += a * a; sxy += a * cl[i];
   }
   const double den = 4.0 * sxx - sx * sx;
   const double slope = den != 0.0 ? (4.0 * sxy - sx * sy) / den : 0.0;
   const double bias = den != 0.0 ? (sy - slope * sx) / 4.0 : 0.0;
   std::printf("  Newtonian lift   cl(1,2,3,6 deg) %+.3f %+.3f %+.3f %+.3f"
               "  ->  cl = %+.3f %+.3f x alpha   (bias / slope per rad)\n",
               cl[0], cl[1], cl[2], cl[3], bias, slope);
   double bl;
   if(!entry.is_null() && numField(entry, "body_lift", bl)) {
      std::printf("  authored body_lift %.2f  (slope fit / authored %+.2f)\n", bl,
                  bl != 0.0 ? slope / bl : 0.0);
   }
}

// The one shape number the pass does not already carry. The `proj` columns give a def's
// silhouette AREA head-on and broadside, and the Newtonian Cd column is already the
// bluntness tell the survey keys on (a flat cap reads ~2, a cone ~0.4), but neither says
// how PROPORTIONED the body is. Fineness ratio -- extent along the part's own +Z over its
// widest transverse extent -- is the variable a subsonic law has to be a function of
// (#1383), because at subsonic speed the axial bill is mostly base suction, and how much
// of it survives is a property of length, not of face. Printed beside the authored anchors
// so a family can be argued with the same number its refusal names.
struct Shape { double lr, ax, wide, thin; };

static Shape shapeOf(const btConvexPolyhedron &p)
{
   double lo[3] = { 1e30, 1e30, 1e30 }, hi[3] = { -1e30, -1e30, -1e30 };
   for(int i = 0; i < (int)p.m_vertices.size(); ++i)
      for(int k = 0; k < 3; ++k)
      {
         const double v = p.m_vertices[i][k];
         if(v < lo[k]) lo[k] = v;
         if(v > hi[k]) hi[k] = v;
      }
   const double ext[3] = { hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2] };
   Shape s;
   s.ax = ext[2];
   s.wide = std::max(ext[0], ext[1]);
   s.thin = std::min(ext[0], ext[1]);
   s.lr = s.wide > 0.0 ? s.ax / s.wide : 0.0;
   return s;
}

int main(int argc, char **argv)
{
   if(argc < 2)
   {
      std::printf("usage: %s res/meshes/<name>.obj ... | --part <name>\n", argv[0]);
      return 1;
   }
   for(int a = 1; a < argc; ++a)
   {
      const std::string arg = argv[a];
      nlohmann::json entry;
      std::string mesh = arg;
      if(arg == "--part")
      {
         if(a + 1 >= argc) { std::printf("--part wants a part name\n"); return 1; }
         const std::string name = argv[++a];
         std::ifstream in("res/data/parts.json");
         if(!in) { std::printf("--part needs res/data/parts.json: run from the repo root\n"); return 1; }
         nlohmann::json doc; in >> doc;
         const nlohmann::json &parts = doc.contains("parts") ? doc["parts"] : doc;
         for(const auto &e : parts)
            if(e.contains("name") && e["name"].get<std::string>() == name) { entry = e; break; }
         if(entry.is_null()) { std::printf("%s: not in res/data/parts.json\n", name.c_str()); return 1; }
         mesh = entry.value("mesh", std::string());
         if(mesh.empty()) { std::printf("%s: no mesh key\n", name.c_str()); return 1; }
         if(mesh.rfind("meshes/", 0) == 0) mesh = "res/" + mesh;
         std::printf("\n%s  (%s)\n", name.c_str(), mesh.c_str());
      }
      else std::printf("\n%s\n", mesh.c_str());

      std::vector<btVector3> vs;
      if(!readVerts(mesh, vs)) return 1;
      btConvexHullShape sh;
      HullReport h;
      if(!buildHull(sh, vs, h)) { std::printf("  no polyhedron\n"); return 1; }
      std::printf("  %d mesh verts -> %d hull verts, features %s in %.0f us\n",
                  h.inVerts, h.hullVerts, h.ok ? "ok" : "FAILED", h.us);
      double areaAll = 0.0;
      for(int i = 0; i < (int)h.p->m_faces.size(); ++i) areaAll += faceArea(*h.p, h.p->m_faces[i]);
      std::printf("  %d faces, total hull area %.4f m2\n", (int)h.p->m_faces.size(), areaAll);
      /* Fineness, and the caveat that comes with it. For a tank or a puck the part's +Z IS
         the body's length, so lr says what it looks like. For `liftbody` it does not: the
         shipped hull is 4.0 m of SPAN across a 2.2 m chord and 0.6 m of thickness, so lr
         reads 0.55 while the section's own fineness is thickness/chord = 0.27 with an
         aspect ratio of 1.8. Any law built on lr is a law about bodies of revolution and
         prisms, not about lifting sections -- which is one reason the shipped pair stays
         hand-fitted (#1107) rather than derived from this column. */
      {
         const Shape shape = shapeOf(*h.p);
         std::printf("  shape lr %.2f  (ax %.2f x wide %.2f x thin %.2f m; wide/thin %.2f)\n",
                     shape.lr, shape.ax, shape.wide, shape.thin,
                     shape.thin > 0.0 ? shape.wide / shape.thin : 0.0);
      }

      if(!entry.is_null())
      {
         // The game's frame: fwd is a flow travelling toward -Z, bwd toward +Z. Both
         // transverse axes are reported because the authored cd_side is one number.
         const int ax[6] = { 2, 0, 1, 2, 0, 1 };
         const int sg[6] = { -1, -1, -1, 1, 1, 1 };
         const char *lab[6] = { "fwd  (flow -> -Z)", "side (flow -> -X)", "side (flow -> -Y)",
                                "bwd  (flow -> +Z)", "side (flow -> +X)", "side (flow -> +Y)" };
         for(int k = 0; k < 6; ++k)
         {
            const Dir d = integrate(*h.p, ax[k], sg[k]);
            if(d.proj <= 0.0) { std::printf("  %-18s nothing struck\n", lab[k]); continue; }
            std::printf("  %-18s proj %.4f m2, Newtonian Cd %.3f, struck centroid (%.2f,%.2f,%.2f)\n",
                        lab[k], d.proj, d.cd, d.cx, d.cy, d.cz);
         }
         printLift(*h.p, entry);
         printAuthored(entry);
      }
      else
      {
         for(int axis = 0; axis < 3; ++axis) for(int sgn = -1; sgn <= 1; sgn += 2)
         {
            const Dir d = integrate(*h.p, axis, sgn);
            if(d.proj <= 0.0) continue;
            std::printf("  flow %c%+d: proj %.4f m2, Newtonian Cd %.3f, struck centroid (%.2f,%.2f,%.2f)\n",
                        'x' + axis, sgn, d.proj, d.cd, d.cx, d.cy, d.cz);
         }
         // The lift slope needs the part's own frame, and a bare mesh path has no way to
         // say which axis is its nose -- so this prints it against the file's +Z, labelled
         // as such. Use --part when the number has to mean anything.
         std::printf("  Newtonian lift against the FILE's +Z (not the part's nose --"
                     " use --part for a number that means anything)\n");
         printLift(*h.p, entry);
      }
   }
   return 0;
}
