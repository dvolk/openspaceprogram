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
      char line[256];
      int n = std::snprintf(line, sizeof(line), "  authored %s", bands[band]);
      for(int i = 0; i < 3; ++i)
         n += std::snprintf(line + n, sizeof(line) - n, "  %s %s",
                            i == 0 ? "fwd" : (i == 1 ? "side" : "bwd"),
                            have[i] ? (std::string(std::to_string(v[i]))).c_str() : "--");
      std::printf("%s   bills x%.2f:", line, kDragCd);
      for(int i = 0; i < 3; ++i) std::printf(" %-6.3f", have[i] ? v[i] * kDragCd : 0.0);
      std::printf("\n");
   }
   double bl;
   if(numField(e, "body_lift", bl)) std::printf("  body_lift %g\n", bl);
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
         printAuthored(entry);
      }
      else for(int axis = 0; axis < 3; ++axis) for(int sgn = -1; sgn <= 1; sgn += 2)
      {
         const Dir d = integrate(*h.p, axis, sgn);
         if(d.proj <= 0.0) continue;
         std::printf("  flow %c%+d: proj %.4f m2, Newtonian Cd %.3f, struck centroid (%.2f,%.2f,%.2f)\n",
                     'x' + axis, sgn, d.proj, d.cd, d.cx, d.cy, d.cz);
      }
   }
   return 0;
}
