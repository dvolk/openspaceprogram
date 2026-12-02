// vab.cpp -- the VAB editor's interaction layer (see vab.h): physics-free
// picking of the build tree, the ghost preview pose, and placing a part.
// Picking reuses Bullet's convex cast (pick.cpp castRay) against per-part
// hulls; the ray lives directly in the build frame S.

#include "vab.h"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <map>
#include <string>

#include <glm/gtc/quaternion.hpp>   // angleAxis / mat3_cast (the snap + symmetry)

#include "../middleware/imgui/imgui.h"   // ImGui::GetIO().WantCaptureMouse

#include "buildings.h" // find_launch_site
#include "crew.h"     // KerbalProfile (the part window's seat rows name the cast)
#include "datadir.h" // datadir::ships (VAB Save target -- never the install tree)
#include "mesh.h"     // get_mesh (the part mesh's vertex array)
#include "part.h"     // Part (a standing suit's kerbal id, on the pad's crew line)
#include "resdir.h"   // resdir::path
#include "shipdef.h"  // PartsCatalog (resolve the armed palette name)
#include "staging.h"  // undoStagingEdit (the staging-only undo, #1013)
#include "uiinput.h"  // uiWindowAtPixel (a window takes the click, not the view)
#include "btcommon.h" // complete Bullet types (the ghost hulls + collision objects)

namespace {

struct VabAsset {
    btConvexHullShape *hull = nullptr;
    btCollisionObject *obj = nullptr;
};
std::map<const PartDef *, VabAsset> g_vabAssets;

VabAsset &vabAsset(const PartDef *def) {
    auto it = g_vabAssets.find(def);
    if(it != g_vabAssets.end()) { return it->second; }
    VabAsset a;
    Mesh *m = get_mesh(std::string("res/") + def->mesh);
    if(m != nullptr && m->vs != nullptr && m->num_vertices >= 3) {
        a.hull = new btConvexHullShape(m->vs, (int)m->num_vertices,
                                       3 * sizeof(double));
        /* Zero, and explicitly so: Bullet's default convex margin is 0.04
           and its convex raycast reports the hit on the shape INFLATED by
           that margin, which would float a surface-attached part off the
           parent's skin by exactly the margin. These hulls are only ever
           raycast, so the skin buys nothing. */
        a.hull->setMargin(0.0);
        a.obj = new btCollisionObject();
        a.obj->setCollisionShape(a.hull);
    }
    return g_vabAssets.emplace(def, a).first->second;
}

btTransform toBt(const glm::dmat4 &m) {
    btTransform t;
    t.setFromOpenGLMatrix(&m[0][0]);   // column-major, btScalar == double
    return t;
}

/* Which of the child's stack ends mates the parent node that points parentDir.
   flip=false: the end pointing BACK at the parent, so the child stands on it --
   a through-stack, and what a tank on a capsule wants. flip=true: the end
   pointing the SAME way, so the solver turns the child end over end and the two
   free ends face each other (#1151), which is what a docking port onto a
   docking port wants. A part with one stack end answers the same both ways;
   callers that offer the choice compare the two. */
const Node *bestMatingChildNode(const PartDef &child, const glm::dvec3 &parentDir,
                                bool flip) {
    const Node *best = nullptr;
    double bestDot = -2.0;
    for(size_t i = 0; i < child.nodes.size(); i++) {
        const Node &cn = child.nodes[i];
        if(cn.surface) { continue; }
        const double want = (flip ? 1.0 : -1.0) * glm::dot(glm::normalize(cn.dir),
                                                           glm::normalize(parentDir));
        if(want > bestDot) { bestDot = want; best = &cn; }
    }
    return best;
}

bool altHeld() {
    const bool *ks = SDL_GetKeyboardState(nullptr);   // SDL3: bool per scancode
    return ks[SDL_SCANCODE_LALT] || ks[SDL_SCANCODE_RALT];
}

/* A placement id "<base>_<n>" not yet used in the tree (deletes leave holes). */
std::string nextBuildId(const BuildShip &bs, const std::string &base, int &n) {
    for(;;) {
        const std::string id = base + "_" + std::to_string(n);
        bool dup = false;
        for(size_t i = 0; i < bs.parts.size(); i++) {
            if(bs.parts[i].id == id) { dup = true; break; }
        }
        if(!dup) { return id; }
        n++;
    }
}

} // namespace

/* Where part <id> can be CLICKED, for --ui-focus. The spiral in aimAtPoint is
   load-bearing, not decoration: tanker's part 1 projects to 960,540 from the
   default VAB view and the pick there returns part 3, so the projection alone
   would aim a click at the wrong part. uiWindowAtPixel supplies the other half of
   "clickable" (see UiCoverTest in pick.h).

   "PART#NODE" aims at a stack NODE instead (the '#' because '/' already means
   SHIP/PART, see events.cpp). A part's mount origin is not where its nodes are: a
   2 m port's stack ports sit 0.125 m off its origin, which at the editor's framing
   is inside the 24 px the node branch of vabUpdateHover asks for, so a scripted
   placement fell through to the surface branch and never reached the rule that
   turns a port over when it is armed over another port (#1151, unpinnable until
   #1245). The verify asks both pickers because the hover resolves a node only
   after it has hit a part. */
std::string vabAimAtPart(Game &g, const std::string &spec, double &sx, double &sy) {
    if(!sceneIs(g, SceneId::Vab)) { return "not in the VAB editor"; }
    const size_t hash = spec.find('#');
    const std::string id = hash == std::string::npos ? spec : spec.substr(0, hash);
    int want = -1;
    for(size_t i = 0; i < g.vab.build.parts.size(); i++) {
        if(g.vab.build.parts[i].id == id) { want = (int)i; break; }
    }
    if(want < 0) { return "no such part in the build"; }
    if(hash == std::string::npos) {
        return aimAtPoint(g, g.vab.build.parts[(size_t)want].localPos,
                          [&](int px, int py) {
            int got = -1;
            PickBodyHit hit;
            return pickVabPart(g, px, py, got, hit) && got == want;
        }, sx, sy, uiWindowAtPixel);
    }
    const std::string nodeId = spec.substr(hash + 1);
    const PartDef *def = g.vab.build.parts[(size_t)want].def;
    int nodeIdx = -1;
    if(def != nullptr) {
        for(size_t i = 0; i < def->nodes.size(); i++) {
            // pickVabNode refuses a surface port, so aiming at one would be a lie.
            if(def->nodes[i].surface) { continue; }
            if(def->nodes[i].id == nodeId) { nodeIdx = (int)i; break; }
        }
    }
    if(nodeIdx < 0) { return "no stack node '" + nodeId + "' on '" + id + "'"; }
    return aimAtPoint(g, vabNodePos(g, want, nodeIdx),
                      [&](int px, int py) {
        int got = -1;
        PickBodyHit hit;
        return pickVabPart(g, px, py, got, hit) && got == want
            && pickVabNode(g, px, py, want, kVabNodePickPx) == nodeIdx;
    }, sx, sy, uiWindowAtPixel);
}

btCollisionShape *vabPartHull(const PartDef *def) { return vabAsset(def).hull; }
btCollisionObject *vabPartObject(const PartDef *def) { return vabAsset(def).obj; }

bool pickVabPart(Game &g, int px, int py, int &partIdx, PickBodyHit &hit) {
    if(g.camera == nullptr) { return false; }
    const PickRay ray = pickRay(*g.camera, g.camera->viewport_w,
                                g.camera->viewport_h, px, py);
    double best = 1e300;
    int bestI = -1;
    PickBodyHit bestH;
    for(size_t i = 0; i < g.vab.build.parts.size(); i++) {
        const BuildPart &bp = g.vab.build.parts[i];
        if(bp.def == nullptr) { continue; }
        VabAsset &a = vabAsset(bp.def);
        if(a.hull == nullptr) { continue; }
        const glm::dmat4 model = glm::translate(bp.localPos)
                               * glm::dmat4(bp.localRot);
        PickBodyHit h;
        if(!castRay(ray, a.obj, a.hull, toBt(model), h)) { continue; }
        if(h.dist < best) { best = h.dist; bestI = (int)i; bestH = h; }
    }
    if(bestI < 0) { return false; }
    partIdx = bestI;
    hit = bestH;
    return true;
}

glm::dvec3 vabNodePos(const Game &g, int partIdx, int nodeIdx) {
    const BuildPart &bp = g.vab.build.parts[(size_t)partIdx];
    const Node &n = bp.def->nodes[(size_t)nodeIdx];
    return bp.localPos + bp.localRot * n.pos;
}

int pickVabNode(Game &g, int px, int py, int partIdx, double thresholdPx) {
    if(partIdx < 0 || (size_t)partIdx >= g.vab.build.parts.size()) { return -1; }
    const BuildPart &bp = g.vab.build.parts[(size_t)partIdx];
    if(bp.def == nullptr) { return -1; }
    double best = thresholdPx;
    int bestI = -1;
    /* The same mask the free-port gizmos draw with, so a dot cannot promise a port
       this picker then refuses. Filled per call: one pass over parts against the
       nodes x parts scan it replaces (#542). */
    g.vab.build.fillNodeTaken(g.vab.buildNodeTaken);
    for(size_t i = 0; i < bp.def->nodes.size(); i++) {
        if(bp.def->nodes[i].surface) { continue; }   // stack ports only
        if(g.vab.buildNodeTaken[(size_t)partIdx] & (1ull << i)) { continue; }
        double sx = 0, sy = 0;
        if(!projectPixel(g, vabNodePos(g, partIdx, (int)i), sx, sy)) { continue; }
        const double d = glm::length(glm::dvec2(sx - (double)px, sy - (double)py));
        if(d < best) { best = d; bestI = (int)i; }
    }
    return bestI;
}

void vabClearHover(Game &g) {
    g.vab.hover = -1;
    g.vab.hoverNode = -1;
    g.vab.hoverParent = -1;
    g.vab.ghostValid = false;
    g.vab.ghostRoot = false;
    g.vab.ghostAssembly = -1;
    g.vab.ghostClones.clear();
}

/* The armed subassembly's ROOT part, or the armed catalog part. */
static const PartDef *armedChildDef(const Game &g, const BuildShip **asmOut) {
    if(asmOut != nullptr) { *asmOut = nullptr; }
    if(g.vab.armedAsm >= 0
       && (size_t)g.vab.armedAsm < g.vab.subassemblies.size()) {
        const BuildShip &sub = g.vab.subassemblies[(size_t)g.vab.armedAsm].ship;
        if(sub.parts.empty() || sub.parts[0].def == nullptr) { return nullptr; }
        if(asmOut != nullptr) { *asmOut = &sub; }
        return sub.parts[0].def;
    }
    if(g.vab.armed.empty()) { return nullptr; }
    return g.parts.find(g.vab.armed);
}

void vabUpdateHover(Game &g, int px, int py) {
    vabClearHover(g);

    int pi = -1;
    PickBodyHit hit;
    const bool hitPart = pickVabPart(g, px, py, pi, hit);
    if(hitPart) { g.vab.hover = pi; }
    if(g.vab.linkMode) { return; }   // link picking: no placement ghost
    const BuildShip *asmShip = nullptr;
    const PartDef *childDef = armedChildDef(g, &asmShip);
    if(childDef == nullptr) { return; }  // inspecting only; no ghost
    if(g.vab.build.parts.empty()) {
        /* An empty build: the armed part/assembly becomes the ROOT,
           anchored at the S origin. */
        g.vab.ghostRoot = true;
        g.vab.ghostAssembly = asmShip ? g.vab.armedAsm : -1;
        g.vab.ghostSurface = false;
        g.vab.ghostPos = glm::dvec3(0.0);
        g.vab.ghostRot = glm::dmat3(1.0);
        g.vab.ghostRollUsed = 0.0;
        g.vab.ghostValid = true;
        return;
    }
    if(!hitPart) { return; }
    const BuildPart &pp = g.vab.build.parts[(size_t)pi];
    if(pp.def == nullptr) { return; }

    const int node = pickVabNode(g, px, py, pi, kVabNodePickPx);
    const bool alt = altHeld();                      // Alt bypasses while held
    const bool snapL = g.vab.snapLen != alt;
    const bool snapA = g.vab.snapAng != alt;
    if(node >= 0) {
        // stack attach onto the hovered port (symmetry does not apply:
        // the synthesized axial ports are singletons)
        const Node &pn = pp.def->nodes[(size_t)node];
        /* #1151: two ports stacked the natural way point their funnels AWAY from
           each other and read as one long adapter. A player arming a port over a
           port means "dock these two", so the ghost takes the other end unless the
           player already said otherwise with VabFlip on this armed part. */
        const std::string armKey = g.vab.armed + "#" + std::to_string(g.vab.armedAsm);
        if(g.vab.ghostFlipArm != armKey) {
            g.vab.ghostFlipArm.clear();
            g.vab.ghostFlip = false;
        }
        if(g.vab.ghostFlipArm.empty()) {
            g.vab.ghostFlip = childDef->docking_port && pp.def->docking_port;
        }
        const Node *cn = bestMatingChildNode(*childDef, pn.dir, g.vab.ghostFlip);
        if(cn == nullptr) { return; }
        const double roll = snapA ? snapAngleDeg(g.vab.ghostRoll) : g.vab.ghostRoll;
        g.vab.ghostRollUsed = roll;
        const AttachPose ap = attachNodes(pp.localPos, pp.localRot, pn, *cn,
                                          roll, 0.0);
        g.vab.hoverParent = pi;
        g.vab.hoverNode = node;
        g.vab.ghostSurface = false;
        g.vab.ghostAssembly = asmShip ? g.vab.armedAsm : -1;
        g.vab.ghostParentNode = pn.id;
        g.vab.ghostChildNode = cn->id;
        g.vab.ghostPos = ap.childPos;
        g.vab.ghostRot = ap.childRot;
        g.vab.ghostValid = true;
        return;
    }

    const Node *cs = childDef->findSurfaceNode();
    if(cs == nullptr) { return; }
    const glm::dvec3 pS = hit.point;   // already S frame (pickVabPart)
    const glm::dmat3 invR = glm::transpose(pp.localRot);
    glm::dvec3 localPoint = invR * (pS - pp.localPos);
    glm::dvec3 localNormal = glm::normalize(invR * hit.normal);
    double roll = g.vab.ghostRoll;
    if(snapA) { roll = snapAngleDeg(roll); }
    snapSurfaceContact(localPoint, localNormal, snapL, snapA);
    g.vab.ghostRollUsed = roll;
    const AttachPose ap = attachSurface(pp.localPos, pp.localRot, localPoint,
                                        localNormal, *cs, roll, 0.0);
    g.vab.hoverParent = pi;
    g.vab.hoverNode = -1;
    g.vab.ghostSurface = true;
    g.vab.ghostAssembly = asmShip ? g.vab.armedAsm : -1;
    g.vab.ghostPoint = localPoint;
    g.vab.ghostNormal = localNormal;
    g.vab.ghostChildNode = cs->id;
    g.vab.ghostPos = ap.childPos;
    g.vab.ghostRot = ap.childRot;
    g.vab.ghostValid = true;
    // radial symmetry: the clones ring the hovered parent's own axis
    g.vab.ghostClones = radialSymmetryClones(pp.localPos, pp.localRot, *cs,
                                             localPoint, localNormal, roll,
                                             0.0, g.vab.symmetry);
}

int vabPlace(Game &g) {
    if(!g.vab.ghostValid) { return -1; }
    const int parent = g.vab.ghostRoot ? -1 : g.vab.hoverParent;
    // parent -1 is the valid ROOT placement (empty build).
    if(!g.vab.ghostRoot && parent < 0) { return -1; }

    /* An armed SUBASSEMBLY: graft a copy under the resolved root edge.
       The list entry is NOT consumed -- placing is copy & paste. */
    if(g.vab.ghostAssembly >= 0
       && (size_t)g.vab.ghostAssembly < g.vab.subassemblies.size()) {
        const BuildShip &sub = g.vab.subassemblies[(size_t)g.vab.ghostAssembly].ship;
        if(sub.parts.empty() || sub.parts[0].def == nullptr) { return -1; }
        BuildPart root;
        root.def = sub.parts[0].def;
        root.id = sub.parts[0].id;   // graftTree uniquifies on collision
        root.parent = parent;
        if(g.vab.ghostSurface) {
            root.attach = AttachMode::Surface;
            root.contactPoint = g.vab.ghostPoint;
            root.contactNormal = g.vab.ghostNormal;
            root.childNode = g.vab.ghostChildNode;
            root.roll = g.vab.ghostRollUsed;
        } else {
            root.attach = AttachMode::Down;   // node ids carry the mating
            root.parentNode = g.vab.ghostParentNode;
            root.childNode = g.vab.ghostChildNode;
            root.angle = g.vab.ghostRollUsed;
        }
        const size_t ri = g.vab.build.graftTree(sub, root);
        for(size_t k = 0; k < g.vab.ghostClones.size(); k++) {
            const SymClone &c = g.vab.ghostClones[k];
            BuildPart rc = root;
            rc.attach = AttachMode::Surface;   // clones are always surface edges
            rc.parentNode.clear();
            rc.contactPoint = c.edge.point;
            rc.contactNormal = c.edge.normal;
            rc.roll = c.edge.rollDeg;
            g.vab.build.graftTree(sub, rc);
        }
        g.vab.ghostRoll = 0.0;
        g.vab.ghostFlipArm.clear();   // the next placement starts with the auto rule (#1151)
        g.vab.ghostClones.clear();
        return (int)ri;
    }

    const PartDef *childDef = g.parts.find(g.vab.armed);
    if(childDef == nullptr) { return -1; }

    int idn = (int)g.vab.build.parts.size() + 1;
    BuildPart np;
    np.def = childDef;
    np.id = nextBuildId(g.vab.build, g.vab.armed, idn);
    np.parent = parent;
    if(g.vab.ghostSurface) {
        np.attach = AttachMode::Surface;
        np.contactPoint = g.vab.ghostPoint;
        np.contactNormal = g.vab.ghostNormal;
        np.childNode = g.vab.ghostChildNode;
        np.roll = g.vab.ghostRollUsed;
    } else {
        np.attach = AttachMode::Down;   // a stack edge; the node ids carry the mating
        np.parentNode = g.vab.ghostParentNode;
        np.childNode = g.vab.ghostChildNode;
        np.angle = g.vab.ghostRollUsed;
    }
    g.vab.build.parts.push_back(np);
    // the radial-symmetry siblings: independent surface parts on the same parent
    for(size_t k = 0; k < g.vab.ghostClones.size(); k++) {
        const SymClone &c = g.vab.ghostClones[k];
        BuildPart sp;
        sp.def = childDef;
        sp.id = nextBuildId(g.vab.build, g.vab.armed, idn);
        sp.parent = np.parent;
        sp.attach = AttachMode::Surface;
        sp.contactPoint = c.edge.point;
        sp.contactNormal = c.edge.normal;
        sp.childNode = np.childNode;
        sp.roll = c.edge.rollDeg;
        g.vab.build.parts.push_back(sp);
    }
    g.vab.build.recomputePoses();
    g.vab.ghostRoll = 0.0;   // the next placement starts unrolled
    g.vab.ghostFlipArm.clear();   // ... and with the auto flip rule, not a held #1151 choice
    g.vab.ghostClones.clear();
    /* Name the edge the click made, in the ids the ship file will carry. The two
       node ids say which way round the child went -- port.top <-> port.top is
       nose to nose and becomes a dock (Vehicle::noteAuthoredDockSeams), port.top
       <-> port.bottom is one long adapter -- so a case can pin the flip without
       reading a pose. fflush like every other [vab] line: stdout is a
       block-buffered pipe under the harness. */
    if(np.parent < 0) {
        /* The empty-build case: there is no edge, so there are no node ids to
           name. Printing an empty "stack <->" here would be the log lying about
           an edge that does not exist. */
        printf("[vab] place %s as the root part\n", np.id.c_str());
    } else if(np.attach == AttachMode::Surface) {
        printf("[vab] place %s on %s: surface via %s, roll %.1f deg\n",
               np.id.c_str(), g.vab.build.parts[(size_t)parent].id.c_str(),
               np.childNode.c_str(), np.roll);
    } else {
        printf("[vab] place %s on %s: stack %s <-> %s, roll %.1f deg\n",
               np.id.c_str(), g.vab.build.parts[(size_t)parent].id.c_str(),
               np.parentNode.c_str(), np.childNode.c_str(), np.angle);
    }
    fflush(stdout);
    return (int)g.vab.build.parts.size() - 1;
}

/* Q/E rotate: the ghost's pending roll, or the selected part's attach roll
   with its subtree re-solved. */
void vabRotate(Game &g, double deltaDeg) {
    const bool snap = g.vab.snapAng != altHeld();
    if(g.vab.ghostValid) {
        g.vab.ghostRoll = snap ? gridStepDeg(g.vab.ghostRoll, deltaDeg)
                               : g.vab.ghostRoll + deltaDeg;
        return;
    }
    if(g.vab.selected < 0 || (size_t)g.vab.selected >= g.vab.build.parts.size()) {
        return;
    }
    BuildPart &bp = g.vab.build.parts[(size_t)g.vab.selected];
    if(bp.parent < 0) { return; }   // the root has no edge to spin
    if(!snap) { g.vab.build.rotatePart(g.vab.selected, deltaDeg); return; }
    double &a = (bp.attach == AttachMode::Surface) ? bp.roll : bp.angle;
    a = gridStepDeg(a, deltaDeg);
    g.vab.build.recomputePoses();
}

/* #1151: flip WHICH of the part's stack ends mates, so a docking port can face
   another port instead of standing on it. Poses are derived from the edge, so the
   whole subtree turns with it -- the "parts added to a flipped part should be
   flipped too" half of the request comes free and needs no separate state.
   On a pending ghost it only moves the preview (vabUpdate re-solves the hover next
   frame); on a placed part it rewrites the edge and re-solves. A surface edge has
   no ends to choose between, and says so rather than doing nothing silently. */
void vabFlipPart(Game &g, int idx) {
    if(idx < 0 || (size_t)idx >= g.vab.build.parts.size()) {
        g.toast("Nothing selected to flip");
        return;
    }
    BuildPart &bp = g.vab.build.parts[(size_t)idx];
    if(bp.parent < 0 || bp.def == nullptr) {
        g.toast("%s is the root -- it has no stack end to mate", bp.id.c_str());
        return;
    }
    if(bp.attach == AttachMode::Surface) {
        g.toast("%s is surface-mounted -- it has no stack ends", bp.id.c_str());
        return;
    }
    const BuildPart &par = g.vab.build.parts[(size_t)bp.parent];
    const Node *pn = nullptr;
    for(const Node &n : par.def->nodes) { if(n.id == bp.parentNode) { pn = &n; break; } }
    if(pn == nullptr) {
        /* The edge names a node the parent def does not have (an older file, or a
           hand edit). Flipping would guess at the axis, so leave the edge alone. */
        g.toast("%s: %s names no node on %s", bp.id.c_str(),
                bp.parentNode.c_str(), par.id.c_str());
        return;
    }
    const Node *nat = bestMatingChildNode(*bp.def, pn->dir, false);
    const Node *alt = bestMatingChildNode(*bp.def, pn->dir, true);
    const Node *want = (nat && nat->id != bp.childNode) ? nat
                   : (alt && alt->id != bp.childNode) ? alt : nullptr;
    if(want == nullptr) {
        g.toast("%s has one stack end -- nothing to flip", bp.id.c_str());
        printf("[vab] flip %s: %s has no other stack end than '%s'\n",
               bp.id.c_str(), bp.def->name.c_str(), bp.childNode.c_str());
        fflush(stdout);
        return;
    }
    const std::string was = bp.childNode;
    bp.childNode = want->id;
    g.vab.build.recomputePoses();
    /* fflush like the other [vab] lines (stdout is a block-buffered pipe under the
       harness), and the parent's id goes in because the axis is the parent's. */
    printf("[vab] flip %s on %s: %s <-> %s (was %s <-> %s)\n",
           bp.id.c_str(), par.id.c_str(), bp.parentNode.c_str(), bp.childNode.c_str(),
           bp.parentNode.c_str(), was.c_str());
    fflush(stdout);
}

/* 'z': the ghost first (the part is still in the player's hand), otherwise the
   selected part. A ghost owns the flip because a placed part's edge is already
   written, and the two are never both meaningful: the ghost only exists while a
   part is armed for placing. */
void vabFlip(Game &g) {
    if(g.vab.ghostValid && !g.vab.ghostSurface && !g.vab.ghostRoot) {
        g.vab.ghostFlip = !g.vab.ghostFlip;
        g.vab.ghostFlipArm = g.vab.armed + "#" + std::to_string(g.vab.armedAsm);
        printf("[vab] flip the ghost: %s (%s)\n",
               g.vab.ghostFlip ? "nose to nose" : "end to end",
               g.vab.ghostFlip ? "flipped" : "natural");
        fflush(stdout);
        return;
    }
    vabFlipPart(g, g.vab.selected);
}

namespace {

// The build part with this id, or nullptr.
const BuildPart *buildPartById(const Game &g, const std::string &id) {
    for(const BuildPart &bp : g.vab.build.parts) {
        if(bp.id == id) { return &bp; }
    }
    return nullptr;
}

}  // namespace

void vabLinkClick(Game &g) {
    if(g.vab.hover < 0 || (size_t)g.vab.hover >= g.vab.build.parts.size()) {
        return;   // empty space: stay in link mode, keep waiting
    }
    const BuildPart &bp = g.vab.build.parts[(size_t)g.vab.hover];
    /* Name the part each click took. The source already says so in its toast,
       but the destination's only output is the RESULT -- and a refusal prints
       the loop that already existed, not the part just clicked -- so a test
       could aim the destination at any part at all and still pass (246).
       hover only comes from pickVabPart, which skips a part with no def. */
    printf("[vab] link %s %s\n",
           g.vab.linkFromId.empty() ? "src" : "dest", bp.id.c_str());
    fflush(stdout);
    if(g.vab.linkFromId.empty()) {
        g.vab.linkFromId = bp.id;
        g.toast("Link source: %s -- now click the destination", bp.id.c_str());
        return;
    }
    /* The source was picked on an EARLIER click, and Del/X can have removed it
       since (link mode outlives a delete). A link from a part that is no longer
       in the build feeds nothing -- toShipDef drops it quietly -- and no loop
       check can ever see it, so drop the pick rather than author a ghost. The
       destination click still stands, so stay in link mode. */
    if(buildPartById(g, g.vab.linkFromId) == nullptr) {
        g.toast("The link source is gone -- click it again");
        g.vab.linkFromId.clear();
        return;
    }
    if(bp.id == g.vab.linkFromId) {
        g.toast("Source and destination must differ");
        return;
    }
    for(size_t i = 0; i < g.vab.build.fuelLinks.size(); i++) {
        const BuildShip::FuelLink &fl = g.vab.build.fuelLinks[i];
        if(fl.from == g.vab.linkFromId && fl.to == bp.id) {
            g.toast("%s already feeds %s", fl.from.c_str(), fl.to.c_str());
            g.vab.linkMode = false;
            g.vab.linkFromId.clear();
            return;
        }
    }
    const PartDef *ld = g.parts.find("fuel_link");
    if(ld == nullptr) {
        g.toast("The catalog has no \"fuel_link\" part");
        g.vab.linkMode = false;
        g.vab.linkFromId.clear();
        return;
    }
    /* A loop cannot drain, so build_ship throws on one -- at launch, inside a
       UI handler, where the player has no undo. Refuse it HERE instead, where
       the build is still on the table and the pair they clicked is the thing to
       change. Checked over fuel GROUPS, exactly as build_ship groups them, so a
       link this accepts cannot turn into a launch-time throw (#291).
       Two refusals, two sentences: a def loaded off disk can arrive already
       looping, and naming THAT loop blames the player for a link they did not
       just make -- and would refuse every later click with the wrong reason. */
    const std::string existing = g.vab.build.fuelLinkLoop();
    if(!existing.empty()) {
        printf("[vab] fuel link refused: the design already loops: %s\n",
               existing.c_str());
        fflush(stdout);
        g.toast("This design already has a fuel-link loop: %s -- delete a link",
                existing.c_str());
        g.vab.linkMode = false;
        g.vab.linkFromId.clear();
        return;
    }
    const BuildShip::FuelLink probe{ld, "", g.vab.linkFromId, bp.id};
    const std::string loop = g.vab.build.fuelLinkLoop(&probe);
    if(!loop.empty()) {
        printf("[vab] fuel link refused (a loop cannot drain): %s\n",
               loop.c_str());
        fflush(stdout);
        g.toast("Fuel links cannot form a loop: %s", loop.c_str());
        g.vab.linkMode = false;
        g.vab.linkFromId.clear();
        return;
    }
    BuildShip::FuelLink fl;
    fl.def = ld;
    int n = (int)g.vab.build.fuelLinks.size() + 1;
    for(;;) {   // a unique "<part>_<n>" id among the existing links
        fl.id = ld->name + "_" + std::to_string(n);
        bool dup = false;
        for(size_t i = 0; i < g.vab.build.fuelLinks.size(); i++) {
            if(g.vab.build.fuelLinks[i].id == fl.id) { dup = true; break; }
        }
        if(!dup) { break; }
        n++;
    }
    fl.from = g.vab.linkFromId;
    fl.to = bp.id;
    g.vab.build.fuelLinks.push_back(fl);
    printf("[vab] fuel link %s: %s -> %s\n", fl.id.c_str(), fl.from.c_str(),
           fl.to.c_str());
    fflush(stdout);
    g.toast("Fuel link: %s feeds %s", fl.from.c_str(), fl.to.c_str());
    g.vab.linkMode = false;
    g.vab.linkFromId.clear();
}

void vabDeleteSelected(Game &g) {
    // a selected fuel link goes first (the two selections are exclusive)
    if(g.vab.linkSel >= 0 && (size_t)g.vab.linkSel < g.vab.build.fuelLinks.size()) {
        const std::string id = g.vab.build.fuelLinks[(size_t)g.vab.linkSel].id;
        g.vab.build.fuelLinks.erase(g.vab.build.fuelLinks.begin() + g.vab.linkSel);
        g.vab.linkSel = -1;
        g.toast("Deleted fuel link %s", id.c_str());
        return;
    }
    const int sel = g.vab.selected;
    if(sel < 0 || (size_t)sel >= g.vab.build.parts.size()) { return; }
    if(sel == 0) { g.toast("Cannot delete the root part"); return; }
    const std::string id = g.vab.build.parts[(size_t)sel].id;
    if(g.vab.build.removePart(sel)) {
        g.vab.selected = -1;
        vabClearHover(g);
        g.toast("Deleted %s", id.c_str());
    }
}

void vabDetachSelected(Game &g) {
    const int sel = g.vab.selected;
    if(sel < 0 || (size_t)sel >= g.vab.build.parts.size()) { return; }
    if(sel == 0) { g.toast("Cannot detach the root part"); return; }
    const std::string rootId = g.vab.build.parts[(size_t)sel].id;
    BuildShip sub = g.vab.build.detachSubtree(sel);
    if(sub.parts.empty()) { return; }
    g.vab.selected = -1;
    vabClearHover(g);
    // A lone part is not a subassembly -- the palette already has it.
    if(sub.parts.size() == 1) {
        printf("[vab] deleted %s (single part, not stashed)\n", rootId.c_str());
        fflush(stdout);
        g.toast("Deleted %s", rootId.c_str());
        return;
    }
    VabState::Subassembly sa;
    sa.name = (g.vab.build.name.empty() ? std::string("ship") : g.vab.build.name)
              + " > " + rootId;
    sa.ship = sub;
    const int n = (int)sa.ship.parts.size();
    g.vab.subassemblies.push_back(sa);
    printf("[vab] detached %s (%d parts)\n", rootId.c_str(), n);
    fflush(stdout);
    g.toast("Detached %s (+%d) to Subassemblies", rootId.c_str(), n - 1);
}

/* Take the newest staging edit back (#1013) -- labels, and all of one edit at once, since
   half a renumber is not a thing the player meant to undo. The pure half (staging.cpp)
   reconciles rather than overwriting: a part deleted since the edit stays gone, and a part
   whose label moved since the edit stays where it is, each named in its own toast. A label
   that disagrees with the entry means the entry describes a build that no longer exists,
   and inventing a number for it is how an undo starts destroying work.

   No redo, deliberately: autoStage is deterministic, so taking its plan back and pressing
   Auto-stage again IS the redo, and a single retype is still a retype. */
void vabUndoStaging(Game &g) {
    if(g.vab.stagingUndo.empty()) {
        printf("[vab] undo: nothing to take back\n");
        fflush(stdout);
        g.toast("Nothing to undo -- no staging edit since this build was loaded");
        return;
    }
    std::vector<std::string> notes;
    const int back = (int)undoStagingEdit(g.vab.build, g.vab.stagingUndo, notes);
    printf("[vab] undo: %d label(s) back\n", back);
    /* A bulk undo over a hull the player has been editing for an hour can fail to reach
       every part. The log names the first few; past that it turns into a wall. */
    const size_t shown = notes.size() < 4 ? notes.size() : 4;
    for(size_t i = 0; i < shown; i++) { printf("[vab] undo: %s\n", notes[i].c_str()); }
    if(notes.size() > shown) {
        printf("[vab] undo: ... and %d more part(s) left as they are\n",
               (int)(notes.size() - shown));
    }
    fflush(stdout);
    /* The names do NOT reach the banner: each one runs to ~95 characters, wider than the
       screen in the toast font -- the defect #1027 fixed on the Auto-stage side -- and a part
       id shown for three seconds is not actionable. The count is: part of the edit did not
       come back. */
    if(!notes.empty()) {
        g.toast("Undo: %d part%s back -- %d left as they are", back, back == 1 ? "" : "s",
                (int)notes.size());
    } else if(back == 0) { g.toast("Undo: nothing left in the build to take back"); }
    else if(back == 1) { g.toast("Undo: 1 part back to its previous label"); }
    else { g.toast("Undo: %d parts back to their previous labels", back); }
}

/* The ladder's step buttons (#1022) are the same two calls the unit tests exercise
   (staging.h: partStepStage / rungStepStage); these only say which build and which undo
   stack they act on. The clamps, the "a rung moves EVERY part carrying the label" rule and
   the typed-vs-bulk recording all live with the data, where a test can reach them. */
void vabStepStage(Game &g, int part, int delta) {
    partStepStage(g.vab.build, g.vab.stagingUndo, part, delta);
}

void vabStepStageRung(Game &g, int label, int delta) {
    rungStepStage(g.vab.build, g.vab.stagingUndo, label, delta);
}

namespace {

// Ship-def identity for the VAB is a NAME ("racer"). Paths and ".json" are
// reduced to the stem.
std::string shipDefStem(const std::string &spec) {
    std::string s = spec;
    while(!s.empty() && (s.back() == '/' || s.back() == '\\')) { s.pop_back(); }
    const size_t slash = s.find_last_of("/\\");
    if(slash != std::string::npos) { s = s.substr(slash + 1); }
    if(s.size() > 5 && s.compare(s.size() - 5, 5, ".json") == 0) {
        s.resize(s.size() - 5);
    }
    return s;
}

// Resolve a ship-def name (or path) to a file. The dev tree (Game Debug's
// dev-vehicles switch) wins, then the data-dir ships/, then stock res/ships/ --
// so a dev def can stand in for a stock one, which is what a fixture overriding
// stock content needs. When nothing exists, the stock path is what the loader's
// error names.
std::string shipDefFile(const std::string &spec, bool dev_vehicles) {
    if(spec.find('/') != std::string::npos
       || spec.find('\\') != std::string::npos) {
        const std::string p = resdir::path(spec);
        std::error_code ec;
        if(std::filesystem::is_regular_file(p, ec)) { return p; }
    }
    const std::string stem = shipDefStem(spec);
    if(stem.empty()) { return std::string(); }
    std::error_code ec;
    if(dev_vehicles) {
        const std::string dev = resdir::path(kFixtureVehicleRoot + "/" + stem + ".json");
        if(std::filesystem::is_regular_file(dev, ec)) { return dev; }
    }
    const std::string user = datadir::ships() + "/" + stem + ".json";
    if(std::filesystem::is_regular_file(user, ec)) { return user; }
    return resdir::path("res/ships/" + stem + ".json");
}

} // namespace

/* Forget the picks that point into the tree. Whether its build-keyed plan and
   cache survive is the caller's call (vabEnter keeps them across a visit). */
static void forgetPicks(Game &g) {
    vabClearHover(g);
    g.vab.selected = -1;
    g.vab.linkMode = false;
    g.vab.linkFromId.clear();
    // A stale index would flip Del from "detach" to destructive "delete".
    g.vab.linkSel = -1;
}

/* Forget every editor target that names a part of the CURRENT tree. Callers
   replace or empty the tree; the build, the launch config and the subassembly
   stash are theirs. */
static void forgetBuildTargets(Game &g) {
    forgetPicks(g);
    g.vab.seatAssigns.clear();
    g.vab.partWinId.clear();
    g.vab.partWinPlaced = false;
    g.vab.stagingSig = 0;
    g.vab.stagingRows.clear();
    /* The other caches on that key derive from the same build, and 0 is not a real
       invalidation (it is a legal FNV value), so clear them with the rows instead of
       leaving a replaced build's part indices lying around. stagingGroups is the one
       holding raw indices into `parts`. */
    g.vab.stagingGroups.clear();
    /* Every entry here names a part of the build being replaced, and an undo of a build
       that is no longer here is how a load starts putting old numbers on new parts
       (#1013). */
    g.vab.stagingUndo.clear();
    /* An index into the build the ladder row was pointing at (#1022) -- the window clears
       it every frame it is open, so this is the case where the build goes away under it. */
    g.vab.listHover = -1;
    // 0 is "no cache", but it is also a legal FNV value, so make the map
    // unconditionally empty rather than relying on the sentinel.
    g.vab.partIndex.clear();
}

void vabSave(Game &g, const char *name) {
    // Always saved to the data dir's ships/ (user content).
    const std::string stem = shipDefStem(name != nullptr ? name : "");
    if(stem.empty()) {
        g.toast("Save FAILED: empty name");
        return;
    }
    g.vab.build.name = stem;   // the save name IS the ship's identity
    datadir::make_dir(datadir::ships());
    const std::string out = datadir::ships() + "/" + stem + ".json";
    if(save_ship_def(g.vab.build, out.c_str())) {
        printf("[vab] saved %s (%d parts)\n", stem.c_str(), (int)g.vab.build.parts.size());
        fflush(stdout);
        g.toast("Saved %s", stem.c_str());
    } else {
        g.toast("Save FAILED: %s", stem.c_str());
    }
}

bool vabLoad(Game &g, const char *name) {
    const std::string spec = name != nullptr ? name : "";
    const std::string stem = shipDefStem(spec);
    const std::string file = shipDefFile(spec, g.dev_vehicles);
    if(file.empty()) {
        printf("[vab] load failed %s: empty name\n", spec.c_str());
        fflush(stdout);
        g.toast("Load failed: empty name");
        return false;
    }
    ShipDef def;
    try {
        def = load_ship_def(file.c_str(), g.parts);
    } catch(const std::exception &e) {
        printf("[vab] load failed %s: %s\n", stem.c_str(), e.what());
        fflush(stdout);
        g.toast("Load failed: %s", e.what());
        return false;
    }
    if(def.parts.empty()) {
        printf("[vab] load failed %s: no parts\n", stem.c_str());
        fflush(stdout);
        g.toast("Load failed: %s (no parts)", stem.c_str());
        return false;
    }
    /* Replace the current build, then re-aim the editor (not a scene entry). */
    const int droppedSeats = (int)g.vab.seatAssigns.size();
    g.vab.build = BuildShip::fromShipDef(def);
    forgetBuildTargets(g);
    vabAimCamera(g);
    snprintf(g.vab.saveName, sizeof(g.vab.saveName), "%s", stem.c_str());
    /* A design on disk holds no people (crew stands on the pad), and loading it
       replaces every part in the build, so the seats the player named belong to
       parts that are no longer here. Say so: the next launch falls back to the
       pad's line, and a player who named a crew cannot otherwise see the choice
       go (issue #288). Do NOT claim the loaded design has no seats -- it may have
       plenty, just not these ones. */
    if(droppedSeats > 0) {
        printf("[vab] dropped %d seat assignment(s): the loaded design replaced "
               "the parts they name\n", droppedSeats);
        fflush(stdout);
        g.toast("%d seat assignment%s dropped: the loaded design replaced the "
                "seats they name", droppedSeats, droppedSeats == 1 ? "" : "s");
    }
    printf("[vab] loaded %s (%d parts)\n", stem.c_str(), (int)g.vab.build.parts.size());
    fflush(stdout);
    g.toast("Loaded %s (%d parts)", stem.c_str(), (int)g.vab.build.parts.size());
    return true;
}

void vabClearBuild(Game &g) {
    assert(sceneIs(g, SceneId::Vab) && "clear runs only while the editor is up");
    const int n = (int)g.vab.build.parts.size();
    g.vab.build = BuildShip{};
    /* An armed tool would root itself on the next viewport click, so the
       workspace would not stay empty. */
    g.vab.armed.clear();
    g.vab.armedAsm = -1;
    g.vab.ghostRoll = 0.0;
    forgetBuildTargets(g);
    snprintf(g.vab.saveName, sizeof(g.vab.saveName), "untitled");
    vabAimCamera(g);   // an empty build re-frames on the origin
    printf("[vab] cleared the workspace (%d parts removed)\n", n);
    fflush(stdout);
    g.toast("Workspace cleared");
}

void vabLaunch(Game &g) {
    if(g.vab.build.parts.empty()) { g.toast("Nothing to launch"); return; }
    /* The editor prunes the seat plan once per frame (vabUpdate), so the plan
       can still name a part that left the build when the launch reads it in
       that same frame. The fill loop below treats the plan as the player's last
       word on the crew, so prune first: an entry naming a part that is not in
       this build has no seat to fill. */
    vabPruneSeats(g);
    ShipDef def = g.vab.build.toShipDef();
    // Launch config from the top bar dropdowns, with the startup defaults
    // (the home body + the pad) as fallback.
    TerrainBody *hb = g.home;
    if(!g.vab.bodyName.empty()) {
        TerrainBody *b = g.sys.find(g.vab.bodyName);
        if(b != nullptr) { hb = b; }
    }
    const std::string scName = g.vab.scenarioName.empty() ? "pad" : g.vab.scenarioName;
    const ScenarioDef *sc = scenario_by_name(scName);
    /* Ask before anything is built (the same question --startship asks at its own door):
       a bed that cannot work on this body must be refused here, because the alternative
       is spawn_vehicle throwing inside an imgui handler, which is a SIGABRT and a lost
       game (#291). */
    if(const std::string why = bed_refusal(*sc, *hb); !why.empty()) {
        printf("[vab] launch refused: %s\n", why.c_str());
        fflush(stdout);
        g.toast("%s", why.c_str());
        return;
    }
    const StaticBuilding *site = nullptr;
    if(sc->on_pad) {
        site = find_launch_site(hb, g.vab.siteName);
        if(site == nullptr) {
            g.toast("No launch site on %s", hb->name.c_str());
            return;
        }
        /* One deck, one ship (#231): two ships on a pad sit inside each
           other's grounded proximity radius, so the railed one wakes on the
           first tick and the pair torque each other. Ask rather than tell --
           the out is right there, and nothing silently relocates. */
        if(Vehicle *blocker = findPadOccupant(site, g.vehicles)) {
            printf("[vab] launch refused: '%s' occupies '%s'\n",
                   blocker->displayName().c_str(), site->id.c_str());
            fflush(stdout);
            /* Deferred by construction: the card answers on a later frame, so
               the callback re-finds the occupant and re-resolves the site by
               ID instead of holding this pointer -- and the BODY by NAME, which
               the same rule requires (game.h: a Question callback captures
               identity, never a pointer). Holding hb segfaults when a system
               switch while the card is up frees it. ui_remove_vehicle's own
               guards (crew aboard, last ship) do the refusing. A crew policy
               for pad clearing is the open half of #231. */
            const std::string padName = hb->name;
            std::string siteId = site->id;
            g.ask(blocker->displayName() + " is standing on " + site->display_name
                    + ". Clear the pad?",
                  {"Clear the pad", "Cancel"},
                  [&g, padName, siteId](int choice) {
                if(choice != 0) { return; }
                /* Both lookups are total here, and that is an invariant rather
                   than a hope: a card cannot outlive the world it was asked in,
                   because every teardown drops it (clearEphemeralState, #304)
                   and a system switch always runs a teardown. So the body and
                   the site this callback named are still the ones that asked --
                   tests/test_hooks.cpp pins the drop, and the toasts that used
                   to sit on these two nulls were dead code. */
                TerrainBody *padBody = g.sys.find(padName);
                assert(padBody != nullptr
                       && "a Question outlived the system it was asked in");
                StaticBuilding *padSite = find_launch_site(padBody, siteId);
                assert(padSite != nullptr
                       && "a launch site vanished under a live Question");
                Vehicle *occ = findPadOccupant(padSite, g.vehicles);
                if(occ == nullptr) {
                    g.toast("The pad is clear now");
                    return;
                }
                g.ui_remove_vehicle(occ);
            });
            return;
        }
    }
    /* A kerbal-rooted build is a PERSON, and a person is one part (part.h). The
       palette hides kerbal parts, so this only bites a def loaded from a file
       (--vab, the VAB's load). Guard rather than throw: place_vehicle_def's
       throw would land inside a UI handler, and a launch is something the player
       can undo by editing the build. */
    if(!kerbalDefConsistent(def)) {
        printf("[vab] launch refused: '%s' is kerbal-rooted but has %d parts\n",
               def.name.c_str(), (int)def.parts.size());
        fflush(stdout);
        g.toast("Launch refused: a staff member must be a single part");
        return;
    }
    /* Crew chosen in the part window: validate it BEFORE the ship exists. A
       person who is not standing on the pad (taken by an earlier launch, left
       behind by a system switch) cannot be put in a seat, and a ship that
       launched with the seat half-filled reads like a success. */
    const bool pickedCrew = !g.vab.seatAssigns.empty();
    if(pickedCrew) {
        const std::string why = vabSeatProblem(g);
        if(!why.empty()) {
            printf("[vab] launch refused: %s\n", why.c_str());
            fflush(stdout);
            g.toast("Launch refused: %s", why.c_str());
            return;
        }
    }
    /* defPath "": the ship was built in memory -- no file to respawn from.
       build_ship throws on a data bug the build can still be holding (a
       fuel-link loop: vabLinkClick refuses to author one, a def loaded off disk
       may already contain one). place_vehicle_def frees the half-built vehicle
       and rethrows, so the build and the crew plan are untouched -- report it
       the way vabLoad does rather than letting a throw land in an imgui handler,
       which is a SIGABRT and a lost game (#291). */
    Vehicle *v = nullptr;
    try {
        v = place_vehicle_def(g, def, "", def.name, hb, sc, site);
    } catch(const std::exception &e) {
        printf("[vab] launch refused: %s\n", e.what());
        fflush(stdout);
        g.toast("Launch refused: %s", e.what());
        return;
    }
    // Left live (NOT on rails) so it is player-controlled.
    if(!sc->on_pad) { spawn_vehicle(v, *sc, hb, g.sys, 0.0, g.time); }
    // Crew, after the reposition so the ship is where the player launched it
    // before the roster is consulted.
    if(pickedCrew) {
        /* Every named person, in their named seat -- and NOTHING else fills.
           An unassigned seat flies empty: the player chose the crew, so the
           FIFO line stays on the pad. A build part keeps its id through
           toShipDef -> build_ship (vehicle.cpp), which is what makes the
           partId key survive here. A slot named EMPTY (profileId 0) is skipped
           rather than dropped from the list, so it stays a choice (issue #287). */
        for(const VabState::SeatAssign &a : g.vab.seatAssigns) {
            if(a.profileId == 0) { continue; }
            size_t pi = (size_t)-1;
            for(size_t i = 0; i < v->parts.size(); i++) {
                if(v->parts[i]->id == a.partId) { pi = i; break; }
            }
            Part *suit = takeCrewById(g.sys, a.profileId);
            assert(pi < v->parts.size() && suit != nullptr);   // checked above
            fill_seat(v, pi, g.sys, suit, a.slot);
        }
    } else {
        spawn_crew(v, g.sys);
    }
    g.select_vehicle(v);
    vabClearHover(g);
    g.vab.armed.clear();
    g.vab.ghostRoll = 0.0;
    g.vab.selected = -1;
    /* The plan was consumed: those people are aboard, no longer standing on the
       pad. Keep the names and the NEXT launch of this build refuses over people
       who are already in orbit. */
    g.vab.seatAssigns.clear();
    g.vab.partWinId.clear();
    /* Collapse the stack to [Flight]: the launched ship is the active one now;
       leaving the editor's camera pose would make the next vabOpen skip
       capturing one. */
    enterFlight(g);
    printf("[vab] launched '%s' (%d parts)\n", v->displayName().c_str(),
           (int)g.vab.build.parts.size());
    fflush(stdout);
    g.toast("Launched %s", v->displayName().c_str());
    if(!g.vab.subassemblies.empty()) {
        const int n = (int)g.vab.subassemblies.size();
        g.toast("%d subassemb%s stayed in the VAB", n, n == 1 ? "ly" : "ies");
    }
}

/* --- seat assignments (see vab.h) ------------------------------------------
   The window is a convenience over VabState::seatAssigns; everything that
   matters to the sim happens at launch (vabLaunch). */

namespace {

// A seat of the current build, addressable by (partId, slot).
bool seatExists(const Game &g, const std::string &partId, int slot) {
    const BuildPart *bp = buildPartById(g, partId);
    return bp != nullptr && bp->def != nullptr
        && slot >= 0 && slot < bp->def->crew_capacity;
}

}  // namespace

/* Name a seat, or empty it. profileId 0 is a CHOICE and is stored, not erased:
   the list being non-empty is what tells vabLaunch the player chose the crew
   (game.h), so erasing the last entry would turn "nobody in this seat" back
   into "never asked" and put the pad's FIFO line aboard. */
bool vabAssignSeat(Game &g, const std::string &partId, int slot,
                   uint64_t profileId) {
    if(!seatExists(g, partId, slot)) { return false; }
    for(size_t i = 0; i < g.vab.seatAssigns.size(); i++) {
        const VabState::SeatAssign &a = g.vab.seatAssigns[i];
        if(a.partId != partId || a.slot != slot) { continue; }
        g.vab.seatAssigns[i].profileId = profileId;
        return true;
    }
    g.vab.seatAssigns.push_back({partId, slot, profileId});
    return true;
}

/* Drop assignments whose seat is no longer in the build: Delete and Detach
   renumber the tree under them. A plan for a part that left is gone -- say so,
   because otherwise the next launch silently draws the pad's line again
   (issue #288). The pure rule is pruneSeatPlan (seatplan.h). */
void vabPruneSeats(Game &g) {
    const int dropped = pruneSeatPlan(
        g.vab.seatAssigns,
        [&g](const std::string &partId, int slot) {
            return seatExists(g, partId, slot);
        },
        [&g](uint64_t profileId) -> std::string {
            const KerbalProfile *p = g.roster.find(profileId);
            return p != nullptr ? p->name : std::string();
        });
    if(dropped > 0) {
        g.toast("%d seat assignment%s dropped: no such seat in this build",
                dropped, dropped == 1 ? "" : "s");
        if(g.vab.seatAssigns.empty()) {
            g.toast("No seats named: the next launch draws the pad's line");
        }
    }
    // The window follows its part: no part means no window.
    if(!g.vab.partWinId.empty()
       && !buildPartById(g, g.vab.partWinId)) {
        g.vab.partWinId.clear();
    }
}

std::string vabSeatProblem(const Game &g) {
    StaticBuilding *pad = homeCrewPad(g.sys);
    return seatPlanProblem(
        g.vab.seatAssigns,
        [pad](uint64_t profileId) {
            if(pad == nullptr) { return false; }
            for(const Part *suit : pad->crew) {
                if(suit->kerbal != nullptr && suit->kerbal->id == profileId) {
                    return true;
                }
            }
            return false;
        },
        [&g](uint64_t profileId) -> std::string {
            const KerbalProfile *p = g.roster.find(profileId);
            return p != nullptr ? p->name : std::string();
        });
}

/* One part, one selection. The panel's controls (rotate / stage / Detach /
   Delete) act on g.vab.selected, so a right-click that opens a part window moves
   the edit target too: otherwise the screen shows one part's identity card while
   the buttons edit another. Printing the pick is what makes a 3D pick assertable
   -- the panel's "selected: <id> (<label>)" line is plain imgui Text, which reaches
   --ui-list only through uiText (#601), so a case aiming a pick at a part could not
   otherwise tell whether it hit the part it meant (#311). */
static void vabSelect(Game &g, int idx) {
    g.vab.selected = idx;
    g.vab.linkSel = -1;   // the two selections are exclusive
    printf("[vab] select %d %s\n", idx,
           g.vab.build.parts[(size_t)idx].id.c_str());
    fflush(stdout);
}

/* Open the VAB part window for build part `partIdx`, to be placed near the click
   at (px, py). Any part with a def qualifies: seats are one section of the
   dossier, not the condition for opening it. */
void vabOpenPartWindow(Game &g, int partIdx, int px, int py) {
    if(partIdx < 0 || (size_t)partIdx >= g.vab.build.parts.size()) { return; }
    const BuildPart &bp = g.vab.build.parts[(size_t)partIdx];
    if(bp.def == nullptr) { return; }
    g.vab.partWinId = bp.id;
    g.vab.partWinMx = px;
    g.vab.partWinMy = py;
    g.vab.partWinPlaced = false;   // place it next to the click on the first draw
    /* The dossier's stat rows go through uiText (#601), so --ui-list prints them
       with their values and vab/306 pins the figures off the screen. This line is
       the other face: what the window DECIDED the part carries, in log-style
       short names as --fuel-log prints them (kResources, shipdef.h #334). A case
       that wants the window's spelling pins the rows; one that wants the
       loader's pins this. */
    char res[200];
    res[0] = '\0';
    size_t used = 0;
    for(int r = 0; r < (int)ResourceType::Num; r++) {
        if(bp.def->capacity[r] <= 0.0) { continue; }
        const int n = snprintf(res + used, sizeof(res) - used, "%s%.1f%s %s",
                               used ? ", " : "", bp.def->capacity[r],
                               resourceUnit((ResourceType)r),
                               resourceShort((ResourceType)r));
        if(n < 0 || (size_t)n >= sizeof(res) - used) { break; }
        used += (size_t)n;
    }
    printf("[vab] part window: '%s' seats %d, carries %s\n", bp.id.c_str(),
           bp.def->crew_capacity, res[0] ? res : "nothing");
    fflush(stdout);
}

void vabPickPart(Game &g, int px, int py) {
    int idx = -1;
    PickBodyHit hit;
    if(!pickVabPart(g, px, py, idx, hit)) {
        printf("[vab] part window: nothing under the cursor\n");
        fflush(stdout);
        return;
    }
    vabOpenPartWindow(g, idx, px, py);
    vabSelect(g, idx);
}

/* The build's enclosing box, in the build frame, from the real mesh extents.
   A rotated box is not a box, so the eight corners go over the min/max -- taking
   the part origin plus a radius would under-frame a winged hull, which is what
   the pair of views below and the editor's own aim both need to get right.
   Out: the box's centre and its half-extents. A picture along a known axis wants
   those extents; the turntable, which can spin into any silhouette, wants the
   sphere around them. */
void vabFit(const Game &g, glm::dvec3 &center, glm::dvec3 &half) {
    glm::dvec3 lo(1e30), hi(-1e30);
    const std::vector<BuildPart> &parts = g.vab.build.parts;
    for(size_t i = 0; i < parts.size(); i++) {
        const BuildPart &bp = parts[i];
        const PartDef *d = bp.def;
        if(d == nullptr) { continue; }
        glm::dvec3 blo, bhi;
        if(d->has_mesh_extents) { blo = d->mesh_min; bhi = d->mesh_max; }
        else {
            // No mesh to measure (missing .obj): the authored size, not zero.
            blo = glm::dvec3(-d->radius, -d->radius, -d->height * 0.5);
            bhi = glm::dvec3(d->radius, d->radius, d->height * 0.5);
        }
        for(int c = 0; c < 8; c++) {
            const glm::dvec3 corner((c & 1) ? bhi.x : blo.x,
                                    (c & 2) ? bhi.y : blo.y,
                                    (c & 4) ? bhi.z : blo.z);
            const glm::dvec3 w = bp.localRot * corner + bp.localPos;
            lo = glm::min(lo, w);
            hi = glm::max(hi, w);
        }
    }
    if(lo.x > hi.x) {   // no part was measured: an empty build has nothing to frame
        center = glm::dvec3(0.0);
        half = glm::dvec3(5.0);
        return;
    }
    center = (lo + hi) * 0.5;
    half = (hi - lo) * 0.5;
}

/* How much slack around the fitted ship: a picture with the hull exactly
   filling the frame has no margin to see the frame in, and the selected-part
   tint plus a hover ghost want room at the edge. */
static constexpr double kVabFitMargin = 1.05;

/* Aim the editor's orbit camera at the build tree. */
void vabAimCamera(Game &g) {
    glm::dvec3 center, half;
    vabFit(g, center, half);
    g.vab.center = center;
    if(g.camera != nullptr) {
        Camera *cam = g.camera;
        if(cam->ortho) {
            // A photo view under a new build: aimed means the turntable, so the
            // orthographic box goes with it and the fit below is the perspective one.
            cam->setOrtho(false, 20.0, 0.05, 1000.0);
        }
        cam->toOrbit(g.vab.center);   // also from Free mode
        cam->resetPan();              // the build tree is a new subject (#919)
        /* Fit it, do not guess 30 m. The old constant framed a 2 m pod and put a
           12 m stack off the bottom of the screen; the camera's own frame answers
           at whatever fov the player is using. The turntable spins, so it has to
           hold the silhouette it can wear at ANY angle -- the box's sphere --
           which is why it sits further out than a keyed view does. */
        cam->distance = cam->fitDistance(glm::length(half) * kVabFitMargin);
    }
    // e2e anchor: "the editor camera followed the tree".
    printf("[vab] camera aimed at the build: %d part(s), %.1f m out\n",
           (int)g.vab.build.parts.size(), g.camera ? g.camera->distance : 0.0);
    fflush(stdout);
}

/* The six views' build-frame directions and screen-up hints. The build frame IS
   the flown hull's frame S, whose axes are [port, up, nose] on X/Y/Z (the same
   basis render.cpp hands the flight camera from ship->attitudeBasis(); which way
   round the camera then uses it is #1365) -- so the six pictures run along the
   ship's own axes and mean the same thing whether the hull stands in the editor
   or flies. The up hint is the natural one for each
   picture -- ship-up for the ends and the sides, nose-up for the plan views --
   which also happens to lay the hull's long axis along the screen's long axis
   for four of the six, where a wide window can then spend its width on it. The
   plan views stand the long axis up instead; a portrait capture window is what
   buys those back, not a rotated picture. */
namespace {
struct VabViewPose {
    VabView view;       // keyed, not positional: an index table here would let a
                        // row swap silently send a key at the wrong ship axis
    const char *name;
    glm::dvec3 dir;   // from the ship's centre to the camera, build frame
    glm::dvec3 up;    // screen up, build frame
};
const VabViewPose kVabViews[] = {
    {VabView::Nose,   "nose",   glm::dvec3(0.0, 0.0, 1.0),  glm::dvec3(0.0, 1.0, 0.0)},
    {VabView::Tail,   "tail",   glm::dvec3(0.0, 0.0, -1.0), glm::dvec3(0.0, 1.0, 0.0)},
    {VabView::Right,  "right",  glm::dvec3(1.0, 0.0, 0.0),  glm::dvec3(0.0, 1.0, 0.0)},
    {VabView::Left,   "left",   glm::dvec3(-1.0, 0.0, 0.0), glm::dvec3(0.0, 1.0, 0.0)},
    {VabView::Dorsal, "dorsal", glm::dvec3(0.0, 1.0, 0.0),  glm::dvec3(0.0, 0.0, 1.0)},
    {VabView::Belly,  "belly",  glm::dvec3(0.0, -1.0, 0.0), glm::dvec3(0.0, 0.0, 1.0)},
};
const VabViewPose &viewPose(VabView v) {
    for(const VabViewPose &p : kVabViews) {
        if(p.view == v) { return p; }
    }
    assert(false && "a VabView with no pose row");
    return kVabViews[0];
}
}

/* A fitted orthographic view down one of the ship's axes (#1229:
   reading an airframe's plan off a screen without perspective lying about it).
   Free mode rather than the turntable, because the turntable's whole framing is
   the pitch clamp short of its pole (kPitchLimit), and these views are AT the
   poles of the ship's own axes. Nothing in the editor writes the free pose, so
   it stays where this leaves it, and C (vabResetView) is the way back. */
void vabSetView(Game &g, VabView v) {
    Camera *cam = g.camera;
    if(cam == nullptr) { return; }
    const VabViewPose &pose = viewPose(v);
    glm::dvec3 center, half;
    vabFit(g, center, half);
    g.vab.center = center;

    /* Frame the silhouette the hull actually casts on THIS view, not the sphere
       it lives in. Framing the sphere costs a long thin airframe most of its
       zoom: 17 m of length and 8 m of span in a sphere of radius 8.6 m, which
       from above is a 4 m-wide picture. The box's eight corners over the view's
       own right/up/forward axes give the true width, height and depth. */
    const glm::dvec3 fwd = -pose.dir;
    const glm::dvec3 rgt = glm::cross(pose.up, fwd);
    assert(std::fabs(glm::length(rgt) - 1.0) < 1e-9);   // every pose is square
    double needW = 0.0, needH = 0.0, needD = 0.0;
    for(int c = 0; c < 8; c++) {
        const glm::dvec3 k(center.x + ((c & 1) ? half.x : -half.x),
                           center.y + ((c & 2) ? half.y : -half.y),
                           center.z + ((c & 4) ? half.z : -half.z));
        const glm::dvec3 d = k - center;
        needW = std::max(needW, std::fabs(glm::dot(d, rgt)));
        needH = std::max(needH, std::fabs(glm::dot(d, pose.up)));
        needD = std::max(needD, std::fabs(glm::dot(d, fwd)));
    }
    const double aspect = cam->aspect > 0.0f ? (double)cam->aspect : 1.0;
    const double halfH = std::max(needH, needW / aspect) * kVabFitMargin;
    /* Distance is irrelevant to size under ortho, so it is chosen for the depth
       window: one frame width behind the far face keeps the whole hull, and
       anything the player drags toward the camera, inside near/far. */
    const double frame = std::max(halfH, needW);
    const double dist = needD + frame * 2.0;
    cam->toFree();
    cam->setFreePose(center + pose.dir * dist, fwd, pose.up);
    cam->setOrtho(true, halfH, std::max(0.05, dist - needD - frame), dist + needD + frame);

    // e2e anchor: which view, the hull it measured, and that the fit ran.
    printf("[vab] view %s: hull %.2f x %.2f x %.2f m, frame half-height %.2f m, orthographic\n",
           pose.name, half.x * 2.0, half.y * 2.0, half.z * 2.0, halfH);
    fflush(stdout);
    g.toast("VAB view: %s (C returns the normal camera)", pose.name);
}

/* C in the editor: back to the perspective turntable, re-fitted on the build. */
void vabResetView(Game &g) {
    vabAimCamera(g);
    g.toast("Camera: editor turntable");
}

/* Enter the editor: push the Vab scene (captures the flight camera pose). */
void vabOpen(Game &g) { pushScene(g, SceneId::Vab); }

/* Scene table's enter hook. */
void vabEnter(Game &g) {
    // Seed the launch config once (home body + pad); left alone afterwards.
    // An empty siteName means "the body's default site" (its first
    // VAB_LAUNCH_PAD) until the top-bar combo picks one.
    if(g.vab.bodyName.empty() && g.home != nullptr) { g.vab.bodyName = g.home->name; }
    if(g.vab.scenarioName.empty()) { g.vab.scenarioName = "pad"; }
    // Seed an empty save name from the build; load and clear overwrite it.
    if(g.vab.saveName[0] == 0) {
        snprintf(g.vab.saveName, sizeof(g.vab.saveName), "%s",
                 g.vab.build.name.empty() ? "untitled" : g.vab.build.name.c_str());
    }
    forgetPicks(g);
    /* The part window follows a part of THIS session's build; a build id from a
       previous visit would name a part that no longer exists (or, worse, still
       exists but is not what the player last pointed at). partWinPlaced goes with
       it: without the reset the window is placed nowhere in particular. */
    g.vab.partWinId.clear();
    g.vab.partWinPlaced = false;
    vabAimCamera(g);
    printf("[vab] entered the editor (sim keeps coasting)\n");
    fflush(stdout);
    g.toastLog("VAB -- the sim keeps running");
}

/* Scene table's exit hook: drop only the state that is meaningless once the
   tree is off screen. Deliberately NOT the armed part / selection / roll --
   "Back to game" must leave the editor as you left it. */
void vabExit(Game &g) {
    vabClearHover(g);
    g.vab.linkMode = false;
    g.vab.linkFromId.clear();
}

/* Leave the editor: pop the stack (hands the parked flight camera back). */
void vabClose(Game &g) {
    popScene(g);
    printf("[vab] back to %s (sim keeps coasting)\n", sceneName(curSceneId(g)));
    fflush(stdout);
    g.toastLog("Back from the VAB -- the sim keeps running");
}

/* The editor's mouse half, part 1: hover-pick and ghost preview, which must
   resolve before the 3D pass draws them. WantCaptureMouse here is LAST
   frame's value -- the click half therefore lives in vabClickAfterUI. */
void vabUpdate(Game &g) {
    /* Delete/Detach renumber the tree under an assignment's feet; drop the ones
       that no longer name a seat before the window reads them. */
    vabPruneSeats(g);
    if(ImGui::GetIO().WantCaptureMouse) {
        vabClearHover(g);
    } else {
        vabUpdateHover(g, g.mposX, g.mposY);
    }
}

/* The editor's mouse half, part 2: what a left click DOES. Called after
   ImGui::Render, not from vabUpdate, because the gate has to be THIS frame's
   WantCaptureMouse. --sim-mouse pushes MOTION and BUTTON_DOWN in one
   poll_events batch, so on the frame a click lands, the value vabUpdate
   sampled is still the previous frame's: the cursor read as being over empty
   space, and a click aimed at the palette placed a part THROUGH the palette
   window (measured: a click at 1750,100 inside the Palette rect still
   launched 1 part). A real flick-and-click delivers the same pair in one
   batch, so this is a game bug, not just a harness one.
   Deferring within the frame is safe: lmbPressed is an edge that lives
   exactly one frame (poll_events clears it on entry). The hover it acts on is
   one frame older than the gate -- unavoidable, the ghost is drawn before
   imgui runs -- so a click on the very frame the cursor leaves a window sees a
   cleared hover and does nothing rather than attaching at the wrong parent. */
void vabClickAfterUI(Game &g) {
    if(!g.lmbPressed) { return; }
    if(ImGui::GetIO().WantCaptureMouse) { return; }   // imgui took this click
    if(g.vab.linkMode) {
        vabLinkClick(g);
    } else if(!g.vab.armed.empty() || g.vab.armedAsm >= 0) {
        vabPlace(g);
    } else if(g.vab.hover >= 0) {
        // nothing armed: a plain click selects the hovered part
        /* hover only comes from pickVabPart, which skips a part with no def. */
        vabSelect(g, g.vab.hover);
    }
}
