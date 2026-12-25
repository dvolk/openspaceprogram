// part.cpp -- minting a Part from a catalog def (see part.h).
#include "part.h"

#include <stdexcept>
#include <string>
#include <vector>

#include "body.h"     // create_part_body
#include "consumables.h"  // the fuel slice's apply (#1685 P2)
#include "mesh.h"     // get_mesh
#include "resdir.h"   // resdir::path
#include "shader.h"   // Shader
#include "shipdef.h"  // load_ship_def, PartDef, PartsCatalog, resolveHullMargin
#include "texture.h"  // get_texture

Part *make_part(const PartDef &pd, double hull_margin,
                const std::vector<double> *fuel,
                const std::vector<Experiment> *experiments,
                const std::string &id, Shader *partsshader)
{
    // mass > 0 always: the catalog refuses <= 0 (shipdef.cpp) and the virtual
    // fuel_link def never reaches a Body.
    assert(pd.mass > 0.0);
    Mesh *mesh = get_mesh(std::string("res/") + pd.mesh);
    Texture *tex = get_texture(std::string("res/") + pd.texture);
    Part *p = new Part;
    p->body = create_part_body(mesh, partsshader, tex, (float)pd.mass, hull_margin);
    p->def = &pd;
    p->id = id;
    /* Resolved at build time, so every path must resolve them -- the shroud
       once lived only on the def-spawn path, and loaded engines lost it
       (#278). A def that grows one cannot be forgotten here. */
    if(!pd.chute_mesh.empty()) {
        p->chute_mesh = get_mesh(std::string("res/") + pd.chute_mesh);
        p->chute_texture = get_texture(std::string("res/") + pd.chute_texture);
    }
    if(!pd.shroud.empty()) {
        p->shroud = get_mesh(std::string("res/") + pd.shroud);
        p->shroud_texture = get_texture(std::string("res/") + pd.shroud_texture);
    }
    if(!pd.sleeve.empty()) {
        p->sleeve = get_mesh(std::string("res/") + pd.sleeve);
        p->sleeve_texture = get_texture(std::string("res/") + pd.sleeve_texture);
    }
    if(fuel != nullptr) {
        // Refused upstream (consumables::refuse), so the slice is exactly Num wide;
        // a spawn part passes nullptr and starts with empty tanks (init() fills them).
        consumables::apply(*fuel, p->resources);
    }
    if(experiments != nullptr) { p->experiments = *experiments; }
    return p;
}

/* Load and validate the def a NEW suit is minted from. The two checks are the
   whole contract make_suit relies on, so they run once per def, not once per
   suit (#291). */
ShipDef load_suit_def(const std::string &defPath, const PartsCatalog &cat)
{
    ShipDef def = load_ship_def(resdir::path(defPath).c_str(), cat);
    /* A seat is exactly ONE kerbal-type part (Part::isContainedPerson). A
       multi-part def silently drops the rest; a non-kerbal part breaks
       checkPartInvariants -- a hand-edited save's defPath must be refused
       here, not asserted two calls later. */
    if(def.parts.size() != 1) {
        throw std::runtime_error(std::string("suit: '") + defPath
                                 + "' is not exactly one part (got "
                                 + std::to_string(def.parts.size()) + ")");
    }
    const PartDef *pd = def.parts[0].def;
    if(pd->type != "kerbal") {
        throw std::runtime_error(std::string("suit: '") + defPath + "' is a '"
                                 + pd->type + "' part, not a kerbal suit");
    }
    return def;
}

Part *make_suit(const ShipDef &def, Shader *partsshader)
{
    /* load_suit_def's contract, asserted before the deref: a ShipDef that
       skipped it can still carry a null def (toShipDef copies BuildPart::def,
       and a BuildPart whose part the catalog lost has one). */
    assert(def.parts.size() == 1 && def.parts[0].def != nullptr
           && def.parts[0].def->type == "kerbal");
    const PartDef *pd = def.parts[0].def;
    Part *suit = make_part(*pd,
                           resolveHullMargin(def.hull_margin, pd->hull_margin),
                           nullptr, nullptr, def.parts[0].id, partsshader);
    // A partly-burned suit re-seeds full here: right for a fresh crew member.
    suit->fillTanks();
    return suit;
}
