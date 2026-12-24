# Shaders: slots, names, and what is still positional

Reference for anyone touching a shader program here. Like docs/terrain.md, this
is a map of what the code does TODAY. Numbers are snapshots -- re-derive them
(the last section says how) rather than trusting the text.

## 1 · The uniform slot law (#1505, 2026-12-13)

`Shader::registerUniforms` fills `m_uniforms[i]` from the i-th registered name,
and `setUniform_*(index, ...)` addresses that array, not a GL location. So the
registration ORDER is the slot number, and a draw site that writes a bare
integer is making a promise across files.

One program now spells its contract once, in `src/shader.h`:

```cpp
namespace OceanU {
enum Slot : int { Normal, SeaColor, LightDirection, Time, CamRel,
                  HazeColor, HazeParams, Atmos, SeaParams, CloudParams, CloudTex,
                  OceanRadius, CamAlt, CamRadial, CamFwd, CamRight, CamUp,
                  TanHalf, Viewport, ZNear, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = { ... };
static_assert(noHoles(NAMES), "oceanShader: NAMES has a hole, COUNT is wrong");
}
```

- The registration site passes `uniformsOf(OceanU::NAMES)` -- it no longer carries
  its own list.
- The draw sites write `setUniform_vec3(OceanU::CamRel, ...)`.
- Adding a uniform means adding a name and an enum member; every existing draw
  site keeps its meaning. Dropping one means deleting the name and the member,
  and the slots after it move by themselves. Before this, dropping one meant
  hand-renumbering every later index in every file that writes the program.
  The caveat: a slot number only means something to the program it is written
  into. Dropping `TerrainU::Color` moved `Anchor` from 4 to 3, which is INSIDE
  the 4-slot `sunShader` -- a refusal became a dead-location no-op, and would
  become a wrong colour the day #1527 gives that slot a live meaning. See the
  star bullet in §2 before dropping anything a star draws with.
- A list LONGER than `COUNT` is a compile error. A list SHORTER than it is not:
  the array's declared type is already `std::array<const char *, COUNT>`, so the
  gap fills with `nullptr` and `strcmp` in `uniformIndex`/`registeredAs` walks
  into it. So the assert checks for a HOLE (`noHoles(NAMES)`), not for a size --
  `static_assert(NAMES.size() == COUNT)` was the first attempt and is a tautology.
- What still compiles: swapping two names WITHIN a `NAMES` array, or writing one
  program's member at another program's draw site when the numbers agree
  (`LineU::VP` and `Line2U::MVP` are both 0). Only a load-time check against the
  linked program's real uniforms would catch those, which is adjacent to what
  #1528 asks for.

The rename landed value-preserving: all 74 index sites took the member whose
value equalled the literal they replaced, and the GL-layer log of a pad view and
an orbit view came out identical (same dead-slot warnings, no `GL_` errors).

### Shared shader code (#1503, 2026-12-13)

`LoadShader` expands `#include "name"` (or `<name>`) line by line before the
source reaches the driver, resolved next to the including file. Only a line that
BEGINS with the directive counts -- this repo's prose quotes `#include "name"` in
comments, and an unanchored search would expand those. An include loop asserts,
though the guard is lexical: a loop spelled with `./` or `../` never repeats the
joined string, so a 16-deep cap backs it. Expansion is textual, so an include
above `#version` reaches the driver and the driver refuses it. Nothing is
include-ONCE: a diamond of chunks injects a chunk twice and the driver calls it a
redefinition. Nine chunks live in `res/shaders/common/`: `haze.glsl` (the #1497
law; expects `camRel`, `hazeColor`, `hazeParams`), `daylight.glsl` (the #1624 day
gate; terrain, ocean, clouds, atmosphere and parts all read it), `skylight.glsl`
(the #1498 ambient law; terrain and parts, #1770), `specular.glsl` (the GGX sun
lobe; terrain and parts, #1772), `skylaw.glsl` (#1715, #1707 and #1772: `domeSky`
for the dome that paints the sky and `skyReflect` for the sea and parts that
mirror it; expects `daylight.glsl` first), `water.glsl` (terrain and ocean),
`waterfog.glsl` and `cloudshadow.glsl`
(terrain, ocean and parts), `noise.glsl` (terrain). Each expects its inputs from
whoever includes it, so the uniform declarations stay in the programs.
`partsShader.fs` takes the body's environment through `PartEnv` (#1770) for
skylight, haze, murk and cloud shadow, and its material response (#1772) shares
the ground's GGX lobe and the sea's sky mirror; per-part finish (`paint`/`gloss`/
`metal`/`matte` in `parts.json`, resolved in `shipdef.cpp`) sets roughness/metal.
The presets are satin/matte since #1776 (`paint` 0.82/0, `gloss` 0.42/0,
`metal` 0.62/0.35, `matte` 0.95/0) and the parts sky mirror falls off as
`(1 - rough)^2`; `DrawOpts`/`PartDef` default to `paint` so site buildings match.
Parts also soften the daylight split (#1776): direct ×0.8 and the skylight fill ×5
(capped at 0.6) so a vertical hull's shadow side does not read near-black at noon;
terrain keeps the raw #1498 law. The VAB/ghost branch (`flatLight > 0`) stays the
old studio look. The cloud deck
itself is still unfogged (#1502) and the ocean keeps its own light law (#1499).

### Part albedo (#1774)

Part textures are baked, not hand-painted: `utils/art/gen_part_textures.py`
rasterises a family's UV islands and shades each texel from its interpolated 3D
position and face normal (normalised by the mesh's radius/height, so one canvas
serves every sibling that shares the layout; the two nose cones came out of the
lathe packer with different atlases, so r1h2 gets its own canvas). Rings, seams,
cap bands, heat shields and the engine's throat/bronze-exit gradient are
`coords()`-based painters; a small position-keyed grain breaks flat plastic.
`common/specular.glsl` and `skylaw.glsl` then give those albedos their highlight
and sheen. The nose caps and adapters had a shared-vertex UV projection that
overlapped itself, so `utils/art/repack_uv.py` gave their faces a flat per-face
atlas before baking; the decoupler-radial/barometer/rcs-box/chute_radial boxes
map the whole 0..1 square per face, so their canvases are designed in UV space.
The deployed canopy is a double-sided dome from `gen_chute_canopy.py` with
cylindrical gore UVs, painted procedurally into `chute.png` (u around, v 0 apex
to 1 rim; still no mesh to rasterise). Hulls are dark with white stripes (tanks
4 x 45 deg, the cone capsule one stripe) and adapters off-white; the four pucks
share one mesh with separate canvases (battery, dark/yellow reaction wheel,
red/yellow hazard RTG, dark mono tank). Plane parts follow the same model:
`gen_wing.py` lays one normalised slot atlas for every wing and control surface
(`wing.png` amber accent; aileron green, elevator red, rudder blue), while
gear/leg/jet/solar-panel canvases are baked from their own repacked or existing
islands. Building skins are baked too: the space-port pad
(space_port.obj UVs repacked by repack_uv.py), runway (gen_runway.py maps the
deck to the full canvas, u along the 2 km and v across, with the banked
shoulders on a dark strip below the edge line), station and dock (gen_station.py
repacks per-face islands) and balloon platform (gen_platform.py band layout:
spherical balloons and cylindrical tethers wrap u past 1, folded into the canvas
by the baker; deck planar). The EVA kerbal is a baked cucumber skin too
(`kerbal.png`: ribbed green gherkin, pale warts, stem/blossom scars, base colour
`KERBAL_RGB` so the roster complexion tint still applies). What stays flat: the
ladder fill (one grey on the now-repacked box) and the engine shrouds' 4x4
fills. All 37 canvases are pinned in `check_mesh_pins.py`, and the baker refuses
a family whose parts or buildings do not share the source mesh's UV layout.

## 2 · What is still positional, and where the traps are

- **Attrib locations** are a second positional contract: `glBindAttribLocation`
  in `shader.cpp` binds the attrib list by index, and the mesh builders
  (`mesh.cpp`) hard-code matching locations. Not covered by the enums above, but
  each registered name is now checked after link against `glGetAttribLocation`:
  a bound-but-undeclared name (which links to `-1`) or a driver reassignment
  prints an ERROR. It paid for itself on first boot -- `billboardshader`
  registered a `normal` its `.vs` never reads, so the mesh was feeding normals
  into nothing (registration and the two unread `in`s dropped, #1529). What the
  check cannot catch is a REORDERED list: the driver honours explicit bindings,
  so the shader genuinely reads `position` from array 0 and it is the mesh's
  intent that moved. Only naming the attribs at both ends would.
  `cloudShader` is the sharp edge: its third attrib is named `uvParam` while the
  mesh hands it its colour array -- pinned by a comment and by
  `tests/test_surfmap.cpp`, not by the compiler.
- **Samplers declared in GLSL but absent from the registration list** work only
  because they default to texture unit 0 and the C++ binds `GL_TEXTURE0`:
  `terrainShader.detailTex`, `billboardshader.mytexture`.
  `cloudShader` registers its sampler (`coverage_tex`) and writes it, parts
  registers `mytexture` + `cloudTex` (unit 1, `setPartEnv`), and skybox pins
  `skybox` once at creation. A future multi-texture shader must register its
  sampler rather than lean on the default.
- **A program can be drawn by a path that assumes a bigger slot map.** A star is
  a `TerrainBody`, so `TerrainBody::Draw` writes the terrain slot numbers into
  `sunShader`, which registers 4: per pass, 4 writes are out of range (CamRel,
  HazeColor, HazeParams, SkyParams) and 3 pass the bounds check only to die on a
  dead location (Normal, LightDirection, Anchor); `GeoPatch::Draw` adds Anchor at
  a dead location once per patch. Nothing breaks and nothing says so. #1527.
- **Dead slots**: `sunShader`'s `Normal`, `lightDirection`, `color` are declared
  in GLSL but unused by its `main()`, so the linker drops them and their
  locations are `GL_INVALID_INDEX` (the load-time `[shader] ... asks for no
  uniform named ...` lines; #1586 renamed them off the `WARNING` spelling).
  `terrainShader.color` was the fourth and is gone (#1528):
  dropping it was two lines of C++, one line of GLSL, and the slots after it
  moved by themselves -- which is the edit #1505 bought.
- **PostFX builds its list at runtime** from `FX_DEFS` and uses name-based
  setters, so it is deliberately outside the enum scheme.

## 3 · How to re-derive the picture

```
grep -rn 'setUniform_[a-z0-9]*([0-9]' src/          # any bare index left
grep -rn 'no uniform named' <a --gl-debug run log>   # dead slots, at load
```

The setter bounds check (`shader.cpp`) silently ignores an out-of-range index and
a `GL_INVALID_INDEX` location, so nothing reddens unless a run is watching the
load-time warnings -- e2e's `DEFAULT_FORBID` `GL_` only bites when the case
passes `--gl-debug`. Two different refusals hide behind that one sentence: an
index past the registered list, and an in-range index whose location the linker
dropped. And the warning line names the program's VERTEX file whatever the
stage (`reportAttribLocations` prints `shaderProgramFileName[0]`), so
`[shader] sunShader.vs asks for no uniform named color` is about the program, not that
file. (#1586 renamed the line: the old spelling carried a `WARNING`, which every red-hunting
grep reads, and three of these per boot are legitimate -- the compiler optimizing a uniform
out. What the rename costs is the ability to tell those three from a FOURTH, which would be a
mistyped name; nothing pins the count yet.)
