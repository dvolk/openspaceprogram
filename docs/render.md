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
enum Slot : int { MVP, Normal, CameraPos, SeaColor, LightDirection, Time, CamRel,
                  HazeColor, HazeParams, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = { ... };
static_assert(NAMES.size() == (size_t)COUNT, "oceanShader: slots and names drifted");
}
```

- The registration site passes `uniformsOf(OceanU::NAMES)` -- it no longer carries
  its own list.
- The draw sites write `setUniform_vec3(OceanU::CamRel, ...)`.
- Adding a uniform means adding a name and an enum member; every existing draw
  site keeps its meaning. Dropping one means deleting the name and the member,
  and the slots after it move by themselves. Before this, dropping one meant
  hand-renumbering every later index in every file that writes the program.
- The `static_assert` refuses a list that stops matching its enum count. (A list
  LONGER than `COUNT` is already a compile error; `MAX_NUM_UNIFORMS` = 16 is
  still checked at load, with the excess names dropped and reported.)

The rename landed value-preserving: all 74 index sites took the member whose
value equalled the literal they replaced, and the GL-layer log of a pad view and
an orbit view came out identical (same dead-slot warnings, no `GL_` errors).

## 2 · What is still positional, and where the traps are

- **Attrib locations** are a second positional contract: `glBindAttribLocation`
  in `shader.cpp` binds the attrib list by index, and the mesh builders
  (`mesh.cpp`) hard-code matching locations. Not covered by the enums above.
  `cloudShader` is the sharp edge: its third attrib is named `uvParam` while the
  mesh hands it its colour array -- pinned by a comment and by
  `tests/test_surfmap.cpp`, not by the compiler.
- **Samplers declared in GLSL but absent from the registration list** work only
  because they default to texture unit 0 and the C++ binds `GL_TEXTURE0`:
  `terrainShader.detailTex`, `partsShader.mytexture`, `billboardshader.mytexture`.
  `cloudShader` registers its sampler (`coverage_tex`) and writes it, and skybox
  pins `skybox` once at creation. Three answers to one question, so a future
  multi-texture shader must register its sampler rather than lean on the default.
- **A program can be drawn by a path that assumes a bigger slot map.** A star is
  a `TerrainBody`, so `TerrainBody::Draw` writes the terrain slot numbers into
  `sunShader`, which registers 4. The setter's bounds check refuses the rest, so
  today it is 5 silent no-ops per pass plus load-time warnings. #1527.
- **Dead slots**: `terrainShader.color` and `sunShader`'s `Normal`,
  `lightDirection`, `color` are declared in GLSL but unused by `main()`, so the
  linker drops them and their locations are `GL_INVALID_INDEX` (the load-time
  `WARNING: ... has no uniform named ...` lines). Removing one is now a
  two-line edit rather than a renumbering, which is what #1527/#1528 want.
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
passes `--gl-debug`.
