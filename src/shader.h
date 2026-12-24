#ifndef SHADER_INCLUDED_H
#define SHADER_INCLUDED_H

#include <array>
#include <string>
#include <vector>
#include <GL/glew.h>
#include <glm/glm.hpp>

class Camera;
class Shader;

std::string LoadShader(const std::string& fileName);

/* Shared file-asset registry: lookup-or-load, ONE program per file. The
   registry owns the Shader. Registration happens at load, so every caller of
   one file must pass the same lists. */
Shader *get_shader(const std::string &path,
                   const std::vector<const char *> &attribs,
                   const std::vector<const char *> &uniforms);

/* The six world shaders, registered ONCE. get_shader's first registration
   wins: a second caller with different lists only prints an ERROR and keeps
   the first program, so the positional indices silently disagree. */
struct WorldShaders {
    Shader *terrain;
    Shader *sun;
    Shader *atmosphere;
    Shader *cloud;
    Shader *ocean;
    Shader *ring;
};
WorldShaders get_world_shaders();

/* The enum is the slot number, NAMES is what gets registered at it, and noHoles
   below refuses a list with a gap: a dropped uniform then moves the later slots
   instead of painting a neighbour (#1505). Attrib locations stay positional. */
template <size_t N>
std::vector<const char *> uniformsOf(const std::array<const char *, N> &names) {
    return std::vector<const char *>(names.begin(), names.end());
}

// NAMES shorter than its enum is NOT a compile error -- the array's type already
// is COUNT -- it is a nullptr that glGetUniformLocation and the strcmps in
// registeredAs/uniformIndex walk into. Hence the hole check, not a size check.
constexpr bool noHoles(const auto &names) {
    for(const char *p : names) { if(p == nullptr) return false; }
    return true;
}

namespace TerrainU {
enum Slot : int { MVP, Normal, LightDirection, Anchor, CamRel, HazeColor,
                  HazeParams, SkyParams, DetailMix, WaterParams, WaterTime,
                  Palette, PaletteLat, PaletteCount, PaletteLatCount,
                  ColourParams, ColourParams2, ColourParams3, SeaColour,
                  CloudParams, CloudTex, ShadowVP, ShadowParams, ShadowTex,
                  SeaShelf, TerraceStep, PlanetRadius, SeaMask, WaterRadius,
                  CamAlt, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = {
    "MVP", "Normal", "lightDirection", "anchor", "camRel",
    "hazeColor", "hazeParams", "skyParams", "detailMix",
    "waterParams", "waterTime",
    "palette[0]", "paletteLat[0]", "paletteCount", "paletteLatCount",
    "colourParams", "colourParams2", "colourParams3", "seaColour",
    "cloudParams", "cloudTex", "shadowVP", "shadowParams", "shadowTex",
    "seaShelfDepth", "terraceStep", "planetRadius", "seaMask",
    "waterRadius", "camAlt" };
static_assert(noHoles(NAMES), "terrainShader: NAMES has a hole, COUNT is wrong");
}

namespace ShadowU {
enum Slot : int { MVP, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = { "MVP" };
static_assert(noHoles(NAMES), "terrainShadow: NAMES has a hole, COUNT is wrong");
}

namespace SunU {
/* The star paints its baked vertex colour; MVP is its only uniform. The shared
   body draw writes Normal/LightDirection/Anchor at slots past this list, and
   those setters no-op on an out-of-range index. */
enum Slot : int { MVP, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = { "MVP" };
static_assert(noHoles(NAMES), "sunShader: NAMES has a hole, COUNT is wrong");
}

namespace AtmoU {
enum Slot : int { MVP, Normal, CameraPos, Color, Intensity, Power, LightDirection,
                  Inside, PlanetCenter, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = {
    "MVP", "Normal", "cameraPos", "color", "intensity", "power",
    "lightDirection", "inside", "planetCenter" };
static_assert(noHoles(NAMES), "atmosphereShader: NAMES has a hole, COUNT is wrong");
}

namespace CloudU {
enum Slot : int { MVP, Normal, CameraPos, Color, LightDirection, Drift,
                  PlanetCenter, CoverageTex, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = {
    "MVP", "Normal", "cameraPos", "color", "lightDirection", "drift",
    "planetCenter", "coverage_tex" };
static_assert(noHoles(NAMES), "cloudShader: NAMES has a hole, COUNT is wrong");
}

namespace OceanU {
enum Slot : int { Normal, SeaColor, LightDirection, Time, CamRel,
                  HazeColor, HazeParams, Atmos, SeaParams, CloudParams, CloudTex,
                  OceanRadius, CamAlt, CamRadial, CamFwd, CamRight, CamUp,
                  TanHalf, Viewport, ZNear, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = {
    "Normal", "seaColor", "lightDirection", "time",
    "camRel", "hazeColor", "hazeParams", "atmos", "seaParams",
    "cloudParams", "cloudTex", "oceanRadius",
    "camAlt", "camRadial", "camFwd", "camRight", "camUp", "tanHalf",
    "viewport", "zNear" };
static_assert(noHoles(NAMES), "oceanShader: NAMES has a hole, COUNT is wrong");
}

namespace RingU {
enum Slot : int { MVP, Normal, LightDirection, Albedo, Opacity, PlanetRadius, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = {
    "MVP", "Normal", "lightDirection", "albedo", "opacity", "planetRadius" };
static_assert(noHoles(NAMES), "ringShader: NAMES has a hole, COUNT is wrong");
}

namespace PartsU {
enum Slot : int { MVP, Normal, LightDirection, Shadow, Alpha, Tint, FlatLight,
                  CamRel, EnvOrigin, BodyRot, HazeColor, HazeParams, SkyParams,
                  CloudParams, SeaColor, WaterRadius, CamAlt, SeaRef,
                  CamRender, Atmos, Roughness, Metal,
                  MyTexture, CloudTex, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = {
    "MVP", "Normal", "lightDirection", "shadow", "alpha", "tint", "flatLight",
    "camRel", "envOrigin", "bodyRot", "hazeColor", "hazeParams", "skyParams",
    "cloudParams", "seaColor", "waterRadius", "camAlt", "seaRef",
    "camRender", "atmos", "roughness", "metal",
    "mytexture", "cloudTex" };
static_assert(noHoles(NAMES), "partsShader: NAMES has a hole, COUNT is wrong");
}

namespace SkyboxU {
enum Slot : int { ProjectionView, Gain, Skybox, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = {
    "projectionview", "gain", "skybox" };
static_assert(noHoles(NAMES), "skyboxShader: NAMES has a hole, COUNT is wrong");
}

namespace LineU {   // physics debug wireframe: one program, one uniform
enum Slot : int { VP, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = { "VP" };
static_assert(noHoles(NAMES), "lineShader: NAMES has a hole, COUNT is wrong");
}

namespace Line2U {
enum Slot : int { MVP, Color, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = { "MVP", "color" };
static_assert(noHoles(NAMES), "lineShader2: NAMES has a hole, COUNT is wrong");
}

namespace BillboardU {
enum Slot : int { MVP, ColorUniform, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = { "MVP", "color_uniform" };
static_assert(noHoles(NAMES), "billboardshader: NAMES has a hole, COUNT is wrong");
}

class Shader
{
public:
    void FromFile(const std::string& fileName);
    // Same, but explicit vertex/fragment paths (effects sharing one vertex shader).
    void FromFile(const std::string& vertexFile, const std::string& fragmentFile);

    void Bind();

    void registerAttribs(std::vector<const char *> names);
    void registerUniforms(std::vector<const char *> names);

    /* true if (attribs, uniforms) matches the registered lists (get_shader's
       cache-hit guard: uniform indices are positional). */
    bool registeredAs(const std::vector<const char *> &attribs,
                      const std::vector<const char *> &uniforms) const;

    void setUniform_i(int index, int v);
    void setUniform_vec1(int index, float v);
    void setUniform_vec2(int index, const glm::vec2 & v2);
    void setUniform_vec3(int index, const glm::vec3 & v3);
    void setUniform_vec4(int index, const glm::vec4 & v4);
    /* Uploads `count` vec4s to a uniform array (index from its "name[0]" slot). */
    void setUniform_vec4Array(int index, const glm::vec4 *v, int count);
    void setUniform_mat3(int index, const glm::mat3 & m3);
    void setUniform_mat4(int index, const glm::mat4 & m4);

    // Name-based variants: no-op if the uniform isn't in this program.
    void setUniform_i(const std::string& name, int v);
    void setUniform_vec1(const std::string& name, float v);
    void setUniform_vec2(const std::string& name, const glm::vec2 & v2);

    GLuint m_program;
    virtual ~Shader();
protected:
private:
    static const unsigned int NUM_SHADERS = 2;
    static const unsigned int MAX_NUM_UNIFORMS = 32;

    void CheckShaderError(GLuint shader, GLuint flag, bool isProgram, const std::string& errorMessage);
    GLuint CreateShader(const std::string& text, unsigned int type);
    int uniformIndex(const std::string& name);

    GLuint m_shaders[NUM_SHADERS];
    GLuint m_uniforms[MAX_NUM_UNIFORMS];

    std::vector<const char *> attribNames;
    std::vector<const char *> uniformNames;
    // Which file made this program, so a load- or draw-side typo names something.
    std::string programTag;
    // A draw-side miss repeats every frame; the shout is once per program+name.
    std::vector<std::string> uniformMissReported;
};

#endif
