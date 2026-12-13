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

/* The enum is the slot number, NAMES is what gets registered at it, and the
   assert refuses a list that stops matching its enum: a dropped uniform moves
   the numbers instead of painting a neighbour (#1505). Attribs stay positional. */
template <size_t N>
std::vector<const char *> uniformsOf(const std::array<const char *, N> &names) {
    return std::vector<const char *>(names.begin(), names.end());
}

namespace TerrainU {
enum Slot : int { MVP, Normal, LightDirection, Color, Anchor, CamRel, HazeColor,
                  HazeParams, SkyParams, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = {
    "MVP", "Normal", "lightDirection", "color", "anchor", "camRel",
    "hazeColor", "hazeParams", "skyParams" };
static_assert(NAMES.size() == (size_t)COUNT, "terrainShader: slots and names drifted");
}

namespace SunU {
enum Slot : int { MVP, Normal, LightDirection, Color, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = {
    "MVP", "Normal", "lightDirection", "color" };
static_assert(NAMES.size() == (size_t)COUNT, "sunShader: slots and names drifted");
}

namespace AtmoU {
enum Slot : int { MVP, Normal, CameraPos, Color, Intensity, Power, LightDirection,
                  Inside, PlanetCenter, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = {
    "MVP", "Normal", "cameraPos", "color", "intensity", "power",
    "lightDirection", "inside", "planetCenter" };
static_assert(NAMES.size() == (size_t)COUNT, "atmosphereShader: slots and names drifted");
}

namespace CloudU {
enum Slot : int { MVP, Normal, CameraPos, Color, LightDirection, Drift,
                  PlanetCenter, CoverageTex, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = {
    "MVP", "Normal", "cameraPos", "color", "lightDirection", "drift",
    "planetCenter", "coverage_tex" };
static_assert(NAMES.size() == (size_t)COUNT, "cloudShader: slots and names drifted");
}

namespace OceanU {
enum Slot : int { MVP, Normal, CameraPos, SeaColor, LightDirection, Time, CamRel,
                  HazeColor, HazeParams, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = {
    "MVP", "Normal", "cameraPos", "seaColor", "lightDirection", "time",
    "camRel", "hazeColor", "hazeParams" };
static_assert(NAMES.size() == (size_t)COUNT, "oceanShader: slots and names drifted");
}

namespace RingU {
enum Slot : int { MVP, Normal, LightDirection, Albedo, Opacity, PlanetRadius, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = {
    "MVP", "Normal", "lightDirection", "albedo", "opacity", "planetRadius" };
static_assert(NAMES.size() == (size_t)COUNT, "ringShader: slots and names drifted");
}

namespace PartsU {
enum Slot : int { MVP, Normal, LightDirection, Shadow, Alpha, Tint, FlatLight, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = {
    "MVP", "Normal", "lightDirection", "shadow", "alpha", "tint", "flatLight" };
static_assert(NAMES.size() == (size_t)COUNT, "partsShader: slots and names drifted");
}

namespace SkyboxU {
enum Slot : int { ProjectionView, Gain, Skybox, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = {
    "projectionview", "gain", "skybox" };
static_assert(NAMES.size() == (size_t)COUNT, "skyboxShader: slots and names drifted");
}

namespace LineU {   // physics debug wireframe: one program, one uniform
enum Slot : int { VP, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = { "VP" };
static_assert(NAMES.size() == (size_t)COUNT, "lineShader: slots and names drifted");
}

namespace Line2U {
enum Slot : int { MVP, Color, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = { "MVP", "color" };
static_assert(NAMES.size() == (size_t)COUNT, "lineShader2: slots and names drifted");
}

namespace BillboardU {
enum Slot : int { MVP, ColorUniform, COUNT };
inline constexpr std::array<const char *, COUNT> NAMES = { "MVP", "color_uniform" };
static_assert(NAMES.size() == (size_t)COUNT, "billboardshader: slots and names drifted");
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
    static const unsigned int MAX_NUM_UNIFORMS = 16;

    void CheckShaderError(GLuint shader, GLuint flag, bool isProgram, const std::string& errorMessage);
    GLuint CreateShader(const std::string& text, unsigned int type);
    int uniformIndex(const std::string& name);

    GLuint m_shaders[NUM_SHADERS];
    GLuint m_uniforms[MAX_NUM_UNIFORMS];

    std::vector<const char *> attribNames;
    std::vector<const char *> uniformNames;
};

#endif
