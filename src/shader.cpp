#include <iostream>
#include <fstream>
#include <cstring>
#include <cassert>
#include <algorithm>
#include <map>
#include "shader.h"
#include "gldebug.h"
#include "glslname.h"
#include "camera.h"
#include "resdir.h"

void Shader::FromFile(const std::string& fileName)
{
    FromFile(fileName + ".vs", fileName + ".fs");
}

void Shader::FromFile(const std::string& vertexFile, const std::string& fragmentFile)
{
    m_program = glCreateProgram();
    check_gl_error();
    /* Keep both sources. GL's reflection lists only the uniforms that SURVIVE linking, so it
       cannot tell a uniform the compiler dropped from a name the C++ side mistyped; the source
       can, and the difference is worth a line at load rather than a silent draw (#1611). */
    /* Both files: the postfx programs share fx_quad.vs and differ only by their fs,
       so a vertex-only tag cannot say which effect a uniform shout means. */
    programTag = vertexFile + " + " + fragmentFile;
    const std::string vsSrc = LoadShader(vertexFile);
    const std::string fsSrc = LoadShader(fragmentFile);
    m_shaders[0] = CreateShader(vsSrc, GL_VERTEX_SHADER);
    check_gl_error();
    m_shaders[1] = CreateShader(fsSrc, GL_FRAGMENT_SHADER);
    check_gl_error();

    printf("Shader m_program: %d, vertex shader file %s\n", m_program, vertexFile.c_str());

    for(unsigned int i = 0; i < NUM_SHADERS; i++) {
        glAttachShader(m_program, m_shaders[i]);
        check_gl_error();
    }

    for(unsigned int i = 0; i < attribNames.size(); i++) {
        glBindAttribLocation(m_program, i, attribNames[i]);
        check_gl_error();
    }

    glLinkProgram(m_program);
    check_gl_error();
    CheckShaderError(m_program, GL_LINK_STATUS, true, "Error linking shader program");
    check_gl_error();

    glValidateProgram(m_program);
    check_gl_error();
    CheckShaderError(m_program, GL_VALIDATE_STATUS, true, "Invalid shader program");
    check_gl_error();

    // m_uniforms is otherwise indeterminate (Shader is plain `new`ed);
    // setUniform_* must never hand a garbage location to glUniform*.
    for(unsigned int i = 0; i < MAX_NUM_UNIFORMS; i++) {
        m_uniforms[i] = GL_INVALID_INDEX;
    }
    if(uniformNames.size() > MAX_NUM_UNIFORMS) {
        std::cerr << "ERROR: shader " << vertexFile << " registered "
                  << uniformNames.size() << " uniforms but MAX_NUM_UNIFORMS is "
                  << MAX_NUM_UNIFORMS << "; the extra names are dropped "
                  "(bump MAX_NUM_UNIFORMS in shader.h)" << std::endl;
    }
    const std::string stage_src = glslStripComments(vsSrc) + "\n" + glslStripComments(fsSrc);
    for(unsigned int i = 0; i < uniformNames.size() && i < MAX_NUM_UNIFORMS; i++) {
        m_uniforms[i] = glGetUniformLocation(m_program, uniformNames[i]);
        check_gl_error();

        if(m_uniforms[i] == GL_INVALID_INDEX) {
            /* Two answers used to print as one line (#1611). The linker dropping a uniform
               the source names is routine -- #1586 took the WARNING off it for that reason.
               A name no stage names at all is a typo, and its draw silently skips it. */
            if(glslNames(stage_src, uniformNames[i])) {
                printf("[shader] %s asks for no uniform named %s (the compiler optimized it out?)\n",
                       vertexFile.c_str(), uniformNames[i]);
            } else {
                printf("WARNING: [shader] %s asks for \"%s\", which no stage names: the draw "
                       "will skip it silently\n", vertexFile.c_str(), uniformNames[i]);
            }
        }
    }

    /* Attrib locations are the OTHER positional contract: mesh.cpp numbers its vertex
       arrays against the bound list, so a name that links elsewhere feeds geometry the
       wrong array -- and a bound-but-undeclared name links to -1 (#1529). */
    for(unsigned int i = 0; i < attribNames.size(); i++) {
        GLint got = glGetAttribLocation(m_program, attribNames[i]);
        if(got != (GLint)i) {
            std::cerr << "ERROR: shader " << vertexFile << " bound attrib " << attribNames[i]
                      << " at " << i << " but it linked at " << got
                      << "; the mesh arrays are numbered against the bound list" << std::endl;
        }
    }
}

Shader::~Shader()
{
    for(unsigned int i = 0; i < NUM_SHADERS; i++)
        {
            glDetachShader(m_program, m_shaders[i]);
            check_gl_error();
            glDeleteShader(m_shaders[i]);
            check_gl_error();
        }

    glDeleteProgram(m_program);
    check_gl_error();
}

void Shader::Bind()
{
    // No check_gl_error() here: glUseProgram cannot error unless the program
    // handle is already bogus, and this sits in the per-part draw path. Any
    // real error surfaces at the draw that follows.
    glUseProgram(m_program);
}

void Shader::registerAttribs(std::vector<const char *> names) {
    for(unsigned int i = 0; i < names.size(); i++) {
        attribNames.push_back(names[i]);
    }
}

void Shader::registerUniforms(std::vector<const char *> names) {
    for(unsigned int i = 0; i < names.size(); i++) {
        uniformNames.push_back(names[i]);
    }
}

bool Shader::registeredAs(const std::vector<const char *> &attribs,
                          const std::vector<const char *> &uniforms) const {
    if(attribs.size() != attribNames.size() ||
       uniforms.size() != uniformNames.size()) {
        return false;
    }
    for(size_t i = 0; i < attribs.size(); i++) {
        if(strcmp(attribs[i], attribNames[i]) != 0) { return false; }
    }
    for(size_t i = 0; i < uniforms.size(); i++) {
        if(strcmp(uniforms[i], uniformNames[i]) != 0) { return false; }
    }
    return true;
}

// A registered-but-optimized-out uniform has location GL_INVALID_INDEX;
// writing it would raise GL_INVALID_OPERATION on every call, so no-op instead.
void Shader::setUniform_i(int index, int v) {
    if(index < 0 || index >= (int)uniformNames.size() || m_uniforms[index] == GL_INVALID_INDEX) {
        return;
    }
    glUniform1i(m_uniforms[index], v);
}

void Shader::setUniform_vec1(int index, float v) {
    if(index < 0 || index >= (int)uniformNames.size() || m_uniforms[index] == GL_INVALID_INDEX) {
        return;
    }
    glUniform1f(m_uniforms[index], v);
}

void Shader::setUniform_vec2(int index, const glm::vec2 & v2) {
    if(index < 0 || index >= (int)uniformNames.size() || m_uniforms[index] == GL_INVALID_INDEX) {
        return;
    }
    glUniform2f(m_uniforms[index], v2.x, v2.y);
}

void Shader::setUniform_vec3(int index, const glm::vec3 & v3) {
    if(index < 0 || index >= (int)uniformNames.size() || m_uniforms[index] == GL_INVALID_INDEX) {
        return;
    }
    glUniform3f(m_uniforms[index], v3.x, v3.y, v3.z);
}

void Shader::setUniform_vec4(int index, const glm::vec4 & v4) {
    if(index < 0 || index >= (int)uniformNames.size() || m_uniforms[index] == GL_INVALID_INDEX) {
        return;
    }
    glUniform4f(m_uniforms[index], v4.x, v4.y, v4.z, v4.w);
}

void Shader::setUniform_vec4Array(int index, const glm::vec4 *v, int count) {
    if(index < 0 || index >= (int)uniformNames.size()
       || m_uniforms[index] == GL_INVALID_INDEX || count <= 0) {
        return;
    }
    glUniform4fv(m_uniforms[index], count, &v[0].x);
}

void Shader::setUniform_mat3(int index, const glm::mat3 & m3) {
    if(index < 0 || index >= (int)uniformNames.size() || m_uniforms[index] == GL_INVALID_INDEX) {
        return;
    }
    glUniformMatrix3fv(m_uniforms[index], 1, GL_FALSE, &m3[0][0]);
}

void Shader::setUniform_mat4(int index, const glm::mat4 & m4) {
    if(index < 0 || index >= (int)uniformNames.size() || m_uniforms[index] == GL_INVALID_INDEX) {
        return;
    }
    glUniformMatrix4fv(m_uniforms[index], 1, GL_FALSE, &m4[0][0]);
}

int Shader::uniformIndex(const std::string& name) {
    for(size_t i = 0; i < uniformNames.size(); i++) {
        if(strcmp(uniformNames[i], name.c_str()) == 0) {
            /* An over-cap name stays in the list -- the load ERROR says so -- but has
               no slot; handing back its index would read past m_uniforms (#1615). */
            if(i >= MAX_NUM_UNIFORMS) { return -1; }
            return (int)i;
        }
    }
    /* The loader checks the names it was handed at load (#1611), so a typo on the OTHER
       side of that list stayed silent: this returns -1 and the setter touches nothing,
       once per frame. Shout once per program+name, because a draw loop calls this. */
    for(size_t i = 0; i < uniformMissReported.size(); i++) {
        if(uniformMissReported[i] == name) { return -1; }
    }
    uniformMissReported.push_back(name);
    std::string have;
    for(size_t i = 0; i < uniformNames.size(); i++) {
        have += (i ? ", " : "");
        have += uniformNames[i];
    }
    printf("WARNING: [shader] %s draw asks for \"%s\", which was never registered; this "
           "program knows [%s], so the value never lands\n",
           programTag.c_str(), name.c_str(), have.c_str());
    return -1;
}

void Shader::setUniform_i(const std::string& name, int v) {
    int i = uniformIndex(name);
    if(i >= 0) setUniform_i(i, v);
}

void Shader::setUniform_vec1(const std::string& name, float v) {
    int i = uniformIndex(name);
    if(i >= 0) setUniform_vec1(i, v);
}

void Shader::setUniform_vec2(const std::string& name, const glm::vec2 & v2) {
    int i = uniformIndex(name);
    if(i >= 0) setUniform_vec2(i, v2);
}

/* GLSL has no include, so a shared law is otherwise copy-pasted (#1503). A
   line-level `#include "name"` expands here, resolved next to the including
   file; the chain is the cycle guard, an include loop being an authoring bug. */
static std::string readShaderSource(const std::string &fileName,
                                    std::vector<std::string> chain)
{
    std::ifstream file;
    file.open(resdir::path(fileName).c_str());

    std::string output;
    std::string line;

    if(file.is_open())
        {
            while(file.good())
                {
                    getline(file, line);
                    // Only a line that BEGINS with the directive: this repo's prose quotes
                    // `#include "name"` in comments, and an unanchored search expands those.
                    size_t at = line.find_first_not_of(" \t");
                    if(at == std::string::npos || line.compare(at, 8, "#include") != 0)
                        { output.append(line + "\n"); continue; }
                    size_t q = line.find_first_not_of(" \t", at + 8);
                    char closer = (q != std::string::npos && line[q] == '"') ? '"'
                                : (q != std::string::npos && line[q] == '<') ? '>' : 0;
                    size_t end = closer ? line.find(closer, q + 1) : std::string::npos;
                    if(!closer || end == std::string::npos)
                        { output.append(line + "\n"); continue; }
                    std::string inc = line.substr(q + 1, end - q - 1);
                    size_t slash = fileName.find_last_of('/');
                    if(slash != std::string::npos) inc = fileName.substr(0, slash) + "/" + inc;
                    assert(std::find(chain.begin(), chain.end(), inc) == chain.end()
                           && "shader #include cycle");
                    assert(chain.size() < 16 && "shader #include nested too deep");
                    chain.push_back(fileName);
                    std::string chunk = readShaderSource(inc, chain);
                    if(chunk.empty()) std::cerr << "  (included by " << fileName << ")" << std::endl;
                    output.append(chunk);
                    output.append(line.substr(end + 1) + "\n");
                }
        }
    else
        {
            std::cerr << "Unable to load shader: " << fileName << std::endl;
        }

    return output;
}

std::string LoadShader(const std::string& fileName)
{
    return readShaderSource(fileName, {});
}

void Shader::CheckShaderError(GLuint shader, GLuint flag, bool isProgram, const std::string& errorMessage)
{
    GLint success = 0;
    GLchar error[1024] = { 0 };

    if(isProgram)
        glGetProgramiv(shader, flag, &success);
    else
        glGetShaderiv(shader, flag, &success);

    if(success == GL_FALSE)
        {
            if(isProgram)
                glGetProgramInfoLog(shader, sizeof(error), NULL, error);
            else
                glGetShaderInfoLog(shader, sizeof(error), NULL, error);

            std::cerr << errorMessage << ": '" << error << "'" << std::endl;
        }
}

GLuint Shader::CreateShader(const std::string& text, unsigned int type)
{
    GLuint shader = glCreateShader(type);

    if(shader == 0)
        std::cerr << "Error compiling shader type " << type << std::endl;

    const GLchar* p[1];
    p[0] = text.c_str();
    GLint lengths[1];
    lengths[0] = text.length();

    glShaderSource(shader, 1, p, lengths);
    glCompileShader(shader);

    CheckShaderError(shader, GL_COMPILE_STATUS, false, "Error compiling shader!");

    return shader;
}

/* The shared file-shader registry (see shader.h). */
static std::map<std::string, Shader *> s_shaders;

Shader *get_shader(const std::string &path,
                   const std::vector<const char *> &attribs,
                   const std::vector<const char *> &uniforms) {
    // Cache on the resolved path (the stem: FromFile appends .vs/.fs).
    std::string key = resdir::path(path);
    std::map<std::string, Shader *>::iterator it = s_shaders.find(key);
    if(it != s_shaders.end()) {
        Shader *s = it->second;
        // Registration is fixed at first load; a second caller with a
        // DIFFERENT list would silently mis-address the positional uniforms.
        if(!s->registeredAs(attribs, uniforms)) {
            printf("ERROR: get_shader('%s') was already loaded with a "
                   "different attrib/uniform list -- the first registration "
                   "wins; the caller's uniform indices will not match\n",
                   key.c_str());
        }
        return s;
    }
    Shader *s = new Shader;
    s->registerAttribs(attribs);
    s->registerUniforms(uniforms);
    // FromFile/LoadShader resolve for the open; `path` stays the logical
    // name in the log line below.
    s->FromFile(path);
    // A link failure is cached too, so say so rather than render nothing silently.
    GLint linked = 0;
    glGetProgramiv(s->m_program, GL_LINK_STATUS, &linked);
    if(linked == GL_FALSE) {
        printf("WARNING: shader '%s' failed to link -- its draws will be "
               "invisible\n", key.c_str());
    }
    s_shaders[key] = s;
    return s;
}

/* The world shader set (see shader.h). Each entry is the file plus its
   attrib/uniform registration -- positional, so the ORDER is part of the
   contract, and the uniform half of that contract lives in shader.h next to the
   slot enums the draw sites write (#1505). */
WorldShaders get_world_shaders() {
    auto load = [](const char *path, std::vector<const char *> attribs,
                   std::vector<const char *> uniforms) {
        return get_shader(path, attribs, uniforms);
    };
    WorldShaders w;
    w.terrain = load("res/shaders/terrainShader",
                     { "position", "normal", "color", "aux" },
                     uniformsOf(TerrainU::NAMES));
    w.sun = load("res/shaders/sunShader",
                 { "position", "normal", "color" },
                 uniformsOf(SunU::NAMES));
    // Atmosphere shell: limb glow from orbit, sky dome from the surface
    // (the `inside` flag).
    w.atmosphere = load("res/shaders/atmosphereShader",
                        { "position", "normal" },
                        uniformsOf(AtmoU::NAMES));
    // Coverage is baked (BuildClouds) on the job worker. "uvParam" binds the
    // mesh's color slot (attrib location 2): the unwrapped sphere params the
    // deck UV is built from.
    w.cloud = load("res/shaders/cloudShader",
                   { "position", "normal", "uvParam" },
                   uniformsOf(CloudU::NAMES));
    // Transparent sea: a screen quad, because oceanShader.fs solves the surface
    // itself. Only "position" (NDC xy) reaches this program.
    w.ocean = load("res/shaders/oceanShader",
                   { "position" },
                   uniformsOf(OceanU::NAMES));
    // Flat annuli in the body's equatorial plane. Two-sided Lambert (the sun
    // can be above or below the plane).
    w.ring = load("res/shaders/ringShader",
                  { "position", "normal" },
                  uniformsOf(RingU::NAMES));
    return w;
}
