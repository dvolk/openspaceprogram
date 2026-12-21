#include "mesh.h"

#include <map>
#include <fstream>
#include <iostream>
#include <stdlib.h>

#include <assimp/Importer.hpp>
#include <assimp/scene.h>
#include <assimp/postprocess.h>

#include "gldebug.h"
#include "resdir.h"

/* Draw-call total (mesh.h::take_mesh_draws). Plain counter: the game is
   single-threaded for GL, so no atomics needed. */
static unsigned long long s_draw_calls = 0;

unsigned long long take_mesh_draws() {
    const unsigned long long n = s_draw_calls;
    s_draw_calls = 0;
    return n;
}

bool Mesh::AssImpFromFile(const std::string& pFile, bool copyData)
{
    Assimp::Importer importer;

    const aiScene* scene = importer.ReadFile( pFile,
                                              aiProcess_CalcTangentSpace       |
                                              aiProcess_Triangulate            |
                                              aiProcess_JoinIdenticalVertices  |
                                              aiProcess_SortByPType);

    if(!scene) {
        printf("Error: %s\n", importer.GetErrorString());
        return false;
    }

    printf("scene meshes: %d\n", scene->HasMeshes());

    if(scene->mNumMeshes == 0) {
        printf("Error: no meshes in %s\n", pFile.c_str());
        return false;
    }

    aiMesh *aim = scene->mMeshes[0];

    if(!aim->HasNormals()) {
        // Normal-less meshes render flat (zero normals).
        printf("warning: %s has no vertex normals\n", pFile.c_str());
    }

    PosTexNorIndInterface model;

    for(unsigned int i = 0; i < aim->mNumVertices; i++) {
        model.positions.push_back(glm::vec3(aim->mVertices[i].x, aim->mVertices[i].y, aim->mVertices[i].z));
        model.normals.push_back(aim->HasNormals()
            ? glm::vec3(aim->mNormals[i].x, aim->mNormals[i].y, aim->mNormals[i].z)
            : glm::vec3(0.0f));

        if(aim->GetNumUVChannels() > 0) {
            glm::vec2 uv = glm::vec2(aim->mTextureCoords[0][i].x,
                                     aim->mTextureCoords[0][i].y);
            model.texcoords.push_back(uv);
        }
        else {
            model.texcoords.push_back(glm::vec2(0,0));
        }
    }

    for(unsigned int i = 0; i < aim->mNumFaces; i++) {
        for(unsigned int j = 0; j < aim->mFaces[i].mNumIndices; j++) {
            model.indices.push_back(aim->mFaces[i].mIndices[j]);
        }
    }

    InitMesh(model, copyData);
    return true;
}

bool Mesh::FromFile(const std::string& fileName, bool copyData)
{
    bool ok = AssImpFromFile(fileName, copyData);
    if(ok) { printf("Loaded file: %s\n", fileName.c_str()); }
    return ok;
}

/* Shared file-asset registry: one Mesh per file, main-thread only (no lock). */
static std::map<std::string, Mesh *> s_meshes;

/* Failed import: stand in with a unit cube (same layout + vs/is, so
   BuildPartHull's convex hull still works). */
static Mesh *placeholder_box() {
    PosTexNorIndInterface m;
    struct Face { glm::vec3 u; glm::vec3 v; };
    // face plane spanned by (u, v), outward normal u x v; CCW from outside
    const Face faces[6] = {
        { glm::vec3( 1, 0, 0), glm::vec3(0,  1, 0) },  // +Z
        { glm::vec3(-1, 0, 0), glm::vec3(0,  1, 0) },  // -Z
        { glm::vec3( 0, 1, 0), glm::vec3(0,  0, 1) },  // +X
        { glm::vec3( 0,-1, 0), glm::vec3(0,  0, 1) },  // -X
        { glm::vec3( 1, 0, 0), glm::vec3(0,  0,-1) },  // +Y
        { glm::vec3(-1, 0, 0), glm::vec3(0,  0,-1) },  // -Y
    };
    const float su[4] = { -1, 1, 1, -1 };
    const float sv[4] = { -1, -1, 1, 1 };
    const glm::vec2 uvs[4] = { glm::vec2(0, 0), glm::vec2(1, 0),
                               glm::vec2(1, 1), glm::vec2(0, 1) };
    for(int f = 0; f < 6; f++) {
        const glm::vec3 n = glm::cross(faces[f].u, faces[f].v);
        unsigned int base = (unsigned int)m.positions.size();
        for(int c = 0; c < 4; c++) {
            m.positions.push_back((faces[f].u * su[c]
                                   + faces[f].v * sv[c] + n) * 0.5f);
            m.normals.push_back(n);
            m.texcoords.push_back(uvs[c]);
        }
        m.indices.push_back(base);
        m.indices.push_back(base + 1);
        m.indices.push_back(base + 2);
        m.indices.push_back(base);
        m.indices.push_back(base + 2);
        m.indices.push_back(base + 3);
    }
    Mesh *mesh = new Mesh;
    mesh->InitMesh(m, true);   // copyData: BuildPartHull needs vs/is
    return mesh;
}

Mesh *get_mesh(const std::string &path) {
    // Cache on the resolved path so "res/x" and an absolute hit one slot.
    const std::string key = resdir::path(path);
    std::map<std::string, Mesh *>::iterator it = s_meshes.find(key);
    if(it != s_meshes.end()) { return it->second; }
    Mesh *mesh = new Mesh;
    if(!mesh->FromFile(key, true)) {
        printf("get_mesh: could not import '%s' -- using the cube placeholder\n",
               path.c_str());
        delete mesh;
        mesh = placeholder_box();
    }
    s_meshes[key] = mesh;
    return mesh;
}

/* Every upload below passes .data() rather than &vec[0]: taking element 0 of an
   EMPTY vector is UB (#43), and a 0-byte upload from null is legal. */
void Mesh::InitMesh(const PosInterface & model) {
    check_gl_error();
    glGenVertexArrays(1, &m_vertexArrayObject);
    check_gl_error();
    glBindVertexArray(m_vertexArrayObject);
    check_gl_error();
    num_VABs = 1;
    check_gl_error();
    num_vertices = model.positions.size();
    check_gl_error();
    m_vertexArrayBuffers = (GLuint*)malloc(sizeof(GLuint) * num_VABs);
    check_gl_error();
    glGenBuffers(num_VABs, m_vertexArrayBuffers);
    check_gl_error();
    glBindBuffer(GL_ARRAY_BUFFER, m_vertexArrayBuffers[0]);
    check_gl_error();
    glBufferData(GL_ARRAY_BUFFER, sizeof(model.positions[0]) * model.positions.size(), model.positions.data(), GL_STATIC_DRAW);
    check_gl_error();
    glEnableVertexAttribArray(0);
    check_gl_error();
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, 0);
    check_gl_error();
    glBindVertexArray(0);
    check_gl_error();
}

void Mesh::InitMesh(const PosNorIndColInterface& model, bool copyData)
{
    if(copyData == true) {
        num_vertices = model.positions.size();
        vs = new double[num_vertices * 3];

        int j = 0;
        for(unsigned int i = 0; i < num_vertices; i++) {
            vs[j + 0] = model.positions[i].x;
            vs[j + 1] = model.positions[i].y;
            vs[j + 2] = model.positions[i].z;
            j += 3;
        }

        num_indices = model.indices.size();
        is = new int[num_indices];
        memcpy(is, model.indices.data(), sizeof(int) * num_indices);
    }
    else {
        vs = NULL;
        is = NULL;
    }

    m_numIndices = model.indices.size();

    glGenVertexArrays(1, &m_vertexArrayObject);
    glBindVertexArray(m_vertexArrayObject);

    num_VABs = 5;
    m_vertexArrayBuffers = (GLuint*)malloc(sizeof(GLuint) * num_VABs);

    glGenBuffers(num_VABs, m_vertexArrayBuffers);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_vertexArrayBuffers[0]);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(model.indices[0]) * model.indices.size(), model.indices.data(), GL_STATIC_DRAW);

    glBindBuffer(GL_ARRAY_BUFFER, m_vertexArrayBuffers[1]);
    glBufferData(GL_ARRAY_BUFFER, sizeof(model.positions[0]) * model.positions.size(), model.positions.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, 0);

    glBindBuffer(GL_ARRAY_BUFFER, m_vertexArrayBuffers[2]);
    glBufferData(GL_ARRAY_BUFFER, sizeof(model.normals[0]) * model.normals.size(), model.normals.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 0, 0);

    glBindBuffer(GL_ARRAY_BUFFER, m_vertexArrayBuffers[3]);
    glBufferData(GL_ARRAY_BUFFER, sizeof(model.colors[0]) * model.colors.size(), model.colors.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, 0, 0);

    /* The terrain shader's per-pixel colour-law scalars; all-zero for callers that
       leave aux unused (atmosphere, ring shells). */
    assert(model.auxs.size() == model.positions.size());
    glBindBuffer(GL_ARRAY_BUFFER, m_vertexArrayBuffers[4]);
    glBufferData(GL_ARRAY_BUFFER, sizeof(model.auxs[0]) * model.auxs.size(), model.auxs.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, 0, 0);

    /* #1687: this overload is how terrain patches reach the GPU and it drained nothing, so a
       failed upload left an empty VBO -- a hole you still collide with, printed by nobody. The
       drain is shared: an older undrained error can also surface at this line, not just ours. */
    check_gl_upload("posnorcol grid",
                    (model.positions.size() + model.normals.size()) * sizeof(model.positions[0])
                    + model.colors.size() * sizeof(model.colors[0])
                    + model.auxs.size() * sizeof(model.auxs[0])
                    + model.indices.size() * sizeof(model.indices[0]));
    glBindVertexArray(0);
}

void Mesh::InitMesh(const PosTexNorIndColInterface& model, bool copyData)
{
    if(copyData == true) {
        num_vertices = model.positions.size();
        vs = new double[num_vertices * 3];

        int j = 0;
        for(unsigned int i = 0; i < num_vertices; i++) {
            vs[j + 0] = model.positions[i].x;
            vs[j + 1] = model.positions[i].y;
            vs[j + 2] = model.positions[i].z;
            j += 3;
        }

        num_indices = model.indices.size();
        is = new int[num_indices];
        memcpy(is, model.indices.data(), sizeof(int) * num_indices);
    }
    else {
        vs = NULL;
        is = NULL;
    }

    m_numIndices = model.indices.size();

    glGenVertexArrays(1, &m_vertexArrayObject);
    glBindVertexArray(m_vertexArrayObject);

    num_VABs = 5;
    m_vertexArrayBuffers = (GLuint*)malloc(sizeof(GLuint) * num_VABs);

    glGenBuffers(num_VABs, m_vertexArrayBuffers);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_vertexArrayBuffers[0]);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(model.indices[0]) * model.indices.size(), model.indices.data(), GL_STATIC_DRAW);

    glBindBuffer(GL_ARRAY_BUFFER, m_vertexArrayBuffers[1]);
    glBufferData(GL_ARRAY_BUFFER, sizeof(model.positions[0]) * model.positions.size(), model.positions.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, 0);

    glBindBuffer(GL_ARRAY_BUFFER, m_vertexArrayBuffers[2]);
    glBufferData(GL_ARRAY_BUFFER, sizeof(model.texcoords[0]) * model.texcoords.size(), model.texcoords.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 0, 0);

    glBindBuffer(GL_ARRAY_BUFFER, m_vertexArrayBuffers[3]);
    glBufferData(GL_ARRAY_BUFFER, sizeof(model.normals[0]) * model.normals.size(), model.normals.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, 0, 0);

    glBindBuffer(GL_ARRAY_BUFFER, m_vertexArrayBuffers[4]);
    glBufferData(GL_ARRAY_BUFFER, sizeof(model.colors[0]) * model.colors.size(), model.colors.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 3, GL_FLOAT, GL_FALSE, 0, 0);

    check_gl_upload("postexnorcol grid",
                    (model.positions.size() + model.normals.size()) * sizeof(model.positions[0])
                    + model.texcoords.size() * sizeof(model.texcoords[0])
                    + model.colors.size() * sizeof(model.colors[0])
                    + model.indices.size() * sizeof(model.indices[0]));
    glBindVertexArray(0);
}

void Mesh::InitMesh(const PosTexNorIndInterface& model, bool copyData)
{
    if(copyData == true) {
        num_vertices = model.positions.size();
        vs = new double[num_vertices * 3];

        int j = 0;
        for(unsigned int i = 0; i < num_vertices; i++) {
            vs[j + 0] = model.positions[i].x;
            vs[j + 1] = model.positions[i].y;
            vs[j + 2] = model.positions[i].z;
            j += 3;
        }

        num_indices = model.indices.size();
        is = new int[num_indices];
        memcpy(is, model.indices.data(), sizeof(int) * num_indices);
    }
    else {
        vs = NULL;
        is = NULL;
    }

    m_numIndices = model.indices.size();

    glGenVertexArrays(1, &m_vertexArrayObject);
    glBindVertexArray(m_vertexArrayObject);

    num_VABs = 4;
    m_vertexArrayBuffers = (GLuint*)malloc(sizeof(GLuint) * num_VABs);

    glGenBuffers(num_VABs, m_vertexArrayBuffers);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_vertexArrayBuffers[0]);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(model.indices[0]) * model.indices.size(), model.indices.data(), GL_STATIC_DRAW);

    glBindBuffer(GL_ARRAY_BUFFER, m_vertexArrayBuffers[1]);
    glBufferData(GL_ARRAY_BUFFER, sizeof(model.positions[0]) * model.positions.size(), model.positions.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, 0);

    glBindBuffer(GL_ARRAY_BUFFER, m_vertexArrayBuffers[2]);
    glBufferData(GL_ARRAY_BUFFER, sizeof(model.texcoords[0]) * model.texcoords.size(), model.texcoords.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 0, 0);

    glBindBuffer(GL_ARRAY_BUFFER, m_vertexArrayBuffers[3]);
    glBufferData(GL_ARRAY_BUFFER, sizeof(model.normals[0]) * model.normals.size(), model.normals.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, 0, 0);

    glBindVertexArray(0);
}

void Mesh::FromData(const PosNorColVertex* vertices, unsigned int numVertices, const unsigned int* indices, unsigned int numIndices, bool copyData, unsigned int numInnerIndices)
{
    m_numInnerIndices = numInnerIndices;

    PosNorIndColInterface model;
    // Reserve once: unreserved push_back dominated allocation.
    model.positions.reserve(numVertices);
    model.normals.reserve(numVertices);
    model.colors.reserve(numVertices);
    model.auxs.reserve(numVertices);
    model.indices.reserve(numIndices);

    for(unsigned int i = 0; i < numVertices; i++) {
        model.positions.push_back(vertices[i].pos);
        model.normals.push_back(vertices[i].normal);
        model.colors.push_back(vertices[i].color);
        model.auxs.push_back(vertices[i].aux);
    }

    assert(model.positions.size() == model.colors.size());
    assert(model.positions.size() == model.auxs.size());

    for(unsigned int i = 0; i < numIndices; i++) {
        model.indices.push_back(indices[i]);
    }

    InitMesh(model, copyData);
}

Mesh::~Mesh()
{
    glDeleteBuffers(num_VABs, m_vertexArrayBuffers);
    glDeleteVertexArrays(1, &m_vertexArrayObject);

    delete[] vs;
    delete[] is;

    free(m_vertexArrayBuffers);
}

void Mesh::Draw()
{
    glBindVertexArray(m_vertexArrayObject);

    unsigned int count = (m_numInnerIndices != 0) ? m_numInnerIndices : m_numIndices;
    s_draw_calls++;
    glDrawElementsBaseVertex(GL_TRIANGLES, count, GL_UNSIGNED_INT, 0, 0);

    glBindVertexArray(0);
}

void Mesh::Draw(GLenum mode) {
    glBindVertexArray(m_vertexArrayObject);

    s_draw_calls++;
    glDrawArrays(mode, 0, num_vertices);

    glBindVertexArray(0);
}

void Mesh::DrawSkirt()
{
    if(m_numInnerIndices == 0 || m_numInnerIndices >= m_numIndices) {
        return;
    }

    glBindVertexArray(m_vertexArrayObject);

    s_draw_calls++;
    glDrawElementsBaseVertex(GL_TRIANGLES, m_numIndices - m_numInnerIndices, GL_UNSIGNED_INT,
                             (void*)(sizeof(unsigned int) * m_numInnerIndices), 0);

    glBindVertexArray(0);
}
