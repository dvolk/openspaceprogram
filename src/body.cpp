#include "body.h"

#include <cstdio>    // the PRECDBG precision instrument below
#include <cstdlib>

#include <GL/glew.h>

#include "camera.h"
#include "mesh.h"
#include "shader.h"
#include "texture.h"

static bool samePartEnv(const PartEnv &a, const PartEnv &b) {
    return a.camRel == b.camRel && a.envOrigin == b.envOrigin
        && a.bodyRot == b.bodyRot && a.hazeColor == b.hazeColor
        && a.hazeParams == b.hazeParams && a.skyParams == b.skyParams
        && a.cloudParams == b.cloudParams && a.cloudTex == b.cloudTex
        && a.seaColor == b.seaColor && a.waterRadius == b.waterRadius
        && a.camAlt == b.camAlt && a.seaRef == b.seaRef
        && a.camRender == b.camRender && a.atmos == b.atmos;
}

void setPartEnv(Shader *shader, const PartEnv &env)
{
    static Shader *last_shader = nullptr;
    static PartEnv last_env;
    if(shader != last_shader || !samePartEnv(env, last_env)) {
        shader->setUniform_vec3(PartsU::CamRel, env.camRel);
        shader->setUniform_vec3(PartsU::EnvOrigin, env.envOrigin);
        shader->setUniform_mat3(PartsU::BodyRot, env.bodyRot);
        shader->setUniform_vec3(PartsU::HazeColor, env.hazeColor);
        shader->setUniform_vec4(PartsU::HazeParams, env.hazeParams);
        shader->setUniform_vec3(PartsU::SkyParams, env.skyParams);
        shader->setUniform_vec4(PartsU::CloudParams, env.cloudParams);
        shader->setUniform_vec3(PartsU::SeaColor, env.seaColor);
        shader->setUniform_vec1(PartsU::WaterRadius, env.waterRadius);
        shader->setUniform_vec1(PartsU::CamAlt, env.camAlt);
        shader->setUniform_vec3(PartsU::SeaRef, env.seaRef);
        shader->setUniform_vec3(PartsU::CamRender, env.camRender);
        shader->setUniform_vec1(PartsU::Atmos, env.atmos);
        shader->setUniform_i(PartsU::MyTexture, 0);
        shader->setUniform_i(PartsU::CloudTex, 1);
        last_shader = shader;
        last_env = env;
    }
    // Unit 1 may have been rebound by terrain/ocean since the last part draw.
    if(env.cloudTex != nullptr && env.cloudParams.x > 0.0f) {
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, env.cloudTex->id);
        glActiveTexture(GL_TEXTURE0);
    }
}

void DrawModelAt(const Camera *camera, Mesh *mesh, Shader *shader, Texture *texture,
                 const glm::dmat4 &modelMat, glm::vec3 &sunlightVec, float shadow,
                 const glm::dmat4 &xform, const DrawOpts &opts, const PartEnv &env)
{
    glm::dmat4 View = camera->GetView();
    // The view is built in the render frame (origin = renderOrigin): shift the
    // geometry into it before the float32 cast.
    const glm::dmat4 xf = glm::translate(-camera->GetRenderOrigin()) * xform;
    // View * Model must happen in double precision.
    glm::dmat4 ModelView = View * xf * modelMat;
    glm::mat4 ModelViewFloat = ModelView;
    // Precision instrument (PRECDBG=1): per-draw ModelView translation, double
    // vs the float32 the GPU gets.
    {
        static const bool on = getenv("PRECDBG") != nullptr;
        static int s_n = 0;
        if(on && s_n < 4000) {
            s_n++;
            const glm::dvec3 t = ModelView[3];
            const glm::vec3 tf = ModelViewFloat[3];
            printf("PRECDBG-MV n=%d mesh=%p dbl=(%.17g,%.17g,%.17g) flt=(%.9g,%.9g,%.9g) err=(%.3e,%.3e,%.3e)\n",
                   s_n, (const void*)mesh, t.x, t.y, t.z, tf.x, tf.y, tf.z,
                   t.x - tf.x, t.y - tf.y, t.z - tf.z);
        }
    }
    glm::mat4 Projection = camera->GetProjection();
    glm::mat4 MVP = Projection * ModelViewFloat;
    glm::mat4 ModelFloat = xf * modelMat;

    shader->Bind();
    shader->setUniform_mat4(PartsU::MVP, MVP);
    shader->setUniform_mat4(PartsU::Normal, ModelFloat);
    shader->setUniform_vec3(PartsU::LightDirection, sunlightVec);
    shader->setUniform_vec1(PartsU::Shadow, shadow);
    shader->setUniform_vec1(PartsU::Alpha, opts.alpha);
    shader->setUniform_vec3(PartsU::Tint, opts.tint);
    shader->setUniform_vec1(PartsU::FlatLight, opts.flat);
    shader->setUniform_vec1(PartsU::Roughness, opts.roughness);
    shader->setUniform_vec1(PartsU::Metal, opts.metal);
    setPartEnv(shader, env);

    /* Translucent (ghost) pass: blend, no depth write, so a ghost previews
       without occluding the ship under it. */
    const bool blend = opts.alpha < 1.0f;
    if(blend) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
    }

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, texture->id);

    mesh->Draw();

    glBindTexture(GL_TEXTURE_2D, 0);

    if(blend) {
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
    }
}

void setRigidBody(Body *b, btRigidBody *rb) { b->btBody = rb; }
btRigidBody *getRigidBody(Body *b) { return b->btBody; }

Body *create_body(Mesh *mesh, Shader *shader, Texture *texture,
                  float x, float y, float z, float mass, Mesh *collisionMesh)
{
    Body *body = new Body;
    body->mesh = mesh;
    body->shader = shader;
    body->texture = texture;
    body->mass = mass;
    glm::vec3 pos = glm::vec3(x, y, z);
    RegisterPhysicsBody(body, pos, glm::vec3(0, 0, 0), collisionMesh);
    return body;
}

Body *create_part_body(Mesh *mesh, Shader *shader, Texture *texture,
                       float mass, double hull_margin)
{
    Body *body = new Body;
    body->mesh = mesh;
    body->shader = shader;
    body->texture = texture;
    body->mass = mass;
    body->hull_margin = hull_margin;
    BuildPartHull(body);
    // projected-area drag silhouette; every part-creation path goes through here
    captureHullVerts(body);
    captureWaterHull(body);
    return body;
}

void print_mat(glm::dmat4 m) {
    printf("- %f %f %f %f\n  %f %f %f %f\n  %f %f %f %f\n  %f %f %f %f\n",
           m[0][0], m[0][1], m[0][2], m[0][3],
           m[1][0], m[1][1], m[1][2], m[1][3],
           m[2][0], m[2][1], m[2][2], m[2][3],
           m[3][0], m[3][1], m[3][2], m[3][3]);
}
