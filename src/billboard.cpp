#include "billboard.h"

#include "camera.h"
#include "frame.h"
#include "shader.h"
#include "mesh.h"
#include "texture.h"

Mesh *make_quad_mesh(float sizex, float sizey) {
    PosVertex v[4] = { PosVertex(-sizex/2, -sizey/2, 0),
                       PosVertex( sizex/2, -sizey/2, 0),
                       PosVertex(-sizex/2,  sizey/2, 0),
                       PosVertex( sizex/2,  sizey/2, 0)
    };

    int indices[6] = { 0, 1, 2,
                       2, 1, 3
    };

    PosTexNorIndColInterface interface;

    for(int i = 0; i < 4; i++) {
        interface.positions.push_back(v[i].pos);
        interface.normals.push_back(glm::vec3(0, 0, 1));
        interface.colors.push_back(glm::vec3(1, 1, 1));
    }

    interface.texcoords.push_back(glm::vec2(0, 0));
    interface.texcoords.push_back(glm::vec2(1, 0));
    interface.texcoords.push_back(glm::vec2(0, 1));
    interface.texcoords.push_back(glm::vec2(1, 1));

    for(int i = 0; i < 6; i++) {
        interface.indices.push_back(indices[i]);
    }

    Mesh *m = new Mesh;
    m->InitMesh(interface, false);

    return m;
}

Billboard *mk_billboard(Shader *shader, Texture *texture, float sizex, float sizey, glm::vec4 color) {
    Billboard *b = new Billboard;
    b->shader = shader;
    b->mesh = make_quad_mesh(sizex, sizey);
    b->texture = texture;
    b->color = color;
    return b;
}

void Billboard::Draw(const Camera * camera, double angle, double dist) {
    glm::dmat4 View = camera->GetView();
    glm::dmat4 _View = glm::dmat4(glm::dmat3(View));

    glm::dmat4 inv_rot = glm::dmat4(transpose(glm::mat3(View)));
    glm::dmat4 model =
        glm::translate(dist * glm::normalize(pos)) *
        glm::rotate(angle, pos) *
        inv_rot;

    glm::dmat4 ModelView = _View * model;

    const glm::mat4 & Projection = camera->GetProjection();
    glm::mat4 MVP = Projection * glm::mat4(ModelView);

    shader->Bind();

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, texture->id);

    shader->setUniform_mat4(BillboardU::MVP, MVP);
    shader->setUniform_vec4(BillboardU::ColorUniform, color);

    mesh->Draw();
    glBindTexture(GL_TEXTURE_2D, 0);
}
