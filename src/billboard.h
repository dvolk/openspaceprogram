#include <glm/glm.hpp>

#include "mesh.h"   // complete type: ~Billboard deletes the quad

class Camera;
class Shader;
struct Texture;

struct Billboard {
    ~Billboard() { delete mesh; }   // texture is registry-shared

    Texture *texture;
    Shader *shader;
    Mesh *mesh;
    glm::vec4 color;
    // A DIRECTION, not a place: Draw stands the quad `dist` m from the eye along it.
    glm::dvec3 pos;

    void Draw(const Camera *camera, double angle, double dist);
};

Billboard *mk_billboard(Shader *shader, Texture *texture, float sizex, float sizey, glm::vec4 color);
