#version 450

in vec3 position;
in vec2 uv;
in vec3 normal;

out vec3 normal0;
out vec2 uv0;

uniform mat4 MVP;
uniform mat4 Normal;

void main()
{

    gl_Position = MVP * vec4(position, 1.0);
    /* `Normal` is the model matrix, which is only a normal matrix while the draw is
       orthonormal. Two part draws are not: the oleo sleeve is stretched along one
       axis (vehicle.cpp) and the deployed canopy is scaled by sqrt(chute_area).
       Without normalize the light dot picks the scale up, so a cap whose normal was
       stretched to 0.28 clamps toward the dark floor -- a black face exactly at the
       strut/hull joint -- and a 5x canopy saturates at max_light. */
    normal0 = normalize(Normal * vec4(normal, 0.0)).xyz;
    uv0 = uv;
}
