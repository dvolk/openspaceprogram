#version 450

in vec3 position;
in vec2 uv;
in vec3 normal;

out vec3 normal0;
out vec2 uv0;
out vec3 fragRel0;
out vec3 seaRel0;

uniform mat4 MVP;
uniform mat4 Normal;
uniform vec3 envOrigin;   // renderOrigin - body centre, render-frame axes
uniform vec3 seaRef;      // renderOrigin - sea point under it, small

void main()
{

    gl_Position = MVP * vec4(position, 1.0);
    /* `Normal` is the model matrix, not a normal matrix on the two scaled draws:
       the oleo sleeve (vehicle.cpp) and the deployed canopy (sqrt(chute_area)).
       Without normalize the sun dot shrinks and a cap goes dark at the strut joint. */
    normal0 = normalize(Normal * vec4(normal, 0.0)).xyz;
    uv0 = uv;
    // Body-relative position for haze/murk/skylight, small numbers near the body.
    fragRel0 = (Normal * vec4(position, 1.0)).xyz + envOrigin;
    seaRel0 = (Normal * vec4(position, 1.0)).xyz + seaRef;
}
