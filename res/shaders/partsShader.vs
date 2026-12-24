#version 450

in vec3 position;
in vec2 uv;
in vec3 normal;

out vec3 normal0;
out vec2 uv0;
out vec3 fragRel0;
out vec3 fragRender0;
out vec3 seaRel0;

uniform mat4 MVP;
uniform mat4 Normal;
uniform vec3 envOrigin;   // renderOrigin - body centre, render-frame axes
uniform vec3 seaRef;      // renderOrigin - sea point under it, small

void main()
{

    gl_Position = MVP * vec4(position, 1.0);
    vec4 fragRender = Normal * vec4(position, 1.0);
    /* `Normal` is the model matrix, not a normal matrix on the two scaled draws:
       the oleo sleeve and the deployed canopy (sqrt(chute_area)); normalize it
       or a cap goes dark where the strut meets the hull. */
    normal0 = normalize(Normal * vec4(normal, 0.0)).xyz;
    uv0 = uv;
    // Render-frame position: small near the focus, so the view vector stays exact.
    fragRender0 = fragRender.xyz;
    fragRel0 = fragRender.xyz + envOrigin;
    seaRel0 = fragRender.xyz + seaRef;
}
