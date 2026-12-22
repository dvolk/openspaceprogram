#version 450

/* Coverage only: oceanShader.fs intersects the exact sea sphere per fragment
   (#1645), so the geometry has to reach every pixel and nothing else. A mesh
   sphere cannot: its chords sit 2.4 km inside, leaving the camera outside (#1585). */
in vec3 position;   // xy = NDC, like the postfx quad (src/postfx.cpp)

void main()
{
    gl_Position = vec4(position.xy, 0.0, 1.0);
}
