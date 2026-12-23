#version 450

/* The sun paints its baked vertex colour. normal0 is declared but never read:
   consuming `normal` somewhere is what keeps it linked at attrib slot 1, and
   the attrib list is positional (mesh.cpp numbers arrays against it, #1529). */
in vec3 normal0;
in vec4 color0;

out vec4 fragColor;

void main()
{
    fragColor = color0;
}
