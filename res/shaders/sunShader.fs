#version 450

/* The sun paints its baked vertex colour. normal0 is declared but never read:
   the vs consuming `normal` through it keeps the attrib linked at slot 1 on the
   measured driver; a stricter compiler may drop it -- loader ERROR, noise only. #1529 */
in vec3 normal0;
in vec4 color0;

out vec4 fragColor;

void main()
{
    fragColor = color0;
}
