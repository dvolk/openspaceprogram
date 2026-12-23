#version 450

in vec3 position;
in vec3 normal;
in vec3 color;

out vec3 normal0;
out vec4 color0;

uniform mat4 MVP;

void main()
{
    gl_Position = MVP * vec4(position, 1.0);
    normal0 = normal;   // unread: keeps the normal attrib live (#1529)
    color0 = vec4(color, 1.0);
}
