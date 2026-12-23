#version 450

in vec4 color0;
in vec2 texcoord0;

out vec4 fragColor;

uniform sampler2D mytexture;

void main()
{
    vec4 tex_color = texture(mytexture, texcoord0);
    if(tex_color.a > 0.01) {
        // Tint in RGB, coverage in alpha: SRC_ALPHA blending then applies the
        // alpha once -- scaling RGB by it as well squares the coverage.
        fragColor = vec4(color0.rgb, tex_color.a * color0.a);
    }
    else {
        discard;
    }
}
