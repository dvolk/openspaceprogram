#version 450

in vec2 texcoord0;

out vec4 fragColor;

uniform sampler2D scene;
uniform float time;

// 2D->1D hash into [0,1). The classic sin-dot hash quantizes once p is
// large; this form survives bigger p, but any unbounded input term still
// grows into the quantization zone -- wrap the caller's frame counter.
float hash21(vec2 p)
{
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
}

void main()
{
    vec3 col = texture(scene, texcoord0).rgb;

    // Re-roll at 24 Hz (film cadence), counter wrapped: unwrapped, it grows
    // the fp32 hash input past its fraction and the grain dies to a constant
    // screen shift.
    float frame = mod(floor(time * 24.0), 512.0);
    float n = hash21(gl_FragCoord.xy + frame * 12.9898);

    // The same value on all three channels reads as film grain rather
    // than color static.
    col += (n - 0.5) * 0.08;

    fragColor = vec4(clamp(col, 0.0, 1.0), 1.0);
}
