// Mirrors XParams. Tensor addresses and channel counts use vec4 units.
layout(push_constant) uniform XParams {
    uint src, dst, weight, mode;
    uint width, height, inputs, outputs;
    uint stride, kernel, fullWidth, fullHeight;
    uint originX, originY, aux;
    float threshold;
} p;
layout(std430, binding = 0) readonly buffer Model { vec4 weights[]; };
#ifdef XFEAT_CANDIDATES
layout(std430, binding = 1) buffer Workspace { uint words[]; };
#else
layout(std430, binding = 1) buffer Workspace { vec4 data[]; };
#endif
layout(std430, binding = 2) buffer Intermediate { vec4 temp[]; };

// InterpolateSparse2d uses W-1 and H-1, followed by align_corners=false.
vec2 sampleLocation(uvec2 pixel, vec2 size) {
    // Correct the reciprocal approximation before scaling back to pixels.
    // An error of one ulp in the grid shifts near-tied scores on 4K inputs.
    vec2 denom = vec2(p.width, p.height) - 1.0;
    vec2 x = vec2(pixel), q = x / denom;
    vec2 residual = fma(-q, denom, x);
    precise vec2 grid = fma(residual, 1.0 / denom, q) * 2.0 - 1.0;
    precise vec2 pos = ((grid + 1.0) * size - 1.0) * 0.5;
    return pos;
}
