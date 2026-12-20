// NHWC, all offsets and channel counts in vec4 units.
layout(push_constant) uniform AlikedParams {
    uint width, height, inputs, outputs;
    uint src, dst, weight, kernel;
    uint mode, residual, offsets, reserved;
    uint imageWidth, imageHeight, padX, padY;
} p;
layout(std430, binding = 0) readonly buffer Model { vec4 weights[]; };
layout(std430, binding = 1) buffer Pyramid { vec4 pyramid[]; };
layout(std430, binding = 2) buffer Scratch { vec4 tmp[]; };

vec4 selu(vec4 x) {
    return 1.050700987 * (max(x, 0.0) + 1.673263242 * (exp(min(x, 0.0)) - 1.0));
}

vec4 multiplyAdd(vec4 sum, vec4 value, uint base, uint stride) {
    sum = fma(value.xxxx, weights[base], sum);
    sum = fma(value.yyyy, weights[base + stride], sum);
    sum = fma(value.zzzz, weights[base + 2 * stride], sum);
    return fma(value.wwww, weights[base + 3 * stride], sum);
}

// Sample the four projected scales with align_corners=true. The score head
// consumes them directly. SDDH normalizes each integer pixel before sampling.
vec4 feature(uvec2 pixel, uint group) {
    uint channels = p.inputs / 4;
    uint level = group / channels;
    uint scale = level == 0 ? 1 : (level == 1 ? 2 : (level == 2 ? 8 : 32));
    uint area = p.width * p.height;
    uint start = level == 0 ? 0 : area;
    if (level > 1) start += area / 4;
    if (level > 2) start += area / 64;
    uvec2 size = uvec2(p.width, p.height) / scale;
    vec2 pos = vec2(pixel) * (vec2(size) - 1.0) / (vec2(p.width, p.height) - 1.0);
    uvec2 lo = min(uvec2(pos), size - 1);
    uvec2 hi = min(lo + 1, size - 1);
    uint a = (start + lo.y * size.x + lo.x) * channels + group % channels;
    if (level == 0) return pyramid[(pixel.y * p.width + pixel.x) * channels + group];
    uint dx = (hi.x - lo.x) * channels, dy = (hi.y - lo.y) * size.x * channels;
    vec2 f = fract(pos);
    return mix(mix(pyramid[a], pyramid[a + dx], f.x),
               mix(pyramid[a + dy], pyramid[a + dx + dy], f.x), f.y);
}
