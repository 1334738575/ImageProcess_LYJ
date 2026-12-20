// Mirrors ExtractParams. Weights and activations are NHWC packed in vec4s.
layout(push_constant) uniform ExtractParams {
    uint src, dst, weight, mode;
    uint width, height, inputs, outputs;
    uint originX, originY, fullWidth, fullHeight;
    uint left, top, right, bottom;
} p;

#ifndef SCALAR_MAPS
layout(std430, binding = 0) readonly buffer Model { vec4 weights[]; };
layout(std430, binding = 1) buffer Features { vec4 data[]; };
layout(std430, binding = 2) buffer Intermediate { vec4 temp[]; };
#endif
