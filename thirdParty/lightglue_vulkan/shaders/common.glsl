// All offsets and matrix strides count vec4s. Row and point counts are scalar.
layout(std430, binding = 0) readonly buffer Parameters { vec4 weights[]; };
layout(std430, binding = 1) buffer Workspace { vec4 data[]; };
layout(std430, binding = 2) buffer Scores { vec4 scores[]; };

layout(push_constant) uniform Params {
    uint src, dst, aux, weight;
    uint rows, cols, stride, mode;
    uint query, key, keys, pitch;
    uint meta, result, token, scratch;
} p;
