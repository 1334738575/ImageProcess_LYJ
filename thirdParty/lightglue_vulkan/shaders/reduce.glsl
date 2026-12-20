// Portable reductions, one 64-invocation workgroup per row.
shared float partial[64];

float reduce64(float value, bool maximum) {
    uint lane = gl_LocalInvocationID.x;
    barrier();
    partial[lane] = value;
    barrier();
    for (uint stepSize = 32; stepSize != 0; stepSize >>= 1) {
        if (lane < stepSize) {
            float a = partial[lane], b = partial[lane + stepSize];
            partial[lane] = maximum ? max(a, b) : a + b;
        }
        barrier();
    }
    return partial[0];
}

float sum4(vec4 v) { return dot(v, vec4(1.0)); }
float max4(vec4 v) { return max(max(v.x, v.y), max(v.z, v.w)); }
