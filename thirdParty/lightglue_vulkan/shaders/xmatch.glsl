#include "xfeat.glsl"
layout(local_size_x = 8, local_size_y = 8) in;

// Each 32x32 tile contributes one maximum per row and column. Only the
// candidates leave shared memory, and both directions use the same products.
shared vec4 tile[32][8];

#ifdef GUIDED
// Each record contains epipolar azimuth modulo pi, angular half-width,
// original descriptor index, and the maximum half-width for this tile.
const float pi = 3.141592654;
bool disjoint(uint row, uint col) {
    vec4 a = data[p.dst + row], b = data[p.dst + p.height + col];
    float endA = data[p.dst + min(row + 31, p.height - 1)].x;
    float endB = data[p.dst + p.height + min(col + 31, p.width - 1)].x;
    float margin = max(a.w, b.w);
    return (b.x - endA > margin && a.x + pi - endB > margin) ||
           (a.x - endB > margin && b.x + pi - endA > margin);
}
#endif

void main() {
    uint x = gl_LocalInvocationID.x, y = gl_LocalInvocationID.y;
    uint row = gl_WorkGroupID.y * 32, col = gl_WorkGroupID.x * 32;
    uint ia = row + 4 * y, ib = col + 4 * x;
    uint d = p.inputs;
    mat4 products = mat4(0);
#ifdef GUIDED
    if (disjoint(row, col)) {
        uint lane = gl_LocalInvocationIndex;
        vec4 empty = vec4(-3.402823e38, -1, 0, 0);
        if (lane < 32 && row + lane < p.height)
            temp[gl_WorkGroupID.x * p.height + row + lane] = empty;
        if (lane >= 32 && col + lane - 32 < p.width)
            temp[p.aux + gl_WorkGroupID.y * p.width + col + lane - 32] = empty;
        return;
    }
#endif
    if (ia < p.height && ib < p.width) {
        uvec4 a = ia + uvec4(0, 1, 2, 3), b = ib + uvec4(0, 1, 2, 3);
#ifdef GUIDED
        vec4 first[4], second[4];
        for (uint k = 0; k < 4; ++k) {
            first[k] = data[p.dst + min(ia + k, p.height - 1)];
            second[k] = data[p.dst + p.height + min(ib + k, p.width - 1)];
            a[k] = uint(first[k].z);
            b[k] = uint(second[k].z);
        }
#endif
        a *= d;
        b = p.src + b * d;
        for (uint i = 0; i < d; ++i) {
            mat4 left = mat4(data[a.x+i], data[a.y+i], data[a.z+i], data[a.w+i]);
            mat4 right = mat4(data[b.x+i], data[b.y+i], data[b.z+i], data[b.w+i]);
            products += transpose(right) * left;
        }
#ifdef GUIDED
        for (uint r = 0; r < 4; ++r) {
            for (uint c = 0; c < 4; ++c) {
                float delta = abs(first[r].x - second[c].x);
                if (min(delta, pi - delta) > max(first[r].y, second[c].y))
                    products[r][c] = -3.402823e38;
            }
        }
#endif
    }
    for (uint i = 0; i < 4; ++i) tile[4*y+i][x] = products[i];
    barrier();

    uint lane = gl_LocalInvocationIndex;
    bool reverse = lane >= 32;
    uint local = lane % 32;
    uint point = (reverse ? col : row) + local;
    if (point >= (reverse ? p.width : p.height)) return;
    uint start = reverse ? row : col;
    uint end = min(32u, (reverse ? p.height : p.width) - start);
    float best = -3.402823e38;
    float index = -1;
    for (uint i = 0; i < end; ++i) {
        float score = reverse ? tile[i][local / 4][local % 4] : tile[local][i / 4][i % 4];
        if (score > best) {
            best = score;
            index = float(start + i);
        }
    }
    uint dst = reverse ? p.aux + gl_WorkGroupID.y * p.width : gl_WorkGroupID.x * p.height;
    temp[dst + point] = vec4(best, index, 0, 0);
}
