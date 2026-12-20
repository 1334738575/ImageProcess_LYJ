#pragma once

#include "compute.h"
#include "lgvk/types.h"
#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace lgvk {

struct XParams {
    uint src = 0, dst = 0, weight = 0, mode = 0;
    uint width = 0, height = 0, inputs = 0, outputs = 0;
    uint stride = 0, kernel = 0, fullWidth = 0, fullHeight = 0;
    uint originX = 0, originY = 0, aux = 0;
    float threshold = 0;
};

inline int matchSparse(Compute& gpu, uint m, uint n, float minCosSim, LgvkMatch* output,
                const float* first, const float* second,
                const Buffer* cachedFirst = nullptr, const Buffer* cachedSecond = nullptr,
                uint groups = 16, const Vec4* bands = nullptr) {
    XParams p;
    p.width = n;
    p.height = m;
    p.inputs = groups;
    p.src = divideUp(m, 4) * 4 * groups;
    p.aux = divideUp(n, 32) * m;
    uint candidates = p.aux + divideUp(m, 32) * n;
    p.dst = p.src + divideUp(n, 4) * 4 * groups;
    uint size = p.dst + (bands ? m + n : 0);
    const uint hostVectors = cachedFirst ? m + n : size;
    gpu.reserve(size * sizeof(Vec4), candidates * sizeof(Vec4), hostVectors * sizeof(Vec4));
    gpu.begin();
    if (cachedFirst) {
        gpu.copyToWork(*cachedFirst, 0, m * groups * sizeof(Vec4));
        gpu.copyToWork(*cachedSecond, p.src);
        if (bands) {
            std::memcpy(gpu.host(), bands, (m + n) * sizeof(Vec4));
            gpu.upload(p.dst, m + n);
        } else {
            gpu.transferBarrier();
        }
    } else {
        std::memcpy(gpu.host(), first, m * groups * sizeof(Vec4));
        std::memcpy(gpu.host() + p.src, second, n * groups * sizeof(Vec4));
        gpu.upload(0, size);
    }
    gpu.run(bands ? XGuided : XMatch, p, divideUp(n, 32), divideUp(m, 32));
    gpu.run(XBest, p, divideUp(m+n, 64));
    gpu.download(0, m+n);
    gpu.finish();
    int count = 0;
    const auto* best = gpu.host();
    for (uint i = 0; i < m; ++i) {
        if (best[i].y < 0) continue;
        uint j = uint(best[i].y);
        if (best[m+j].y == float(i) && (minCosSim <= 0 || best[i].x > minCosSim))
            output[count++] = {bands ? uint(bands[i].z) : i,
                               bands ? uint(bands[m+j].z) : j, best[i].x};
    }
    return count;
}

struct DescriptorCache {
    Compute gpu;
    uint dimensions;
    std::unordered_map<uint, Buffer> frames;

    DescriptorCache(const fs::path& directory, uint dim)
        : gpu(directory, Model::Mnn64), dimensions(dim) {}
};

inline int cacheFrame(DescriptorCache* context, uint32_t frame, const float* descriptors, uint32_t count) {
    try {
        if (!context || count > maxPoints || (count && !descriptors))
            throw std::invalid_argument("Invalid MNN context, descriptors or count");
        Buffer buffer;
        if (count)
            buffer = context->gpu.uploadBuffer(descriptors, count * context->dimensions * sizeof(float));
        // Keep the previous frame usable if allocation or upload failed.
        std::swap(context->frames[frame], buffer);
        return 0;
    } catch (const std::exception& e) {
        error = e.what();
        return -1;
    }
}

inline void removeFrame(DescriptorCache* context, uint32_t frame) {
    if (context) context->frames.erase(frame);
}

inline int matchFrames(DescriptorCache* context, uint32_t frame0, uint32_t frame1,
                       float minCosSim, LgvkMatch* output, uint32_t capacity) {
    try {
        if (!context || !std::isfinite(minCosSim))
            throw std::invalid_argument("Invalid MNN context or threshold");
        auto findFrame = [&](uint32_t frame) -> const Buffer& {
            auto it = context->frames.find(frame);
            if (it == context->frames.end())
                throw std::invalid_argument("Missing MNN frame " + std::to_string(frame));
            return it->second;
        };
        const auto& first = findFrame(frame0);
        const auto& second = findFrame(frame1);
        const size_t stride = context->dimensions * sizeof(float);
        const auto m = uint32_t(first.bytes / stride);
        const auto n = uint32_t(second.bytes / stride);
        if (!m || !n) return 0;
        if (!output || capacity < std::min(m, n))
            throw std::invalid_argument("Missing or undersized MNN output");
        return matchSparse(context->gpu, m, n, minCosSim, output,
                           nullptr, nullptr, &first, &second, context->dimensions / 4);
    } catch (const std::exception& e) {
        error = e.what();
        return -1;
    }
}

} // namespace lgvk
