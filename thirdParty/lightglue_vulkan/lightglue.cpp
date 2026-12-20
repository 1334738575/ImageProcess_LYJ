#include "lgvk/lightglue.h"
#include "compute.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numeric>

namespace lgvk {

constexpr uint scoreBudget = 4 * 1024 * 1024; // 64 MiB, measured in vec4s

struct Block {
    uint project, first, norm, last;

    void locate(uint& offset, bool self) {
        project = offset;
        offset += 257 * (self ? 192 : 128);
        first = offset;
        offset += 513 * 128;
        norm = offset;
        offset += 2 * 128;
        last = offset;
        offset += 513 * 64;
    }
};

struct Layer {
    Block self, cross;
    uint finalProjection, matchability, token;

    void locate(uint& offset, bool last) {
        self.locate(offset, true);
        cross.locate(offset, false);
        finalProjection = offset;
        offset += 257 * 64;
        matchability = offset;
        offset += 65;
        token = last ? matchability : offset;
        if (!last) offset += 65;
    }
};

struct Workspace {
    uint capacity, meta, desc, spareDesc, encoding, spareEncoding, context, qkv, result;
    uint scoreSize;

    Workspace(Compute& gpu, uint m, uint n) {
        // Allow four-row tile loads across the boundary between the two images.
        capacity = divideUp(m + n, 256) * 256 + 4;
        meta = 0;
        desc = capacity;
        spareDesc = desc + 64 * capacity;
        encoding = spareDesc + 64 * capacity;
        spareEncoding = encoding + 16 * capacity;
        context = spareEncoding + 16 * capacity;
        qkv = context + 64 * capacity;
        result = qkv + 192 * capacity;
        const uint longest = std::max(m, n);
        const uint pitch = divideUp(longest, 4);
        uint both = m * divideUp(n, 4) + n * divideUp(m, 4);
        scoreSize = std::min(scoreBudget, 4 * std::max(longest * pitch, both));
        // Pad the final head for context's masked four-row load.
        const uint scratch = divideUp(scoreSize + 3 * pitch, 65536) * 65536;
        gpu.reserve((result + capacity) * sizeof(Vec4), scratch * sizeof(Vec4),
                    65 * capacity * sizeof(Vec4));
    }
};

struct Pair {
    Compute& gpu;
    Workspace buf;
    uint m, n, originalM, originalCount;
    std::vector<uint> indices;

    Pair(Compute& compute, LgvkFeatures a, LgvkFeatures b)
        : gpu(compute), buf(gpu, a.count, b.count), m(a.count), n(b.count),
          originalM(m), originalCount(m + n), indices(originalCount) {
        std::iota(indices.begin(), indices.end(), 0u);
        putFeatures(a, 0);
        putFeatures(b, m);
        gpu.begin();
        gpu.upload(0, buf.desc + 64 * originalCount);
        Params p;
        p.src = buf.meta;
        p.dst = buf.encoding;
        p.rows = originalCount;
        gpu.run(Position, p, 1, divideUp(p.rows, 4));
    }

    void putFeatures(LgvkFeatures f, uint start) {
        const float scale = std::max(f.width, f.height) * 0.5f;
        for (uint i = 0; i < f.count; ++i) {
            float x = (f.keypoints[2 * i] - f.width * 0.5f) / scale;
            float y = (f.keypoints[2 * i + 1] - f.height * 0.5f) / scale;
            gpu.host()[start + i] = {x, y, 0, 0};
        }
        std::memcpy(gpu.host() + buf.desc + 64 * start, f.descriptors, 256 * f.count * sizeof(float));
    }

    void linear(uint src, uint dst, uint weight, uint inputs, uint outputs, uint mode = 0) {
        Params p;
        p.src = src;
        p.dst = dst;
        p.aux = buf.context;
        p.weight = weight;
        p.rows = m + n;
        p.cols = outputs / 4;
        p.stride = inputs / 4;
        p.mode = mode;
        gpu.run(Linear, p, p.cols / 8, divideUp(p.rows, 32));
    }

    void attention(bool self, bool reverse) {
        Params p;
        p.src = buf.qkv;
        p.aux = buf.qkv + (self ? 64 : 0);
        p.weight = buf.qkv + (self ? 128 : 64);
        p.dst = buf.context;
        p.stride = self ? 192 : 128;
        p.cols = 16;
        const bool other = self ? reverse : !reverse;
        p.key = other ? m : 0;
        p.keys = other ? n : m;
        p.pitch = divideUp(p.keys, 4);
        const uint forwardSize = 4 * m * divideUp(n, 4);
        const bool reuse = !self && forwardSize + 4 * n * divideUp(m, 4) <= buf.scoreSize;
        if (reuse) {
            p.mode = 1;
            p.result = forwardSize;
            if (reverse) p.scratch = forwardSize;
        }
        const uint stripe = (buf.scoreSize - p.scratch) / (4 * p.pitch);
        const uint rows = reverse ? n : m;
        for (uint i = 0; i < rows; i += stripe) {
            p.query = (reverse ? m : 0) + i;
            p.rows = std::min(rows - i, stripe);
            if (!reverse || !reuse)
                gpu.run(Similarity, p, divideUp(p.pitch, 8), divideUp(p.rows, 32), 4);
            gpu.run(Softmax, p, 4 * p.rows);
            gpu.run(Context, p, 1, divideUp(p.rows, 16), 4);
        }
    }

    void transform(const Block& block, bool self) {
        linear(buf.desc, buf.qkv, block.project, 256, self ? 768 : 512);
        Params p;
        p.src = buf.qkv;
        if (self) {
            p.aux = buf.encoding;
            gpu.run(Rotary, p, m + n);
        }
        attention(self, false);
        attention(self, true);
        linear(buf.desc, buf.qkv, block.first, 512, 512, 1);
        p.weight = block.norm;
        gpu.run(Norm, p, m + n);
        linear(buf.qkv, buf.desc, block.last, 512, 256, 2);
    }

    void confidence(const Layer& layer) {
        Params p;
        p.src = buf.desc;
        p.weight = layer.matchability;
        p.token = layer.token;
        p.meta = buf.meta;
        gpu.run(Confidence, p, m + n);
    }

    // The reference tests confidence before pruning and divides by the
    // original number of tokens. Keep the original index in both images.
    bool adapt(uint layer, LgvkOptions options) {
        gpu.download(buf.meta, m + n);
        gpu.finish();
        const float threshold = float(0.8 + 0.1 * std::exp(-4.0 * layer / 9.0));
        Vec4* info = gpu.host();
        bool early = options.depth_confidence > 0;
        if (early) {
            uint uncertain = 0;
            for (uint i = 0; i < m + n; ++i)
                uncertain += info[i].x < threshold;
            if (1.0f - float(uncertain) / originalCount > options.depth_confidence) {
                gpu.begin();
                return true;
            }
        }
        gpu.begin();
        if (options.width_confidence <= 0) return false;
        uint kept = 0, left = 0;
        for (uint i = 0; i < m + n; ++i) {
            if (info[i].y > 1.0f - options.width_confidence || (early && info[i].x <= threshold)) {
                indices[kept] = indices[i];
                info[kept] = {float(i), 0, 0, 0};
                ++kept;
                left += i < m;
            }
        }
        if (kept == m + n) return false;
        m = left;
        n = kept - left;
        if (m == 0 || n == 0) return true;

        gpu.upload(buf.meta, kept);
        Params p;
        p.src = buf.desc;
        p.dst = buf.spareDesc;
        p.aux = buf.encoding;
        p.result = buf.spareEncoding;
        p.meta = buf.meta;
        gpu.run(Gather, p, kept);
        std::swap(buf.desc, buf.spareDesc);
        std::swap(buf.encoding, buf.spareEncoding);
        return false;
    }

    void assignment(uint pass) {
        Params p;
        p.src = p.aux = buf.qkv;
        p.stride = p.cols = 64;
        p.meta = buf.meta;
        bool reverse = pass == 1;
        p.key = reverse ? 0 : m;
        p.keys = reverse ? m : n;
        p.pitch = divideUp(p.keys, 4);
        const uint rows = reverse ? n : m;
        // One dispatch emits both orientations when they fit in scratch.
        const uint forwardSize = m * divideUp(n, 4);
        bool cache = forwardSize + n * divideUp(m, 4) <= buf.scoreSize;
        if (cache && reverse) p.scratch = forwardSize;
        const uint stripe = (buf.scoreSize - p.scratch) / p.pitch;
        for (uint i = 0; i < rows; i += stripe) {
            p.query = (reverse ? m : 0) + i;
            p.rows = std::min(rows - i, stripe);
            if (pass == 0 || !cache) {
                p.mode = cache ? 1 : 0;
                p.result = forwardSize;
                gpu.run(Similarity, p, divideUp(p.pitch, 8), divideUp(p.rows, 32));
            }
            p.mode = pass;
            p.result = buf.result;
            gpu.run(Assignment, p, p.rows);
        }
    }

    int match(const std::array<Layer, 9>& layers, LgvkOptions options,
              LgvkMatch* output, uint& used) {
        for (uint i = 0; i < options.max_layers; ++i) {
            const auto& layer = layers[i];
            transform(layer.self, true);
            transform(layer.cross, false);
            used = i + 1;
            if (used == options.max_layers) break;
            if (options.depth_confidence > 0 || options.width_confidence > 0) {
                confidence(layer);
                if (adapt(i, options)) break;
            }
        }
        if (m == 0 || n == 0) {
            gpu.finish();
            return 0;
        }
        const auto& last = layers[used - 1];
        confidence(last);
        linear(buf.desc, buf.qkv, last.finalProjection, 256, 256);
        for (uint pass = 0; pass < 3; ++pass) assignment(pass);
        gpu.download(buf.result, m + n);
        gpu.finish();

        const Vec4* result = gpu.host();
        int count = 0;
        for (uint i = 0; i < m; ++i) {
            if (!(result[i].y >= 0 && result[i].y < n)) continue;
            uint j = uint(result[i].y);
            float score = result[i].z;
            if (result[m + j].y == float(i) && score > options.filter_threshold)
                output[count++] = {indices[i], indices[m + j] - originalM, score};
        }
        return count;
    }
};

} // namespace lgvk

struct LgvkMatcher {
    lgvk::Compute gpu;
    std::array<lgvk::Layer, 9> layers;

    explicit LgvkMatcher(const std::filesystem::path& directory) : gpu(directory) {
        uint32_t offset = 16; // 32 Fourier frequency pairs
        for (auto& layer : layers) layer.locate(offset, &layer == &layers.back());
        auto words = lgvk::readWords(directory / "superpoint.lgvk");
        if (words.size() != offset * 4 + 2 || std::memcmp(words.data(), "LGVKSP01", 8))
            throw std::runtime_error("Invalid packed SuperPoint LightGlue weights");
        gpu.uploadWeights(words.data() + 2, offset * sizeof(lgvk::Vec4));
    }
};

LgvkMatcher* lgvk_create(const char* directory) {
    try {
        return new LgvkMatcher(lgvk::modelDirectory(directory));
    } catch (const std::exception& e) {
        lgvk::error = e.what();
        return nullptr;
    }
}

void lgvk_destroy(LgvkMatcher* matcher) { delete matcher; }
const char* lgvk_error() { return lgvk::error.c_str(); }
const char* lgvk_device(const LgvkMatcher* matcher) { return matcher ? matcher->gpu.name.c_str() : ""; }

int lgvk_match(LgvkMatcher* matcher, LgvkFeatures a, LgvkFeatures b,
               LgvkOptions options, LgvkMatch* output, uint32_t* layersUsed) {
    try {
        if (!matcher || !layersUsed || options.max_layers < 1 || options.max_layers > 9 ||
            !(options.filter_threshold >= 0 && options.filter_threshold <= 1) ||
            !(options.depth_confidence <= 1) || !(options.width_confidence <= 1))
            throw std::invalid_argument("Invalid LightGlue context or options");
        *layersUsed = 0;
        for (auto f : {a, b}) {
            if (f.count > lgvk::maxPoints)
                throw std::invalid_argument("Vulkan LightGlue supports up to 8192 keypoints per image");
            if (f.count && (!f.descriptors || !f.keypoints || !(f.width > 0 && f.height > 0)))
                throw std::invalid_argument("Invalid SuperPoint features");
        }
        if (!a.count || !b.count) return 0;
        if (!output) throw std::invalid_argument("Missing match output buffer");
        lgvk::Pair pair(matcher->gpu, a, b);
        return pair.match(matcher->layers, options, output, *layersUsed);
    } catch (const std::exception& e) {
        lgvk::error = e.what();
        return -1;
    }
}
