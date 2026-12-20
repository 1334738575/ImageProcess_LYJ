#include "lgvk/aliked.h"
#include "matching.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace lgvk {
namespace {
struct AParams {
    uint width, height, inputs = 0, outputs = 0;
    uint src = 0, dst = 0, weight = 0, kernel = 0;
    uint mode = 0, residual = 0, offsets = 0, reserved = 0;
    uint imageWidth, imageHeight, padX, padY;
};

struct Layer {
    uint inputs, outputs, kernel, weight;
};

struct Block {
    Layer first{}, second{}, firstOffsets{}, secondOffsets{}, skip{}, projection{};
};

struct Network {
    uint vectors = 0;
    std::array<Block, 4> blocks;
    Layer fuse, score1, score2, score3, patch, offsets, sample, aggregate;

    Layer layer(uint in, uint out, uint kernel = 1, bool bias = true) {
        Layer result{in, out, kernel, vectors};
        vectors += (4 * in * kernel * kernel + uint(bias)) * out;
        return result;
    }

    explicit Network(uint dim) {
        uint in = 1; // padded RGB
        for (uint i = 0; i < blocks.size(); ++i) {
            auto& b = blocks[i];
            uint out = dim >> (3 - i);
            if (i >= 2) b.firstOffsets = layer(in, 5, 3);
            b.first = layer(in, out, 3);
            if (i >= 2) b.secondOffsets = layer(out, 5, 3);
            b.second = layer(out, out, 3);
            if (i) b.skip = layer(in, out);
            b.projection = layer(out, dim / 4);
            in = out;
        }
        fuse = layer(dim, 2);
        score1 = layer(2, 1, 3);
        score2 = layer(1, 1, 3);
        score3 = layer(1, 1, 3);
        patch = layer(9 * dim, 8);
        offsets = layer(8, 8);
        sample = layer(dim, dim);
        aggregate = layer(16 * dim, dim, 1, false);
    }
};

// Partition the padded grid, keeping all origins aligned to the coarsest
// stride. Only the two outer tiles of an axis can have real image padding.
struct TileAxis {
    uint start, size, pad, begin, end;
};

std::vector<TileAxis> partition(uint length, uint tileSide) {
    constexpr uint halo = 128;
    const uint padded = divideUp(length, 32) * 32;
    const uint pad = (padded - length) / 2;
    const uint tiles = padded <= tileSide ? 1 : divideUp(padded, tileSide - 2 * halo);
    const uint step = divideUp(padded, tiles * 32) * 32;
    std::vector<TileAxis> result;
    for (uint i = 0; i < padded; i += step) {
        const uint first = i ? i - halo : 0;
        const uint last = std::min(padded, i + step + halo);
        const uint start = std::max(pad, first);
        const uint end = std::min(pad + length, last);
        result.push_back({start - pad, end - start, start - first,
                          std::max(start, i) - start, std::min(end, i + step) - start});
    }
    return result;
}

struct Peak {
    uint x, y;
    float score;
};

// DKD uses strict 5x5 maxima, followed by a soft argmax within each patch.
// Scan in raster order to preserve the descriptor indices for small frames.
uint detect(const Vec4* logits, uint pitch, TileAxis horizontal, TileAxis vertical,
            uint limit, float threshold, float* xy, float* scores, float* ranks) {
    const uint w = horizontal.size, h = vertical.size;
    std::vector<float> map(w * h);
    double total = 0;
    for (uint y = 0; y < h; ++y) {
        for (uint x = 0; x < w; ++x) {
            float score = 1.f / (1.f + std::exp(-logits[y * pitch + x].x));
            map[y * w + x] = score;
            total += score;
        }
    }
    std::vector<Peak> peaks;
    auto collect = [&](float cutoff) {
        for (uint y = std::max(2u, vertical.begin); y < std::min(h - 2, vertical.end); ++y) {
            for (uint x = std::max(2u, horizontal.begin); x < std::min(w - 2, horizontal.end); ++x) {
                const float* center = &map[y * w + x];
                if (*center <= cutoff) continue;
                bool maximum = true;
                for (int j = -2; j <= 2 && maximum; ++j)
                    for (int i = -2; i <= 2; ++i)
                        if ((i || j) && center[j * int(w) + i] >= *center) {
                            maximum = false;
                            break;
                        }
                if (maximum) peaks.push_back({x, y, *center});
            }
        }
    };
    collect(threshold);
    if (peaks.empty() && !ranks) collect(float(total / map.size()));
    if (peaks.size() > limit) {
        std::stable_sort(peaks.begin(), peaks.end(), [](Peak a, Peak b) { return a.score > b.score; });
        peaks.resize(limit);
    }
    for (size_t index = 0; index < peaks.size(); ++index) {
        Peak peak = peaks[index];
        if (ranks) ranks[index] = peak.score;
        const float* center = &map[peak.y * w + peak.x];
        float dx = 0, dy = 0, sum = 0;
        for (int j = -2; j <= 2; ++j) {
            for (int i = -2; i <= 2; ++i) {
                float weight = std::exp(10.f * (center[j * int(w) + i] - peak.score));
                dx += weight * i;
                dy += weight * j;
                sum += weight;
            }
        }
        float x = peak.x + dx / sum, y = peak.y + dy / sum;
        xy[2 * index] = x;
        xy[2 * index + 1] = y;
        const uint left = std::min(uint(x), w - 2), top = std::min(uint(y), h - 2);
        float u = x - left, v = y - top;
        const float* s = &map[top * w + left];
        scores[index] = (s[0] * (1 - u) + s[1] * u) * (1 - v)
                      + (s[w] * (1 - u) + s[w + 1] * u) * v;
    }
    return uint(peaks.size());
}

struct Extraction {
    Compute& gpu;
    const Network& net;
    AParams p{};
    const uint dim;
    TileAxis horizontal, vertical;
    static constexpr uint batchSize = 2048;

    Extraction(Compute& gpu, const Network& net, LgvkImage image, uint limit, TileAxis x, TileAxis y)
        : gpu(gpu), net(net), dim(net.fuse.inputs), horizontal(x), vertical(y) {
        image.pixels += size_t(y.start) * image.row_bytes + x.start * image.channels;
        image.width = p.imageWidth = x.size;
        image.height = p.imageHeight = y.size;
        p.width = divideUp(x.size, 32) * 32;
        p.height = divideUp(y.size, 32) * 32;
        p.padX = x.pad;
        p.padY = y.pad;
        uint area = p.width * p.height;
        uint pyramid = (area + area / 4 + area / 64 + area / 1024) * (dim / 4);
        uint batch = std::min(limit, batchSize);
        uint scratch = std::max(area * (dim / 4), batch * (17 + 32 * dim));
        uint host = std::max(area, batch * dim);
        if (uint64_t(std::max(pyramid, scratch)) * sizeof(Vec4) > gpu.storageLimit())
            throw std::invalid_argument("ALIKED exceeds Vulkan storage range, reduce the inference size");
        gpu.reserve(pyramid * sizeof(Vec4), scratch * sizeof(Vec4), host * sizeof(Vec4));
        for (uint y = 0; y < p.height; ++y) {
            uint iy = std::clamp(y, p.padY, p.padY + image.height - 1) - p.padY;
            const auto* row = image.pixels + size_t(iy) * image.row_bytes;
            for (uint x = 0; x < p.width; ++x) {
                uint ix = std::clamp(x, p.padX, p.padX + image.width - 1) - p.padX;
                const auto* pixel = row + ix * image.channels;
                float r = pixel[0] / 255.f;
                gpu.host()[y * p.width + x] = image.channels == 3
                    ? Vec4{r, pixel[1] / 255.f, pixel[2] / 255.f, 0} : Vec4{r, r, r, 0};
            }
        }
        gpu.begin();
        gpu.upload(0, area);
    }

    enum Mode : uint { Linear = 0, Image = 1, Selu = 2, Projection = 4 };

    void conv(Layer layer, uint src, uint dst, uint mode, uint offsets = 0, uint skip = 0) {
        p.inputs = layer.inputs;
        p.outputs = layer.outputs;
        p.kernel = layer.kernel;
        p.weight = layer.weight;
        p.src = src;
        p.dst = dst;
        p.mode = mode;
        p.offsets = offsets;
        p.residual = skip;
        gpu.run(AConv, p, divideUp(p.width * p.outputs, 64), p.height);
    }

    uint dense(uint limit, float threshold, float* xy, float* scores, float* ranks) {
        const uint w = p.width, h = p.height, area = w * h;
        const auto& first = net.blocks[0];
        uint output = area * first.first.outputs;
        conv(first.first, 0, 0, Image | Selu);
        conv(first.second, 0, output, Selu);
        conv(first.projection, output, 0, Projection | Selu);
        uint projected = area * dim / 4;
        for (uint i = 1; i < net.blocks.size(); ++i) {
            const auto& block = net.blocks[i];
            p.kernel = i == 1 ? 2 : 4;
            p.width /= p.kernel;
            p.height /= p.kernel;
            p.inputs = block.first.inputs;
            p.src = output;
            gpu.run(APool, p, divideUp(p.width * p.inputs, 64), p.height);

            // Pool into scratch[0], then keep skip and the two convolutions
            // disjoint. Each deformable layer reuses the same offset space.
            uint pixels = p.width * p.height;
            uint skip = pixels * p.inputs, size = pixels * block.first.outputs;
            uint hidden = skip + size;
            output = hidden + size;
            uint offsets = i >= 2 ? output + size : 0;
            conv(block.skip, 0, skip, Linear);
            if (offsets) conv(block.firstOffsets, 0, offsets, Linear);
            conv(block.first, 0, hidden, Selu, offsets);
            if (offsets) conv(block.secondOffsets, hidden, offsets, Linear);
            conv(block.second, hidden, output, Selu, offsets, skip);
            conv(block.projection, output, projected, Projection | Selu);
            projected += pixels * dim / 4;
        }
        p.width = w;
        p.height = h;
        p.inputs = dim;
        p.weight = net.fuse.weight;
        gpu.run(AFuse, p, divideUp(w, 64), h);
        conv(net.score1, 0, area * 2, Selu);
        conv(net.score2, area * 2, 0, Selu);
        conv(net.score3, 0, area, Linear);
        gpu.download(area, area, true);
        gpu.finish();
        return detect(gpu.host() + p.padY * w + p.padX, w, horizontal, vertical,
                      limit, threshold, xy, scores, ranks);
    }

    void project(Layer layer, uint src, uint dst, uint rows, uint mode) {
        p.src = src;
        p.dst = dst;
        p.inputs = layer.inputs;
        p.outputs = layer.outputs;
        p.weight = layer.weight;
        p.mode = mode;
        gpu.run(ADesc, p, 1, rows);
    }

    void describe(uint count, const float* xy, float* descriptors) {
        for (uint i = 0; i < count; ++i) gpu.host()[i] = {xy[2*i], xy[2*i+1], 0, 0};
        gpu.begin();
        gpu.upload(0, count, true);
        const uint hidden = count, offsets = hidden + count * 8;
        const uint samples = offsets + count * 8, projected = samples + count * 16 * dim;
        p.mode = 0;
        p.inputs = dim;
        p.dst = samples;
        gpu.run(ASample, p, 9, count);
        project(net.patch, samples, hidden, count, Selu);
        project(net.offsets, hidden, offsets, count, 1);
        p.mode = 1;
        p.inputs = dim;
        p.offsets = offsets;
        p.dst = samples;
        gpu.run(ASample, p, 16, count);
        project(net.sample, samples, projected, count * 16, Selu);
        project(net.aggregate, projected, samples, count, Linear);
        gpu.download(samples, count * dim, true);
        gpu.finish();
        const float* values = reinterpret_cast<const float*>(gpu.host());
        for (uint i = 0; i < count; ++i) {
            const float* row = values + i * dim * 4;
            float norm = std::sqrt(std::inner_product(row, row + dim * 4, row, 0.f));
            if (!std::isfinite(norm)) throw std::runtime_error("Invalid ALIKED descriptor");
            float scale = 1.f / std::max(norm, 1e-12f);
            for (uint j = 0; j < 4 * dim; ++j) *descriptors++ = row[j] * scale;
        }
    }
};

// Keep the global top K by the detector peak, before subpixel refinement.
// Bounded merging avoids retaining every tile's descriptor array on large images.
struct Features {
    std::vector<float> xy, scores, ranks, descriptors;
    uint count = 0;
    Features(uint capacity, uint dim)
        : xy(2 * capacity), scores(capacity), ranks(capacity), descriptors(capacity * dim) {}
};

int extractImage(Compute& gpu, const Network& net, LgvkImage image, uint limit, float threshold,
                 float* xy, float* descriptors, float* scores) {
    const uint dim = net.fuse.inputs * 4;
    // Projected scales occupy (1 + 1/4 + 1/64 + 1/1024) * dim bytes per pixel.
    const uint budget = std::min(gpu.storageLimit(), 320u * 1024 * 1024);
    constexpr double pyramidFactor = 1.0 + 1.0 / 4 + 1.0 / 64 + 1.0 / 1024;
    const uint side = std::min(1792u, uint(std::sqrt(budget / (pyramidFactor * dim))) / 32 * 32);
    if (side < 512) throw std::runtime_error("Insufficient ALIKED storage range");
    const auto columns = partition(image.width, side), rows = partition(image.height, side);
    const bool tiled = columns.size() * rows.size() > 1;
    Features best(limit, dim), tile(limit, dim), merged(limit, dim);
    for (auto y : rows) {
        for (auto x : columns) {
            Extraction pipeline(gpu, net, image, limit, x, y);
            tile.count = pipeline.dense(limit, threshold, tile.xy.data(), tile.scores.data(),
                                        tiled ? tile.ranks.data() : nullptr);
            for (uint i = 0; i < tile.count; i += pipeline.batchSize)
                pipeline.describe(std::min(pipeline.batchSize, tile.count - i), tile.xy.data() + 2 * i,
                                  tile.descriptors.data() + dim * i);
            if (!tiled) {
                std::swap(best, tile);
                break;
            }
            for (uint i = 0; i < tile.count; ++i) {
                tile.xy[2*i] += x.start;
                tile.xy[2*i+1] += y.start;
            }
            std::vector<uint> order(tile.count);
            std::iota(order.begin(), order.end(), 0);
            std::stable_sort(order.begin(), order.end(), [&](uint a, uint b) {
                return tile.ranks[a] > tile.ranks[b];
            });
            merged.count = std::min(limit, best.count + tile.count);
            uint old = 0, next = 0;
            for (uint i = 0; i < merged.count; ++i) {
                const bool takeTile = old == best.count ||
                    (next < tile.count && tile.ranks[order[next]] > best.ranks[old]);
                const auto& source = takeTile ? tile : best;
                const uint index = takeTile ? order[next++] : old++;
                merged.ranks[i] = source.ranks[index];
                merged.scores[i] = source.scores[index];
                std::copy_n(&source.xy[2*index], 2, &merged.xy[2*i]);
                std::copy_n(&source.descriptors[dim*index], dim, &merged.descriptors[dim*i]);
            }
            std::swap(best, merged);
        }
    }
    std::copy_n(best.xy.data(), 2 * best.count, xy);
    std::copy_n(best.scores.data(), best.count, scores);
    std::copy_n(best.descriptors.data(), dim * best.count, descriptors);
    return int(best.count);
}
} // namespace
} // namespace lgvk

struct LgvkAliked {
    lgvk::Compute gpu;
    lgvk::Network network;
    LgvkAliked(const std::filesystem::path& directory, uint32_t dimensions)
        : gpu(directory, lgvk::Model::Aliked), network(dimensions / 4) {
        bool tiny = dimensions == 64;
        auto words = lgvk::readWords(directory / (tiny ? "aliked-t16.avk" : "aliked-n16.avk"));
        if (words.size() != 2 + 4 * network.vectors ||
            std::memcmp(words.data(), tiny ? "AVK1T016" : "AVK1N016", 8))
            throw std::runtime_error("Invalid ALIKED weights, use pack_weights.py --aliked");
        gpu.uploadWeights(words.data() + 2, network.vectors * sizeof(lgvk::Vec4));
    }
};

LgvkAliked* lgvk_create_aliked(const char* directory, uint32_t dimensions) {
    try {
        if (dimensions != 64 && dimensions != 128)
            throw std::invalid_argument("Expected 64 or 128 ALIKED dimensions");
        return new LgvkAliked(lgvk::modelDirectory(directory), dimensions);
    } catch (const std::exception& e) {
        lgvk::error = e.what();
        return nullptr;
    }
}

const char* lgvk_aliked_error() { return lgvk::error.c_str(); }
void lgvk_destroy_aliked(LgvkAliked* context) { delete context; }
const char* lgvk_aliked_device(const LgvkAliked* context) {
    return context ? context->gpu.name.c_str() : "";
}

int lgvk_aliked_extract(LgvkAliked* context, LgvkImage image, uint32_t limit,
                        float threshold, float* xy, float* descriptors, float* scores) {
    try {
        if (!context || !image.pixels || !xy || !descriptors || !scores ||
            !limit || limit > lgvk::maxPoints || !std::isfinite(threshold) ||
            image.width < 5 || image.height < 5 || image.width > 65535 || image.height > 65535 ||
            (image.channels != 1 && image.channels != 3) || image.row_bytes < image.width * image.channels)
            throw std::invalid_argument("Invalid ALIKED input, output or keypoint limit");
        return lgvk::extractImage(context->gpu, context->network, image, limit, threshold,
                                  xy, descriptors, scores);
    } catch (const std::exception& e) {
        lgvk::error = e.what();
        return -1;
    }
}

struct LgvkAlikedMatcher : lgvk::DescriptorCache {
    using DescriptorCache::DescriptorCache;
};

LgvkAlikedMatcher* lgvk_create_aliked_matcher(const char* directory, uint32_t dimensions) {
    try {
        if (dimensions != 64 && dimensions != 128)
            throw std::invalid_argument("Expected 64 or 128 ALIKED dimensions");
        return new LgvkAlikedMatcher(lgvk::modelDirectory(directory), dimensions);
    } catch (const std::exception& e) {
        lgvk::error = e.what();
        return nullptr;
    }
}

void lgvk_destroy_aliked_matcher(LgvkAlikedMatcher* matcher) { delete matcher; }

int lgvk_aliked_set(LgvkAlikedMatcher* matcher, uint32_t frame, const float* descriptors, uint32_t count) {
    return lgvk::cacheFrame(matcher, frame, descriptors, count);
}

void lgvk_aliked_remove(LgvkAlikedMatcher* matcher, uint32_t frame) {
    lgvk::removeFrame(matcher, frame);
}

int lgvk_aliked_match(LgvkAlikedMatcher* matcher, uint32_t frame0, uint32_t frame1,
                      float minCosSim, LgvkMatch* output, uint32_t capacity) {
    return lgvk::matchFrames(matcher, frame0, frame1, minCosSim, output, capacity);
}
