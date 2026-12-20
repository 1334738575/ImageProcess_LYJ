#include "lgvk/xfeat.h"
#include "matching.h"

#include <algorithm>
#include <cmath>
#include <future>
#include <thread>

namespace lgvk {
namespace {

struct Layer {
    uint inputs, outputs, kernel = 3, stride = 1, offset = 0;
};

using Network = std::array<Layer, 27>;

struct Axis {
    uint low, high;
    float fraction;
};

std::vector<Axis> resizeAxis(uint input, uint output) {
    std::vector<Axis> result(output);
    float scale = float(input) / output;
    for (uint i = 0; i < output; ++i) {
        float x = (float(i) + 0.5f) * scale - 0.5f;
        uint low = uint(x);
        result[i] = {low, std::min(low + 1, input - 1), x - low};
    }
    return result;
}

// Compute a single set of InstanceNorm statistics for the whole image, including
// when the first few layers need to be tiled. XFeat uses an equal RGB mean.
void prepareImage(LgvkImage image, uint width, uint height, float* dst) {
    const bool resize = width != image.width || height != image.height;
    const auto horizontal = resizeAxis(image.width, width);
    const auto vertical = resizeAxis(image.height, height);
    auto gray = [channels = image.channels](const uint8_t* row, uint x) {
        if (channels == 1) return row[x] / 255.0f;
        row += x * 3;
        return (row[0] / 255.0f + row[1] / 255.0f + row[2] / 255.0f) / 3.0f;
    };

    struct Stats { double sum = 0, square = 0; };
    uint workers = std::clamp(std::thread::hardware_concurrency(), 1u, std::min(8u, 1 + height / 128));
    std::vector<Stats> partial(workers);
    auto parallelRows = [&](auto function) {
        std::vector<std::future<void>> jobs;
        for (uint i = 1; i < workers; ++i)
            jobs.emplace_back(std::async(std::launch::async, function, i));
        function(0);
        for (auto& job : jobs) job.get();
    };
    parallelRows([&](uint worker) {
        Stats stats;
        for (uint y = height * worker / workers; y < height * (worker + 1) / workers; ++y) {
            const Axis v = vertical[y];
            const auto* row = image.pixels + size_t(v.low) * image.row_bytes;
            float* output = dst + y * width;
            if (!resize) {
                for (uint x = 0; x < width; ++x) output[x] = gray(row, x);
            } else {
                const auto* next = image.pixels + size_t(v.high) * image.row_bytes;
                for (uint x = 0; x < width; ++x) {
                    const Axis h = horizontal[x];
                    float a = gray(row, h.low) * (1-h.fraction) + gray(row, h.high) * h.fraction;
                    float b = gray(next, h.low) * (1-h.fraction) + gray(next, h.high) * h.fraction;
                    output[x] = a * (1-v.fraction) + b * v.fraction;
                }
            }
            for (uint x = 0; x < width; ++x) {
                double value = output[x];
                stats.sum += value;
                stats.square += value * value;
            }
        }
        partial[worker] = stats;
    });
    Stats total;
    for (const auto& stats : partial) {
        total.sum += stats.sum;
        total.square += stats.square;
    }
    const double mean = total.sum / (width * height);
    const double variance = std::max(0.0, total.square / (width * height) - mean * mean);
    const float scale = float(1.0 / std::sqrt(variance + 1e-5));
    parallelRows([&](uint worker) {
        uint begin = width * (height * worker / workers);
        uint end = width * (height * (worker + 1) / workers);
        for (uint i = begin; i < end; ++i) dst[i] = (dst[i] - float(mean)) * scale;
    });
}

struct SparseExtraction {
    Compute& gpu;
    const Network& network;
    uint width, height, limit;
    uint plane, block1, reliability;
    static constexpr uint tileSide = 896;
    static constexpr uint halo = 8;

    SparseExtraction(Compute& device, const Network& layers, uint w, uint h, uint count)
        : gpu(device), network(layers), width(w), height(h), limit(count) {
        // A full grey plane and an H/8 x W/8 x 64 feature map are equally large.
        // Keep the input in work[0:plane] until the independent keypoint branch.
        plane = w * h / 4;
        uint tile = std::min(w, tileSide + 2 * halo) * std::min(h, tileSide + 2 * halo);
        block1 = plane + tile / 2;
        reliability = 2 * plane;
        uint work = std::max(block1 + plane * 3 / 2, limit * 17);
        uint temp = std::max(tile, plane + plane * 17 / 16);
        uint host = std::max(plane, limit * 16);
        if (uint64_t(std::max(work, temp)) * sizeof(Vec4) > gpu.storageLimit())
            throw std::invalid_argument("XFeat image exceeds Vulkan storage buffer range");
        gpu.reserve(work * sizeof(Vec4), temp * sizeof(Vec4), host * sizeof(Vec4));
    }

    // Alternate between the two storage buffers. For each layer the dimensions
    // describe its input on entry and its output on return.
    enum Flags : uint { FromWork = 0, FromTemp = 1, LinearOutput = 2, AddSkip = 4 };

    void conv(XParams& p, uint index, uint flags, uint src = 0, uint dst = 0) {
        const Layer& layer = network[index];
        p.src = src;
        p.dst = dst;
        p.mode = flags;
        p.inputs = layer.inputs / 4;
        p.outputs = layer.outputs / 4;
        p.weight = layer.offset;
        p.kernel = layer.kernel;
        p.stride = layer.stride;
        uint w = p.width / p.stride, h = p.height / p.stride;
        gpu.run(XConv, p, divideUp(divideUp(w, 2) * p.outputs, 64), divideUp(h, 2));
        p.width = w;
        p.height = h;
    }

    void firstBlock() {
        // Radius 6, stride 4. Keep the origins stride-aligned and discard
        // two cells on every internal edge when writing the last layer.
        XParams p;
        p.fullWidth = width;
        p.fullHeight = height;
        for (uint y = 0; y < height; y += tileSide) {
            for (uint x = 0; x < width; x += tileSide) {
                p.originX = x ? x - halo : 0;
                p.originY = y ? y - halo : 0;
                p.width = std::min(width, x + tileSide + halo) - p.originX;
                p.height = std::min(height, y + tileSide + halo) - p.originY;
                p.weight = network[1].offset;
                gpu.run(XFirst, p, divideUp(p.width, 64), divideUp(p.height, 4));
                conv(p, 2, FromTemp, 0, plane);
                conv(p, 3, FromWork, plane);
                conv(p, 4, FromTemp | AddSkip, 0, block1);
            }
        }
    }

    void pyramid() {
        XParams p;
        p.width = width / 4;
        p.height = height / 4;
        conv(p, 5, FromWork, block1);
        conv(p, 6, FromTemp, 0, plane);
        conv(p, 7, FromWork, plane);
        conv(p, 8, FromTemp, 0, plane);
        conv(p, 9, FromWork, plane);  // x3 in temp[0]
        conv(p, 10, FromTemp, 0, plane);
        conv(p, 11, FromWork, plane, plane);
        conv(p, 12, FromTemp, plane, plane);  // x4 in work[plane]
        const uint x5 = plane + plane / 4;
        conv(p, 13, FromWork, plane, plane);
        conv(p, 14, FromTemp, plane, x5);
        conv(p, 15, FromWork, x5, plane);
        conv(p, 16, FromTemp, plane, x5);

        p.width = width / 8;
        p.height = height / 8;
        p.src = plane;
        p.aux = x5;
        p.dst = plane + plane / 2;
        gpu.run(XFuse, p, 1, divideUp(p.width, 4), p.height);
        conv(p, 17, FromWork, p.dst);
        conv(p, 18, FromTemp, 0, plane);
        conv(p, 19, FromWork | LinearOutput, plane);  // descriptors in temp[0]
        conv(p, 20, FromTemp, 0, plane);
        conv(p, 21, FromWork, plane, plane);
        conv(p, 22, FromTemp | LinearOutput, plane, reliability);
    }

    struct Point { uint index; float score; };

    std::vector<Point> detect(float threshold) {
        XParams p;
        p.width = width / 8;
        p.height = height / 8;
        p.dst = plane;
        gpu.run(XUnfold, p, 1, divideUp(p.width, 4), p.height);
        conv(p, 23, FromTemp, plane, plane);
        conv(p, 24, FromWork, plane, plane);
        conv(p, 25, FromTemp, plane, plane);
        conv(p, 26, FromWork | LinearOutput, plane, plane);
        p.src = plane;
        p.aux = reliability;
        gpu.run(XMaps, p, divideUp(p.width, 8), divideUp(p.height, 8));
        p.width = width;
        p.height = height;
        p.threshold = threshold;
        p.dst = plane;
        // A compact list normally fits in 1/16 of a full score plane. The
        // complete heatmap stays resident for dense or tied-score inputs.
        p.outputs = plane / 8;
        gpu.run(XSuppress, p, divideUp(width, 16), divideUp(height, 8));
        gpu.download(plane, 1 + p.outputs / 2);
        gpu.finish();
        uint size;
        std::memcpy(&size, gpu.host(), sizeof(size));
        std::vector<Point> points;
        if (size <= p.outputs) {
            points.resize(size);
            if (size) std::memcpy(points.data(), gpu.host() + 1, size * sizeof(Point));
            return points;
        }

        gpu.begin();
        p.outputs = 0;
        gpu.run(XSuppress, p, divideUp(width, 16), divideUp(height, 8));
        gpu.download(plane, plane);
        gpu.finish();
        const float* map = reinterpret_cast<const float*>(gpu.host());
        points.reserve(size);
        for (uint i = 0; i < width * height; ++i)
            if (map[i] > 0) points.push_back({i, map[i]});
        return points;
    }

    int extract(LgvkImage image, float threshold, float* xy, float* desc, float* scores) {
        prepareImage(image, width, height, reinterpret_cast<float*>(gpu.host()));
        gpu.begin();
        gpu.upload(0, plane);
        firstBlock();
        pyramid();
        auto points = detect(threshold);
        uint count = std::min(limit, uint(points.size()));
        if (!count) return 0;
        auto better = [](Point a, Point b) {
            return a.score == b.score ? a.index < b.index : a.score > b.score;
        };
        if (count < points.size())
            std::nth_element(points.begin(), points.begin() + count, points.end(), better);
        std::sort(points.begin(), points.begin() + count, better);
        const float sx = float(image.width) / width, sy = float(image.height) / height;
        for (uint i = 0; i < count; ++i) {
            float x = float(points[i].index % width), y = float(points[i].index / width);
            gpu.host()[i] = {x, y, 0, 0};
            xy[i*2] = x * sx;
            xy[i*2+1] = y * sy;
            scores[i] = points[i].score;
        }
        XParams p;
        p.width = width;
        p.height = height;
        p.dst = count;
        gpu.begin();
        gpu.upload(0, count);
        gpu.run(XSample, p, count);
        gpu.download(count, count * 16);
        gpu.finish();
        std::memcpy(desc, gpu.host(), count * 64 * sizeof(float));
        return int(count);
    }
};

} // namespace
} // namespace lgvk

struct LgvkXFeat {
    lgvk::Compute gpu;
    // Input channels, padded output channels, kernel and stride in packing order.
    lgvk::Network layers{{
        {1,24,1},
        {1,4}, {4,8,3,2}, {8,8}, {8,24,3,2},
        {24,24}, {24,24},
        {24,64,3,2}, {64,64}, {64,64,1},
        {64,64,3,2}, {64,64}, {64,64},
        {64,128,3,2}, {128,128}, {128,128}, {128,64,1},
        {64,64}, {64,64}, {64,64,1},
        {64,64,1}, {64,64,1}, {64,4,1},
        {64,64,1}, {64,64,1}, {64,64,1}, {64,68,1}
    }};

    LgvkXFeat(const std::filesystem::path& directory, const char* weights)
        : gpu(directory, lgvk::Model::XFeat) {
        uint32_t offset = 0;
        for (auto& layer : layers) {
            layer.offset = offset;
            offset += (layer.inputs * layer.kernel * layer.kernel + 1) * layer.outputs / 4;
        }
        auto path = weights ? std::filesystem::u8path(weights) : directory / "xfeat.xfvk";
        auto words = lgvk::readWords(path);
        if (words.size() != 4 * offset + 2 || std::memcmp(words.data(), "XFVKFP01", 8))
            throw std::runtime_error("Invalid XFeat weights, use pack_weights.py --xfeat");
        gpu.uploadWeights(words.data() + 2, offset * sizeof(lgvk::Vec4));
    }
};

LgvkXFeat* lgvk_create_xfeat(const char* directory, const char* weights) {
    try {
        return new LgvkXFeat(lgvk::modelDirectory(directory), weights);
    } catch (const std::exception& e) {
        lgvk::error = e.what();
        return nullptr;
    }
}

const char* lgvk_xfeat_error() { return lgvk::error.c_str(); }
void lgvk_destroy_xfeat(LgvkXFeat* context) { delete context; }
const char* lgvk_xfeat_device(const LgvkXFeat* context) {
    return context ? context->gpu.name.c_str() : "";
}

int lgvk_xfeat_extract(LgvkXFeat* context, LgvkImage image, uint32_t limit,
                       float threshold, float* xy, float* desc, float* scores) {
    try {
        if (!context || !image.pixels || !xy || !desc || !scores || !std::isfinite(threshold) ||
            !limit || limit > lgvk::maxPoints || image.width < 32 || image.height < 32 ||
            image.width > 65535 || image.height > 65535 ||
            uint64_t(image.width) * image.height > 32 * 1024 * 1024 ||
            (image.channels != 1 && image.channels != 3) || image.row_bytes < image.width * image.channels)
            throw std::invalid_argument("Invalid XFeat image, threshold, output or keypoint limit");
        lgvk::SparseExtraction pipeline(context->gpu, context->layers, image.width / 32 * 32,
                                        image.height / 32 * 32, limit);
        return pipeline.extract(image, threshold, xy, desc, scores);
    } catch (const std::exception& e) {
        lgvk::error = e.what();
        return -1;
    }
}

int lgvk_xfeat_match(LgvkXFeat* context, const float* first, uint32_t m,
                     const float* second, uint32_t n, float minCosSim, LgvkMatch* output) {
    try {
        if (!context || m > lgvk::maxPoints || n > lgvk::maxPoints || !std::isfinite(minCosSim))
            throw std::invalid_argument("Invalid XFeat matcher, descriptor count or threshold");
        if (!m || !n) return 0;
        if (!first || !second || !output)
            throw std::invalid_argument("Missing XFeat descriptors or output");
        return lgvk::matchSparse(context->gpu, m, n, minCosSim, output, first, second);
    } catch (const std::exception& e) {
        lgvk::error = e.what();
        return -1;
    }
}

struct LgvkMnn64 : lgvk::DescriptorCache {
    using DescriptorCache::DescriptorCache;
};

LgvkMnn64* lgvk_create_mnn64(const char* directory) {
    try {
        return new LgvkMnn64(lgvk::modelDirectory(directory), 64);
    } catch (const std::exception& e) {
        lgvk::error = e.what();
        return nullptr;
    }
}

void lgvk_destroy_mnn64(LgvkMnn64* context) { delete context; }
const char* lgvk_mnn64_device(const LgvkMnn64* context) {
    return context ? context->gpu.name.c_str() : "";
}

int lgvk_mnn64_set(LgvkMnn64* context, uint32_t frame, const float* descriptors, uint32_t count) {
    return lgvk::cacheFrame(context, frame, descriptors, count);
}

void lgvk_mnn64_remove(LgvkMnn64* context, uint32_t frame) {
    lgvk::removeFrame(context, frame);
}

int lgvk_mnn64_match(LgvkMnn64* context, uint32_t frame0, uint32_t frame1,
                     float minCosSim, LgvkMatch* output, uint32_t capacity) {
    return lgvk::matchFrames(context, frame0, frame1, minCosSim, output, capacity);
}
