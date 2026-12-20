#include "lgvk/superpoint.h"
#include "compute.h"

#include <algorithm>
#include <cmath>
#include <future>
#include <thread>

namespace lgvk {

// A half-pixel bilinear resize after separable Gaussian antialiasing can be
// evaluated in one pass per axis by combining each pair of kernel weights.
struct ResizeAxis {
    struct Tap { uint index; float weight; };
    std::vector<Tap> taps;
    uint count;

    ResizeAxis(uint input, uint output) {
        float scale = float(input) / output;
        float sigma = std::max((scale - 1) * 0.5f, 0.001f);
        int radius = scale > 1 ? std::max(1, int(4 * sigma) / 2) : 0;
        std::vector<float> kernel(2 * radius + 3);
        float sum = 0;
        for (int k = -radius; k <= radius; ++k) {
            float v = std::exp(-0.5f * (k / sigma) * (k / sigma));
            kernel[k + radius + 1] = v;
            sum += v;
        }
        count = 2 * radius + 2;
        taps.reserve(size_t(output) * count);
        for (uint i = 0; i < output; ++i) {
            float pos = std::clamp((i + 0.5f) * scale - 0.5f, 0.0f, float(input - 1));
            int left = int(pos);
            float fraction = pos - left;
            for (uint j = 0; j < count; ++j) {
                int source = std::abs(left + int(j) - radius);
                if (source >= int(input)) source = std::max(0, 2 * int(input) - 2 - source);
                float v = kernel[j+1] * (1 - fraction) + kernel[j] * fraction;
                taps.push_back({uint(source), v / sum});
            }
        }
    }
};

static void preprocess(LgvkImage image, uint width, uint height, float* output) {
    const ResizeAxis horizontal(image.width, width), vertical(image.height, height);
    std::vector<float> intermediate(size_t(image.height) * width);
    const uint workers = std::clamp(std::thread::hardware_concurrency(), 1u, 8u);
    auto resizeRows = [&](uint worker) {
        std::vector<float> gray(image.width);
        for (uint y = worker; y < image.height; y += workers) {
            const auto* row = image.pixels + size_t(y) * image.row_bytes;
            if (image.channels == 3) {
                for (uint x = 0; x < image.width; ++x)
                    gray[x] = (0.299f * row[3*x] + 0.587f * row[3*x+1] + 0.114f * row[3*x+2]) / 255;
            } else {
                for (uint x = 0; x < image.width; ++x) gray[x] = row[x] / 255.0f;
            }
            float* target = intermediate.data() + y * width;
            const auto* tap = horizontal.taps.data();
            for (uint x = 0; x < width; ++x) {
                float pixel = 0;
                for (uint i = 0; i < horizontal.count; ++i, ++tap)
                    pixel += gray[tap->index] * tap->weight;
                target[x] = pixel;
            }
        }
    };
    std::vector<std::future<void>> jobs;
    for (uint i = 1; i < workers; ++i)
        jobs.emplace_back(std::async(std::launch::async, resizeRows, i));
    resizeRows(0);
    for (auto& job : jobs) job.get();
    const auto* tap = vertical.taps.data();
    for (uint y = 0; y < height; ++y) {
        float* target = output + y * width;
        std::fill_n(target, width, 0.0f);
        for (uint k = 0; k < vertical.count; ++k, ++tap) {
            const float* source = intermediate.data() + tap->index * width;
            for (uint x = 0; x < width; ++x) target[x] += source[x] * tap->weight;
        }
    }
}

struct ExtractParams {
    uint src = 0, dst = 0, weight = 0, mode = 0;
    uint width = 0, height = 0, inputs = 0, outputs = 0;
    uint originX = 0, originY = 0, fullWidth = 0, fullHeight = 0;
    uint left = 0, top = 0, right = 0, bottom = 0;
};

struct Conv {
    uint inputs, outputs, mode;
    uint offset = 0;
};

struct Extraction {
    Compute& gpu;
    const std::array<Conv, 12>& network;
    uint width, height, limit, maxSide;
    uint activation, head, dense, heat, cells;

    Extraction(Compute& device, const std::array<Conv, 12>& layers, uint w, uint h, uint k)
        : gpu(device), network(layers), width(w), height(h), limit(k) {
        // Limit the biggest 64-channel activation to the device's buffer range.
        maxSide = gpu.storageLimit() >= (256u << 20) ? 1024 : 704;
        uint tile = std::min(w, maxSide) * std::min(h, maxSide);
        cells = (w / 8) * (h / 8);
        activation = std::max(divideUp(w * h, 4), limit);
        head = activation + divideUp(tile, 2);
        dense = std::max(activation + std::max(tile * 4, limit * 64), head + tile);
        heat = dense + 64 * cells;
        uint work = heat + cells * 16;
        uint temporary = std::max(tile * 16, cells * 48);
        uint staging = std::max(activation, limit * 64);
        if (uint64_t(work) * sizeof(Vec4) > gpu.storageLimit() ||
            uint64_t(temporary) * sizeof(Vec4) > gpu.storageLimit())
            throw std::invalid_argument("SuperPoint image exceeds device capacity, reduce --resize");
        gpu.reserve(work * sizeof(Vec4), temporary * sizeof(Vec4), staging * sizeof(Vec4));
    }

    void convolve(ExtractParams& p, uint index) {
        const auto& layer = network[index];
        p.inputs = layer.inputs / 4;
        p.outputs = layer.outputs / 4;
        p.weight = layer.offset;
        p.mode = layer.mode;
        p.src = layer.mode == 0 ? activation : 0;
        p.dst = layer.mode == 0 ? 0 : (layer.mode == 3 ? head : activation);
        gpu.run(Convolution, p, divideUp(p.outputs, 16), divideUp(p.width, 8), divideUp(p.height, 2));
        if (layer.mode == 1) {
            p.width /= 2;
            p.height /= 2;
        }
    }

    void tile(uint left, uint top, uint right, uint bottom) {
        // 84-pixel receptive field. Round the halo up to a multiple of the
        // network stride so all three pooling grids align with the full image.
        constexpr uint halo = 48;
        ExtractParams p;
        p.originX = std::max(halo, left) - halo;
        p.originY = std::max(halo, top) - halo;
        p.width = std::min(width, right + halo) - p.originX;
        p.height = std::min(height, bottom + halo) - p.originY;
        p.fullWidth = width;
        p.fullHeight = height;
        gpu.run(FirstConv, p, divideUp(p.width, 4), p.height);
        for (uint i = 1; i < 8; ++i) convolve(p, i);
        p.originX /= 8;
        p.originY /= 8;
        p.fullWidth /= 8;
        p.fullHeight /= 8;
        p.left = left / 8;
        p.top = top / 8;
        p.right = right / 8;
        p.bottom = bottom / 8;
        convolve(p, 8);
        convolve(p, 9);
        p.src = head;
        p.dst = heat;
        gpu.run(Detect, p, divideUp(p.right - p.left, 8), divideUp(p.bottom - p.top, 8));
        convolve(p, 10);
        convolve(p, 11);
        p.src = head;
        p.dst = dense;
        gpu.run(Normalize, p, p.right - p.left, p.bottom - p.top);
    }

    void detect(LgvkImage image) {
        preprocess(image, width, height, reinterpret_cast<float*>(gpu.host()));
        gpu.begin();
        gpu.upload(0, divideUp(width * height, 4));
        uint stepX = width <= maxSide ? maxSide : maxSide - 96;
        uint stepY = height <= maxSide ? maxSide : maxSide - 96;
        for (uint y = 0; y < height / 8 * 8; y += stepY) {
            for (uint x = 0; x < width / 8 * 8; x += stepX) {
                tile(x, y, std::min(width, x + stepX), std::min(height, y + stepY));
            }
        }
        ExtractParams p;
        p.width = width / 8 * 8;
        p.height = height / 8 * 8;
        p.src = heat * 4;  // Suppress uses scalar offsets
        for (uint mode : {0u, 1u, 2u, 1u, 3u}) {
            p.mode = mode;
            for (uint axis : {0u, 1u}) {
                p.inputs = axis;
                gpu.run(Suppress, p, divideUp(p.width, 16), divideUp(p.height, 8));
            }
        }
        gpu.download(heat, 16 * cells);
        gpu.finish();
    }

    int extract(LgvkImage image, float* xy, float* descriptors, float* scores) {
        detect(image);
        const auto* map = reinterpret_cast<const float*>(gpu.host());
        std::vector<uint> indices;
        for (uint i = 0; i < cells * 64; ++i)
            if (map[i] > 0) indices.push_back(i);
        if (indices.empty()) return 0;
        if (indices.size() > limit) {
            std::partial_sort(indices.begin(), indices.begin() + limit, indices.end(),
                              [map](uint a, uint b) {
                                  return map[a] == map[b] ? a < b : map[a] > map[b];
                              });
            indices.resize(limit);
        }
        uint count = uint(indices.size());
        for (uint i = 0; i < count; ++i) scores[i] = map[indices[i]];
        const uint pitch = width / 8 * 8;
        const float scaleX = float(width) / image.width, scaleY = float(height) / image.height;
        for (uint i = 0; i < count; ++i) {
            float x = float(indices[i] % pitch), y = float(indices[i] / pitch);
            gpu.host()[i] = {x, y, 0, 0};
            xy[2*i] = (x + 0.5f) / scaleX - 0.5f;
            xy[2*i+1] = (y + 0.5f) / scaleY - 0.5f;
        }
        gpu.begin();
        gpu.upload(0, count);
        ExtractParams p;
        p.src = dense;
        p.dst = activation;
        p.width = width / 8;
        p.height = height / 8;
        gpu.run(Sample, p, count);
        gpu.download(activation, count * 64);
        gpu.finish();
        std::memcpy(descriptors, gpu.host(), count * 256 * sizeof(float));
        return int(count);
    }
};

} // namespace lgvk

struct LgvkExtractor {
    lgvk::Compute gpu;
    // Input/output channels and fused operation, in checkpoint packing order.
    std::array<lgvk::Conv, 12> layers{{
        {1,64,0}, {64,64,1}, {64,64,0}, {64,64,1},
        {64,128,0}, {128,128,1}, {128,128,0}, {128,128,2},
        {128,256,0}, {256,68,3}, {128,256,0}, {256,256,3}
    }};

    explicit LgvkExtractor(const std::filesystem::path& directory) : gpu(directory, lgvk::Model::SuperPoint) {
        uint32_t offset = 0;
        for (auto& layer : layers) {
            layer.offset = offset;
            uint32_t taps = layer.mode == 3 ? 1 : 9;
            offset += (layer.inputs * taps + 1) * layer.outputs / 4;
        }
        auto words = lgvk::readWords(directory / "superpoint.spvk");
        if (words.size() != 4 * offset + 2 || std::memcmp(words.data(), "SPVKFP01", 8))
            throw std::runtime_error("Invalid packed SuperPoint weights");
        gpu.uploadWeights(words.data() + 2, offset * sizeof(lgvk::Vec4));
    }
};

LgvkExtractor* lgvk_create_extractor(const char* directory) {
    try {
        return new LgvkExtractor(lgvk::modelDirectory(directory));
    } catch (const std::exception& e) {
        lgvk::error = e.what();
        return nullptr;
    }
}

const char* lgvk_superpoint_error() { return lgvk::error.c_str(); }
void lgvk_destroy_extractor(LgvkExtractor* extractor) { delete extractor; }
const char* lgvk_extractor_device(const LgvkExtractor* extractor) {
    return extractor ? extractor->gpu.name.c_str() : "";
}

int lgvk_extract(LgvkExtractor* extractor, LgvkImage image, uint32_t resize,
                 uint32_t maxPoints, float* xy, float* descriptors, float* scores) {
    try {
        if (!extractor || !image.pixels || !xy || !descriptors || !scores ||
            !maxPoints || maxPoints > lgvk::maxPoints || !image.width || !image.height ||
            image.width > 65535 || image.height > 65535 || resize > 65535 ||
            (image.channels != 1 && image.channels != 3) || image.row_bytes < image.width * image.channels)
            throw std::invalid_argument("Invalid SuperPoint image, output or keypoint limit");
        uint32_t w = image.width, h = image.height;
        if (resize) {
            double aspect = double(w) / h;
            w = aspect < 1 ? uint32_t(resize * aspect) : resize;
            h = aspect < 1 ? resize : uint32_t(resize / aspect);
        }
        if (w < 8 || h < 8 || uint64_t(w) * h > 32 * 1024 * 1024)
            throw std::invalid_argument("SuperPoint requires at least 8x8 pixels and at most 32 Mi pixels");
        lgvk::Extraction pipeline(extractor->gpu, extractor->layers, w, h, maxPoints);
        return pipeline.extract(image, xy, descriptors, scores);
    } catch (const std::exception& e) {
        lgvk::error = e.what();
        return -1;
    }
}
