#include "lightglue.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <vector>

namespace fs = std::filesystem;
constexpr uint32_t maxPoints = 4096;

// Read through std::filesystem to support Unicode image paths on Windows.
cv::Mat readRgb(const fs::path& path) {
    std::ifstream file(path, std::ios::binary);
    std::vector<uint8_t> bytes(std::istreambuf_iterator<char>(file), {});
    if (bytes.empty()) throw std::runtime_error("Cannot read " + path.u8string());
    cv::Mat bgr = cv::imdecode(bytes, cv::IMREAD_COLOR);
    if (bgr.empty()) throw std::runtime_error("Cannot decode " + path.u8string());
    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    return rgb;
}

#ifdef _WIN32
int wmain(int argc, wchar_t** argv) try {
#else
int main(int argc, char** argv) try {
#endif
    if (argc < 4) {
        std::cerr << "Usage: match_frames <model-directory> <image0> <image1> [image2 ...]\n";
        return 2;
    }
    const auto directory = fs::path(argv[1]).u8string();
    using Matcher = std::unique_ptr<LgvkMnn64, decltype(&lgvk_destroy_mnn64)>;
    Matcher matcher(lgvk_create_mnn64(directory.c_str()), lgvk_destroy_mnn64);
    if (!matcher) throw std::runtime_error(lgvk_error());
    std::cout << "Device: " << lgvk_mnn64_device(matcher.get()) << '\n';

    const auto frames = static_cast<uint32_t>(argc - 2);
    std::vector<std::vector<float>> xy(frames);
    {
        using Extractor = std::unique_ptr<LgvkXFeat, decltype(&lgvk_destroy_xfeat)>;
        Extractor extractor(lgvk_create_xfeat(directory.c_str(), nullptr), lgvk_destroy_xfeat);
        if (!extractor) throw std::runtime_error(lgvk_error());
        std::vector<float> descriptors(maxPoints * 64), scores(maxPoints);
        for (uint32_t id = 0; id < frames; ++id) {
            const cv::Mat rgb = readRgb(argv[id + 2]);
            LgvkImage image{rgb.data, uint32_t(rgb.cols), uint32_t(rgb.rows), 3, uint32_t(rgb.step[0])};
            xy[id].resize(maxPoints * 2);
            const int count = lgvk_xfeat_extract(extractor.get(), image, maxPoints, 0.05f,
                                                 xy[id].data(), descriptors.data(), scores.data());
            if (count < 0) throw std::runtime_error(lgvk_error());
            xy[id].resize(count * 2);
            if (lgvk_mnn64_set(matcher.get(), id, descriptors.data(), count) < 0)
                throw std::runtime_error(lgvk_error());
            std::cout << "Frame " << id << " points " << count << '\n';
        }
    }

    // Replace the nested loops with the project's candidate pairs for a large dataset.
    std::vector<LgvkMatch> matches(maxPoints);
    for (uint32_t i = 0; i < frames; ++i) {
        for (uint32_t j = i + 1; j < frames; ++j) {
            const auto start = std::chrono::steady_clock::now();
            const int count = lgvk_mnn64_match(matcher.get(), i, j, 0.82f, matches.data(), maxPoints);
            if (count < 0) throw std::runtime_error(lgvk_error());
            const std::chrono::duration<double, std::milli> elapsed = std::chrono::steady_clock::now() - start;
            std::cout << "Pair " << i << " " << j << " matches " << count
                      << " time " << elapsed.count() << " ms\n";
            if (count > 0) {
                const auto& match = matches.front();
                const float* a = xy[i].data() + 2 * match.first;
                const float* b = xy[j].data() + 2 * match.second;
                std::cout << "  (" << a[0] << ", " << a[1] << ") -> (" << b[0] << ", "
                          << b[1] << ") cosine " << match.score << '\n';
            }
        }
        lgvk_mnn64_remove(matcher.get(), i);
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
