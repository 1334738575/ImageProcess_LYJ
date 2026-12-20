#include <lgvk/superpoint.h>
#include "image.h"
#include <iostream>
#include <memory>
#include <stdexcept>

int main() try {
    std::unique_ptr<LgvkExtractor, decltype(&lgvk_destroy_extractor)> extractor(
        lgvk_create_extractor(nullptr), lgvk_destroy_extractor);
    if (!extractor) throw std::runtime_error(lgvk_superpoint_error());

    Image image;
    constexpr uint32_t limit = 1024;
    std::vector<float> xy(limit * 2), descriptors(limit * 256), scores(limit);
    // Set resize to zero for original pixel coordinates at full resolution.
    int count = lgvk_extract(extractor.get(), image.view(), 0, limit,
                             xy.data(), descriptors.data(), scores.data());
    if (count < 0) throw std::runtime_error(lgvk_superpoint_error());
    std::cout << lgvk_extractor_device(extractor.get()) << " | SuperPoint "
              << count << " points\n";
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
