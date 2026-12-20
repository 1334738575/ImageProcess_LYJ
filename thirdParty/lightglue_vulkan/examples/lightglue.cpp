#include <lgvk/lightglue.h>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

int main() try {
    std::unique_ptr<LgvkMatcher, decltype(&lgvk_destroy)> matcher(
        lgvk_create(nullptr), lgvk_destroy);
    if (!matcher) throw std::runtime_error(lgvk_error());

    // Synthetic identity pair for testing the matcher in isolation.
    // Use two frames of SuperPoint xy and 256-float descriptors in an application.
    constexpr uint32_t count = 128;
    std::vector<float> xy(2 * count), descriptors(256 * count);
    for (uint32_t i = 0; i < count; ++i) {
        xy[2 * i] = 20 + 36 * (i % 16);
        xy[2 * i + 1] = 24 + 56 * (i / 16);
        descriptors[256 * i + i] = 1;
    }
    LgvkFeatures features{count, 640, 480, xy.data(), descriptors.data()};
    std::vector<LgvkMatch> pairs(count);
    uint32_t layers = 0;
    int found = lgvk_match(matcher.get(), features, features, {9, 0.1f, 0.95f, 0.99f},
                           pairs.data(), &layers);
    if (found < 0) throw std::runtime_error(lgvk_error());
    std::cout << lgvk_device(matcher.get()) << " | LightGlue " << found
              << " matches, " << layers << " layers\n";
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
