#include <lgvk/aliked.h>
#include "image.h"
#include <iostream>
#include <memory>
#include <stdexcept>

int main() try {
    constexpr uint32_t limit = 1024;
    for (uint32_t dim : {64u, 128u}) {
        std::unique_ptr<LgvkAliked, decltype(&lgvk_destroy_aliked)> model(
            lgvk_create_aliked(nullptr, dim), lgvk_destroy_aliked);
        if (!model) throw std::runtime_error(lgvk_aliked_error());
        std::unique_ptr<LgvkAlikedMatcher, decltype(&lgvk_destroy_aliked_matcher)> matcher(
            lgvk_create_aliked_matcher(nullptr, dim), lgvk_destroy_aliked_matcher);
        if (!matcher) throw std::runtime_error(lgvk_aliked_error());

        std::vector<float> xy(limit * 2), descriptors(limit * dim), scores(limit);
        for (uint32_t frame = 0; frame < 2; ++frame) {
            Image image(8 * frame);
            int n = lgvk_aliked_extract(model.get(), image.view(), limit, 0.2f,
                                        xy.data(), descriptors.data(), scores.data());
            if (n < 0 || lgvk_aliked_set(matcher.get(), frame, descriptors.data(), n) < 0)
                throw std::runtime_error(lgvk_aliked_error());
        }
        std::vector<LgvkMatch> pairs(limit);
        int found = lgvk_aliked_match(matcher.get(), 0, 1, 0.82f, pairs.data(), limit);
        if (found < 0) throw std::runtime_error(lgvk_aliked_error());
        std::cout << lgvk_aliked_device(model.get()) << " | ALIKED "
                  << dim << "D, " << found << " matches\n";
    }
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
