#include <lgvk/xfeat.h>
#include "image.h"
#include <iostream>
#include <memory>
#include <stdexcept>

int main() try {
    std::unique_ptr<LgvkXFeat, decltype(&lgvk_destroy_xfeat)> model(
        lgvk_create_xfeat(nullptr, nullptr), lgvk_destroy_xfeat);
    if (!model) throw std::runtime_error(lgvk_xfeat_error());

    constexpr uint32_t limit = 1024;
    std::vector<float> xy(limit * 2), scores(limit), first(limit * 64), second(limit * 64);
    auto extract = [&](LgvkImage image, std::vector<float>& descriptors) {
        int count = lgvk_xfeat_extract(model.get(), image, limit, 0.05f,
                                       xy.data(), descriptors.data(), scores.data());
        if (count < 0) throw std::runtime_error(lgvk_xfeat_error());
        return count;
    };
    int m = extract(Image().view(), first);
    int n = extract(Image(8).view(), second);
    std::vector<LgvkMatch> pairs(limit);
    int count = lgvk_xfeat_match(model.get(), first.data(), m, second.data(), n,
                                 0.82f, pairs.data());
    if (count < 0) throw std::runtime_error(lgvk_xfeat_error());
    std::cout << lgvk_xfeat_device(model.get()) << " | XFeat " << m << " / " << n
              << " points, " << count << " matches\n";
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
