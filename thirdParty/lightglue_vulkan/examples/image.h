#pragma once

#include <lgvk/types.h>
#include <random>
#include <vector>

// Replace this test pattern with the application's own RGB or grayscale buffer.
struct Image {
    static constexpr uint32_t width = 640, height = 480;
    std::vector<uint8_t> pixels;

    explicit Image(int shift = 0) : pixels(width * height, 32) {
        std::mt19937 random(42);
        for (int i = 0; i < 200; ++i) {
            int left = 16 + random() % 560 + shift;
            int top = 16 + random() % 400;
            int side = 8 + random() % 48;
            uint8_t value = uint8_t(random() % 256);
            for (int y = top; y < top + side; ++y)
                for (int x = left; x < left + side; ++x)
                    pixels[y * width + x] = value;
        }
    }

    LgvkImage view() const { return {pixels.data(), width, height, 1, width}; }
};
