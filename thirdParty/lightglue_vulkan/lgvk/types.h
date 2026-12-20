#ifndef LGVK_TYPES_H
#define LGVK_TYPES_H

#include <stdint.h>

#if defined(_WIN32) && defined(LGVK_BUILD)
#define LGVK_API __declspec(dllexport)
#elif defined(_WIN32)
#define LGVK_API __declspec(dllimport)
#elif defined(__GNUC__)
#define LGVK_API __attribute__((visibility("default")))
#else
#define LGVK_API
#endif

typedef struct {
    const uint8_t* pixels;     // interleaved RGB or grayscale
    uint32_t width, height, channels, row_bytes;
} LgvkImage;

typedef struct {
    uint32_t first, second;    // original input indices, even after pruning
    float score;
} LgvkMatch;

#endif
