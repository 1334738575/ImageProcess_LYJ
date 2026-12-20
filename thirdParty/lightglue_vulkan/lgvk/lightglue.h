#pragma once

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

// Create one context per thread. Pass a UTF-8 model directory, or NULL to
// use the resources beside the installed package library.
typedef struct LgvkMatcher LgvkMatcher;

typedef struct {
    uint32_t count;
    float width, height;
    const float* keypoints;    // count x 2, pixel coordinates
    const float* descriptors;  // count x 256, contiguous SuperPoint descriptors
} LgvkFeatures;

typedef struct {
    uint32_t max_layers;       // 1..9, use the assignment head of the stopping layer
    float filter_threshold;    // 0.1
    float depth_confidence;    // 0.95, negative disables early exit
    float width_confidence;    // 0.99, negative disables pruning
} LgvkOptions;

// Directory (UTF-8) contains *.spv and superpoint.lgvk. Use one context per thread.
// On failure, create returns NULL or match returns -1. Read lgvk_error on that thread.
LGVK_API LgvkMatcher* lgvk_create(const char* directory);
LGVK_API void lgvk_destroy(LgvkMatcher* matcher);
LGVK_API const char* lgvk_error(void);
LGVK_API const char* lgvk_device(const LgvkMatcher* matcher);

// Allocate min(first.count, second.count) output entries. Returns the match count.
LGVK_API int lgvk_match(LgvkMatcher* matcher, LgvkFeatures first, LgvkFeatures second,
                        LgvkOptions options, LgvkMatch* output, uint32_t* layers_used);

#ifdef __cplusplus
}
#endif
