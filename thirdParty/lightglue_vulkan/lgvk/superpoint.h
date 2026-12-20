#pragma once

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

// Create one context per thread. Pass a UTF-8 model directory, or NULL to
// use the resources beside the installed package library.
typedef struct LgvkExtractor LgvkExtractor;
LGVK_API const char* lgvk_superpoint_error(void);

// Load superpoint.spvk and the extractor shaders once per thread.
LGVK_API LgvkExtractor* lgvk_create_extractor(const char* directory);
LGVK_API void lgvk_destroy_extractor(LgvkExtractor* extractor);
LGVK_API const char* lgvk_extractor_device(const LgvkExtractor* extractor);

// resize is the target long side in pixels, or zero for the original resolution.
// Allocate 2, 256 and 1 floats per requested point respectively. Returns the
// number of points in original image coordinates, or -1 on failure.
LGVK_API int lgvk_extract(LgvkExtractor* extractor, LgvkImage image, uint32_t resize,
                          uint32_t max_points, float* xy, float* descriptors, float* scores);

#ifdef __cplusplus
}
#endif
