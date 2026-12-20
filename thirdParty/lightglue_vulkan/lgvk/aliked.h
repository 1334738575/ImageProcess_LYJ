#pragma once

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

// Create one context per thread. Pass a UTF-8 model directory, or NULL to
// use the resources beside the installed package library.
typedef struct LgvkAliked LgvkAliked;
typedef struct LgvkAlikedMatcher LgvkAlikedMatcher;
LGVK_API const char* lgvk_aliked_error(void);

// RGB or grayscale input. The model selects aliked-t16.avk (64 floats)
// or aliked-n16.avk (128 floats) per descriptor. Coordinates are subpixel.
LGVK_API LgvkAliked* lgvk_create_aliked(const char* directory, uint32_t dimensions);
LGVK_API void lgvk_destroy_aliked(LgvkAliked* context);
LGVK_API const char* lgvk_aliked_device(const LgvkAliked* context);
LGVK_API int lgvk_aliked_extract(LgvkAliked* context, LgvkImage image, uint32_t max_points,
                                float threshold, float* xy, float* descriptors, float* scores);

// Cache normalized descriptors on the GPU for mutual nearest neighbors.
// Use the same dimensions as the extractor. Each frame holds up to 8192
// contiguous rows of 64 or 128 floats. Upload returns 0 or -1.
LGVK_API LgvkAlikedMatcher* lgvk_create_aliked_matcher(const char* directory, uint32_t dimensions);
LGVK_API void lgvk_destroy_aliked_matcher(LgvkAlikedMatcher* matcher);
LGVK_API int lgvk_aliked_set(LgvkAlikedMatcher* matcher, uint32_t frame,
                            const float* descriptors, uint32_t count);
LGVK_API void lgvk_aliked_remove(LgvkAlikedMatcher* matcher, uint32_t frame);
// Allocate at least min(count0, count1) matches. Returns match count or -1.
LGVK_API int lgvk_aliked_match(LgvkAlikedMatcher* matcher, uint32_t frame0, uint32_t frame1,
                              float min_cossim, LgvkMatch* output, uint32_t capacity);

#ifdef __cplusplus
}
#endif
