#pragma once

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

// Create one context per thread. Pass a UTF-8 model directory, or NULL to
// use the resources beside the installed package library.
typedef struct LgvkXFeat LgvkXFeat;
typedef struct LgvkMnn64 LgvkMnn64;
LGVK_API const char* lgvk_xfeat_error(void);

// Standalone mutual nearest neighbors. One context per thread. Only xmatch.spv
// and xbest.spv are needed in the UTF-8 directory. Use lgvk_xfeat_error() on failure.
LGVK_API LgvkMnn64* lgvk_create_mnn64(const char* directory);
LGVK_API void lgvk_destroy_mnn64(LgvkMnn64* context);
LGVK_API const char* lgvk_mnn64_device(const LgvkMnn64* context);
// Upload or replace a frame. Supply contiguous, unit-length float32 rows
// [count,64], count <= 8192. The caller may release the data after return.
// An empty frame is valid. Returns 0 on success, -1 on failure.
LGVK_API int lgvk_mnn64_set(LgvkMnn64* context, uint32_t frame,
                            const float* descriptors, uint32_t count);
LGVK_API void lgvk_mnn64_remove(LgvkMnn64* context, uint32_t frame);
// Both frames must be cached. Capacity must be >= min(count0,count1).
// Returns the number of matches or -1. A nonpositive threshold disables filtering.
LGVK_API int lgvk_mnn64_match(LgvkMnn64* context, uint32_t frame0, uint32_t frame1,
                              float min_cossim, LgvkMatch* output, uint32_t capacity);

// Sparse XFeat. Pass NULL for weights to load xfeat.xfvk from directory.
LGVK_API LgvkXFeat* lgvk_create_xfeat(const char* directory, const char* weights);
LGVK_API void lgvk_destroy_xfeat(LgvkXFeat* context);
LGVK_API const char* lgvk_xfeat_device(const LgvkXFeat* context);
// Allocate 2, 64 and 1 floats per requested point. Returns count or -1.
LGVK_API int lgvk_xfeat_extract(LgvkXFeat* context, LgvkImage image, uint32_t max_points,
                               float threshold, float* xy, float* descriptors, float* scores);
// Contiguous [count,64] float descriptors. Allocate min(count0,count1) matches.
LGVK_API int lgvk_xfeat_match(LgvkXFeat* context, const float* first, uint32_t count0,
                             const float* second, uint32_t count1, float min_cossim,
                             LgvkMatch* output);

#ifdef __cplusplus
}
#endif
