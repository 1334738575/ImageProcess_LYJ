#pragma once

#if defined(SLAM_LYJ_WITH_VULKAN_ALIKED) && !defined(SLAM_LYJ_USE_EXTERNAL_POSELIB)
#include "PoselibLyj/relative_pose.h"

#include <cstdint>
#include <vector>

namespace SLAM_LYJ_Tex
{
    struct GpuEssentialRansacResult
    {
        bool valid = false;
        poseliblyj::CameraPose pose;
        std::vector<char> inliers;
        std::size_t iterations = 0;
        std::size_t candidates = 0;
    };

    // Batched five-point essential-matrix RANSAC. The CPU samples and solves
    // minimal problems; the GPU scores candidate essential matrices against all
    // matches with the same tangent-Sampson error as the CPU PoseLib path.
    // Returns valid=false on GPU failure so callers can fall back to PoseLib.
    GpuEssentialRansacResult gpuEssentialRansac(
        const poseliblyj::CameraRelativeData& data,
        double max_error,
        const poseliblyj::BundleOptions& bundle,
        std::uint64_t seed = 0,
        bool refine_pose = true);
}
#endif
