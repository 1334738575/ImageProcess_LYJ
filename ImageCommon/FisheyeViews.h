#pragma once

#include "dataTex.h"
#include <filesystem>

namespace SLAM_LYJ_Tex
{
    bool writeUndistortedViews(const std::filesystem::path& output,
                               const MultiFrameDataTex& frame, const std::string& camera_name);
    bool writeSubimageMatches(const std::filesystem::path& output,
                              const MultiFrameDataTex& frame_a, const MultiFrameDataTex& frame_b,
                              const std::string& camera_name);
}
