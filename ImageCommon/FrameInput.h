#pragma once

#include "base/CameraModule.h"
#include "common/CompressedImage.h"
#include <filesystem>
#include <memory>
#include <string>

namespace SLAM_LYJ_Tex
{
    // A preview is optional. A full-resolution JPEG can stay compressed throughout loading.
    bool readFrame(const std::filesystem::path& directory, int id, bool fullSize,
                   COMMON_LYJ::CameraType model, COMMON_LYJ::CompressedImage& image,
                   std::shared_ptr<COMMON_LYJ::CameraModule>& camera,
                   cv::Mat* preview, std::string* error);
}
