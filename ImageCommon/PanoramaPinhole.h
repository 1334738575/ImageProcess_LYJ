#pragma once

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <string>
#include <vector>

namespace COMMON_LYJ
{
    // Panorama axes: +X right, +Y down, +Z toward the panorama center.
    // Positive yaw turns right, positive pitch looks up, and positive roll is clockwise.
    struct PanoramaPinholeViewSpec
    {
        double yaw_degrees = 0.0;
        double pitch_degrees = 0.0;
        double roll_degrees = 0.0;
    };

    struct PanoramaPinholeOptions
    {
        int output_width = 1024;
        int output_height = 1024;
        double horizontal_fov_degrees = 90.0;
        int interpolation = cv::INTER_LINEAR;
    };

    struct PanoramaPinholeMap
    {
        cv::Size panorama_size;
        cv::Mat map_x;
        cv::Mat map_y;
        cv::Matx33d K = cv::Matx33d::eye();
        cv::Matx33d R_panorama_from_pinhole = cv::Matx33d::eye();
        PanoramaPinholeViewSpec view;
    };

    struct PanoramaPinholeView
    {
        cv::Mat image;
        cv::Matx33d K = cv::Matx33d::eye();
        cv::Matx33d R_panorama_from_pinhole = cv::Matx33d::eye();
        PanoramaPinholeViewSpec view;
    };

    std::vector<PanoramaPinholeViewSpec> makeHorizontalPanoramaViews(
        int view_count,
        double pitch_degrees = 0.0,
        double yaw_offset_degrees = 0.0,
        double roll_degrees = 0.0);

    std::vector<PanoramaPinholeViewSpec> makeCubemapPanoramaViews();

    cv::Matx33d panoramaFromPinholeRotation(const PanoramaPinholeViewSpec& view);

    bool buildEquirectangularPinholeMap(
        cv::Size panorama_size,
        const PanoramaPinholeOptions& options,
        const PanoramaPinholeViewSpec& view,
        PanoramaPinholeMap& output,
        std::string* error_message = nullptr);

    bool buildEquirectangularPinholeMaps(
        cv::Size panorama_size,
        const PanoramaPinholeOptions& options,
        const std::vector<PanoramaPinholeViewSpec>& views,
        std::vector<PanoramaPinholeMap>& outputs,
        std::string* error_message = nullptr);

    bool remapEquirectangularToPinhole(
        const cv::Mat& panorama,
        const PanoramaPinholeMap& mapping,
        cv::Mat& output,
        int interpolation = cv::INTER_LINEAR,
        std::string* error_message = nullptr);

    bool convertEquirectangularToPinholeViews(
        const cv::Mat& panorama,
        const PanoramaPinholeOptions& options,
        const std::vector<PanoramaPinholeViewSpec>& views,
        std::vector<PanoramaPinholeView>& outputs,
        std::string* error_message = nullptr);

    cv::Vec3d pinholePixelToPanoramaRay(
        const cv::Point2d& pixel,
        const PanoramaPinholeMap& mapping);

    cv::Point2d panoramaRayToEquirectangularPixel(
        const cv::Vec3d& ray,
        cv::Size panorama_size);

    cv::Vec3d equirectangularPixelToPanoramaRay(
        const cv::Point2d& pixel,
        cv::Size panorama_size);
}
