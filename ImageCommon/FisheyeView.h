#pragma once

#include "base/CameraModule.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <vector>

namespace COMMON_LYJ
{
    // R_source_from_view maps a ray in a virtual pinhole view into the
    // original fisheye camera coordinate system.
    struct FisheyePinholeView
    {
        cv::Matx33d K = cv::Matx33d::eye();
        cv::Matx33d R_source_from_view = cv::Matx33d::eye();
        cv::Size source_size;
        cv::Size view_size;
    };

    inline bool pinholePixelToFisheyePixel(
        const FisheyePinholeView& view,
        const FisheyeCamera& camera,
        const cv::Point2f& pixel,
        cv::Point2f& source_pixel)
    {
        const double fx = view.K(0, 0); const double fy = view.K(1, 1);
        if (!std::isfinite(fx) || !std::isfinite(fy) || std::abs(fx) < 1e-12 || std::abs(fy) < 1e-12)
            return false;
        const Eigen::Vector3d view_ray(
            (static_cast<double>(pixel.x) - view.K(0, 2)) / fx,
            (static_cast<double>(pixel.y) - view.K(1, 2)) / fy, 1.0);
        const cv::Vec3d source_ray = view.R_source_from_view * cv::Vec3d(view_ray.x(), view_ray.y(), view_ray.z());
        if (!std::isfinite(source_ray[0]) || !std::isfinite(source_ray[1]) || !std::isfinite(source_ray[2]) ||
            std::hypot(std::hypot(source_ray[0], source_ray[1]), source_ray[2]) < 1e-12)
            return false;
        double u = 0.0; double v = 0.0;
        camera.world2Image(Eigen::Vector3d(source_ray[0], source_ray[1], source_ray[2]), u, v);
        if (!std::isfinite(u) || !std::isfinite(v) || u < 0.0 || v < 0.0 ||
            u >= static_cast<double>(camera.wide()) || v >= static_cast<double>(camera.height()))
            return false;
        source_pixel = cv::Point2f(static_cast<float>(u), static_cast<float>(v));
        return true;
    }

    inline bool remapKeypointsToFisheye(
        const std::vector<cv::KeyPoint>& view_keypoints,
        const FisheyePinholeView& view,
        const FisheyeCamera& camera,
        std::vector<cv::KeyPoint>& source_keypoints,
        std::vector<int>& source_indices)
    {
        source_keypoints.clear(); source_indices.clear();
        source_keypoints.reserve(view_keypoints.size()); source_indices.reserve(view_keypoints.size());
        for (std::size_t index = 0; index < view_keypoints.size(); ++index)
        {
            cv::Point2f source_pixel;
            if (!pinholePixelToFisheyePixel(view, camera, view_keypoints[index].pt, source_pixel))
                continue;
            cv::KeyPoint keypoint = view_keypoints[index]; keypoint.pt = source_pixel;
            source_keypoints.push_back(keypoint); source_indices.push_back(static_cast<int>(index));
        }
        return true;
    }

    inline std::vector<cv::DMatch> remapMatchesToFisheye(
        const std::vector<cv::DMatch>& view_matches,
        const std::vector<int>& query_source_indices,
        const std::vector<int>& train_source_indices,
        const std::vector<cv::KeyPoint>& query_source_keypoints,
        const std::vector<cv::KeyPoint>& train_source_keypoints,
        double max_duplicate_distance = 1.5)
    {
        std::vector<cv::DMatch> output;
        std::vector<char> used_train(train_source_keypoints.size(), 0);
        for (const cv::DMatch& match : view_matches)
        {
            if (match.queryIdx < 0 || match.trainIdx < 0 ||
                match.queryIdx >= static_cast<int>(query_source_indices.size()) ||
                match.trainIdx >= static_cast<int>(train_source_indices.size()))
                continue;
            const int q = query_source_indices[static_cast<std::size_t>(match.queryIdx)];
            const int t = train_source_indices[static_cast<std::size_t>(match.trainIdx)];
            if (q < 0 || t < 0 || q >= static_cast<int>(query_source_keypoints.size()) ||
                t >= static_cast<int>(train_source_keypoints.size()) || used_train[static_cast<std::size_t>(t)])
                continue;
            bool duplicate = false;
            for (const cv::DMatch& accepted : output)
            {
                if (accepted.queryIdx == q || accepted.trainIdx == t) { duplicate = true; break; }
            }
            if (duplicate) continue;
            output.emplace_back(q, t, match.imgIdx, match.distance);
            used_train[static_cast<std::size_t>(t)] = 1;
        }
        return output;
    }

    inline bool splitFisheyeToPinhole(
        const cv::Mat& source,
        const FisheyeCamera& camera,
        const FisheyePinholeView& view,
        cv::Mat& output,
        int interpolation = cv::INTER_LINEAR)
    {
        if (source.empty() || source.size() != view.source_size || view.view_size.width <= 0 || view.view_size.height <= 0)
            return false;
        cv::Mat map_x, map_y;
        const std::vector<double>& values = camera.parameters();
        if (values.size() != 8) return false;
        const cv::Vec4d distortion(values[4], values[5], values[6], values[7]);
        const Eigen::Matrix3d eigen_k = camera.getK();
        const cv::Matx33d K(eigen_k(0,0), eigen_k(0,1), eigen_k(0,2),
                            eigen_k(1,0), eigen_k(1,1), eigen_k(1,2),
                            eigen_k(2,0), eigen_k(2,1), eigen_k(2,2));
        cv::fisheye::initUndistortRectifyMap(
            K, distortion,
            view.R_source_from_view.t(), view.K, view.view_size, CV_32FC1, map_x, map_y);
        cv::remap(source, output, map_x, map_y, interpolation, cv::BORDER_CONSTANT);
        return !output.empty();
    }
}
