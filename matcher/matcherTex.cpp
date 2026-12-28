#include "matcherTex.h"
#include <opencv2/calib3d.hpp>
#include <opencv2/flann.hpp>
#include <algorithm>
#include <atomic>
#include <array>
#include <cmath>
#include <cstdlib>
#include <chrono>
#include <iostream>
#include <limits>
#include <string>
#if defined(SLAM_LYJ_WITH_CUDA_ORB_MATCHER) || defined(SLAM_LYJ_WITH_CUDA_SIFT_MATCHER)
#include <CUDAInclude.h>
#include <cuda_runtime_api.h>
#endif
#ifdef SLAM_LYJ_WITH_VULKAN_ORB_MATCHER
#include <VulkanInclude.h>
#endif
#ifdef SLAM_LYJ_USE_EXTERNAL_POSELIB
#include <PoseLib/robust.h>
#include <PoseLib/misc/camera_models.h>
#include <PoseLib/misc/decompositions.h>
#else
#include "PoselibLyj/homography.h"
#include "PoselibLyj/relative_pose.h"
#if defined(SLAM_LYJ_WITH_VULKAN_ALIKED)
#include "GpuEssentialRansac.h"
#endif
#endif

using namespace SLAM_LYJ_Abstract;
#ifdef SLAM_LYJ_USE_EXTERNAL_POSELIB
namespace SLAM_LYJ_Tex { namespace pose_backend = poselib; }
#else
namespace SLAM_LYJ_Tex { namespace pose_backend = poseliblyj; }
#endif
#ifdef SLAM_LYJ_WITH_CUDA_ORB_MATCHER
namespace
{
    struct CudaOrbMatcherContext
    {
        CudaOrbMatcherContext()
            : handle(CUDA_LYJ::initMatcher())
        {
        }

        ~CudaOrbMatcherContext()
        {
            if (handle != nullptr) {
                CUDA_LYJ::releaseMatcher(handle);
            }
        }

        CUDA_LYJ::ORBMatcherCache cache;
        CUDA_LYJ::MatchHanlde handle = nullptr;
    };
}
#endif
#ifdef SLAM_LYJ_WITH_CUDA_SIFT_MATCHER
namespace
{
    struct CudaSiftMatcherContext
    {
        CudaSiftMatcherContext()
            : handle(CUDA_LYJ::initSIFTMatcher())
        {
        }

        ~CudaSiftMatcherContext()
        {
            if (handle != nullptr) {
                CUDA_LYJ::releaseSIFTMatcher(handle);
            }
        }

        CUDA_LYJ::SIFTMatcherCache cache;
        CUDA_LYJ::SIFTMatchHandle handle = nullptr;
    };
}
#endif
#ifdef SLAM_LYJ_WITH_VULKAN_ORB_MATCHER
namespace
{
    struct VulkanOrbMatcherContext
    {
        VulkanOrbMatcherContext()
            : handle(LYJ_VK::initMatcherVK())
        {
        }

        ~VulkanOrbMatcherContext()
        {
            if (handle != nullptr) {
                LYJ_VK::releaseMatcherVK(handle);
            }
        }

        LYJ_VK::ORBMatcherCacheVK cache;
        LYJ_VK::MatchVKHandle handle = nullptr;
    };
}
#endif

#if defined(SLAM_LYJ_WITH_CUDA_ORB_MATCHER) || defined(SLAM_LYJ_WITH_CUDA_SIFT_MATCHER) || defined(SLAM_LYJ_WITH_VULKAN_ORB_MATCHER)
namespace
{
    int storeDescriptorMatches(
        const cv::Mat& descriptors_i,
        const cv::Mat& descriptors_j,
        const std::vector<short>& forward,
        int norm_type,
        std::vector<cv::DMatch>& matches)
    {
        matches.reserve(static_cast<size_t>(
            std::min(descriptors_i.rows, descriptors_j.rows)));
        for (int query_index = 0; query_index < static_cast<int>(forward.size()); ++query_index) {
            const int train_index = forward[static_cast<size_t>(query_index)];
            if (train_index < 0 || train_index >= descriptors_j.rows) {
                continue;
            }
            const float distance = static_cast<float>(cv::norm(
                descriptors_i.row(query_index), descriptors_j.row(train_index),
                norm_type));
            matches.emplace_back(query_index, train_index, distance);
        }
        return static_cast<int>(matches.size());
    }
}
#endif

namespace SLAM_LYJ_Tex
{
    template <typename T>
    static T clampValue(const T& value, const T& lower, const T& upper) {
        return std::max(lower, std::min(value, upper));
    }

    MatcherTex::MatcherTex()
    {
        matcher_ = cv::BFMatcher::create(cv::NORM_L2, false);
    }
    MatcherTex::~MatcherTex()
    {}

    static cv::Point2d projectPoint(const cv::Matx33d& K, const CameraPose& pose, const cv::Point3d& point) {
        const cv::Vec3d X(point.x, point.y, point.z);
        const cv::Vec3d x_cam = pose.R * X + pose.t;
        const cv::Vec3d x_img = K * x_cam;
        return cv::Point2d(x_img[0] / x_img[2], x_img[1] / x_img[2]);
    }

    static cv::Point3d cameraCenter(const CameraPose& pose) {
        const cv::Matx33d Rt = pose.R.t();
        const cv::Vec3d center = -(Rt * pose.t);
        return cv::Point3d(center[0], center[1], center[2]);
    }

    static double triangulationParallaxCosine(const CameraPose& pose_a,
        const CameraPose& pose_b,
        const cv::Point3d& point) {
        const cv::Point3d center_a = cameraCenter(pose_a);
        const cv::Point3d center_b = cameraCenter(pose_b);
        const cv::Vec3d ray_a(point.x - center_a.x, point.y - center_a.y, point.z - center_a.z);
        const cv::Vec3d ray_b(point.x - center_b.x, point.y - center_b.y, point.z - center_b.z);
        const double denom = cv::norm(ray_a) * cv::norm(ray_b);
        if (denom < 1e-9) {
            return 1.0;
        }
        return ray_a.dot(ray_b) / denom;
    }

    static cv::Point3d homogeneousToPoint3d(const cv::Vec4d& X) {
        if (std::abs(X[3]) < 1e-12) {
            return cv::Point3d(std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN());
        }
        return cv::Point3d(X[0] / X[3], X[1] / X[3], X[2] / X[3]);
    }

    static cv::Matx34d makeProjectionMatrix(const cv::Matx33d& K, const CameraPose& pose) {
        const cv::Matx34d extrinsic(
            pose.R(0, 0), pose.R(0, 1), pose.R(0, 2), pose.t(0),
            pose.R(1, 0), pose.R(1, 1), pose.R(1, 2), pose.t(1),
            pose.R(2, 0), pose.R(2, 1), pose.R(2, 2), pose.t(2));
        return K * extrinsic;
    }

    static COMMON_LYJ::Pose3D cameraPoseToPose3D(const CameraPose& pose) {
        Eigen::Matrix3d R;
        R << pose.R(0, 0), pose.R(0, 1), pose.R(0, 2),
            pose.R(1, 0), pose.R(1, 1), pose.R(1, 2),
            pose.R(2, 0), pose.R(2, 1), pose.R(2, 2);
        return COMMON_LYJ::Pose3D(R, Eigen::Vector3d(pose.t[0], pose.t[1], pose.t[2]));
    }

    double MatcherTex::relativeRotationErrorDegrees(
        const COMMON_LYJ::Pose3D& prior1, const COMMON_LYJ::Pose3D& prior2,
        const CameraPose& relative_pose)
    {
        const Eigen::Matrix3d expected = prior2.getR() * prior1.getR().transpose();
        const Eigen::Matrix3d delta = expected.transpose() * cameraPoseToPose3D(relative_pose).getR();
        return Eigen::AngleAxisd(delta).angle() * 180.0 / CV_PI;
    }

    bool MatcherTex::isRelativeRotationConsistent(
        const COMMON_LYJ::Pose3D& prior1, const COMMON_LYJ::Pose3D& prior2,
        const CameraPose& relative_pose, double max_angle_deg)
    {
        const double error = relativeRotationErrorDegrees(prior1, prior2, relative_pose);
        return std::isfinite(error) && error <= max_angle_deg;
    }

    static cv::Matx33d cameraMatrix(const COMMON_LYJ::CameraModule& cam) {
        return cv::Matx33d(
			cam.fx(), 0.0, cam.cx(),
			0.0, cam.fy(), cam.cy(),
            0.0, 0.0, 1.0);
    }

#ifdef SLAM_LYJ_USE_EXTERNAL_POSELIB
    static pose_backend::Camera makePoseLibCamera(const COMMON_LYJ::CameraModule& cam) {
        // Keep the synchronized legacy path in pixel coordinates. PoseLib then
        // performs the camera-specific unprojection internally.
        if (cam.getType() == COMMON_LYJ::FISHEYE && cam.parameters().size() >= 8) {
            return pose_backend::Camera(
                "OPENCV_FISHEYE",
                std::vector<double>(cam.parameters().begin(), cam.parameters().begin() + 8),
                cam.wide(), cam.height());
        }
        return pose_backend::Camera(
            "PINHOLE",
            { cam.fx(), cam.fy(), cam.cx(), cam.cy() },
            cam.wide(), cam.height());
    }
#endif

    static std::vector<cv::Point2d> normalizeImagePoints(
        const std::vector<cv::Point2f>& points,
		const COMMON_LYJ::CameraModule& cam) {
        std::vector<cv::Point2d> normalized;
        normalized.reserve(points.size());
        for (const cv::Point2f& p : points) {
			Eigen::Vector3d ray;
			cam.image2Ray(static_cast<double>(p.x), static_cast<double>(p.y), ray);
			if (std::abs(ray.z()) > 1e-12)
				normalized.emplace_back(ray.x() / ray.z(), ray.y() / ray.z());
			else
				normalized.emplace_back(0.0, 0.0);
        }
        return normalized;
    }

#ifndef SLAM_LYJ_USE_EXTERNAL_POSELIB
    static bool makeCameraRelativeData(
        const std::vector<cv::Point2d>& points1,
        const std::vector<cv::Point2d>& points2,
        const COMMON_LYJ::CameraModule& cam1,
        const COMMON_LYJ::CameraModule& cam2,
        pose_backend::CameraRelativeData* data) {
        if (data == nullptr || points1.size() != points2.size()) return false;
        data->rays1.resize(points1.size());
        data->rays2.resize(points2.size());
        data->jacobians1.resize(points1.size());
        data->jacobians2.resize(points2.size());
        const double h = 1e-6;
        const auto fill = [h](const std::vector<cv::Point2d>& points,
                              const COMMON_LYJ::CameraModule& cam,
                              std::vector<Eigen::Vector3d>* rays,
                              std::vector<Eigen::Matrix<double, 3, 2>>* jacobians) {
            for (size_t i = 0; i < points.size(); ++i) {
                const double u = points[i].x;
                const double v = points[i].y;
                cam.image2Ray(u, v, (*rays)[i]);
                Eigen::Vector3d plus_u, minus_u, plus_v, minus_v;
                cam.image2Ray(u + h, v, plus_u);
                cam.image2Ray(u - h, v, minus_u);
                cam.image2Ray(u, v + h, plus_v);
                cam.image2Ray(u, v - h, minus_v);
                (*jacobians)[i].col(0) = (plus_u - minus_u) / (2.0 * h);
                (*jacobians)[i].col(1) = (plus_v - minus_v) / (2.0 * h);
                if (!(*rays)[i].allFinite() || !(*jacobians)[i].allFinite() ||
                    (*rays)[i].norm() < 1e-12) return false;
                (*rays)[i].normalize();
            }
            return true;
        };
        return fill(points1, cam1, &data->rays1, &data->jacobians1) &&
               fill(points2, cam2, &data->rays2, &data->jacobians2);
    }
#endif

    static bool estimateEssentialPosePoselibLyj(
        const std::vector<cv::Point2d>& pts1,
        const std::vector<cv::Point2d>& pts2,
        const COMMON_LYJ::CameraModule& cam1,
        const COMMON_LYJ::CameraModule& cam2,
        double error_threshold,
        int min_inliers,
        bool spherical_rays,
        CameraPose& essential_camera_pose,
        cv::Mat& essential_mask,
        int& essential_inlier_count,
        bool allow_gpu = true,
        bool* used_gpu = nullptr,
        bool refine_pose = true) {
        if (used_gpu) *used_gpu = false;
        if (pts1.size() < 5 || pts1.size() != pts2.size()) {
            return false;
        }

        std::vector<pose_backend::Point2D> x1;
        std::vector<pose_backend::Point2D> x2;
        x1.reserve(pts1.size());
        x2.reserve(pts2.size());
        for (size_t i = 0; i < pts1.size(); ++i) {
            x1.emplace_back(pts1[i].x, pts1[i].y);
            x2.emplace_back(pts2[i].x, pts2[i].y);
        }

        pose_backend::RelativePoseOptions options;
        options.max_error = error_threshold;
#ifdef SLAM_LYJ_USE_EXTERNAL_POSELIB
        options.ransac.max_iterations = 1000;
#else
        options.ransac.max_iterations = 1000;
        options.bundle.max_iterations = 25;
#endif

        pose_backend::CameraPose pose;
        std::vector<char> inliers;
        pose_backend::RansacStats stats;
        try {
#ifdef SLAM_LYJ_USE_EXTERNAL_POSELIB
            // PoseLib supports OPENCV_FISHEYE directly. Keep measurements in
            // pixel coordinates so rear-hemisphere rays are not folded by x/z.
            const pose_backend::Camera camera1 = makePoseLibCamera(cam1);
            const pose_backend::Camera camera2 = makePoseLibCamera(cam2);
            stats = pose_backend::estimate_relative_pose(
                x1, x2, camera1, camera2, options, &pose, &inliers);
#else
            if (spherical_rays) {
                pose_backend::CameraRelativeData camera_data;
                if (!makeCameraRelativeData(pts1, pts2, cam1, cam2, &camera_data))
                    return false;
#if defined(SLAM_LYJ_WITH_VULKAN_ALIKED)
                static const bool gpu_ransac_enabled = []() {
                    const char* value = std::getenv("FASTSFM_GPU_RANSAC");
                    return value == nullptr || std::string(value) != "0";
                }();
                bool gpu_done = false;
                if (gpu_ransac_enabled && allow_gpu)
                {
                    GpuEssentialRansacResult gpu_result = gpuEssentialRansac(
                        camera_data, error_threshold, options.bundle, 0, refine_pose);
                    if (gpu_result.valid)
                    {
                        const std::size_t gpu_inliers = static_cast<std::size_t>(
                            std::count(gpu_result.inliers.begin(), gpu_result.inliers.end(),
                                       static_cast<char>(1)));
                        if (gpu_result.inliers.size() == pts1.size() &&
                            static_cast<int>(gpu_inliers) >= min_inliers)
                        {
                            pose = gpu_result.pose;
                            inliers = std::move(gpu_result.inliers);
                            stats.num_inliers = gpu_inliers;
                            stats.inlier_ratio = inliers.empty()
                                ? 0.0 : static_cast<double>(stats.num_inliers) / static_cast<double>(inliers.size());
                            stats.iterations = gpu_result.iterations;
                            gpu_done = true;
                            if (used_gpu) *used_gpu = true;
                        }
                    }
                }
                if (!gpu_done)
#endif
                {
                    stats = pose_backend::ransac_relpose_camera(
                        x1, x2, camera_data, options, &pose, &inliers);
                }
            }
            else {
                stats = pose_backend::ransac_relpose(x1, x2, options, &pose, &inliers);
            }
#endif
        }
        catch (const std::exception&) {
            return false;
        }
        essential_inlier_count = static_cast<int>(stats.num_inliers);
        if (essential_inlier_count < min_inliers || inliers.size() != pts1.size()) {
            return false;
        }

        essential_mask = cv::Mat::zeros(static_cast<int>(inliers.size()), 1, CV_8U);
        int counted = 0;
        for (int i = 0; i < static_cast<int>(inliers.size()); ++i) {
            if (inliers[static_cast<size_t>(i)] != 0) {
                essential_mask.at<uchar>(i, 0) = 1;
                ++counted;
            }
        }
        essential_inlier_count = counted;
        if (essential_inlier_count < min_inliers) {
            return false;
        }

        const Eigen::Matrix3d R = pose.R();
        essential_camera_pose.valid = true;
        essential_camera_pose.R = cv::Matx33d(
            R(0, 0), R(0, 1), R(0, 2),
            R(1, 0), R(1, 1), R(1, 2),
            R(2, 0), R(2, 1), R(2, 2));
        essential_camera_pose.t = cv::Vec3d(pose.t(0), pose.t(1), pose.t(2));
        const double t_norm = cv::norm(essential_camera_pose.t);
        if (t_norm > 1e-12) {
            essential_camera_pose.t *= 1.0 / t_norm;
        }
        return true;
    }

    static bool estimateHomographyPoselibLyj(
        const std::vector<cv::Point2f>& pts1,
        const std::vector<cv::Point2f>& pts2,
        double threshold,
        int min_inliers,
        cv::Matx33d& homography,
        cv::Mat& homography_mask,
        int& homography_inlier_count) {
        if (pts1.size() < 4 || pts1.size() != pts2.size()) {
            return false;
        }

        std::vector<pose_backend::Point2D> x1;
        std::vector<pose_backend::Point2D> x2;
        x1.reserve(pts1.size());
        x2.reserve(pts2.size());
        for (size_t i = 0; i < pts1.size(); ++i) {
            x1.emplace_back(pts1[i].x, pts1[i].y);
            x2.emplace_back(pts2[i].x, pts2[i].y);
        }

        pose_backend::HomographyOptions options;
        options.max_error = threshold;
#ifdef SLAM_LYJ_USE_EXTERNAL_POSELIB
        options.ransac.max_iterations = 1000;
#else
        options.ransac.max_iterations = 1000;
        options.bundle.loss_scale = threshold;
        options.bundle.max_iterations = 25;
#endif

        Eigen::Matrix3d estimated;
        std::vector<char> inliers;
        pose_backend::RansacStats stats;
        try {
            stats = pose_backend::estimate_homography(
                x1, x2, options, &estimated, &inliers);
        }
        catch (const std::exception&) {
            return false;
        }
        if (!estimated.allFinite() || inliers.size() != pts1.size() ||
            static_cast<int>(stats.num_inliers) < min_inliers) {
            return false;
        }

        homography_mask = cv::Mat::zeros(static_cast<int>(inliers.size()), 1, CV_8U);
        homography_inlier_count = 0;
        for (int i = 0; i < static_cast<int>(inliers.size()); ++i) {
            if (inliers[static_cast<size_t>(i)] != 0) {
                homography_mask.at<uchar>(i, 0) = 1;
                ++homography_inlier_count;
            }
        }
        if (homography_inlier_count < min_inliers) {
            return false;
        }

        homography = cv::Matx33d(
            estimated(0, 0), estimated(0, 1), estimated(0, 2),
            estimated(1, 0), estimated(1, 1), estimated(1, 2),
            estimated(2, 0), estimated(2, 1), estimated(2, 2));
        return true;
    }

    static double homographyTransferError(const cv::Matx33d& H,
        const cv::Point2d& p1,
        const cv::Point2d& p2) {
        const cv::Vec3d x1(p1.x, p1.y, 1.0);
        const cv::Vec3d hx = H * x1;
        if (std::abs(hx[2]) < 1e-12 ||
            !std::isfinite(hx[0]) ||
            !std::isfinite(hx[1]) ||
            !std::isfinite(hx[2])) {
            return std::numeric_limits<double>::infinity();
        }
        const cv::Point2d projected(hx[0] / hx[2], hx[1] / hx[2]);
        const cv::Point2d diff = projected - p2;
        return diff.x * diff.x + diff.y * diff.y;
    }

    static bool chooseHomographyMotion(const cv::Matx33d& H_norm,
        const std::vector<cv::Point2d>& norm_pts1,
        const std::vector<cv::Point2d>& norm_pts2,
        const std::vector<uchar>& inlier_mask,
        CameraPose& relative_pose,
        std::array<double, 4>& plane) {
 #ifdef SLAM_LYJ_USE_EXTERNAL_POSELIB
        Eigen::Matrix3d H;
        H << H_norm(0, 0), H_norm(0, 1), H_norm(0, 2),
            H_norm(1, 0), H_norm(1, 1), H_norm(1, 2),
            H_norm(2, 0), H_norm(2, 1), H_norm(2, 2);
        std::vector<pose_backend::CameraPose> poses;
        std::vector<Eigen::Vector3d> normals;
        try {
            pose_backend::motion_from_homography(H, &poses, &normals);
        }
        catch (const std::exception&) {
            return false;
        }
        if (poses.empty() || poses.size() != normals.size()) {
            return false;
        }

        int best_positive = -1;
        double best_error = std::numeric_limits<double>::infinity();
        int best_index = -1;
        for (int i = 0; i < static_cast<int>(poses.size()); ++i) {
            CameraPose candidate;
            candidate.valid = true;
            const Eigen::Matrix3d R = poses[static_cast<size_t>(i)].R();
            candidate.R = cv::Matx33d(
                R(0, 0), R(0, 1), R(0, 2),
                R(1, 0), R(1, 1), R(1, 2),
                R(2, 0), R(2, 1), R(2, 2));
            candidate.t = cv::Vec3d(
                poses[static_cast<size_t>(i)].t(0),
                poses[static_cast<size_t>(i)].t(1),
                poses[static_cast<size_t>(i)].t(2));

            const COMMON_LYJ::Pose3D T21 = cameraPoseToPose3D(candidate);
            int positive_count = 0;
            double total_error = 0.0;
            int scored_count = 0;
            for (int k = 0; k < static_cast<int>(norm_pts1.size()) &&
                k < static_cast<int>(inlier_mask.size()); ++k) {
                if (inlier_mask[static_cast<size_t>(k)] == 0) {
                    continue;
                }
                const Eigen::Vector3d ray1(norm_pts1[static_cast<size_t>(k)].x,
                    norm_pts1[static_cast<size_t>(k)].y, 1.0);
                const Eigen::Vector3d ray2(norm_pts2[static_cast<size_t>(k)].x,
                    norm_pts2[static_cast<size_t>(k)].y, 1.0);
                const Eigen::Vector3d x1 = ray1.normalized();
                const Eigen::Vector3d x2 = ray2.normalized();
                Eigen::Matrix<double, 3, 2> A;
                A.col(0) = T21.getR() * x1;
                A.col(1) = -x2;
                const Eigen::Vector2d lambdas = A.colPivHouseholderQr().solve(-T21.gett());
                if (lambdas.allFinite() && lambdas(0) > 1e-6 && lambdas(1) > 1e-6) {
                    ++positive_count;
                }
                total_error += homographyTransferError(H_norm,
                    norm_pts1[static_cast<size_t>(k)], norm_pts2[static_cast<size_t>(k)]);
                ++scored_count;
            }
            if (scored_count == 0) {
                continue;
            }
            const double mean_error = total_error / static_cast<double>(scored_count);
            if (positive_count > best_positive ||
                (positive_count == best_positive && mean_error < best_error)) {
                best_positive = positive_count;
                best_error = mean_error;
                best_index = i;
            }
        }
        if (best_index < 0) {
            return false;
        }
        const Eigen::Matrix3d best_R = poses[static_cast<size_t>(best_index)].R();
        relative_pose.valid = true;
        relative_pose.R = cv::Matx33d(
            best_R(0, 0), best_R(0, 1), best_R(0, 2),
            best_R(1, 0), best_R(1, 1), best_R(1, 2),
            best_R(2, 0), best_R(2, 1), best_R(2, 2));
        relative_pose.t = cv::Vec3d(
            poses[static_cast<size_t>(best_index)].t(0),
            poses[static_cast<size_t>(best_index)].t(1),
            poses[static_cast<size_t>(best_index)].t(2));
        Eigen::Vector3d normal = normals[static_cast<size_t>(best_index)];
        const double normal_norm = normal.norm();
        if (!normal.allFinite() || normal_norm < 1e-12) {
            return false;
        }
        normal /= normal_norm;
        plane = { normal(0), normal(1), normal(2), -1.0 };
        return true;
#else
        cv::Mat H = cv::Mat(H_norm);
        cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
        std::vector<cv::Mat> rotations;
        std::vector<cv::Mat> translations;
        std::vector<cv::Mat> normals;
        const int solution_count = cv::decomposeHomographyMat(H, K, rotations, translations, normals);
        if (solution_count <= 0) {
            return false;
        }

        int best_positive = -1;
        double best_error = std::numeric_limits<double>::infinity();
        int best_index = -1;
        for (int i = 0; i < solution_count; ++i) {
            CameraPose candidate;
            candidate.valid = true;
            const cv::Mat& R = rotations[static_cast<size_t>(i)];
            const cv::Mat& t = translations[static_cast<size_t>(i)];
            candidate.R = cv::Matx33d(
                R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
                R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
                R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2));
            candidate.t = cv::Vec3d(t.at<double>(0), t.at<double>(1), t.at<double>(2));

            const COMMON_LYJ::Pose3D T21 = cameraPoseToPose3D(candidate);
            int positive_count = 0;
            double total_error = 0.0;
            int scored_count = 0;
            for (int k = 0; k < static_cast<int>(norm_pts1.size()) && k < static_cast<int>(inlier_mask.size()); ++k) {
                if (inlier_mask[static_cast<size_t>(k)] == 0) {
                    continue;
                }
                const Eigen::Vector3d ray1(norm_pts1[static_cast<size_t>(k)].x, norm_pts1[static_cast<size_t>(k)].y, 1.0);
                const Eigen::Vector3d ray2(norm_pts2[static_cast<size_t>(k)].x, norm_pts2[static_cast<size_t>(k)].y, 1.0);
                const Eigen::Vector3d x1 = ray1.normalized();
                const Eigen::Vector3d x2 = ray2.normalized();
                Eigen::Matrix<double, 3, 2> A;
                A.col(0) = T21.getR() * x1;
                A.col(1) = -x2;
                const Eigen::Vector3d b = -T21.gett();
                const Eigen::Vector2d lambdas = A.colPivHouseholderQr().solve(b);
                if (lambdas.allFinite() && lambdas(0) > 1e-6 && lambdas(1) > 1e-6) {
                    ++positive_count;
                }
                total_error += homographyTransferError(H_norm, norm_pts1[static_cast<size_t>(k)], norm_pts2[static_cast<size_t>(k)]);
                ++scored_count;
            }
            if (scored_count == 0) {
                continue;
            }
            const double mean_error = total_error / static_cast<double>(scored_count);
            if (positive_count > best_positive ||
                (positive_count == best_positive && mean_error < best_error)) {
                best_positive = positive_count;
                best_error = mean_error;
                best_index = i;
            }
        }
        if (best_index < 0) {
            return false;
        }

        const cv::Mat& best_R = rotations[static_cast<size_t>(best_index)];
        const cv::Mat& best_t = translations[static_cast<size_t>(best_index)];
        relative_pose.valid = true;
        relative_pose.R = cv::Matx33d(
            best_R.at<double>(0, 0), best_R.at<double>(0, 1), best_R.at<double>(0, 2),
            best_R.at<double>(1, 0), best_R.at<double>(1, 1), best_R.at<double>(1, 2),
            best_R.at<double>(2, 0), best_R.at<double>(2, 1), best_R.at<double>(2, 2));
        relative_pose.t = cv::Vec3d(best_t.at<double>(0), best_t.at<double>(1), best_t.at<double>(2));

        const cv::Mat& normal_mat = normals[static_cast<size_t>(best_index)];
        cv::Vec3d normal(normal_mat.at<double>(0), normal_mat.at<double>(1), normal_mat.at<double>(2));
        const double normal_norm = cv::norm(normal);
        if (normal_norm < 1e-12) {
            return false;
        }
        normal *= 1.0 / normal_norm;
        plane = { normal[0], normal[1], normal[2], -1.0 };
        return true;
#endif
    }

    int MatcherTex::matchTex(FrameDataTexAbr* _frame1, FrameDataTexAbr* _frame2, MatchDataTexAbr* _result)
    {
        if (!matcher_ || !_frame1 || !_frame2 || !_result)
            return 0;
        FrameDataTex* frame1 = static_cast<FrameDataTex*>(_frame1);
        FrameDataTex* frame2 = static_cast<FrameDataTex*>(_frame2);
        MatchDataTex* result = static_cast<MatchDataTex*>(_result);
        MatchDataAbr::twoUint32toUint64(frame1->id, frame2->id, result->id);
        const auto* multi_frame1 = dynamic_cast<const MultiFrameDataTex*>(frame1);
        const auto* multi_frame2 = dynamic_cast<const MultiFrameDataTex*>(frame2);
        if (multi_frame1 != nullptr && multi_frame2 != nullptr &&
            multi_frame1->frameId == multi_frame2->frameId)
        {
            result->orbMatches.clear();
            result->orbMatchInliers.clear();
            result->orbMatchInlierCount = 0;
            return 0;
        }
        const auto& id1 = frame1->id;
        const auto& id2 = frame2->id;
        const cv::Mat& descs1 = frame1->orbDescriptors;
        const cv::Mat& descs2 = frame2->orbDescriptors;
        auto& matches = result->orbMatches;
        matches.clear();

        MatchDataAbr::twoUint32toUint64(id1, id2, result->id);
        if (descs1.empty() || descs2.empty()) {
            return 0;
        }
        const bool sift_descriptors =
            descs1.type() == CV_32F && descs2.type() == CV_32F &&
            descs1.cols == 128 && descs2.cols == 128;
        const bool orb_descriptors =
            descs1.type() == CV_8U && descs2.type() == CV_8U &&
            descs1.cols == 32 && descs2.cols == 32;
        if (!sift_descriptors && !orb_descriptors) {
            return 0;
        }

        cv::Mat descriptors_i = descs1;
        cv::Mat descriptors_j = descs2;
        if (!descriptors_i.isContinuous()) {
            descriptors_i = descriptors_i.clone();
        }
        if (!descriptors_j.isContinuous()) {
            descriptors_j = descriptors_j.clone();
        }

#ifdef SLAM_LYJ_WITH_SIFTGPU
        if (sift_descriptors && descriptors_i.rows >= 2 && descriptors_j.rows >= 2) {
            if (!sift_gpu_matcher_attempted_) {
                sift_gpu_matcher_attempted_ = true;
                sift_gpu_matcher_.reset(CreateNewSiftMatchGPU(8192));
                if (sift_gpu_matcher_) {
                    try {
                        sift_gpu_matcher_ready_ = sift_gpu_matcher_->CreateContextGL() != 0;
                    }
                    catch (...) {
                        sift_gpu_matcher_ready_ = false;
                    }
                }
                if (!sift_gpu_matcher_ready_) {
                    std::cerr << "[SiftGPU matcher] context initialization failed; "
                              << "falling back to OpenCV BFMatcher.\n";
                }
            }
        }
        if (sift_descriptors && sift_gpu_matcher_ready_ && sift_gpu_matcher_ &&
            descriptors_i.rows >= 2 && descriptors_j.rows >= 2) {
            // SiftMatchGPU accepts normalized 128-D float descriptors and
            // performs the distance, ratio, and mutual-best tests on the GPU.
            const int descriptor_count_i = std::min(descriptors_i.rows, 8192);
            const int descriptor_count_j = std::min(descriptors_j.rows, 8192);
            sift_gpu_matcher_->SetDescriptors(
                0, descriptor_count_i, descriptors_i.ptr<float>());
            sift_gpu_matcher_->SetDescriptors(
                1, descriptor_count_j, descriptors_j.ptr<float>());

            const int max_match = std::min(descriptor_count_i, descriptor_count_j);
            std::vector<int> match_buffer(static_cast<size_t>(max_match) * 2, 0);
            const int match_count = sift_gpu_matcher_->GetSiftMatch(
                max_match,
                reinterpret_cast<int (*)[2]>(match_buffer.data()),
                0.7F, 0.8F, 1);
            if (match_count <= 0) {
                return 0;
            }

            matches.reserve(static_cast<size_t>(match_count));
            for (int match_index = 0; match_index < match_count; ++match_index) {
                const int query_index = match_buffer[static_cast<size_t>(2 * match_index)];
                const int train_index = match_buffer[static_cast<size_t>(2 * match_index + 1)];
                if (query_index < 0 || query_index >= descriptor_count_i ||
                    train_index < 0 || train_index >= descriptor_count_j) {
                    continue;
                }
                const cv::Mat descriptor_i = descriptors_i.row(query_index);
                const cv::Mat descriptor_j = descriptors_j.row(train_index);
                const double norm_i = cv::norm(descriptor_i, cv::NORM_L2);
                const double norm_j = cv::norm(descriptor_j, cv::NORM_L2);
                const double denominator = norm_i * norm_j;
                const double cosine = denominator > 1e-12
                    ? descriptor_i.dot(descriptor_j) / denominator
                    : 1.0;
                const float angular_distance = static_cast<float>(std::acos(
                    clampValue(cosine, -1.0, 1.0)));
                matches.emplace_back(query_index, train_index, angular_distance);
            }
            return static_cast<int>(matches.size());
        }
#endif

#ifdef SLAM_LYJ_WITH_CUDA_SIFT_MATCHER
        static std::atomic_bool cuda_sift_matcher_disabled{ false };
        if (sift_descriptors && !cuda_sift_matcher_disabled.load() &&
            descriptors_i.rows >= 2 && descriptors_j.rows >= 2) {
            static thread_local std::unique_ptr<CudaSiftMatcherContext> cuda_sift_context;
            std::string cuda_error;
            int device_count = 0;
            cudaError_t cuda_status = cudaGetDeviceCount(&device_count);
            if (cuda_status == cudaSuccess && device_count > 0) {
                cudaGetLastError();
                if (!cuda_sift_context) {
                    cuda_sift_context = std::make_unique<CudaSiftMatcherContext>();
                }
                const int descriptor_count_i = std::min(descriptors_i.rows, CUDASIFTKPSIZE);
                const int descriptor_count_j = std::min(descriptors_j.rows, CUDASIFTKPSIZE);
                cuda_sift_context->cache.upload1(
                    descriptor_count_i,
                    static_cast<const float*>(descriptors_i.ptr<float>()), false);
                cuda_sift_context->cache.upload2(
                    descriptor_count_j,
                    static_cast<const float*>(descriptors_j.ptr<float>()), false);

                std::vector<short> forward(static_cast<size_t>(descriptor_count_i), -1);
                std::vector<short> reverse(static_cast<size_t>(descriptor_count_j), -1);
                CUDA_LYJ::matchBF(
                    cuda_sift_context->handle, cuda_sift_context->cache,
                    forward.data(), reverse.data());
                cuda_status = cudaGetLastError();
                if (cuda_status == cudaSuccess) {
                    return storeDescriptorMatches(
                        descriptors_i, descriptors_j, forward, cv::NORM_L2, matches);
                }
            }

            cuda_sift_matcher_disabled.store(true);
            if (cuda_status != cudaSuccess) {
                cuda_error = cudaGetErrorString(cuda_status);
            }
            else {
                cuda_error = "no CUDA device is available";
            }
            static std::atomic_bool warned{ false };
            if (!warned.exchange(true)) {
                std::cerr << "[CUDA SIFT matcher] " << cuda_error
                          << "; falling back to OpenCV BFMatcher.\n";
            }
        }
#endif

#ifdef SLAM_LYJ_WITH_CUDA_ORB_MATCHER
        static std::atomic_bool cuda_matcher_disabled{ false };
        if (orb_descriptors && !cuda_matcher_disabled.load() &&
            descriptors_i.cols == 32 && descriptors_j.cols == 32 &&
            descriptors_i.rows >= 2 && descriptors_j.rows >= 2) {
            static thread_local std::unique_ptr<CudaOrbMatcherContext> cuda_context;
            std::string cuda_error;
            int device_count = 0;
            cudaError_t cuda_status = cudaGetDeviceCount(&device_count);
            if (cuda_status == cudaSuccess && device_count > 0) {
                cudaGetLastError();
                if (!cuda_context) {
                    cuda_context = std::make_unique<CudaOrbMatcherContext>();
                }
                const int descriptor_count_i = std::min(descriptors_i.rows, CUDAORBKPSIZE);
                const int descriptor_count_j = std::min(descriptors_j.rows, CUDAORBKPSIZE);
                cuda_context->cache.upload1(
                    descriptor_count_i,
                    reinterpret_cast<const unsigned int*>(descriptors_i.ptr<std::uint8_t>()));
                cuda_context->cache.upload2(
                    descriptor_count_j,
                    reinterpret_cast<const unsigned int*>(descriptors_j.ptr<std::uint8_t>()));

                std::vector<short> forward(static_cast<size_t>(descriptor_count_i), -1);
                std::vector<short> reverse(static_cast<size_t>(descriptor_count_j), -1);
                CUDA_LYJ::matchBF(
                    cuda_context->handle, cuda_context->cache,
                    forward.data(), reverse.data());
                cuda_status = cudaGetLastError();
                if (cuda_status == cudaSuccess) {
                    return storeDescriptorMatches(
                        descriptors_i, descriptors_j, forward, cv::NORM_HAMMING, matches);
                }
            }

            cuda_matcher_disabled.store(true);
            if (cuda_status != cudaSuccess) {
                cuda_error = cudaGetErrorString(cuda_status);
            }
            else {
                cuda_error = "no CUDA device is available";
            }
            static std::atomic_bool warned{ false };
            if (!warned.exchange(true)) {
                std::cerr << "[CUDA ORB matcher] " << cuda_error
#ifdef SLAM_LYJ_WITH_VULKAN_ORB_MATCHER
                          << "; trying Vulkan ORB matcher.\n";
#else
                          << "; falling back to OpenCV BFMatcher.\n";
#endif
            }
        }
#endif

#ifdef SLAM_LYJ_WITH_VULKAN_ORB_MATCHER
        static std::atomic_bool vulkan_matcher_disabled{ false };
        if (orb_descriptors && !vulkan_matcher_disabled.load() &&
            descriptors_i.cols == 32 && descriptors_j.cols == 32 &&
            descriptors_i.rows >= 2 && descriptors_j.rows >= 2) {
            static thread_local std::unique_ptr<VulkanOrbMatcherContext> vulkan_context;
            try {
                if (!vulkan_context) {
                    vulkan_context = std::make_unique<VulkanOrbMatcherContext>();
                }
                if (vulkan_context->handle != nullptr) {
                    const int descriptor_count_i = std::min(descriptors_i.rows, VKORBKPSIZE);
                    const int descriptor_count_j = std::min(descriptors_j.rows, VKORBKPSIZE);
                    vulkan_context->cache.upload1(
                        descriptor_count_i,
                        reinterpret_cast<const unsigned int*>(descriptors_i.ptr<std::uint8_t>()));
                    vulkan_context->cache.upload2(
                        descriptor_count_j,
                        reinterpret_cast<const unsigned int*>(descriptors_j.ptr<std::uint8_t>()));

                    std::vector<short> forward(static_cast<size_t>(descriptor_count_i), -1);
                    std::vector<short> reverse(static_cast<size_t>(descriptor_count_j), -1);
                    LYJ_VK::matchBFVK(
                        vulkan_context->handle, vulkan_context->cache,
                        forward.data(), reverse.data());
                    return storeDescriptorMatches(
                        descriptors_i, descriptors_j, forward, cv::NORM_HAMMING, matches);
                }
            }
            catch (const std::exception&) {
                vulkan_context.reset();
            }

            vulkan_matcher_disabled.store(true);
            static std::atomic_bool warned{ false };
            if (!warned.exchange(true)) {
                std::cerr << "[Vulkan ORB matcher] initialization or matching failed"
                          << "; falling back to OpenCV BFMatcher.\n";
            }
        }
#endif

        std::vector<std::vector<cv::DMatch>> forward_knn;
        std::vector<std::vector<cv::DMatch>> backward_knn;
        try {
            const cv::Ptr<cv::DescriptorMatcher> matcher = sift_descriptors
                ? matcher_
                : cv::Ptr<cv::DescriptorMatcher>(cv::BFMatcher::create(cv::NORM_HAMMING, false));
            matcher->knnMatch(descriptors_i, descriptors_j, forward_knn, 2);
            matcher->knnMatch(descriptors_j, descriptors_i, backward_knn, 2);
        }
        catch (const cv::Exception&) {
            return 0;
        }

        constexpr float ratio = 0.8F;
        constexpr float kMaxOrbDistance = 64.0F;
        constexpr float kMaxSiftAngularDistance = 0.7F;
        const auto angular_distance = [](float l2_distance) {
            const float cosine = clampValue(
                1.0F - 0.5F * l2_distance * l2_distance, -1.0F, 1.0F);
            return std::acos(cosine);
        };
        const auto accepted = [&](const std::vector<cv::DMatch>& knn) {
            if (knn.size() < 2) {
                return false;
            }
            if (sift_descriptors) {
                const float best_distance = angular_distance(knn[0].distance);
                const float next_distance = angular_distance(knn[1].distance);
                return best_distance < kMaxSiftAngularDistance &&
                    best_distance < ratio * next_distance;
            }
            return knn[0].distance < ratio * knn[1].distance &&
                knn[0].distance < kMaxOrbDistance;
        };
        std::vector<int> reverse_best(static_cast<size_t>(descriptors_j.rows), -1);
        for (const std::vector<cv::DMatch>& knn : backward_knn) {
            if (!accepted(knn)) {
                continue;
            }
            if (knn[0].queryIdx >= 0 && knn[0].queryIdx < descriptors_j.rows) {
                reverse_best[static_cast<size_t>(knn[0].queryIdx)] = knn[0].trainIdx;
            }
        }

        matches.reserve(forward_knn.size());
        for (const std::vector<cv::DMatch>& knn : forward_knn) {
            if (!accepted(knn)) {
                continue;
            }
            const cv::DMatch& match = knn[0];
            if (match.trainIdx < 0 ||
                match.trainIdx >= static_cast<int>(reverse_best.size()) ||
                reverse_best[static_cast<size_t>(match.trainIdx)] != match.queryIdx) {
                continue;
            }
            matches.push_back(match);
        }

        return static_cast<int>(matches.size());
    }

    struct InitialPairTriangulationStats {
        int valid_points = 0;
        double median_parallax_deg = 0.0;
        std::vector<cv::DMatch> usable_matches;
        std::vector<cv::Point3d> usable_points;
    };

    static cv::Point3d triangulateRayPair(
        const COMMON_LYJ::CameraModule& camera1,
        const COMMON_LYJ::CameraModule& camera2,
        const CameraPose& relative_pose,
        const cv::Point2f& pixel1,
        const cv::Point2f& pixel2) {
        Eigen::Vector3d ray1;
        Eigen::Vector3d ray2;
        camera1.image2Ray(pixel1.x, pixel1.y, ray1);
        camera2.image2Ray(pixel2.x, pixel2.y, ray2);
        if (!ray1.allFinite() || !ray2.allFinite() ||
            ray1.norm() < 1e-12 || ray2.norm() < 1e-12) {
            return cv::Point3d(
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN());
        }
        ray1.normalize();
        ray2.normalize();

        Eigen::Matrix<double, 3, 4> projection1;
        projection1.setZero();
        projection1.block<3, 3>(0, 0).setIdentity();
        Eigen::Matrix<double, 3, 4> projection2;
        projection2 <<
            relative_pose.R(0, 0), relative_pose.R(0, 1), relative_pose.R(0, 2), relative_pose.t(0),
            relative_pose.R(1, 0), relative_pose.R(1, 1), relative_pose.R(1, 2), relative_pose.t(1),
            relative_pose.R(2, 0), relative_pose.R(2, 1), relative_pose.R(2, 2), relative_pose.t(2);
        const Eigen::Matrix<double, 3, 4> term1 =
            projection1 - ray1 * ray1.transpose() * projection1;
        const Eigen::Matrix<double, 3, 4> term2 =
            projection2 - ray2 * ray2.transpose() * projection2;
        const Eigen::Matrix4d normal = term1.transpose() * term1 + term2.transpose() * term2;
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(normal);
        if (solver.info() != Eigen::Success) {
            return cv::Point3d(
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN());
        }
        const Eigen::Vector4d homogeneous = solver.eigenvectors().col(0);
        if (!homogeneous.allFinite() || std::abs(homogeneous.w()) < 1e-12) {
            return cv::Point3d(
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN());
        }
        const Eigen::Vector3d point = homogeneous.head<3>() / homogeneous.w();
        return cv::Point3d(point.x(), point.y(), point.z());
    }

    static InitialPairTriangulationStats evaluateInitialPairTriangulation(
        const COMMON_LYJ::CameraModule& camera1,
        const COMMON_LYJ::CameraModule& camera2,
        const CameraPose& relative_pose,
        const std::vector<cv::KeyPoint>& keypoints1,
        const std::vector<cv::KeyPoint>& keypoints2,
        const std::vector<cv::DMatch>& matches,
        const std::vector<char>& inlier_mask,
        double max_reprojection_error,
        double min_parallax_cosine) {
        InitialPairTriangulationStats stats;
        if (!relative_pose.valid) {
            return stats;
        }

        std::vector<cv::DMatch> inlier_matches;
        inlier_matches.reserve(matches.size());

        for (int match_index = 0; match_index < static_cast<int>(matches.size()); ++match_index) {
            if (match_index >= static_cast<int>(inlier_mask.size()) || inlier_mask[match_index] == 0) {
                continue;
            }
            const cv::DMatch& match = matches[match_index];
            inlier_matches.push_back(match);
        }

        if (inlier_matches.empty()) {
            return stats;
        }

        std::vector<double> parallax_degrees;
        parallax_degrees.reserve(inlier_matches.size());
        CameraPose pose1;
        pose1.valid = true;
        const CameraPose& pose2 = relative_pose;

        for (const cv::DMatch& match : inlier_matches) {
            const cv::Point2f& pixel1 = keypoints1[match.queryIdx].pt;
            const cv::Point2f& pixel2 = keypoints2[match.trainIdx].pt;
            const cv::Point3d point = triangulateRayPair(
                camera1, camera2, relative_pose, pixel1, pixel2);
            if (!(std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z))) {
                continue;
            }

            const cv::Vec3d X(point.x, point.y, point.z);
            Eigen::Vector3d ray1;
            Eigen::Vector3d ray2;
            camera1.image2Ray(pixel1.x, pixel1.y, ray1);
            camera2.image2Ray(pixel2.x, pixel2.y, ray2);
            const cv::Vec3d point2 = pose2.R * X + pose2.t;
            if (ray1.dot(Eigen::Vector3d(X[0], X[1], X[2])) <= 1e-6 ||
                ray2.dot(Eigen::Vector3d(point2[0], point2[1], point2[2])) <= 1e-6) {
                continue;
            }

            const double parallax_cosine = triangulationParallaxCosine(pose1, pose2, point);
            if (parallax_cosine > min_parallax_cosine) {
                continue;
            }

            Eigen::Vector2d projected1;
            Eigen::Vector2d projected2;
            camera1.world2Image(Eigen::Vector3d(X[0], X[1], X[2]), projected1);
            camera2.world2Image(Eigen::Vector3d(point2[0], point2[1], point2[2]), projected2);
            if (!projected1.allFinite() || !projected2.allFinite())
                continue;
            const cv::Point2d diff1(projected1.x() - pixel1.x, projected1.y() - pixel1.y);
            const cv::Point2d diff2(projected2.x() - pixel2.x, projected2.y() - pixel2.y);
            const double error1 = std::sqrt(diff1.x * diff1.x + diff1.y * diff1.y);
            const double error2 = std::sqrt(diff2.x * diff2.x + diff2.y * diff2.y);
            if (error1 > max_reprojection_error || error2 > max_reprojection_error) {
                continue;
            }

            stats.usable_matches.push_back(match);
            stats.usable_points.push_back(point);
            ++stats.valid_points;

            const double clamped_cosine = clampValue(parallax_cosine, -1.0, 1.0);
            parallax_degrees.push_back(std::acos(clamped_cosine) * 180.0 / CV_PI);
        }

        if (!parallax_degrees.empty()) {
            std::sort(parallax_degrees.begin(), parallax_degrees.end());
            stats.median_parallax_deg = parallax_degrees[parallax_degrees.size() / 2];
        }
        return stats;
    }

    int MatcherTex::filerMatches(
        FrameDataTexAbr* _frame1,
        FrameDataTexAbr* _frame2,
        MatchDataTexAbr* _result,
        double center_region_fraction,
        const MatchFilterThresholds& thresholds)
    {
        if (!_frame1 || !_frame2 || !_result)
            return 0;
        FrameDataTex* frame1 = static_cast<FrameDataTex*>(_frame1);
        FrameDataTex* frame2 = static_cast<FrameDataTex*>(_frame2);
        MatchDataTex* result = static_cast<MatchDataTex*>(_result);
        MatchDataAbr::twoUint32toUint64(frame1->id, frame2->id, result->id);
        const auto* multi_frame1 = dynamic_cast<const MultiFrameDataTex*>(frame1);
        const auto* multi_frame2 = dynamic_cast<const MultiFrameDataTex*>(frame2);
        if (multi_frame1 != nullptr && multi_frame2 != nullptr &&
            multi_frame1->frameId == multi_frame2->frameId)
        {
            result->orbMatches.clear();
            result->orbMatchInliers.clear();
            result->orbMatchInlierCount = 0;
            return 0;
        }
        const bool multi_camera_pair = multi_frame1 != nullptr && multi_frame2 != nullptr;
        const auto& id1 = frame1->id;
        const auto& id2 = frame2->id;
        const auto& kps1 = frame1->orbKeypoints;
        const auto& kps2 = frame2->orbKeypoints;
        const auto& cam1 = frame1->cam;
        const auto& cam2 = frame2->cam;
        const bool spherical_camera_pair = cam1->getType() != COMMON_LYJ::PINHOLE ||
            cam2->getType() != COMMON_LYJ::PINHOLE;
        auto& matches = result->orbMatches;
        std::vector<char>& inlier_mask = result->orbMatchInliers;
        int& inliers = result->orbMatchInlierCount;
        InitialPairCandidate& candidate = result->orbInitialCandidate;
        candidate = InitialPairCandidate{};
        const auto filter_t0 = std::chrono::steady_clock::now();

        const int i = id1;
        const int j = id2;
        const int kMinModelInliers = thresholds.min_model_inliers;
        const int kMinTriangulatedPoints = thresholds.min_triangulated_points;

        std::vector<cv::Point2f> pts1;
        std::vector<cv::Point2f> pts2;
        std::vector<int> match_indices;
        pts1.reserve(matches.size());
        pts2.reserve(matches.size());
        match_indices.reserve(matches.size());
        // Optional central-region restriction: fisheye edges are the most
        // distorted part of the image, so geometry estimated from a centered
        // box (center_region_fraction of the width/height) is more reliable.
        // Skipped matches never enter match_indices and therefore receive 0
        // in the expanded inlier mask, which also excludes them from the
        // downstream correspond graph, tracks, and triangulation.
        auto inCentralRegion = [&](const cv::Point2f& pixel,
                                   const std::shared_ptr<COMMON_LYJ::CameraModule>& cam) -> bool
        {
            if (center_region_fraction <= 0.0)
                return true;
            const double half_w = 0.5 * center_region_fraction * cam->wide();
            const double half_h = 0.5 * center_region_fraction * cam->height();
            return std::abs(pixel.x - cam->cx()) <= half_w &&
                   std::abs(pixel.y - cam->cy()) <= half_h;
        };
        for (int match_index = 0; match_index < static_cast<int>(matches.size()); ++match_index) {
            const cv::DMatch& match = matches[static_cast<size_t>(match_index)];
            if (match.queryIdx < 0 || match.queryIdx >= static_cast<int>(kps1.size()) ||
                match.trainIdx < 0 || match.trainIdx >= static_cast<int>(kps2.size())) {
                continue;
            }
            if (!inCentralRegion(kps1[match.queryIdx].pt, cam1) ||
                !inCentralRegion(kps2[match.trainIdx].pt, cam2)) {
                continue;
            }
            if (spherical_camera_pair) {
                // A pixel beyond the calibration fold must only invalidate this match.
                const auto& p1 = kps1[match.queryIdx].pt;
                const auto& p2 = kps2[match.trainIdx].pt;
                Eigen::Vector3d ray1, ray2;
                cam1->image2Ray(p1.x, p1.y, ray1);
                cam2->image2Ray(p2.x, p2.y, ray2);
                if (!ray1.allFinite() || !ray2.allFinite())
                    continue;
            }
            pts1.push_back(kps1[match.queryIdx].pt);
            pts2.push_back(kps2[match.trainIdx].pt);
            match_indices.push_back(match_index);
        }
        if (pts1.size() < 8) {
            inlier_mask.assign(matches.size(), 0);
            inliers = 0;
            return 0;
        }

        auto expandMask = [&](const cv::Mat& compact_mask) {
            std::vector<char> full_mask(matches.size(), 0);
            for (int k = 0; k < compact_mask.rows && k < static_cast<int>(match_indices.size()); ++k) {
                if (compact_mask.at<uchar>(k, 0) != 0) {
                    full_mask[static_cast<size_t>(match_indices[static_cast<size_t>(k)])] = 1;
                }
            }
            return full_mask;
        };

		const double mean_focal = 0.25 * (cam1->fx() + cam1->fy() + cam2->fx() + cam2->fy());
		const double normalized_threshold = mean_focal > 1e-9 ? thresholds.pose_error_px / mean_focal : 1e-3;
		std::vector<cv::Point2d> pixel_pts1;
		std::vector<cv::Point2d> pixel_pts2;
		pixel_pts1.reserve(pts1.size());
		pixel_pts2.reserve(pts2.size());
		for (size_t point_id = 0; point_id < pts1.size(); ++point_id) {
			pixel_pts1.emplace_back(pts1[point_id].x, pts1[point_id].y);
			pixel_pts2.emplace_back(pts2[point_id].x, pts2[point_id].y);
		}
        std::vector<cv::Point2d> pose_pts1;
        std::vector<cv::Point2d> pose_pts2;
        double pose_error_threshold = normalized_threshold;
        bool spherical_rays = spherical_camera_pair;
        if (spherical_rays) {
            pose_pts1 = pixel_pts1;
            pose_pts2 = pixel_pts2;
            // Both camera-aware backends score in pixel units: external
            // PoseLib unprojects pixels itself, while the internal backend
            // uses d(ray)/d(pixel) in its tangent-Sampson denominator.
            pose_error_threshold = thresholds.pose_error_px;
        }
        else {
#ifdef SLAM_LYJ_USE_EXTERNAL_POSELIB
            pose_pts1 = pixel_pts1;
            pose_pts2 = pixel_pts2;
            pose_error_threshold = thresholds.pose_error_px;
#else
#if defined(SLAM_LYJ_WITH_VULKAN_ALIKED)
            // Pinhole cameras are calibrated too. Use pixel-space,
            // camera-aware tangent-Sampson so both pinhole and fisheye
            // essential filtering go through the same GPU RANSAC scorer.
            pose_pts1 = pixel_pts1;
            pose_pts2 = pixel_pts2;
            pose_error_threshold = thresholds.pose_error_px;
            spherical_rays = true;
#else
            const bool camera_aware = cam1->getType() == COMMON_LYJ::FISHEYE ||
                cam2->getType() == COMMON_LYJ::FISHEYE;
            if (camera_aware) {
                pose_pts1 = pixel_pts1;
                pose_pts2 = pixel_pts2;
                pose_error_threshold = thresholds.pose_error_px;
            }
            else {
                pose_pts1 = normalizeImagePoints(pts1, *cam1);
                pose_pts2 = normalizeImagePoints(pts2, *cam2);
            }
#endif
#endif
        }

        CameraPose essential_camera_pose;
        cv::Mat essential_mask;
        int essential_inlier_count = 0;
        bool essential_used_gpu = false;
        const bool essential_ok = estimateEssentialPosePoselibLyj(
            pose_pts1, pose_pts2, *cam1, *cam2, pose_error_threshold, kMinModelInliers,
            spherical_rays,
            essential_camera_pose, essential_mask, essential_inlier_count, true, &essential_used_gpu,
            !thresholds.skip_pose_refinement);
        const auto filter_t_ransac = std::chrono::steady_clock::now();

        // Non-pinhole geometry is evaluated with the essential matrix on
        // normalized spherical rays. Do not fall back to a homography.
        if (spherical_camera_pair)
        {
        if (!essential_ok) {
            inlier_mask.assign(matches.size(), 0);
            inliers = 0;
            return 0;
        }
        std::vector<char> essential_full_mask = expandMask(essential_mask);
        InitialPairTriangulationStats essential_tri_stats;
        if (!thresholds.skip_triangulation_check)
        {
        essential_tri_stats = evaluateInitialPairTriangulation(
            *cam1, *cam2, essential_camera_pose, kps1, kps2, matches,
            essential_full_mask, thresholds.reprojection_error_px, 0.9995);
        if (essential_used_gpu && essential_tri_stats.valid_points < kMinTriangulatedPoints)
        {
            // The GPU's E-only RANSAC can occasionally accept a model that
            // does not survive cheirality/triangulation. Retry this rare pair
            // with the full PoseLib path instead of dropping the link.
            CameraPose fallback_pose;
            cv::Mat fallback_mask;
            int fallback_inlier_count = 0;
            if (estimateEssentialPosePoselibLyj(
                    pose_pts1, pose_pts2, *cam1, *cam2, pose_error_threshold, kMinModelInliers,
                    spherical_rays, fallback_pose, fallback_mask, fallback_inlier_count, false))
            {
                std::vector<char> fallback_full_mask = expandMask(fallback_mask);
                InitialPairTriangulationStats fallback_tri_stats = evaluateInitialPairTriangulation(
                    *cam1, *cam2, fallback_pose, kps1, kps2, matches,
                    fallback_full_mask, thresholds.reprojection_error_px, 0.9995);
                if (fallback_tri_stats.valid_points >= kMinTriangulatedPoints)
                {
                    essential_camera_pose = fallback_pose;
                    essential_inlier_count = fallback_inlier_count;
                    essential_full_mask = std::move(fallback_full_mask);
                    essential_tri_stats = std::move(fallback_tri_stats);
                }
            }
        }
        if (essential_tri_stats.valid_points < kMinTriangulatedPoints) {
            inlier_mask.assign(matches.size(), 0);
            inliers = 0;
            return 0;
        }
        }
        const auto filter_t_tri = std::chrono::steady_clock::now();
        inlier_mask = essential_full_mask;
        inliers = essential_inlier_count;
        candidate.view_a = i;
        candidate.view_b = j;
        candidate.triangulated_points = essential_tri_stats.valid_points;
        candidate.median_parallax_deg = essential_tri_stats.median_parallax_deg;
        candidate.inliers = inliers;
        candidate.model_type = 1;
        candidate.relative_pose = essential_camera_pose;
        candidate.plane = {0.0, 0.0, 1.0, 0.0};
        candidate.valid = true;
        candidate.usable_matches = essential_tri_stats.usable_matches;
        candidate.usable_points = essential_tri_stats.usable_points;
        if (std::getenv("FASTSFM_FILTER_TRACE") != nullptr)
        {
            const auto filter_t_end = std::chrono::steady_clock::now();
            auto ms = [](const auto& a, const auto& b) {
                return std::chrono::duration<double, std::milli>(b - a).count();
            };
            std::cerr << "[filter-trace] " << i << "->" << j
                      << " matches=" << matches.size()
                      << " inliers=" << inliers
                      << " ransac_ms=" << ms(filter_t0, filter_t_ransac)
                      << " tri_ms=" << ms(filter_t_ransac, filter_t_tri)
                      << " total_ms=" << ms(filter_t0, filter_t_end) << "\n";
        }
        return inliers;
        }

        // Preserve the legacy pinhole/fisheye selection for ordinary frames.
        const std::vector<cv::Point2d> norm_pts1 = normalizeImagePoints(pts1, *cam1);
        const std::vector<cv::Point2d> norm_pts2 = normalizeImagePoints(pts2, *cam2);
        std::vector<cv::Point2f> norm_pts1_float;
        std::vector<cv::Point2f> norm_pts2_float;
        norm_pts1_float.reserve(norm_pts1.size());
        norm_pts2_float.reserve(norm_pts2.size());
        for (const cv::Point2d& point : norm_pts1)
            norm_pts1_float.emplace_back(static_cast<float>(point.x), static_cast<float>(point.y));
        for (const cv::Point2d& point : norm_pts2)
            norm_pts2_float.emplace_back(static_cast<float>(point.x), static_cast<float>(point.y));

        cv::Mat homography_mask;
        cv::Matx33d homography = cv::Matx33d::eye();
        int homography_inlier_count = 0;
#ifdef SLAM_LYJ_USE_EXTERNAL_POSELIB
        const bool homography_in_pixel_coords =
            cam1->getType() != COMMON_LYJ::FISHEYE && cam2->getType() != COMMON_LYJ::FISHEYE;
        bool homography_ok = false;
        if (homography_in_pixel_coords) {
            homography_ok = estimateHomographyPoselibLyj(
                pts1, pts2, thresholds.pose_error_px, kMinModelInliers,
                homography, homography_mask, homography_inlier_count);
        }
        else {
            homography_ok = estimateHomographyPoselibLyj(
                norm_pts1_float, norm_pts2_float, normalized_threshold,
                kMinModelInliers, homography, homography_mask, homography_inlier_count);
        }
#else
        const bool homography_ok = estimateHomographyPoselibLyj(
            norm_pts1_float, norm_pts2_float, normalized_threshold,
            kMinModelInliers, homography, homography_mask, homography_inlier_count);
#endif
        if (!essential_ok && !homography_ok) {
            inlier_mask.assign(matches.size(), 0);
            inliers = 0;
            return 0;
        }

        InitialPairTriangulationStats essential_tri_stats;
        std::vector<char> essential_full_mask;
        if (essential_ok) {
            essential_full_mask = expandMask(essential_mask);
            if (!thresholds.skip_triangulation_check)
                essential_tri_stats = evaluateInitialPairTriangulation(
                    *cam1, *cam2, essential_camera_pose, kps1, kps2, matches,
                    essential_full_mask, thresholds.reprojection_error_px, 0.9995);
        }
        if (!thresholds.skip_triangulation_check && essential_ok && essential_used_gpu &&
            essential_tri_stats.valid_points < kMinTriangulatedPoints)
        {
            CameraPose fallback_pose;
            cv::Mat fallback_mask;
            int fallback_inlier_count = 0;
            if (estimateEssentialPosePoselibLyj(
                    pose_pts1, pose_pts2, *cam1, *cam2, pose_error_threshold, kMinModelInliers,
                    spherical_rays, fallback_pose, fallback_mask, fallback_inlier_count, false))
            {
                std::vector<char> fallback_full_mask = expandMask(fallback_mask);
                InitialPairTriangulationStats fallback_tri_stats = evaluateInitialPairTriangulation(
                    *cam1, *cam2, fallback_pose, kps1, kps2, matches,
                    fallback_full_mask, thresholds.reprojection_error_px, 0.9995);
                if (fallback_tri_stats.valid_points >= kMinTriangulatedPoints)
                {
                    essential_camera_pose = fallback_pose;
                    essential_inlier_count = fallback_inlier_count;
                    essential_full_mask = std::move(fallback_full_mask);
                    essential_tri_stats = std::move(fallback_tri_stats);
                }
            }
        }

        CameraPose homography_camera_pose;
        std::array<double, 4> homography_plane = {0.0, 0.0, 1.0, 0.0};
        std::vector<char> homography_full_mask;
        bool homography_pose_ok = false;
        if (homography_ok) {
            homography_full_mask = expandMask(homography_mask);
#ifdef SLAM_LYJ_USE_EXTERNAL_POSELIB
            const cv::Matx33d homography_normalized = homography_in_pixel_coords
                ? cameraMatrix(*cam2).inv() * homography * cameraMatrix(*cam1)
                : homography;
#else
            const cv::Matx33d& homography_normalized = homography;
#endif
            homography_pose_ok = chooseHomographyMotion(
                homography_normalized, norm_pts1, norm_pts2,
                [&]() {
                    std::vector<uchar> compact;
                    compact.reserve(static_cast<size_t>(homography_mask.rows));
                    for (int row = 0; row < homography_mask.rows; ++row)
                        compact.push_back(homography_mask.at<uchar>(row, 0));
                    return compact;
                }(), homography_camera_pose, homography_plane);
        }
        if (!essential_ok && !(homography_ok && homography_pose_ok)) {
            inlier_mask.assign(matches.size(), 0);
            inliers = 0;
            return 0;
        }
        const bool essential_reliable = essential_ok &&
            (thresholds.skip_triangulation_check ||
             essential_tri_stats.valid_points >= kMinTriangulatedPoints);
        const bool choose_homography = homography_ok && homography_pose_ok &&
            (!essential_reliable || homography_inlier_count >= static_cast<int>(
                std::ceil(1.15 * std::max(1, essential_inlier_count))));
        inlier_mask = choose_homography ? homography_full_mask : essential_full_mask;
        inliers = choose_homography ? homography_inlier_count : essential_inlier_count;
        candidate.view_a = i;
        candidate.view_b = j;
        candidate.triangulated_points = choose_homography ? 0 : essential_tri_stats.valid_points;
        candidate.median_parallax_deg = choose_homography ? 0.0 : essential_tri_stats.median_parallax_deg;
        candidate.inliers = inliers;
        candidate.model_type = choose_homography ? 2 : 1;
        candidate.relative_pose = choose_homography ? homography_camera_pose : essential_camera_pose;
        candidate.plane = choose_homography ? homography_plane : std::array<double, 4>{0.0, 0.0, 1.0, 0.0};
        candidate.valid = choose_homography || essential_reliable;
        if (choose_homography) {
            candidate.usable_matches.clear();
            candidate.usable_points.clear();
        }
        else {
            candidate.usable_matches = essential_tri_stats.usable_matches;
            candidate.usable_points = essential_tri_stats.usable_points;
        }
        return inliers;

    }

    bool MatcherTex::matchSurfaceLines3D(
        const std::vector<std::vector<SurfaceLine3DFeatureTex>> &features_by_view,
        const std::vector<std::pair<int, int>> &view_pairs,
        const SurfaceLine3DMatchOptions &options,
        std::vector<SurfaceLine3DMatchPairTex> &match_pairs)
    {
        match_pairs.clear();
        if (features_by_view.size() < 2 || view_pairs.empty())
            return false;

        struct FlannViewIndex
        {
            cv::Mat points;
            std::vector<int> row_to_feature;
            std::unique_ptr<cv::flann::Index> index;
        };
        std::vector<char> required_target(features_by_view.size(), 0);
        for (const auto &view_pair : view_pairs)
        {
            if (view_pair.second >= 0 &&
                view_pair.second < static_cast<int>(features_by_view.size()))
            {
                required_target[static_cast<size_t>(view_pair.second)] = 1;
            }
            if (options.mutual_nearest && view_pair.first >= 0 &&
                view_pair.first < static_cast<int>(features_by_view.size()))
            {
                required_target[static_cast<size_t>(view_pair.first)] = 1;
            }
        }

        std::vector<FlannViewIndex> target_indexes(features_by_view.size());
        for (int view_id = 0; view_id < static_cast<int>(features_by_view.size()); ++view_id)
        {
            if (required_target[static_cast<size_t>(view_id)] == 0)
                continue;
            const auto &features = features_by_view[static_cast<size_t>(view_id)];
            FlannViewIndex &target = target_indexes[static_cast<size_t>(view_id)];
            target.row_to_feature.reserve(features.size());
            for (int feature_id = 0; feature_id < static_cast<int>(features.size()); ++feature_id)
            {
                if (features[static_cast<size_t>(feature_id)].point_world.allFinite())
                    target.row_to_feature.push_back(feature_id);
            }
            if (target.row_to_feature.empty())
                continue;
            target.points.create(static_cast<int>(target.row_to_feature.size()), 3, CV_32F);
            for (int row = 0; row < static_cast<int>(target.row_to_feature.size()); ++row)
            {
                const Eigen::Vector3f &point = features[static_cast<size_t>(
                    target.row_to_feature[static_cast<size_t>(row)])].point_world;
                float *data = target.points.ptr<float>(row);
                data[0] = point.x();
                data[1] = point.y();
                data[2] = point.z();
            }
            try
            {
                target.index = std::make_unique<cv::flann::Index>(
                    target.points,
                    cv::flann::KDTreeIndexParams(4));
            }
            catch (const cv::Exception &)
            {
                target.index.reset();
            }
        }

        const double max_distance = std::isfinite(options.max_distance)
            ? std::max(0.0, options.max_distance)
            : 0.05;
        const double max_squared_distance = max_distance * max_distance;
        constexpr double kPi = 3.14159265358979323846;
        const double max_angle_deg = std::isfinite(options.max_direction_angle_deg)
            ? clampValue(options.max_direction_angle_deg, 0.0, 90.0)
            : 20.0;
        const double min_abs_direction_cosine = std::cos(max_angle_deg * kPi / 180.0);
        const double max_gradient_angle_deg = std::isfinite(options.max_gradient_angle_deg)
            ? clampValue(options.max_gradient_angle_deg, 0.0, 180.0)
            : 35.0;
        const double min_gradient_cosine =
            std::cos(max_gradient_angle_deg * kPi / 180.0);

        for (const auto &view_pair : view_pairs)
        {
            const int view_i = view_pair.first;
            const int view_j = view_pair.second;
            if (view_i < 0 || view_j < 0 || view_i == view_j ||
                view_i >= static_cast<int>(features_by_view.size()) ||
                view_j >= static_cast<int>(features_by_view.size()))
            {
                continue;
            }
            const auto &source_features = features_by_view[static_cast<size_t>(view_i)];
            const auto &target_features = features_by_view[static_cast<size_t>(view_j)];
            const FlannViewIndex &target = target_indexes[static_cast<size_t>(view_j)];
            if (source_features.empty() || target.index == nullptr)
                continue;

            std::vector<int> query_to_feature;
            query_to_feature.reserve(source_features.size());
            for (int feature_id = 0; feature_id < static_cast<int>(source_features.size()); ++feature_id)
            {
                if (source_features[static_cast<size_t>(feature_id)].point_world.allFinite())
                    query_to_feature.push_back(feature_id);
            }
            if (query_to_feature.empty())
                continue;

            cv::Mat queries(static_cast<int>(query_to_feature.size()), 3, CV_32F);
            for (int row = 0; row < static_cast<int>(query_to_feature.size()); ++row)
            {
                const Eigen::Vector3f &point = source_features[static_cast<size_t>(
                    query_to_feature[static_cast<size_t>(row)])].point_world;
                float *data = queries.ptr<float>(row);
                data[0] = point.x();
                data[1] = point.y();
                data[2] = point.z();
            }
            cv::Mat nearest_rows;
            cv::Mat squared_distances;
            try
            {
                target.index->knnSearch(
                    queries,
                    nearest_rows,
                    squared_distances,
                    1,
                    cv::flann::SearchParams(32));
            }
            catch (const cv::Exception &)
            {
                continue;
            }

            cv::Mat reciprocal_nearest_rows;
            if (options.mutual_nearest)
            {
                const FlannViewIndex &source_index =
                    target_indexes[static_cast<size_t>(view_i)];
                if (source_index.index == nullptr)
                    continue;
                cv::Mat reciprocal_squared_distances;
                try
                {
                    source_index.index->knnSearch(
                        target.points,
                        reciprocal_nearest_rows,
                        reciprocal_squared_distances,
                        1,
                        cv::flann::SearchParams(32));
                }
                catch (const cv::Exception &)
                {
                    continue;
                }
            }

            SurfaceLine3DMatchPairTex output_pair;
            output_pair.view_i = view_i;
            output_pair.view_j = view_j;
            output_pair.matches.reserve(query_to_feature.size());
            for (int row = 0; row < static_cast<int>(query_to_feature.size()); ++row)
            {
                const int target_row = nearest_rows.at<int>(row, 0);
                const float squared_distance = squared_distances.at<float>(row, 0);
                if (target_row < 0 ||
                    target_row >= static_cast<int>(target.row_to_feature.size()) ||
                    !std::isfinite(squared_distance) ||
                    static_cast<double>(squared_distance) > max_squared_distance)
                {
                    continue;
                }
                const int source_feature_id = query_to_feature[static_cast<size_t>(row)];
                const int target_feature_id = target.row_to_feature[static_cast<size_t>(target_row)];
                if (options.mutual_nearest)
                {
                    const FlannViewIndex &source_index =
                        target_indexes[static_cast<size_t>(view_i)];
                    const int reciprocal_source_row =
                        reciprocal_nearest_rows.at<int>(target_row, 0);
                    if (reciprocal_source_row < 0 ||
                        reciprocal_source_row >= static_cast<int>(source_index.row_to_feature.size()) ||
                        source_index.row_to_feature[static_cast<size_t>(reciprocal_source_row)] !=
                            source_feature_id)
                    {
                        continue;
                    }
                }
                const Eigen::Vector3f &source_direction =
                    source_features[static_cast<size_t>(source_feature_id)].direction_world;
                const Eigen::Vector3f &target_direction =
                    target_features[static_cast<size_t>(target_feature_id)].direction_world;
                const double direction_norms =
                    static_cast<double>(source_direction.norm()) * target_direction.norm();
                if (!source_direction.allFinite() || !target_direction.allFinite() ||
                    direction_norms <= 1e-12)
                {
                    continue;
                }
                const double direction_cosine = std::abs(
                    static_cast<double>(source_direction.dot(target_direction)) / direction_norms);
                if (!std::isfinite(direction_cosine) || direction_cosine < min_abs_direction_cosine)
                    continue;
                const Eigen::Vector3f &source_gradient =
                    source_features[static_cast<size_t>(source_feature_id)].gradient_world;
                const Eigen::Vector3f &target_gradient =
                    target_features[static_cast<size_t>(target_feature_id)].gradient_world;
                const double gradient_norms =
                    static_cast<double>(source_gradient.norm()) * target_gradient.norm();
                if (!source_gradient.allFinite() || !target_gradient.allFinite() ||
                    gradient_norms <= 1e-12)
                {
                    continue;
                }
                const double gradient_cosine = static_cast<double>(
                    source_gradient.dot(target_gradient)) / gradient_norms;
                if (!std::isfinite(gradient_cosine) || gradient_cosine < min_gradient_cosine)
                    continue;
                output_pair.matches.emplace_back(
                    source_feature_id,
                    target_feature_id,
                    std::sqrt(std::max(0.0f, squared_distance)));
            }
            if (!output_pair.matches.empty())
                match_pairs.push_back(std::move(output_pair));
        }
        return !match_pairs.empty();
    }
}
