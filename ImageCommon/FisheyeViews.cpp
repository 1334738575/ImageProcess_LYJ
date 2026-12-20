#include "FisheyeViews.h"
#include "FisheyeView.h"

#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <opencv2/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace SLAM_LYJ_Tex
{
    namespace fs = std::filesystem;
    constexpr std::array<double, 3> yaw_angles = {-60.0, 0.0, 60.0};

    static cv::Matx33d yawRotation(double degrees)
    {
        const double radians = degrees * CV_PI / 180.0;
        const double c = std::cos(radians);
        const double s = std::sin(radians);
        return cv::Matx33d(c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c);
    }

    static bool rectifyView(
        const cv::Mat& source,
        const COMMON_LYJ::FisheyeCamera& camera,
        size_t view_id,
        cv::Mat& rectified,
        COMMON_LYJ::FisheyePinholeView& view)
    {
        const int view_size = 960;
        const double focal = 0.5 * view_size / std::tan(60.0 * CV_PI / 180.0);
        if (view_id >= yaw_angles.size()) return false;
        view.K = cv::Matx33d(focal, 0.0, 0.5 * view_size,
                             0.0, focal, 0.5 * view_size,
                             0.0, 0.0, 1.0);
        view.R_source_from_view = yawRotation(yaw_angles[view_id]);
        view.source_size = source.size();
        view.view_size = cv::Size(view_size, view_size);
        return COMMON_LYJ::splitFisheyeToPinhole(source, camera, view, rectified);
    }

    bool writeUndistortedViews(
        const fs::path& output,
        const MultiFrameDataTex& frame,
        const std::string& camera_name)
    {
        if (frame.comImg == nullptr || frame.cam == nullptr ||
            frame.cam->getType() != COMMON_LYJ::FISHEYE)
            return false;
        cv::Mat source;
        if (!frame.comImg->decompressCVMat(source) || source.empty())
            return false;

        const fs::path camera_output = output / "undistorted" / camera_name;
        std::error_code error;
        fs::create_directories(camera_output, error);
        if (error) return false;
        // Keep all three diagnostic views inside the circular fisheye image;
        // +/-120 deg would intentionally point outside a single-lens FOV.
        std::array<cv::Matx33d, 3> source_from_views;
        std::ofstream pose_file(camera_output / "views.txt");
        if (!pose_file.is_open()) return false;
        pose_file << "# ray_source = R_source_from_view * ray_view\n";
        pose_file << "# all views share the same optical center; translation is zero\n";
        pose_file << std::setprecision(17);
        for (size_t view_id = 0; view_id < yaw_angles.size(); ++view_id)
        {
            COMMON_LYJ::FisheyePinholeView view;
            cv::Mat rectified;
            if (!rectifyView(source, static_cast<const COMMON_LYJ::FisheyeCamera&>(*frame.cam),
                             view_id, rectified, view))
                return false;
            source_from_views[view_id] = view.R_source_from_view;
            const fs::path path = camera_output /
                ("frame_" + std::to_string(frame.frameId) +
                 "_view_" + std::to_string(view_id) + ".jpg");
            if (!cv::imwrite(path.string(), rectified, {cv::IMWRITE_JPEG_QUALITY, 95}))
                return false;
            pose_file << "view " << view_id << " yaw_deg " << yaw_angles[view_id] << "\n";
            pose_file << "R_source_from_view\n";
            for (int row = 0; row < 3; ++row)
                pose_file << source_from_views[view_id](row, 0) << " "
                          << source_from_views[view_id](row, 1) << " "
                          << source_from_views[view_id](row, 2) << "\n";
            pose_file << "t_source_from_view 0 0 0\n";
        }
        for (size_t first = 0; first < source_from_views.size(); ++first)
        {
            for (size_t second = first + 1; second < source_from_views.size(); ++second)
            {
                const cv::Matx33d second_from_first =
                    source_from_views[second].t() * source_from_views[first];
                pose_file << "R_view_" << second << "_from_view_" << first << "\n";
                for (int row = 0; row < 3; ++row)
                    pose_file << second_from_first(row, 0) << " "
                              << second_from_first(row, 1) << " "
                              << second_from_first(row, 2) << "\n";
                pose_file << "t_view_" << second << "_from_view_" << first << " 0 0 0\n";
            }
        }
        pose_file.close();
        return true;
    }

    bool writeSubimageMatches(
        const fs::path& output,
        const MultiFrameDataTex& frame_a,
        const MultiFrameDataTex& frame_b,
        const std::string& camera_name)
    {
        if (frame_a.comImg == nullptr || frame_b.comImg == nullptr ||
            frame_a.cam == nullptr || frame_b.cam == nullptr ||
            frame_a.cam->getType() != COMMON_LYJ::FISHEYE ||
            frame_b.cam->getType() != COMMON_LYJ::FISHEYE)
            return false;
        cv::Mat source_a, source_b;
        if (!frame_a.comImg->decompressCVMat(source_a) ||
            !frame_b.comImg->decompressCVMat(source_b))
            return false;
        const auto* camera_a = dynamic_cast<const COMMON_LYJ::FisheyeCamera*>(frame_a.cam.get());
        const auto* camera_b = dynamic_cast<const COMMON_LYJ::FisheyeCamera*>(frame_b.cam.get());
        if (camera_a == nullptr || camera_b == nullptr) return false;

        const fs::path match_output = output / "subimage_matches" / camera_name;
        std::error_code error;
        fs::create_directories(match_output, error);
        if (error) return false;
        auto sift = cv::SIFT::create(2500);
        cv::BFMatcher matcher(cv::NORM_L2, false);
        std::ofstream summary(match_output / "summary.txt");
        if (!summary.is_open()) return false;
        summary << "# view raw_keypoints_a raw_keypoints_b good_matches mapped_matches\n";

        for (size_t view_id = 0; view_id < 3; ++view_id)
        {
            cv::Mat rectified_a, rectified_b;
            COMMON_LYJ::FisheyePinholeView view_a, view_b;
            if (!rectifyView(source_a, *camera_a, view_id, rectified_a, view_a) ||
                !rectifyView(source_b, *camera_b, view_id, rectified_b, view_b))
                return false;
            std::vector<cv::KeyPoint> keypoints_a, keypoints_b;
            cv::Mat descriptors_a, descriptors_b;
            sift->detectAndCompute(rectified_a, cv::noArray(), keypoints_a, descriptors_a);
            sift->detectAndCompute(rectified_b, cv::noArray(), keypoints_b, descriptors_b);
            std::vector<std::vector<cv::DMatch>> knn_matches;
            if (!descriptors_a.empty() && !descriptors_b.empty())
                matcher.knnMatch(descriptors_a, descriptors_b, knn_matches, 2);
            std::vector<cv::DMatch> good_matches;
            for (const auto& candidates : knn_matches)
            {
                if (candidates.size() == 2 && candidates[0].distance < 0.75F * candidates[1].distance)
                    good_matches.push_back(candidates[0]);
            }
            cv::Mat subimage_match;
            cv::drawMatches(rectified_a, keypoints_a, rectified_b, keypoints_b,
                            good_matches, subimage_match,
                            cv::Scalar::all(-1), cv::Scalar::all(-1),
                            std::vector<char>(), cv::DrawMatchesFlags::NOT_DRAW_SINGLE_POINTS);
            cv::imwrite((match_output / ("view_" + std::to_string(view_id) + "_subimages.jpg")).string(),
                        subimage_match, {cv::IMWRITE_JPEG_QUALITY, 95});

            std::vector<cv::KeyPoint> mapped_a, mapped_b;
            std::vector<cv::DMatch> mapped_matches;
            mapped_a.reserve(good_matches.size());
            mapped_b.reserve(good_matches.size());
            mapped_matches.reserve(good_matches.size());
            for (const cv::DMatch& match : good_matches)
            {
                cv::Point2f source_pixel_a, source_pixel_b;
                if (!COMMON_LYJ::pinholePixelToFisheyePixel(
                        view_a, *camera_a, keypoints_a[static_cast<size_t>(match.queryIdx)].pt, source_pixel_a) ||
                    !COMMON_LYJ::pinholePixelToFisheyePixel(
                        view_b, *camera_b, keypoints_b[static_cast<size_t>(match.trainIdx)].pt, source_pixel_b))
                    continue;
                mapped_a.emplace_back(source_pixel_a, keypoints_a[static_cast<size_t>(match.queryIdx)].size);
                mapped_b.emplace_back(source_pixel_b, keypoints_b[static_cast<size_t>(match.trainIdx)].size);
                mapped_matches.emplace_back(
                    static_cast<int>(mapped_a.size() - 1),
                    static_cast<int>(mapped_b.size() - 1), match.imgIdx, match.distance);
            }
            cv::Mat original_match;
            cv::drawMatches(source_a, mapped_a, source_b, mapped_b, mapped_matches,
                            original_match, cv::Scalar::all(-1), cv::Scalar::all(-1),
                            std::vector<char>(), cv::DrawMatchesFlags::NOT_DRAW_SINGLE_POINTS);
            cv::imwrite((match_output / ("view_" + std::to_string(view_id) + "_original.jpg")).string(),
                        original_match, {cv::IMWRITE_JPEG_QUALITY, 95});
            summary << view_id << " " << keypoints_a.size() << " " << keypoints_b.size() << " "
                    << good_matches.size() << " " << mapped_matches.size() << "\n";
        }
        return true;
    }
}
