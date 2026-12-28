#include "extractorTex.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <iostream>
#include <string>
#include "ImageCommon/FisheyeView.h"

namespace
{
    constexpr int kRequestedOrbFeatureCount = 8000;
    constexpr int kMaxOrbFeatureCount = 8191;
    constexpr int kRequestedSiftFeatureCount = 8000;
    constexpr int kMaxSiftFeatureCount = 8192;
    bool decompressGrayImage(const SLAM_LYJ_Tex::FrameDataTex *frame, cv::Mat &gray)
    {
        gray.release();
        if (frame == nullptr || frame->comImg == nullptr)
            return false;

        cv::Mat image;
        frame->comImg->decompressCVMat(image);
        if (image.empty())
            return false;
        if (image.channels() == 1)
            gray = image;
        else if (image.channels() == 4)
            cv::cvtColor(image, gray, cv::COLOR_BGRA2GRAY);
        else if (image.channels() == 3)
            cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
        else
            return false;
        if (gray.type() != CV_8UC1)
            gray.convertTo(gray, CV_8UC1);
        return !gray.empty();
    }

    static std::vector<int> collectVisibleFaceIds(const std::vector<char>& face_flags)
    {
        std::vector<int> ids;
        size_t visible_count = 0;
        for (char flag : face_flags)
        {
            if (flag != 0)
                ++visible_count;
        }
        ids.reserve(visible_count);
        for (int face_id = 0; face_id < static_cast<int>(face_flags.size()); ++face_id)
        {
            if (face_flags[static_cast<size_t>(face_id)] != 0)
            {
                ids.push_back(face_id);
            }
        }
        return ids;
    }

    static std::vector<COMMON_LYJ::FisheyePinholeView> makeFisheyeViews(
        const COMMON_LYJ::FisheyeCamera& camera)
    {
        const int width = camera.wide();
        const int height = camera.height();
        const std::vector<double>& values = camera.parameters();
        if (width <= 0 || height <= 0 || values.size() != 8)
            return {};

        const Eigen::Matrix3d eigen_k = camera.getK();
        const cv::Matx33d source_k(
            eigen_k(0, 0), eigen_k(0, 1), eigen_k(0, 2),
            eigen_k(1, 0), eigen_k(1, 1), eigen_k(1, 2),
            eigen_k(2, 0), eigen_k(2, 1), eigen_k(2, 2));
        // Keep the original focal length and output size.  Using an
        // estimated low-focal-length matrix would enlarge the fisheye field
        // of view and blur the rectified image; K preserves the central
        // sampling and naturally crops the invalid outer field.
        const cv::Matx33d rectified_k = source_k;

        COMMON_LYJ::FisheyePinholeView view;
        view.K = rectified_k;
        view.R_source_from_view = cv::Matx33d::eye();
        view.source_size = cv::Size(width, height);
        view.view_size = cv::Size(width, height);
        return {view};
    }
}

using namespace SLAM_LYJ_Abstract;
namespace SLAM_LYJ_Tex
{
    ExtractorTex::ExtractorTex(FeatureType feature_type, DescriptorType descriptor_type)
        : feature_type_(feature_type), descriptor_type_(descriptor_type)
    {
        // SiftGPU supplies the detector/keypoints; ORB is used only as the
        // binary descriptor backend for that keypoint set.
        orb_descriptor_ = cv::ORB::create(
            kRequestedSiftFeatureCount, 1.2F, 8, 31, 0, 2,
            cv::ORB::HARRIS_SCORE, 31, 20);
        if (feature_type_ == FeatureType::Orb) {
            orb3_ = std::make_unique<FROM_ORB_SLAM3::ORBextractor>(
                kRequestedOrbFeatureCount, 1.2F, 8, 20, 7);
        }
        else {
            sift_ = cv::SIFT::create(kRequestedSiftFeatureCount);
#ifdef SLAM_LYJ_WITH_SIFTGPU
            if (feature_type_ == FeatureType::SiftGpu) {
                sift_gpu_.reset(CreateNewSiftGPU(1));
                if (sift_gpu_) {
                    std::vector<std::string> params = {"-fo", "-1", "-v", "0", "-tc2", "8192"};
                    std::vector<char *> argv;
                    argv.reserve(params.size());
                    for (std::string &param : params)
                        argv.push_back(param.data());
                    sift_gpu_->ParseParam(static_cast<int>(argv.size()), argv.data());
                    sift_gpu_ready_ = sift_gpu_->CreateContextGL() == SiftGPU::SIFTGPU_FULL_SUPPORTED;
                }
                if (!sift_gpu_ready_)
                    std::cerr << "[SiftGPU] context initialization failed; falling back to OpenCV SIFT.\n";
            }
#endif
        }
    }
    ExtractorTex::~ExtractorTex()
    {
    }

    void ExtractorTex::extractTex(FrameDataTexAbr* _frame)
    {
        if (!_frame)
            return;
        FrameDataTex* frame = static_cast<FrameDataTex*>(_frame);
        if (feature_type_ == FeatureType::Orb)
            extractOrb(frame);
        else if (feature_type_ == FeatureType::SiftGpu)
            extractSiftGpu(frame);
        else
            extractSift(frame);
    }

    void ExtractorTex::extractOrb(FrameDataTex* frame)
    {
        if (!orb3_ || !frame)
            return;

        auto& kps = frame->orbKeypoints;
        auto& descs = frame->orbDescriptors;
        kps.clear();
        descs.release();

        cv::Mat gray_input;
        if (!decompressGrayImage(frame, gray_input))
            return;

        try {
            const auto *fisheye = dynamic_cast<const COMMON_LYJ::FisheyeCamera *>(frame->cam.get());
            if (fisheye == nullptr)
            {
                std::vector<int> lapping_area = { 0, gray_input.cols };
                (*orb3_)(gray_input, cv::noArray(), kps, descs, lapping_area);
            }
            else
            {
                const auto views = makeFisheyeViews(*fisheye);
                for (const auto& view : views)
                {
                    cv::Mat pinhole;
                    if (!COMMON_LYJ::splitFisheyeToPinhole(gray_input, *fisheye, view, pinhole)) continue;
                    std::vector<cv::KeyPoint> view_kps; cv::Mat view_desc;
                    std::vector<int> lapping_area = { 0, pinhole.cols };
                    (*orb3_)(pinhole, cv::noArray(), view_kps, view_desc, lapping_area);
                    for (int row = 0; row < view_desc.rows && row < static_cast<int>(view_kps.size()); ++row)
                    {
                        cv::Point2f source_pixel;
                        if (!COMMON_LYJ::pinholePixelToFisheyePixel(view, *fisheye, view_kps[row].pt, source_pixel)) continue;
                        view_kps[row].pt = source_pixel; kps.push_back(view_kps[row]); descs.push_back(view_desc.row(row));
                    }
                }
            }
        }
        catch (const cv::Exception&) {
            return;
        }

        if (descs.empty() || kps.empty()) {
            frame->keypoint_to_landmark.clear();
            return;
        }
        const int feature_count = std::min({
            static_cast<int>(kps.size()), descs.rows, kMaxOrbFeatureCount });
        if (static_cast<int>(kps.size()) > feature_count) {
            kps.resize(static_cast<size_t>(feature_count));
        }
        if (descs.rows > feature_count) {
            descs = descs.rowRange(0, feature_count).clone();
        }
        if (descs.type() != CV_8U) {
            descs.convertTo(descs, CV_8U);
        }
        if (!descs.isContinuous()) {
            descs = descs.clone();
        }
        frame->keypoint_to_landmark.assign(kps.size(), -1);
    }

    void ExtractorTex::extractSift(FrameDataTex* frame)
    {
        if (!sift_ || !frame)
            return;

        auto& kps = frame->orbKeypoints;
        auto& descs = frame->orbDescriptors;
        kps.clear();
        descs.release();

        cv::Mat gray_input;
        if (!decompressGrayImage(frame, gray_input))
            return;

        try {
            if (descriptor_type_ == DescriptorType::Orb)
            {
                sift_->detect(gray_input, kps);
                // SIFT packs layer and subpixel scale into octave. ORB expects
                // a pyramid level and samples these points on the input image.
                for (auto& keypoint : kps)
                    keypoint.octave = 0;
                orb_descriptor_->compute(gray_input, kps, descs);
            }
            else
                sift_->detectAndCompute(gray_input, cv::noArray(), kps, descs);
        }
        catch (const cv::Exception&) {
            return;
        }

        if (descs.empty() || kps.empty()) {
            frame->keypoint_to_landmark.clear();
            return;
        }
        const int feature_count = std::min({
            static_cast<int>(kps.size()), descs.rows, kMaxSiftFeatureCount });
        if (static_cast<int>(kps.size()) > feature_count) {
            kps.resize(static_cast<size_t>(feature_count));
        }
        if (descs.rows > feature_count) {
            descs = descs.rowRange(0, feature_count).clone();
        }
        if (descriptor_type_ != DescriptorType::Orb && descs.type() != CV_32F) {
            descs.convertTo(descs, CV_32F);
        }
        for (int row_index = 0;
             descriptor_type_ != DescriptorType::Orb && row_index < descs.rows;
             ++row_index) {
            cv::Mat descriptor = descs.row(row_index);
            const double norm = cv::norm(descriptor, cv::NORM_L2);
            if (std::isfinite(norm) && norm > 1e-12) {
                descriptor *= 1.0 / norm;
            }
            else {
                descriptor.setTo(0.0F);
            }
        }
        if (!descs.isContinuous()) {
            descs = descs.clone();
        }
        frame->keypoint_to_landmark.assign(kps.size(), -1);
    }

    void ExtractorTex::extractSiftGpu(FrameDataTex* frame)
    {
#ifndef SLAM_LYJ_WITH_SIFTGPU
        extractSift(frame);
#else
        if (!frame || !sift_gpu_ready_ || !sift_gpu_)
        {
            extractSift(frame);
            return;
        }

        auto &kps = frame->orbKeypoints;
        auto &descs = frame->orbDescriptors;
        kps.clear();
        descs.release();
        cv::Mat gray;
        if (!decompressGrayImage(frame, gray))
            return;

        // Detect directly on the calibrated fisheye image. A single central
        // rectified pinhole view crops the outer annulus, which is exactly
        // where COLMAP still finds many usable features.
        cv::Mat extraction_image = gray;
        if (!extraction_image.isContinuous())
            extraction_image = extraction_image.clone();

        if (sift_gpu_->RunSIFT(extraction_image.cols, extraction_image.rows, extraction_image.data,
                               GL_LUMINANCE, GL_UNSIGNED_BYTE) == 0)
        {
            extractSift(frame);
            return;
        }
        const int detected_feature_count = sift_gpu_->GetFeatureNum();
        if (detected_feature_count <= 0)
            return;

        // GetFeatureVector writes the complete detected set. Keep all features
        // here to match the legacy extractor; the GPU matcher applies its own
        // internal capacity when descriptors are uploaded.
        std::vector<SiftGPU::SiftKeypoint> gpu_kps(static_cast<size_t>(detected_feature_count));
        // SiftGPU may copy descriptors unconditionally. Keep them available
        // for the native SIFT descriptor branch.
        std::vector<float> sift_descriptors(
            static_cast<size_t>(detected_feature_count) * 128U);
        sift_gpu_->GetFeatureVector(gpu_kps.data(), sift_descriptors.data());

        std::vector<cv::KeyPoint> detected_kps;
        detected_kps.reserve(static_cast<size_t>(detected_feature_count));
        for (int row = 0; row < detected_feature_count; ++row)
        {
            const SiftGPU::SiftKeypoint &key = gpu_kps[static_cast<size_t>(row)];
            detected_kps.emplace_back(
                cv::Point2f(key.x, key.y),
                std::max(1.0F, 2.0F * key.s),
                key.o * 180.0F / static_cast<float>(CV_PI));
        }

        const bool use_orb_descriptors = descriptor_type_ == DescriptorType::Orb;
        cv::Mat selected_descs;
        if (use_orb_descriptors)
        {
            if (!orb_descriptor_ || detected_kps.empty()) return;
            try { orb_descriptor_->compute(extraction_image, detected_kps, selected_descs); }
            catch (const cv::Exception&) { return; }
            if (selected_descs.empty() || selected_descs.type() != CV_8U ||
                selected_descs.cols != 32 || selected_descs.rows <= 0) return;
        }
        else
        {
            // Keep SiftGPU's native 128-D descriptors when SIFT is selected.
            selected_descs = cv::Mat(detected_feature_count, 128, CV_32F,
                                     sift_descriptors.data()).clone();
            for (int row = 0; row < selected_descs.rows; ++row)
            {
                cv::Mat descriptor = selected_descs.row(row);
                const double norm = cv::norm(descriptor, cv::NORM_L2);
                if (std::isfinite(norm) && norm > 1e-12) descriptor *= 1.0 / norm;
            }
        }
        const int valid_count = std::min(selected_descs.rows, static_cast<int>(detected_kps.size()));
        if (valid_count <= 0) return;
        if (selected_descs.rows > valid_count)
            selected_descs = selected_descs.rowRange(0, valid_count).clone();
        detected_kps.resize(static_cast<size_t>(valid_count));

        kps.reserve(detected_kps.size());
        for (int row = 0; row < selected_descs.rows; ++row)
        {
            cv::Point2f point = detected_kps[static_cast<size_t>(row)].pt;
            kps.push_back(detected_kps[static_cast<size_t>(row)]);
            kps.back().pt = point;
            descs.push_back(selected_descs.row(row));
        }
        if (descs.empty() || kps.empty())
            return;
        if (!descs.isContinuous())
            descs = descs.clone();
        if (descs.rows > kMaxSiftFeatureCount)
        {
            descs = descs.rowRange(0, kMaxSiftFeatureCount).clone();
            kps.resize(static_cast<size_t>(kMaxSiftFeatureCount));
        }
        frame->keypoint_to_landmark.assign(kps.size(), -1);
#endif
    }

    bool ExtractorTex::extractCanny(
        const FrameDataTex *frame,
        const CannyExtractOptions &options,
        std::vector<CannyFeatureTex> &features)
    {
        features.clear();
        cv::Mat gray;
        if (!decompressGrayImage(frame, gray))
            return false;

        int aperture_size = options.aperture_size;
        if (aperture_size != 3 && aperture_size != 5 && aperture_size != 7)
            aperture_size = 3;
        const double low_threshold = std::isfinite(options.low_threshold)
            ? std::max(0.0, options.low_threshold)
            : 50.0;
        const double high_threshold = std::isfinite(options.high_threshold)
            ? std::max(low_threshold, std::max(0.0, options.high_threshold))
            : std::max(low_threshold, 150.0);
        const double min_gradient_norm = std::isfinite(options.min_gradient_norm)
            ? std::max(1e-12, options.min_gradient_norm)
            : 1e-6;
        const int border_margin = std::max(0, options.border_margin);

        cv::Mat gradient_x;
        cv::Mat gradient_y;
        cv::Mat edges;
        cv::Sobel(gray, gradient_x, CV_32F, 1, 0, aperture_size);
        cv::Sobel(gray, gradient_y, CV_32F, 0, 1, aperture_size);
        cv::Canny(
            gray,
            edges,
            low_threshold,
            high_threshold,
            aperture_size,
            true);

        std::vector<CannyFeatureTex> candidates;
        candidates.reserve(static_cast<size_t>(cv::countNonZero(edges)));
        const int x_begin = std::min(border_margin, edges.cols);
        const int x_end = std::max(x_begin, edges.cols - border_margin);
        const int y_begin = std::min(border_margin, edges.rows);
        const int y_end = std::max(y_begin, edges.rows - border_margin);
        for (int y = y_begin; y < y_end; ++y)
        {
            const unsigned char *edge_row = edges.ptr<unsigned char>(y);
            const float *gradient_x_row = gradient_x.ptr<float>(y);
            const float *gradient_y_row = gradient_y.ptr<float>(y);
            for (int x = x_begin; x < x_end; ++x)
            {
                if (edge_row[x] == 0)
                    continue;
                Eigen::Vector2d gradient(gradient_x_row[x], gradient_y_row[x]);
                const double gradient_norm = gradient.norm();
                if (!gradient.allFinite() || gradient_norm < min_gradient_norm)
                    continue;
                gradient /= gradient_norm;
                candidates.push_back({x, y, gradient});
            }
        }
        if (candidates.empty())
            return false;

        const size_t feature_limit = options.max_features > 0
            ? static_cast<size_t>(options.max_features)
            : candidates.size();
        const size_t stride = std::max<size_t>(
            1,
            (candidates.size() + feature_limit - 1) / feature_limit);
        features.reserve(std::min(feature_limit, candidates.size()));
        for (size_t i = 0; i < candidates.size() && features.size() < feature_limit; i += stride)
            features.push_back(candidates[i]);
        return !features.empty();
    }

    bool ExtractorTex::generate3DInfo(
        const FrameDataTex *frame,
        const std::vector<cv::Point2f> &image_points,
        const cv::Mat &depth_map,
        const std::vector<uint32_t> &face_ids,
        std::vector<Feature3DInfoTex> &feature_info)
    {
        feature_info.assign(image_points.size(), Feature3DInfoTex{});
        if (frame == nullptr || image_points.empty() || depth_map.empty() ||
            depth_map.type() != CV_32FC1 ||
            face_ids.size() < static_cast<size_t>(depth_map.cols) * static_cast<size_t>(depth_map.rows))
        {
            return false;
        }

        int valid_count = 0;
        for (int point_id = 0; point_id < static_cast<int>(image_points.size()); ++point_id)
        {
            const cv::Point2f &image_point = image_points[static_cast<size_t>(point_id)];
            if (!std::isfinite(image_point.x) || !std::isfinite(image_point.y))
                continue;
            const int column = static_cast<int>(image_point.x);
            const int row = static_cast<int>(image_point.y);
            if (row < 0 || row >= depth_map.rows || column < 0 || column >= depth_map.cols)
                continue;

            const float depth = depth_map.at<float>(row, column);
            const uint32_t face_id = face_ids[
                static_cast<size_t>(row) * static_cast<size_t>(depth_map.cols) +
                static_cast<size_t>(column)];
            if (!std::isfinite(depth) || depth <= 1e-6f || depth == FLT_MAX ||
                face_id == UINT32_MAX ||
                face_id > static_cast<uint32_t>(std::numeric_limits<int>::max()))
                continue;

            Feature3DInfoTex &info = feature_info[static_cast<size_t>(point_id)];
            frame->cam->image2World(image_point.x, image_point.y, depth, info.point_camera);
            if (!info.point_camera.allFinite() || info.point_camera.z() <= 1e-6f)
                continue;
            info.depth = depth;
            info.face_id = static_cast<int>(face_id);
            info.valid = true;
            ++valid_count;
        }
        return valid_count > 0;
    }

    bool ExtractorTex::makeSurfaceLineFeature(
        const Eigen::Vector3d &point_camera,
        const Eigen::Vector3d &normal_camera,
        const Eigen::Vector2d &pixel_gradient,
        const COMMON_LYJ::CameraModule &camera,
        double min_gradient_norm,
        SurfaceLineFeatureTex &feature)
    {
        feature = SurfaceLineFeatureTex{};
        if (!point_camera.allFinite() || point_camera.z() <= 1e-8)
            return false;
        feature.point_camera = point_camera;
        feature.point_valid = true;
        if (!normal_camera.allFinite() || normal_camera.norm() <= 1e-12 ||
            !pixel_gradient.allFinite() ||
            !std::isfinite(camera.fx()) || !std::isfinite(camera.fy()) ||
            std::abs(camera.fx()) <= 1e-12 || std::abs(camera.fy()) <= 1e-12)
        {
            return false;
        }

        const double gradient_norm = pixel_gradient.norm();
        if (gradient_norm < std::max(1e-12, min_gradient_norm))
            return false;
        const Eigen::Vector2d normalized_gradient = pixel_gradient / gradient_norm;
        const double normalized_x = point_camera.x() / point_camera.z();
        const double normalized_y = point_camera.y() / point_camera.z();
        Eigen::Vector3d viewing_plane_normal(
            camera.fx() * normalized_gradient.x(),
            camera.fy() * normalized_gradient.y(),
            -camera.fx() * normalized_gradient.x() * normalized_x -
                camera.fy() * normalized_gradient.y() * normalized_y);
        const double viewing_normal_norm = viewing_plane_normal.norm();
        if (!viewing_plane_normal.allFinite() || viewing_normal_norm <= 1e-12)
            return false;
        viewing_plane_normal /= viewing_normal_norm;

        const Eigen::Vector3d plane_normal = normal_camera.normalized();
        Eigen::Vector3d line_direction = plane_normal.cross(viewing_plane_normal);
        const double line_direction_norm = line_direction.norm();
        if (line_direction_norm <= 1e-8)
            return false;
        line_direction /= line_direction_norm;

        Eigen::Vector3d cross_plane_normal = line_direction.cross(plane_normal);
        const double cross_normal_norm = cross_plane_normal.norm();
        if (cross_normal_norm <= 1e-8)
            return false;
        cross_plane_normal /= cross_normal_norm;

        feature.plane_normal_camera = plane_normal;
        feature.cross_plane_normal_camera = cross_plane_normal;
        feature.line_direction_camera = line_direction;
        feature.line_valid = true;
        return true;
    }

    void ExtractorTex::generate3DInfo(
        COMMON_LYJ::Projector* pro,
        std::vector<FrameDataTex*>& _frameDatas,
        int _threadNum,
        bool collect_visible_face_ids,
        std::vector<std::vector<uint32_t>>* faceCandidates,
        int faceCandidateRadius)
    {
        if (pro == nullptr || _frameDatas.empty())
            return;
        int imgSize = _frameDatas.size();
        if (faceCandidates != nullptr)
            faceCandidates->assign(_frameDatas.size(), std::vector<uint32_t>());
        std::atomic<int> valid_frame_count{0};
        std::atomic<size_t> valid_feature_count{0};
        auto funcGenerate3D = [&](uint64_t _s, uint64_t _e, uint32_t _id) {
            for (int ind = _s; ind < _e; ++ind)
            {
                FrameDataTex* frame = _frameDatas[ind];
                if (frame == nullptr)
                    continue;
                const COMMON_LYJ::Pose3D frame_tcw = frame->getTcw();
                auto pBuffer = pro->project(frame_tcw, _id);

                if (collect_visible_face_ids)
                    frame->visibleFaceIds = collectVisibleFaceIds(pBuffer->allVisibleFIds);
                else
                {
                    frame->visibleFaceIds.clear();
                    frame->visibleFaceIds.shrink_to_fit();
                }

                auto& kps = frame->orbKeypoints;
                frame->keypointDepths.assign(kps.size(), 0.0f);
                frame->fIds.assign(kps.size(), -1);

                std::vector<cv::Point2f> image_points;
                image_points.reserve(kps.size());
                for (const cv::KeyPoint &keypoint : kps)
                    image_points.push_back(keypoint.pt);
                std::vector<Feature3DInfoTex> feature_info;
                generate3DInfo(
                    frame,
                    image_points,
                    pBuffer->depthsM,
                    pBuffer->fIds,
                    feature_info);

                Eigen::Vector3f minP(
                    std::numeric_limits<float>::max(),
                    std::numeric_limits<float>::max(),
                    std::numeric_limits<float>::max());
                Eigen::Vector3f maxP(
                    -std::numeric_limits<float>::max(),
                    -std::numeric_limits<float>::max(),
                    -std::numeric_limits<float>::max());
                int valid_count = 0;
                const Eigen::Matrix3d& Rcw = frame_tcw.getR();
                const Eigen::Vector3d& tcw = frame_tcw.gett();
                for (int i = 0; i < kps.size(); ++i)
                {
                    if (i >= static_cast<int>(feature_info.size()) ||
                        !feature_info[static_cast<size_t>(i)].valid)
                    {
                        continue;
                    }
                    const Feature3DInfoTex &info = feature_info[static_cast<size_t>(i)];
                    frame->keypointDepths[static_cast<size_t>(i)] = info.depth;
                    frame->fIds[static_cast<size_t>(i)] = info.face_id;

                    const Eigen::Vector3d pw_d =
                        Rcw.transpose() * (info.point_camera.cast<double>() - tcw);
                    if (!pw_d.allFinite())
                        continue;
                    const Eigen::Vector3f pw = pw_d.cast<float>();
                    minP = minP.cwiseMin(pw);
                    maxP = maxP.cwiseMax(pw);
                    ++valid_count;
                }

                frame->worldBoundingBox = WorldBoundingBox();
                if (valid_count >= 2)
                {
                    const Eigen::Vector3f extent = maxP - minP;
                    const double volume = static_cast<double>(extent(0)) * extent(1) * extent(2);
                    if (extent(0) > 1e-6f && extent(1) > 1e-6f && extent(2) > 1e-6f &&
                        volume > 0.0 && std::isfinite(volume))
                    {
                        frame->worldBoundingBox.minP = minP;
                        frame->worldBoundingBox.maxP = maxP;
                        frame->worldBoundingBox.volume = volume;
                        frame->worldBoundingBox.valid = true;
                    }
                }
                if (valid_count > 0)
                {
                    valid_frame_count.fetch_add(1, std::memory_order_relaxed);
                    valid_feature_count.fetch_add(
                        static_cast<size_t>(valid_count), std::memory_order_relaxed);
                }
                if (faceCandidates != nullptr)
                {
                    // Collect the faces visible around every keypoint of this
                    // view (square pixel window) -> fixed face subset for the
                    // following texture-mesh joint iterations.
                    const int radius = std::max(0, faceCandidateRadius);
                    const int w = pBuffer->w;
                    const int h = pBuffer->h;
                    std::vector<uint32_t> ids;
                    ids.reserve(kps.size() * 32);
                    for (const cv::KeyPoint &kp : kps)
                    {
                        if (!std::isfinite(kp.pt.x) || !std::isfinite(kp.pt.y))
                            continue;
                        const int cx = static_cast<int>(kp.pt.x);
                        const int cy = static_cast<int>(kp.pt.y);
                        if (cx < 0 || cy < 0 || cx >= w || cy >= h)
                            continue;
                        const int x0 = std::max(0, cx - radius);
                        const int x1 = std::min(w - 1, cx + radius);
                        const int y0 = std::max(0, cy - radius);
                        const int y1 = std::min(h - 1, cy + radius);
                        for (int yy = y0; yy <= y1; ++yy)
                            for (int xx = x0; xx <= x1; ++xx)
                            {
                                const uint32_t fid = pBuffer->fIds[static_cast<size_t>(yy) *
                                    static_cast<size_t>(w) + static_cast<size_t>(xx)];
                                if (fid != UINT32_MAX)
                                    ids.push_back(fid);
                            }
                    }
                    std::sort(ids.begin(), ids.end());
                    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
                    (*faceCandidates)[ind] = std::move(ids);
                }
            }
            };
        {
            auto t_start = std::chrono::high_resolution_clock::now();
            int thdNum = std::max(1, _threadNum);
            COMMON_LYJ::ThreadPool threadPool(thdNum);
            threadPool.processWithId(funcGenerate3D, 0, imgSize);
            if (faceCandidates != nullptr)
            {
                size_t total = 0;
                for (const auto &ids : *faceCandidates)
                    total += ids.size();
                std::cout << "[texture-mesh-depth] face candidates: " << total
                          << " over " << _frameDatas.size() << " views, radius=" << faceCandidateRadius << "\n";
            }
            std::cout << "generate 3D time: "
                << std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::high_resolution_clock::now() - t_start).count() << " ms"
                << ", valid frames: " << valid_frame_count.load(std::memory_order_relaxed)
                << "/" << imgSize
                << ", valid features: " << valid_feature_count.load(std::memory_order_relaxed)
                << "\n";
        }
    }


    void ExtractorTex::collectFaceCandidates(
        COMMON_LYJ::Projector* pro,
        std::vector<FrameDataTex*>& _frameDatas,
        int radius,
        std::vector<std::vector<uint32_t>>& candidates)
    {
        candidates.assign(_frameDatas.size(), std::vector<uint32_t>());
        if (pro == nullptr)
            return;
        radius = std::max(0, radius);
        size_t total = 0;
        for (size_t ind = 0; ind < _frameDatas.size(); ++ind)
        {
            FrameDataTex* frame = _frameDatas[ind];
            if (frame == nullptr)
                continue;
            const COMMON_LYJ::ProBuffer* buf = pro->lastBuffer(static_cast<int>(ind));
            if (buf == nullptr || buf->w <= 0 || buf->h <= 0 ||
                buf->fIds.size() < static_cast<size_t>(buf->w) * static_cast<size_t>(buf->h))
                continue;
            const int w = buf->w;
            const int h = buf->h;
            std::vector<uint32_t> ids;
            ids.reserve(frame->orbKeypoints.size() * 32);
            for (const cv::KeyPoint &kp : frame->orbKeypoints)
            {
                if (!std::isfinite(kp.pt.x) || !std::isfinite(kp.pt.y))
                    continue;
                const int cx = static_cast<int>(kp.pt.x);
                const int cy = static_cast<int>(kp.pt.y);
                if (cx < 0 || cy < 0 || cx >= w || cy >= h)
                    continue;
                const int x0 = std::max(0, cx - radius);
                const int x1 = std::min(w - 1, cx + radius);
                const int y0 = std::max(0, cy - radius);
                const int y1 = std::min(h - 1, cy + radius);
                for (int y = y0; y <= y1; ++y)
                    for (int x = x0; x <= x1; ++x)
                    {
                        const uint32_t fid = buf->fIds[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)];
                        if (fid != UINT32_MAX)
                            ids.push_back(fid);
                    }
            }
            std::sort(ids.begin(), ids.end());
            ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
            total += ids.size();
            candidates[ind] = std::move(ids);
        }
        std::cout << "[texture-mesh-depth] face candidates: " << total
                  << " over " << _frameDatas.size() << " views, radius=" << radius << "\n";
    }

    void ExtractorTex::generate3DInfoSparse(
        COMMON_LYJ::Projector* pro,
        std::vector<FrameDataTex*>& _frameDatas,
        int _threadNum,
        const std::vector<std::vector<uint32_t>>& faceCandidates)
    {
        if (pro == nullptr || _frameDatas.empty())
            return;
        int imgSize = static_cast<int>(_frameDatas.size());
        std::atomic<int> valid_frame_count{ 0 };
        std::atomic<size_t> valid_feature_count{ 0 };
        auto funcGenerate3D = [&](uint64_t _s, uint64_t _e, uint32_t _id) {
            for (int ind = static_cast<int>(_s); ind < static_cast<int>(_e); ++ind)
            {
                FrameDataTex* frame = _frameDatas[ind];
                if (frame == nullptr)
                    continue;
                const COMMON_LYJ::Pose3D frame_tcw = frame->getTcw();
                auto& kps = frame->orbKeypoints;
                frame->keypointDepths.assign(kps.size(), 0.0f);
                frame->fIds.assign(kps.size(), -1);
                frame->visibleFaceIds.clear();
                frame->visibleFaceIds.shrink_to_fit();

                const int w = frame->cam ? frame->cam->wide() : 0;
                const int h = frame->cam ? frame->cam->height() : 0;
                std::vector<int> pixel_indices(kps.size(), -1);
                for (size_t k = 0; k < kps.size(); ++k)
                {
                    const cv::Point2f &pt = kps[k].pt;
                    if (!std::isfinite(pt.x) || !std::isfinite(pt.y))
                        continue;
                    const int col = static_cast<int>(pt.x);
                    const int row = static_cast<int>(pt.y);
                    if (col < 0 || row < 0 || col >= w || row >= h)
                        continue;
                    pixel_indices[k] = row * w + col;
                }
                const std::vector<uint32_t>* face_ids =
                    (ind < static_cast<int>(faceCandidates.size()) &&
                     !faceCandidates[static_cast<size_t>(ind)].empty())
                        ? &faceCandidates[static_cast<size_t>(ind)]
                        : nullptr;
                std::vector<float> depths;
                std::vector<unsigned int> fids;
                pro->projectSparse(frame_tcw, _id, face_ids, pixel_indices, depths, fids);

                Eigen::Vector3f minP(
                    std::numeric_limits<float>::max(),
                    std::numeric_limits<float>::max(),
                    std::numeric_limits<float>::max());
                Eigen::Vector3f maxP(
                    -std::numeric_limits<float>::max(),
                    -std::numeric_limits<float>::max(),
                    -std::numeric_limits<float>::max());
                int valid_count = 0;
                const Eigen::Matrix3d& Rcw = frame_tcw.getR();
                const Eigen::Vector3d& tcw = frame_tcw.gett();
                for (size_t k = 0; k < kps.size(); ++k)
                {
                    if (k >= depths.size() || k >= fids.size())
                        continue;
                    const float depth = depths[k];
                    const unsigned int fid = fids[k];
                    if (!std::isfinite(depth) || depth <= 1e-6f || depth == FLT_MAX ||
                        fid == UINT_MAX || fid > static_cast<unsigned int>(std::numeric_limits<int>::max()))
                        continue;
                    const cv::Point2f &pt = kps[k].pt;
                    Eigen::Vector3f point_camera;
                    frame->cam->image2World(pt.x, pt.y, depth, point_camera);
                    if (!point_camera.allFinite() || point_camera.z() <= 1e-6f)
                        continue;
                    frame->keypointDepths[k] = depth;
                    frame->fIds[k] = static_cast<int>(fid);

                    const Eigen::Vector3d pw_d =
                        Rcw.transpose() * (point_camera.cast<double>() - tcw);
                    if (!pw_d.allFinite())
                        continue;
                    const Eigen::Vector3f pw = pw_d.cast<float>();
                    minP = minP.cwiseMin(pw);
                    maxP = maxP.cwiseMax(pw);
                    ++valid_count;
                }

                frame->worldBoundingBox = WorldBoundingBox();
                if (valid_count >= 2)
                {
                    const Eigen::Vector3f extent = maxP - minP;
                    const double volume = static_cast<double>(extent(0)) * extent(1) * extent(2);
                    if (extent(0) > 1e-6f && extent(1) > 1e-6f && extent(2) > 1e-6f &&
                        volume > 0.0 && std::isfinite(volume))
                    {
                        frame->worldBoundingBox.minP = minP;
                        frame->worldBoundingBox.maxP = maxP;
                        frame->worldBoundingBox.volume = volume;
                        frame->worldBoundingBox.valid = true;
                    }
                }
                if (valid_count > 0)
                {
                    valid_frame_count.fetch_add(1, std::memory_order_relaxed);
                    valid_feature_count.fetch_add(
                        static_cast<size_t>(valid_count), std::memory_order_relaxed);
                }
            }
            };
        auto t_start = std::chrono::high_resolution_clock::now();
        int thdNum = std::max(1, _threadNum);
        COMMON_LYJ::ThreadPool threadPool(thdNum);
        threadPool.processWithId(funcGenerate3D, 0, imgSize);
        std::cout << "generate 3D sparse time: "
            << std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::high_resolution_clock::now() - t_start).count() << " ms"
            << ", valid frames: " << valid_frame_count.load(std::memory_order_relaxed)
            << "/" << imgSize
            << ", valid features: " << valid_feature_count.load(std::memory_order_relaxed)
            << "\n";
    }

}
