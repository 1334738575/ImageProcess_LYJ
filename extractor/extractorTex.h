#pragma once

#include "ImageCommon/dataTex.h"
#include "orb3Extractor.h"
#include "AbstractTex/extractorTexAbr.h"
#include <opencv2/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <cstdint>
#include <memory>
#include "common/projector.h"

#ifdef SLAM_LYJ_WITH_SIFTGPU
#include <GL/glew.h>
#include <SiftGPU.h>
#endif

using namespace SLAM_LYJ_Abstract;
namespace SLAM_LYJ_Tex
{
	enum class FeatureType
	{
		Sift,
		Orb,
		SiftGpu,
		AlikedT16,
		AlikedN16
	};

#ifdef SLAM_LYJ_WITH_SIFTGPU
    inline constexpr FeatureType defaultFeatureType = FeatureType::SiftGpu;
#else
    inline constexpr FeatureType defaultFeatureType = FeatureType::Sift;
#endif

    inline bool isAliked(FeatureType type)
	{
		return type == FeatureType::AlikedT16 || type == FeatureType::AlikedN16;
	}

	enum class DescriptorType
	{
		Auto,
		Sift,
		Orb
	};

	struct CannyFeatureTex
	{
		int x = 0;
		int y = 0;
		Eigen::Vector2d gradient = Eigen::Vector2d::Zero();
	};

	struct CannyExtractOptions
	{
		double low_threshold = 50.0;
		double high_threshold = 150.0;
		int aperture_size = 3;
		int border_margin = 10;
		int max_features = 0;
		double min_gradient_norm = 1e-6;
	};

	struct Feature3DInfoTex
	{
		Eigen::Vector3f point_camera = Eigen::Vector3f::Zero();
		float depth = 0.0f;
		int face_id = -1;
		bool valid = false;
	};

	struct SurfaceLineFeatureTex
	{
		Eigen::Vector3d point_camera = Eigen::Vector3d::Zero();
		Eigen::Vector3d plane_normal_camera = Eigen::Vector3d::UnitZ();
		Eigen::Vector3d cross_plane_normal_camera = Eigen::Vector3d::UnitX();
		Eigen::Vector3d line_direction_camera = Eigen::Vector3d::UnitY();
		bool point_valid = false;
		bool line_valid = false;
	};

	class ExtractorTex : public ExtractorTexAbr
	{
	public:
		explicit ExtractorTex(
			FeatureType feature_type = defaultFeatureType,
			DescriptorType descriptor_type = DescriptorType::Auto);
		~ExtractorTex();

		// ExtractorTexAbr interface.
		void extractTex(FrameDataTexAbr* _frame) override;
		static bool extractCanny(
			const FrameDataTex* frame,
			const CannyExtractOptions& options,
			std::vector<CannyFeatureTex>& features);
		static bool generate3DInfo(
			const FrameDataTex* frame,
			const std::vector<cv::Point2f>& image_points,
			const cv::Mat& depth_map,
			const std::vector<uint32_t>& face_ids,
			std::vector<Feature3DInfoTex>& feature_info);
		static bool makeSurfaceLineFeature(
			const Eigen::Vector3d& point_camera,
			const Eigen::Vector3d& normal_camera,
			const Eigen::Vector2d& pixel_gradient,
			const COMMON_LYJ::CameraModule& camera,
			double min_gradient_norm,
			SurfaceLineFeatureTex& feature);

		static void generate3DInfo(
			COMMON_LYJ::Projector* pro,
			std::vector<FrameDataTex*>& _frameDatas,
			int _threadNum,
			bool collect_visible_face_ids = false,
			std::vector<std::vector<uint32_t>>* faceCandidates = nullptr,
			int faceCandidateRadius = 0);
		// Sparse depth refresh for the texture-mesh joint optimizer: only the
		// fixed per-view face subset (from the first full projection) is
		// rasterized and only the keypoint pixels are read back.
		static void generate3DInfoSparse(
			COMMON_LYJ::Projector* pro,
			std::vector<FrameDataTex*>& _frameDatas,
			int _threadNum,
			const std::vector<std::vector<uint32_t>>& faceCandidates);
		// After a full projection: collect the face ids around every keypoint
		// (square window of the given pixel radius) -> one fixed candidate list
		// per view for the following iterations.
		static void collectFaceCandidates(
			COMMON_LYJ::Projector* pro,
			std::vector<FrameDataTex*>& _frameDatas,
			int radius,
			std::vector<std::vector<uint32_t>>& candidates);

	protected:
		void extractOrb(FrameDataTex* frame);
		void extractSift(FrameDataTex* frame);
		void extractSiftGpu(FrameDataTex* frame);

		FeatureType feature_type_ = defaultFeatureType;
		DescriptorType descriptor_type_ = DescriptorType::Auto;
		std::unique_ptr<FROM_ORB_SLAM3::ORBextractor> orb3_;
		// Computes binary ORB descriptors for keypoints detected by SiftGPU.
		cv::Ptr<cv::ORB> orb_descriptor_;
		cv::Ptr<cv::SIFT> sift_;
#ifdef SLAM_LYJ_WITH_SIFTGPU
		std::unique_ptr<SiftGPU> sift_gpu_;
		bool sift_gpu_ready_ = false;
#endif



	};


}
