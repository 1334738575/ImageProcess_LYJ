#pragma once

#include "ImageCommon/dataTex.h"
#include "AbstractTex/matcherTexAbr.h"
#include <opencv2/features2d.hpp>
#include <memory>
#include <utility>
#include <vector>

#ifdef SLAM_LYJ_WITH_SIFTGPU
#include <SiftGPU.h>
#endif

using namespace SLAM_LYJ_Abstract;
namespace SLAM_LYJ_Tex
{
	struct SurfaceLine3DFeatureTex
	{
		Eigen::Vector3f point_world = Eigen::Vector3f::Zero();
		Eigen::Vector3f direction_world = Eigen::Vector3f::UnitX();
		Eigen::Vector3f gradient_world = Eigen::Vector3f::UnitY();
	};

	struct SurfaceLine3DMatchPairTex
	{
		int view_i = -1;
		int view_j = -1;
		std::vector<cv::DMatch> matches;
	};

	struct SurfaceLine3DMatchOptions
	{
		double max_distance = 0.05;
		double max_direction_angle_deg = 20.0;
		double max_gradient_angle_deg = 35.0;
		bool mutual_nearest = false;
	};

	class MatcherTex : public MatcherTexAbr
	{
	public:
		MatcherTex();
		~MatcherTex();

		// MatcherTexAbr interface.
		int matchTex(FrameDataTexAbr* _frame1, FrameDataTexAbr* _frame2, MatchDataTexAbr* _result) override;

        static double relativeRotationErrorDegrees(
            const COMMON_LYJ::Pose3D& prior1, const COMMON_LYJ::Pose3D& prior2,
            const CameraPose& relative_pose);
        static bool isRelativeRotationConsistent(
            const COMMON_LYJ::Pose3D& prior1, const COMMON_LYJ::Pose3D& prior2,
            const CameraPose& relative_pose, double max_angle_deg);

		static int filerMatches(
			FrameDataTexAbr* _frame1,
			FrameDataTexAbr* _frame2,
			MatchDataTexAbr* _result,
			double center_region_fraction = 0.0);
		static bool matchSurfaceLines3D(
			const std::vector<std::vector<SurfaceLine3DFeatureTex>>& features_by_view,
			const std::vector<std::pair<int, int>>& view_pairs,
			const SurfaceLine3DMatchOptions& options,
			std::vector<SurfaceLine3DMatchPairTex>& match_pairs);

	protected:
		cv::Ptr<cv::DescriptorMatcher> matcher_;
#ifdef SLAM_LYJ_WITH_SIFTGPU
		std::unique_ptr<SiftMatchGPU> sift_gpu_matcher_;
		bool sift_gpu_matcher_attempted_ = false;
		bool sift_gpu_matcher_ready_ = false;
#endif

	};
}
