#pragma once

#include "Abstract/dataAbr.h"
#include <opencv2/core.hpp>
#include <Eigen/Eigen>

namespace SLAM_LYJ_Abstract
{
	struct FrameDataTexSmpAbr : public FrameDataAbr
	{
		cv::Mat* img = nullptr;
		std::vector<double> cam;
		Eigen::Matrix3d Rcw;
		Eigen::Vector3d tcw;
	};


	struct MatchDataTexSmpAbr : public  MatchDataAbr
	{

	};



}
