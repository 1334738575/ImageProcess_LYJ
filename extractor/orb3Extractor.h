#pragma once

// SPDX-License-Identifier: GPL-3.0-or-later
// Adapted from ORB-SLAM3's octree-distributed ORB extractor.

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <list>
#include <vector>

namespace FROM_ORB_SLAM3
{
	class ExtractorNode
	{
	public:
		ExtractorNode() : bNoMore(false) {}

		void DivideNode(ExtractorNode& n1, ExtractorNode& n2, ExtractorNode& n3, ExtractorNode& n4);

		std::vector<cv::KeyPoint> vKeys;
		cv::Point2i UL, UR, BL, BR;
		std::list<ExtractorNode>::iterator lit;
		bool bNoMore;
	};

	class ORBextractor
	{
	public:
		enum
		{
			HARRIS_SCORE = 0,
			FAST_SCORE = 1
		};

		ORBextractor(int nfeatures = 2000, float scaleFactor = 1.2F, int nlevels = 8,
			int iniThFAST = 20, int minThFAST = 7);

		int operator()(cv::InputArray image, cv::InputArray mask,
			std::vector<cv::KeyPoint>& keypoints,
			cv::OutputArray descriptors, std::vector<int>& lappingArea);

		int GetLevels() const { return nlevels; }
		float GetScaleFactor() const { return static_cast<float>(scaleFactor); }
		std::vector<float> GetScaleFactors() const { return mvScaleFactor; }
		std::vector<float> GetInverseScaleFactors() const { return mvInvScaleFactor; }
		std::vector<float> GetScaleSigmaSquares() const { return mvLevelSigma2; }
		std::vector<float> GetInverseScaleSigmaSquares() const { return mvInvLevelSigma2; }

		std::vector<cv::Mat> mvImagePyramid;

	protected:
		void ComputePyramid(cv::Mat image);
		void ComputeKeyPointsOctTree(std::vector<std::vector<cv::KeyPoint>>& allKeypoints);
		std::vector<cv::KeyPoint> DistributeOctTree(
			const std::vector<cv::KeyPoint>& keys,
			const int& minX, const int& maxX, const int& minY, const int& maxY,
			const int& nFeatures, const int& level);
		void ComputeKeyPointsOld(std::vector<std::vector<cv::KeyPoint>>& allKeypoints);

		std::vector<cv::Point> pattern;
		int nfeatures;
		double scaleFactor;
		int nlevels;
		int iniThFAST;
		int minThFAST;
		std::vector<int> mnFeaturesPerLevel;
		std::vector<int> umax;
		std::vector<float> mvScaleFactor;
		std::vector<float> mvInvScaleFactor;
		std::vector<float> mvLevelSigma2;
		std::vector<float> mvInvLevelSigma2;
	};
}
